import hashlib
import http.client
import json
import shutil
import subprocess
import sys
import threading
from pathlib import Path

import pytest
import zstandard as zstd

from openpilot.cereal import log
from openpilot.tools.drive_replay import drive_replay as dr
from openpilot.tools.drive_replay.drive_replay import FrameIdx, Sample

NS = 1_000_000_000
HAVE_FFMPEG = shutil.which("ffmpeg") is not None and shutil.which("ffprobe") is not None
needs_ffmpeg = pytest.mark.skipif(not HAVE_FFMPEG, reason="ffmpeg/ffprobe not available")


# ---------------------------------------------------------------- synthetic events

def ev(which: str, t_ns: int, valid: bool = True, **fields):
  e = log.Event.new_message()
  e.logMonoTime = t_ns
  e.valid = valid
  body = e.init(which)
  if which == "carState":
    body.vEgo = fields.get("vEgo", 10.0)
  elif which == "radarState":
    body.leadOne.present = fields.get("present", True)
    body.leadOne.dRel = fields.get("dRel", 30.0)
  elif which == "longitudinalPlan":
    body.aTarget = fields.get("aTarget", 0.5)
  elif which == "carControl":
    body.longActive = fields.get("longActive", True)
    body.actuators.accel = fields.get("accel", 0.4)
  elif which == "selfdriveState":
    body.alertText1 = fields.get("text1", "")
    body.alertText2 = fields.get("text2", "")
  elif which == "qNarrowRoadEncodeIdx":
    body.timestampSof = fields["eof"] - 20_000_000
    body.timestampEof = fields["eof"]
    body.segmentId = fields.get("segmentId", 0)
    body.frameId = fields.get("frameId", 0)
  return e


def reader(events):
  return list(log.Event.read_multiple_bytes(b"".join(e.to_bytes() for e in events)))


def frames_from_ticks(ticks, offset=0):
  # encode index EOFs whose loggerd PTS (eof/1000 us -> 1/90000) equals tick - offset
  out = []
  for i, t in enumerate(ticks):
    us = (t - offset) * 100 // 9
    assert (us * 9 + 50) // 100 == t - offset
    out.append(FrameIdx(us * 1000 - 20_000_000, us * 1000, i, 1000 + i))
  return out


# ---------------------------------------------------------------- time mapping

BASE_TICKS = 5000 * 90_000  # nonzero camera start (boot-time based)
TICKS = [BASE_TICKS + 4500 * i for i in range(40)]  # 20 fps


def test_sync_nonzero_source_start_normalized_media():
  frames = frames_from_ticks(TICKS)
  src = list(TICKS)  # raw PTS == EOF ticks, starting far from zero
  media = [0.0 + 0.05 * i for i in range(40)]  # remux normalizes start to 0
  s = dr.build_frame_sync(frames, src, media)
  assert s.ok and s.matched == 40
  assert s.frame_ns == [f.eof_ns for f in frames]
  # media time -> presented frame -> log time
  assert dr.frame_at(s.media_s, 0.0) == 0
  assert dr.frame_at(s.media_s, 0.047) == 0
  assert dr.frame_at(s.media_s, 0.0485) == 1  # within FRAME_EPS of the next frame
  assert dr.frame_at(s.media_s, 1.0) == 20
  assert dr.frame_at(s.media_s, -0.1) == -1
  assert dr.frame_at(s.media_s, 1.95 + 0.2) == -1
  assert dr.frame_at(s.media_s, float("nan")) == -1


@pytest.mark.parametrize("shift_ticks", [30 * 90_000, 126_000, -2250, 2])
def test_sync_rejects_shifted_raw_pts(shift_ticks):
  # a clip whose raw PTS is offset from the encode index EOF clock is not this index's video
  frames = frames_from_ticks(TICKS)
  s = dr.build_frame_sync(frames, [t + shift_ticks for t in TICKS], [0.05 * i for i in range(40)])
  assert not s.ok and "match" in s.reason


def test_sync_accepts_one_tick_rounding():
  frames = frames_from_ticks(TICKS)
  src = [t + (1 if i % 2 else -1) for i, t in enumerate(TICKS)]
  s = dr.build_frame_sync(frames, src, [(p - src[0]) / 90_000 for p in src])
  assert s.ok and s.matched == 40


def test_invalid_encode_index_never_syncs():
  events = [ev("qNarrowRoadEncodeIdx", t, valid=False, eof=f.eof_ns) for t, f in zip(range(40), frames_from_ticks(TICKS), strict=True)]
  events.append(ev("carState", TICKS[0], vEgo=5.0))
  data = dr.collect_log(reader(events))
  assert data.frames == []
  s = dr.build_frame_sync(data.frames, list(TICKS), [0.05 * i for i in range(40)])
  tel = dr.build_telemetry(data, s, "rlog")
  assert not tel["meta"]["sync_ok"] and tel["frames"] == []


def test_sync_handles_pts_wrap():
  ticks = [dr.PTS_WRAP - 4500 * 3 + 4500 * i for i in range(10)]
  frames = frames_from_ticks(ticks)
  src = [t % dr.PTS_WRAP for t in ticks]  # TS counter wrapped after frame 2
  media = [0.05 * i for i in range(10)]
  s = dr.build_frame_sync(frames, src, media)
  assert s.ok and s.matched == 10


def test_sync_truncated_video_and_unlogged_frame():
  frames = frames_from_ticks(TICKS)
  src = TICKS[:30]  # video truncated (e.g. power loss) -> extra index entries are unused
  s = dr.build_frame_sync(frames, src, [0.05 * i for i in range(30)])
  assert s.ok and s.matched == 30
  # one packet without an index entry: that frame alone gets no log time
  frames2 = frames[:10] + frames[11:]
  s2 = dr.build_frame_sync(frames2, TICKS, [0.05 * i for i in range(40)])
  assert s2.ok and s2.frame_ns[10] is None and s2.frame_ns[11] == frames[11].eof_ns


@pytest.mark.parametrize("case", ["no_index", "no_pts", "count_mismatch", "remux_drift", "unrelated", "eof_not_increasing"])
def test_sync_unavailable(case):
  frames = frames_from_ticks(TICKS)
  src = list(TICKS)
  media = [0.05 * i for i in range(40)]
  if case == "no_index":
    frames = []
  elif case == "no_pts":
    src[3] = None
  elif case == "count_mismatch":
    media = media[:-1]
  elif case == "remux_drift":
    media = [0.051 * i for i in range(40)]
  elif case == "unrelated":
    frames = frames_from_ticks([BASE_TICKS + 4501 * i * 7 for i in range(40)])
  elif case == "eof_not_increasing":
    frames[5], frames[6] = frames[6], frames[5]
  s = dr.build_frame_sync(frames, src, media)
  assert not s.ok and s.reason
  tel = dr.build_telemetry(dr.LogData(), s, "rlog")
  assert tel["frames"] == [] and tel["meta"]["sync_ok"] is False


# ---------------------------------------------------------------- sample lookup

def test_collect_sorts_out_of_order_and_flags_invalid():
  events = [ev("carState", 300, vEgo=3.0), ev("carState", 100, vEgo=1.0), ev("carState", 200, valid=False, vEgo=2.0),
            ev("carState", 400, vEgo=float("nan"))]
  data = dr.collect_log(reader(events))
  sp = data.channels["speed"]
  assert [s.t_ns for s in sp] == [100, 200, 300, 400]
  assert [s.valid for s in sp] == [True, False, True, False]


def lookup(samples, t, limit=10**12):
  return dr.resolve(samples, [s.t_ns for s in samples], t, limit)


def test_forward_and_backward_lookup_is_stateless():
  samples = [Sample(i * 10, True, {"mph": float(i)}) for i in range(1, 6)]
  assert lookup(samples, 5)["na"] == "missing"
  assert lookup(samples, 10)["mph"] == 1.0  # at the sample time
  assert lookup(samples, 49)["mph"] == 4.0
  assert lookup(samples, 55)["mph"] == 5.0
  # seeking back must not keep the later value
  assert lookup(samples, 21)["mph"] == 2.0
  assert lookup(samples, 21)["age_ms"] == round(11 / 1e6, 1)


def test_invalid_and_stale_samples_are_unavailable():
  samples = [Sample(0, True, {"mph": 1.0}), Sample(100 * 10**6, False)]
  assert lookup(samples, 150 * 10**6)["na"] == "invalid"  # newest sample invalid: do not fall back to older value
  assert lookup(samples, 50 * 10**6)["mph"] == 1.0
  limit = dr.stale_limit_ns("carState", "rlog")
  assert lookup([Sample(0, True, {"mph": 1.0})], limit + 1, limit)["na"] == "stale"
  assert lookup([Sample(0, True, {"mph": 1.0})], limit, limit)["mph"] == 1.0
  assert dr.stale_limit_ns("longitudinalPlan", "qlog") > dr.stale_limit_ns("longitudinalPlan", "rlog")


def test_lead_disappears_and_missing_command():
  events = [ev("radarState", 0, present=True, dRel=25.0), ev("radarState", 50 * 10**6, present=False),
            ev("radarState", 100 * 10**6, present=True, dRel=float("inf"))]
  data = dr.collect_log(reader(events))
  lead = data.channels["lead"]
  assert lookup(lead, 10)["dist_m"] == 25.0
  r = lookup(lead, 60 * 10**6)
  assert r["present"] is False and "dist_m" not in r
  assert lookup(lead, 110 * 10**6)["na"] == "invalid"
  assert data.channels["command"] == []
  assert lookup(data.channels["command"], 10)["na"] == "missing"


def test_command_inactive_is_not_a_command():
  data = dr.collect_log(reader([ev("carControl", 0, longActive=False, accel=-1.5), ev("carControl", 10, longActive=True, accel=-1.5)]))
  c = data.channels["command"]
  assert c[0].value == {"active": False}
  assert c[1].value == {"active": True, "accel": -1.5}


def test_telemetry_rows_use_frame_eof_and_own_timestamps():
  frames = frames_from_ticks(TICKS[:3])
  t0 = frames[0].eof_ns
  events = [ev("carState", t0 - 5 * 10**6, vEgo=10.0), ev("carState", frames[1].eof_ns + 1, vEgo=20.0),
            ev("longitudinalPlan", t0 - 10**6, aTarget=-0.7)]
  data = dr.collect_log(reader(events))
  data.frames = frames
  s = dr.build_frame_sync(frames, TICKS[:3], [0.0, 0.05, 0.1])
  tel = dr.build_telemetry(data, s, "rlog")
  rows = tel["frames"]
  assert rows[0]["speed"]["mph"] == pytest.approx(10.0 * dr.MS_TO_MPH)
  assert rows[0]["speed"]["age_ms"] == 5.0
  assert rows[1]["speed"]["mph"] == pytest.approx(10.0 * dr.MS_TO_MPH)  # sample 1 ns after frame 1 is not used yet
  assert rows[2]["speed"]["mph"] == pytest.approx(20.0 * dr.MS_TO_MPH)
  assert rows[0]["plan"]["a_target"] == pytest.approx(-0.7)
  assert rows[0]["lead"]["na"] == "missing" and rows[0]["command"]["na"] == "missing"
  assert any("carControl" in n for n in tel["meta"]["notes"])


def alert_rows(events, n_frames=6, log_kind="rlog"):
  frames = frames_from_ticks(TICKS[:n_frames])
  data = dr.collect_log(reader(events))
  data.frames = frames
  s = dr.build_frame_sync(frames, TICKS[:n_frames], [0.05 * i for i in range(n_frames)])
  return frames, dr.build_telemetry(data, s, log_kind)


def test_alert_text_rows_valid_invalid_stale():
  frames = frames_from_ticks(TICKS[:6])
  ms = 10**6
  events = [
    ev("selfdriveState", frames[0].eof_ns - 5 * ms, text1="Take Control", text2=" Brake! "),
    ev("selfdriveState", frames[1].eof_ns - 5 * ms, text1="Take Control", text2=" Brake! "),  # unchanged repeat
    ev("selfdriveState", frames[2].eof_ns - 5 * ms),  # no alert
    ev("selfdriveState", frames[3].eof_ns - 5 * ms, valid=False, text1="ghost"),
  ]  # frame 4: newest sample is still the invalid one -> invalid, never the earlier valid text
  _, tel = alert_rows(events)
  rows = tel["frames"]
  assert rows[0]["alert"]["text"] == "Take Control — Brake!" and rows[0]["alert"]["age_ms"] == 5.0
  assert rows[1]["alert"]["text"] == rows[0]["alert"]["text"]  # same text: frontend treats it as one transition
  assert rows[2]["alert"]["text"] == ""
  assert rows[3]["alert"]["na"] == "invalid" and "text" not in rows[3]["alert"]
  assert rows[4]["alert"]["na"] == "invalid"
  assert dr.stale_limit_ns("selfdriveState", "rlog") == 75 * ms


def test_alert_stale_and_missing_service():
  frames = frames_from_ticks(TICKS[:6])
  _, tel = alert_rows([ev("selfdriveState", frames[0].eof_ns, text1="Pedal Pressed")])
  rows = tel["frames"]
  assert rows[0]["alert"]["text"] == "Pedal Pressed" and rows[0]["alert"]["age_ms"] == 0.0
  assert rows[1]["alert"]["text"] == "Pedal Pressed"  # 50 ms old, within 75 ms
  assert rows[2]["alert"] == {"na": "stale", "age_ms": 100.0}
  # qlog decimation 10 -> 0.3 s limit
  _, tel_q = alert_rows([ev("selfdriveState", frames[0].eof_ns, text1="Pedal Pressed")], log_kind="qlog")
  assert tel_q["frames"][5]["alert"]["text"] == "Pedal Pressed"
  _, tel_none = alert_rows([ev("carState", frames[0].eof_ns)])
  assert all(r["alert"] == {"na": "missing"} for r in tel_none["frames"])
  assert any("selfdriveState" in n for n in tel_none["meta"]["notes"])


def test_unsynced_withholds_alerts():
  data = dr.collect_log(reader([ev("selfdriveState", 1, text1="x")]))
  tel = dr.build_telemetry(data, dr.FrameSync(False, "no index"), "rlog")
  assert tel["frames"] == [] and tel["media_s"] == []


def test_page_contract():
  page = dr.HTML_PATH.read_text()
  for el_id in ("v", "seek", "play", "rate", "hud-toggle", "hud", "event-rail", "event-list", "events-tab", "graphs-tab",
                "charts", "speed", "lead", "plan", "command", "sync", "banner"):
    assert f'id="{el_id}"' in page, el_id
  assert f"const FRAME_EPS = {dr.FRAME_EPS_S};" in page
  assert f"const END_SLACK = {dr.END_SLACK_S};" in page
  assert "http://" not in page.replace('"http://www.w3.org/2000/svg"', "") and "https://" not in page  # no external assets


# ---------------------------------------------------------------- inputs

def write_log(path: Path, events):
  raw = b"".join(e.to_bytes() for e in events)
  path.write_bytes(zstd.ZstdCompressor().compress(raw))


def test_input_discovery(tmp_path):
  with pytest.raises(dr.ReplayInputError, match="not found"):
    dr.find_segment_inputs(tmp_path / "nope")
  seg = tmp_path / "seg--3"
  seg.mkdir()
  (seg / "fcamera.hevc").write_bytes(b"x")
  with pytest.raises(dr.ReplayInputError, match=r"only qcamera\.ts"):
    dr.find_segment_inputs(seg)
  (seg / "qcamera.ts").write_bytes(b"x")
  with pytest.raises(dr.ReplayInputError, match="no rlog or qlog"):
    dr.find_segment_inputs(seg)
  (seg / "qlog.zst").write_bytes(b"x")
  assert dr.find_segment_inputs(seg).log_kind == "qlog"
  (seg / "rlog.zst").write_bytes(b"x")
  assert dr.find_segment_inputs(seg).log_path.name == "rlog.zst"


def test_damaged_logs(tmp_path):
  bad = tmp_path / "rlog.zst"
  bad.write_bytes(b"\x28\xb5\x2f\xfd garbage")
  with pytest.raises(dr.ReplayInputError, match="could not decode log"):
    dr.read_log(bad)
  good = tmp_path / "rlog"
  events = [ev("carState", i * 10**7) for i in range(50)]
  raw = b"".join(e.to_bytes() for e in events)
  good.write_bytes(raw[: len(raw) - 7])  # truncated mid-event
  data = dr.read_log(good)
  assert data.warnings and len(data.channels["speed"]) < 50


# ---------------------------------------------------------------- end-to-end with real ffmpeg

def make_segment(seg: Path, n_frames=40, mux_offset_s=5000, log_name="rlog.zst", skip_index=()):
  seg.mkdir(parents=True)
  raw = seg.parent / "frames.yuv"
  raw.write_bytes(b"".join(bytes([(i * 6) % 256]) * (160 * 96 * 3 // 2) for i in range(n_frames)))
  subprocess.run(["ffmpeg", "-nostdin", "-v", "error", "-f", "rawvideo", "-pix_fmt", "yuv420p", "-s", "160x96", "-r", "20",
                  "-i", str(raw), "-c:v", "libx264", "-bf", "0", "-g", "20", "-output_ts_offset", str(mux_offset_s),
                  "-f", "mpegts", str(seg / "qcamera.ts")], check=True)
  pts = dr.probe_packets(seg / "qcamera.ts", raw_ticks=True)
  frames = frames_from_ticks(pts)  # encode index EOFs on the same clock as the raw PTS, like loggerd
  events = []
  for i, f in enumerate(frames):
    if i not in skip_index:
      events.append(ev("qNarrowRoadEncodeIdx", f.eof_ns + 3 * 10**6, eof=f.eof_ns, segmentId=i, frameId=f.frame_id))
    events.append(ev("carState", f.eof_ns - 2 * 10**6, vEgo=float(i)))
    events.append(ev("radarState", f.eof_ns - 4 * 10**6, present=i < 20, dRel=40.0 - i))
    events.append(ev("longitudinalPlan", f.eof_ns - 6 * 10**6, aTarget=i / 100))
  write_log(seg / log_name, events)
  return frames


def digest(seg: Path):
  return {p.name: (hashlib.sha256(p.read_bytes()).hexdigest(), p.stat().st_mtime_ns) for p in sorted(seg.iterdir())}


@needs_ffmpeg
def test_prepare_end_to_end_read_only_and_no_processes(tmp_path, monkeypatch):
  seg = tmp_path / "route--7"
  frames = make_segment(seg)
  before = digest(seg)
  launched = []
  real_run = subprocess.run

  real_popen = subprocess.Popen

  def spy(cmd, *a, **k):
    launched.append(Path(cmd[0]).name)
    return real_run(cmd, *a, **k)

  def popen_spy(cmd, *a, **k):
    if Path(cmd[0]).name not in ("ffmpeg", "ffprobe"):
      pytest.fail(f"unexpected process {cmd[0]}")
    return real_popen(cmd, *a, **k)
  monkeypatch.setattr(dr.subprocess, "run", spy)
  monkeypatch.setattr(subprocess, "Popen", popen_spy)

  work = tmp_path / "work"
  work.mkdir()
  _, tel, mp4 = dr.prepare(str(seg), work)
  assert set(launched) <= {"ffmpeg", "ffprobe"}
  assert digest(seg) == before  # inputs untouched, nothing written next to them
  assert mp4.parent == work
  assert not any(m in sys.modules for m in ("openpilot.system.manager.manager", "openpilot.selfdrive.controls.controlsd"))

  meta = tel["meta"]
  assert meta["sync_ok"] and meta["matched_frames"] == 40
  assert tel["media_s"][0] == pytest.approx(0.0, abs=1e-6)
  for t, k in ((0.0, 0), (1.0, 20), (1.96, 39), (0.5, 10)):  # start, middle, end, then backwards
    i = dr.frame_at(tel["media_s"], t)
    assert i == k
    row = tel["frames"][i]
    assert row["t_ns"] == frames[k].eof_ns
    assert row["speed"]["mph"] == pytest.approx(k * dr.MS_TO_MPH, rel=1e-5)
    assert row["speed"]["age_ms"] == 2.0
    assert row["plan"]["a_target"] == pytest.approx(k / 100, rel=1e-5)
    assert row["lead"]["present"] is (k < 20)
    assert row["command"]["na"] == "missing"


@needs_ffmpeg
def test_qlog_and_unlogged_frame(tmp_path):
  seg = tmp_path / "route--0"
  make_segment(seg, log_name="qlog.zst", skip_index=(5,))
  work = tmp_path / "w"
  work.mkdir()
  _, tel, _ = dr.prepare(str(seg), work)
  assert tel["meta"]["log_kind"] == "qlog" and tel["meta"]["sync_ok"]
  assert tel["frames"][5] is None and tel["frames"][6] is not None
  assert any("qlog" in n for n in tel["meta"]["notes"])


@needs_ffmpeg
def test_damaged_video(tmp_path):
  seg = tmp_path / "route--1"
  make_segment(seg)
  (seg / "qcamera.ts").write_bytes(b"\x00" * 1000)
  with pytest.raises(dr.ReplayInputError, match="video"):
    dr.prepare(str(seg), tmp_path)


# ---------------------------------------------------------------- server

@pytest.fixture
def server(tmp_path):
  video = tmp_path / "video.mp4"
  video.write_bytes(bytes(range(256)) * 40)
  (tmp_path / "secret.txt").write_text("secret")
  httpd = dr.make_server({"meta": {"sync_ok": False}, "media_s": [], "frames": []}, video, 0)
  th = threading.Thread(target=httpd.serve_forever, daemon=True)
  th.start()
  yield httpd, video
  httpd.shutdown()
  httpd.server_close()


def req(httpd, method, path, headers=None, host=None):
  port = httpd.server_address[1]
  c = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
  c.putrequest(method, path, skip_host=True)
  c.putheader("Host", host or f"127.0.0.1:{port}")
  for k, v in (headers or {}).items():
    c.putheader(k, v)
  c.endheaders()
  r = c.getresponse()
  body = r.read()
  c.close()
  return r, body


def test_server_binds_localhost_only(server):
  httpd, _ = server
  assert httpd.server_address[0] == "127.0.0.1"


def test_server_fixed_routes(server):
  httpd, _ = server
  r, body = req(httpd, "GET", "/")
  assert r.status == 200 and b"<video" in body
  r, body = req(httpd, "GET", "/telemetry.json")
  assert r.status == 200 and json.loads(body)["meta"]["sync_ok"] is False
  for p in ("/secret.txt", "/../secret.txt", "/video.mp4/../secret.txt", "/%2e%2e/secret.txt", "/etc/passwd", "/index.html/x", "/video.mp4.bak"):
    r, body = req(httpd, "GET", p)
    assert r.status == 404, p
  r, _ = req(httpd, "POST", "/telemetry.json")
  assert r.status == 405
  r, _ = req(httpd, "GET", "/", host="evil.example:80")
  assert r.status == 403
  r, _ = req(httpd, "GET", "/", host=f"localhost:{httpd.server_address[1]}")
  assert r.status == 200


def test_server_video_ranges(server):
  httpd, video = server
  data = video.read_bytes()
  r, body = req(httpd, "GET", "/video.mp4")
  assert r.status == 200 and body == data and r.getheader("Accept-Ranges") == "bytes"
  r, body = req(httpd, "GET", "/video.mp4", {"Range": "bytes=100-199"})
  assert r.status == 206 and body == data[100:200] and r.getheader("Content-Range") == f"bytes 100-199/{len(data)}"
  r, body = req(httpd, "GET", "/video.mp4", {"Range": "bytes=10000-"})
  assert r.status == 206 and body == data[10000:]
  r, body = req(httpd, "GET", "/video.mp4", {"Range": "bytes=-16"})
  assert r.status == 206 and body == data[-16:]
  r, _ = req(httpd, "GET", "/video.mp4", {"Range": f"bytes={len(data)}-"})
  assert r.status == 416 and r.getheader("Content-Range") == f"bytes */{len(data)}"
  r, body = req(httpd, "HEAD", "/video.mp4", {"Range": "bytes=0-9"})
  assert r.status == 206 and body == b"" and r.getheader("Content-Length") == "10"


def test_main_reports_missing_input(tmp_path, capsys):
  assert dr.main([str(tmp_path / "missing"), "--port", "0"]) == 2
  assert "segment directory not found" in capsys.readouterr().err
