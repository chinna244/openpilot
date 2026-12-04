import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import pytest
import zstandard as zstd

from openpilot.cereal import log
from openpilot.tools.drive_replay import c4
from openpilot.tools.drive_replay import drive_replay as dr
from openpilot.tools.drive_replay import remote_agent as agent
from openpilot.tools.drive_replay.tests.test_drive_replay import HAVE_FFMPEG, make_segment, req

ROUTE_A = "0000000a--aaaaaaaaaa"
ROUTE_B = "00000009--bbbbbbbbbb"
SECRET = "SECRETFINGERPRINT_7f3a"
needs_ffmpeg = pytest.mark.skipif(not HAVE_FFMPEG, reason="ffmpeg/ffprobe not available")
needs_shm = pytest.mark.skipif(not (os.path.isdir("/dev/shm") and c4._memory_backed("/dev/shm")), reason="no tmpfs /dev/shm")


def touch_segment(root: Path, name: str, video=True, log="rlog.zst", lock=False, mtime=None):
  d = root / name
  d.mkdir(parents=True)
  if video:
    (d / "qcamera.ts").write_bytes(b"ts")
  if log:
    (d / log).write_bytes(b"log")
  if lock:
    (d / "rlog.lock").write_bytes(b"")
  if mtime is not None:
    os.utime(d, (mtime, mtime))
  return d


@pytest.fixture
def realdata(tmp_path):
  root = tmp_path / "realdata"
  root.mkdir()
  for n in (10, 0, 3, 1):  # segment 2 missing on purpose
    touch_segment(root, f"{ROUTE_A}--{n}", mtime=2_000_000 + n)
  touch_segment(root, f"{ROUTE_A}--4", lock=True, mtime=2_000_100)       # still being recorded
  cam = touch_segment(root, f"{ROUTE_A}--9", mtime=2_000_100)            # camera file still open
  (cam / "qcamera.ts.lock").write_bytes(b"")
  touch_segment(root, f"{ROUTE_A}--5", video=False, mtime=2_000_100)    # no qcamera
  touch_segment(root, f"{ROUTE_A}--6", log=None, mtime=2_000_100)       # no log
  touch_segment(root, f"{ROUTE_B}--0", log="qlog.zst", mtime=1_000_000)
  touch_segment(root, f"{ROUTE_A}--07", mtime=2_000_100)                # non-canonical number
  touch_segment(root, "evil--0", mtime=2_000_100)
  outside = touch_segment(tmp_path, "outside", mtime=2_000_100)
  os.symlink(outside, root / f"{ROUTE_A}--8")                           # symlink out of the root
  return root, parked_params(tmp_path)


def parked_params(tmp_path: Path) -> Path:
  params = tmp_path / "params"
  params.mkdir()
  (params / "IsOffroad").write_bytes(b"1")  # what manager.py's put_bool("IsOffroad", True) stores
  return params


def test_list_groups_sorts_and_filters(realdata):
  root, _ = realdata
  drives = agent.list_drives(str(root))
  assert [d["route"] for d in drives] == [ROUTE_A, ROUTE_B]  # newest first
  assert [s["n"] for s in drives[0]["segments"]] == [0, 1, 3, 10]  # numeric, gaps kept, open/broken excluded
  assert drives[1]["segments"] == [{"n": 0, "log": "qlog"}]


@pytest.mark.parametrize("route,seg", [("evil", 0), ("../x", 0), (ROUTE_A + "/..", 0), (ROUTE_A, -1), (ROUTE_A, 10000),
                                       (ROUTE_A, "01"), (ROUTE_A, "1e3"), (ROUTE_A, "１"), (ROUTE_A.upper(), 0), (None, 0)])
def test_invalid_identifiers_rejected(route, seg):
  with pytest.raises(c4.RemoteError) as e:
    c4.validate_clip_id(route, seg)
  assert e.value.code == "invalid"


def test_segment_dir_containment(realdata):
  root, _ = realdata
  assert agent.segment_dir(str(root), ROUTE_A, 3).endswith(f"{ROUTE_A}--3")
  for route, seg, code in ((ROUTE_A, 8, "not_found"), (ROUTE_A, 2, "not_found"), ("../realdata", 1, "invalid"), (ROUTE_A, "3", "invalid")):
    with pytest.raises(LookupError, match=code):
      agent.segment_dir(str(root), route, seg)


# ---------------------------------------------------------------- transport running the real agent locally

class LocalTransport(c4.SshTransport):
  """Same protocol, but the agent program runs in a local python instead of over SSH."""

  def command(self):
    return [sys.executable, "-B", "-"]


@pytest.fixture
def captured(monkeypatch):
  """Record every byte the agent sends back to the laptop."""
  log = []
  real_popen = subprocess.Popen

  class Tee:
    def __init__(self, f):
      self.f = f

    def __getattr__(self, name):
      return getattr(self.f, name)

    def readline(self, n=-1):
      b = self.f.readline(n)
      log.append(b)
      return b

    def read(self, n=-1):
      b = self.f.read(n)
      log.append(b)
      return b

  def popen(cmd, *a, **k):
    p = real_popen(cmd, *a, **k)
    if cmd == LocalTransport().command():  # only the agent channel; ffmpeg/ffprobe use subprocess too
      p.stdout = Tee(p.stdout)
    return p
  monkeypatch.setattr(c4.subprocess, "Popen", popen)
  return log


def test_ssh_command_is_constant_and_program_carries_validated_json():
  t = c4.SshTransport()
  cmd = t.command()
  assert cmd[:2] == ["ssh", "-T"] and cmd[-2] == "c4" and cmd[-1] == c4.REMOTE_CMD
  assert "PYTHONDONTWRITEBYTECODE=1" in c4.REMOTE_CMD and " -B -" in c4.REMOTE_CMD
  prog = t.program({"op": "video", "route": ROUTE_A, "seg": 3}).decode()
  assert prog.startswith(c4.AGENT_SOURCE)
  call = prog[len(c4.AGENT_SOURCE):].strip()
  assert call.startswith("main(__import__('json').loads(") and ROUTE_A in call


def tree_digest(root: Path):
  out = {}
  for dirpath, dirnames, filenames in os.walk(root):
    for name in dirnames + filenames:
      p = Path(dirpath) / name
      out[str(p.relative_to(root))] = hashlib.sha256(p.read_bytes()).hexdigest() if p.is_file() and not p.is_symlink() else "dir"
  return out


@needs_ffmpeg
def test_agent_sends_only_samples_and_video(tmp_path, captured):
  root = tmp_path / "realdata"
  seg = root / f"{ROUTE_A}--2"
  frames = make_segment(seg)
  # add an event the viewer does not use; it must never reach the laptop
  e = log.Event.new_message()
  e.logMonoTime = frames[0].eof_ns
  e.init("carParams").carFingerprint = SECRET
  raw_events = (seg / "rlog.zst").read_bytes()
  data = zstd.ZstdDecompressor().decompress(raw_events, max_output_size=1 << 26) + e.to_bytes()
  (seg / "rlog.zst").write_bytes(zstd.ZstdCompressor().compress(data))
  raw_log = (seg / "rlog.zst").read_bytes()
  video = (seg / "qcamera.ts").read_bytes()
  parked_params(tmp_path)
  before = tree_digest(root)

  t = LocalTransport(root=str(root), params=str(tmp_path / "params"))
  listing = json.loads(t.request({"op": "list"}))
  assert listing["drives"][0]["segments"] == [{"n": 2, "log": "rlog"}]
  tel = json.loads(t.request({"op": "telemetry", "route": ROUTE_A, "seg": 2}))
  assert tel["log_kind"] == "rlog" and len(tel["log"]["frames"]) == 40
  rebuilt = agent.log_data_from_json(tel["log"])
  assert rebuilt.channels["speed"][3].value["mph"] == pytest.approx(3 * dr.MS_TO_MPH, rel=1e-5)
  sink = tmp_path / "out.ts"
  with open(sink, "wb") as f:
    t.request({"op": "video", "route": ROUTE_A, "seg": 2}, sink=f, max_payload=agent.MAX_VIDEO_BYTES)
  assert sink.read_bytes() == video

  wire = b"".join(captured)
  assert len(wire) > len(video) and video in wire  # the tee really saw the channel
  assert SECRET.encode() not in wire
  assert raw_log[:64] not in wire and raw_log[-64:] not in wire
  assert tree_digest(root) == before  # nothing written on the "device", no __pycache__ either


@pytest.mark.parametrize("offroad", [b"0", None, b"", b"true", b"1\n", b"11", b"\x01"])
def test_agent_refuses_heavy_work_unless_parked(realdata, offroad):
  root, params = realdata
  (params / "IsOffroad").unlink()
  if offroad is not None:
    (params / "IsOffroad").write_bytes(offroad)  # driving, or malformed
  (params / "IsOnroad").write_bytes(b"0")  # not consulted: the deployed manager does not write it
  t = LocalTransport(root=str(root), params=str(params))
  assert json.loads(t.request({"op": "list"}))["onroad"] is True
  for op in ("telemetry", "video"):
    with pytest.raises(c4.RemoteError) as e:
      t.request({"op": op, "route": ROUTE_A, "seg": 0})
    assert e.value.code == "onroad"


def test_agent_works_when_parked(realdata):
  root, params = realdata
  t = LocalTransport(root=str(root), params=str(params))
  assert json.loads(t.request({"op": "list"}))["onroad"] is False
  assert t.request({"op": "video", "route": ROUTE_A, "seg": 0}) == b"ts"
  assert agent.is_parked(str(params))


def test_agent_rejects_open_and_unknown(realdata):
  root, params = realdata
  t = LocalTransport(root=str(root), params=str(params))
  for r, s, code in ((ROUTE_A, 4, "not_found"), (ROUTE_A, 9, "not_found"), (ROUTE_A, 2, "not_found"), ("evil", 0, "invalid"), (ROUTE_A, 8, "not_found")):
    with pytest.raises(c4.RemoteError) as e:
      t.request({"op": "video", "route": r, "seg": s})
    assert e.value.code == code
  with pytest.raises(c4.RemoteError) as e:
    t.request({"op": "shell", "cmd": "id"})
  assert e.value.code == "invalid"


def test_unreachable_transport(tmp_path):
  class Down(c4.SshTransport):
    def command(self):
      return [sys.executable, "-c", "import sys; sys.stdin.read(); sys.stderr.write('ssh: connect to host c4: No route to host')"]
  with pytest.raises(c4.RemoteError) as e:
    Down().request({"op": "list"})
  assert e.value.code == "unavailable" and "No route" in e.value.detail


def test_payload_size_limit(tmp_path):
  class Big(c4.SshTransport):
    def command(self):
      return [sys.executable, "-c", "import sys; sys.stdin.read(); sys.stdout.write('{\"ok\":true,\"size\":999999999}\\n')"]
  with pytest.raises(c4.RemoteError) as e:
    Big().request({"op": "list"}, max_payload=1000)
  assert e.value.code == "too_large"


# ---------------------------------------------------------------- RAM clip library

@pytest.fixture
def shm():
  if not (os.path.isdir("/dev/shm") and c4._memory_backed("/dev/shm")):
    pytest.skip("no tmpfs /dev/shm")
  d = tempfile.mkdtemp(prefix="drive_replay_test_", dir="/dev/shm")
  yield d
  shutil.rmtree(d, ignore_errors=True)


def test_refuses_disk_backed_storage(tmp_path):
  if c4._memory_backed(str(tmp_path)):
    pytest.skip("tmp_path is tmpfs here")
  with pytest.raises(dr.ReplayInputError, match="memory-backed"):
    c4.C4Library(LocalTransport(), shm_root=str(tmp_path))


class CountingTransport(LocalTransport):
  def __init__(self, *a, fail_video=False, delay=0.0, **k):
    super().__init__(*a, **k)
    self.calls = []
    self.fail_video = fail_video
    self.delay = delay
    self.lib = None
    self._lock = threading.Lock()
    self.active = 0
    self.max_active = 0
    self.max_dirs = 0

  def request(self, req, sink=None, max_payload=c4.MAX_JSON_BYTES):
    with self._lock:
      self.calls.append((req.get("op"), req.get("seg")))
      if req.get("op") != "list":
        self.active += 1
        self.max_active = max(self.max_active, self.active)
        if self.lib is not None:
          self.max_dirs = max(self.max_dirs, len(clip_dirs(self.lib)))
    try:
      time.sleep(self.delay)
      if self.fail_video and req.get("op") == "video":
        sink.write(b"partial")
        raise c4.RemoteError("unavailable", "connection closed early")
      return super().request(req, sink, max_payload)
    finally:
      if req.get("op") != "list":
        with self._lock:
          self.active -= 1


@pytest.fixture
def c4_root(tmp_path):
  if not HAVE_FFMPEG:
    pytest.skip("ffmpeg/ffprobe not available")
  root = tmp_path / "realdata"
  for n in (0, 1, 3):
    make_segment(root / f"{ROUTE_A}--{n}")
  return root, parked_params(tmp_path)


def clip_dirs(lib):
  return sorted(p.name for p in lib.dir.iterdir())


def make_lib(c4_root, shm, **kw):
  root, params = c4_root
  lib_kw = {k: kw.pop(k) for k in ("slot_timeout",) if k in kw}
  t = CountingTransport(root=str(root), params=str(params), **kw)
  lib = c4.C4Library(t, shm_root=shm, **lib_kw)
  t.lib = lib
  return lib


def test_library_prepares_bounded_and_refcounted(c4_root, shm):
  lib = make_lib(c4_root, shm)
  try:
    a = lib.acquire(ROUTE_A, "0")
    tel = json.loads(a.telemetry)
    assert tel["meta"]["sync_ok"] and tel["meta"]["route"] == ROUTE_A and tel["meta"]["segment"] == 0
    assert a.mp4.is_file() and str(a.mp4).startswith(shm) and not (a.dir / "qcamera.ts").exists()
    b = lib.acquire(ROUTE_A, 1)
    lib.release(b)
    c = lib.acquire(ROUTE_A, 3)  # needs a slot: evicts unreferenced clip 1, never the held clip 0
    assert not b.dir.exists() and a.mp4.is_file() and len(clip_dirs(lib)) == 2
    n = len(lib.transport.calls)
    lib.release(lib.acquire(ROUTE_A, 3))  # cached: no remote work
    assert len(lib.transport.calls) == n
    lib.release(a)
    lib.release(c)
    assert lib.transport.max_dirs <= 2  # workspaces seen during every C4 request, incl. the in-flight one
  finally:
    lib.close()
  assert not Path(lib.dir).exists()


def test_library_waits_when_all_slots_are_streaming(c4_root, shm):
  lib = make_lib(c4_root, shm, slot_timeout=0.3)
  try:
    a, b = lib.acquire(ROUTE_A, 0), lib.acquire(ROUTE_A, 1)
    with pytest.raises(c4.RemoteError) as e:  # both held: no eviction, no third workspace
      lib.acquire(ROUTE_A, 3)
    assert e.value.code == "busy" and len(clip_dirs(lib)) == 2 and a.mp4.is_file() and b.mp4.is_file()
    assert lib._pending == {}  # the failed reservation left nothing behind
    lib.slot_timeout = 30
    threading.Timer(0.3, lib.release, (a,)).start()
    c = lib.acquire(ROUTE_A, 3)  # proceeds once clip 0 is released
    assert not a.dir.exists() and b.mp4.is_file() and c.mp4.is_file()
    lib.release(b)
    lib.release(c)
  finally:
    lib.close()


def test_library_serializes_different_keys(c4_root, shm):
  lib = make_lib(c4_root, shm, delay=0.1)
  try:
    errors = []

    def use(seg):
      try:
        lib.release(lib.acquire(ROUTE_A, seg))
      except Exception as e:  # pragma: no cover - reported below
        errors.append(e)
    threads = [threading.Thread(target=use, args=(s,)) for s in (0, 1, 3, 0, 1)]
    for th in threads:
      th.start()
    for th in threads:
      th.join(60)
    assert errors == []
    assert lib.transport.max_active == 1  # one C4 preparation at a time
    assert lib.transport.max_dirs <= 2 and len(clip_dirs(lib)) <= 2
    assert lib._pending == {}
  finally:
    lib.close()


@needs_shm
def test_library_holds_preparation_slot_until_clip_is_cached(shm, monkeypatch):
  """A different key may start immediately after preparation unlocks."""
  lib = c4.C4Library(shm_root=shm)
  first_unlock = threading.Event()
  second_unlock = threading.Event()
  workspace_counts = []

  class ScheduledLock:
    def __init__(self):
      self.lock = threading.Lock()
      self.entries = 0

    def __enter__(self):
      self.lock.acquire()
      self.entries += 1

    def __exit__(self, *_):
      order = self.entries
      self.lock.release()
      if order == 1:
        first_unlock.set()
        assert second_unlock.wait(10)
      else:
        second_unlock.set()

  def prepare(key):
    clip = c4.Clip(key, Path(tempfile.mkdtemp(dir=lib.dir)))
    workspace_counts.append(len(clip_dirs(lib)))
    return clip

  monkeypatch.setattr(lib, "_prepare", prepare)
  lib.release(lib.acquire(ROUTE_A, 0))
  monkeypatch.setattr(lib, "_prep", ScheduledLock())
  acquired = []
  one = threading.Thread(target=lambda: acquired.append(lib.acquire(ROUTE_A, 1)))
  two = threading.Thread(target=lambda: acquired.append(lib.acquire(ROUTE_A, 3)))
  try:
    one.start()
    assert first_unlock.wait(10)
    two.start()
    one.join(15)
    two.join(15)
    assert not one.is_alive() and not two.is_alive()
    assert len(acquired) == 2 and max(workspace_counts) == 2
  finally:
    second_unlock.set()
    for clip in acquired:
      lib.release(clip)
    lib.close()


def test_library_dedups_concurrent_prepare(c4_root, shm):
  lib = make_lib(c4_root, shm, delay=0.2)
  try:
    got = []
    threads = [threading.Thread(target=lambda: got.append(lib.acquire(ROUTE_A, 1))) for _ in range(4)]
    for th in threads:
      th.start()
    for th in threads:
      th.join(30)
    assert len(got) == 4 and len({id(c) for c in got}) == 1
    assert lib.transport.calls.count(("telemetry", 1)) == 1 and lib.transport.calls.count(("video", 1)) == 1
    for c in got:
      lib.release(c)
  finally:
    lib.close()


def test_library_failure_cleans_up_and_retries(c4_root, shm):
  lib = make_lib(c4_root, shm, fail_video=True)
  try:
    with pytest.raises(c4.RemoteError):
      lib.acquire(ROUTE_A, 0)
    assert clip_dirs(lib) == [] and lib._pending == {}  # partial video removed, no cached failure
    lib.transport.fail_video = False
    clip = lib.acquire(ROUTE_A, 0)  # retry works
    assert json.loads(clip.telemetry)["meta"]["sync_ok"]
    lib.release(clip)
  finally:
    lib.close()


def test_invalid_id_never_reaches_transport(c4_root, shm):
  root, params = c4_root
  lib = c4.C4Library(CountingTransport(root=str(root), params=str(params)), shm_root=shm)
  try:
    for route, seg in (("../etc", "0"), (ROUTE_A, "00"), (ROUTE_A + ";id", "1")):
      with pytest.raises(c4.RemoteError):
        lib.acquire(route, seg)
    assert lib.transport.calls == []
  finally:
    lib.close()


# ---------------------------------------------------------------- HTTP in C4 mode

@pytest.fixture
def c4_server(c4_root, shm):
  root, params = c4_root
  lib = c4.C4Library(CountingTransport(root=str(root), params=str(params)), shm_root=shm)
  httpd = dr.make_c4_server(lib, 0)
  th = threading.Thread(target=httpd.serve_forever, daemon=True)
  th.start()
  yield httpd, lib, params
  httpd.shutdown()
  httpd.server_close()
  lib.close()


def test_http_c4_mode(c4_server):
  httpd, _, params = c4_server
  assert httpd.server_address[0] == "127.0.0.1"
  r, body = req(httpd, "GET", "/mode.json")
  assert json.loads(body) == {"mode": "c4"}
  r, body = req(httpd, "GET", "/api/drives")
  assert r.status == 200 and r.getheader("Cache-Control") == "no-store"
  assert json.loads(body) == {"onroad": False, "drives": [{"route": ROUTE_A, "mtime": json.loads(body)["drives"][0]["mtime"],
                                                           "segments": [0, 1, 3]}]}
  r, body = req(httpd, "GET", f"/api/clip/{ROUTE_A}/1/telemetry.json")
  tel = json.loads(body)
  assert r.status == 200 and tel["meta"]["sync_ok"] and tel["meta"]["segment"] == 1 and len(tel["frames"]) == 40
  r, body = req(httpd, "GET", f"/api/clip/{ROUTE_A}/1/video.mp4", {"Range": "bytes=0-99"})
  assert r.status == 206 and len(body) == 100 and r.getheader("Content-Range").startswith("bytes 0-99/")
  for path, code in ((f"/api/clip/{ROUTE_A}/2/telemetry.json", 404), ("/api/clip/evil/1/telemetry.json", 400),
                     ("/api/clip/%2e%2e/1/telemetry.json", 400), (f"/api/clip/{ROUTE_A}/01/telemetry.json", 400),
                     (f"/api/clip/{ROUTE_A}/1/rlog.zst", 404), ("/telemetry.json", 404), ("/video.mp4", 404),
                     (f"/api/clip/{ROUTE_A}/../../1/video.mp4", 404)):
    r, _ = req(httpd, "GET", path)
    assert r.status == code, path
  r, _ = req(httpd, "POST", "/api/drives")
  assert r.status == 405
  r, _ = req(httpd, "GET", "/api/drives", host="evil.example")
  assert r.status == 403
  (params / "IsOffroad").write_bytes(b"0")  # car started
  r, body = req(httpd, "GET", f"/api/clip/{ROUTE_A}/3/telemetry.json")
  assert r.status == 409 and json.loads(body)["error"] == "onroad"
  assert json.loads(req(httpd, "GET", "/api/drives")[1])["onroad"] is True


def test_http_head_prefetch_warms_cache(c4_server):
  httpd, lib, _ = c4_server
  r, body = req(httpd, "HEAD", f"/api/clip/{ROUTE_A}/3/telemetry.json")
  assert r.status == 200 and body == b"" and int(r.getheader("Content-Length")) > 0
  n = len(lib.transport.calls)
  r, body = req(httpd, "GET", f"/api/clip/{ROUTE_A}/3/telemetry.json")  # rollover: served from the warmed clip
  assert r.status == 200 and json.loads(body)["meta"]["segment"] == 3 and len(lib.transport.calls) == n


def test_http_c4_unavailable(shm):
  class Down(c4.SshTransport):
    def command(self):
      return [sys.executable, "-c", "import sys; sys.stdin.read(); sys.exit(255)"]
  lib = c4.C4Library(Down(), shm_root=shm)
  httpd = dr.make_c4_server(lib, 0)
  th = threading.Thread(target=httpd.serve_forever, daemon=True)
  th.start()
  try:
    r, body = req(httpd, "GET", "/api/drives")
    assert r.status == 502 and json.loads(body)["error"] == "unavailable"
  finally:
    httpd.shutdown()
    httpd.server_close()
    lib.close()


def test_local_mode_has_no_c4_routes(tmp_path):
  video = tmp_path / "v.mp4"
  video.write_bytes(b"x" * 10)
  httpd = dr.make_server({"meta": {"sync_ok": False}, "media_s": [], "frames": []}, video, 0)
  th = threading.Thread(target=httpd.serve_forever, daemon=True)
  th.start()
  try:
    assert json.loads(req(httpd, "GET", "/mode.json")[1]) == {"mode": "local"}
    assert req(httpd, "GET", "/api/drives")[0].status == 404
    assert req(httpd, "GET", f"/api/clip/{ROUTE_A}/1/telemetry.json")[0].status == 404
  finally:
    httpd.shutdown()
    httpd.server_close()


def test_cli_modes(capsys):
  with pytest.raises(SystemExit):
    dr.main(["--c4", "/some/dir"])
  with pytest.raises(SystemExit):
    dr.main([])


def test_page_has_c4_controls():
  page = dr.HTML_PATH.read_text()
  for el_id in ("c4-bar", "drive", "segment", "play-drive", "prev-seg", "next-seg", "retry", "c4-status"):
    assert f'id="{el_id}"' in page, el_id
  assert 'src="/video.mp4"' not in page  # the source is chosen per mode
