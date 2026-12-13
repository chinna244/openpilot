#!/usr/bin/env python3
"""Local browser viewer for one recorded openpilot segment (road video + log).

Usage:
  python -m openpilot.tools.drive_replay.drive_replay /path/to/<route>--<n> [--port 8765]

Reads qcamera.ts plus rlog.zst (preferred) or qlog.zst from one segment directory, read-only.
  python -m openpilot.tools.drive_replay.drive_replay --c4 [--port 8765]

Binds to 127.0.0.1 only. Local mode serves /, /mode.json, /video.mp4 and /telemetry.json; --c4 mode (c4.py)
serves /, /mode.json, /api/drives and /api/clip/<route>/<seg>/{telemetry.json,video.mp4}.
"""
import argparse
import bisect
import itertools
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass, field
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from openpilot.tools.drive_replay.remote_agent import (  # noqa: F401 - re-exported for callers and tests
  CHANNEL_SERVICES, ENCODE_IDX_SERVICE, LOG_CANDIDATES, MS_TO_MPH, VIDEO_FILE, FrameIdx, LogData, Sample, collect_log,
  decode_log, extract_sample)

NS_PER_S = 1_000_000_000
TS_TICKS_PER_S = 90_000
PTS_WRAP = 1 << 33  # MPEG-TS PTS is a 33-bit counter
TICK_TOLERANCE = 1  # rounding slack when matching TS PTS to encode index EOF
MEDIA_DELTA_TOLERANCE_S = 0.0015  # remuxed MP4 frame spacing must match the TS within this
MIN_MATCHED_FRACTION = 0.9

BIND_HOST = "127.0.0.1"
HTML_PATH = Path(__file__).with_name("index.html")


class ReplayInputError(Exception):
  """Readable, user-facing input problem."""


# ---------------------------------------------------------------- input discovery

@dataclass
class SegmentInputs:
  segment_dir: Path
  video_path: Path
  log_path: Path
  log_kind: str  # "rlog" or "qlog"


def find_segment_inputs(segment_dir: str | os.PathLike) -> SegmentInputs:
  seg = Path(segment_dir).expanduser()
  if not seg.is_dir():
    raise ReplayInputError(f"segment directory not found: {seg}")
  video = seg / VIDEO_FILE
  if not video.is_file():
    hint = " (fcamera.hevc found, but only qcamera.ts is supported in this version)" if (seg / "fcamera.hevc").is_file() else ""
    raise ReplayInputError(f"no {VIDEO_FILE} in {seg}{hint}")
  for name, kind in LOG_CANDIDATES:
    p = seg / name
    if p.is_file():
      return SegmentInputs(seg.resolve(), video.resolve(), p.resolve(), kind)
  raise ReplayInputError(f"no rlog or qlog in {seg}")


# ---------------------------------------------------------------- log decoding

def read_log(path: Path) -> LogData:
  try:
    data = decode_log(str(path))
  except Exception as e:
    raise ReplayInputError(f"could not decode log {path.name}: {type(e).__name__}: {e}") from e
  if not data.frames and not any(data.channels.values()):
    raise ReplayInputError(f"log {path.name} has no usable events")
  return data


# ---------------------------------------------------------------- staleness

def stale_limit_ns(service: str, log_kind: str) -> int:
  """Max sample age before it is shown as stale: 2.5 expected periods (+50 ms) for this log type."""
  from openpilot.cereal.services import SERVICE_LIST
  s = SERVICE_LIST[service]
  period = 1.0 / s.frequency
  if log_kind == "qlog" and s.decimation:
    period *= s.decimation
  return int((2.5 * period + 0.05) * NS_PER_S)


def resolve(samples: list[Sample], times: list[int], t_ns: int, max_age_ns: int) -> dict:
  """Latest sample at or before t_ns. The newest sample being invalid, missing or too old -> unavailable."""
  i = bisect.bisect_right(times, t_ns) - 1
  if i < 0:
    return {"na": "missing"}
  s = samples[i]
  age = t_ns - s.t_ns
  if not s.valid:
    return {"na": "invalid", "age_ms": round(age / 1e6, 1)}
  if age > max_age_ns:
    return {"na": "stale", "age_ms": round(age / 1e6, 1)}
  return {**s.value, "t_ns": s.t_ns, "age_ms": round(age / 1e6, 1)}


# ---------------------------------------------------------------- video timing

def eof_to_ts_ticks(eof_ns: int) -> int:
  """Same conversion loggerd uses: timestampEof/1000 us, rescaled to 1/90000 with round-half-away."""
  us = eof_ns // 1000
  return (us * 9 + 50) // 100


@dataclass
class FrameSync:
  ok: bool
  reason: str = ""
  media_s: list[float] = field(default_factory=list)  # browser media time of each MP4 frame
  frame_ns: list[int | None] = field(default_factory=list)  # log monotonic time (EOF) of the same frame
  matched: int = 0


def _wrap_diff(a: int, b: int) -> int:
  d = (a - b) % PTS_WRAP
  return d - PTS_WRAP if d >= PTS_WRAP // 2 else d


def build_frame_sync(frames: list[FrameIdx], src_pts: list[int | None], out_media_s: list[float | None]) -> FrameSync:
  """Associate each frame of the served MP4 with its encode-index EOF time.

  frames: encode index entries for this camera file, in log order.
  src_pts: PTS of each packet in qcamera.ts (1/90000 ticks).
  out_media_s: presentation time of each packet in the remuxed MP4, as the browser sees it.
  loggerd writes each TS packet with PTS = timestampEof/1000 us rescaled to 1/90000, so a frame matches only when its
  raw PTS equals that value mod 2^33 (+/- TICK_TOLERANCE). No other clock offset is accepted.
  """
  if not frames:
    return FrameSync(False, f"log has no {ENCODE_IDX_SERVICE} events")
  if not src_pts or any(p is None for p in src_pts):
    return FrameSync(False, "video has no usable frame timestamps")
  if len(out_media_s) != len(src_pts) or any(m is None for m in out_media_s):
    return FrameSync(False, "remuxed video frame count differs from source")
  if any(b.eof_ns <= a.eof_ns for a, b in itertools.pairwise(frames)):
    return FrameSync(False, "encode index timestamps are not increasing")

  # unwrap the 33-bit counter relative to the first packet, then use presentation order in both files
  src = sorted(src_pts[0] + _wrap_diff(p, src_pts[0]) for p in src_pts)
  media = sorted(out_media_s)

  # the remux must preserve frame spacing exactly (it only shifts the start)
  for k in range(1, len(src)):
    d_src = _wrap_diff(src[k], src[0]) / TS_TICKS_PER_S
    if abs((media[k] - media[0]) - d_src) > MEDIA_DELTA_TOLERANCE_S:
      return FrameSync(False, "remuxed video timing does not match source timing")

  # raw PTS and EOF share one clock (no offset): compare in the wrapped 33-bit domain, +/- rounding tolerance only
  eof_ticks = [eof_to_ts_ticks(f.eof_ns) % PTS_WRAP for f in frames]
  by_tick = {t: j for j, t in enumerate(eof_ticks)}
  frame_ns: list[int | None] = []
  last_j = -1
  matched = 0
  for p in src:
    target = p % PTS_WRAP
    j = next((by_tick[(target + e) % PTS_WRAP] for e in (0, -TICK_TOLERANCE, TICK_TOLERANCE)
              if (target + e) % PTS_WRAP in by_tick), None)
    if j is None or j <= last_j:
      frame_ns.append(None)
      continue
    last_j = j
    matched += 1
    frame_ns.append(frames[j].eof_ns)

  if matched < 2 or matched < MIN_MATCHED_FRACTION * len(src):
    return FrameSync(False, f"only {matched}/{len(src)} video frames match the encode index")
  return FrameSync(True, "", media, frame_ns, matched)


# ---------------------------------------------------------------- ffmpeg helpers (read-only on inputs)

def _require_tool(name: str) -> str:
  path = shutil.which(name)
  if path is None:
    raise ReplayInputError(f"{name} not found on PATH")
  return path


def probe_packets(path: Path, raw_ticks: bool) -> list:
  ffprobe = _require_tool("ffprobe")
  cmd = [ffprobe, "-v", "error", "-select_streams", "v:0", "-show_entries", "stream=time_base:packet=pts,pts_time",
         "-of", "json", str(path)]
  res = subprocess.run(cmd, capture_output=True, text=True, timeout=120, check=False)
  if res.returncode != 0:
    raise ReplayInputError(f"could not read video {path.name}: {res.stderr.strip()[:300] or 'ffprobe failed'}")
  info = json.loads(res.stdout or "{}")
  streams = info.get("streams") or []
  packets = info.get("packets") or []
  if not streams or not packets:
    raise ReplayInputError(f"video {path.name} has no video frames")
  if raw_ticks:
    if streams[0].get("time_base") != f"1/{TS_TICKS_PER_S}":
      return [None] * len(packets)
    return [int(p["pts"]) if str(p.get("pts", "")).lstrip("-").isdigit() else None for p in packets]
  out = []
  for p in packets:
    try:
      out.append(float(p["pts_time"]))
    except (KeyError, ValueError):
      out.append(None)
  return out


def remux_to_mp4(src: Path, out_dir: Path) -> Path:
  ffmpeg = _require_tool("ffmpeg")
  out = out_dir / "video.mp4"
  cmd = [ffmpeg, "-nostdin", "-v", "error", "-i", str(src), "-map", "0:v:0", "-c", "copy", "-movflags", "+faststart", "-y", str(out)]
  res = subprocess.run(cmd, capture_output=True, text=True, timeout=300, check=False)
  if res.returncode != 0 or not out.is_file() or out.stat().st_size == 0:
    raise ReplayInputError(f"could not remux {src.name} for the browser: {res.stderr.strip()[:300] or 'ffmpeg failed'}")
  return out


# ---------------------------------------------------------------- telemetry

def build_telemetry(log: LogData, sync: FrameSync, log_kind: str) -> dict:
  notes = list(log.warnings)
  if log_kind == "qlog":
    notes.append("qlog: decimated samples (speed/command/alert ~10 Hz, lead ~4 Hz, plan ~2 Hz); gaps show as unavailable")
  meta = {"log_kind": log_kind, "notes": notes, "sync_ok": sync.ok, "sync_reason": sync.reason,
          "video_frames": len(sync.media_s), "matched_frames": sync.matched,
          "frame_time": "encode index timestampEof (log monotonic clock)"}
  if not sync.ok:
    return {"meta": meta, "media_s": [], "frames": []}

  tables = {}
  for ch, service in CHANNEL_SERVICES.items():
    samples = log.channels[ch]
    tables[ch] = (samples, [s.t_ns for s in samples], stale_limit_ns(service, log_kind))
    if not samples:
      notes.append(f"{service} not in log; {ch} unavailable")

  t0 = next(t for t in sync.frame_ns if t is not None)
  rows = []
  for t in sync.frame_ns:
    if t is None:
      rows.append(None)  # frame not in encode index: no synchronized values
      continue
    row = {"t_ns": t, "t_rel_s": round((t - t0) / NS_PER_S, 3)}
    for ch, (samples, times, limit) in tables.items():
      row[ch] = resolve(samples, times, t, limit)
    rows.append(row)
  return {"meta": meta, "media_s": sync.media_s, "frames": rows}


FRAME_EPS_S = 0.002  # keep in sync with FRAME_EPS in index.html
END_SLACK_S = 0.1    # keep in sync with END_SLACK in index.html


def frame_at(media_s: list[float], t: float) -> int:
  """Index of the frame presented at media time t (same rule as frameAt() in index.html); -1 if none."""
  if not media_s or not (t >= media_s[0] - FRAME_EPS_S) or t > media_s[-1] + END_SLACK_S:
    return -1
  return bisect.bisect_right(media_s, t + FRAME_EPS_S) - 1


def prepare(segment_dir: str, work_dir: Path) -> tuple[SegmentInputs, dict, Path]:
  inputs = find_segment_inputs(segment_dir)
  log = read_log(inputs.log_path)
  src_pts = probe_packets(inputs.video_path, raw_ticks=True)
  mp4 = remux_to_mp4(inputs.video_path, work_dir)
  out_media = probe_packets(mp4, raw_ticks=False)
  sync = build_frame_sync(log.frames, src_pts, out_media)
  return inputs, build_telemetry(log, sync, inputs.log_kind), mp4


# ---------------------------------------------------------------- HTTP server

_RANGE_RE = re.compile(r"^bytes=(\d*)-(\d*)$")


def parse_range(header: str | None, size: int) -> tuple[int, int] | str | None:
  """Returns (start, end) inclusive, None for no/ignored range, or 'invalid' for an unsatisfiable range."""
  if not header:
    return None
  m = _RANGE_RE.match(header.strip())
  if not m:
    return None  # multi-range or malformed: serve the whole file
  a, b = m.groups()
  if a == "" and b == "":
    return "invalid"
  if a == "":
    n = int(b)
    if n == 0:
      return "invalid"
    return max(0, size - n), size - 1
  start = int(a)
  end = min(int(b), size - 1) if b else size - 1
  if start >= size or end < start:
    return "invalid"
  return start, end


_CLIP_RE = re.compile(r"^/api/clip/([^/]{1,64})/([0-9]{1,4})/(telemetry\.json|video\.mp4)$")
_C4_HTTP_STATUS = {"invalid": HTTPStatus.BAD_REQUEST, "not_found": HTTPStatus.NOT_FOUND, "onroad": HTTPStatus.CONFLICT,
                   "busy": HTTPStatus.SERVICE_UNAVAILABLE}


def make_handler(page: bytes, port_ref: list[int], telemetry: bytes | None = None, video_path: Path | None = None, library=None):
  """Local mode: telemetry + video_path. C4 mode: library (c4.C4Library). Only fixed routes are served."""
  mode = json.dumps({"mode": "c4" if library is not None else "local"}).encode()

  class Handler(BaseHTTPRequestHandler):
    server_version = "drive-replay"
    sys_version = ""

    def log_message(self, format, *args):  # noqa: A002 - stdlib signature
      pass

    def _host_ok(self) -> bool:
      # reject requests addressed to any other host name (DNS rebinding)
      host = (self.headers.get("Host") or "").lower()
      return host in (f"127.0.0.1:{port_ref[0]}", f"localhost:{port_ref[0]}")

    def _send(self, code: int, body: bytes, ctype: str, extra: dict | None = None):
      self.send_response(code)
      self.send_header("Content-Type", ctype)
      self.send_header("Content-Length", str(len(body)))
      self.send_header("Cache-Control", "no-store")
      self.send_header("X-Content-Type-Options", "nosniff")
      for k, v in (extra or {}).items():
        self.send_header(k, v)
      self.end_headers()
      if self.command != "HEAD":
        self.wfile.write(body)

    def _route(self):
      if not self._host_ok():
        return self._send(HTTPStatus.FORBIDDEN, b"forbidden host\n", "text/plain")
      path = self.path.split("?", 1)[0]
      if path in ("/", "/index.html"):
        return self._send(HTTPStatus.OK, page, "text/html; charset=utf-8",
                          {"Content-Security-Policy": "default-src 'self'; script-src 'unsafe-inline'; style-src 'unsafe-inline'"})
      if path == "/mode.json":
        return self._send(HTTPStatus.OK, mode, "application/json")
      if library is None:
        if path == "/telemetry.json":
          return self._send(HTTPStatus.OK, telemetry, "application/json")
        if path == "/video.mp4":
          return self._video(video_path)
      else:
        if path == "/api/drives":
          return self._drives()
        m = _CLIP_RE.match(path)
        if m:
          return self._clip(*m.groups())
      return self._send(HTTPStatus.NOT_FOUND, b"not found\n", "text/plain")

    def _json_error(self, code, error: str, detail: str = ""):
      self._send(code, json.dumps({"error": error, "detail": detail}).encode(), "application/json")

    def _drives(self):
      from openpilot.tools.drive_replay.c4 import RemoteError
      try:
        body = json.dumps(library.drives()).encode()
      except RemoteError as e:
        return self._json_error(HTTPStatus.BAD_GATEWAY, "unavailable", e.detail or e.code)
      self._send(HTTPStatus.OK, body, "application/json")

    def _clip(self, route: str, seg: str, what: str):
      from openpilot.tools.drive_replay.c4 import RemoteError
      try:
        clip = library.acquire(route, seg)
      except RemoteError as e:
        return self._json_error(_C4_HTTP_STATUS.get(e.code, HTTPStatus.BAD_GATEWAY), e.code, e.detail)
      try:  # the reference keeps the clip's RAM files alive until this response is done
        if what == "telemetry.json":
          self._send(HTTPStatus.OK, clip.telemetry, "application/json")
        else:
          self._video(clip.mp4)
      finally:
        library.release(clip)

    def _video(self, video_path: Path):
      size = video_path.stat().st_size
      rng = parse_range(self.headers.get("Range"), size)
      if rng == "invalid":
        return self._send(HTTPStatus.REQUESTED_RANGE_NOT_SATISFIABLE, b"", "video/mp4", {"Content-Range": f"bytes */{size}"})
      start, end = rng if rng else (0, size - 1)
      length = end - start + 1
      self.send_response(HTTPStatus.PARTIAL_CONTENT if rng else HTTPStatus.OK)
      self.send_header("Content-Type", "video/mp4")
      self.send_header("Accept-Ranges", "bytes")
      self.send_header("Content-Length", str(length))
      self.send_header("Cache-Control", "no-store")
      if rng:
        self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
      self.end_headers()
      if self.command == "HEAD":
        return
      with open(video_path, "rb") as f:
        f.seek(start)
        remaining = length
        try:
          while remaining > 0:
            chunk = f.read(min(1 << 16, remaining))
            if not chunk:
              break
            self.wfile.write(chunk)
            remaining -= len(chunk)
        except (BrokenPipeError, ConnectionResetError):
          pass  # browser cancelled the request while seeking

    def do_GET(self):
      self._safe_route()

    def do_HEAD(self):  # C4 mode: HEAD on a clip's telemetry warms the RAM cache without sending the JSON
      self._safe_route()

    def _safe_route(self):
      try:
        self._route()
      except (BrokenPipeError, ConnectionResetError):
        pass  # the browser gave up on the request (aborted prefetch or seek); nothing to report

    def _not_allowed(self):
      self._send(HTTPStatus.METHOD_NOT_ALLOWED, b"method not allowed\n", "text/plain", {"Allow": "GET, HEAD"})

    do_POST = do_PUT = do_DELETE = do_PATCH = do_OPTIONS = _not_allowed

  return Handler


def _serve(port: int, **kwargs) -> ThreadingHTTPServer:
  port_ref = [port]
  httpd = ThreadingHTTPServer((BIND_HOST, port), make_handler(HTML_PATH.read_bytes(), port_ref, **kwargs))
  httpd.daemon_threads = True
  port_ref[0] = httpd.server_address[1]
  return httpd


def make_server(telemetry: dict, video_path: Path, port: int = 0) -> ThreadingHTTPServer:
  return _serve(port, telemetry=json.dumps(telemetry, separators=(",", ":")).encode(), video_path=video_path)


def make_c4_server(library, port: int = 0) -> ThreadingHTTPServer:
  return _serve(port, library=library)


def _run(httpd: ThreadingHTTPServer) -> None:
  print(f"open http://{BIND_HOST}:{httpd.server_address[1]}/   (Ctrl+C to stop)", flush=True)
  try:
    httpd.serve_forever()
  except KeyboardInterrupt:
    pass
  finally:
    httpd.server_close()


def main_c4(port: int) -> int:
  from openpilot.tools.drive_replay.c4 import C4Library
  try:
    library = C4Library()
  except ReplayInputError as e:
    print(f"drive_replay: error: {e}", file=sys.stderr)
    return 2
  try:
    try:
      httpd = make_c4_server(library, port)
    except OSError as e:
      print(f"drive_replay: error: cannot listen on {BIND_HOST}:{port}: {e}", file=sys.stderr)
      return 2
    print("C4 mode: drives are read over `ssh c4`; video is kept in RAM (/dev/shm) only and removed on exit")
    _run(httpd)
  finally:
    library.close()
  return 0


def main(argv: list[str] | None = None) -> int:
  ap = argparse.ArgumentParser(description="Browse recorded segments: road video + speed, lead, plan and command.")
  ap.add_argument("segment_dir", nargs="?", help="local segment directory containing qcamera.ts and rlog.zst or qlog.zst")
  ap.add_argument("--c4", action="store_true", help="browse completed drives stored on the C4 (via `ssh c4`)")
  ap.add_argument("--port", type=int, default=8765, help="localhost port (0 = any free port)")
  ap.add_argument("--at", type=float, nargs="+", metavar="SEC",
                  help="print the values the page shows at these video times (seconds) as JSON, then exit without serving")
  args = ap.parse_args(argv)
  if args.c4:
    if args.segment_dir or args.at:
      ap.error("--c4 does not take a segment directory or --at")
    return main_c4(args.port)
  if not args.segment_dir:
    ap.error("give a segment directory, or --c4")

  with tempfile.TemporaryDirectory(prefix="drive_replay_") as tmp:
    try:
      inputs, telemetry, mp4 = prepare(args.segment_dir, Path(tmp))
    except ReplayInputError as e:
      print(f"drive_replay: error: {e}", file=sys.stderr)
      return 2
    if args.at:
      for t in args.at:
        k = frame_at(telemetry["media_s"], t)
        print(json.dumps({"video_s": t, "frame": k, "frame_media_s": telemetry["media_s"][k] if k >= 0 else None,
                          "values": telemetry["frames"][k] if k >= 0 else None, "sync_ok": telemetry["meta"]["sync_ok"]}))
      return 0
    try:
      httpd = make_server(telemetry, mp4, args.port)
    except OSError as e:
      print(f"drive_replay: error: cannot listen on {BIND_HOST}:{args.port}: {e}", file=sys.stderr)
      return 2
    meta = telemetry["meta"]
    print(f"log: {inputs.log_path.name} ({inputs.log_kind}), video: {inputs.video_path.name}")
    sync_text = "ok" if meta["sync_ok"] else f"UNAVAILABLE - {meta['sync_reason']}"
    print(f"sync: {sync_text} ({meta['matched_frames']}/{meta['video_frames']} frames matched)")
    for n in meta["notes"]:
      print(f"note: {n}")
    _run(httpd)
  return 0


if __name__ == "__main__":
  sys.exit(main())
