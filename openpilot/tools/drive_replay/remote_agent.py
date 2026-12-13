"""Log sample extraction shared by local mode and the C4 agent.

This file is imported on the laptop, and its source is also sent over SSH stdin to the C4 and run there with a
generated call to main(...) appended (see c4.py). It must stay stdlib-only at import time, write no files, and only
read: segment directory listings, the IsOffroad param, the selected log (decoded on-device) and qcamera.ts.
Raw log bytes never leave the device; only extracted samples are printed.
"""
import json
import math
import os
import re
import stat
import sys
import warnings
from dataclasses import dataclass, field

MS_TO_MPH = 1.0 / 0.44704
ROOT = "/data/media/0/realdata"
PARAMS_DIR = "/data/params/d"
VIDEO_FILE = "qcamera.ts"
LOCK_FILES = ("rlog.lock", "qcamera.ts.lock")  # loggerd / video_writer remove these when the files are closed
LOG_CANDIDATES = (("rlog.zst", "rlog"), ("rlog", "rlog"), ("rlog.bz2", "rlog"),
                  ("qlog.zst", "qlog"), ("qlog", "qlog"), ("qlog.bz2", "qlog"))
ENCODE_IDX_SERVICE = "qNarrowRoadEncodeIdx"  # encode index that belongs to qcamera.ts
CHANNEL_SERVICES = {"speed": "carState", "lead": "radarState", "plan": "longitudinalPlan", "command": "carControl",
                    "alert": "selfdriveState"}
# loggerd route names: "%08x--<10 hex>" (older: date--time)
ROUTE_RE = re.compile(r"^(?:[0-9a-f]{8}--[0-9a-f]{10}|\d{4}-\d{2}-\d{2}--\d{2}-\d{2}-\d{2})$")
SEGMENT_DIR_RE = re.compile(r"^(?P<route>[0-9a-f]{8}--[0-9a-f]{10}|\d{4}-\d{2}-\d{2}--\d{2}-\d{2}-\d{2})--(?P<seg>0|[1-9]\d{0,3})$")
MAX_SEGMENT = 9999
MAX_VIDEO_BYTES = 64 << 20


# ---------------------------------------------------------------- sample extraction

@dataclass
class Sample:
  t_ns: int
  valid: bool
  value: dict | None = None


@dataclass
class FrameIdx:
  sof_ns: int
  eof_ns: int
  segment_id: int
  frame_id: int


@dataclass
class LogData:
  channels: dict = field(default_factory=lambda: {k: [] for k in CHANNEL_SERVICES})
  frames: list = field(default_factory=list)
  warnings: list = field(default_factory=list)


def _finite(*xs) -> bool:
  return all(isinstance(x, (int, float)) and math.isfinite(x) for x in xs)


def extract_sample(which: str, evt):
  """Convert one decoded event into a (channel, Sample). evt.valid False or non-finite values -> invalid sample."""
  t = int(evt.logMonoTime)
  ok = bool(evt.valid)
  if which == "carState":
    v = float(evt.carState.vEgo)
    ok = ok and _finite(v)
    return "speed", Sample(t, ok, {"mph": v * MS_TO_MPH} if ok else None)
  if which == "radarState":
    lead = evt.radarState.leadOne
    if not ok:
      return "lead", Sample(t, False)
    if not lead.present:
      return "lead", Sample(t, True, {"present": False})
    d = float(lead.dRel)
    ok = _finite(d) and d >= 0.0
    return "lead", Sample(t, ok, {"present": True, "dist_m": d} if ok else None)
  if which == "longitudinalPlan":
    a = float(evt.longitudinalPlan.aTarget)
    ok = ok and _finite(a)
    return "plan", Sample(t, ok, {"a_target": a} if ok else None)
  if which == "carControl":
    cc = evt.carControl
    if not ok:
      return "command", Sample(t, False)
    if not cc.longActive:
      # controlsd resets the long controller when longActive is False; actuators.accel is not a command then
      return "command", Sample(t, True, {"active": False})
    a = float(cc.actuators.accel)
    ok = _finite(a)
    return "command", Sample(t, ok, {"active": True, "accel": a} if ok else None)
  if which == "selfdriveState":
    if not ok:
      return "alert", Sample(t, False)
    ss = evt.selfdriveState
    # recorded on-screen alert text; "" means no alert shown
    text = " — ".join(s.strip() for s in (str(ss.alertText1), str(ss.alertText2)) if s.strip())
    return "alert", Sample(t, True, {"text": text})
  return None


def collect_log(events, encode_service: str = ENCODE_IDX_SERVICE) -> LogData:
  wanted = set(CHANNEL_SERVICES.values())
  out = LogData()
  for evt in events:
    try:
      which = evt.which()
    except Exception:
      continue  # unknown union member from a newer schema
    if which == encode_service:
      if not evt.valid:
        continue  # an invalid camera index cannot be trusted for sync
      idx = getattr(evt, encode_service)
      out.frames.append(FrameIdx(int(idx.timestampSof), int(idx.timestampEof), int(idx.segmentId), int(idx.frameId)))
    elif which in wanted:
      res = extract_sample(which, evt)
      if res is not None:
        out.channels[res[0]].append(res[1])
  for samples in out.channels.values():
    samples.sort(key=lambda s: s.t_ns)  # logs are not strictly time-ordered across services
  return out


def decode_log(path: str) -> LogData:
  """Decode one local log file with the repo LogReader; sources=[] so it never falls back to the network."""
  from openpilot.tools.lib.logreader import LogReader
  with warnings.catch_warnings(record=True) as caught:
    warnings.simplefilter("always")
    data = collect_log(LogReader(str(path), sources=[]))
  if any("Corrupted" in str(w.message) for w in caught):
    data.warnings.append("log is damaged or truncated; events after the damage are missing")
  return data


def log_data_to_json(data: LogData) -> dict:
  return {"frames": [[f.sof_ns, f.eof_ns, f.segment_id, f.frame_id] for f in data.frames],
          "channels": {ch: [[s.t_ns, s.valid, s.value] for s in samples] for ch, samples in data.channels.items()},
          "warnings": list(data.warnings)}


def log_data_from_json(obj: dict) -> LogData:
  """Strictly typed rebuild of LogData from the agent's JSON."""
  out = LogData()
  for f in obj["frames"]:
    if len(f) != 4 or not all(type(x) is int for x in f):
      raise ValueError("bad encode index entry")
    out.frames.append(FrameIdx(*f))
  for ch in CHANNEL_SERVICES:
    for t, valid, value in obj["channels"].get(ch, []):
      if type(t) is not int or type(valid) is not bool or not (value is None or isinstance(value, dict)):
        raise ValueError("bad sample")
      out.channels[ch].append(Sample(t, valid, value))
    out.channels[ch].sort(key=lambda s: s.t_ns)
  out.warnings = [str(w) for w in obj.get("warnings", [])]
  return out


# ---------------------------------------------------------------- segment discovery (read-only)

def valid_route(route) -> bool:
  return isinstance(route, str) and ROUTE_RE.match(route) is not None


def valid_segment(seg) -> bool:
  return type(seg) is int and 0 <= seg <= MAX_SEGMENT


def _regular_nonempty(path: str) -> bool:
  try:
    st = os.lstat(path)
  except OSError:
    return False
  return stat.S_ISREG(st.st_mode) and st.st_size > 0


def playable(seg_dir: str):
  """(log_name, log_kind) when the segment is closed and has qcamera.ts plus a log, else None."""
  if any(os.path.lexists(os.path.join(seg_dir, lock)) for lock in LOCK_FILES) or not _regular_nonempty(os.path.join(seg_dir, VIDEO_FILE)):
    return None
  for name, kind in LOG_CANDIDATES:
    if _regular_nonempty(os.path.join(seg_dir, name)):
      return name, kind
  return None


def segment_dir(root: str, route: str, seg: int) -> str:
  if not valid_route(route) or not valid_segment(seg):
    raise LookupError("invalid")
  real_root = os.path.realpath(root)
  name = f"{route}--{seg}"
  path = os.path.join(real_root, name)
  if os.path.dirname(path) != real_root or os.path.basename(path) != name:
    raise LookupError("invalid")
  try:
    st = os.lstat(path)
  except OSError:
    raise LookupError("not_found") from None
  if not stat.S_ISDIR(st.st_mode):  # lstat: a symlink pointing elsewhere is not accepted
    raise LookupError("not_found")
  return path


def is_parked(params_dir: str) -> bool:
  """True only when manager has written IsOffroad = "1". Driving, missing or malformed -> False (fail closed)."""
  try:
    with open(os.path.join(params_dir, "IsOffroad"), "rb") as f:
      return f.read(8) == b"1"
  except OSError:
    return False


def list_drives(root: str) -> list:
  routes: dict = {}
  try:
    names = os.listdir(root)
  except OSError:
    return []
  for name in names:
    m = SEGMENT_DIR_RE.match(name)
    if m is None:
      continue
    path = os.path.join(root, name)
    try:
      st = os.lstat(path)
    except OSError:
      continue
    if not stat.S_ISDIR(st.st_mode):
      continue
    found = playable(path)
    if found is None:
      continue
    r = routes.setdefault(m["route"], {"route": m["route"], "mtime": 0, "segments": []})
    r["segments"].append({"n": int(m["seg"]), "log": found[1]})
    r["mtime"] = max(r["mtime"], int(st.st_mtime))
  out = sorted(routes.values(), key=lambda r: (r["mtime"], r["route"]), reverse=True)
  for r in out:
    r["segments"].sort(key=lambda s: s["n"])
  return out


# ---------------------------------------------------------------- request handling (runs on the C4)

def _emit(out, header: dict, payload: bytes = b"") -> None:
  if header.get("ok"):
    header = dict(header, size=len(payload))
  out.write(json.dumps(header, separators=(",", ":")).encode() + b"\n")
  out.write(payload)
  out.flush()


def handle(req: dict, out) -> None:
  root = req.get("root", ROOT)
  params = req.get("params", PARAMS_DIR)
  op = req.get("op")
  parked = is_parked(params)
  if op == "list":  # listing directory names is light; "onroad" means "not confirmed parked"
    return _emit(out, {"ok": True}, json.dumps({"onroad": not parked, "drives": list_drives(root)}).encode())
  if op not in ("telemetry", "video"):
    return _emit(out, {"ok": False, "error": "invalid", "detail": "unknown operation"})
  if not parked:
    return _emit(out, {"ok": False, "error": "onroad", "detail": "C4 is not confirmed offroad (IsOffroad)"})
  try:
    path = segment_dir(root, req.get("route"), req.get("seg"))
  except LookupError as e:
    return _emit(out, {"ok": False, "error": str(e), "detail": "segment not available"})
  found = playable(path)
  if found is None:
    return _emit(out, {"ok": False, "error": "not_found", "detail": "segment is open or missing video/log"})

  if op == "telemetry":
    try:
      data = decode_log(os.path.join(path, found[0]))
    except Exception as e:
      return _emit(out, {"ok": False, "error": "decode", "detail": f"{type(e).__name__}: {e}"[:300]})
    body = json.dumps({"log_kind": found[1], "log": log_data_to_json(data)}, separators=(",", ":")).encode()
    return _emit(out, {"ok": True}, body)

  fd = os.open(os.path.join(path, VIDEO_FILE), os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0))
  with os.fdopen(fd, "rb") as f:
    video = f.read(MAX_VIDEO_BYTES + 1)
  if len(video) > MAX_VIDEO_BYTES:
    return _emit(out, {"ok": False, "error": "too_large", "detail": "qcamera.ts exceeds the size cap"})
  _emit(out, {"ok": True}, video)


def main(req: dict) -> None:
  try:
    os.nice(10)
  except OSError:
    pass
  handle(req, sys.stdout.buffer)
