"""C4 mode: browse completed drives stored on the C4 over the configured `ssh c4` alias.

- Remote work runs as a transient program on stdin (remote_agent.py + one generated call); the remote command line is a
  constant. Browser input only reaches it as JSON after strict validation, and is re-validated on the device.
- Logs are decoded on the C4; only extracted samples and qcamera.ts bytes come back.
- Video lives only in a memory-backed /dev/shm directory, at most MAX_CLIPS prepared clips at a time.
"""
import json
import os
import shutil
import subprocess
import tempfile
import threading
from collections import OrderedDict
from concurrent.futures import Future
from pathlib import Path

from openpilot.tools.drive_replay import remote_agent as agent

SSH_DEST = "c4"
REMOTE_CMD = "env PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=/data/openpilot /usr/local/venv/bin/python -B -"
AGENT_SOURCE = Path(agent.__file__).read_text()
MAX_HEADER = 4096
MAX_JSON_BYTES = 32 << 20
MAX_CLIPS = 2  # active clip + one neighbour (including the one being prepared)
SLOT_TIMEOUT_S = 30.0
SHM_ROOT = "/dev/shm"
TIMEOUTS = {"list": 30, "telemetry": 180, "video": 90}


class RemoteError(Exception):
  def __init__(self, code: str, detail: str = ""):
    super().__init__(f"{code}: {detail}" if detail else code)
    self.code = code
    self.detail = detail


def validate_clip_id(route, seg) -> tuple[str, int]:
  if isinstance(seg, str) and seg.isascii() and seg.isdigit() and (seg == "0" or not seg.startswith("0")):
    seg = int(seg)
  if not agent.valid_route(route) or not agent.valid_segment(seg):
    raise RemoteError("invalid", "invalid drive or segment identifier")
  return route, seg


class SshTransport:
  """Runs one agent request per SSH session. Override command() in tests to run the agent locally."""

  def __init__(self, dest: str = SSH_DEST, root: str = agent.ROOT, params: str = agent.PARAMS_DIR):
    self.dest = dest
    self.root = root
    self.params = params

  def command(self) -> list[str]:
    return ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10", "-o", "ServerAliveInterval=10", self.dest, REMOTE_CMD]

  def program(self, req: dict) -> bytes:
    payload = json.dumps(dict(req, root=self.root, params=self.params))
    return (AGENT_SOURCE + f"\nmain(__import__('json').loads({payload!r}))\n").encode()

  def request(self, req: dict, sink=None, max_payload: int = MAX_JSON_BYTES) -> bytes | None:
    """Returns the payload (or writes it to sink). Raises RemoteError on any failure."""
    proc = subprocess.Popen(self.command(), stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    timer = threading.Timer(TIMEOUTS.get(req.get("op"), 60), proc.kill)
    err_tail = bytearray()

    def drain_stderr():
      for line in proc.stderr:
        err_tail.extend(line)
        del err_tail[:-2000]
    err_thread = threading.Thread(target=drain_stderr, daemon=True)
    err_thread.start()
    timer.start()
    try:
      try:
        proc.stdin.write(self.program(req))
        proc.stdin.close()
      except (BrokenPipeError, OSError):
        pass
      line = proc.stdout.readline(MAX_HEADER)
      if not line.endswith(b"\n"):
        proc.kill()
        err_thread.join(2)
        raise RemoteError("unavailable", bytes(err_tail).decode(errors="replace").strip()[-300:] or "no response from C4")
      header = json.loads(line)
      if not header.get("ok"):
        raise RemoteError(str(header.get("error", "error")), str(header.get("detail", "")))
      size = header.get("size")
      if type(size) is not int or size < 0 or size > max_payload:
        raise RemoteError("too_large", "remote payload exceeds limit")
      buf = bytearray() if sink is None else None
      remaining = size
      while remaining > 0:
        chunk = proc.stdout.read(min(1 << 16, remaining))
        if not chunk:
          raise RemoteError("unavailable", "connection closed early")
        if sink is None:
          buf.extend(chunk)
        else:
          sink.write(chunk)
        remaining -= len(chunk)
      if proc.stdout.read(1):
        raise RemoteError("protocol", "unexpected trailing data")
      return bytes(buf) if sink is None else None
    except (ValueError, json.JSONDecodeError) as e:
      raise RemoteError("protocol", str(e)) from e
    finally:
      timer.cancel()
      if proc.poll() is None:
        proc.kill()
      proc.wait()


def _memory_backed(path: str) -> bool:
  try:
    with open("/proc/mounts") as f:
      mounts = [line.split() for line in f]
  except OSError:
    return False
  real = os.path.realpath(path)
  best = max((m for m in mounts if len(m) >= 3 and (real == m[1] or real.startswith(m[1].rstrip("/") + "/"))),
             key=lambda m: len(m[1]), default=None)
  return best is not None and best[2] == "tmpfs"


class Clip:
  def __init__(self, key: tuple[str, int], directory: Path):
    self.key = key
    self.dir = directory
    self.mp4: Path | None = None
    self.telemetry: bytes = b""
    self.refs = 0


class C4Library:
  """RAM clip cache. Invariants: at most one C4 preparation runs at a time, and cached clips plus the one being
  prepared never exceed max_clips workspaces. Only unreferenced clips are evicted; otherwise preparation waits."""

  def __init__(self, transport: SshTransport | None = None, shm_root: str = SHM_ROOT, max_clips: int = MAX_CLIPS,
               slot_timeout: float = SLOT_TIMEOUT_S):
    from openpilot.tools.drive_replay.drive_replay import ReplayInputError
    if not os.path.isdir(shm_root) or not _memory_backed(shm_root):
      raise ReplayInputError(f"{shm_root} is not a memory-backed tmpfs; refusing to store C4 video on disk")
    if max_clips < 2:
      raise ValueError("max_clips must be >= 2")
    self.transport = transport or SshTransport()
    self.max_clips = max_clips
    self.slot_timeout = slot_timeout
    self.dir = Path(tempfile.mkdtemp(prefix="drive_replay_c4_", dir=shm_root))
    self._cond = threading.Condition()  # guards _clips, _pending and refs
    self._prep = threading.Lock()       # one C4 preparation at a time
    self._clips: OrderedDict[tuple[str, int], Clip] = OrderedDict()
    self._pending: dict[tuple[str, int], Future] = {}  # only while a preparation for the key is in flight

  # ---- listing
  def drives(self) -> dict:
    body = self.transport.request({"op": "list"})
    data = json.loads(body)
    drives = []
    for r in data.get("drives", []):
      if not agent.valid_route(r.get("route")):
        continue
      segs = sorted({s["n"] for s in r.get("segments", []) if agent.valid_segment(s.get("n"))})
      if segs:
        drives.append({"route": r["route"], "mtime": int(r.get("mtime", 0)), "segments": segs})
    return {"onroad": bool(data.get("onroad")), "drives": drives}

  # ---- clips
  def acquire(self, route, seg) -> Clip:
    key = validate_clip_id(route, seg)
    while True:
      with self._cond:
        clip = self._clips.get(key)
        if clip is not None:
          self._clips.move_to_end(key)
          clip.refs += 1
          return clip
        future = self._pending.get(key)
        owner = future is None
        if owner:
          future = self._pending[key] = Future()
      if not owner:
        future.result()  # joins the in-flight preparation; raises its error (no error is kept after that)
        continue         # now cached (or already evicted again: prepare anew)
      try:
        with self._prep:
          self._reserve_slot()
          clip = self._prepare(key)
          # Keep the slot reserved until the new workspace is visible to the next preparation.
          with self._cond:
            clip.refs += 1
            self._clips[key] = clip
            self._pending.pop(key, None)
      except BaseException as e:
        err = e if isinstance(e, RemoteError) else RemoteError("prepare", str(e)[:300])
        with self._cond:
          self._pending.pop(key, None)
        future.set_exception(err)
        if err is e:
          raise
        raise err from e
      future.set_result(None)
      return clip

  def release(self, clip: Clip) -> None:
    with self._cond:
      clip.refs -= 1
      self._cond.notify_all()

  def _reserve_slot(self) -> None:
    """Make room for one more workspace: evict least-recently-used unreferenced clips, or wait for a release."""
    with self._cond:
      while len(self._clips) >= self.max_clips:
        victim = next((k for k, c in self._clips.items() if c.refs == 0), None)
        if victim is not None:
          shutil.rmtree(self._clips.pop(victim).dir, ignore_errors=True)
        elif not self._cond.wait(self.slot_timeout):
          raise RemoteError("busy", "replay clips are still being streamed; try again")

  def _prepare(self, key: tuple[str, int]) -> Clip:
    from openpilot.tools.drive_replay import drive_replay as dr
    route, seg = key
    clip = Clip(key, Path(tempfile.mkdtemp(prefix=f"{seg}_", dir=self.dir)))
    try:
      meta = json.loads(self.transport.request({"op": "telemetry", "route": route, "seg": seg}))
      log_kind = meta.get("log_kind")
      if log_kind not in ("rlog", "qlog"):
        raise RemoteError("protocol", "bad log kind")
      log = agent.log_data_from_json(meta["log"])
      ts = clip.dir / agent.VIDEO_FILE
      with open(ts, "wb") as f:
        self.transport.request({"op": "video", "route": route, "seg": seg}, sink=f, max_payload=agent.MAX_VIDEO_BYTES)
      src_pts = dr.probe_packets(ts, raw_ticks=True)
      clip.mp4 = dr.remux_to_mp4(ts, clip.dir)
      ts.unlink()
      sync = dr.build_frame_sync(log.frames, src_pts, dr.probe_packets(clip.mp4, raw_ticks=False))
      tel = dr.build_telemetry(log, sync, log_kind)
      tel["meta"]["route"] = route
      tel["meta"]["segment"] = seg
      clip.telemetry = json.dumps(tel, separators=(",", ":")).encode()
      return clip
    except dr.ReplayInputError as e:
      shutil.rmtree(clip.dir, ignore_errors=True)
      raise RemoteError("video", str(e)) from e
    except BaseException:
      shutil.rmtree(clip.dir, ignore_errors=True)
      raise

  def close(self) -> None:
    with self._cond:
      self._clips.clear()
    shutil.rmtree(self.dir, ignore_errors=True)
