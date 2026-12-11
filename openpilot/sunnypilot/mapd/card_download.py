"""
Card map downloads: one file per US state (built by card_db_build.py --states) from the owner's own server (CardMapServer,
signed in with CardMapAuth; the card data is licensed for personal use, so the server is never public). Any time, parked or
driving, on Wi-Fi or cellular (the owner's choice), in a low-priority thread. Wanted = the states chosen in the app
(CardMapStates) and, with CardMapAuto, the state the C4 is in plus every state within NEAR_KM of it, except the states the
owner removed (CardMapSkip; adding one again clears it). A file is written next to its final name, checked against the manifest's
size and SHA-256, then swapped in; the turn map thread reopens the card map when the folder changes (turn_map.py).
status.json in the folder tells the phone app what is installed, available and happening.
"""
import fcntl
import hashlib
import json
import math
import os
import re
import shutil
import threading
import time
from contextlib import contextmanager

from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.mapd.live_map_data import card_map

SERVER_KEY, AUTH_KEY, STATES_KEY, AUTO_KEY, CHECK_NOW_KEY = "CardMapServer", "CardMapAuth", "CardMapStates", "CardMapAuto", "CardMapCheckNow"
SKIP_KEY = "CardMapSkip"  # JSON list: states removed in the app, never fetched by auto
CHECK_S = 6 * 3600.  # s between manifest checks (or at once when the app asks)
POLL_S = 30.         # s between looks at the params and the car state
NEAR_KM = 150.       # auto: states whose box is within this of where the C4 parks (a day trip; the box is coarse)
TIMEOUT_S = 30.
CHUNK = 1 << 20
STATUS_FILE, INSTALLED_FILE = "status.json", "installed.json"
LEGACY = "card_wi_il.sqlite"  # the first file, copied by hand; dropped once both its states are installed
NAME_RE = re.compile(r"^card_([A-Z]{2})\.sqlite$")  # a manifest file name must be this (never a path)
SPARE_BYTES = 2 << 30  # free on /data after a download, on top of the deleter's own floor (a map must never cost a drive's logs)
STATUS_EVERY_S = 60.  # s, status.json is rewritten unchanged at most this often (the app calls the downloader dead after 120 s)
FAILED_RETRY_S = 6 * 3600.  # a file that failed its check is not fetched again sooner (unless the server's file changes)


class BadFile(ValueError):
  """the server's file itself is wrong (name, size or SHA-256): held for FAILED_RETRY_S; network errors are retried at the next check"""


def _json(text, default):
  try:
    return json.loads(text) if text else default
  except (TypeError, ValueError):
    return default


def box_km(lat: float, lon: float, box) -> float:
  """km from (lat, lon) to a [min_lat, max_lat, min_lon, max_lon] box, 0 inside"""
  dlat = max(box[0] - lat, 0., lat - box[1])
  dlon = max(box[2] - lon, 0., lon - box[3])
  return math.hypot(dlat * 111.2, dlon * 111.2 * math.cos(math.radians(lat)))


class Downloader:
  def __init__(self, params, mem_params, folder: str = card_map.DEFAULT_DIR, http=None):
    self.params, self.mem_params, self.folder = params, mem_params, folder
    if http is None:
      import requests
      http = requests
    self.http = http
    self.next_check = 0.
    self._saved: tuple[str, float] = ("", -1e9)  # (status.json content without its time, monotonic time written)
    self._room_made = False  # far states removed for a download: retried in a minute (their space frees once the map reopens)
    self.failed: dict[str, tuple[str, float]] = {}  # state -> (manifest sha256 that failed, when)
    self.status = {"error": "", "checked": 0, "downloading": None, "available": {}, "wanted": [], "data_version": ""}

  # ---------- inputs
  def chosen(self) -> list[str]:
    return [s for s in _json(self.params.get(STATES_KEY), []) if isinstance(s, str)]

  def position(self) -> tuple[float, float] | None:
    """the last fix: mapd's memory copy (JSON), else gps_fuser's persistent JSON copy (after a reboot the memory copy is empty
    until a drive; the persistent LastGPSPosition is ubloxd's capnp bytes, not JSON)"""
    for src, key in ((self.mem_params, "LastGPSPosition"), (self.params, "LastGPSPositionFused")):
      p = _json(src.get(key), {})
      try:
        return float(p["latitude"]), float(p["longitude"])
      except (KeyError, TypeError, ValueError):
        pass
    return None

  def installed(self) -> dict:
    return _json(self._read(INSTALLED_FILE), {})

  def wanted(self, states: dict) -> list[str]:
    want = set(self.chosen()) & set(states)
    pos = self.position()
    if self.params.get_bool(AUTO_KEY) and pos is not None:
      skip = set(_json(self.params.get(SKIP_KEY), []))
      want |= {st for st, e in states.items() if box_km(*pos, e["bbox"]) <= NEAR_KM and st not in skip}
    return sorted(want)

  # ---------- files
  def _path(self, name: str) -> str:
    return os.path.join(self.folder, name)

  def _read(self, name: str) -> str | None:
    try:
      with open(self._path(name)) as f:
        return f.read()
    except OSError:
      return None

  @contextmanager
  def lock(self):
    """installed.json is changed by this thread and by the phone app (settings_web): one at a time"""
    os.makedirs(self.folder, exist_ok=True)
    with open(self._path(".lock"), "w") as f:
      fcntl.flock(f, fcntl.LOCK_EX)
      yield

  def _write_json(self, name: str, obj) -> None:
    os.makedirs(self.folder, exist_ok=True)
    tmp = self._path(f"{name}.{os.getpid()}.tmp")
    with open(tmp, "w") as f:
      json.dump(obj, f)
    os.replace(tmp, self._path(name))

  def save_status(self, force: bool = False) -> None:
    """written when something changed, else at most every STATUS_EVERY_S (it was every 30 s, driving included); forced around
    each state of a check, so a run of network timeouts never makes the app call the downloader dead"""
    body = {**self.status, "installed": self.installed()}
    key, now = json.dumps(body, sort_keys=True), time.monotonic()
    if not force and key == self._saved[0] and now - self._saved[1] < STATUS_EVERY_S:
      return
    self._write_json(STATUS_FILE, {**body, "t": time.time()})  # noqa: TID251 - wall clock
    self._saved = (key, now)

  # ---------- server
  def _get(self, path: str, stream: bool = False):
    base = (self.params.get(SERVER_KEY) or "").rstrip("/")
    user, _, pw = (self.params.get(AUTH_KEY) or "").partition(":")
    r = self.http.get(f"{base}/{path}", auth=(user, pw) if user else None, timeout=TIMEOUT_S, stream=stream)
    r.raise_for_status()
    return r

  def manifest(self) -> dict:
    man = self._get("manifest.json").json()
    if int(man.get("schema_version", -1)) != card_map.SCHEMA_VERSION:
      raise ValueError(f"server has map schema {man.get('schema_version')}, this C4 reads {card_map.SCHEMA_VERSION}: update openpilot")
    return man

  def download(self, st: str, entry: dict, states: dict) -> None:
    name, size = entry["file"], int(entry["size"])
    if not NAME_RE.match(name) or NAME_RE.match(name).group(1) != st:
      raise BadFile(f"{st}: bad file name in the manifest")
    final = self._path(name)
    part = final + ".part"
    os.makedirs(self.folder, exist_ok=True)  # a fresh or reflashed C4 has no map folder yet
    from openpilot.system.loggerd import deleter  # here, not at import: it pulls in the uploader
    du = shutil.disk_usage(self.folder)
    floor = max(deleter.MIN_BYTES, du.total * deleter.MIN_PERCENT / 100.) + SPARE_BYTES  # below the floor the deleter drops drives
    if du.free - size < floor:  # an old copy stays on disk until the new one replaces it
      # the turn map keeps removed files open until its next folder check (30 s): their space frees then, so retry shortly
      if self._make_room(size + floor - du.free, states):
        self._room_made = True
        raise OSError(f"{st}: making room, retried in a minute")
      raise OSError(f"{st}: not enough free space on the C4")
    h, done, saved = hashlib.sha256(), 0, time.monotonic()
    self.status["downloading"] = {"state": st, "done": 0, "total": size}
    try:
      r = self._get(name, stream=True)
      with open(part, "wb") as f:
        for chunk in r.iter_content(CHUNK):
          done += len(chunk)
          if done > size:
            raise BadFile(f"{st}: the file is larger than the manifest says")
          f.write(chunk)
          h.update(chunk)
          self.status["downloading"]["done"] = done
          if done // (64 * CHUNK) != (done - len(chunk)) // (64 * CHUNK) or time.monotonic() - saved > 10.:  # the app reads it
            saved = time.monotonic()
            if st not in self.wanted(states):  # removed in the app: stop (the .part is deleted below)
              return
            self.save_status()
        f.flush()
        os.fsync(f.fileno())  # on disk before it replaces the old copy: a power cut leaves the old file or the new, never a torn one
      if done != size or h.hexdigest() != entry["sha256"]:
        raise BadFile(f"{st}: download did not match the manifest")
      with self.lock():
        if st not in self.wanted(states):  # removed in the app while it downloaded
          return
        os.replace(part, final)
        inst = self.installed()
        inst[st] = {"file": name, "size": size, "sha256": entry["sha256"]}
        self._write_json(INSTALLED_FILE, inst)
    finally:
      if os.path.exists(part):
        os.remove(part)

  def remove(self, st: str) -> None:
    with self.lock():
      inst = self.installed()
      e = inst.pop(st, None)
      if e is not None:
        if NAME_RE.match(str(e.get("file", ""))):
          try:
            os.remove(self._path(e["file"]))
          except OSError:
            pass
        self._write_json(INSTALLED_FILE, inst)

  def _make_room(self, need: int, states: dict) -> bool:
    """free `need` bytes by removing state files no longer wanted (auto states far from where the C4 is now), farthest first;
    never a chosen state (even one the manifest leaves out), and nothing without a known position (the state the car is in
    could not be told apart); they come back when the C4 is near them again. True when something was removed"""
    pos = self.position()
    if pos is None:
      return False
    keep = set(self.wanted(states)) | set(self.chosen())
    def far_km(st):
      box = states.get(st, {}).get("bbox")
      return box_km(*pos, box) if isinstance(box, list) and len(box) == 4 else 0.
    removed = False
    for st in sorted((st for st in self.installed() if st not in keep), key=far_km, reverse=True):
      if need <= 0:
        break
      need -= int(self.installed().get(st, {}).get("size", 0))
      self.remove(st)
      removed = True
      cloudlog.info(f"card_download: removed {st} (far away) to make room")
    return removed

  def _drop_stale_parts(self) -> None:
    """a download cut by a power loss leaves its .part: never counted, never used (one downloader thread, so none is live here)"""
    try:
      names = os.listdir(self.folder)
    except OSError:
      return
    for n in names:
      if n.endswith(".part") and NAME_RE.match(n[:-5]):
        try:
          os.remove(self._path(n))
        except OSError:
          pass

  # ---------- loop
  def check(self, now: float) -> None:
    self._drop_stale_parts()
    self.save_status(force=True)
    man = self.manifest()
    states = {st: e for st, e in man.get("states", {}).items() if isinstance(e, dict) and re.match(r"^[A-Z]{2}$", st)}
    self.status.update(available={st: {"size": e["size"]} for st, e in states.items()}, data_version=man.get("data_version", ""),
                       checked=time.time(), error="")  # noqa: TID251 - wall clock the phone shows
    want = self.wanted(states)
    self.status["wanted"] = want
    errors = []
    for st in want:  # one state failing does not stop the others
      e = states[st]
      if self.installed().get(st, {}).get("sha256") == e["sha256"] and os.path.exists(self._path(str(e["file"]))):
        continue
      f = self.failed.get(st)
      if f is not None and f[0] == e["sha256"] and now - f[1] < FAILED_RETRY_S:
        errors.append(f"{st}: failed earlier, retried later")
        continue
      try:
        self.download(st, e, states)
        self.failed.pop(st, None)
      except Exception as ex:
        if isinstance(ex, BadFile):
          self.failed[st] = (e["sha256"], now)
        errors.append(safe_error(ex))
      finally:
        self.status["downloading"] = None
        self.save_status(force=True)
    self.status["error"] = "; ".join(errors)[:300]
    inst = self.installed()
    if "WI" in inst and "IL" in inst and os.path.exists(self._path(LEGACY)):
      os.remove(self._path(LEGACY))

  def step(self, now: float) -> None:
    if not self.params.get(SERVER_KEY):
      return  # not set up: nothing written, nothing fetched (as before this feature)
    ask = self.params.get_bool(CHECK_NOW_KEY)
    if ask or now >= self.next_check:
      if ask:
        self.params.remove(CHECK_NOW_KEY)
      self.next_check = now + CHECK_S
      try:
        self.check(now)
      except Exception as e:
        self.status["error"] = safe_error(e)
        self.next_check = now + 600.  # retry in 10 min
        cloudlog.error(f"card_download: check failed: {self.status['error']}")
      finally:
        self.status["downloading"] = None
        if self._room_made:
          self._room_made = False
          self.next_check = now + 60.
    self.save_status()


def safe_error(e: Exception) -> str:
  """a short reason for the app and the log, never the server URL or login (requests puts the URL in its messages)"""
  resp = getattr(e, "response", None)
  if resp is not None and getattr(resp, "status_code", None):
    return f"the map server answered {resp.status_code}"
  if type(e).__module__.startswith(("requests", "urllib3")):
    return f"couldn't reach the map server ({type(e).__name__})"
  return str(e)[:200]


def download_thread() -> None:
  try:
    os.sched_setscheduler(threading.get_native_id(), os.SCHED_OTHER, os.sched_param(0))  # mapd_manager is real-time
    os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 19)  # downloads and hashing run while driving: lowest priority
  except (AttributeError, OSError):
    pass
  d = None
  while True:
    try:
      if d is None:
        import platform
        from openpilot.common.params import Params
        params = Params()
        d = Downloader(params, Params("/dev/shm/params") if platform.system() != "Darwin" else params)
      d.step(time.monotonic())
    except Exception:
      cloudlog.exception("card_download: loop error")
    time.sleep(POLL_S)


def start() -> threading.Thread:
  t = threading.Thread(target=download_thread, name="card_download", daemon=True)
  t.start()
  return t
