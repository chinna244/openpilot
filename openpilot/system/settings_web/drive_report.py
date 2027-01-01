"""Drive report: what happened on a drive, from the C4's own qlogs (no cloud).

Made after the drive, only while parked with the ignition off, one route at a time at the lowest CPU priority.
Saved as reports/<route>.json; a drive is never parsed twice.
"""
import json
import math
import os
import re
import threading
import time

from openpilot.common.swaglog import cloudlog
from openpilot.system.settings_web import storage

REPORT_VERSION = 1
HARD_BRAKE = -3.0  # m/s^2, about 0.3 g
HARD_BRAKE_GAP_S = 3.0
REASON_WINDOW_S = 1.0
NEWEST_ROUTES = 60  # every drive the app lists: each has its ring before the deleter takes its logs
READ_TRIES = 3  # an unreadable drive is tried again (on a later pass) before its error report is saved
LOOP_S = 60.0
PATH_STEP_M = 30.0  # route map: a GPS point every 30 m, or where engagement changes
PATH_MAX = 20000
# An override is a firm push on the wheel while openpilot steers, or the gas while it drives. The car's own steeringPressed (15) also
# trips on a resting hand: 71 per 30 min on 188 drives. 30 held for 1 s: 23, 91% of them in turns, the car off the asked path in 79%
STEER_FIRM = 30  # Mazda steeringTorque units
STEER_HOLD_S = 1.0
GAS_HOLD_S = 0.5
DIP_S = 0.25  # a shorter dip doesn't end a push
MERGE_S = 2.0  # pushes closer than this are one override
EVENTS_MAX = 400
TIMELINE_KEYS = ("bar", "events", "times", "overrides", "ring")  # added to reports made before the drive timeline or the ring's cruise split
STOPPED_MS = 0.3
PRUNE_S = 3600.0  # reports of drives the deleter removed


def _human(name: str) -> str:
  return re.sub(r"(?<!^)(?=[A-Z])", " ", name).capitalize()


def _read_qlog(fp: str):
  import zstandard
  from openpilot.cereal import log as capnp_log
  with open(fp, "rb") as f:
    raw = f.read()
  if fp.endswith(".zst"):
    with zstandard.ZstdDecompressor().stream_reader(raw) as r:
      raw = r.read()
  return capnp_log.Event.read_multiple_bytes(raw)


def _pushes(samples: list, on, hold: float) -> list[list[int]]:
  """[first, last] sample of each stretch where on(sample) held for `hold` s."""
  runs: list[list[int]] = []
  for i, s in enumerate(samples):
    if on(s):
      if runs and s[0] - samples[runs[-1][1]][0] <= DIP_S:
        runs[-1][1] = i
      else:
        runs.append([i, i])
  out: list[list[int]] = []
  for a, b in runs:
    if samples[b][0] - samples[a][0] < hold - 0.05:  # 10 Hz samples
      continue
    if out and samples[a][0] - samples[out[-1][1]][0] <= MERGE_S:
      out[-1][1] = b
    else:
      out.append([a, b])
  return out


class _Builder:
  def __init__(self):
    self.t0 = None
    self.last_t = None
    self.dist = 0.0
    self.max_v = 0.0
    self.engaged_s = 0.0
    self.mads_s = 0.0
    self.enabled = False
    self.mads = False
    self.v = 0.0
    self.cs_t = None
    self.brake_t = self.gas_t = -1e9
    self.events: list[tuple[float, str]] = []  # recent onroad event names
    self.alert = ""
    self.alert_t = -1e9
    self.alerts: dict[str, dict] = {}
    self.disengagements: list[dict] = []
    self.hard: list[dict] = []
    self.last_hard = -1e9
    self.wall0 = None  # unix time of the first message, from initData
    self.lat_active = False
    self.seg = 0  # segment being read, and its first carState time: map points carry the video position
    self.seg_t0 = None
    self.path: list[list] = []  # [segment, s into it, lat, lng, state 0 driver / 1 engaged, not steering / 2 openpilot steering, mph]
    self.bar: list[list] = []  # [segment, s into it, state]: where the state changes, and the start of each segment
    self.marks: list[dict] = []  # timeline events other than overrides
    self.samples: list[tuple] = []  # per carState: (t, segment, s into it, m/s, |wheel torque| while it steers, gas while it drives, state, ring part)

  def rel(self, t):
    return round(t - self.t0, 1)

  def state(self) -> int:
    return 2 if self.lat_active else 1 if (self.enabled or self.mads) else 0

  def ring_part(self) -> str:
    """What openpilot does now, for the ring. Steering pauses at a stop, so a stop with cruise or MADS on is its own part."""
    if self.lat_active:
      return "both" if self.enabled else "steer"
    if (self.enabled or self.mads) and self.v < STOPPED_MS:
      return "stop"
    return "cruise" if self.enabled else "you"

  def mark(self, t, kind: str, text: str = "") -> None:
    if self.seg_t0 is not None:
      self.marks.append({"k": kind, "seg": self.seg, "s": round(max(0.0, t - self.seg_t0), 1), "mph": round(self.v * 2.237), "text": text})

  def gps(self, t, g):
    if not g.hasFix or abs(g.latitude) < 0.1 or self.seg_t0 is None or len(self.path) >= PATH_MAX:
      return
    st = self.state()
    if self.path:
      p = self.path[-1]
      dy, dx = (g.latitude - p[2]) * 111320, (g.longitude - p[3]) * 111320 * math.cos(math.radians(p[2]))
      if p[4] == st and dx * dx + dy * dy < PATH_STEP_M ** 2:
        return
    self.path.append([self.seg, round(t - self.seg_t0, 1), round(g.latitude, 5), round(g.longitude, 5), st, round(max(0.0, g.speed) * 2.237)])

  def car_state(self, t, cs):
    if self.seg_t0 is None:
      self.seg_t0 = t
    if self.cs_t is not None:
      dt = t - self.cs_t
      if 0 < dt < 2.0:
        self.dist += self.v * dt
        self.engaged_s += dt if self.enabled else 0
        self.mads_s += dt if self.mads and not self.enabled else 0
    self.cs_t, self.v = t, max(0.0, cs.vEgo)
    self.max_v = max(self.max_v, self.v)
    s, st = round(t - self.seg_t0, 1), self.state()
    if not self.bar or self.bar[-1][0] != self.seg or self.bar[-1][2] != st:
      self.bar.append([self.seg, s, st])
    torque = abs(cs.steeringTorque) if self.lat_active and self.v > 0.5 else 0
    self.samples.append((t, self.seg, s, self.v, torque, cs.gasPressed and self.enabled, st, self.ring_part()))
    if cs.brakePressed:
      self.brake_t = t
    if cs.gasPressed:
      self.gas_t = t
    if cs.aEgo < HARD_BRAKE and self.v > 2.0 and t - self.last_hard > HARD_BRAKE_GAP_S:
      self.hard.append({"t": self.rel(t), "accel": round(cs.aEgo, 1), "mph": round(self.v * 2.237), "engaged": self.enabled})
      self.mark(t, "brake")
      self.last_hard = t

  def reason(self, t) -> str:
    if t - self.brake_t <= REASON_WINDOW_S:
      return "Brake pedal"
    names = [n for et, n in self.events if t - et <= REASON_WINDOW_S]
    if "buttonCancel" in names:
      return "Cancel button"
    if t - self.gas_t <= REASON_WINDOW_S:
      return "Gas pedal"
    if names:
      return _human(names[-1])
    if self.alert and t - self.alert_t <= 3.0:
      return self.alert
    return "Other"

  def selfdrive_state(self, t, ss):
    if self.enabled and not ss.enabled:
      self.disengagements.append({"t": self.rel(t), "mph": round(self.v * 2.237), "reason": self.reason(t)})
      self.mark(t, "off", self.disengagements[-1]["reason"])
    self.enabled = ss.enabled
    text = ss.alertText1
    if text and text != self.alert and str(ss.alertStatus) != "normal":  # info banners (lane change, turn) are noise
      a = self.alerts.setdefault(text, {"text": text, "count": 0, "status": str(ss.alertStatus), "first": self.rel(t)})
      a["count"] += 1
      self.mark(t, "warn", text)
      self.alert_t = t
    self.alert = text

  def feed(self, evt):
    t = evt.logMonoTime / 1e9
    if self.t0 is None:
      self.t0 = t
    self.last_t = t
    w = evt.which()
    if w == "initData" and self.wall0 is None and evt.initData.wallTimeNanos > 1.6e18:  # a set clock (after 2020)
      self.wall0 = evt.initData.wallTimeNanos / 1e9 - (t - self.t0)
    elif w == "carState":
      self.car_state(t, evt.carState)
    elif w == "selfdriveState":
      self.selfdrive_state(t, evt.selfdriveState)
    elif w == "selfdriveStateSP":
      self.mads = evt.selfdriveStateSP.mads.enabled
    elif w == "carControl":
      self.lat_active = evt.carControl.latActive
    elif w == "gpsLocationExternal":
      self.gps(t, evt.gpsLocationExternal)
    elif w == "onroadEvents":
      self.events = [(et, n) for et, n in self.events if t - et <= REASON_WINDOW_S] + [(t, str(e.name)) for e in evt.onroadEvents]

  def timeline(self) -> dict:
    S, over, helped = self.samples, [], set()
    for kind, on, hold in (("steer", lambda x: x[4] >= STEER_FIRM, STEER_HOLD_S), ("gas", lambda x: x[5], GAS_HOLD_S)):
      for a, b in _pushes(S, on, hold):
        helped.update(range(a, b + 1))
        over.append({"k": kind, "seg": S[a][1], "s": S[a][2], "dur": round(S[b][0] - S[a][0], 1), "mph": round(S[a][3] * 2.237)})
    times = {"steer": 0.0, "on": 0.0, "help": 0.0, "you": 0.0}  # openpilot steering, engaged but not steering, overriding, driver
    ring = dict.fromkeys(("both", "steer", "cruise", "stop", "help", "you"), 0.0)  # the same time, split by cruise and steering
    for i in range(1, len(S)):
      dt = S[i][0] - S[i - 1][0]
      if 0 < dt < 2.0:
        times["help" if i in helped else ("you", "on", "steer")[S[i][6]]] += dt
        ring["help" if i in helped else S[i][7]] += dt
    events = sorted(over + self.marks, key=lambda e: (e["seg"], e["s"]))
    return {"bar": self.bar, "events": events[:EVENTS_MAX], "times": {k: round(v) for k, v in times.items()},
            "ring": {k: round(v) for k, v in ring.items()}, "overrides": {k: sum(e["k"] == k for e in over) for k in ("steer", "gas")}}

  def result(self, route: str, segments: int, missing: int) -> dict:
    dur = (self.last_t - self.t0) if self.t0 is not None else 0.0
    reasons: dict[str, int] = {}
    for d in self.disengagements:
      reasons[d["reason"]] = reasons.get(d["reason"], 0) + 1
    return {"version": REPORT_VERSION, "route": route, "segments": segments, "missing": missing, "start_wall": self.wall0,
            "duration_s": round(dur), "miles": round(self.dist / 1609.34, 1), "max_mph": round(self.max_v * 2.237),
            "avg_mph": round(self.dist / dur * 2.237) if dur > 0 else 0,
            "engaged_pct": round(100 * self.engaged_s / dur) if dur > 0 else 0, "mads_pct": round(100 * self.mads_s / dur) if dur > 0 else 0,
            "disengagements": self.disengagements[-50:], "disengage_reasons": dict(sorted(reasons.items(), key=lambda x: -x[1])),
            "alerts": sorted(self.alerts.values(), key=lambda a: -a["count"])[:8], "hard_brakes": self.hard[-30:], "path": self.path, **self.timeline()}


def build_report(route: str, seg_dirs: list[str], keep_going=lambda: True) -> dict | None:
  """seg_dirs in segment order. None when keep_going() turned false part way (car turned on)."""
  b, missing = _Builder(), 0
  for d in seg_dirs:
    if not keep_going():
      return None
    b.seg, b.seg_t0 = int(d.rpartition("--")[2]), None
    fp = next((os.path.join(d, n) for n in ("qlog.zst", "qlog") if os.path.isfile(os.path.join(d, n))), None)
    if not fp:
      missing += 1
      continue
    try:
      for i, evt in enumerate(_read_qlog(fp)):
        if i % 5000 == 4999 and not keep_going():
          return None
        b.feed(evt)
    except Exception:
      missing += 1  # a cut-off last segment still gives the rest
  if seg_dirs and missing == len(seg_dirs):
    return {"version": REPORT_VERSION, "route": route, "error": "No readable logs for this drive"}
  return b.result(route, len(seg_dirs), missing)


def _seg_dirs(root: str, route: str) -> list[str]:
  segs = []
  for n in os.listdir(root):
    r, sep, s = n.rpartition("--")
    if sep and r == route and s.isdecimal():
      segs.append((int(s), os.path.join(root, n)))
  return [p for _, p in sorted(segs)]


def openpilot_pct(r: dict):
  """The number in the ring (app.js ringShare): % of the drive with openpilot on. A report without the split: cruise only, None when missing."""
  ring = r.get("ring")
  if not ring:
    return r.get("engaged_pct")
  total = sum(ring.values())
  return int(100 * (total - ring["help"] - ring["you"]) / total + 0.5) if total else 0


def report_file(route: str) -> str:
  return os.path.join("reports", f"{route}.json")


SUMMARY_KEYS = ("start_wall", "miles", "duration_s", "engaged_pct", "mads_pct", "avg_mph", "max_mph", "fuel", "ring")
STRIP_N = 100
_summary_cache: dict[str, tuple[float, dict | None]] = {}


def strip(r: dict) -> str:
  """The timeline's bar for a drive list, one character per 1/100 of the drive: 0-2 the state there, 3 you helped. "" without a timeline."""
  bar = r.get("bar")
  if not bar:
    return ""
  first = bar[0][0]
  pts = [((seg - first) * 60 + s, st) for seg, s, st in bar]
  total = max(r.get("duration_s") or 0, pts[-1][0], 1)
  out, j = [], 0
  for i in range(STRIP_N):
    while j + 1 < len(pts) and pts[j + 1][0] <= (i + 0.5) * total / STRIP_N:
      j += 1
    out.append(str(pts[j][1]))
  for e in r.get("events") or []:
    if e.get("dur"):
      a = (e["seg"] - first) * 60 + e["s"]
      for i in range(int(a / total * STRIP_N), int((a + e["dur"]) / total * STRIP_N) + 1):
        if 0 <= i < STRIP_N:
          out[i] = "3"
  return "".join(out)


def summary(route: str) -> dict | None:
  """Short version for drive lists; read from disk only when the file changed."""
  fp = storage.path(report_file(route))
  try:
    mt = os.path.getmtime(fp)
  except OSError:
    return None
  hit = _summary_cache.get(route)
  if hit and hit[0] == mt:
    return hit[1]
  r = storage.load_json(report_file(route), None)
  if r is None:
    return None  # a failed read is not remembered
  s = None if not isinstance(r, dict) or r.get("error") else {k: r.get(k) for k in SUMMARY_KEYS}
  if s is not None:
    s["disengagements"] = len(r.get("disengagements") or [])
    s["hard_brakes"] = len(r.get("hard_brakes") or [])
    s["strip"] = strip(r)
  _summary_cache[route] = (mt, s)
  return s


RINGS_FILE = "rings.json"  # route -> ring of drives whose report was pruned: Konik still lists them


def _saved_rings() -> dict[str, dict]:
  """Raises when the file is there but can't be read: writing over it would lose the rings of drives whose logs are gone."""
  try:
    with open(storage.path(RINGS_FILE)) as f:
      return dict(json.load(f))
  except FileNotFoundError:
    return {}


def rings() -> dict[str, dict]:
  """The ring of every drive that has one: still on the C4, or saved before its report was pruned."""
  out = {}
  try:
    names = os.listdir(storage.path("reports"))
  except OSError:
    names = []
  for name in names:
    s = summary(name[:-5]) if name.endswith(".json") else None
    if s and s["ring"]:
      out[name[:-5]] = s["ring"]
  return {**storage.load_json(RINGS_FILE, {}), **out}  # read last: a prune meanwhile moves rings from the reports to the file


def _on_disk(route: str) -> dict | None:
  """The saved report, None when there is none or it is damaged. Raises OSError when it can't be read: it must not be replaced or deleted."""
  try:
    with open(storage.path(report_file(route))) as f:
      r = json.load(f)
  except (FileNotFoundError, ValueError):
    return None
  return r if isinstance(r, dict) else None


def full(route: str) -> dict | None:
  r = storage.load_json(report_file(route), None)
  return r if isinstance(r, dict) else None


_read_fails: dict[str, int] = {}
_complete: set[str] = set()  # routes whose saved report already has everything


def make_next(drives: list[dict], log_root: str, keep_going, fuel_fn=lambda route: None) -> dict | None:
  """Builds the newest finished drive without a report. Returns it (or None when nothing was done). fuel_fn: trip_fuel.view of a route."""
  for d in drives[:NEWEST_ROUTES]:
    route = d["route"]
    have = os.path.exists(storage.path(report_file(route)))
    if d.get("recording") or (have and route in _complete):
      continue
    try:
      old = _on_disk(route) if have else None
    except OSError:
      continue  # tried again on a later pass
    if old is not None and (("path" in old and "ring" in old) or old.get("error")):
      _complete.add(route)
      continue
    try:
      rep = build_report(route, _seg_dirs(log_root, route), keep_going)
    except Exception:
      cloudlog.exception("settings_web.report")
      rep = {"version": REPORT_VERSION, "route": route, "error": "couldn't read this drive"}
    if rep is None:
      return None  # interrupted: try again next time
    if rep.get("error"):
      _read_fails[route] = _read_fails.get(route, 0) + 1
      if _read_fails[route] < READ_TRIES:
        continue  # maybe a passing read error: the next drive now, this one again on a later pass
    if old is not None:  # made before the route map, the timeline or the ring's split: only those are new
      whole = not rep.get("error") and rep["segments"] >= old.get("segments", 0) and rep["missing"] <= old.get("missing", 0)  # else logs were deleted since
      new = {k: rep[k] for k in TIMELINE_KEYS} if whole else {"bar": old.get("bar") or [], "ring": None}
      storage.save_json(report_file(route), {**old, "path": old.get("path") or rep.get("path") or [], **new})
      return None
    rep["start"], rep["end"] = d.get("start"), d.get("end")
    rep["fuel"] = fuel_fn(route)
    storage.save_json(report_file(route), rep)
    return rep
  return None


def prune(log_root: str) -> int:
  """Drops reports whose drive the deleter removed, keeping their ring. Never deletes when the log folder can't be read or is empty."""
  try:
    routes = {r for r, sep, s in (n.rpartition("--") for n in os.listdir(log_root)) if sep and s.isdecimal()}
    names = os.listdir(storage.path("reports"))
  except OSError:
    return 0
  if not routes:
    return 0
  gone, keep = [], {}
  for name in names:
    if name.endswith(".json") and name[:-5] not in routes:
      try:
        r = _on_disk(name[:-5]) or {}
      except OSError:
        continue  # its ring can't be saved now: the report stays for a later pass
      gone.append(name)
      if r.get("ring") and not r.get("error"):
        keep[name[:-5]] = r["ring"]
  if keep:  # before the reports go: a failed read or write deletes nothing
    storage.save_json(RINGS_FILE, {**_saved_rings(), **keep})
  n = 0
  for name in gone:
    try:
      os.unlink(storage.path("reports", name))
      _summary_cache.pop(name[:-5], None)
      _read_fails.pop(name[:-5], None)
      _complete.discard(name[:-5])
      n += 1
    except OSError:
      pass
  return n


def loop(stop: threading.Event, drives_fn, parked_fn, log_root_fn, on_ready, fuel_fn=lambda route: None) -> None:
  try:
    os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 19)  # this thread only: lowest CPU priority
  except (OSError, AttributeError):
    pass
  pruned = 0.0
  while not stop.wait(LOOP_S):
    try:
      if not parked_fn():
        continue
      if time.monotonic() - pruned > PRUNE_S:
        pruned = time.monotonic()
        prune(log_root_fn())
      rep = make_next(drives_fn(), log_root_fn(), lambda: parked_fn() and not stop.is_set(), fuel_fn)
      if rep and not rep.get("error"):
        on_ready(rep)
    except Exception:
      cloudlog.exception("settings_web.report_loop")
