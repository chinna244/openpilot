"""Fuel of every drive for two years, for the app's Fuel page: the TripFuel param (card, trip_fuel.py) only keeps the last drives."""
import math
import os
import threading

from openpilot.sunnypilot.selfdrive.car import trip_fuel
from openpilot.system.settings_web import storage

FILE = "fuel.json"  # {route: [start t, end t, start %, end %, gallons, miles]}
KEEP_S = 2 * 366 * 86400
TANK_GAL = 15.3     # CX-5 AWD, 58 L
SETTLE_PCT = 8      # a start level this much above what the drive used and left is not real
_lock = threading.Lock()


def _number(x) -> bool:
  return isinstance(x, int | float) and math.isfinite(x)


def _saved() -> dict[str, list]:
  d = storage.load_json(FILE, {})
  return {k: v for k, v in d.items() if isinstance(v, list) and len(v) == 6 and all(map(_number, v))} if isinstance(d, dict) else {}


def _entries(param) -> dict[str, list]:
  out = {}
  for route, e in (param.items() if isinstance(param, dict) else ()):
    v = trip_fuel.view(param, route)
    if v is None or not _number(e.get("t")):  # no clock yet
      continue
    t0 = e.get("t0")
    out[route] = [round(t0 if _number(t0) and t0 <= e["t"] else e["t"]), round(e["t"]), e["start"], e["end"],
                  round(e["counts"] * trip_fuel.ML_PER_COUNT / trip_fuel.ML_PER_GALLON, 3), round(e["m"] / 1609.34, 2)]
  return out


def _settled(d: list) -> list:
  """The car sometimes reports a full tank at the start and slides back to the real level within minutes (10-23: 100 to 87.5 %
  on 0.14 gal): such a start becomes what the end and the fuel used say, or it would look like a refuel."""
  start = d[3] + d[4] / TANK_GAL * 100
  return [*d[:2], round(start, 1), *d[3:]] if d[2] - start > SETTLE_PCT else d


def merged(param) -> dict[str, list]:
  return {**_saved(), **_entries(param)}


def sync(param, now: float) -> bool:
  """Parked: keeps the drives the param has. Writes only when there is something new."""
  with _lock:
    if os.path.exists(storage.path(FILE)) and not isinstance(storage.load_json(FILE, None), dict):
      return False  # unreadable right now: never replace the history with the last drives
    old, new = _saved(), merged(param)
    if new == old:
      return False
    storage.save_json(FILE, {k: v for k, v in sorted(new.items(), key=lambda x: x[1][1]) if now - v[1] <= KEEP_S})
    return True


def view(param) -> dict:
  return {"drives": sorted(map(_settled, merged(param).values()), key=lambda v: v[1]), "tank_gal": TANK_GAL}
