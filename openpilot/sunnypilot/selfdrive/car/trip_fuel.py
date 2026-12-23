"""
Fuel used and tank level of each drive, for the drive report and its phone notification (settings_web).

The CX-5 broadcasts both on bus 0, so nothing is sent to the car. Found in 232 drives of a 2025 CX-5:
- 0x420 byte 1 counts distance (0.2 m), byte 2 counts injected fuel (it stops while coasting in fuel cut); both wrap at 256.
- 0x4F6 byte 2 is the tank level, 0.5 % per count. It stays at 200 for a while after a fill-up.
ML_PER_COUNT comes from the level drop of 66 drives (58 L tank: 0.26, 95 % 0.25-0.31) and steady 65-72 mph (0.25 gives 29 mpg,
the EPA highway number).

card counts in recv; its params thread saves, so the control loop never touches the disk.
"""
import math
import time
from collections.abc import Callable

from opendbc.car.mazda.values import CAR
from openpilot.common.swaglog import cloudlog
from openpilot.common.time_helpers import system_time_valid

PARAM = "TripFuel"  # {route: {"counts": fuel, "m": distance, "start": level %, "end": level %, "t0", "t": wall time of the first and last save or None}},
                      # oldest first
KEEP_ROUTES = 30    # more than the drives the report worker looks back at

COUNTER_ADDR, LEVEL_ADDR, BUS = 0x420, 0x4F6, 0
METERS_PER_COUNT = 0.2
ML_PER_COUNT = 0.25
ML_PER_GALLON = 3785.41
LEVEL_MAX = 200
MAX_GAP_S = 1.0     # 0x420 comes at 10 Hz; after a longer gap the counters may have wrapped
SAVE_S = 10.0
MIN_MPG_MILES = 0.5


class TripFuel:
  """card calls recv with every CAN batch and save from its params thread; neither raises."""

  def __init__(self, car_fingerprint: str, params, replay: bool = False, clock: Callable[[], float] = time.monotonic):
    self.active = car_fingerprint == CAR.MAZDA_CX5_2022 and not replay
    self.params = params
    self.clock = clock
    self.last: tuple[float, int, int] | None = None  # time, distance byte, fuel byte
    self.total = (0, 0)                              # distance, fuel counts since card started (replaced as one, two threads)
    self.level: int | None = None
    self.next_save = clock() + SAVE_S
    self.route: str | None = None
    self.base = (0, 0)                               # total when this route began
    self.before: dict = {}                           # this route's entry from before a card restart
    self.start: float | None = None
    self.card_t = self.began = clock()               # when card and this route started

  def recv(self, can_list) -> None:
    if not self.active:
      return
    try:
      for _, frames in can_list:
        for addr, dat, src in frames:
          if src != BUS:
            continue
          if addr == COUNTER_ADDR and len(dat) >= 3:
            now = self.clock()
            if self.last is not None and now - self.last[0] <= MAX_GAP_S:
              self.total = (self.total[0] + (dat[1] - self.last[1]) % 256, self.total[1] + (dat[2] - self.last[2]) % 256)
            self.last = (now, dat[1], dat[2])
          elif addr == LEVEL_ADDR and len(dat) >= 3 and 0 < dat[2] <= LEVEL_MAX:
            self.level = dat[2]
    except Exception:
      self._fail()

  def save(self) -> None:
    if not self.active or self.clock() < self.next_save:
      return
    try:
      self.next_save = self.clock() + SAVE_S
      route = self.params.get("CurrentRoute")
      if not route or self.level is None:
        return
      total, level = self.total, self.level / 2
      saved = self.params.get(PARAM)
      saved = dict(saved) if isinstance(saved, dict) else {}
      if route != self.route:
        self.base = (0, 0) if self.route is None else total  # the log starts a new route while card keeps running
        old = saved.get(route)
        self.before = old if view(saved, route) else {}
        self.began = self.card_t if self.route is None else self.clock()
        self.route, self.start = route, self.before.get("start", level)
      saved.pop(route, None)  # to the end: newest
      t = time.time() if system_time_valid() else None  # noqa: TID251 - wall clock (the time the phone shows)
      saved[route] = {"counts": self.before.get("counts", 0) + total[1] - self.base[1],
                      "m": round(self.before.get("m", 0) + (total[0] - self.base[0]) * METERS_PER_COUNT),
                      "start": self.start, "end": level,
                      # counted back from now: the C4 may start with a wrong clock and correct it later
                      "t0": self.before.get("t0") or (t and t - (self.clock() - self.began)), "t": t}
      self.params.put(PARAM, dict(list(saved.items())[-KEEP_ROUTES:]))
    except Exception:
      self._fail()

  def _fail(self) -> None:
    self.active = False
    cloudlog.exception("trip_fuel failed, off until the next start")


def view(saved, route: str) -> dict | None:
  """{"miles", "gallons", "mpg" (None: too short), "start", "end" (level, %)} of one drive from the param's value, whatever is in it."""
  e = saved.get(route) if isinstance(saved, dict) else None
  if not isinstance(e, dict):
    return None
  n = [e.get(k) for k in ("counts", "m", "start", "end")]
  if not all(isinstance(x, int | float) and math.isfinite(x) and x >= 0 for x in n):
    return None
  counts, m, start, end = n
  gal, miles = counts * ML_PER_COUNT / ML_PER_GALLON, m / 1609.34
  # halves up, as the app rounds
  return {"miles": round(miles, 1), "gallons": round(gal, 2), "mpg": round(miles / gal) if gal > 0 and miles >= MIN_MPG_MILES else None,
          "start": int(start + 0.5), "end": int(end + 0.5)}


def last(saved) -> dict | None:
  """view of the newest drive with numbers, and its "t"."""
  for route in reversed(list(saved) if isinstance(saved, dict) else []):
    v = view(saved, route)
    if v is not None:
      t = saved[route].get("t")
      return v | {"t": t if isinstance(t, int | float) and math.isfinite(t) else None}
  return None
