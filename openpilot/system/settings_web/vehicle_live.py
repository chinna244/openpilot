"""Live car values for the Vehicle page of the app and of the C4 (Mazda CX-5 2022): read off the CAN bus, only while the page asks for them.

Nothing is sent from here: fuel, rpm, gear, coolant, outside temperature and doors are broadcast by the car, the oil and transmission
temperatures are the answers to card's reads (engine_temps.py).
"""
import threading
import time
from collections import deque

import openpilot.cereal.messaging as messaging
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.pandad import can_capnp_to_list
from openpilot.sunnypilot.selfdrive.car import engine_temps, trip_fuel

ENGINE_DATA, GEAR, DOORS = 0x202, 0x228, 0x43E
DOOR_BITS = (("Front left", 5), ("Front right", 4), ("Rear left", 3), ("Rear right", 2), ("Liftgate", 0))  # of byte 4
GEARS = {1: "P", 2: "R", 3: "N", 4: "D"}
KEEP_S = 12.0        # the reader stops this long after the page's last request
FIRST_S = 1.0        # a page that just opened waits this long for the first values
PERIOD_S = 0.1       # CAN is read in batches
STALE_S = 3.0        # values of a second ago at most, unless the message stopped
TEMP_STALE_S = 16.0  # asked every 5 s
MPG_WINDOW_S = 5.0
MPG_MIN_S = 2.0      # fewer counts than this say little
MPG_MAX = 99         # also while coasting without fuel


def to_f(c: float) -> int:
  return round(c * 9 / 5 + 32)


class VehicleLive:
  def __init__(self):
    self.lock = threading.Lock()
    self.wanted = 0.0
    self.thread: threading.Thread | None = None
    self.first = threading.Event()
    self.sock = None  # one for good: msgq never frees a reader slot, and running out of them resets every CAN reader, card too
    self._clear()

  def _clear(self) -> None:
    self.vals: dict[str, tuple[float, object]] = {}
    self.last: tuple[float, int, int] | None = None
    self.dist = self.fuel = 0
    self.trail: deque[tuple[float, int, int]] = deque()
    self.first.clear()

  def read(self, wait: bool = True) -> dict:
    """wait: for the first values of a page that just opened."""
    with self.lock:
      self.wanted = time.monotonic()
      if self.thread is None or not self.thread.is_alive():
        self._clear()
        self.thread = threading.Thread(target=self._loop, daemon=True, name="vehicle_live")
        self.thread.start()
        first = True
      else:
        first = False
    if first and wait:
      self.first.wait(FIRST_S)
    return self.view(time.monotonic())

  def _loop(self) -> None:
    try:
      if self.sock is None:
        self.sock = messaging.sub_sock("can", timeout=100)
      while messaging.drain_sock_raw(self.sock):
        pass  # what came in since the page was last open is old
      while True:
        with self.lock:
          if time.monotonic() - self.wanted > KEEP_S:
            self.thread = None  # the next request starts a new one
            return
        raw = messaging.drain_sock_raw(self.sock)
        if raw:
          self.feed(can_capnp_to_list(raw), time.monotonic())
        time.sleep(PERIOD_S)
    except Exception:
      cloudlog.exception("settings_web.vehicle_live")
      time.sleep(5.0)  # the page asks again and starts a new one

  def feed(self, can_list, now: float) -> None:
    v = dict(self.vals)
    for _, frames in can_list:
      for addr, d, src in frames:
        if src != 0 or len(d) < 8:
          continue
        if addr == ENGINE_DATA:
          v["rpm"] = now, (d[0] << 8 | d[1]) / 4
          v["kph"] = now, (d[2] << 8 | d[3]) / 100
        elif addr == GEAR:
          letter, box = GEARS.get(d[0] & 0x7), d[4] >> 1 & 0xF
          if letter == "D" and not 1 <= box <= 6 and str(v.get("gear", (0, ""))[1]).startswith("D"):  # between two gears
            v["gear"] = now, v["gear"][1]
          else:
            v["gear"] = now, f"D{box}" if letter == "D" and 1 <= box <= 6 else letter
        elif addr == trip_fuel.COUNTER_ADDR:
          v["coolant"] = now, d[0] - 40
          if -40 < (outside := ((d[6] & 3) << 8 | d[7]) / 4 - 128) <= 60:
            v["outside"] = now, outside
          if self.last is not None and now - self.last[0] <= trip_fuel.MAX_GAP_S:
            self.dist += (d[1] - self.last[1]) % 256
            self.fuel += (d[2] - self.last[2]) % 256
          else:
            self.trail.clear()
          self.last = now, d[1], d[2]
        elif addr == trip_fuel.LEVEL_ADDR and 0 < d[2] <= trip_fuel.LEVEL_MAX:
          v["fuel"] = now, d[2] / 2
        elif addr == DOORS:
          v["doors"] = now, [name for name, bit in DOOR_BITS if d[4] >> bit & 1]
        else:
          reply = engine_temps.parse_reply(addr, d)
          if reply is not None:
            v[reply[0]] = now, reply[1]
    self.trail.append((now, self.dist, self.fuel))
    while now - self.trail[0][0] > MPG_WINDOW_S:
      self.trail.popleft()
    dist, fuel = (self.trail[-1][i] - self.trail[0][i] for i in (1, 2))
    miles, gal = dist * trip_fuel.METERS_PER_COUNT / 1609.34, fuel * trip_fuel.ML_PER_COUNT / trip_fuel.ML_PER_GALLON
    short = self.trail[-1][0] - self.trail[0][0] < MPG_MIN_S or dist * trip_fuel.METERS_PER_COUNT < 5
    v["mpg"] = now, None if short else MPG_MAX if gal <= 0 else min(MPG_MAX, round(miles / gal))
    self.vals = v
    if "rpm" in v and "fuel" in v:
      self.first.set()

  def view(self, now: float) -> dict:
    vals = self.vals

    def get(k, stale=STALE_S):
      t, x = vals.get(k, (None, None))
      return x if t is not None and now - t <= stale else None
    if get("rpm") is None:
      return {"on": False}
    temps = {k: get(k, TEMP_STALE_S if k in engine_temps.READS else STALE_S) for k in ("coolant", "outside", *engine_temps.READS)}
    fuel = get("fuel")
    return {"on": True, "rpm": round(get("rpm"), -1), "mph": round(get("kph") / 1.609344), "gear": get("gear"), "mpg": get("mpg"),
            "fuel": int(fuel + 0.5) if fuel is not None else None, "doors": get("doors"),
            **{f"{k}_f": to_f(c) if c is not None else None for k, c in temps.items()},
            **{f"{k}_c": round(c) if c is not None else None for k, c in temps.items()}}
