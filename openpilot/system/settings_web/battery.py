"""Car battery voltage over the last two days, for the app's chart and the early low-battery warning,
and one battery health reading per drive for 90 days.

The panda's reading is instantaneous and dips under load, so the warning reads a median of the last
minutes, and the time left comes from the parked trend (least squares over 5-minute medians of the last 2 h).
Health: the median 25-35 min after a drive of 15 min or more ended (the same point every time, so the days compare);
a parking the C4 turned off in before that, at the low-battery limit, is kept as [t, None, drive min] so weak days
don't drop out (any other restart or gap records nothing).
"""
import statistics
import threading

from openpilot.system.settings_web import storage

FILE = "battery.json"
KEEP_S = 48 * 3600
SAVE_S = 600.0
CHART_STEP_S = 300  # the app gets 5-minute medians (~580 points for 48 h)
MEDIAN_N = 10  # samples (one a minute)
TREND_S = 2 * 3600
HEALTH_FILE = "battery_health.json"
HEALTH_KEEP_S = 90 * 86400
HEALTH_WIN = (1500, 2100)  # s after the last driving sample
HEALTH_MIN_DRIVE_S = 900
HEALTH_MIN_N = 5
GAP_S = 600  # a longer gap between samples: the C4 was off


class BatteryLog:
  def __init__(self):
    self._lock = threading.Lock()
    self.samples: list[list] = [s for s in storage.load_json(FILE, []) if isinstance(s, list) and len(s) == 3]  # [wall t, volts, ignition]
    self.health: list[list] = [h for h in storage.load_json(HEALTH_FILE, []) if isinstance(h, list) and len(h) == 3]  # [drive end t, volts | None, drive min]
    self._saved_t = 0.0

  def _parking(self) -> tuple[float, float, int] | None:
    """(drive end t, drive length s, first parked index) of the parking the last sample is in; None while driving or
    when the drive before it isn't in the log (the C4 started parked)."""
    s = self.samples
    k = len(s) - 1
    if k < 1 or s[k][2]:
      return None
    while k > 0 and not s[k - 1][2] and s[k][0] - s[k - 1][0] <= GAP_S:
      k -= 1
    i = k - 1
    if i < 0 or not s[i][2] or s[k][0] - s[i][0] > GAP_S:
      return None
    j = i
    while j > 0 and s[j - 1][2] and s[j][0] - s[j - 1][0] <= GAP_S:
      j -= 1
    return s[i][0], s[i][0] - s[j][0], k

  def _score(self, t: float, ignition: bool, limit: float | None) -> None:
    """Before a new sample at t is added: the health reading of the current parking, once its window is over."""
    if not self.samples or t < self.samples[-1][0]:
      return
    p = self._parking()
    if p is None or p[1] < HEALTH_MIN_DRIVE_S or any(h[0] >= p[0] for h in self.health):
      return
    start, drive_s, k = p
    off = t - self.samples[-1][0] > GAP_S  # the C4 was off since the last sample
    if not (ignition or off or t >= start + HEALTH_WIN[1]):
      return
    win = [x[1] for x in self.samples[k:] if HEALTH_WIN[0] <= x[0] - start <= HEALTH_WIN[1]]
    if len(win) >= HEALTH_MIN_N:
      self.health.append([start, round(statistics.median(win), 3), round(drive_s / 60)])
    elif off and self.samples[-1][0] - start < HEALTH_WIN[0] and limit and self.samples[-1][1] <= limit + 0.1:
      self.health.append([start, None, round(drive_s / 60)])

  def add(self, t: float, volts: float, ignition: bool, limit: float | None = None) -> None:
    """`limit`: the low-battery turn-off voltage (None: that rule is off), to tell a low-battery turn-off from a restart."""
    with self._lock:
      self._score(t, ignition, limit)
      self.health = [h for h in self.health if t - h[0] <= HEALTH_KEEP_S]  # no lower bound: a clock step back keeps history
      self.samples.append([round(t), round(volts, 3), int(bool(ignition))])
      # in time order even if the wall clock stepped back (a reading "from the future" is dropped)
      self.samples = [s for s in self.samples if 0 <= t - s[0] <= KEEP_S]

  def save(self, now: float, force: bool = False) -> None:
    if force or now - self._saved_t >= SAVE_S:
      with self._lock:
        data, health = list(self.samples), list(self.health)
      storage.save_json(FILE, data)
      storage.save_json(HEALTH_FILE, health)
      self._saved_t = now

  def recent_median(self) -> float | None:
    """Median of the last MEDIAN_N samples, only while parked (all of them with the ignition off)."""
    with self._lock:
      last = self.samples[-MEDIAN_N:]
    if len(last) < MEDIAN_N or any(s[2] for s in last):
      return None
    return statistics.median(s[1] for s in last)

  def hours_to(self, limit: float) -> float | None:
    """Hours until the parked trend reaches `limit`; None if it isn't falling or there is too little parked data."""
    with self._lock:
      t_end = self.samples[-1][0] if self.samples else 0
      pts = []
      for s in reversed(self.samples):  # the current parking only
        if s[2] or t_end - s[0] > TREND_S:
          break
        pts.append(s)
    if len(pts) < 30:
      return None
    # fit 5-minute medians, so a short dip under load (engine crank, door, fan) can't tilt the line
    buckets: dict[int, list[float]] = {}
    for p in pts:
      buckets.setdefault(p[0] // CHART_STEP_S, []).append(p[1])
    ts = [k * CHART_STEP_S / 3600 for k in buckets]
    vs = [statistics.median(b) for b in buckets.values()]
    if len(ts) < 2:
      return None
    slope = statistics.linear_regression(ts, vs).slope  # V per hour
    if slope >= -0.01:
      return None
    now_v = statistics.median(p[1] for p in pts[:MEDIAN_N])
    return max(0.0, (now_v - limit) / -slope)

  def chart(self) -> list[list]:
    """[t, median volts, ignition any] per CHART_STEP_S bucket."""
    with self._lock:
      data = list(self.samples)
    out, bucket = [], []
    for s in data:
      if bucket and s[0] // CHART_STEP_S != bucket[0][0] // CHART_STEP_S:
        out.append(_bucket(bucket))
        bucket = []
      bucket.append(s)
    if bucket:
      out.append(_bucket(bucket))
    return out


def _bucket(b: list) -> list:
  return [b[0][0] // CHART_STEP_S * CHART_STEP_S, round(statistics.median(s[1] for s in b), 2), int(any(s[2] for s in b))]
