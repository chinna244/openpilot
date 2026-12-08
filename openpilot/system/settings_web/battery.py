"""Car battery voltage over the last two days, for the app's chart and the early low-battery warning.

The panda's reading is instantaneous and dips under load, so the warning reads a median of the last
minutes, and the time left comes from the parked trend (least squares over 5-minute medians of the last 2 h).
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


class BatteryLog:
  def __init__(self):
    self._lock = threading.Lock()
    self.samples: list[list] = [s for s in storage.load_json(FILE, []) if isinstance(s, list) and len(s) == 3]  # [wall t, volts, ignition]
    self._saved_t = 0.0

  def add(self, t: float, volts: float, ignition: bool) -> None:
    with self._lock:
      self.samples.append([round(t), round(volts, 3), int(bool(ignition))])
      # in time order even if the wall clock stepped back (a reading "from the future" is dropped)
      self.samples = [s for s in self.samples if 0 <= t - s[0] <= KEEP_S]

  def save(self, now: float, force: bool = False) -> None:
    if force or now - self._saved_t >= SAVE_S:
      with self._lock:
        data = list(self.samples)
      storage.save_json(FILE, data)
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
