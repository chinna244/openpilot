"""The painted line (or the first stripe of a crosswalk) at a STOP sign, from the road camera's brightness alone.

Each frame is read on the road plane in metres (camera pitch, yaw and height from extrinsicsCalibration): how much brighter a
0.5 m stripe is than the road before and after it, in four quarters of the lane. Paint stays at one place on the road while the
car moves, so the frames are added up per place on the road (dead-reckoned): an arrow, a kerb or a reflection is not across the
lane at one place in all of them. Study 2026-12-28, ~/scratch/r8c: found on 62 of 66 passes, first seen about 11 m ahead, the
first distance more than 1 m off once; a stripe claimed on 7 of 56 passes without a line."""
import math

import numpy as np

STEP_M = .1
NEAR_M, FAR_M = 4.4, 14.8  # m ahead of the camera: the hood hides the road nearer, farther a stripe is a pixel or two
USE_FAR_M = 14.
QUARTERS_M = (-1.35, -.45, .45, 1.35)
SLANTS = (-.3, -.15, 0., .15, .3)  # m along the road per m across it
HOOD_ROW = .8  # of the image height
MIN_STRENGTH = .03  # of the road's brightness, averaged over the frames
MIN_FRAMES = 5
SEARCH_BEFORE_M, SEARCH_PAST_M = 4., 7.  # the line sits this far before / past the sign
NEXT_SIGN_M = 15.  # a sign this much farther than the tracked one is the next one: not looked at until the tracked one is
SIGN_BEHIND_M = 9.  # ... this far behind
SEARCH_EVERY_M = .5  # of travel; two searches in a row must agree
AGREE_M, KEEP_M = .5, .9
MAX_FRAMES = 60

_D = np.arange(NEAR_M, FAR_M + STEP_M / 2, STEP_M)
_X = np.array(QUARTERS_M)[:, None] + np.linspace(-.4, .4, 9)[None]


class RoadProfile:
  """The stripe strength at each distance (rows) in each quarter of the lane (columns) of one frame."""

  def __init__(self, width: int, height: int, focal: float, pitch: float, yaw: float, camera_height: float):
    self.key = (width, height, focal, pitch, yaw, camera_height)
    d = _D[:, None, None]
    y = np.broadcast_to(height / 2 + focal * (camera_height / d - math.tan(pitch)), (len(_D),) + _X.shape)
    x = width / 2 + focal * (_X[None] / d - math.tan(yaw))
    self.hidden = y[:, 0, 0] >= height * HOOD_ROW
    y, x = np.clip(y, 0, height - 2), np.clip(x, 0, width - 2)
    self.row, self.col = y.astype(np.intp), x.astype(np.intp)
    fy, fx = (y - self.row).astype(np.float32), (x - self.col).astype(np.float32)
    self.weights = ((1 - fy) * (1 - fx), fy * (1 - fx), (1 - fy) * fx, fy * fx)

  def read(self, luma: np.ndarray) -> np.ndarray:
    r, c, w = self.row, self.col, self.weights
    road = (luma[r, c] * w[0] + luma[r + 1, c] * w[1] + luma[r, c + 1] * w[2] + luma[r + 1, c + 1] * w[3]).mean(2)
    total = np.vstack([np.zeros((1, road.shape[1])), np.cumsum(road, 0)])
    n = np.arange(len(road))

    def mean(lo, hi):
      a, b = np.clip(n + lo, 0, len(road)), np.clip(n + hi + 1, 0, len(road))
      return (total[b] - total[a]) / np.maximum(b - a, 1)[:, None]
    strength = (mean(-2, 2) - np.maximum(mean(-9, -5), mean(5, 9))) / (np.median(road, 0) + 12.)
    strength = np.clip(strength, -.15, .6).astype(np.float32)
    strength[self.hidden] = np.nan
    strength[:9] = strength[-9:] = np.nan
    return strength


def find_line(profiles: np.ndarray, at: np.ndarray, places: np.ndarray) -> float | None:
  """The first place (m on the odometer) with a stripe across the lane, None without one."""
  best = np.full(len(places), -1.)
  frames = np.arange(len(at))[None]
  for slant in SLANTS:
    quarters = np.empty((len(places), len(QUARTERS_M)))
    for q, across in enumerate(QUARTERS_M):
      d = places[:, None] + slant * across - at[None]
      i = np.rint((d - NEAR_M) / STEP_M).astype(np.intp)
      ok = (i >= 0) & (i < len(_D)) & (d < USE_FAR_M)
      v = profiles[frames, np.clip(i, 0, len(_D) - 1), q]
      ok &= ~np.isnan(v)
      count = ok.sum(1)
      quarters[:, q] = np.where(count >= MIN_FRAMES, np.where(ok, v, 0.).sum(1) / np.maximum(count, 1), -1.)
    best = np.maximum(best, np.sort(quarters, 1)[:, 1] - .02 * abs(slant))  # one quarter may be worn
  floor = max(MIN_STRENGTH, .5 * float(best.max())) if len(best) else math.inf
  for i in range(1, len(best) - 1):
    if best[i] >= floor and best[i] >= best[i - 1] and best[i] >= best[i + 1]:
      return float(places[i])
  return None


def belongs(past_sign: float) -> bool:
  """a line this far past the sign can be that sign's"""
  return -SEARCH_BEFORE_M - 1. <= past_sign <= SEARCH_PAST_M + 1.


class StopLineFinder:
  """update() per frame -> the line's distance from the camera (m, below 0 once passed) or None. The sign's camera range says
  where to look. Once found it is kept and refined within KEEP_M; it is forgotten with the sign (reset)."""

  def __init__(self):
    self.odometer = 0.
    self.reset()

  def reset(self):
    self.profiles: list[np.ndarray] = []
    self.at: list[float] = []
    self.sign: float | None = None
    self.line: float | None = None
    self.last: float | None = None
    self.searched = -math.inf

  def travel(self, distance: float):
    self.odometer += max(0., distance)

  def see_sign(self, distance: float):
    """the sign's range from the camera now"""
    self.sign = self.odometer + distance

  def is_next_sign(self, distance: float) -> bool:
    return self.sign is not None and self.odometer + distance - self.sign > NEXT_SIGN_M

  def add(self, profile: np.ndarray, behind: float = 0.):
    """a frame's profile, taken `behind` m ago"""
    at = self.odometer - behind
    if self.at and at - self.at[-1] < .04:
      return  # stopped: the same view again adds nothing
    self.profiles.append(profile)
    self.at.append(at)
    if len(self.at) > MAX_FRAMES:
      del self.profiles[0], self.at[0]

  def search(self):
    if self.sign is None or len(self.at) < MIN_FRAMES or self.odometer - self.searched < SEARCH_EVERY_M:
      return
    self.searched = self.odometer
    places = np.arange(max(self.odometer + NEAR_M + .2, self.sign - SEARCH_BEFORE_M), self.sign + SEARCH_PAST_M, STEP_M)
    found = find_line(np.array(self.profiles), np.array(self.at), places) if len(places) >= 8 else None
    if found is not None and self.last is not None and abs(found - self.last) < AGREE_M and (
        self.line is None or abs(found - self.line) < KEEP_M):
      self.line = found
    self.last = found
    if self.line is not None and not belongs(self.line - self.sign):
      self.line = None  # the sign was ranged anew, elsewhere

  def distance(self) -> float | None:
    return None if self.line is None else self.line - self.odometer
