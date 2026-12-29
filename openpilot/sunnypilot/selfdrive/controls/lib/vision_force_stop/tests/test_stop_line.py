"""The painted line at a STOP sign (stop_line.py, stop_lined.py) on a drawn road: paint placed in metres, the car driving at it."""
import math
import random
from types import SimpleNamespace

import numpy as np

from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop import stop_line as S
from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.stop_confirm import STOP_SIGN_HEIGHT_M
from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.stop_lined import StopLined

W, H, F, PITCH, YAW, HEIGHT = 1344, 760, 1141.5, .04, -.018, 1.338
rows = np.arange(H)
TAN = (rows - H / 2) / F + math.tan(PITCH)
GROUND = np.where(TAN > .01, HEIGHT / np.maximum(TAN, .01), np.inf)  # m ahead of the camera, per image row
ACROSS = ((np.arange(W) - W / 2) / F + math.tan(YAW))[None] * np.where(np.isfinite(GROUND), GROUND, 0.)[:, None]


def draw(at, paint, road=60, noise=3., seed=0):
  """paint: (start m, end m, left m, right m) on the odometer"""
  image = np.random.default_rng(seed).normal(road, noise, (H, W))
  place = np.where(np.isfinite(GROUND), GROUND, -1e9)[:, None] + at
  for start, end, left, right in paint:
    image[(place >= start) & (place < end) & (ACROSS >= left) & (ACROSS < right)] = road * 2.2
  return np.clip(image, 0, 255).astype(np.uint8)


def approach(paint, sign=30., v=6., stop=26., **kw):
  f = S.StopLineFinder()
  profile = S.RoadProfile(W, H, F, PITCH, YAW, HEIGHT)
  out = []
  for i in range(int(stop / (v * .1))):
    f.travel(v * .1 if i else 0.)
    f.see_sign(sign - f.odometer)
    f.add(profile.read(draw(f.odometer, paint, seed=i, **kw)))
    f.search()
    out.append((f.odometer, f.line))
  return out


def test_line_is_found_early_and_exactly():
  for line in (28., 30., 34.):
    out = approach([(line - .25, line + .25, -2., 2.)], stop=line - 4.)
    first = next(o for o in out if o[1] is not None)
    assert line - first[0] > 9.
    assert all(abs(found - line) < .3 for _, found in out if found is not None)


def test_crosswalk_stops_before_its_first_stripe():
  out = approach([(30., 30.3, -4., 4.), (33., 33.3, -4., 4.)])
  assert abs(out[-1][1] - 30.15) < .3


def test_paint_not_across_the_lane_is_no_line():
  for paint in ([(20., 45., -1.9, -1.7), (20., 45., 1.7, 1.9)],  # lane lines
                [(29., 32., -.2, .2), (30., 30.5, -.9, .3)],  # an arrow
                [(29.8, 30.2, 1., 4.)]):  # beside the lane
    assert all(line is None for _, line in approach(paint))
  assert all(line is None for _, line in approach([], noise=12.))


def test_a_seam_too_faint_to_be_paint_is_no_line():
  def seam(at, i):
    image = draw(at, [], noise=0.)
    place = np.where(np.isfinite(GROUND), GROUND, -1e9)[:, None] + at
    return np.where((place >= 29.75) & (place < 30.25), image + 1, image).astype(np.uint8)
  f, profile = S.StopLineFinder(), S.RoadProfile(W, H, F, PITCH, YAW, HEIGHT)
  for i in range(40):
    f.travel(.6 if i else 0.)
    f.see_sign(30. - f.odometer)
    f.add(profile.read(seam(f.odometer, i)))
    f.search()
    assert f.line is None


def test_one_search_alone_is_not_believed(monkeypatch):
  answers = iter([30., None, 31., 34., 34.2, 34.1])
  monkeypatch.setattr(S, 'find_line', lambda *a: next(answers))
  f, seen = S.StopLineFinder(), []
  for _ in range(S.MIN_FRAMES + 5):
    f.travel(.5)
    f.see_sign(32. - f.odometer)
    f.add(np.zeros((len(S._D), 4), np.float32))
    f.search()
    seen.append(f.line)
  assert seen[-6:] == [None, None, None, None, 34.2, 34.1]


def test_line_far_from_the_sign_is_not_its():
  assert all(line is None for _, line in approach([(22., 22.5, -2., 2.)], stop=26.))


def test_standing_still_keeps_the_line_and_the_memory():
  f = S.StopLineFinder()
  f.see_sign(10.)
  for _ in range(500):
    f.add(np.zeros((len(S._D), 4), np.float32))
  assert len(f.at) == 1


class Messages(dict):
  def __init__(self):
    super().__init__(extrinsicsCalibration=SimpleNamespace(rpyCalib=[0., PITCH, YAW], height=[HEIGHT]))
    self.logMonoTime = {'extrinsicsCalibration': 1, 'customReserved11': 0}
    self.seen = {'customReserved11': False}


def sign_message(sm, now, distance, frame_id):
  tall = F * STOP_SIGN_HEIGHT_M / distance
  box = [int(W / 2), 200, int(W / 2 + tall), int(200 + tall)]
  sm['customReserved11'] = SimpleNamespace(stopObservedMonoTime=int(now * 1e9), stopFrameEofTime=int(now * 1e9), stopFrameId=frame_id,
                                           stopImageWidth=W, stopImageHeight=H, stopValid=True, stopConfidences=[.9], stopBoxes=box)
  sm.logMonoTime['customReserved11'] = int(now * 1e9)
  sm.seen['customReserved11'] = True


def drive(paint, sign, seconds=8., v=6., frame=None, sign_until=1e9):
  pos = [0.]
  lined = StopLined(frame or (lambda: (draw(pos[0], paint, seed=int(pos[0] * 10)), W, H, 0.)))
  sm, out = Messages(), []
  for i in range(int(seconds * 10)):
    now = 100. + i * .1
    pos[0] = i * .1 * v
    sm['carState'] = SimpleNamespace(vEgo=v)
    if i % 5 == 0 and 7. < sign - pos[0] < 32. and pos[0] < sign_until:
      sign_message(sm, now, sign - pos[0], i + 1)
    out.append((pos[0], *lined.tick(sm, now)))
  return out


def test_stop_lined_tells_line_and_sign_and_lets_go():
  out = drive([(31.75, 32.25, -2., 2.)], 32., seconds=9.)
  known = [(p, line) for p, line, _ in out if line is not None]
  assert known and 32. - known[0][0] > 8.
  assert all(abs(p + line - 32.) < .5 for p, line in known)
  assert out[0][1:] == (None, None) or out[0][2] > 25.
  assert out[-1][1:] == (None, None)  # 22 m past it


def test_stop_lined_sleeps_without_a_sign():
  asked = []
  drive([], 1e6, frame=lambda: asked.append(1))
  assert not asked


def test_stop_lined_without_frames_or_with_old_ones_tells_no_line():
  assert all(line is None for _, line, _ in drive([], 32., frame=lambda: None))
  pos = iter(np.arange(0., 60., .6))
  late = lambda: (draw(next(pos), [(31.75, 32.25, -2., 2.)]), W, H, .4)  # noqa: E731
  assert all(line is None for _, line, _ in drive([], 32., frame=late))


def test_stop_lined_sign_distance_is_the_signs_and_not_over_its_speed():
  known = [(p, sign) for p, _, sign in drive([], 32., seconds=5.) if sign is not None]
  assert known and all(abs(p + sign - 32.) < 1. for p, sign in known)
  assert all(sign is None for _, _, sign in drive([], 60., v=19., seconds=3.))


def test_fuzz_never_a_line_outside_the_window():
  rng = random.Random(4)
  for _ in range(12):
    paint = [(a := rng.uniform(5., 45.), a + rng.uniform(.2, .8), rng.uniform(-3., 0.), rng.uniform(0., 3.)) for _ in range(4)]
    sign = rng.uniform(25., 35.)
    for _, line in approach(paint, sign=sign, v=rng.uniform(2., 9.)):
      assert line is None or sign - S.SEARCH_BEFORE_M - 1. <= line <= sign + S.SEARCH_PAST_M + 1.


def test_stop_lined_two_signs_in_a_row_each_get_their_own_line():
  for gap in (25., 30., 36., 42., 60.):
    pos, sm, out = [0.], Messages(), []
    paint = [(29.75, 30.25, -2., 2.), (29.75 + gap, 30.25 + gap, -2., 2.)]
    lined = StopLined(lambda pos=pos, paint=paint: (draw(pos[0], paint, seed=int(pos[0] * 10)), W, H, 0.))
    for i in range(int((gap + 45.) / .6)):
      now, pos[0] = 100. + i * .1, i * .6
      sm['carState'] = SimpleNamespace(vEgo=6.)
      seen = [s - pos[0] for s in (30., 30. + gap) if 7. < s - pos[0] < 32.]
      if i % 4 == 0 and seen:
        sign_message(sm, now, seen[(i // 4) % len(seen)], i + 1)
      line, sign = lined.tick(sm, now)
      if line is not None:
        out.append((pos[0], pos[0] + line))
        assert abs(line - sign) < 8.1
    for at in (30., 30. + gap):
      assert any(abs(found - at) < .5 and at - p > 6. for p, found in out), (gap, at)
    assert all(min(abs(found - 30.), abs(found - 30. - gap)) < .5 for _, found in out)
