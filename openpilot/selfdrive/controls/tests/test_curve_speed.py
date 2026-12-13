"""CurveSpeed judges each point of the model's plan at the speed the car reaches there holding the model's ask, never
above the plan: the pull-away a plan asks for out of a corner no longer reads as a curve taken too
fast, and a plan that is not faster than the car reads exactly as upstream (#39307)."""
import numpy as np

from openpilot.cereal import messaging
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed, LOOKAHEAD_TIME, MAX_LAT_ACCEL, MAX_ACCEL_OFFSET
from openpilot.selfdrive.modeld.constants import ModelConstants

T = np.array(ModelConstants.T_IDXS)


def model(v, yaw, a_ask):
  m = messaging.new_message('modelV2').modelV2
  m.position.t = T.tolist()
  m.velocity.x = [float(x) for x in v]
  m.orientationRate.z = [float(x) for x in yaw]
  m.action.desiredAcceleration = float(a_ask)
  return m


def upstream_trips(m, roll):
  for t, v, yaw in zip(m.position.t, m.velocity.x, m.orientationRate.z, strict=False):
    if t < LOOKAHEAD_TIME and abs(v * yaw - ACCELERATION_DUE_TO_GRAVITY * roll) >= MAX_LAT_ACCEL:
      return True
  return False


def settle(m, roll, v_ego, n=40):
  cs = CurveSpeed(0.05)
  for _ in range(n):
    off = cs.update(m, roll, v_ego)
  return off


def test_pulling_away_out_of_a_corner_keeps_the_ask():
  # route 0000012c t=395.6: 5.0 m/s (1.4 m/s2) on an 18 m corner that opens after 2.5 s, the model asking +0.4 now and
  # planning 5 -> 10 m/s by 4 s, most of it once the corner opens
  v = 5. + np.minimum(T, 4.) * 1.25
  kappa = np.interp(T, [0., 2.5, 4.], [1 / 18., 1 / 18., 0.])
  m = model(v, v * kappa, 0.4)
  assert upstream_trips(m, 0.)  # the plan's own pull-away read as too fast
  assert settle(m, 0., 5.) == 0.


def test_slowing_into_a_curve_is_unchanged():
  # 20 m/s planned down to 12 m/s into a 40 m curve (3.6 m/s2 at 12 m/s)
  v = np.maximum(20. - 2. * T, 12.)
  m = model(v, v * np.where(T > 3., 1 / 40., 0.), -1.0)
  assert upstream_trips(m, 0.)
  assert settle(m, 0., 20.) == -MAX_ACCEL_OFFSET


def test_never_trips_where_upstream_would_not_and_matches_a_plan_no_faster_than_the_car():
  rng = np.random.default_rng(0)
  for _ in range(2000):
    v_ego = rng.uniform(0., 30.)
    v = np.clip(v_ego + rng.uniform(-3., 3.) * np.minimum(T, rng.uniform(0.5, 6.)), 0., 40.)
    yaw = rng.uniform(-0.6, 0.6) * np.interp(T, [0., rng.uniform(0., 10.), 10.], [rng.uniform(0., 1.), 1., rng.uniform(0., 1.)])
    roll = rng.uniform(-0.05, 0.05)
    m = model(v, yaw, rng.uniform(-2., 2.))
    trips = settle(m, roll, v_ego, n=1) < 0.
    assert not trips or upstream_trips(m, roll)
    if np.all(v <= v_ego):
      assert trips == upstream_trips(m, roll)


def test_speeding_up_into_a_curve_within_the_action_time_still_trips():
  # 8 m/s asking +2.0 into a 25 m curve 0.5 s on: 10 m/s there (4.0 m/s2); at the car's speed it would read 2.6
  v = 8. + 2. * T
  m = model(v, v * np.where((T >= 0.5) & (T <= 1.0), 1 / 25., 0.), 2.0)
  assert settle(m, 0., 8.) == -MAX_ACCEL_OFFSET


def test_accelerating_into_a_curve_seconds_ahead_still_trips():
  # review: 15 m/s asking +1.0, planned 18 m/s at 3 s into a 100 m curve (3.24 m/s2 at the speed the car reaches)
  v = 15. + np.minimum(T, 3.)
  m = model(v, v * np.where((T >= 2.5) & (T <= 4.), 1 / 100., 0.), 1.0)
  assert settle(m, 0., 15.) == -MAX_ACCEL_OFFSET
