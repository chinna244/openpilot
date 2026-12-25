import math
import random
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.turn_launch import (TurnLaunch, LIFT_MAX, LIFT_RISE, LIFT_FALL, STEER_DRAG, LAUNCH_ACCEL_BP,
                                                                    LAUNCH_ACCEL_V)
from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.force_stop import StopPlan

DT = 0.05
MPH = 0.44704
T = [10. * (i / 32.) ** 2 for i in range(33)]


def lead(present=False, d=10., v=0., y=0., radar=True):
  return NS(present=present, dRel=d, vLead=v, yRel=y, radar=radar)


def sm(v=2., accel=0.3, left=True, right=False, gas=False, brake=False, angle=0., curvature=0., end=24. * MPH, lead1=None, lead2=None, radius=None):
  vel = [v + (end - v) * t / 10. for t in T]
  arc = [v * t + (end - v) * t * t / 20. for t in T]
  px = [radius * math.sin(s / radius) for s in arc] if radius else arc
  py = [-radius * (1. - math.cos(s / radius)) for s in arc] if radius else [0.] * len(T)  # y is to the right, a left turn
  return {'carState': NS(leftBlinker=left, rightBlinker=right, gasPressed=gas, brakePressed=brake, steeringAngleDeg=angle),
          'modelV2': NS(action=NS(desiredAcceleration=accel), velocity=NS(x=vel, t=T),
                        position=NS(x=px, y=py, t=T)),
          'controlsState': NS(curvature=curvature, forceDecel=False),
          'radarState': NS(leadOne=lead1 or lead(), leadTwo=lead2 or lead())}


def armed(lifted=True):
  launch = TurnLaunch(DT)
  assert launch.update(sm(v=0., accel=0.), 0., 0., block=False) == 0.
  if lifted:
    for _ in range(20):
      step(launch)
    assert launch.lift == pytest.approx(LIFT_MAX)
  return launch


def step(launch, v=2., accel=0.3, block=False, **kw):
  return launch.update(sm(v=v, accel=accel, **kw), v, accel, block=block)


def test_lifts_a_slow_model_to_the_profile():
  launch = armed()
  assert step(launch, accel=1.0) == pytest.approx(LIFT_MAX - LIFT_FALL * DT)
  for _ in range(10):
    out = step(launch, accel=1.0)
  assert out == pytest.approx(_profile(2.) - 1.0)


def _profile(v):
  import numpy as np
  return float(np.interp(v, LAUNCH_ACCEL_BP, LAUNCH_ACCEL_V))


def test_turned_wheel_adds_the_drag():
  launch = armed()
  for _ in range(20):
    out = step(launch, angle=-150.)
  assert out == pytest.approx(LIFT_MAX + STEER_DRAG)


def test_only_after_a_stop_and_once():
  rolling = TurnLaunch(DT)
  assert all(step(rolling) == 0. for _ in range(40))
  launch = armed()
  step(launch, v=16. * MPH)
  for _ in range(20):
    out = step(launch)
  assert out == 0.


@pytest.mark.parametrize('kw', [{'left': False}, {'right': True}, {'left': False, 'right': False}, {'accel': 0.}, {'end': 11. * MPH}, {'curvature': 0.7},
                                {'lead1': lead(True, 10., 2.)}, {'lead2': lead(True, 10., 2.)}, {'lead1': lead(True, math.nan, math.nan)},
                                {'end': math.nan}, {'angle': math.nan}])
def test_never_starts_without_each_condition(kw):
  launch = armed(lifted=False)
  assert all(step(launch, **kw) == 0. for _ in range(40))
  launch = armed()
  for _ in range(8):
    out = step(launch, **kw)
  assert out == 0.


def test_a_far_or_leaving_lead_does_not_stop_it():
  for far in (lead(True, 26., 0.), lead(True, 10., 5.)):
    launch = armed(lifted=False)
    for _ in range(20):
      out = step(launch, lead1=far)
    assert out == pytest.approx(LIFT_MAX)


@pytest.mark.parametrize('kw', [{'brake': True}, {'gas': True}, {'block': True}, {'accel': -0.1}, {'accel': -2.}, {'accel': math.nan}])
def test_hazards_drop_it_at_once(kw):
  assert step(armed(), **kw) == 0.


def test_a_brake_ends_it_until_the_next_stop():
  launch = armed()
  step(launch, brake=True)
  assert all(step(launch) == 0. for _ in range(40))
  step(launch, v=0., accel=0.)
  for _ in range(20):
    out = step(launch)
  assert out == pytest.approx(LIFT_MAX)


def test_bounds_hold_for_any_input():
  rng = random.Random(0)
  launch, prev, lifted = TurnLaunch(DT), 0., 0
  v = accel = 0.
  for i in range(30000):
    if i % 60 == 0:
      v, accel = 0., rng.uniform(-1., 1.5)
    v = min(max(v + rng.uniform(-0.05, 0.12), 0.), 9.)
    accel = min(max(accel + rng.uniform(-0.1, 0.1), -3.), 2.) if rng.random() > 0.01 else math.nan
    kw = {'brake': rng.random() < 0.01, 'gas': rng.random() < 0.01, 'block': rng.random() < 0.01, 'angle': rng.uniform(-400, 400)}
    out = step(launch, v=v, accel=accel, **kw)
    assert math.isfinite(out) and 0. <= out <= LIFT_MAX + STEER_DRAG + 1e-9
    assert out - prev <= LIFT_RISE * DT + 1e-9
    if kw['brake'] or kw['gas'] or kw['block'] or not accel > 0.:
      assert out == 0.
    elif out < prev:
      assert prev - out <= LIFT_FALL * DT + 1e-9
    lifted += out > 0.1
    prev = out
  assert lifted > 1000


def planner(brand='mazda', op_long=True, launch=None):
  return NS(turn_launch=launch, CP=NS(brand=brand, openpilotLongitudinalControl=op_long), fcw=False, force_stop_plan=StopPlan())


def hook(o, stop=False, reset=False, **kw):
  return LongitudinalPlanner.update_turn_launch(o, sm(**kw), 2., reset, 0.3, stop)


def test_planner_hook_raises_only_the_candidate_on_mazda_op_long():
  assert hook(planner(launch=armed())) == pytest.approx(0.3 + LIFT_MAX, abs=0.02)
  assert hook(planner(brand='toyota', launch=armed())) == 0.3
  assert hook(planner(op_long=False, launch=armed())) == 0.3


def test_planner_hook_drops_it_for_stops_and_hazards():
  assert hook(planner(launch=armed()), stop=True) == 0.3
  assert hook(planner(launch=armed()), reset=True) == 0.3
  for plan in (StopPlan(forcing=True), StopPlan(obstacle_m=5.), StopPlan(speed_ceiling_mps=3.)):
    o = planner(launch=armed())
    o.force_stop_plan = plan
    assert hook(o) == 0.3
  o = planner(launch=armed())
  o.fcw = True
  assert hook(o) == 0.3
  data = sm()
  data['controlsState'].forceDecel = True
  assert LongitudinalPlanner.update_turn_launch(planner(launch=armed()), data, 2., False, 0.75, False) == 0.75


def test_planner_hook_survives_an_error():
  o = planner(launch=armed())
  assert LongitudinalPlanner.update_turn_launch(o, {}, 2., False, 0.75, False) == 0.75
  assert o.turn_launch is None
  assert hook(o) == 0.3


# ---------- through the whole host planner (LongitudinalPlanner.update)
def run_planners(secs=5., v_set=30. * MPH, lead_d=None, accel=0.3, stop=False, cap=None, follow=False):
  """The planner with and without the turn launch on one signalled pull-away from a stop; rows of (with, without)."""
  from collections import defaultdict

  from opendbc.car.mazda.interface import CarInterface
  from opendbc.car.mazda.values import CAR
  from opendbc.car.structs import car
  from openpilot.cereal import custom, log, messaging
  from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState

  class PSM(dict):
    valid = alive = defaultdict(lambda: True)
    logMonoTime = defaultdict(int)

    def all_checks(self, service_list=None):
      return True

  CP = CarInterface.get_non_essential_params(CAR.MAZDA_CX5_2022)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.MAZDA_CX5_2022)
  CP.openpilotLongitudinalControl = True
  planners = [LongitudinalPlanner(CP, CP_SP), LongitudinalPlanner(CP, CP_SP)]
  planners[1].turn_launch = None
  if cap is not None:
    for p in planners:
      p.update_pre_turn = lambda sm: cap
  v, rows = 0., []
  for i in range(int(secs / DT)):
    cs = car.CarState(vEgo=v, aEgo=0., standstill=v < .01, vCruise=v_set * 3.6, vCruiseCluster=v_set * 3.6, leftBlinker=True,
                      steeringAngleDeg=100.)
    cs.cruiseState.enabled = True
    model = log.ModelDataV2()
    model.init('leadsV3', 3)
    for ml in model.leadsV3:  # as modelV2 always sends them: six points each (radar_stop reads x[0])
      ml.x = [0.] * 6
    model.velocity.t, model.velocity.x = T, [v + (24. * MPH - v) * t / 10. for t in T]
    model.position.t, model.position.x = T, [v * t + (24. * MPH - v) * t * t / 20. for t in T]
    model.action.desiredAcceleration, model.action.shouldStop = accel, stop
    radar = log.RadarState()
    if lead_d is not None:
      radar.leadOne.present, radar.leadOne.dRel, radar.leadOne.vLead, radar.leadOne.vRel = True, lead_d, 0., -v
    PSM.logMonoTime['modelV2'] = int((100. + i * DT) * 1e9)
    data = PSM({'radarState': radar, 'modelV2': model, 'carState': cs,
                'controlsState': log.ControlsState(longControlState=LongCtrlState.pid),
                'selfdriveState': log.SelfdriveState(), 'vehicleParameters': log.VehicleParameters(),
                'carControl': car.CarControl(enabled=True, longActive=True), 'carStateSP': custom.CarStateSP(),
                'liveMapDataSP': custom.LiveMapDataSP(), 'gpsLocation': log.GpsLocationData(), 'gpsLocationExternal': log.GpsLocationData(),
                'customReserved11': messaging.new_message('customReserved11').customReserved11,
                'customReserved12': messaging.new_message('customReserved12').customReserved12})
    for p in planners:
      p.update(data)
    rows.append([(p.a_target_published, float(p.output_a_target), p.v_desired_filter.x, p.a_cruise, p.output_should_stop) for p in planners])
    if not stop:
      v += (planners[0].a_target_published if follow else 0.75) * DT
  return rows


def test_full_planner_lifts_only_what_is_published():
  rows = run_planners()
  assert max(new[0] - old[0] for new, old in rows) == pytest.approx(LIFT_MAX + STEER_DRAG, abs=0.02)
  for new, old in rows:
    assert 0. <= new[0] - old[0] <= LIFT_MAX + STEER_DRAG + 1e-6
    assert new[1] == old[1] and new[3:] == old[3:]  # its own ask, cruise state and stop are the same with and without it


def test_full_planner_other_candidates_still_hold_it():
  for new, old in run_planners(v_set=3. * MPH):  # the set speed is reached: the cruise candidate holds the plan
    assert new[0] <= max(old[0], old[3]) + 1e-6
  assert all(new[0] == old[0] for new, old in run_planners(lead_d=5.))
  assert all(new == old for new, old in run_planners(stop=True))


def test_full_planner_map_caps_still_hold_it():
  rows = run_planners(cap=0.9)  # over the model's 0.3, under the lifted ask
  assert max(new[0] for new, _ in rows) == pytest.approx(0.9)
  assert all(new[0] == old[0] for new, old in run_planners(cap=0.3))


def test_a_plan_that_does_not_gain_speed_soon_is_not_lifted():
  launch = armed(lifted=False)
  for _ in range(40):
    data = sm()
    data['modelV2'].velocity.x = [2. if t < 5. else 24. * MPH for t in T]  # waits, then goes
    assert launch.update(data, 2., 0.75, block=False) == 0.


def test_the_planner_never_thinks_a_lifted_car_is_slower_than_it_is():
  # review: the speed filter lagged a lifted car by 0.8 m/s, and the lead MPC braked late
  v = 0.
  lifted = 0
  for new, _ in run_planners(follow=True):
    if new[0] > new[1]:
      lifted += 1
      assert new[2] >= v - 1e-6
      assert new[2] <= v + 0.1
    v += new[0] * DT
  assert lifted > 40


def test_easing_model_is_filled_in_until_it_brakes():
  # route 00000046 d6e3d195df t=304: the model eased to 0.5 mid-turn and the car stalled at 9 mph
  launch = armed(lifted=False)
  sent = []
  for accel in (0.9, 0.6, 0.3, 0.05):
    for _ in range(30):
      out = step(launch, accel=accel)
    sent.append(accel + out)
  for a, s in zip((0.9, 0.6, 0.3), sent):
    assert s == pytest.approx(a + min(LIFT_MAX, _profile(2.) - a))
  assert sent[3] == pytest.approx(0.05 + min(LIFT_MAX, _profile(2.) - 0.05) / 2)  # barely pulling: half
  assert sent == sorted(sent, reverse=True)  # an easing model is never sent more
  assert step(launch, accel=0.) == 0.  # not pulling: gone at once
  assert step(launch, accel=0.3) == pytest.approx(LIFT_RISE * DT)  # pulling again: rises from nothing
  launch = armed()
  assert step(launch, accel=-0.01) == 0.  # braking: gone at once


def test_a_hazard_ends_it_until_the_next_stop():
  launch = armed()
  assert launch.update(sm(), 2., 0.75, block=False, hazard=True) == 0.
  assert all(step(launch) == 0. for _ in range(40))
  # at the stop itself the plan still says stop: that does not disarm the launch from it
  launch.update(sm(v=0., accel=0.), 0., 0., block=False, hazard=True)
  for _ in range(20):
    out = step(launch)
  assert out == pytest.approx(LIFT_MAX)


def test_drag_does_not_lift_a_model_already_over_the_profile():
  launch = armed(lifted=False)
  assert all(step(launch, accel=1.5, angle=150.) == 0. for _ in range(40))


def lift_with(**kw):
  launch = armed(lifted=False)
  for _ in range(20):
    out = step(launch, radius=12., **kw)
  return out


def test_a_camera_lead_beside_the_turn_does_not_stop_it():
  # route 00000036 8ad3cb9477 t=376.9 and t=380.1: nothing in the road
  for d, y in ((20., 1.5), (16., 2.8), (24., 1.4)):
    phantom = lead(True, d, 4., y=y, radar=False)
    assert lift_with(lead1=phantom) == pytest.approx(LIFT_MAX)
    assert lift_with(lead2=phantom) == pytest.approx(LIFT_MAX)
    assert lift_with(lead1=lead(True, d, 4., y=y, radar=True)) == 0.  # the radar sees it: it is there
    assert lift_with(lead1=phantom, lead2=lead(True, 10., 2.)) == 0.


def test_on_a_right_every_near_camera_lead_stops_it():
  # route 0000006b 9f6c02acad seg 1 t=3.9: a pickup crossing on a right on red, 8 m, 3 mph faster, camera only
  for d, v, y in ((8., 3.4, 3.), (20., 4., 1.5), (16., 4., -2.8), (24., 4., 1.4)):
    for which in ('lead1', 'lead2'):
      launch = armed(lifted=False)
      assert all(step(launch, left=False, right=True, **{which: lead(True, d, v, y=y, radar=False)}) == 0. for _ in range(20))
  for away in (lead(True, 26., 0., radar=False), lead(True, 10., 5., radar=False)):  # far, or pulling away
    launch = armed(lifted=False)
    for _ in range(20):
      out = step(launch, left=False, right=True, lead1=away)
    assert out == pytest.approx(LIFT_MAX)


def test_a_camera_lead_on_the_path_or_close_still_stops_it():
  for s in (10., 12., 14., 16.):  # driving the same turn ahead of us
    d, y = 12. * math.sin(s / 12.) - 1.52, 12. * (1. - math.cos(s / 12.))
    assert lift_with(lead1=lead(True, max(d, 8.), 3., y=y, radar=False)) == 0.
  assert lift_with(lead1=lead(True, 7.9, 3., y=-6., radar=False)) == 0.
  for v in (0., 1.9, math.nan):  # stopped in the junction, crossing it
    assert lift_with(lead1=lead(True, 16., v, y=2.8, radar=False)) == 0.
  for d, y in ((math.nan, 0.), (15., math.nan)):
    assert lift_with(lead1=lead(True, d, 3., y=y, radar=False)) == 0.
  launch = armed(lifted=False)
  for _ in range(20):
    data = sm(radius=12., lead1=lead(True, 20., 4., y=1.5, radar=False))
    data['modelV2'].position = NS(x=[], y=[], t=[])
    assert launch.update(data, 2., 0.75, block=False) == 0.


# ---------- a turn slowed for without stopping
def rolled(**kw):
  """Slowed to 5 mph by the model for a left, never stopped."""
  launch = TurnLaunch(DT)
  for _ in range(25):
    assert step(launch, v=2.3, accel=-0.5, **kw) == 0.
  return launch


def after(launch, n=30, **kw):
  for _ in range(n):
    out = step(launch, **{'angle': 100., **kw})
  return out


def test_a_rolling_yield_is_lifted_once_turned_in():
  # route 00000038 b4f0380725 t=295: an oncoming van passed, 5.1 mph, 5.2 s to 10 mph
  launch = rolled()
  assert after(launch, angle=59.) == 0.
  assert after(launch) == pytest.approx(LIFT_MAX + STEER_DRAG)
  right = {'left': False, 'right': True}
  assert after(rolled(**right), angle=-59., **right) == 0.
  assert after(rolled(**right), angle=100., **right) == 0.  # turned the other way
  assert after(rolled(**right), angle=-100., **right) == pytest.approx(LIFT_MAX + STEER_DRAG)


def test_a_rolling_launch_needs_the_model_to_have_slowed_and_the_wheel_in_the_turn():
  assert after(TurnLaunch(DT), n=40) == 0.
  assert after(rolled(), angle=-100.) == 0.
  assert after(rolled(), angle=100., left=False, right=True) == 0.
  fast = TurnLaunch(DT)
  for _ in range(25):
    step(fast, v=16. * MPH, accel=-0.5)  # over END_SPEED: not a yield yet
  assert after(fast) == 0.
  launch = rolled()
  step(launch, left=False)  # the signal went off: another turn
  assert after(launch) == 0.
  launch = rolled()
  step(launch, block=True)  # engaged again
  assert after(launch) == 0.
  launch = rolled()
  step(launch, v=16. * MPH)  # over
  assert after(launch) == 0.


@pytest.mark.parametrize('kw', [{'brake': True}, {'hazard': True}])
def test_a_brake_or_hazard_bars_the_rolling_launch(kw):
  launch = rolled()
  hazard = kw.pop('hazard', False)
  launch.update(sm(v=2., accel=-0.5, **kw), 2., -0.5, block=False, hazard=hazard)
  for _ in range(25):
    step(launch, v=2.3, accel=-0.5)  # the model still slowing does not bring it back
  assert after(launch) == 0.
  step(launch, v=12. * MPH, accel=-0.5)  # a new approach does
  for _ in range(25):
    step(launch, v=2.3, accel=-0.5)
  assert after(launch) == pytest.approx(LIFT_MAX + STEER_DRAG)


def test_a_rolling_launch_keeps_every_other_gate():
  for kw in ({'accel': 0.}, {'end': 11. * MPH}, {'curvature': 0.7}, {'lead1': lead(True, 10., 2.)}, {'lead2': lead(True, 10., 2.)}):
    assert after(rolled(), **kw) == 0.
  for kw in ({'brake': True}, {'gas': True}, {'block': True}, {'accel': -0.1}):
    launch = rolled()
    assert after(launch) > 0.
    assert step(launch, angle=100., **kw) == 0.


def test_a_brake_after_a_stop_is_not_undone_by_a_rolling_launch():
  launch = armed()
  step(launch, brake=True)
  for _ in range(25):
    step(launch, accel=-0.5)
  assert after(launch) == 0.


def test_a_stop_with_the_brake_held_starts_over():
  launch = rolled()
  step(launch, v=0., accel=-0.5, brake=True)
  assert after(launch) == 0.  # the slow-down before the stop no longer counts
  launch = rolled()
  step(launch, brake=True)
  step(launch, v=0., accel=-0.5, brake=True)
  for _ in range(25):
    step(launch, v=2.3, accel=-0.5)
  assert after(launch) == pytest.approx(LIFT_MAX + STEER_DRAG)  # nor the brake


def test_a_dip_under_zero_is_no_yield():
  for frames in (1, 18):  # short dips, again and again, never add up
    launch = TurnLaunch(DT)
    for _ in range(5):
      step(launch, angle=30.)
      for _ in range(frames):
        step(launch, accel=-0.1, angle=30.)
    assert after(launch) == 0.
  launch = TurnLaunch(DT)
  for _ in range(25):
    step(launch, accel=-0.1, angle=30.)
  assert after(launch) > 0.
  launch = armed()  # review: a stop launch that ended at END_SPEED came back after one frame under zero
  step(launch, v=15.5 * MPH)
  step(launch, v=14.5 * MPH, accel=-0.1)
  assert after(launch, v=8. * MPH) == 0.


def test_a_model_that_backs_off_after_the_lift_gets_no_second_one():
  launch = rolled()
  assert after(launch) > 0.
  for _ in range(40):
    assert step(launch, accel=-0.3, angle=100.) == 0.
  assert after(launch) == 0.
  launch = rolled()
  assert after(launch, angle=30.) == 0.  # pulled, but no lift yet: still the same yield
  step(launch, accel=-0.3)
  assert after(launch) > 0.


def test_full_planner_lifts_a_rolling_left():
  import openpilot.sunnypilot.selfdrive.controls.lib.turn_launch as module

  class Rolled(TurnLaunch):  # run_planners starts from a stop: start it as a car that slowed for the turn instead
    def update(self, sm, v_ego, a_e2e, **kw):
      self.armed = False
      self.rolling = True
      return super().update(sm, v_ego, a_e2e, **kw) if v_ego >= module.ARM_SPEED else 0.
  import openpilot.selfdrive.controls.lib.longitudinal_planner as host
  with pytest.MonkeyPatch.context() as m:
    m.setattr(host, 'TurnLaunch', Rolled)
    rows = run_planners()
    assert max(new[0] - old[0] for new, old in rows) == pytest.approx(LIFT_MAX + STEER_DRAG, abs=0.02)
    assert all(new[1] == old[1] and new[3:] == old[3:] for new, old in rows)
    assert all(new[0] == old[0] for new, old in run_planners(lead_d=5.))
    assert all(new[0] == old[0] for new, old in run_planners(cap=0.3))


def test_a_model_that_only_pulls_less_is_no_yield():
  launch = TurnLaunch(DT)
  for _ in range(40):
    step(launch, accel=0.3)
  assert after(launch) == 0.


def test_the_next_left_gets_its_own_rolling_launch():
  launch = rolled()
  assert after(launch) > 0.
  step(launch, left=False)  # that turn is done
  for _ in range(25):
    step(launch, v=2.3, accel=-0.5)
  assert after(launch) > 0.


def test_a_model_that_eases_off_after_the_lift_gets_no_second_one():
  # review: eased to 0.1 for 1 s (not under zero), then pulled again and was lifted again
  launch = rolled()
  assert after(launch) > 0.
  prev = launch.lift
  for _ in range(20):
    out = step(launch, accel=0.1, angle=100.)
    assert prev - LIFT_FALL * DT - 1e-9 <= out <= prev  # barred: what was lifted only fades out
    prev = out
  assert out == 0.
  assert after(launch) == 0.


def test_the_drivers_gas_is_no_yield():
  # review: 1.25 s of gas while the model asked -0.5 armed it
  launch = TurnLaunch(DT)
  for _ in range(30):
    step(launch, accel=-0.5, gas=True)
  assert after(launch) == 0.


def test_it_carries_through_the_turn_to_15_mph():
  # route 00000046 d6e3d195df t=304: stuck at 9 mph mid-turn; the launch now runs to 15 mph
  launch = armed()
  for _ in range(30):
    out = step(launch, v=13. * MPH, end=30. * MPH)
  assert out == pytest.approx(min(LIFT_MAX, _profile(13. * MPH) - 0.3))
  outs = [step(launch, v=15.5 * MPH, end=30. * MPH) for _ in range(10)]
  assert outs[0] == pytest.approx(out - LIFT_FALL * DT) and outs[-1] == 0.  # past it: ramps out


def test_it_fades_only_over_the_turn_force_a_driver_uses():
  for curvature, share in ((0.375, 1.), (0.5, 0.5)):  # 1.5 and 2.0 m/s^2 at 2 m/s
    launch = armed(lifted=False)
    for _ in range(40):
      out = step(launch, curvature=curvature)
    assert out == pytest.approx(LIFT_MAX * share)


def test_no_yield_is_looked_for_over_11_mph():
  # review: END_SPEED 15 mph must not turn a left slowed for at 12-14 mph into a rolling launch
  launch = TurnLaunch(DT)
  for _ in range(25):
    assert step(launch, v=13. * MPH, accel=-0.5) == 0.
  assert after(launch, v=13. * MPH) == 0.
  assert after(launch) == 0.  # nor once it is under 11 mph without a new 1 s of slowing
  for _ in range(25):
    step(launch, v=2.3, accel=-0.5)
  assert after(launch) > 0.


def test_a_cut_under_the_model_is_not_filled_in():
  # review: a curve-speed or Set Speed Assist cut of a_e2e under the model's ask stays
  for cut in (0.2, 0.5):
    launch = armed(lifted=False)
    for _ in range(40):
      out = launch.update(sm(accel=0.6), 2., 0.6 - cut, block=False)
    assert (0.6 - cut) + out == pytest.approx(_profile(2.) - cut)
  launch = armed(lifted=False)  # an e2e over the model's ask is lifted only to the profile
  for _ in range(40):
    out = launch.update(sm(accel=0.6), 2., 0.9, block=False)
  assert 0.9 + out == pytest.approx(_profile(2.))


def test_a_model_flickering_near_zero_is_never_lifted_while_it_stops_pulling():
  launch = armed(lifted=False)
  for i in range(200):
    accel = 0.05 if i % 4 < 2 else 0.
    out = step(launch, accel=accel)
    if accel == 0.:
      assert out == 0.
    assert out <= LIFT_RISE * DT * 2 + 1e-9  # never builds up between the frames it is cut


def test_a_yield_under_11_mph_still_counts_and_a_brake_over_it_does_not_bar_one():
  launch = TurnLaunch(DT)
  for _ in range(25):
    step(launch, v=10. * MPH, accel=-0.5)
  assert after(launch) > 0.
  launch = TurnLaunch(DT)
  step(launch, v=13. * MPH, brake=True)  # braking into the junction before the yield
  for _ in range(25):
    step(launch, v=2.3, accel=-0.5)
  assert after(launch) > 0.


def test_a_right_from_a_stop_is_lifted_like_a_left():
  # never lifted until 2026-12-24
  for angle, curvature in ((0., 0.), (-150., 0.1), (-150., 0.4)):
    left, right = armed(lifted=False), armed(lifted=False)
    for _ in range(30):
      a = step(left, angle=-angle, curvature=-curvature)
      b = step(right, left=False, right=True, angle=angle, curvature=curvature)
    assert a == b > 0.
    assert step(right, left=False, right=True, angle=angle, accel=0.) == 0.  # the model stops pulling (a red light): gone at once


def test_a_rolling_lift_survives_the_model_ramping_up_through_the_ease_threshold():
  # route 00000048 9f2db2ce0c t=279.7: the lift started with the model at 0.18 and was barred on the next frame, as the model
  # (ramping 0 -> 0.2+ over about 1 s, as it does) was still under ROLLING_EASE_ACCEL
  from openpilot.sunnypilot.selfdrive.controls.lib.turn_launch import ROLLING_EASE_ACCEL
  launch = rolled()
  ramp = [0.02 * i for i in range(1, 21)]  # 0.02 .. 0.4 in 1 s
  outs = [step(launch, accel=a, angle=100.) for a in ramp]
  assert outs[-1] > 0.3  # still lifting at the top of the ramp
  assert all(b >= a - 1e-9 for a, b in zip(outs[1:], outs[2:]))  # never let off on the way up
  assert not launch.barred
  # once the model has pulled ROLLING_EASE_ACCEL, easing under it is still hesitation
  for _ in range(20):
    out = step(launch, accel=ROLLING_EASE_ACCEL - 0.05, angle=100.)
  assert out == 0. and launch.barred


def test_a_model_backing_off_before_it_reached_the_ease_threshold_still_gets_no_second_lift():
  launch = rolled()
  _ramp(launch, top=0.15)
  assert launch.lift > 0.
  assert step(launch, accel=-0.3, angle=100.) == 0.  # the model braking ends it at once
  for _ in range(40):
    step(launch, accel=-0.3, angle=100.)
  assert after(launch) == 0.  # and pulling again does not bring it back


def test_rolling_ease_rule_fuzz():
  # invariant: once a rolling lift started, it is barred for model hesitation exactly when the model asks 0 or less, or under
  # ROLLING_EASE_ACCEL once its peak since the lift started reached that, else under that peak - ROLLING_RAMP_SLACK; the driver's
  # gas frames count toward the peak and are judged the same (as before)
  from openpilot.sunnypilot.selfdrive.controls.lib.turn_launch import ROLLING_EASE_ACCEL, ROLLING_RAMP_SLACK
  rng = random.Random(48)
  for _ in range(400):
    launch = rolled()
    started, peak, prev = False, 0., 0.
    for _ in range(80):
      a = rng.choice([rng.uniform(-0.3, 0.6), rng.uniform(0.0, 0.25), prev + rng.uniform(-0.03, 0.06)])
      gas = rng.random() < 0.1
      angle = rng.choice([100., 100., 100., 40.])
      expect = started and launch.rolling and (a <= 0. or a < (ROLLING_EASE_ACCEL if peak >= ROLLING_EASE_ACCEL else peak - ROLLING_RAMP_SLACK))
      was_barred = launch.barred
      out = step(launch, accel=a, angle=angle, gas=gas)
      if not was_barred:
        assert launch.barred == expect, (a, gas, started, peak)
      if launch.barred:
        lifts = [step(launch, accel=0.5, angle=100.) for _ in range(10)]
        assert all(y <= x + 1e-9 for x, y in zip([out] + lifts, lifts))  # barred: only fades out, never rises again
        break
      if started:
        peak = max(peak, a)
      elif launch.rolling_used:
        started, peak = True, a
      prev = a


def test_a_model_hovering_under_the_threshold_is_hesitating():
  # review: a model creeping in while it yields (0.02 <-> 0.15) was lifted to ~0.95 over its ask for as long as it lasted
  launch = rolled()
  _ramp(launch, top=0.06)
  assert launch.lift > 0.
  for _ in range(10):
    step(launch, accel=0.15, angle=100.)
  for _ in range(10):
    step(launch, accel=0.02, angle=100.)
  assert launch.barred
  assert after(launch, accel=0.15) == 0.


def test_the_drivers_gas_counts_toward_what_the_model_pulled():
  # review: gas frames never counted, so a model that asked 0.4 under the gas and eased to 0.1 after it kept the lift
  launch = rolled()
  _ramp(launch, top=0.1)
  for _ in range(10):
    step(launch, accel=0.4, angle=100., gas=True)
  step(launch, accel=0.1, angle=100.)
  assert launch.barred


def _ramp(launch, top=0.4, angle=100.):
  return [step(launch, accel=0.02 * i, angle=angle) for i in range(1, int(round(top / 0.02)) + 1)]


def test_the_ease_rule_edges():
  from openpilot.sunnypilot.selfdrive.controls.lib.turn_launch import ROLLING_EASE_ACCEL
  launch = rolled()  # a model at exactly 0 after the lift is backing off: no second lift
  _ramp(launch, top=0.1)
  assert launch.lift > 0.
  step(launch, accel=0., angle=100.)
  assert launch.barred and after(launch) == 0.
  launch = rolled()  # so it is when the model barely pulled before it (under ROLLING_RAMP_SLACK)
  step(launch, accel=0.02, angle=100.)
  assert launch.lift > 0.
  step(launch, accel=0., angle=100.)
  assert launch.barred
  launch = rolled()  # exactly ROLLING_EASE_ACCEL counts as having pulled it
  _ramp(launch, top=0.1)
  for _ in range(5):
    step(launch, accel=ROLLING_EASE_ACCEL, angle=100.)
  step(launch, accel=ROLLING_EASE_ACCEL - 0.01, angle=100.)
  assert launch.barred


def test_each_left_ramps_up_on_its_own():
  # the next left's lift is not barred by what the model pulled in the last one
  launch = rolled()
  assert _ramp(launch)[-1] > 0. and not launch.barred
  step(launch, left=False)  # that turn is done
  for _ in range(25):
    step(launch, v=2.3, accel=-0.5)
  assert _ramp(launch)[-1] > 0.3 and not launch.barred
  # nor by what the model pulled before this left's lift started (the wheel not yet turned in)
  launch = rolled()
  for _ in range(10):
    assert step(launch, accel=0.3, angle=30.) == 0.
  step(launch, accel=0.05, angle=30.)
  assert _ramp(launch)[-1] > 0.3 and not launch.barred


def test_a_signal_to_the_other_side_is_another_turn():
  launch = rolled()
  assert after(launch, angle=-100., left=False, right=True) == 0.
  for _ in range(25):
    step(launch, v=2.3, accel=-0.5, left=False, right=True)  # the model slows for that one too
  assert after(launch, angle=-100., left=False, right=True) > 0.


def test_only_the_slowing_with_the_signal_on_counts_from_its_first_frame():
  for on, turned in (({}, 100.), ({'left': False, 'right': True}, -100.)):
    launch = TurnLaunch(DT)
    for _ in range(40):
      step(launch, v=2.3, accel=-0.5, left=False)  # slowed without a signal
    assert after(launch, angle=turned, **on) == 0.
    launch = TurnLaunch(DT)
    for _ in range(20):
      step(launch, v=2.3, accel=-0.5, **on)  # ROLLING_SLOWED_T, the frame the signal came on included
    first = launch.rolling
    launch = TurnLaunch(DT)
    step(launch, v=2.3, accel=0.3, left=False)
    for _ in range(20):
      step(launch, v=2.3, accel=-0.5, **on)
    assert first and launch.rolling


def mirrored(data):
  """The same scene turned the other way."""
  cs, pos = data['carState'], data['modelV2'].position
  cs.leftBlinker, cs.rightBlinker, cs.steeringAngleDeg = cs.rightBlinker, cs.leftBlinker, -cs.steeringAngleDeg
  pos.y = [-y for y in pos.y]
  data['controlsState'].curvature *= -1.
  for ld in (data['radarState'].leadOne, data['radarState'].leadTwo):
    ld.yRel = -ld.yRel
  return data


def test_a_right_is_the_mirror_of_a_left_for_any_input():
  rng = random.Random(1)
  left, right, lifted, rolls = TurnLaunch(DT), TurnLaunch(DT), 0, 0
  v = accel = angle = 0.
  signal = (True, False)
  for i in range(40000):
    if i % 150 == 0:  # from a stop, or rolling and slowed by the model
      v, accel, angle = (0., rng.uniform(-1., 1.), 0.) if rng.random() < .5 else (rng.uniform(1., 4.), -0.6, 80.)
    if rng.random() < .01:
      signal = rng.choice([(True, False), (True, False), (False, True), (False, False), (True, True)])
    v = min(max(v + rng.uniform(-0.06, 0.1), 0.), 9.)
    accel = min(max(accel + rng.uniform(-0.05, 0.07), -2.), 2.)
    angle = min(max(angle + rng.uniform(-10., 12.), -300.), 300.)
    kw = {'v': v, 'accel': accel, 'left': signal[0], 'right': signal[1], 'angle': angle, 'curvature': angle / 1500., 'gas': rng.random() < .005,
          'brake': rng.random() < .003, 'radius': 12.}
    if rng.random() < .1:
      kw['lead1'] = (True, rng.uniform(5., 30.), rng.uniform(0., 8.), rng.uniform(-4., 4.))  # radar leads: a camera-only one is judged differently on a right
    ld = kw.pop('lead1', None)
    block, hazard = rng.random() < .005, rng.random() < .003
    a = left.update(sm(**kw, lead1=lead(*ld) if ld else None), v, accel, block=block, hazard=hazard)
    b = right.update(mirrored(sm(**kw, lead1=lead(*ld) if ld else None)), v, accel, block=block, hazard=hazard)
    assert a == pytest.approx(b, abs=1e-9)
    lifted += a > .1
    rolls += a > .1 and left.rolling
  assert lifted > 1000 and rolls > 100
