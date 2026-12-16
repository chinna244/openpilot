import random
from types import SimpleNamespace

from openpilot.selfdrive.controls.lib.longitudinal_planner import (LongitudinalPlanner, RESUME_LAUNCH_ACCEL, RESUME_LAUNCH_MAX_V,
                                                                   RESUME_LAUNCH_FADE_JERK, RESUME_LAUNCH_MAX_T)
from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.force_stop import StopPlan

DT = 0.05


def owner():
  return SimpleNamespace(resume_launch_floor=None, resume_launch_t=0., resume_launch_used_ns=0, fcw=False, dt=DT,
                         force_stop_plan=StopPlan())


def sm(model_accel=-0.38, lead=False, brake=False, v_lead=0., radar=True):
  lead_msg = SimpleNamespace(present=lead, vLead=v_lead, radar=radar)
  return {'modelV2': SimpleNamespace(action=SimpleNamespace(desiredAcceleration=model_accel)),
          'radarState': SimpleNamespace(leadOne=lead_msg, leadTwo=SimpleNamespace(present=False)),
          'carState': SimpleNamespace(brakePressed=brake)}


PRESS = 123_000_000_000


def step(o, v=0., a_e2e=-0.38, stop=True, override=False, reset=False, press=PRESS, a_mpc=2., a_cruise=1., **kw):
  o.force_stop_plan = StopPlan(resume_override=override, sign_resume_ns=press if override else 0)
  return LongitudinalPlanner.resume_launch(o, sm(**kw), v, reset, a_e2e, stop, a_mpc, a_cruise)


def test_no_res_leaves_the_model_stop_alone():
  o = owner()
  assert step(o) == (-0.38, True)
  assert o.resume_launch_floor is None


def test_res_at_a_sign_hold_overrides_the_model_stop():
  # route 23 t=287.2: the model still says stop at the line after RES
  o = owner()
  assert step(o, override=True) == (RESUME_LAUNCH_ACCEL, False)
  # the override window may close (force stop's 2 m/s cutoff) while the launch carries on
  assert step(o, v=2.1) == (RESUME_LAUNCH_ACCEL, False)


def test_a_hazard_or_handback_ends_it_for_that_press():
  # review: with the press still open, a hazard (or a handback, or the gas) must not let it start again next cycle
  for end in ({'model_accel': -1.2}, {'a_e2e': RESUME_LAUNCH_ACCEL + 0.1, 'stop': False, 'v': 1.0}, {'reset': True}):
    o = owner()
    step(o, override=True)
    step(o, override=True, **end)
    assert o.resume_launch_floor is None
    for _ in range(20):
      assert step(o, override=True, model_accel=-0.9) == (-0.38, True)
    # a new RES press is a new launch
    assert step(o, override=True, press=PRESS + 1) == (RESUME_LAUNCH_ACCEL, False)


def test_a_hazard_at_the_press_uses_it_up():
  # review: the model braking hard as RES is pressed, then easing within the window, must not start a late launch
  o = owner()
  assert step(o, override=True, model_accel=-1.2) == (-0.38, True)
  assert step(o, override=True, model_accel=-0.9) == (-0.38, True)
  assert step(o, override=True, press=PRESS + 1) == (RESUME_LAUNCH_ACCEL, False)


def test_unclassified_hold_resume_never_launches():
  o = owner()
  o.force_stop_plan = StopPlan(resume_override=True, sign_resume_ns=0)
  assert LongitudinalPlanner.resume_launch(o, sm(), 0., False, -0.38, True, 2., 1.) == (-0.38, True)


def test_held_back_by_the_other_candidates_it_still_fades_after_the_time_cap():
  o = owner()
  step(o, override=True)
  n = int(RESUME_LAUNCH_MAX_T / DT)
  assert all(step(o, v=0.5, override=True) == (RESUME_LAUNCH_ACCEL, False) for _ in range(n - 2))
  outputs = [step(o, v=0.5, override=True) for _ in range(60)]
  assert outputs[-1] == (-0.38, True)
  assert o.resume_launch_floor is None


def test_hazards_end_the_launch_at_once():
  for hazard in ({'lead': True}, {'brake': True}, {'model_accel': -1.0}, {'reset': True}):
    o = owner()
    step(o, override=True)
    assert step(o, **hazard) == (-0.38, True)  # the e2e candidate as the planner built it, untouched
    assert o.resume_launch_floor is None
    # and a hazard present at RES never starts one
    o = owner()
    assert step(o, override=True, **hazard)[1] is True


def test_handed_back_once_the_model_asks_as_much():
  o = owner()
  step(o, override=True)
  assert step(o, v=1.0, a_e2e=RESUME_LAUNCH_ACCEL + 0.1, stop=False) == (RESUME_LAUNCH_ACCEL + 0.1, False)
  assert o.resume_launch_floor is None


def test_past_the_cap_it_fades_and_ends_even_if_the_model_still_says_stop():
  o = owner()
  step(o, override=True)
  outputs = [step(o, v=RESUME_LAUNCH_MAX_V, a_e2e=-0.38, stop=True) for _ in range(60)]
  accels = [a for a, _ in outputs]
  assert all(b <= a + 1e-9 for a, b in zip(accels, accels[1:], strict=False))  # never steps up
  assert all(a - b <= RESUME_LAUNCH_FADE_JERK * DT + 1e-9 for a, b in zip(accels, accels[1:], strict=False))
  assert outputs[-1] == (-0.38, True)  # back to the model, stop and all
  assert o.resume_launch_floor is None
  # a fade keeps fading below the cap: no new full-strength push
  o = owner()
  step(o, override=True)
  step(o, v=RESUME_LAUNCH_MAX_V)
  a, _ = step(o, v=1.0)
  assert a < RESUME_LAUNCH_ACCEL


def test_a_lead_driving_away_does_not_end_the_launch():
  # route 37 (2026-12-16) t=162.5: a pickup that had crossed drove off 30 m ahead at 7.3 m/s; the launch ended, the car stayed
  o = owner()
  step(o, override=True)
  assert step(o, override=True, lead=True, v_lead=7.3) == (RESUME_LAUNCH_ACCEL, False)
  # nor one already driving away at the press
  assert step(owner(), override=True, lead=True, v_lead=7.3) == (RESUME_LAUNCH_ACCEL, False)


def test_a_radar_lead_no_faster_than_the_car_ends_it_at_once():
  for v, v_lead in ((0., 0.), (0.5, 0.), (2., 2.), (2., -1.)):
    o = owner()
    step(o, override=True)
    assert step(o, v=v, override=True, lead=True, v_lead=v_lead) == (-0.38, True)
    assert step(o, v=v, override=True) == (-0.38, True)  # for good: not again once the lead is gone


def test_a_lead_the_lead_planner_holds_back_for_ends_it():
  # radar or camera, driving away or not: it asks less than the set speed and the launch do
  for radar in (True, False):
    o = owner()
    step(o, override=True)
    assert step(o, v=0.5, override=True, lead=True, v_lead=5., radar=radar, a_mpc=0.9, a_cruise=1.) == (-0.38, True)
    assert o.resume_launch_floor is None


def test_a_camera_only_lead_is_left_to_the_lead_planner():
  # route 37 t=164.1: a 0.6 s camera lead at 34 m, 1.8 m/s, would have ended the launch inside the junction
  o = owner()
  step(o, override=True)
  assert step(o, v=1.9, override=True, lead=True, v_lead=1.8, radar=False) == (RESUME_LAUNCH_ACCEL, False)


def test_without_a_lead_the_lead_planners_ask_is_no_hazard():
  o = owner()
  assert step(o, override=True, a_mpc=-0.8) == (RESUME_LAUNCH_ACCEL, False)


def test_res_again_while_a_launch_runs_is_not_saved_for_later():
  # review: after RES twice, the hazard (or the handback) that ended the launch was followed by a second one
  for end in ({'lead': True}, {'model_accel': -1.5}, {'a_e2e': RESUME_LAUNCH_ACCEL + 0.1, 'stop': False, 'v': 1.0}):
    o = owner()
    step(o, override=True)
    step(o, override=True, press=PRESS + 1)
    step(o, override=True, press=PRESS + 1, **end)
    assert o.resume_launch_floor is None
    assert step(o, override=True, press=PRESS + 1) == (-0.38, True)
    assert step(o, override=True, press=PRESS + 2) == (RESUME_LAUNCH_ACCEL, False)


def test_a_lead_held_back_for_is_told_by_the_lowest_ask():
  # the lead MPC over the set speed's ask, or over the launch's: it is not what holds the car
  assert step(owner(), override=True, lead=True, v_lead=5., a_mpc=0.6, a_cruise=0.5) == (RESUME_LAUNCH_ACCEL, False)
  assert step(owner(), override=True, lead=True, v_lead=5., a_mpc=RESUME_LAUNCH_ACCEL + 0.1, a_cruise=2.) == (RESUME_LAUNCH_ACCEL, False)


def test_one_press_starts_at_most_one_launch_and_only_as_it_comes():
  rng = random.Random(1)
  for _ in range(300):
    o, press, fresh = owner(), PRESS, False
    for _ in range(200):
      if rng.random() < 0.05:
        press, fresh = press + 1, True
      running = o.resume_launch_floor is not None
      kw = rng.choice([{}] * 8 + [{'lead': True}, {'model_accel': -1.5}, {'brake': True}, {'reset': True}, {'a_e2e': 1.4, 'stop': False}])
      step(o, v=rng.choice((0., 0.5, 1.5)), override=press > PRESS, press=press, **kw)
      if o.resume_launch_floor is not None and not running:
        assert fresh
      fresh = False
