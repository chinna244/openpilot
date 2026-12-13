from types import SimpleNamespace

from openpilot.selfdrive.controls.lib.longitudinal_planner import (LongitudinalPlanner, RESUME_LAUNCH_ACCEL, RESUME_LAUNCH_MAX_V,
                                                                   RESUME_LAUNCH_FADE_JERK, RESUME_LAUNCH_MAX_T)
from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.force_stop import StopPlan

DT = 0.05


def owner():
  return SimpleNamespace(resume_launch_floor=None, resume_launch_t=0., resume_launch_used_ns=0, fcw=False, dt=DT,
                         force_stop_plan=StopPlan())


def sm(model_accel=-0.38, lead=False, brake=False):
  lead_msg = SimpleNamespace(present=lead)
  return {'modelV2': SimpleNamespace(action=SimpleNamespace(desiredAcceleration=model_accel)),
          'radarState': SimpleNamespace(leadOne=lead_msg, leadTwo=SimpleNamespace(present=False)),
          'carState': SimpleNamespace(brakePressed=brake)}


PRESS = 123_000_000_000


def step(o, v=0., a_e2e=-0.38, stop=True, override=False, reset=False, press=PRESS, **kw):
  o.force_stop_plan = StopPlan(resume_override=override, sign_resume_ns=press if override else 0)
  return LongitudinalPlanner.resume_launch(o, sm(**kw), v, reset, a_e2e, stop)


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
  assert LongitudinalPlanner.resume_launch(o, sm(), 0., False, -0.38, True) == (-0.38, True)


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
