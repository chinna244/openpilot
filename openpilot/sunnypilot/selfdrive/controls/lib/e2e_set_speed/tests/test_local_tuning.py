"""
This fork's tuning on Set Speed Assist (Mazda CX-5): the floor's approach and ceiling, the lift's rise
and town cap, and what a planned slowdown or stop does to them. Values are pinned as literals.
"""
import numpy as np
import pytest

from openpilot.common.realtime import DT_MDL as DT
from openpilot.sunnypilot.selfdrive.car.tests.fakes import FakeParams
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_set_speed import controller as c
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_set_speed.controller import E2ESetSpeedController
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_set_speed.tests.helpers import ENGAGED, T_IDXS, build_sm

V_EGO = 20.
SETTLE = 400  # frames, 20 s


def run(ctl, n, sm, a_model=0., a_chill=2., v_cruise=V_EGO + 10.):  # 10 m/s under at V_EGO
  out = a_model
  for _ in range(n):
    out = ctl.update(sm, a_model, a_chill, **ENGAGED, v_cruise=v_cruise)
  return out


def new_controller():
  return E2ESetSpeedController(params=FakeParams(ExperimentalModeSetSpeed=True), dt=DT)


def _plan(f):
  return np.asarray([f(t) for t in T_IDXS])


# town values to 15 m/s, highway from 25 m/s; below 15.6 m/s the town cap (0.6 to 12.5 m/s) holds the lift under the floor
@pytest.mark.parametrize("v, rise, ceiling, lift", [(8., 0.5, 0.9, 0.6), (15., 0.5, 0.9, 0.84194), (20., 0.375, 0.7, 0.7),
                                                    (25., 0.25, 0.5, 0.5), (30., 0.25, 0.5, 0.5)])
def test_floor_ceiling_and_rise_by_speed(v, rise, ceiling, lift):
  ctl = new_controller()
  lifts = [run(ctl, 1, build_sm(v), v_cruise=v + 10.) for _ in range(SETTLE)]
  # the first rise is the slower of the lift's own and the authority's re-engage budget (upstream's jerk budget)
  first = min(rise, c.REENGAGE_JERK)
  assert lifts[0] == pytest.approx(first * DT)
  assert max(np.diff([0.] + lifts)) <= rise * DT + 1e-9
  assert ctl.floor == pytest.approx(ceiling)
  assert lifts[-1] == pytest.approx(lift, abs=1e-5)


@pytest.mark.parametrize("gap, floor", [(1., 0.25), (2., 0.5), (0., 0.), (-3., 0.)])
def test_floor_approaches_the_cruise_target_over_four_seconds(gap, floor):
  ctl = new_controller()
  run(ctl, SETTLE, build_sm(V_EGO), v_cruise=V_EGO + gap)
  assert ctl.floor == pytest.approx(floor)


def test_floor_never_above_chill():
  ctl = new_controller()
  run(ctl, SETTLE, build_sm(V_EGO), a_chill=0.3)
  assert ctl.floor == pytest.approx(0.3)


@pytest.mark.parametrize("v, lift", [(8., 0.6), (12.5, 0.6), (14.05, 0.75)])
def test_town_lift_held_over_a_hesitant_model(v, lift):
  ctl = new_controller()
  out = run(ctl, SETTLE, build_sm(v), a_model=0.1, v_cruise=v + 10.)
  assert ctl.lift == pytest.approx(lift)
  assert out == pytest.approx(0.1 + lift)


SLOWING_TO_5MPH = _plan(lambda t: max(V_EGO - 1.0 * t, 2.2))  # a constant -1.0 m/s^2 down to 5 mph
ARM = 10  # frames, 0.5 s


@pytest.mark.parametrize("a_model", [-0.4, -0.1, -2.0])
def test_a_planned_slowdown_never_brakes_ahead_of_the_model(a_model):
  """The assist only ever lifts: a plan that slows while the model barely brakes gets the model's own braking (2026-12-24)."""
  ctl = new_controller()
  outs = [run(ctl, 1, build_sm(V_EGO, plan_v=SLOWING_TO_5MPH), a_model=a_model, v_cruise=V_EGO) for _ in range(ARM + 100)]
  assert outs == pytest.approx([a_model] * len(outs))


@pytest.mark.parametrize("plan, stops", [(lambda t: max(5. - t, 0.), True),  # stops and stays
                                         (lambda t: 5., False),  # drives on
                                         (lambda t: 0.1 + t, False),  # pulling away from a standstill
                                         (lambda t: max(5. - t, 0.) if t < 5.5 else 3., False)])  # stop and go
def test_plans_stop(plan, stops):
  assert c.plans_stop(_plan(plan)) is stops


def test_plan_decel_reads_the_plan():
  pos = np.concatenate(([0.], np.cumsum(np.diff(T_IDXS) * (SLOWING_TO_5MPH[1:] + SLOWING_TO_5MPH[:-1]) / 2.)))
  assert c.plan_decel(SLOWING_TO_5MPH, pos) == pytest.approx(-1.0, abs=0.05)


# review: a hesitant model under a gently slowing plan (-0.45 m/s^2 to 10 m/s) was lifted +0.6 into the slowdown
EASING = _plan(lambda t: max(V_EGO - 0.45 * t, 10.))


def test_no_lift_once_the_plan_holds_a_slowdown():
  ctl = new_controller()
  run(ctl, SETTLE, build_sm(V_EGO))  # settled on the floor
  assert ctl.lift == pytest.approx(0.7)
  sm = build_sm(V_EGO, plan_v=EASING)
  run(ctl, 1, sm, a_model=-0.15)
  # 4.5 m/s down over 10 s: plan_fade (upstream, 2026-11-12) lets go at once, before the 0.5 s slowing gate
  assert ctl.plan_fade == 0. and ctl.lift == 0.
  run(ctl, ARM + 20, sm, a_model=-0.15)
  assert ctl.lift == 0.
  assert run(ctl, 1, sm, a_model=-0.15) == pytest.approx(-0.15)


# -0.4 m/s^2, but only 1 m/s of it: too small a slowdown for plan_fade to let go of the lift, only the slowing gate does
SHORT_EASING = _plan(lambda t: max(V_EGO - 0.4 * t, V_EGO - 1.))


def test_a_small_slowdown_ends_the_lift_after_half_a_second():
  ctl = new_controller()
  run(ctl, SETTLE, build_sm(V_EGO))
  sm = build_sm(V_EGO, plan_v=SHORT_EASING)
  run(ctl, ARM - 1, sm)
  assert ctl.plan_fade > 0. and ctl.authority > 0.
  run(ctl, 1, sm)
  assert ctl.authority == 0.
  run(ctl, SETTLE, sm)
  assert ctl.lift == 0.
