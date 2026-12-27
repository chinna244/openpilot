"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The SP planner overlay hands the arbitrated (vTarget, aTarget) to mpc.set_cur_state, which
pins the MPC's stage 0 to it. A single NaN there poisons HPIPM past acados_reset (every
solve after it fails and the car never resumes), so no source may reach the seed with a
non-finite target.
"""
import math
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import numpy as np
import pytest

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from opendbc.car import structs
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import SCC_SOURCES, LongitudinalPlannerSP
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.limits import OP_LONG_A_BUDGET, OP_LONG_RELEASE_JERK_X, \
  SCC_V_FIRM_JERK, SCC_V_OP_LONG_A_BUDGET, op_long_cruise_jerk

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource


def make_planner(op_long=True):
  """A planner whose sources are mocked (they are exercised in their own tests; here only their
  published pair matters), and the messages update_targets reads."""
  cp = structs.CarParams(brand="mazda", openpilotLongitudinalControl=op_long, longitudinalActuatorDelay=0.36)
  planner = LongitudinalPlannerSP(cp, structs.CarParamsSP(), MagicMock())
  planner.scc.update = MagicMock()
  planner.resolver.update = MagicMock()
  planner.resolver.distance = 0.
  planner.sla.update = MagicMock()
  sm = {'carState': messaging.new_message('carState').carState,
        'carControl': messaging.new_message('carControl').carControl,
        'carStateSP': messaging.new_message('carStateSP').carStateSP}
  return planner, sm


class TestSeedGuard(OpenpilotTestCase):

  def setup_method(self):
    self.make()

  def make(self):
    self.planner, self.sm = make_planner()

  def test_finite_targets_pass_through(self):
    self.planner.scc.vision.output_v_target = 15.
    self.planner.scc.vision.output_a_target = -0.8
    v, a = self.planner.update_targets(self.sm, 20., 0., 25.)
    assert (v, a) == (15., -0.8)
    assert self.planner.source == LongitudinalPlanSource.sccVision

  def test_non_finite_source_never_reaches_the_seed(self):
    for bad in (float('nan'), float('inf'), -float('inf')):
      self.make()
      self.planner.scc.vision.output_v_target = 10.
      self.planner.scc.vision.output_a_target = bad
      with patch('openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner.cloudlog') as log:
        v, a = self.planner.update_targets(self.sm, 20., -0.3, 25.)
        self.planner.update_targets(self.sm, 20., -0.3, 25.)
      assert math.isfinite(v) and math.isfinite(a), bad
      assert (v, a) == (25., -0.3)
      assert self.planner.source == LongitudinalPlanSource.cruise
      assert log.error.call_count == 1  # logged once, not at 20 Hz

  def test_nan_v_target_falls_back_to_the_cruise_speed(self):
    self.planner.scc.vision.output_v_target = float('nan')
    self.planner.scc.vision.output_a_target = -0.5
    v, a = self.planner.update_targets(self.sm, 20., 0., 25.)
    assert (v, a) == (25., 0.)

  def test_everything_bad_still_seeds_finite(self):
    self.planner.scc.vision.output_v_target = float('nan')
    v, a = self.planner.update_targets(self.sm, float('nan'), float('nan'), float('nan'))
    assert math.isfinite(v) and math.isfinite(a)


class TestSeedNeverAboveThePlan(OpenpilotTestCase):
  """On openpilot long a limiter may lower the seed below the plan's last output (a_ego), never
  raise it above."""

  def targets(self, op_long: bool, a_limiter: float, a_ego: float) -> float:
    planner, sm = make_planner(op_long)
    planner.scc.vision.output_v_target = 15.
    planner.scc.vision.output_a_target = a_limiter
    _, a = planner.update_targets(sm, 20., a_ego, 25.)
    assert planner.source == LongitudinalPlanSource.sccVision
    return a

  def test_limiter_asking_less_decel_than_the_plan_has(self):
    # braking at -2 behind a lead while a curve asks -0.3
    assert self.targets(True, -0.3, -2.) == -2.

  def test_limiter_asking_to_accelerate(self):
    assert self.targets(True, 2., -1.5) == -1.5

  def test_limiter_decel_below_the_plan_is_kept(self):
    assert self.targets(True, -0.8, 0.) == -0.8

  def test_stock_acc_wire_is_untouched(self):
    # nothing is seeded from it there
    assert self.targets(False, -0.3, -2.) == -0.3


class TestSccNeedsLongOrIcbm:
  """SCC's params survive losing openpilot long and ICBM, so the planner keeps it idle there."""

  def _scc_enabled(self, op_long: bool, pcm_cruise_speed: bool) -> bool:
    cp = structs.CarParams(brand="mazda", openpilotLongitudinalControl=op_long, longitudinalActuatorDelay=0.36)
    planner = LongitudinalPlannerSP(cp, structs.CarParamsSP(pcmCruiseSpeed=pcm_cruise_speed), MagicMock())
    planner.scc.update = MagicMock()
    planner.resolver.update = MagicMock()
    planner.resolver.distance = 0.
    planner.sla.update = MagicMock()
    cc = messaging.new_message('carControl').carControl
    cc.enabled = True
    sm = {'carState': messaging.new_message('carState').carState, 'carControl': cc,
          'carStateSP': messaging.new_message('carStateSP').carStateSP}
    planner.update_targets(sm, 20., 0., 25.)
    return planner.scc.update.call_args.args[1]

  def test_stock_acc_without_icbm_keeps_scc_idle(self):
    assert not self._scc_enabled(op_long=False, pcm_cruise_speed=True)

  def test_icbm_or_op_long_lets_scc_run(self):
    assert self._scc_enabled(op_long=False, pcm_cruise_speed=False)
    assert self._scc_enabled(op_long=True, pcm_cruise_speed=True)


class TestLimiterDecel(OpenpilotTestCase):
  """Upstream caps the cruise candidate at A_CRUISE_MIN; SCC keeps its own budget, SLA coasts."""

  def make(self, source, v_target, v_ego=20., a_prev=-OP_LONG_A_BUDGET):
    cp = structs.CarParams(brand="mazda", openpilotLongitudinalControl=True)
    planner = LongitudinalPlannerSP(cp, structs.CarParamsSP(), MagicMock())
    planner.source, planner.output_v_target = source, v_target
    planner.v_ego, planner.a_cruise_prev = v_ego, a_prev
    return planner

  def test_scc_brakes_past_the_cruise_floor_to_its_budget(self):
    # vision curves to their own budget, map curves to the shared one
    budgets = {LongitudinalPlanSource.sccVision: SCC_V_OP_LONG_A_BUDGET, LongitudinalPlanSource.sccMap: OP_LONG_A_BUDGET}
    assert set(budgets) == set(SCC_SOURCES)
    for source, budget in budgets.items():
      assert budget > 0.5
      assert self.make(source, 10., a_prev=-budget).update_cruise_accel(-0.5) == pytest.approx(-budget)

  def test_scc_vision_never_brakes_past_its_budget(self):
    # from the shared budget it eases back to its own at the cruise jerk, never deeper
    step = op_long_cruise_jerk(20.) * DT_MDL
    assert SCC_V_OP_LONG_A_BUDGET < OP_LONG_A_BUDGET
    planner = self.make(LongitudinalPlanSource.sccVision, 5., a_prev=-OP_LONG_A_BUDGET)
    a = planner.update_cruise_accel(-0.5)
    assert a == pytest.approx(-OP_LONG_A_BUDGET + step)
    for _ in range(200):
      planner.a_cruise_prev = a
      a = planner.update_cruise_accel(-0.5)
    assert a == pytest.approx(-SCC_V_OP_LONG_A_BUDGET)

  def test_jerk_limited_from_last_frame(self):
    # a limiter appearing at full budget eases in from last frame's candidate
    assert -0.1 < self.make(LongitudinalPlanSource.sccVision, 10., a_prev=0.).update_cruise_accel(0.) < 0.

  def test_set_speed_drop_and_sla_keep_upstreams_floor(self):
    for source in (LongitudinalPlanSource.cruise, LongitudinalPlanSource.speedLimitAssist):
      assert self.make(source, 10.).update_cruise_accel(-0.5) == -0.5

  def test_limiter_above_the_car_leaves_cruise_alone(self):
    # a curve target above the car: the cruise candidate keeps accelerating toward it
    assert self.make(LongitudinalPlanSource.sccVision, 22., v_ego=18., a_prev=0.5).update_cruise_accel(0.5) == 0.5

  def test_never_raises_the_cruise_candidate(self):
    assert self.make(LongitudinalPlanSource.sccMap, 19.8, a_prev=-0.5).update_cruise_accel(-0.5) == -0.5

  def test_positive_accel_is_released_faster_than_brake_is_built(self):
    # a bend seen again while the car re-accelerates: off the throttle at the release multiple
    step = op_long_cruise_jerk(20.) * DT_MDL
    a = self.make(LongitudinalPlanSource.sccVision, 10., a_prev=1.0).update_cruise_accel(1.0)
    assert a == pytest.approx(1.0 - OP_LONG_RELEASE_JERK_X * step)
    # from zero or below, braking builds at the cruise jerk
    a = self.make(LongitudinalPlanSource.sccVision, 10., a_prev=-0.3).update_cruise_accel(0.)
    assert a == pytest.approx(-0.3 - step)

  def test_release_does_not_carry_its_rate_into_braking(self):
    # crossing zero: at most one cruise step below it
    step = op_long_cruise_jerk(20.) * DT_MDL
    a = self.make(LongitudinalPlanSource.sccVision, 10., a_prev=0.5 * step).update_cruise_accel(1.0)
    assert a == pytest.approx(-step)

  def test_release_applies_to_curve_limiters_only(self):
    # a set-speed drop keeps upstream's candidate untouched
    assert self.make(LongitudinalPlanSource.cruise, 10., a_prev=1.0).update_cruise_accel(0.9) == 0.9


class TestCurveCap(OpenpilotTestCase):
  """The cap for a bend that needs firm braking: any speed target may be the lowest, and it only lowers the plan."""

  STEP = SCC_V_FIRM_JERK * DT_MDL

  def make(self, firm=0., op_long=True):
    planner = make_planner(op_long)[0]
    planner.scc = SimpleNamespace(vision=SimpleNamespace(firm_decel=firm))
    return planner

  def test_builds_from_the_last_plan_and_lets_go_at_its_own_rate(self):
    planner, a = self.make(2.4), -0.6
    while a > -2.4:
      a = max(a - self.STEP, -2.4)
      assert planner.update_curve_cap(False, -0.6) == pytest.approx(a)
    planner.scc.vision.firm_decel = 0.
    while a + self.STEP < -1e-6:
      a += self.STEP
      assert planner.update_curve_cap(False, 0.) == pytest.approx(a)
    assert planner.update_curve_cap(False, 0.) is None

  def test_follows_a_need_that_eases(self):
    planner = self.make(2.4)
    planner.a_curve_cap, planner.scc.vision.firm_decel = -2.4, 1.2
    assert planner.update_curve_cap(False, -2.4) == pytest.approx(-2.4 + self.STEP)

  def test_comes_off_the_gas_before_it_brakes(self):
    planner, a = self.make(2.4), 1.2
    planner.v_ego = 22.
    off = OP_LONG_RELEASE_JERK_X * op_long_cruise_jerk(22.) * DT_MDL
    while a > 0.:
      cap = planner.update_curve_cap(False, a)
      assert -self.STEP <= cap and a - cap <= max(off, self.STEP) + 1e-9
      a = cap
    assert planner.update_curve_cap(False, a) == pytest.approx(a - self.STEP)

  def test_a_need_that_returns_builds_from_the_plan(self):
    planner = self.make(2.4)
    planner.a_curve_cap = -0.2
    assert planner.update_curve_cap(False, -0.8) == pytest.approx(-0.8 - self.STEP)

  def test_harder_braking_for_a_lead_is_not_taken_over(self):
    assert self.make(1.5).update_curve_cap(False, -3.4) == pytest.approx(-1.5)

  def test_random_needs_never_step(self):
    rng = np.random.default_rng(3)
    planner, a_prev = self.make(), 0.5
    planner.v_ego = 25.
    for _ in range(5000):
      if rng.random() < 0.1:
        planner.scc.vision.firm_decel = float(rng.choice([0., rng.uniform(0.8, 3.)]))
      other = a_prev + rng.uniform(-0.05, 0.05)  # the rest of the plan moves slowly
      before = planner.a_curve_cap
      cap = planner.update_curve_cap(False, a_prev)
      out = min(np.clip(other, -1., 1.5), math.inf if cap is None else cap)
      assert out >= a_prev - max(self.STEP, OP_LONG_RELEASE_JERK_X * op_long_cruise_jerk(25.) * DT_MDL) - 0.05 - 1e-9
      if before is not None and cap is not None:
        assert cap <= before + self.STEP + 1e-9
      a_prev = out if cap is not None else float(np.clip(out + 0.05, -1., 1.5))

  def test_every_target_keeps_it(self):
    for source in LongitudinalPlanSource.schema.enumerants:
      planner = self.make(2.4)
      planner.source = source
      for _ in range(60):
        cap = planner.update_curve_cap(False, 0.)
      assert cap == pytest.approx(-2.4)

  def test_a_reset_ends_it_at_once(self):
    planner = self.make(2.4)
    planner.update_curve_cap(False, -2.)
    assert planner.update_curve_cap(True, -2.) is None

  def test_none_without_a_need_or_openpilot_long(self):
    assert self.make(0.).update_curve_cap(False, -1.) is None
    assert self.make(2.4, op_long=False).update_curve_cap(False, -1.) is None
