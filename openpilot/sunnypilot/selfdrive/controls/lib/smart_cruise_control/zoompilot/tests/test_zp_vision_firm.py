"""
Firm braking: a bend ahead that the car would enter over _FIRM_LAT is braked for as hard as it needs, past vision's
comfort cap. A bend only over the comfort speed, one already reached, a flicker, the turn the car is in and stock ACC
are braked for as before.
"""
from unittest import mock

import numpy as np
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.limits import SCC_V_FIRM_A_MAX, SCC_V_OP_LONG_A_BUDGET
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.zoompilot import vision_controller
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.zoompilot.vision_controller import SmartCruiseControlVision
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.zoompilot.tests.vision_harness import VisionCase, curve_at, make_cp

V = 25.5  # 57 mph, the ramp of route 00000075
RAMP = 1 / 60.
SEEN = int(round(vision_controller._FIRM_SEEN_T / DT_MDL))


class TestFirmDecel(VisionCase):
  def firm(self, v, kappa_fn, frames=SEEN + 4, scc=None, **kwargs):
    scc = scc or self.scc_v
    for _ in range(frames):
      scc.update(self.make_sm(v, kappa_fn, **kwargs), True, False, v, 0., v)
    return scc.firm_decel

  @pytest.mark.parametrize("side", [1., -1.])
  def test_a_ramp_is_braked_for_as_hard_as_it_needs(self, side):
    d = 110.
    a = self.firm(V, lambda s: side * curve_at(d, RAMP)(s))
    v_end = (vision_controller._FIRM_LAT / RAMP) ** 0.5
    # the first path point in the bend is up to one model sample past its start
    needed = (V ** 2 - v_end ** 2) / (2 * (d - V * self.scc_v.limits.t_lead))
    assert SCC_V_OP_LONG_A_BUDGET < 0.75 * needed < a <= needed

  def test_never_past_its_limit(self):
    assert self.firm(V, curve_at(50., 1 / 25.)) == pytest.approx(SCC_V_FIRM_A_MAX)

  def test_a_highway_bend_over_the_comfort_speed_only_is_left_to_the_cap(self):
    v = 34.  # 76 mph, r = 330 m: 3.5 m/s2
    assert self.firm(v, curve_at(100., 1 / 330.)) == 0.
    assert self.scc_v.a_required > SCC_V_OP_LONG_A_BUDGET  # the comfort speed alone would have asked for more

  def test_a_bend_already_reached_asks_for_nothing(self):
    reach = V * (self.scc_v.limits.t_lead + 1.0)  # under a second of road left once the brakes act
    assert self.firm(V, lambda s: RAMP if s < 0.9 * reach else 0.) == 0.

  def test_a_flicker_asks_for_nothing(self):
    assert self.firm(V, curve_at(110., RAMP), frames=SEEN - 1) == 0.
    assert self.firm(V, lambda s: 0., frames=1) == 0.
    assert self.firm(V, curve_at(110., RAMP), frames=SEEN - 1) == 0.

  def test_the_turn_the_car_is_in_keeps_its_own_cap(self):
    v = 15.
    road = curve_at(30., 1 / 30.)
    assert self.firm(v, road) > SCC_V_OP_LONG_A_BUDGET
    with mock.patch.object(SmartCruiseControlVision, '_in_turn_capped', True):
      assert self.scc_v.firm_decel == 0.

  def test_a_bank_against_the_bend_needs_more(self):
    need = [self.firm(V, curve_at(110., RAMP), scc=SmartCruiseControlVision(make_cp()), roll=r)
            for r in (-0.06, 0., 0.06)]
    assert need[0] > need[1] > need[2]

  def test_driver_gas_and_stock_acc_get_none(self):
    self.firm(V, curve_at(110., RAMP))
    self.scc_v.update(self.make_sm(V, curve_at(110., RAMP)), True, True, V, 0., V)
    assert self.scc_v.firm_decel == 0.
    assert self.firm(V, curve_at(110., RAMP), scc=self.stock()) == 0.

  def test_random_roads_stay_in_bounds(self):
    rng = np.random.default_rng(1)
    for _ in range(300):
      v, d, k = rng.uniform(5., 36.), rng.uniform(0., 200.), 10 ** rng.uniform(-3.5, -1.2)
      a = self.firm(v, curve_at(d, k), frames=int(rng.integers(1, 8)), cur_curvature=rng.uniform(0., k))
      assert np.isfinite(a) and (a == 0. or SCC_V_OP_LONG_A_BUDGET < a <= SCC_V_FIRM_A_MAX)
      if v ** 2 * k < vision_controller._FIRM_LAT + vision_controller._FIRM_BANK_MIN:
        assert a == 0.
