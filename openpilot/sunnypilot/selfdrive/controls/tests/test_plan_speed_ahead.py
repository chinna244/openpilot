"""CarControlZP.planSpeedAhead: the plan's fastest speed over the next PLAN_SPEED_AHEAD_T s, for the Mazda's gas-tap stop."""
import numpy as np
import pytest

from opendbc.car import structs
from openpilot.cereal import custom
from openpilot.selfdrive.car.helpers import convert_carControlSP
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import PLAN_SPEED_AHEAD_T, plan_speed_ahead

T = np.array(ModelConstants.T_IDXS[:17])


@pytest.mark.parametrize("seed", range(50))
def test_is_the_fastest_speed_within_the_window(seed):
  speeds = np.random.default_rng(seed).uniform(0., 5., 17)
  assert plan_speed_ahead(speeds.tolist()) == pytest.approx(speeds[T <= PLAN_SPEED_AHEAD_T].max())


def test_a_launch_past_the_window_does_not_count():
  speeds = np.where(T <= PLAN_SPEED_AHEAD_T, 0.06, 2.6)
  assert plan_speed_ahead(speeds.tolist()) == pytest.approx(0.06)


def test_no_plan_is_zero():
  assert plan_speed_ahead([]) == 0.


def test_reaches_the_car_controller():
  """The capnp field crosses to opendbc's CarControlZP by name."""
  msg = custom.CarControlSP.new_message()
  msg.zoompilot.planSpeedAhead = 2.6
  cc_sp = convert_carControlSP(msg.as_reader())
  assert isinstance(cc_sp, structs.CarControlSP)
  assert cc_sp.zoompilot.planSpeedAhead == pytest.approx(2.6)
