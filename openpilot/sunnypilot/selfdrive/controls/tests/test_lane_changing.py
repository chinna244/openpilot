"""CarControlZP.laneChanging: true only while the car moves over, for the Mazda's turn signal extension (opendbc turn_signal.py)."""
from types import SimpleNamespace

import pytest

import openpilot.cereal.messaging as messaging
from openpilot.selfdrive.car.helpers import convert_carControlSP
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt


@pytest.mark.parametrize("state, changing", [("off", False), ("preLaneChange", False), ("laneChangeStarting", True)])
def test_reaches_the_car_controller(state, changing):
  sm = {s: getattr(messaging.new_message(s), s) for s in ("modelV2", "radarState", "selfdriveStateSP", "longitudinalPlan")}
  sm["modelV2"].meta.laneChangeState = state
  controls = SimpleNamespace(get_lead_data=ControlsExt.get_lead_data, lane_change_smoothing=SimpleNamespace(jerk_factor=1.))
  cc_sp = ControlsExt.state_control_ext(controls, sm)
  assert convert_carControlSP(cc_sp.as_reader()).zoompilot.laneChanging == changing
