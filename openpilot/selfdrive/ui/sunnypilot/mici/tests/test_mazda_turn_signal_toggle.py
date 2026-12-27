"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

# The turn signal toggle in the lane change settings: shown only for a CX-5 2022, off by default, locked onroad, and saved
# to MazdaTurnSignalExtend on both device UIs.

import os

import pytest

os.environ["BIG"] = "0"
os.environ.setdefault("SCALE", "1")

PARAM = "MazdaTurnSignalExtend"
CX5_2022 = {"brand": "mazda", "platform": "MAZDA_CX5_2022", "name": "Mazda CX-5 2022"}
CX9_2021 = {"brand": "mazda", "platform": "MAZDA_CX9_2021", "name": "Mazda CX-9 2021"}


def _mici():
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.steering import SteeringLayoutMici
  toggle = SteeringLayoutMici()._lc_turn_signal
  return toggle, lambda: toggle.enabled, toggle, lambda: toggle._checked


def _tici():
  from openpilot.selfdrive.ui.sunnypilot.layouts.settings.steering_sub_layouts.lane_change_settings import LaneChangeSettingsLayout
  toggle = LaneChangeSettingsLayout(lambda: None)._turn_signal_extend
  return toggle, lambda: toggle.action_item.enabled, toggle.action_item.toggle, toggle.action_item.toggle.get_state


@pytest.fixture(autouse=True)
def offroad_no_car(params):
  from openpilot.selfdrive.ui.ui_state import ui_state
  ui_state.CP, ui_state.started = None, False
  params.remove(PARAM)
  yield
  ui_state.started = False


@pytest.mark.parametrize("make", [_mici, _tici])
class TestMazdaTurnSignalToggle:
  @pytest.mark.parametrize("bundle, shown", [(CX5_2022, True), (CX9_2021, False)])
  def test_visibility(self, params, make, bundle, shown):
    params.put("CarPlatformBundle", bundle, block=True)
    assert make()[0].is_visible == shown

  def test_off_by_default_locked_onroad_and_saved(self, params, make):
    from openpilot.selfdrive.ui.sunnypilot.mici.tests.test_mici_settings import wait_for_param
    from openpilot.selfdrive.ui.ui_state import ui_state
    from openpilot.system.ui.lib.application import MousePos
    params.put("CarPlatformBundle", CX5_2022, block=True)
    assert not params.get_bool(PARAM)
    _, enabled, widget, state = make()
    assert enabled() and not state()
    ui_state.started = True
    assert not enabled()
    ui_state.started = False
    widget._handle_mouse_release(MousePos(0, 0))
    assert wait_for_param(params, PARAM) is True
    assert make()[3]()
