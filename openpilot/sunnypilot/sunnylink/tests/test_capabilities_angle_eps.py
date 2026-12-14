"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import json

from opendbc.car.mazda.values import ANGLE_EPS_FW
from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.sunnylink.capabilities import CAR_CAPABILITY_FIELDS, generate_capabilities
from openpilot.sunnypilot.sunnylink.tools.generate_settings_schema import DEFINITION_PATH

ANGLE = sorted(ANGLE_EPS_FW)[0]
STOCK = ANGLE.replace(b"+", b"-")


def _items(node):
  if isinstance(node, dict):
    if "key" in node and "widget" in node:
      yield node
    for v in node.values():
      yield from _items(v)
  elif isinstance(node, list):
    for v in node:
      yield from _items(v)


class TestSteerByAngleRow(OpenpilotTestCase):
  """The app shows steer by angle where the device does: a Mazda whose EPS reported the angle firmware."""

  @staticmethod
  def _caps(**cp):
    params = Params()
    params.put("CarParamsPersistent", car.CarParams.new_message(**cp).to_bytes(), block=True)
    return generate_capabilities(params)

  def test_is_a_car_field(self):
    assert "mazda_angle_eps" in CAR_CAPABILITY_FIELDS
    assert generate_capabilities(Params())["mazda_angle_eps"] is False

  def test_follows_the_eps(self):
    for brand, fw, fitted in [
      ("mazda", [{'ecu': 'eps', 'fwVersion': ANGLE}], True),
      ("mazda", [{'ecu': 'eps', 'fwVersion': STOCK}], False),
      ("mazda", [], False),
      ("mazda", [{'ecu': 'engine', 'fwVersion': ANGLE}], False),
      ("toyota", [{'ecu': 'eps', 'fwVersion': ANGLE}], False),
    ]:
      caps = self._caps(brand=brand, carFw=fw)
      assert caps["mazda_angle_eps"] is fitted, (brand, fw)

  def test_row_matches_the_device(self):
    with open(DEFINITION_PATH) as f:
      row = next(i for i in _items(json.load(f)) if i["key"] == "MazdaEpsAngleMode")
    assert row["widget"] == "toggle"
    assert {"type": "capability", "field": "mazda_angle_eps", "equals": True} in row["visibility"]
    # sunnylinkd writes it offroad only (OFFROAD_ONLY_PARAMS)
    assert {"type": "offroad_only"} in row["enablement"]
