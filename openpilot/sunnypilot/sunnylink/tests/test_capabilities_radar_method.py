"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import json

from opendbc.car.structs import car
from opendbc.sunnypilot.car.mazda.long_mode import RADAR_MODE_CAN_FILTER, RADAR_MODE_RACE, RADAR_MODE_TEARDOWN
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.sunnylink.capabilities import CAR_CAPABILITY_FIELDS, generate_capabilities
from openpilot.sunnypilot.sunnylink.tools.generate_settings_schema import DEFINITION_PATH


def _items(node):
  if isinstance(node, dict):
    if "key" in node and "widget" in node:
      yield node
    for v in node.values():
      yield from _items(v)
  elif isinstance(node, list):
    for v in node:
      yield from _items(v)


class TestRadarMethodRow(OpenpilotTestCase):
  """sunnylink shows the radar method only where the device does: a Mazda whose engine part the race is offered on."""

  @staticmethod
  def _caps(**cp):
    params = Params()
    params.put("CarParamsPersistent", car.CarParams.new_message(**cp).to_bytes(), block=True)
    return generate_capabilities(params)

  def test_is_a_car_field(self):
    assert "mazda_race_offered" in CAR_CAPABILITY_FIELDS
    assert generate_capabilities(Params())["mazda_race_offered"] is False

  def test_follows_the_car(self):
    for brand, alpha, pcm, offered in [
      ("mazda", True, b'PX2G-188K2-H', True),
      ("mazda", True, b'PYFB-188K2-A', True),  # unverified: offered too
      ("mazda", False, b'PX2G-188K2-H', False),
      ("toyota", True, b'PX2G-188K2-H', False),
    ]:
      caps = self._caps(brand=brand, alphaLongitudinalAvailable=alpha, carFw=[{'ecu': 'engine', 'fwVersion': pcm}])
      assert caps["mazda_race_offered"] is offered, (brand, alpha, pcm)

  def test_follows_the_can_filter(self):
    # fork: the Smart CAN Filter option is its own capability (CX-5 2022 with alpha long), apart from the race's
    assert "mazda_can_filter_offered" in CAR_CAPABILITY_FIELDS
    assert generate_capabilities(Params())["mazda_can_filter_offered"] is False
    for fingerprint, alpha, offered in [
      ("MAZDA_CX5_2022", True, True),
      ("MAZDA_CX5_2022", False, False),
      ("MAZDA_CX9_2021", True, False),
    ]:
      caps = self._caps(brand="mazda", carFingerprint=fingerprint, alphaLongitudinalAvailable=alpha)
      assert caps["mazda_can_filter_offered"] is offered, (fingerprint, alpha)
      assert caps["mazda_race_offered"] is False  # no engine part read: the race is not offered

  def test_row_matches_the_device(self):
    with open(DEFINITION_PATH) as f:
      row = next(i for i in _items(json.load(f)) if i["key"] == "MazdaRadarMode")
    # RADAR_MODE_TEARDOWN, RADAR_MODE_RACE, fork: RADAR_MODE_CAN_FILTER; sunnylinkd writes it offroad only
    assert [o["value"] for o in row["options"]] == [RADAR_MODE_TEARDOWN, RADAR_MODE_RACE, RADAR_MODE_CAN_FILTER] == [0, 1, 2]
    # each method's option is gated on its own capability; the row shows where either is offered
    gates = [o.get("enablement") for o in row["options"]]
    assert gates == [None, [{"type": "capability", "field": "mazda_race_offered", "equals": True}],
                     [{"type": "capability", "field": "mazda_can_filter_offered", "equals": True}]]
    assert row["visibility"] == [{"type": "any", "conditions": [
      {"type": "capability", "field": "mazda_race_offered", "equals": True},
      {"type": "capability", "field": "mazda_can_filter_offered", "equals": True}]}]
    assert {"type": "offroad_only"} in row["enablement"]
    assert {"type": "param", "key": "AlphaLongitudinalEnabled", "equals": True} in row["enablement"]
