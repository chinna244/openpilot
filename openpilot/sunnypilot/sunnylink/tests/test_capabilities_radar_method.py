"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import json
from unittest.mock import patch

from opendbc.sunnypilot.car.mazda.long_mode import RADAR_MODE_CAN_FILTER, RADAR_MODE_RACE, RADAR_MODE_TEARDOWN
from openpilot.common.params import Params
from openpilot.sunnypilot.selfdrive.car.tests.fakes import mazda_cp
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
  """sunnylink shows a Mazda's longitudinal rows only where the device does (opendbc long_mode.long_tier): the
  switch back to the car's own cruise where longitudinal is the default, the alpha switch and the radar method on
  the alpha interface."""

  @staticmethod
  def _caps(settings=None, **car):
    params = Params()
    params.put("CarParamsPersistent", mazda_cp(**car).to_bytes(), block=True)
    for key in ("MazdaAlphaLong", "MazdaStockCruise", "AlphaLongitudinalEnabled"):
      params.remove(key)
    for key, value in (settings or {}).items():
      params.put(key, value, block=True)
    return generate_capabilities(params)

  def test_is_a_car_field(self):
    for field in ("mazda_race_offered", "mazda_stock_cruise_offered"):
      assert field in CAR_CAPABILITY_FIELDS
      assert generate_capabilities(Params())[field] is False

  @patch("opendbc.car.mazda.values.RACE_DENIED_PCM_PREFIXES", (b'DENY-',))
  def test_follows_the_car(self):
    # one of each kind of offer; the full matrix is opendbc's (TestLongOffer)
    #                                              stock cruise, alpha, radar method, longitudinal
    for car_kw, settings, expected in [
      ({}, {}, (True, False, False, True)),                                # a race platform: on by default
      ({}, {"MazdaStockCruise": True}, (True, False, False, False)),
      ({}, {"MazdaAlphaLong": 2, "AlphaLongitudinalEnabled": True}, (False, True, True, True)),   # held on the alpha interface
      ({"platform": "MAZDA_CX5_KE"}, {}, (False, True, True, False)),         # an older body: the race untested
      ({"pcm": b'DENY-188K2-A'}, {}, (False, True, False, False)),         # a part the race fails on
      ({"long_capable": False}, {}, (False, False, False, False)),         # a stock older EPS
      ({"brand": "toyota", "long_capable": False}, {}, (False, False, False, False)),
    ]:
      caps = self._caps(settings, **car_kw)
      got = tuple(caps[k] for k in ("mazda_stock_cruise_offered", "alpha_long_available", "mazda_race_offered", "has_longitudinal_control"))
      assert got == expected, (car_kw, settings)

  def test_the_mazda_cruise_row_matches_the_device(self):
    with open(DEFINITION_PATH) as f:
      row = next(i for i in _items(json.load(f)) if i["key"] == "MazdaStockCruise")
    assert row["visibility"] == [{"type": "capability", "field": "mazda_stock_cruise_offered", "equals": True}]
    # read at the car start, like the alpha switch: never while engaged, and onroad a change cycles onroad
    assert row["needs_onroad_cycle"] is True and {"type": "not_engaged"} in row["enablement"]

  def test_follows_the_can_filter(self):
    # fork: the Smart CAN Filter option is its own capability (CX-5 2022 with alpha long), apart from the race's
    assert "mazda_can_filter_offered" in CAR_CAPABILITY_FIELDS
    assert generate_capabilities(Params())["mazda_can_filter_offered"] is False
    for fingerprint, alpha, offered in [
      ("MAZDA_CX5_2022", True, True),
      ("MAZDA_CX5_2022", False, False),
      ("MAZDA_CX9_2021", True, False),
    ]:
      caps = self._caps({"MazdaAlphaLong": 1}, platform=fingerprint, long_capable=alpha, pcm=None)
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
