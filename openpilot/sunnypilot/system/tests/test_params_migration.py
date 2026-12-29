"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.system.params_migration import _migrate_mazda_longitudinal, _migrate_model_bundle_slots, run_migration


class TestModelBundleSlotMigration(OpenpilotTestCase):
  """Pre-split, a chestnut user's big-model selection lived in the single ActiveBundle.
  The migration seeds both slots; per-source validation later drops whichever does not
  match its own manifest."""

  def test_seeds_chestnut_slot_from_active_bundle(self):
    params = Params()
    bundle = {"ref": "big", "minimumSelectorVersion": 18}
    params.put("ModelManager_ActiveBundle", bundle, block=True)
    _migrate_model_bundle_slots(params)
    assert params.get("ModelManager_ActiveBundleChestnut") == bundle
    assert params.get("ModelManager_ActiveBundle") == bundle

  def test_noop_when_chestnut_slot_already_set(self):
    params = Params()
    params.put("ModelManager_ActiveBundle", {"ref": "small"}, block=True)
    params.put("ModelManager_ActiveBundleChestnut", {"ref": "big"}, block=True)
    _migrate_model_bundle_slots(params)
    assert params.get("ModelManager_ActiveBundleChestnut") == {"ref": "big"}

  def test_noop_when_no_selection(self):
    params = Params()
    _migrate_model_bundle_slots(params)
    assert params.get("ModelManager_ActiveBundleChestnut") is None



class TestMazdaLongitudinalMigration(OpenpilotTestCase):
  """fork: every install is held on the alpha interface, where the driver's Radar Method (the Smart CAN Filter with it)
  is what the car runs. Upstream moves a race platform to the race by default."""

  def test_held_on_the_alpha_interface_whatever_was_there(self):
    for brand in (None, "mazda", "toyota"):
      for alpha in (None, False, True):
        for radar_mode in (None, 0, 1, 2):
          for hold in (None, 0, 1, 2):
            params = Params()
            settings = {"AlphaLongitudinalEnabled": alpha, "MazdaRadarMode": radar_mode, "MazdaAlphaLong": hold}
            for key, value in settings.items():
              params.remove(key) if value is None else params.put(key, value, block=True)
            params.remove("CarParamsPersistent")
            if brand is not None:
              params.put("CarParamsPersistent", car.CarParams.new_message(brand=brand).to_bytes(), block=True)
            _migrate_mazda_longitudinal(params)
            assert params.get("MazdaAlphaLong") == 1
            # the driver's own choices are not touched
            assert params.get("MazdaRadarMode") == radar_mode and params.get("AlphaLongitudinalEnabled") == alpha
            assert not params.get_bool("MazdaStockCruise")

  def test_the_boot_holds_it(self):
    params = Params()
    params.remove("MazdaAlphaLong")
    run_migration(params)
    assert params.get("MazdaAlphaLong") == 1
