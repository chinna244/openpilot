"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from pathlib import Path

import pytest

from opendbc.car.mazda.values import CAR
from opendbc.car.structs import car
from opendbc.sunnypilot.car.mazda.long_mode import long_offer
from openpilot.common.params import Params, UnknownKeyName
from openpilot.common.test import OpenpilotTestCase
from openpilot.common.version import training_version, training_version_sp
from openpilot.sunnypilot.models.helpers import ACTIVE_BUNDLE_KEYS, REQUIRED_JSON_VERSION
from openpilot.sunnypilot.system.params_migration_zp import E2E_ASSISTS, E2E_ASSISTS_MIGRATED, OLD_LANE_CENTER_READOUT, \
  run_migration_zp


class TestE2EAssistsMigration(OpenpilotTestCase):
  """Existing installs hold the old declared default (off) on disk; the migration turns the
  assists on once, then leaves the driver's choice alone."""

  def test_turns_on_the_materialized_old_default(self):
    params = Params()
    for key in E2E_ASSISTS:
      params.put_bool(key, False, block=True)  # what manager_init wrote under the old default
    run_migration_zp(params)
    assert all(params.get_bool(key) for key in E2E_ASSISTS)
    assert params.get_bool(E2E_ASSISTS_MIGRATED)

  def test_runs_once(self):
    params = Params()
    run_migration_zp(params)
    params.put_bool("ExperimentalModeSetSpeed", False, block=True)  # the driver turns it off
    run_migration_zp(params)
    assert not params.get_bool("ExperimentalModeSetSpeed")


class TestLaneCenterDefault(OpenpilotTestCase):
  """Lane Center Assist is off on a new install (upstream's Blendful default), and the migration
  leaves an existing install's choice alone."""

  def test_stays_as_stored(self):
    params = Params()
    for on in (False, True):
      params.put_bool("Blendful", on, block=True)
      run_migration_zp(params)
      assert params.get_bool("Blendful") is on


class TestLaneCenterUIMigration(OpenpilotTestCase):
  """The old int's debug (2) becomes on; BlendfulReadout, no longer a declared key, is only removed."""

  @staticmethod
  def _old_readout(params: Params) -> Path:
    return Path(params.get_param_path(OLD_LANE_CENTER_READOUT))

  def test_old_readout_is_removed(self):
    params = Params()
    params.put_bool("LaneCenterUI", False, block=True)
    self._old_readout(params).write_bytes(b"1")
    run_migration_zp(params)
    assert not params.get_bool("LaneCenterUI")
    assert not self._old_readout(params).exists()

  def test_old_debug_gets_the_gauge(self):
    params = Params()
    Path(params.get_param_path("LaneCenterUI")).write_bytes(b"2")
    run_migration_zp(params)
    assert params.get_bool("LaneCenterUI")

  def test_no_old_value_leaves_the_setting(self):
    params = Params()
    params.put_bool("LaneCenterUI", False, block=True)  # the driver turned it off
    run_migration_zp(params)
    assert not params.get_bool("LaneCenterUI")

  def test_old_key_is_gone(self):
    with pytest.raises(UnknownKeyName):
      Params().get(OLD_LANE_CENTER_READOUT)


class TestSunnypilotTrainingSeed(OpenpilotTestCase):
  """hardwared blocks onroad until sunnypilot's guide is done: only a new install may see it."""

  def test_existing_install_skips_the_guide(self):
    params = Params()
    params.put("CompletedTrainingVersion", training_version, block=True)
    run_migration_zp(params)
    assert params.get("CompletedTrainingVersionSP") == training_version_sp

  def test_new_install_sees_it(self):
    params = Params()
    for stored in (None, "0"):
      if stored is not None:
        params.put("CompletedTrainingVersion", stored, block=True)
      run_migration_zp(params)
      assert params.get("CompletedTrainingVersionSP") is None

  def test_a_guide_left_open_stays_open(self):
    params = Params()
    params.put("CompletedTrainingVersion", training_version, block=True)
    params.put("CompletedTrainingVersionSP", "0", block=True)
    run_migration_zp(params)
    assert params.get("CompletedTrainingVersionSP") == "0"


class TestTheDriversPicksStand(OpenpilotTestCase):
  """fork: upstream moves every install once to its new small model and, on this car, to the radar race. Here both are the driver's."""

  def test_no_switch_of_the_small_model_or_the_radar_method(self):
    small = {"ref": "ccm", "internalName": "CCM", "minimumSelectorVersion": REQUIRED_JSON_VERSION}
    picks = {ACTIVE_BUNDLE_KEYS["qcom"]: small, "MazdaRadarMode": 2, "MazdaAlphaLong": 1, "AlphaLongitudinalEnabled": True,
             "MazdaStockCruise": False, "SpeedLimitPolicy": 2}
    params = Params()
    for key, value in picks.items():
      params.put(key, value, block=True)
    for _ in range(2):
      run_migration_zp(params)
      assert {key: params.get(key) for key in picks} == picks
      engine = [car.CarParams.CarFw(ecu="engine", fwVersion=b"PW67-188K2-E\x00")]
      offer = long_offer(CAR.MAZDA_CX5_2022, True, engine, params.get, True)
      assert offer.on and offer.alpha_switch and not offer.race
