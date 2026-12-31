"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

# Every setting the C4 shows is on the phone app too (the app and sunnylink draw their pages from
# settings_ui.json), unless it is listed in C4_ONLY with the reason. A setting added to the device,
# by us or by an upstream merge, fails here until it gets an app row or a C4_ONLY entry.

import json
import os

os.environ["BIG"] = "0"
os.environ.setdefault("SCALE", "1")

from unittest import mock

from openpilot.sunnypilot.sunnylink.tools.generate_settings_schema import DEFINITION_PATH

# param -> why the app has no row for it
C4_ONLY: dict[str, str] = {
  "BluetoothAllowed": "a phone is paired and Bluetooth switched on the device only (params_guard BLOCKED_PARAMS)",
  "JetlinkLink": "the link mode turns ADB off and switches only parked; the app's Jetlink page shows the Jetson instead",
  "SettingsWebHotspotAuto": "on the app's own Network page (settings_web hotspot API), not the settings list",
}


def _schema_keys(node):
  if isinstance(node, dict):
    if "key" in node and "widget" in node:
      yield node["key"]
    for v in node.values():
      yield from _schema_keys(v)
  elif isinstance(node, list):
    for v in node:
      yield from _schema_keys(v)


def _device_params() -> set[str]:
  """The params of every param widget the C4 settings build, read from the widgets as they are made."""
  from openpilot.selfdrive.ui.mici.widgets import button as op_button
  from openpilot.selfdrive.ui.sunnypilot.mici.widgets import button as sp_button

  seen: set[str] = set()

  def recorder(cls):
    init = cls.__init__

    def wrapped(self, first, param, *args, **kwargs):
      seen.add(param)
      init(self, first, param, *args, **kwargs)
    return mock.patch.object(cls, "__init__", wrapped)

  classes = (op_button.BigParamControl, op_button.BigMultiParamToggle, op_button.BigCircleParamControl, sp_button.BigParamOption)
  patches = [recorder(c) for c in classes]
  for p in patches:
    p.start()
  try:
    from openpilot.selfdrive.ui.sunnypilot.mici.layouts.settings import SettingsLayoutSP
    SettingsLayoutSP()
  finally:
    for p in patches:
      p.stop()
  return seen


def test_every_device_setting_is_in_the_app(params):
  with open(DEFINITION_PATH) as f:
    in_app = set(_schema_keys(json.load(f)))
  device = _device_params()
  assert "MazdaEpsAngleMode" in device  # the recorder sees the settings at all

  missing = device - in_app - set(C4_ONLY)
  assert not missing, f"C4 settings missing from the phone app (add a row in settings_ui_src or a C4_ONLY reason): {sorted(missing)}"


def test_c4_only_list_is_current(params):
  """A C4_ONLY entry that the device dropped, or that the app now shows, comes off the list."""
  with open(DEFINITION_PATH) as f:
    in_app = set(_schema_keys(json.load(f)))
  device = _device_params()
  assert not set(C4_ONLY) - device, f"no longer a C4 setting: {sorted(set(C4_ONLY) - device)}"
  assert not set(C4_ONLY) & in_app, f"now in the app: {sorted(set(C4_ONLY) & in_app)}"
