"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

# LaneCenterUI on the C4: off hides lane center assist's center line and its gauge, never the torque arc.

import os

os.environ["BIG"] = "0"
os.environ.setdefault("SCALE", "1")

import json
from types import SimpleNamespace

import numpy as np
import pytest
import raylib_nb as rl

from openpilot.sunnypilot.sunnylink.tools.generate_settings_schema import DEFINITION_PATH

PARAM = "LaneCenterUI"


class _SM(dict):
  updated = {"modelDataV2SP": False}


@pytest.mark.parametrize("shown", [False, True])
def test_center_line(params, monkeypatch, shown):
  from openpilot.selfdrive.ui.sunnypilot.mici.onroad.model_renderer import ModelRendererSP
  from openpilot.selfdrive.ui.sunnypilot.onroad import blendful_zp
  from openpilot.selfdrive.ui.ui_state import ui_state

  drawn = []
  monkeypatch.setattr(blendful_zp, "draw_polygon", lambda *a, **k: drawn.append(a))
  monkeypatch.setattr(blendful_zp.UIStateSP, "lateral_active", staticmethod(lambda _: True))
  monkeypatch.setattr(ui_state, "lane_center_gauge", shown)
  line = ModelRendererSP().blendful
  line._center_points, line._trust, line._alpha.x = np.ones((4, 2), dtype=np.float32), 1.0, 1.0
  line.draw(rl.Rectangle(72, 0, 464, 240))
  assert bool(drawn) == shown


@pytest.mark.parametrize("shown", [False, True])
def test_gauge_and_torque_arc(params, monkeypatch, shown):
  from openpilot.selfdrive.ui.mici.onroad import torque_bar
  from openpilot.selfdrive.ui.mici.onroad.hud_renderer import HudRenderer
  from openpilot.selfdrive.ui.sunnypilot.onroad import blendful_zp
  from openpilot.selfdrive.ui.ui_state import ui_state

  arc, gauge = [], []
  monkeypatch.setattr(torque_bar, "draw_polygon", lambda *a, **k: arc.append(a))
  monkeypatch.setattr(blendful_zp, "draw_polygon", lambda *a, **k: gauge.append(a))
  monkeypatch.setattr(blendful_zp.UIStateSP, "lateral_active", staticmethod(lambda _: True))
  monkeypatch.setattr(torque_bar.TorqueBar, "_update_state", lambda self: None)
  monkeypatch.setattr(rl, "draw_circle", lambda *a: None)
  monkeypatch.setattr(ui_state, "sm", _SM(modelDataV2SP=SimpleNamespace(blendfulTrust=1.0)))
  monkeypatch.setattr(ui_state, "lane_center", True)
  monkeypatch.setattr(ui_state, "lane_center_gauge", shown)
  bar = HudRenderer()._torque_bar
  monkeypatch.setattr(bar._status, "weight", lambda status: 0.0)
  bar._update_state()
  bar._render(rl.Rectangle(72, 0, 464, 240))
  assert arc, "the torque arc always stays"
  assert bool(gauge) == shown


@pytest.mark.parametrize("lane_center", [False, True])
def test_toggle(params, monkeypatch, lane_center):
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.visuals import VisualsLayoutMici
  from openpilot.selfdrive.ui.ui_state import ui_state

  assert params.get(PARAM, return_default=True) is True  # on until the driver turns it off
  monkeypatch.setattr(ui_state, "lane_center", lane_center)
  toggle = VisualsLayoutMici()._toggles[PARAM]
  assert toggle.enabled == lane_center


def test_app_row_shows_on_the_c4():
  with open(DEFINITION_PATH) as f:
    panels = json.load(f)["panels"]
  items = [i for p in panels for s in p.get("sections", []) for i in s.get("items", []) if i["key"] == PARAM]
  assert len(items) == 1
  assert not items[0].get("visibility")
