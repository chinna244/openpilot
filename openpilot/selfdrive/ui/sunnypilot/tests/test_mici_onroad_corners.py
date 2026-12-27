"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

# The C4's right corners: the model icon, the confidence ball, the AEB-off marker and the right blind spot icon
# share them and never cover each other, whichever of them show. Drawn by the real road view.

import os

os.environ["BIG"] = "0"
os.environ.setdefault("SCALE", "1")

import itertools

import numpy as np
import pytest
import raylib_nb as rl

from openpilot.cereal import messaging


@pytest.fixture
def road_view(params, monkeypatch):
  """draw(...) renders the road view's overlays until they settle and returns where each corner element drew."""
  from openpilot.selfdrive.ui.mici.onroad import augmented_road_view as arv, confidence_ball
  from openpilot.selfdrive.ui.ui_state import ChestnutState, UIStatus, ui_state

  monkeypatch.setattr(arv.CameraView, "_render", lambda self, rect: None)
  monkeypatch.setattr(arv.CameraView, "_update_state", lambda self: None)
  monkeypatch.setattr(arv.AugmentedRoadView, "_switch_stream_if_needed", lambda self, sm: None)
  monkeypatch.setattr(ui_state, "_started_frame", -1)
  monkeypatch.setattr(ui_state, "started", True)
  monkeypatch.setattr(ui_state, "status", UIStatus.ENGAGED)
  monkeypatch.setattr(ui_state, "blindspot", True)
  rl.set_target_fps(0)  # frames are counted, not timed
  view = arv.AugmentedRoadView()
  monkeypatch.setattr(view._alert_renderer, "_alert_source", lambda: None)
  monkeypatch.setattr(view._confidence_ball, "_update_state", lambda: None)
  hud = view._hud_renderer
  balls = []
  monkeypatch.setattr(confidence_ball, "draw_circle_gradient", lambda x, y, r, *a: balls.append(rl.Rectangle(x - r, y - r, 2 * r, 2 * r)))

  def draw(model_icon: bool, aeb_off: bool, blind_spot: bool, confidence: float) -> dict[str, rl.Rectangle]:
    rects = {}
    draw_ex, draw_pro = rl.draw_texture_ex, rl.draw_texture_pro
    icons = {id(hud._txt_chestnut_green): "model icon", id(hud.blind_spot_indicators._txt_blind_spot_right): "blind spot"}

    def record_ex(tex, pos, rot, scale, color):
      if id(tex) in icons:
        rects[icons[id(tex)]] = rl.Rectangle(pos.x, pos.y, tex.width, tex.height)
      draw_ex(tex, pos, rot, scale, color)

    def record_pro(tex, src, dst, *args):
      if tex is hud._txt_aeb_off:
        rects["aeb off"] = dst
      elif tex is hud._txt_wheel:
        rects["wheel"] = rl.Rectangle(dst.x - dst.width / 2, dst.y - dst.height / 2, dst.width, dst.height)
      draw_pro(tex, src, dst, *args)

    monkeypatch.setattr(ui_state, "chestnut_state", ChestnutState.ACTIVE if model_icon else ChestnutState.DISCONNECTED)
    cs, cs_sp = messaging.new_message("carState"), messaging.new_message("carStateSP")
    cs.carState.rightBlindspot = blind_spot
    cs_sp.carStateSP.zoompilot.stockEcuOff = aeb_off
    monkeypatch.setitem(ui_state.sm.data, "carState", cs.carState)
    monkeypatch.setitem(ui_state.sm.data, "carStateSP", cs_sp.carStateSP)
    view._confidence_ball._confidence_filter.x = confidence
    with monkeypatch.context() as m:
      m.setattr(rl, "draw_texture_ex", record_ex)
      m.setattr(rl, "draw_texture_pro", record_pro)
      for _ in range(60):
        rects.clear()
        rl.begin_drawing()
        rl.clear_background(rl.BLACK)
        view.render(rl.Rectangle(0, 0, 536, 240))
        rl.end_drawing()
    rects["ball"] = balls[-1]
    return rects

  return draw


def _overlap(a: rl.Rectangle, b: rl.Rectangle) -> bool:
  return a.x < b.x + b.width and b.x < a.x + a.width and a.y < b.y + b.height and b.y < a.y + a.height


@pytest.mark.parametrize(("model_icon", "aeb_off"), list(itertools.product([False, True], repeat=2)))
def test_ball_and_icons_stay_apart(road_view, model_icon, aeb_off):
  for confidence in np.linspace(0, 1, 6):
    rects = road_view(model_icon, aeb_off, False, confidence)
    assert ("model icon" in rects, "aeb off" in rects) == (model_icon, aeb_off)
    for (a, ra), (b, rb) in itertools.combinations(rects.items(), 2):
      assert not _overlap(ra, rb), (a, b, confidence)


def test_ball_travel_without_icons_is_the_full_height(road_view):
  assert road_view(False, False, False, 1.0)["ball"].y == pytest.approx(10, abs=0.5)
  assert road_view(False, False, False, 0.0)["ball"].y == pytest.approx(240 - 10 - 32, abs=0.5)


def test_blind_spot_rises_over_the_aeb_marker(road_view):
  assert road_view(False, False, True, 0.5)["blind spot"].y == 100
  rects = road_view(False, True, True, 0.5)
  # the drawn icon ends 28 px above its texture's bottom, the rest is glow
  assert rects["blind spot"].y + rects["blind spot"].height - 28 <= rects["aeb off"].y + 5


REASONS = ("lead", "model_lead", "model", "stop", "turn", "curve", "map", "limit", "cruise")


@pytest.mark.parametrize("nav", [False, True])
@pytest.mark.parametrize("reason", REASONS)
def test_slow_pill_clears_the_model_icon(params, monkeypatch, reason, nav):
  """In the full view the pill keeps the top row; beside the navigation panel it may go under the model icon."""
  from openpilot.selfdrive.ui.mici.onroad import slow_banner
  from openpilot.selfdrive.ui.mici.onroad.hud_renderer import MODEL_SOURCE_MARGIN

  boxes = []
  monkeypatch.setattr(slow_banner.rl, "draw_rectangle_rounded_lines_ex", lambda box, *a: boxes.append(box))
  banner = slow_banner.SlowBanner()
  monkeypatch.setattr(banner, "_update_state", lambda: None)
  banner.set_should_draw(True)
  banner.set_model_icon_bottom(48)
  banner._filter.reason, banner._alpha_filter.x = reason, 1.0
  banner._label = banner._label_for(reason, True, 36.6, 13.4, False)
  rect = rl.Rectangle(0, 0, 275, 240) if nav else rl.Rectangle(72, 0, 464, 240)
  rl.begin_drawing()
  banner.render(rect)
  rl.end_drawing()
  box, = boxes
  icon = rl.Rectangle(rect.x + rect.width - MODEL_SOURCE_MARGIN - 61, MODEL_SOURCE_MARGIN, 61, 36)
  assert not _overlap(box, icon)
  assert box.x >= rect.x + 72 and box.x + box.width <= rect.x + rect.width
  if not nav:
    assert box.y == 12
    assert box.x + box.width / 2 == pytest.approx(rect.x + rect.width / 2)
