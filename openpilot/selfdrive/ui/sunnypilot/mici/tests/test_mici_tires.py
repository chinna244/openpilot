import os
import time

import pytest

os.environ["BIG"] = "0"
os.environ.setdefault("SCALE", "1")

from openpilot.selfdrive.ui.sunnypilot.tests import helpers

GOOD = [35.4, 34.8, 35.4, 35.2]


def save(params, psi, t=None):
  params.put("TirePressures", {"psi": psi, "t": [t] * 4}, block=True)


def car(monkeypatch, fingerprint):
  from opendbc.car.structs import car
  from openpilot.selfdrive.ui.ui_state import ui_state
  monkeypatch.setattr(ui_state, "CP", fingerprint and car.CarParams.new_message(carFingerprint=fingerprint))


@pytest.mark.parametrize(("psi", "text"), [
  (None, "drive to update"), (GOOD, "all good"), ([35.4, 31.0, 28.6, 35.2], "rear left 28.6"), ([35.4, None, 35.4, 35.2], "some have no reading")])
def test_button_and_page(params, psi, text):
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.tires import TiresBigButton, TiresLayoutMici
  params.remove("TirePressures")
  if psi:
    save(params, psi, time.time())  # noqa: TID251
  btn, page = TiresBigButton(), TiresLayoutMici()
  assert btn.value == text
  helpers.render(page, 536, 240)


def test_page_shows_the_number_at_its_wheel(params, monkeypatch):
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.tires import COLORS, TiresLayoutMici
  save(params, [31.0, 32.0, 28.6, 35.2])  # front right, rear right, rear left, front left
  page, drawn = TiresLayoutMici(), {}
  monkeypatch.setattr(page, "_text", lambda font, text, size, x, y, color, align: drawn.update({text: (x < 268, y < 120, color)}))
  helpers.render(page, 536, 240)
  assert drawn["31.0"] == (False, True, COLORS["low"]) and drawn["32.0"] == (False, False, COLORS["good"])
  assert drawn["28.6"] == (True, False, COLORS["very_low"]) and drawn["35.2"] == (True, True, COLORS["good"])


def test_page_with_a_side_not_known(params, monkeypatch):
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts import tires
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.tires import COLORS, NO_TIRE, TiresBigButton, TiresLayoutMici
  save(params, [31.0, 34.0, 33.0, 28.6])
  params.put("TireRotation", {"order": ["rear", "front_right", "front_left", "rear"]}, block=True)
  assert TiresBigButton().value == "one rear tire 28.6"
  page, drawn, wheels = TiresLayoutMici(), [], []
  rounded = tires.rl.draw_rectangle_rounded
  monkeypatch.setattr(tires.rl, "draw_rectangle_rounded", lambda r, a, b, color: (wheels.append(color) if r.width == 12 else None, rounded(r, a, b, color)))
  monkeypatch.setattr(page, "_text", lambda font, text, *a: drawn.append(text))
  helpers.render(page, 536, 240)
  params.remove("TireRotation")
  assert wheels.count(NO_TIRE) == 2 and wheels.count(COLORS["good"]) == 2  # no low wheel on a side nobody knows
  assert drawn.count("rear, side ?") == 2 and "front right" in drawn and "rear left" not in drawn


def test_page_follows_new_readings(params, monkeypatch):
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts import tires
  save(params, GOOD)
  page = tires.TiresLayoutMici()
  page.show_event()
  save(params, [35.4, 34.8, 35.4, 25.0])
  helpers.render(page, 536, 240)
  assert page._view["wheels"]["front_left"]["psi"] == 25.0


@pytest.mark.parametrize(("fingerprint", "shown"), [("MAZDA_CX5_2022", True), ("MAZDA_CX9_2021", False), (None, False)])
def test_button_only_on_the_car_that_is_read(params, monkeypatch, fingerprint, shown):
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.settings import SettingsLayoutSP
  car(monkeypatch, fingerprint)
  btn = next(b for b in SettingsLayoutSP()._scroller.items if getattr(b, "text", "") == "tires")
  assert btn.is_visible == shown


@pytest.mark.parametrize(("age", "text"), [(None, ""), (-50, ""), (20, "now"), (300, "5 min ago"), (7200, "2 h ago"), (200000, "2 d ago")])
def test_age(gui, age, text):
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.tires import age_text
  assert age_text(None if age is None else time.time() - age) == text  # noqa: TID251
