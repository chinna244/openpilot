import os
import time

import pytest

os.environ["BIG"] = "0"
os.environ.setdefault("SCALE", "1")

from openpilot.selfdrive.ui.sunnypilot.tests import helpers
from openpilot.selfdrive.ui.sunnypilot.tests.helpers import Drawn
from openpilot.selfdrive.ui.sunnypilot.tests.vehicle_states import Finger, said

GOOD = [35.4, 34.8, 35.4, 35.2]


SCREEN = (0, 0, 536, 240)
LIVE = {"on": True, "rpm": 1980.0, "mph": 45, "gear": "D5", "mpg": 28, "fuel": 45, "doors": [],
        "coolant_c": 82, "outside_c": 4, "oil_c": 77, "trans_c": 66}


def save(params, psi, t=None, celsius=None):
  params.put("TirePressures", {"psi": psi, "celsius": celsius or [None] * 4, "t": [t] * 4}, block=True)


@pytest.fixture
def live(params, monkeypatch):
  """The live values the page gets, to change. The settings a test leaves are taken away."""
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts import tires
  from openpilot.selfdrive.ui.ui_state import ui_state
  values = dict(LIVE)
  monkeypatch.setattr(tires.LIVE, "read", lambda wait: values)
  monkeypatch.setattr(ui_state, "is_metric", False)
  monkeypatch.setattr(ui_state, "started", True)
  yield values
  for key in ("TirePressures", "TireRotation", "TripFuel", "CurrentRoute"):
    params.remove(key)


def frame(page):
  helpers.render(page, 536, 240)


def car(monkeypatch, fingerprint):
  from opendbc.car.structs import car
  from openpilot.selfdrive.ui.ui_state import ui_state
  monkeypatch.setattr(ui_state, "CP", fingerprint and car.CarParams.new_message(carFingerprint=fingerprint))


@pytest.mark.parametrize(("psi", "text"), [
  (None, "drive to update"), (GOOD, "all good"), ([35.4, 31.0, 28.6, 35.2], "rear left 28.6"), ([35.4, None, 35.4, 35.2], "some have no reading")])
def test_button_and_page(params, live, psi, text):
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.tires import CarBigButton, CarLayoutMici
  params.remove("TirePressures")
  if psi:
    save(params, psi, time.time())  # noqa: TID251
  assert CarBigButton().value == text
  frame(CarLayoutMici())


@pytest.fixture
def card(params, live, monkeypatch):
  """The tires card and what it draws: {text: (left, top, color)}."""
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts import tires
  real = tires.draw_text

  def make():
    c, drawn = tires.TiresCard(), {}
    def note(weight, text, size, x, y, color, align=0.0):
      drawn[text] = (x < 268, y < 105, color)
      return real(weight, text, size, x, y, color, align)
    monkeypatch.setattr(tires, "draw_text", note)
    c.render()
    return c, drawn
  return make


def test_numbers_are_at_their_wheel(params, card):
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.tires import COLORS, WHITE
  save(params, [31.0, 32.0, 28.6, 35.2], celsius=[10, 20, -20, 0])  # front right, rear right, rear left, front left
  _, drawn = card()
  assert drawn["31.0"] == (False, True, COLORS["low"]) and drawn["32.0"] == (False, False, COLORS["good"])
  assert drawn["28.6"] == (True, False, COLORS["very_low"]) and drawn["35.2"] == (True, True, COLORS["good"])
  assert drawn["50°F"] == (False, True, WHITE) and drawn["68°F"] == (False, False, WHITE)
  assert drawn["-4°F"] == (True, False, WHITE) and drawn["32°F"] == (True, True, WHITE)
  assert "recommended 35 psi" in drawn


def test_a_side_not_known(params, card, monkeypatch):
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts import tires
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.tires import COLORS, NO_TIRE, CarBigButton
  save(params, [31.0, 34.0, 33.0, 28.6])
  params.put("TireRotation", {"order": ["rear", "front_right", "front_left", "rear"]}, block=True)
  assert CarBigButton().value == "one rear tire 28.6"
  wheels, rounded = [], tires.rl.draw_rectangle_rounded
  monkeypatch.setattr(tires.rl, "draw_rectangle_rounded", lambda r, a, b, color: (wheels.append(color) if r.width == 12 else None, rounded(r, a, b, color)))
  _, drawn = card()
  assert wheels.count(NO_TIRE) == 2 and wheels.count(COLORS["good"]) == 2  # no low wheel on a side nobody knows
  assert "rear, side ?" in drawn and "front right" in drawn and "rear left" not in drawn


@pytest.mark.parametrize("metric", [False, True])
@pytest.mark.parametrize("celsius", [None, [16, 11, 12, 15], [-25, -40, 42, 60]])
@pytest.mark.parametrize("psi", [GOOD, [41.4, 40.8, 28.4, 31.8], [None, 35.0, None, 44.4], [None] * 4])
def test_every_text_is_in_full(params, live, monkeypatch, psi, celsius, metric):
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.tires import CarLayoutMici
  from openpilot.selfdrive.ui.ui_state import ui_state
  monkeypatch.setattr(ui_state, "is_metric", metric)
  save(params, psi, time.time() - 3000, celsius)  # noqa: TID251
  params.put("TripFuel", {"a": {"counts": 15959, "m": 40877, "start": 47.5, "end": 39.5, "t": 5.0}}, block=True)
  live |= {"coolant_c": 118, "oil_c": -30, "trans_c": 121, "outside_c": -40, "rpm": 6500.0, "fuel": 100}
  page = CarLayoutMici()
  frame(page)
  drawn = Drawn(monkeypatch)
  degree = "°C" if metric else "°F"
  assert drawn.wrong(page._tires.render, [f"{p:.1f}" for p in psi if p], SCREEN) == []
  assert drawn.wrong(page._fuel.render, ["100%", "15.3 gal", "last drive 24 mpg"], box(page._fuel)) == []
  assert drawn.wrong(page._live.render, ["118°C" if metric else "244°F", "-40" + degree, "6500", "D5"], box(page._live)) == []


def box(widget):
  r = widget.rect
  return r.x, r.y, r.x + r.width, r.y + r.height


def test_page_follows_new_readings(params, live):
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.tires import CarLayoutMici
  save(params, GOOD)
  page = CarLayoutMici()
  save(params, [35.4, 34.8, 35.4, 25.0])
  page.show_event()
  frame(page)
  assert page._tires._view["wheels"]["front_left"]["psi"] == 25.0


def test_values_that_are_missing_are_dashes(params, live, monkeypatch):
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.tires import CarLayoutMici
  from openpilot.selfdrive.ui.ui_state import ui_state
  drawn = Drawn(monkeypatch)

  def page():
    p = CarLayoutMici()
    frame(p)
    return said(drawn, p._fuel.render), said(drawn, p._live.render)
  live |= dict.fromkeys(("coolant_c", "oil_c", "trans_c", "outside_c", "gear", "fuel")) | {"rpm": 0.0}
  assert page() == ("fuel–drivetoupdate", "livecoolant–engineoil–transmission–outside–gear–rpmoff")
  live.clear()
  live["on"] = False
  assert page()[1] == "livecoolant–engineoil–transmission–outside–gear–rpm–"  # just opened
  monkeypatch.setattr(ui_state, "started", False)
  assert page()[1] == "livestartthecartoseelivevalues"
  params.put("TripFuel", {"a": {"counts": 15959, "m": 40877, "start": 47.5, "end": 39.5, "t": 5.0}}, block=True)
  assert page()[0] == "fuel40%6.1gallastdrive24mpg"
  params.put("CurrentRoute", "a", block=True)
  assert "lastdrive" in page()[0]
  monkeypatch.setattr(ui_state, "started", True)
  assert "thisdrive" in page()[0]


@pytest.fixture
def finger(params, live):
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.tires import CarLayoutMici
  save(params, GOOD)
  page = CarLayoutMici()
  frame(page)
  return Finger(page._tires, lambda: frame(page))


def test_hold_and_tap_swaps_in_the_one_order_there_is(params, finger, monkeypatch):
  from openpilot.sunnypilot.selfdrive.car import tire_pressure
  drawn = Drawn(monkeypatch)
  finger.tap(2)
  assert said(drawn, finger.card.render).endswith("holdatiretoswapit") and params.get("TireRotation") is None
  finger.hold(2)
  assert said(drawn, finger.card.render).endswith("tapthetiretoswapwith")
  finger.tap(1)  # rear left and front right
  assert said(drawn, finger.card.render).endswith("swapped")
  saved = params.get("TireRotation")
  assert saved == tire_pressure.swap(None, "rear_left", "front_right") and params.get("VehicleTireOrder") is None
  assert finger.card._view == tire_pressure.view(params.get("TirePressures"), saved)
  assert finger.card._view["tire"] == {"rear_left": 1, "rear_right": 2, "front_right": 3, "front_left": 4}


@pytest.mark.parametrize("cancel", ["same tire", "sideways", "wait"])
def test_a_held_tire_is_let_go(params, finger, cancel):
  finger.hold(2)
  assert finger.card._held == 2
  if cancel == "same tire":
    finger.tap(2)
  elif cancel == "sideways":
    finger.swipe(1, -150, 0)
  else:
    finger.card._hint_end = 0
    finger.draw()
  assert finger.card._held is None
  finger.tap(3)
  assert params.get("TireRotation") is None


@pytest.mark.parametrize(("fingerprint", "shown"), [("MAZDA_CX5_2022", True), ("MAZDA_CX9_2021", False), (None, False)])
def test_one_vehicle_button_ours_on_the_car_that_is_read(params, live, monkeypatch, fingerprint, shown):
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.settings import SettingsLayoutSP
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.tires import CarBigButton
  from openpilot.selfdrive.ui.ui_state import ui_state
  car(monkeypatch, fingerprint)
  monkeypatch.setattr(ui_state, "vehicle_info", ["a row"])
  buttons = [b for b in SettingsLayoutSP()._scroller.items if getattr(b, "text", "") == "vehicle" and b.is_visible]
  assert [type(b) is CarBigButton for b in buttons] == [shown]


@pytest.mark.parametrize(("age", "text"), [(None, ""), (-50, ""), (20, "now"), (300, "5 min ago"), (7200, "2 h ago"), (200000, "2 d ago")])
def test_age(gui, age, text):
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.tires import age_text
  assert age_text(None if age is None else time.time() - age) == text  # noqa: TID251
