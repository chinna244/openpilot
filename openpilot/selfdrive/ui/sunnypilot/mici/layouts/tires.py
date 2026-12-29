"""
Vehicle page of the Mazda CX-5 2022, side by side: the tires around the car (pressure green, orange or red, temperature), the
fuel, and what the car measures right now. card saves the tires (tpms_read.py) and the fuel (trip_fuel.py) while driving; the
live values are the phone app's (settings_web/vehicle_live.py), read off the CAN bus only while this page shows. Holding a tire
and tapping another swaps the two in the order that the phone app and tire_rotation.py use too.
"""
import time
from types import SimpleNamespace

import raylib_nb as rl

from openpilot.selfdrive.ui.mici.layouts.settings.settings import SettingsBigButton
from openpilot.selfdrive.ui.sunnypilot.mici.layouts.vehicle import TIRES
from openpilot.selfdrive.ui.sunnypilot.vehicle_page import TireCard
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.car import tire_pressure, trip_fuel
from openpilot.system.settings_web.fuel_log import TANK_GAL
from openpilot.system.settings_web.vehicle_live import VehicleLive
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.scroller import ITEM_SPACING, NavScroller

SP_ASSETS = "../../sunnypilot/selfdrive/assets"
COLORS = {"good": rl.Color(48, 209, 88, 255), "low": rl.Color(255, 159, 10, 255), "very_low": rl.Color(255, 69, 58, 255)}
WHITE = rl.Color(255, 255, 255, 235)
GREY = rl.Color(0xAA, 0xAA, 0xAA, 255)
NO_TIRE = rl.Color(70, 70, 74, 255)
CARD_BG = rl.Color(255, 255, 255, 30)
HELD_BG = rl.Color(255, 255, 255, 46)
CARD_W, SCREEN_H = 536 - 2 * ITEM_SPACING, 240
CAR_W, CAR_H, CAR_TOP = 84, 185, 14
BOX_W, BOX_H, BOX_TOPS = 200, 92, (12, 110)
PANEL_H = 200
NAME_FONT, PSI_FONT, TEMP_FONT, FOOT_FONT = 24, 52, 22, 22
CORNERS = ("front_left", "front_right", "rear_left", "rear_right")  # TireCard's
REFRESH_S = 1.0

LIVE = VehicleLive()  # one for good: each holds a reader slot of the CAN queue


def tires() -> dict:
  return tire_pressure.view(ui_state.params.get(tire_pressure.PARAM), ui_state.params.get(tire_pressure.ROTATION_PARAM))


def supported() -> bool:
  return ui_state.CP is not None and ui_state.CP.carFingerprint == "MAZDA_CX5_2022"


def wheel_name(wheel: str, unsure) -> str:
  return tr(f"{wheel.partition('_')[0]}, side ?" if wheel in unsure else wheel.replace("_", " "))


def age_text(t: float | None) -> str:
  s = time.time() - t if t is not None else -1.0  # noqa: TID251 - wall clock (when card read them)
  if s < 0:
    return ""
  if s < 90:
    return tr("now")
  if s < 3600:
    return tr("{} min ago").format(round(s / 60))
  return tr("{} h ago").format(round(s / 3600)) if s < 86400 else tr("{} d ago").format(round(s / 86400))


def summary(view: dict) -> str:
  read = {w: x["psi"] for w, x in view["wheels"].items() if x["psi"] is not None}
  if not read:
    return tr("drive to update")
  worst = min(read, key=read.__getitem__)
  if tire_pressure.level(read[worst]) != "good":
    return f"{tr(tire_pressure.name(worst, view["unsure"]))} {read[worst]:.1f}"
  return tr("all good") if len(read) == len(view["wheels"]) else tr("some have no reading")


def celsius_text(c: float | None) -> str:
  return "–" if c is None else f"{round(c)}°C" if ui_state.is_metric else f"{round(c * 9 / 5 + 32)}°F"


def draw_text(weight: FontWeight, text: str, size: int, x: float, y: float, color: rl.Color, align: float = 0.0) -> float:
  """align: 0 = x is the left edge, 0.5 = the middle, 1 = the right edge. Returns the width."""
  font = gui_app.font(weight)
  width = measure_text_cached(font, text, size).x
  rl.draw_text_ex(font, text, rl.Vector2(x - width * align, y), size, 0, color)
  return width


class CarBigButton(SettingsBigButton):
  def __init__(self):
    super().__init__(tr("vehicle"), summary(tires()))
    self._last = 0.0
    self.set_visible(supported)

  def _update_state(self):
    super()._update_state()
    if rl.get_time() - self._last > REFRESH_S:
      self._last = rl.get_time()
      text = summary(tires())
      if text != self.value:
        self.set_value(text)


class TiresCard(TireCard):
  """Our tires with upstream's hold-and-tap (TireCard), which only sees a page that never changes and calls _swap."""

  def __init__(self):
    super().__init__(SimpleNamespace(version=-1, swap=self._swap), TIRES)
    self.set_rect(rl.Rectangle(0, 0, CARD_W, SCREEN_H))
    self._car = gui_app.texture(f"{SP_ASSETS}/icons_mici/cx5_top.png", CAR_W, CAR_H)
    self.refresh()

  def refresh(self) -> None:
    self._view = tires()
    self._last = rl.get_time()

  def _swap(self, a: int, b: int) -> None:
    rotation = tire_pressure.swap(ui_state.params.get(tire_pressure.ROTATION_PARAM), CORNERS[a], CORNERS[b])
    ui_state.params.put(tire_pressure.ROTATION_PARAM, rotation, block=True)
    self.refresh()

  def _update_state(self):
    super()._update_state()
    if rl.get_time() - self._last > REFRESH_S:
      self.refresh()

  def _foot(self) -> str:
    if self._hint:
      return self._hint
    if all(w["psi"] is None for w in self._view["wheels"].values()):
      return tr("drive to update")
    age = age_text(self._view["t"])
    return tr("recommended {} psi").format(tire_pressure.RECOMMENDED_PSI) + (f", {tr('read')} {age}" if age else "")

  def _render(self, r: rl.Rectangle):
    car_x, car_y = r.x + (r.width - CAR_W) / 2, r.y + CAR_TOP
    for wheel, w in self._view["wheels"].items():
      front, left = wheel.startswith("front"), wheel.endswith("left")
      color = COLORS.get(w["level"], NO_TIRE)
      # the tire sticks out from under the car
      tire = rl.Rectangle(car_x + (4 if left else CAR_W - 16), car_y + (32 if front else CAR_H - 59), 12, 28)
      rl.draw_rectangle_rounded(tire, 0.5, 6, NO_TIRE if wheel in self._view["unsure"] else color)  # not a side nobody knows

      box = rl.Rectangle(r.x if left else r.x + r.width - BOX_W, r.y + BOX_TOPS[not front], BOX_W, BOX_H)
      held = self._held is not None and CORNERS[self._held] == wheel
      low = w["level"] in ("low", "very_low")
      if held or low:
        rl.draw_rectangle_rounded(box, 0.3, 10, HELD_BG if held else rl.Color(color.r, color.g, color.b, 50))
        rl.draw_rectangle_rounded_lines_ex(box, 0.3, 10, 3, WHITE if held else color)
      x, align, inward = (box.x + 10, 0, 1) if left else (box.x + box.width - 10, 1, -1)
      draw_text(FontWeight.ROMAN, wheel_name(wheel, self._view["unsure"]), NAME_FONT, x, box.y + 7, GREY, align)
      none = w["psi"] is None
      width = draw_text(FontWeight.BOLD, "–" if none else f"{w['psi']:.1f}", PSI_FONT, x, box.y + 30, GREY if none else color, align)
      if w["celsius"] is not None:
        draw_text(FontWeight.MEDIUM, celsius_text(w["celsius"]), TEMP_FONT, x + inward * (width + 7), box.y + 56, WHITE, align)
    rl.draw_texture_ex(self._car, rl.Vector2(car_x, car_y), 0.0, 1.0, rl.WHITE)
    draw_text(FontWeight.ROMAN, self._foot(), FOOT_FONT, r.x + r.width / 2, r.y + 209, WHITE if self._hint else GREY, 0.5)


class Panel(Widget):
  """A rounded card with its section's name."""

  def __init__(self, title: str, width: int):
    super().__init__()
    self.set_rect(rl.Rectangle(0, 0, width, PANEL_H))
    self._title = title

  def _render(self, r: rl.Rectangle):
    rl.draw_rectangle_rounded(r, 0.2, 10, CARD_BG)
    draw_text(FontWeight.MEDIUM, self._title, 26, r.x + 24, r.y + 12, GREY)


class FuelCard(Panel):
  def __init__(self):
    super().__init__(tr("fuel"), 270)
    self.level: float | None = None
    self.drive = ""

  def update(self, live: dict) -> None:
    saved = ui_state.params.get(trip_fuel.PARAM)
    last = trip_fuel.last(saved)
    self.level = live["fuel"] if live.get("fuel") is not None else last and last["end"]
    self.drive = ""
    if last and last["mpg"] is not None:
      now = ui_state.started and next(reversed(saved)) == ui_state.params.get("CurrentRoute")
      self.drive = f"{tr('this drive') if now else tr('last drive')} {last['mpg']} mpg"

  def _render(self, r: rl.Rectangle):
    super()._render(r)
    x, width = r.x + 24, r.width - 48
    if self.level is None:
      draw_text(FontWeight.BOLD, "–", 60, x, r.y + 44, GREY)
      draw_text(FontWeight.ROMAN, tr("drive to update"), 24, x, r.y + 152, GREY)
      return
    draw_text(FontWeight.BOLD, f"{self.level}%", 60, x, r.y + 40, WHITE)
    draw_text(FontWeight.MEDIUM, f"{self.level / 100 * TANK_GAL:.1f} gal", 26, x + width, r.y + 12, GREY, 1)
    rl.draw_rectangle_rounded(rl.Rectangle(x, r.y + 116, width, 14), 1.0, 8, NO_TIRE)
    if self.level > 0:
      rl.draw_rectangle_rounded(rl.Rectangle(x, r.y + 116, max(14, width * self.level / 100), 14), 1.0, 8, WHITE)
    draw_text(FontWeight.ROMAN, self.drive, 24, x, r.y + 148, GREY)


class LiveCard(Panel):
  COLUMNS = 3

  def __init__(self):
    super().__init__(tr("live"), CARD_W)
    self.on = False
    self.values: list[tuple[str, str]] = []

  def update(self, live: dict) -> None:
    self.on = live["on"] or ui_state.started  # just opened: the first values are on their way
    rpm = live.get("rpm")
    self.values = [(tr("coolant"), celsius_text(live.get("coolant_c"))), (tr("engine oil"), celsius_text(live.get("oil_c"))),
                   (tr("transmission"), celsius_text(live.get("trans_c"))), (tr("outside"), celsius_text(live.get("outside_c"))),
                   (tr("gear"), live.get("gear") or "–"), (tr("rpm"), "–" if rpm is None else f"{rpm:.0f}" if rpm else tr("off"))]

  def _render(self, r: rl.Rectangle):
    super()._render(r)
    if not self.on:
      draw_text(FontWeight.ROMAN, tr("start the car to see live values"), 28, r.x + r.width / 2, r.y + 92, GREY, 0.5)
      return
    for n, (name, value) in enumerate(self.values):
      x, y = r.x + 24 + n % self.COLUMNS * 158, r.y + 44 + n // self.COLUMNS * 76
      draw_text(FontWeight.ROMAN, name, 22, x, y, GREY)
      draw_text(FontWeight.BOLD, value, 42, x, y + 22, GREY if value == "–" else WHITE)


class CarLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._tires, self._fuel, self._live = TiresCard(), FuelCard(), LiveCard()
    self._scroller.add_widgets([self._tires, self._fuel, self._live])
    self._last = -REFRESH_S

  def show_event(self):
    super().show_event()
    self._last = -REFRESH_S  # not the numbers of the last visit
    self._tires.refresh()

  def _update_state(self):
    super()._update_state()
    if rl.get_time() - self._last > REFRESH_S / 2:
      self._last = rl.get_time()
      live = LIVE.read(wait=False)
      self._fuel.update(live)
      self._live.update(live)
