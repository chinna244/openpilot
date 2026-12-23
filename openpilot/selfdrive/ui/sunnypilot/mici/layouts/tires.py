"""
Tires (Mazda CX-5 2022): the four pressures around the car, green, orange or red. card saves them while driving
(sunnypilot/selfdrive/car/tpms_read.py); the page only shows the last ones.
"""
import time

import raylib_nb as rl

from openpilot.selfdrive.ui.mici.layouts.settings.settings import SettingsBigButton
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.car import tire_pressure
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets.nav_widget import NavWidget

SP_ASSETS = "../../sunnypilot/selfdrive/assets"
COLORS = {"good": rl.Color(48, 209, 88, 255), "low": rl.Color(255, 159, 10, 255), "very_low": rl.Color(255, 69, 58, 255)}
GREY = rl.Color(0xAA, 0xAA, 0xAA, 255)
NO_TIRE = rl.Color(70, 70, 74, 255)
CAR_W, CAR_H = 84, 185
BOX_W, BOX_H = 170, 100
MARGIN = 14
NAME_FONT, PSI_FONT, FOOT_FONT = 26, 60, 22
REFRESH_S = 1.0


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


class TiresBigButton(SettingsBigButton):
  def __init__(self):
    super().__init__(tr("tires"), summary(tires()))
    self._last = 0.0
    self.set_visible(supported)

  def _update_state(self):
    super()._update_state()
    if rl.get_time() - self._last > REFRESH_S:
      self._last = rl.get_time()
      text = summary(tires())
      if text != self.value:
        self.set_value(text)


class TiresLayoutMici(NavWidget):
  def __init__(self):
    super().__init__()
    self._car = gui_app.texture(f"{SP_ASSETS}/icons_mici/cx5_top.png", CAR_W, CAR_H)
    self._bold, self._roman = gui_app.font(FontWeight.BOLD), gui_app.font(FontWeight.ROMAN)
    self._view = tires()
    self._last = 0.0

  def show_event(self):
    super().show_event()
    self._last = -REFRESH_S  # not the numbers of the last visit

  def _update_state(self):
    super()._update_state()
    if rl.get_time() - self._last > REFRESH_S:
      self._last = rl.get_time()
      self._view = tires()

  def _text(self, font, text: str, size: int, x: float, y: float, color: rl.Color, align: float):
    """align: 0 = x is the left edge, 0.5 = the middle, 1 = the right edge."""
    rl.draw_text_ex(font, text, rl.Vector2(x - measure_text_cached(font, text, size).x * align, y), size, 0, color)

  def _render(self, _):
    r = self._rect
    car_x, car_y = r.x + (r.width - CAR_W) / 2, r.y + 20
    for wheel, w in self._view["wheels"].items():
      front, left = wheel.startswith("front"), wheel.endswith("left")
      color = COLORS.get(w["level"], NO_TIRE)
      # the tire sticks out from under the car
      tire = rl.Rectangle(car_x + (4 if left else CAR_W - 16), car_y + (32 if front else CAR_H - 59), 12, 28)
      rl.draw_rectangle_rounded(tire, 0.5, 6, NO_TIRE if wheel in self._view["unsure"] else color)  # not a side nobody knows

      box = rl.Rectangle(r.x + MARGIN if left else r.x + r.width - MARGIN - BOX_W, r.y + (12 if front else r.height - 12 - BOX_H), BOX_W, BOX_H)
      if w["level"] in ("low", "very_low"):
        rl.draw_rectangle_rounded(box, 0.3, 10, rl.Color(color.r, color.g, color.b, 50))
        rl.draw_rectangle_rounded_lines_ex(box, 0.3, 10, 3, color)
      x, align = (box.x + 14, 0) if left else (box.x + box.width - 14, 1)
      self._text(self._roman, wheel_name(wheel, self._view["unsure"]), NAME_FONT, x, box.y + 8, GREY, align)
      self._text(self._bold, "–" if w["psi"] is None else f"{w['psi']:.1f}", PSI_FONT, x, box.y + 34, GREY if w["psi"] is None else color, align)
    rl.draw_texture_ex(self._car, rl.Vector2(car_x, car_y), 0.0, 1.0, rl.WHITE)

    none = all(w["psi"] is None for w in self._view["wheels"].values())
    age = age_text(self._view["t"])
    foot = tr("drive to update") if none else f"psi, {age}" if age else "psi"
    self._text(self._roman, foot, FOOT_FONT, r.x + r.width / 2, r.y + r.height - 28, GREY, 0.5)
