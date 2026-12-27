import itertools
import math
from typing import NamedTuple

import numpy as np
import raylib_nb as rl
from openpilot.cereal import log, custom
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.polygon import draw_polygon
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

PlanSource = log.LongitudinalPlan.LongitudinalPlanSource
PlanSourceSP = custom.LongitudinalPlanSP.LongitudinalPlanSource

ACCEL_ON = -0.5  # m/s^2, openpilot braking harder than this ...
ON_TIME = 1.0  # s ... for this long shows the banner
OFF_TIME = 2.5  # s without it hides it
HOLD_TIME = 2.0  # s a shown reason stays before another one replaces it
V_MIN = 2.0  # m/s, not while stopped or creeping
FONT_SIZE = 32
FONT_SIZE_BOTH_MIN = 26  # below this the source is left out instead
LEFT_MARGIN = 84  # px, clear of the driver monitoring icon
RIGHT_MARGIN = 8  # px
PILL_HEIGHT = 44  # px
PILL_PAD = 14  # px inside each end
PILL_GAP = 8  # px between the icon, the source and the detail
ICON_SIZE = 32  # px
MODEL_ICON_WIDTH = 77  # px of the top right corner the big model's icon takes, with a gap
MODEL_ICON_GAP = 6  # px under it
LEAD_TTC = 8.  # s, a slower radar lead closer than this in time is the reason
MODEL_SLOW_V = 4.  # m/s, model speed 4 s out below this: a stop or a turn ahead
TURN_V_MAX = 15.  # m/s, a blinker below this speed is a turn
SMALL_ALERT_HEIGHT = 0.583  # of the screen height, as alert_renderer draws a small alert

SP_REASONS = {PlanSourceSP.sccVision: 'curve', PlanSourceSP.sccMap: 'map', PlanSourceSP.speedLimitAssist: 'limit'}


def slow_reason(plan_source: int, sp_source: int, lead_present: bool, d_rel: float, v_lead: float, v_ego: float,
                blinker: bool = False, model_v4: float = 1e3, model_v_end: float = 1e3) -> str:
  """Which planner candidate is braking: the MPC on a lead, the model, or a cruise target (SCC-V, SCC-M, SLA, set speed)."""
  if plan_source in (PlanSource.lead0, PlanSource.lead1, PlanSource.lead2):
    return 'lead'
  if plan_source == PlanSource.e2e:
    # the model slows for a close, slower radar lead too, or one it closes on within 8 s
    if lead_present and v_lead < v_ego + 1. and (d_rel < max(40., 3. * v_ego) or d_rel < LEAD_TTC * (v_ego - v_lead)):
      return 'model_lead'
    # a blinker at town speed; above it more likely a lane change
    if blinker and v_ego < TURN_V_MAX:
      return 'turn'
    # a plan down to a crawl within 4 s, or to a stop: stop sign, light, corner
    if model_v_end < 1. or model_v4 < MODEL_SLOW_V:
      return 'stop'
    return 'model'
  return SP_REASONS.get(sp_source, 'cruise')


class SlowReasonFilter:
  """Debounces the braking reason for display: None while the banner is hidden."""
  def __init__(self):
    self.reason: str | None = None
    self._on_since: float | None = None
    self._last_braking = 0.
    self._shown_at = 0.

  def update(self, now: float, active: bool, braking: bool, reason: str) -> str | None:
    braking = active and braking
    if not braking:
      self._on_since = None
    elif self._on_since is None:
      self._on_since = now

    on_since = self._on_since
    if self.reason is None:
      if on_since is not None and now - on_since >= ON_TIME:
        self.reason, self._shown_at, self._last_braking = reason, now, now
    elif not active or now - self._last_braking >= OFF_TIME:
      self.reason = None
    elif braking:
      self._last_braking = now
      if reason != self.reason and now - self._shown_at >= HOLD_TIME:
        self.reason, self._shown_at = reason, now
    return self.reason


class Label(NamedTuple):
  icon: str
  source: str  # the system that brakes: Lead = radar MPC, Model = e2e, SCC-V, SCC-M, SLA
  detail: str = ''  # what for; a limit's number goes in the sign instead


class SlowBanner(Widget):
  """Display only: a pill that says why openpilot is slowing the car."""
  def __init__(self):
    super().__init__()
    self._filter = SlowReasonFilter()
    self._alpha_filter = FirstOrderFilter(0.0, 0.05, 1 / gui_app.target_fps)
    self._font = gui_app.font(FontWeight.BOLD)
    self._font_source = gui_app.font(FontWeight.MEDIUM)
    self._txt_car = gui_app.texture('icons_mici/longitudinal/car.png', 36, 28)
    self._txt_dial = gui_app.texture('icons_mici/longitudinal/speed_dial.png', 34, 29)
    self._should_draw = False
    self._label: Label | None = None
    self._turn_right = False
    self._top_shown = 0.
    self._alert_bottom = 0.
    self._model_icon_bottom = 0.

  def set_should_draw(self, should_draw: bool):
    self._should_draw = should_draw

  def set_alert_bottom(self, alert_bottom: float):
    self._alert_bottom = alert_bottom

  def set_model_icon_bottom(self, model_icon_bottom: float):
    """px from the top of the view, 0 while the big model's icon isn't shown."""
    self._model_icon_bottom = model_icon_bottom

  @staticmethod
  def _box_x(rect: rl.Rectangle, width: float) -> float:
    """Centered on the screen, pushed right only as far as the driver monitoring icon needs."""
    return max(rect.x + LEFT_MARGIN, rect.x + (rect.width - width) / 2)

  @staticmethod
  def _top(alert_size: int, rect: rl.Rectangle, alert_bottom: float = 0.) -> float | None:
    """Banner top edge: just under a small alert's text (or its 140 px band before it is drawn); hidden under bigger ones."""
    if alert_size == log.SelfdriveState.AlertSize.none:
      return rect.y + 12
    if alert_size == log.SelfdriveState.AlertSize.small:
      if alert_bottom > rect.y:
        return min(alert_bottom + 6, rect.y + round(rect.height * SMALL_ALERT_HEIGHT) + 4)
      return rect.y + round(rect.height * SMALL_ALERT_HEIGHT) + 4
    return None

  @staticmethod
  def _label_for(reason: str, lead_present: bool, d_rel: float, speed_limit: float, metric: bool) -> Label:
    if reason in ('lead', 'model_lead'):
      source, lost = ('Lead', '') if reason == 'lead' else ('Model', 'car')
      if not lead_present or not math.isfinite(d_rel) or d_rel <= 0:
        return Label('car', source, lost)
      return Label('car', source, f'{round(d_rel)} m' if metric else f'{round(d_rel * CV.METER_TO_FOOT / 10) * 10} ft')
    if reason == 'limit':
      limit = speed_limit * (CV.MS_TO_KPH if metric else CV.MS_TO_MPH)
      return Label('limit', 'SLA', str(round(limit))) if 1 < limit < 200 else Label('dial', 'SLA')  # the cap unset (255 m/s) names no number
    return {'model': Label('', 'Model'), 'stop': Label('stop', 'Model', 'stop/turn'), 'turn': Label('turn', 'Model', 'turning'),
            'curve': Label('curve', 'SCC-V', 'curve'), 'map': Label('curve', 'SCC-M', 'map curve'), 'cruise': Label('dial', 'Set speed')}[reason]

  @staticmethod
  def _steady(detail: str) -> str:
    """The text a detail's width is measured on, so the pill keeps its size while a distance counts down."""
    number, _, unit = detail.partition(' ')
    return f'{"0" * max(3, len(number))} {unit}' if number.isdigit() else detail

  def _update_state(self) -> None:
    sm = ui_state.sm
    if not ui_state.received_since_started('carControl'):
      self._filter = SlowReasonFilter()
      self._alpha_filter.x = 0.0
      self._label = None
      return
    cc, cs, lead = sm['carControl'], sm['carState'], sm['radarState'].leadOne
    active = cc.longActive and not cs.gasPressed and cs.vEgo > V_MIN
    v_plan = sm['modelV2'].velocity.x
    reason = slow_reason(sm['longitudinalPlan'].longitudinalPlanSource.raw, sm['longitudinalPlanSP'].longitudinalPlanSource.raw,
                         lead.present, lead.dRel, lead.vLead, cs.vEgo, cs.leftBlinker or cs.rightBlinker,
                         v_plan[min(len(v_plan) - 1, 20)] if len(v_plan) else 1e3, v_plan[-1] if len(v_plan) else 1e3)
    if cs.leftBlinker != cs.rightBlinker:
      self._turn_right = cs.rightBlinker
    if self._filter.update(rl.get_time(), active, cc.actuators.accel < ACCEL_ON, reason) is not None:
      # the MPC's second lead is radard's leadTwo
      shown = sm['radarState'].leadTwo if sm['longitudinalPlan'].longitudinalPlanSource == PlanSource.lead1 else lead
      # SLA names the cap it holds (limit + offset), as its alert does: the resolver's raw limit read "SLA 25" holding 30
      self._label = self._label_for(self._filter.reason, shown.present, shown.dRel,
                                    sm['longitudinalPlanSP'].speedLimit.assist.vTarget, ui_state.is_metric)

  def _segments(self, label: Label, rect: rl.Rectangle) -> tuple[list[tuple[rl.Font, str, float, int]], int, float]:
    """The texts as (font, text, width, grey), their font size and the pill's width. Both texts
    show if they fit centered; if not the detail stays alone, and shrinks to the room there is."""
    detail = '' if label.icon == 'limit' else label.detail
    both = [(self._font_source, label.source, label.source, 200)] if detail else [(self._font, label.source, label.source, 255)]
    if detail:
      both.append((self._font, detail, self._steady(detail), 255))
    icon_w = ICON_SIZE + 4 if label.icon else -PILL_GAP
    centered, room = rect.width - 2 * LEFT_MARGIN, rect.width - LEFT_MARGIN - RIGHT_MARGIN
    for texts, size, max_width in [(both, size, centered) for size in range(FONT_SIZE, FONT_SIZE_BOTH_MIN - 1, -1)] + \
                                  [(both[-1:], size, room) for size in range(FONT_SIZE, 15, -1)]:
      segments = [(font, text, max(measure_text_cached(font, t, size).x for t in (text, steady)), grey) for font, text, steady, grey in texts]
      width = 2 * PILL_PAD + icon_w + sum(PILL_GAP + w for _, _, w, _ in segments)
      if width <= max_width:
        break
    return segments, size, width

  def _render(self, rect: rl.Rectangle) -> None:
    top = self._top(ui_state.sm['selfdriveState'].alertSize, rect, self._alert_bottom)
    if top is not None:
      self._top_shown = top
    alpha = self._alpha_filter.update(self._should_draw and self._filter.reason is not None and top is not None)
    if alpha < 1e-2 or self._label is None:
      return

    segments, size, width = self._segments(self._label, rect)
    box = rl.Rectangle(self._box_x(rect, width), self._top_shown, width, PILL_HEIGHT)
    # beside the navigation panel the view is too narrow for both: go under the model icon
    if self._model_icon_bottom and box.x + width > rect.x + rect.width - MODEL_ICON_WIDTH:
      box.y = max(box.y, rect.y + self._model_icon_bottom + MODEL_ICON_GAP)
    rl.draw_rectangle_rounded(box, 1.0, 16, rl.Color(0, 0, 0, int(255 * 0.8 * alpha)))
    rl.draw_rectangle_rounded_lines_ex(box, 1.0, 16, 2, rl.Color(255, 255, 255, int(255 * 0.3 * alpha)))

    x, center_y = box.x + PILL_PAD, box.y + PILL_HEIGHT / 2
    if self._label.icon:
      self._draw_icon(self._label, x + (ICON_SIZE + 4) / 2, center_y, alpha)
      x += ICON_SIZE + 4 + PILL_GAP
    for font, text, w, grey in segments:
      sz = measure_text_cached(font, text, size)
      # right-aligned in its room, so a distance's unit stays put
      rl.draw_text_ex(font, text, rl.Vector2(round(x + w - sz.x), round(center_y - sz.y / 2)), size, 0, rl.Color(grey, grey, grey, int(255 * alpha)))
      x += w + PILL_GAP

  def _draw_icon(self, label: Label, x: float, y: float, alpha: float) -> None:
    white, black = rl.Color(255, 255, 255, int(255 * alpha)), rl.Color(0, 0, 0, int(255 * alpha))
    if label.icon in ('car', 'dial'):
      txt = self._txt_car if label.icon == 'car' else self._txt_dial
      rl.draw_texture_ex(txt, rl.Vector2(round(x - txt.width / 2), round(y - txt.height / 2)), 0.0, 1.0, white)
    elif label.icon == 'limit':
      rl.draw_rectangle_rounded(rl.Rectangle(x - 18, y - 17, 36, 34), 0.25, 8, white)
      size = 26 if len(label.detail) < 3 else 20
      sz = measure_text_cached(self._font, label.detail, size)
      rl.draw_text_ex(self._font, label.detail, rl.Vector2(round(x - sz.x / 2), round(y - sz.y / 2)), size, 0, black)
    elif label.icon == 'stop':
      a = np.radians(np.arange(22.5, 360, 45))
      octagon = np.column_stack((np.cos(a), np.sin(a))).astype(np.float32)
      for radius, color in ((16, white), (13, black), (11, white)):
        draw_polygon(self._rect, octagon * radius + np.array([x, y], dtype=np.float32), color)
    else:
      if label.icon == 'turn':  # up, then to the signaled side
        points, head = [(-8, 13), (-8, 0), (-6, -5), (-1, -7), (10, -7)], [(4, -14), (11, -7), (4, 0)]
      else:  # a winding road, for a bend either way
        points, head = [(-6, 14), (-6, 9), (-4, 5), (4, 1), (6, -3), (6, -12)], [(-1, -7), (6, -14), (13, -7)]
      flip = -1 if label.icon == 'turn' and not self._turn_right else 1
      for line in (points, head):
        line = [rl.Vector2(x + flip * px, y + py) for px, py in line]
        for a, b in itertools.pairwise(line):
          rl.draw_line_ex(a, b, 4, white)
        for point in line:
          rl.draw_circle_v(point, 2, white)
