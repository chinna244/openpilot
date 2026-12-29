"""Vision Force Stop: StarPilot's ForceStopRuntime (starpilot/longitudinal/force_stop_runtime.py, Dom 1d30dc3), sign path only.

A camera STOP sign confirmed by the reader feeds StarPilot's ForceStop policy unchanged: it acts below 40 mph when the
model's own plan ends within 50 m, with no curve, turn or slower lead, caps the speed toward the sign's camera range (box
height, 2a854471f) and holds the stop until the gas or RES; stopped behind a car at a sign, it stops again at the line once
that car leaves. StarPilot's red-light path (StopLightDetector), the dashboard TSR sign and the distance offset are not
part of this port.
"""

from openpilot.common.params import Params
from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.curve import frozen_raw_curve
from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.force_stop import (CARD_BEFORE_M, CARD_MIN_V, CARD_PAST_M, LINE_MAX_AGE_NS,
                                                                                     SIGN_MODEL_AGREE_M, ForceStop, StopFrame, StopPlan,
                                                                                     vehicle_tune)
from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.lead_tracking import LeadDetector
from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.model_geometry import normalized_origin, road_curvature, _finite
from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.stop_confirm import (CONTROL_STOP_MAX_AGE_NS, StopConfirmation,
                                                                                         read_stop_evidence, stop_distance)
from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.stop_resume import StopResume

KEY = 'VisionForceStop'
MODEL_SLOWING_RATIO = .8  # the model slowing: its path ends this far short of the speed held over 10 s
SOURCE_AGE_NS = 150_000_000
SERVICES = ('modelV2', 'carState', 'carControl', 'controlsState', 'selfdriveState', 'radarState')
CARD_SERVICE = 'customReserved12'  # the turn map's message carries the card stop sign; not in SERVICES (1 Hz GPS must not reset VFS)
CARD_MIN_M, CARD_MAX_M = 5.0, 80.0
LINE_SERVICE = 'customReserved13'  # stop_lined, optional like the card
CARD_MAX_AGE_NS = 1_600_000_000


def card_stop_m(sm, now_ns: int, v_ego: float, last: tuple[float, int] | None = None) -> tuple[float | None, tuple[float, int] | None]:
  """(the card stop-sign node distance at now when 5-80 m, the kept (distance, fix ns)). A fix the card matched confidently
  (cardMatched) replaces the kept value (-1: no stop ahead); an unconfident fix keeps it, so one poor fix does not drop it.
  The kept value counts for CARD_MAX_AGE_NS after its fix, dead-reckoned with v_ego."""
  try:
    if sm.logMonoTime[CARD_SERVICE] > 0:
      m = sm[CARD_SERVICE]
      if m.cardMatched:
        d, fix_ns = float(m.cardStopDistance), int(m.fixMonoTime)
        last = (d, fix_ns) if d >= 0. else None
  except (AttributeError, KeyError, TypeError, ValueError):
    pass
  if last is None:
    return None, None
  age = now_ns - last[1]
  if not 0 <= age <= CARD_MAX_AGE_NS:
    return None, last
  d = last[0] - max(0., v_ego) * age / 1e9
  return (d if CARD_MIN_M <= d <= CARD_MAX_M else None), last


def stop_line_m(sm, now_ns: int, v_ego: float) -> float | None:
  """the painted line's distance ahead of the camera now, None without a fresh one"""
  try:
    if sm.logMonoTime[LINE_SERVICE] > 0 and sm.valid[LINE_SERVICE]:
      m = sm[LINE_SERVICE]
      age = now_ns - int(m.measuredMonoTime)
      if m.lineFound and 0 <= age <= LINE_MAX_AGE_NS:
        return float(m.lineDistance) - max(0., v_ego) * age / 1e9
  except (AttributeError, KeyError, TypeError, ValueError):
    pass
  return None


def model_horizon(model) -> float | None:
  """StarPilot's conditional_mode.projection._horizon: the end of the model's 10 s path, validated."""
  try:
    distances = normalized_origin(tuple(model.position.x))
    if len(distances) != 33:
      return None
    parsed = tuple(_finite(value, low=0.0, high=500.0) for value in distances)
    if any(value is None for value in parsed):
      return None
    if any(b < a for a, b in zip(parsed, parsed[1:], strict=False)):
      return None
    return parsed[-1]
  except (AttributeError, TypeError, ValueError, OverflowError):
    return None


class VisionForceStop:
  def __init__(self, params: Params | None = None):
    self.params = params
    self.policy = ForceStop()
    self.resume = StopResume()
    self.vision_stop = StopConfirmation()
    self.vision_ranged_ns = 0
    self.lead = LeadDetector()
    self.plan = StopPlan()
    self.enabled = False
    self.next_refresh_ns = 0
    self.card_last: tuple[float, int] | None = None  # the card stop sign kept across unconfident fixes

  def reset(self):
    self.vision_stop.reset()
    self.vision_ranged_ns = 0
    self.resume.reset()
    self.policy.reset()
    self.lead.reset()
    self.plan = StopPlan()

  def _refresh(self, now_ns: int):
    if self.params is None or now_ns < self.next_refresh_ns:
      return
    self.next_refresh_ns = now_ns + 1_000_000_000
    enabled = self.params.get_bool(KEY) and self.params.get_bool('SpeedLimitVision')
    if enabled != self.enabled:
      self.reset()
    self.enabled = enabled

  def sample(self, sm, cp, *, now_ns: int, drive_id: int, follow_seconds: float | None) -> StopPlan:
    self._refresh(now_ns)
    try:
      current = all(sm.valid[name] and sm.alive[name] and drive_id < sm.logMonoTime[name] <= now_ns and
                    0 <= now_ns - sm.logMonoTime[name] <= SOURCE_AGE_NS for name in SERVICES)
      car, control, state, model = (sm[name] for name in ('carState', 'carControl', 'selfdriveState', 'modelV2'))
      if (not self.enabled or not cp.openpilotLongitudinalControl or cp.passive or cp.dashcamOnly or cp.notCar or
          drive_id <= 0 or not current or not car.canValid or car.canTimeout or not (control.longActive or control.latActive or car.gasPressed) or
          sm['controlsState'].forceDecel):
        self.reset()
        return self.plan
      stamp = int(sm.logMonoTime['modelV2'])
      horizon = model_horizon(model)
      curvature = road_curvature(model, car.vEgo)
      raw_curve = frozen_raw_curve(model, car.vEgo, sm['controlsState'].curvature, car.leftBlinker, car.rightBlinker)
      lead = sm['radarState'].leadOne
      perception_available = horizon is not None and curvature is not None and raw_curve is not None
      tracked = None
      if perception_available:
        tracked = self.lead.step(lead, model, speed_mps=float(car.vEgo), t_follow_s=follow_seconds,
                                 standstill=bool(car.standstill), observed_mono_s=stamp / 1e9, now_mono_s=now_ns / 1e9,
                                 radar_fresh=True, model_fresh=True, car_fresh=True, headway_fresh=follow_seconds is not None)
        perception_available = tracked.tracked is not None
      else:
        self.lead.reset()
      # fork: only at standstill. While moving, + also accepts a speed limit prompt (routes 39/3a: that dropped the stop at a
      # STOP for 10 s and the car rolled it); the gas still releases a stop at any speed
      resume_requested = self.resume.consume(now_ns=now_ns, drive_id=drive_id, car_ns=int(sm.logMonoTime['carState'])) and bool(car.standstill)
      # Only actual longitudinal ownership may produce a stop target or hold. fork: a gas override (longActive off, still
      # engaged) is not a reset: StarPilot's reset there wiped the 10 s release window, so a car leaving a sign stop on
      # the gas could re-arm on the same sign; the planner ignores the plan while the gas is held (reset_state)
      if not state.enabled or car.brakePressed or not (control.longActive or car.gasPressed):
        self.resume.reset()
        self.policy.reset()
        self.vision_ranged_ns = 0  # fork: a confirmation still fresh after the reset is ranged again, not seeded at 27 m
        self.plan = StopPlan()
        return self.plan
      # the model slowing: its 10 s path ends within SIGN_MODEL_AGREE_M and well short of the speed held (under ~11 mph
      # the path is shorter than 50 m at any steady speed)
      model_slowing = horizon is not None and horizon < min(SIGN_MODEL_AGREE_M, MODEL_SLOWING_RATIO * 10. * float(car.vEgo))
      card_m, self.card_last = card_stop_m(sm, now_ns, float(car.vEgo), self.card_last)
      evidence = read_stop_evidence(sm, now_ns=now_ns, drive_id=drive_id)
      # card: one camera hit may confirm (as with the model slowing) only while moving and with its range in the card window
      card_agrees = False
      if card_m is not None and evidence is not None and float(car.vEgo) >= CARD_MIN_V:
        hits = [b for b in evidence.boxes if b.confidence >= .6]
        rng = stop_distance(evidence, max(hits, key=lambda b: b.confidence)) if hits else None
        card_agrees = rng is not None and card_m - CARD_BEFORE_M <= rng <= card_m + CARD_PAST_M
      vision_sign = self.vision_stop.observe(evidence, now_ns=now_ns, model_agrees=model_slowing or card_agrees)
      vision_fresh = bool(vision_sign and 0 <= now_ns - vision_sign <= CONTROL_STOP_MAX_AGE_NS)
      vision_distance = None
      if vision_fresh and self.vision_stop.distance_m is not None:
        self.vision_ranged_ns = vision_sign
        vision_distance = self.vision_stop.distance_m - float(car.vEgo) * (stamp - vision_sign) / 1e9
      frame = StopFrame(stamp, float(car.vEgo), horizon, False, horizon is not None and horizon < 50,
                        bool(model.action.shouldStop), bool(car.standstill), True, bool(car.gasPressed),
                        tracked is not None and tracked.tracked is True, bool(lead.present), float(lead.dRel), float(lead.vLead),
                        raw_curve[1] if raw_curve is not None else False, curvature[0] if curvature is not None else None,
                        bool(car.leftBlinker or car.rightBlinker), float(car.steeringAngleDeg), resume_requested=resume_requested,
                        perception_available=perception_available, sign=vision_fresh, vision_distance_m=vision_distance,
                        acceleration_mps2=float(car.aEgo), actuator_delay_s=float(cp.longitudinalActuatorDelay),
                        vision_source_ns=int(vision_sign) if vision_fresh else 0, card_m=card_m,
                        line_m=stop_line_m(sm, now_ns, float(car.vEgo)))
      self.plan = self.policy.step(frame, vehicle_tune(str(cp.carFingerprint)), 0)
      return self.plan
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError, RuntimeError):
      self.reset()
      return self.plan
