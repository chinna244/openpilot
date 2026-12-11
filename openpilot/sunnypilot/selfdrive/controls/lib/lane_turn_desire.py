"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
from collections import deque

from openpilot.cereal import custom, log
from openpilot.common.constants import CV
from openpilot.common.params import Params

TurnDirection = custom.ModelDataV2SP.TurnDirection
TURN_DIRECTIONS = {log.Desire.turnLeft: TurnDirection.turnLeft, log.Desire.turnRight: TurnDirection.turnRight}

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
TURN_MIN_SPEED = 0.5
TURN_MIN_PLAN_END_SPEED = 3.5 * CV.MPH_TO_MS
TURN_PLAN_MAX_AGE_NS = 150_000_000
# The turn has happened once the car has turned this far toward the signal side within the last TURN_HEADING_WINDOW_NS
# (also before the signal came on): no desire is sent again until the signal cycles (route 11 4194559ace: a 0.2 s desire started at 55 deg made the
# model plan a second turn for 6.5 s, and SCC-V braked 20 -> 10 mph on the straight road after the turn).
# The heading is kept for TURN_HEADING_WINDOW_NS whatever the signal does, so a signal turned off and on again mid-turn
# (route 2f d98d9a8d64 t=258: back on at 42 deg) does not start a desire either.
TURN_DONE_HEADING = math.radians(45.)
# Past this the car is already in the turn: a desire started now only outlasts it (the model keeps planning the turn ~5-6 s
# after the desire ends), so none is started; one already running is kept to TURN_DONE_HEADING.
TURN_STARTED_HEADING = math.radians(20.)
TURN_HEADING_MAX_DT_NS = 200_000_000
TURN_HEADING_WINDOW_NS = 10_000_000_000
TURN_INPUT_MAX_AGE_NS = {
  'carState': 100_000_000,
  'carControl': 100_000_000,
  'controlsState': 100_000_000,
  'longitudinalPlan': TURN_PLAN_MAX_AGE_NS,
  'deviceState': 2_000_000_000,
}


def turn_drives_on(v_ego, plan_end_speed) -> bool:
  return bool(math.isfinite(v_ego) and v_ego >= TURN_MIN_SPEED and plan_end_speed is not None and
              math.isfinite(plan_end_speed) and plan_end_speed >= TURN_MIN_PLAN_END_SPEED)


class LaneTurnController:
  """Signal-only admission from StarPilot navigation/intent.py (547354bdb)."""

  def __init__(self):
    self.params = Params()
    self.param_read_counter = 0
    self.enabled = self.applied = False
    self.signal_desire = self.delivered_turn = self.interrupted_turn = log.Desire.none
    self.heading = 0.
    self.heading_ns = 0
    self.heading_hist = deque()
    self.reset_stop()
    self.reset_cycle()
    self.read_params()

  def read_params(self):
    self.enabled = self.params.get_bool("LaneTurnDesire")
    value = float(self.params.get("LaneTurnValue", return_default=True)) * CV.MPH_TO_MS
    self.lane_turn_value = min(float(LANE_CHANGE_SPEED_MIN), value)

  def update_params(self):
    if self.param_read_counter % 50 == 0:
      self.read_params()
    self.param_read_counter += 1

  def reset_stop(self):
    self.signal_stop_hold = self.signal_stop_completed = False

  def reset_cycle(self):
    self.turn_done = False
    self.turn_started = False
    # a turn desire was sent in this signal cycle: past TURN_STARTED_HEADING it may resume after a dropped frame (blind
    # spot blip, late model frame, latActive flicker, a stop mid-turn); a first one is not started there
    self.turn_ran = False

  def update_heading(self, sm, now_ns, signal_desire):
    """Track the heading (positive to the right, as controlsState.curvature) over the last TURN_HEADING_WINDOW_NS; the turn is
    done once the car has turned TURN_DONE_HEADING toward the signal side within that window."""
    dt_ns = now_ns - self.heading_ns if self.heading_ns else 0
    self.heading_ns = now_ns
    if not 0 < dt_ns <= TURN_HEADING_MAX_DT_NS or not self.input_is_fresh(sm, 'controlsState', now_ns, sm['deviceState'].startedMonoTime):
      pass  # the turn over a gap is not counted; the history before it is kept, so a stall mid-turn cannot reopen a start
    else:
      v_ego = sm['carState'].vEgo
      curvature = sm['controlsState'].curvature
      if math.isfinite(v_ego) and math.isfinite(curvature):
        self.heading += curvature * max(v_ego, 0.) * dt_ns * 1e-9
    self.heading_hist.append((now_ns, self.heading))
    while self.heading_hist[0][0] < now_ns - TURN_HEADING_WINDOW_NS:
      self.heading_hist.popleft()
    if signal_desire in TURN_DIRECTIONS:
      toward = 1. if signal_desire == log.Desire.turnRight else -1.
      turned = max(toward * (self.heading - h) for _, h in self.heading_hist)
      self.turn_started = turned >= TURN_STARTED_HEADING
      if turned >= TURN_DONE_HEADING:
        self.turn_done = True

  def record_model_result(self, desire, *, valid, interrupted=False):
    if valid and desire in TURN_DIRECTIONS:
      self.delivered_turn = desire
    if interrupted or not valid:
      self.interrupted_turn = self.delivered_turn

  @staticmethod
  def input_is_fresh(sm, service, now_ns, started_ns):
    stamp = sm.logMonoTime[service]
    return (sm.valid[service] and sm.alive[service] and
            0 < started_ns <= stamp <= now_ns <= stamp + TURN_INPUT_MAX_AGE_NS[service])

  def select(self, sm, now_ns, current_desire, *, model_stop, plan_end_speed, supported=True):
    desire = self._select(sm, now_ns, current_desire, model_stop=model_stop, plan_end_speed=plan_end_speed, supported=supported)
    if desire in TURN_DIRECTIONS and desire != current_desire:
      self.turn_ran = True
    return desire

  def _select(self, sm, now_ns, current_desire, *, model_stop, plan_end_speed, supported):
    self.update_params()
    cs, cc, device, plan = (sm[name] for name in ('carState', 'carControl', 'deviceState', 'longitudinalPlan'))
    if not cs.canValid or cs.canTimeout or not self.input_is_fresh(sm, 'carState', now_ns, device.startedMonoTime):
      return current_desire
    signal_desire = log.Desire.none
    if cs.leftBlinker != cs.rightBlinker:
      signal_desire = log.Desire.turnLeft if cs.leftBlinker else log.Desire.turnRight
    if self.signal_desire != signal_desire:
      self.signal_desire = signal_desire
      self.reset_stop()
      self.reset_cycle()
      self.delivered_turn = self.interrupted_turn = log.Desire.none
    self.update_heading(sm, now_ns, signal_desire)
    if cs.standstill:
      self.delivered_turn = self.interrupted_turn = log.Desire.none
      self.signal_stop_hold = False
      self.signal_stop_completed = signal_desire != log.Desire.none

    signaling = cs.leftBlinker or cs.rightBlinker
    if not self.enabled:
      self.applied = False
    elif not signaling and current_desire == log.Desire.none:
      self.applied = True

    if not self.applied or not supported:
      self.reset_stop()
      return current_desire
    if self.turn_done:
      return current_desire
    if (current_desire != log.Desire.none or not cc.latActive or cs.standstill or
        str(cs.gearShifter) != 'drive' or not math.isfinite(cs.vEgo) or cs.vEgo >= self.lane_turn_value or not device.started):
      return current_desire
    if not all(self.input_is_fresh(sm, service, now_ns, device.startedMonoTime) for service in TURN_INPUT_MAX_AGE_NS):
      return current_desire
    if not device.startedMonoTime <= plan.modelMonoTime <= sm.logMonoTime['longitudinalPlan']:
      return current_desire

    # StarPilot clears the approach latch after a completed stop or when the signal is canceled.
    if not signaling:
      self.reset_stop()
    elif model_stop or plan.shouldStop:
      self.signal_stop_hold = True
    elif self.signal_stop_completed:
      self.reset_stop()

    if (self.signal_stop_hold or signal_desire == self.interrupted_turn or
        not turn_drives_on(cs.vEgo, plan_end_speed) or (self.turn_started and not self.turn_ran)):
      return current_desire
    if cs.leftBlinker and not cs.leftBlindspot:
      return log.Desire.turnLeft
    if cs.rightBlinker and not cs.rightBlindspot:
      return log.Desire.turnRight
    return current_desire
