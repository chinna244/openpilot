"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

from openpilot.cereal import custom, log
from openpilot.common.constants import CV
from openpilot.common.params import Params

TurnDirection = custom.ModelDataV2SP.TurnDirection
TURN_DIRECTIONS = {log.Desire.turnLeft: TurnDirection.turnLeft, log.Desire.turnRight: TurnDirection.turnRight}

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
TURN_MIN_SPEED = 0.5
TURN_MIN_PLAN_END_SPEED = 3.5 * CV.MPH_TO_MS
TURN_PLAN_MAX_AGE_NS = 150_000_000
TURN_INPUT_MAX_AGE_NS = {
  'carState': 100_000_000,
  'carControl': 100_000_000,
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
    self.reset_stop()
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
      self.delivered_turn = self.interrupted_turn = log.Desire.none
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
        not turn_drives_on(cs.vEgo, plan_end_speed)):
      return current_desire
    if cs.leftBlinker and not cs.leftBlindspot:
      return log.Desire.turnLeft
    if cs.rightBlinker and not cs.rightBlindspot:
      return log.Desire.turnRight
    return current_desire
