"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.params import Params

TurnDirection = custom.ModelDataV2SP.TurnDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
TURN_STOPPED_SPEED = 0.5  # m/s
MIN_PLAN_END_SPEED = 3.5 * CV.MPH_TO_MS
TURN_START_ANGLE_DEGREES = (45.0, 20.0)  # weak and strong model agreement
TURN_CONFIDENCE_RANGE = (0.35, 0.70)
MODEL_TURN_HORIZONS = 2  # use the closest desirePrediction horizons
DESIRE_PRED_WIDTH = 8
TURN_START_ANGLE_MAX = 60.0  # do not start assistance deep into a turn
TURN_START_ANGLE_STEP = 0.5  # degrees farther into the turn since the previous model update
TURN_END_ANGLE = 6.0  # degrees from center while unwinding


def model_turn_probs(desire_prediction) -> tuple[float, float]:
  """Highest predicted (turnLeft, turnRight) probability over the soonest horizons of modelV2.meta.desirePrediction."""
  if desire_prediction is None or len(desire_prediction) < DESIRE_PRED_WIDTH * MODEL_TURN_HORIZONS:
    return 0., 0.
  left = [desire_prediction[h * DESIRE_PRED_WIDTH + 1] for h in range(MODEL_TURN_HORIZONS)]
  right = [desire_prediction[h * DESIRE_PRED_WIDTH + 2] for h in range(MODEL_TURN_HORIZONS)]
  if not all(0. <= probability <= 1. for probability in left + right):
    return 0., 0.
  return max(left), max(right)


def model_plan_stops(velocity) -> bool:
  # The terminal speed is 10 s out and can be high even if the model plans to stop first.
  if len(velocity.t) != len(velocity.x):
    return True
  near_speeds = [speed for t, speed in zip(velocity.t, velocity.x, strict=True) if 0.5 <= t <= 3.]
  return not near_speeds or any(not math.isfinite(speed) or speed <= TURN_STOPPED_SPEED for speed in near_speeds)


class LaneTurnController:
  def __init__(self):
    self.previous_angle: float | None = None
    self.pulsed_direction = TurnDirection.none
    self.reset()
    self.params = Params()
    self.param_read_counter = 0
    self.read_params()

  def read_params(self):
    self.enabled = self.params.get_bool("LaneTurnDesire")
    value = float(self.params.get("LaneTurnValue", return_default=True)) * CV.MPH_TO_MS
    self.lane_turn_value = min(float(LANE_CHANGE_SPEED_MIN), value)

  def update_params(self) -> None:
    if self.param_read_counter % 50 == 0:
      self.read_params()
    self.param_read_counter += 1

  def reset(self) -> None:
    self.turn_direction = TurnDirection.none
    self.armed_direction = TurnDirection.none
    self.previous_angle = None

  def observe_maneuver(self, carstate) -> None:
    if self.pulsed_direction == TurnDirection.none:
      return
    left = self.pulsed_direction == TurnDirection.turnLeft
    same_signal = (carstate.leftBlinker and not carstate.rightBlinker) if left else (carstate.rightBlinker and not carstate.leftBlinker)
    angle = carstate.steeringAngleDeg if left else -carstate.steeringAngleDeg
    if not same_signal or (math.isfinite(angle) and angle <= TURN_END_ANGLE):
      self.pulsed_direction = TurnDirection.none

  def can_send_turn(self, carstate) -> bool:
    sign = 1 if self.turn_direction == TurnDirection.turnLeft else -1
    angle = sign * carstate.steeringAngleDeg
    return (self.previous_angle is not None and self.previous_angle <= angle < TURN_START_ANGLE_MAX and
            carstate.steeringPressed and sign * carstate.steeringTorque > 0.)

  def requested_direction(self, carstate, lateral_active: bool):
    if not (self.enabled and lateral_active and not carstate.brakePressed and
            TURN_STOPPED_SPEED < carstate.vEgo < self.lane_turn_value):
      return TurnDirection.none
    if not math.isfinite(carstate.steeringAngleDeg) or not math.isfinite(carstate.steeringTorque):
      return TurnDirection.none

    left = carstate.leftBlinker and not carstate.rightBlinker and not carstate.leftBlindspot
    right = carstate.rightBlinker and not carstate.leftBlinker and not carstate.rightBlindspot
    if left and not (carstate.steeringPressed and carstate.steeringTorque < 0.):
      return TurnDirection.turnLeft
    if right and not (carstate.steeringPressed and carstate.steeringTorque > 0.):
      return TurnDirection.turnRight
    return TurnDirection.none

  def cancel_invalid_turn(self, carstate, lateral_active: bool) -> None:
    requested = self.requested_direction(carstate, lateral_active)
    sign = 1 if self.turn_direction == TurnDirection.turnLeft else -1
    if (requested != self.armed_direction or
        (self.turn_direction != TurnDirection.none and sign * carstate.steeringAngleDeg <= TURN_END_ANGLE)):
      self.reset()

  def update_lane_turn(self, carstate, lateral_active: bool, plan_end_speed: float,
                       turn_probs: tuple[float, float] = (0., 0.)) -> None:
    requested = self.requested_direction(carstate, lateral_active)
    if requested == TurnDirection.none or (self.turn_direction == TurnDirection.none and requested == self.pulsed_direction):
      self.reset()
      return
    if requested != self.armed_direction:
      self.reset()
      self.armed_direction = requested

    sign = 1 if requested == TurnDirection.turnLeft else -1
    angle = sign * carstate.steeringAngleDeg
    torque = sign * carstate.steeringTorque

    if self.turn_direction != TurnDirection.none:
      if angle <= TURN_END_ANGLE:
        self.turn_direction = TurnDirection.none
    elif (self.previous_angle is not None and carstate.steeringPressed and torque > 0 and
          angle < TURN_START_ANGLE_MAX and angle - self.previous_angle >= TURN_START_ANGLE_STEP and
          math.isfinite(plan_end_speed) and plan_end_speed >= MIN_PLAN_END_SPEED):
      matching, opposite = turn_probs if sign > 0 else turn_probs[::-1]
      confidence = matching if 0. <= opposite < matching <= 1. else 0.
      low, high = TURN_CONFIDENCE_RANGE
      progress = max(0., min(1., (confidence - low) / (high - low)))
      conservative_angle, assisted_angle = TURN_START_ANGLE_DEGREES
      entry_angle = conservative_angle + progress * (assisted_angle - conservative_angle)
      # Model agreement can lower the entry angle. Movement driven by the driver is still required.
      if angle >= entry_angle:
        self.turn_direction = requested

    self.previous_angle = angle
