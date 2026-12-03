from openpilot.cereal import log, custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeController, AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire import LaneTurnController, model_turn_probs

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = custom.ModelDataV2SP.TurnDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5
TURN_INPUT_SERVICES = ['carState', 'carControl']

TURN_DESIRES = {
  TurnDirection.none: log.Desire.none,
  TurnDirection.turnLeft: log.Desire.turnLeft,
  TurnDirection.turnRight: log.Desire.turnRight,
}

class DesireHelper:
  def __init__(self):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.prev_one_blinker = False
    self.desire = log.Desire.none
    self.alc = AutoLaneChangeController(self)
    self.lane_turn_controller = LaneTurnController()
    self.lane_turn_direction = TurnDirection.none

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  @staticmethod
  def turn_inputs_ready(sm, now: float) -> bool:
    return sm.all_checks(TURN_INPUT_SERVICES) and all(0. <= now - sm.recv_time[s] <= DT_MDL for s in TURN_INPUT_SERVICES)

  def lane_change_desire(self):
    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      if self.lane_change_direction == LaneChangeDirection.left:
        return log.Desire.laneChangeLeft
      if self.lane_change_direction == LaneChangeDirection.right:
        return log.Desire.laneChangeRight
    return log.Desire.none

  def clear_turn_desire(self) -> None:
    self.lane_turn_direction = TurnDirection.none
    self.desire = self.lane_change_desire()

  def abort_model_turn(self) -> None:
    self.lane_turn_controller.reset()
    self.clear_turn_desire()

  def desire_for_model(self, carstate, lateral_active: bool, *, turn_inputs_ready: bool = True):
    if turn_inputs_ready:
      self.lane_turn_controller.observe_maneuver(carstate)
    self.lane_turn_controller.cancel_invalid_turn(carstate, lateral_active and turn_inputs_ready)
    if self.lane_turn_direction == TurnDirection.none:
      return self.desire
    if self.lane_turn_controller.turn_direction == TurnDirection.none:
      self.clear_turn_desire()
      return self.desire
    if self.lane_turn_controller.pulsed_direction == self.lane_turn_direction:
      return log.Desire.none
    if not self.lane_turn_controller.can_send_turn(carstate):
      self.lane_turn_controller.reset()
      self.clear_turn_desire()
      return self.desire

    # Even a replacement model does not receive a second pulse for a turn already sent.
    self.lane_turn_controller.pulsed_direction = self.lane_turn_direction
    return self.desire

  def update(self, carstate, lateral_active, lane_change_prob, left_edge_detected=False, right_edge_detected=False,
             *, desire_prediction=None, plan_end_speed=float('nan'), plan_should_stop=False, turn_inputs_ready=True):
    self.alc.update_params()
    self.lane_turn_controller.update_params()
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    if turn_inputs_ready:
      self.lane_turn_controller.observe_maneuver(carstate)
    self.lane_turn_controller.update_lane_turn(carstate, lateral_active and turn_inputs_ready and not plan_should_stop,
                                               plan_end_speed, model_turn_probs(desire_prediction))
    self.lane_turn_direction = self.lane_turn_controller.turn_direction

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX + self.alc.lane_change_time_extra or \
       self.alc.lane_change_set_timer == AutoLaneChangeMode.OFF:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
    else:
      if self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker and not below_lane_change_speed:
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(carstate)

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # Update lane change direction
        self.lane_change_direction = self.get_lane_change_direction(carstate)

        torque_applied = carstate.steeringPressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))

        blindspot_detected = ((carstate.leftBlindspot and self.lane_change_direction == LaneChangeDirection.left) or
                              (carstate.rightBlindspot and self.lane_change_direction == LaneChangeDirection.right))

        edge_detected = ((left_edge_detected and self.lane_change_direction == LaneChangeDirection.left) or
                         (right_edge_detected and self.lane_change_direction == LaneChangeDirection.right))

        self.alc.update_lane_change(blindspot_detected, edge_detected, carstate.brakePressed, torque_applied, v_ego)

        if not one_blinker or below_lane_change_speed:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
        elif (torque_applied or self.alc.auto_lane_change_allowed) and not self.alc.lane_change_blocked:
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_timer = 0.0

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        self.lane_change_timer += DT_MDL

        if lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          self.lane_change_timer = 0.0
          if one_blinker:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = self.get_lane_change_direction(carstate)
          else:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none

    self.prev_one_blinker = one_blinker and lateral_active

    if self.lane_turn_direction != TurnDirection.none:
      self.desire = TURN_DESIRES[self.lane_turn_direction]
    else:
      self.clear_turn_desire()

    self.alc.update_state()
