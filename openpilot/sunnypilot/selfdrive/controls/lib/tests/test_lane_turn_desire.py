from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState, LaneChangeDirection
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire import model_plan_stops


class DummyCarState:
  def __init__(self, vEgo=0, leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False,
               steeringPressed=False, steeringTorque=0, brakePressed=False, steeringAngleDeg=0.):
    self.vEgo = vEgo
    self.leftBlinker = leftBlinker
    self.rightBlinker = rightBlinker
    self.leftBlindspot = leftBlindspot
    self.rightBlindspot = rightBlindspot
    self.steeringPressed = steeringPressed
    self.steeringTorque = steeringTorque
    self.brakePressed = brakePressed
    self.steeringAngleDeg = steeringAngleDeg


def set_lane_turn_params():
  params = Params()
  params.put("LaneTurnDesire", True, block=True)
  params.put("LaneTurnValue", 20.0, block=True)


class TestDesireHelperIntegration(OpenpilotTestCase):
  @parameterized.expand([
    # Lane change desire only (no turn desires)
    (DummyCarState(vEgo=9, leftBlinker=True, rightBlinker=False, leftBlindspot=False, rightBlindspot=False,
                   steeringPressed=True, steeringTorque=1), True, 1.0, log.Desire.laneChangeLeft),
    (DummyCarState(vEgo=9, leftBlinker=False, rightBlinker=True, leftBlindspot=False, rightBlindspot=False,
                   steeringPressed=True, steeringTorque=-1), True, 1.0, log.Desire.laneChangeRight),
    # No desire (inactive)
    (DummyCarState(vEgo=9, leftBlinker=False, rightBlinker=False), False, 1.0, log.Desire.none),
    (DummyCarState(vEgo=4, leftBlinker=False, rightBlinker=False), True, 1.0, log.Desire.none),  # No blinkers? no desire!
  ], names=["carstate", "lateral_active", "lane_change_prob", "expected_desire"])
  def test_desire_helper_integration(self, carstate, lateral_active, lane_change_prob, expected_desire, set_lane_turn_params):
    dh = DesireHelper()
    dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGE
    for _ in range(10):
      dh.update(carstate, lateral_active, lane_change_prob,
                left_edge_detected=False, right_edge_detected=False)
    assert dh.desire == expected_desire

  def test_nudge_overrides_edge_detection(self, set_lane_turn_params):
    """Manual steering nudge should override road edge detection and allow lane change."""
    dh = DesireHelper()
    dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGE
    carstate = DummyCarState(vEgo=15, leftBlinker=True, steeringPressed=True, steeringTorque=1)
    for _ in range(10):
      dh.update(carstate, True, 1.0, left_edge_detected=True, right_edge_detected=False)
    assert dh.lane_change_state == LaneChangeState.laneChangeStarting
    assert dh.lane_change_direction == LaneChangeDirection.left
    assert dh.desire == log.Desire.laneChangeLeft

  def test_nudge_does_not_override_bsm(self, set_lane_turn_params):
    """Manual steering nudge must NOT override BSM blindspot detection."""
    dh = DesireHelper()
    dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGE
    carstate = DummyCarState(vEgo=15, leftBlinker=True, leftBlindspot=True, steeringPressed=True, steeringTorque=1)
    for _ in range(10):
      dh.update(carstate, True, 1.0, left_edge_detected=False, right_edge_detected=False)
    assert dh.lane_change_state == LaneChangeState.preLaneChange
    assert dh.desire == log.Desire.none

  def test_edge_blocks_auto_lane_change(self, set_lane_turn_params):
    """Road edge detection should still block auto (nudgeless) lane changes."""
    dh = DesireHelper()
    dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGELESS
    dh.alc.param_read_counter = 1
    carstate = DummyCarState(vEgo=15, leftBlinker=True)
    for _ in range(10):
      dh.update(carstate, True, 1.0, left_edge_detected=True, right_edge_detected=False)
    assert dh.lane_change_state == LaneChangeState.preLaneChange
    assert dh.desire == log.Desire.none

  def test_auto_lane_change_allowed_without_edge(self, set_lane_turn_params):
    """Auto lane change should proceed when no edge and no BSM detected."""
    dh = DesireHelper()
    dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGELESS
    dh.alc.param_read_counter = 1
    carstate = DummyCarState(vEgo=15, leftBlinker=True)
    for _ in range(10):
      dh.update(carstate, True, 1.0, left_edge_detected=False, right_edge_detected=False)
    assert dh.lane_change_state == LaneChangeState.laneChangeStarting
    assert dh.desire == log.Desire.laneChangeLeft

  def test_right_edge_does_not_block_left_lane_change(self, set_lane_turn_params):
    """Edge on opposite side should not affect lane change direction."""
    dh = DesireHelper()
    dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGELESS
    dh.alc.param_read_counter = 1
    carstate = DummyCarState(vEgo=15, leftBlinker=True)
    for _ in range(10):
      dh.update(carstate, True, 1.0, left_edge_detected=False, right_edge_detected=True)
    assert dh.lane_change_state == LaneChangeState.laneChangeStarting
    assert dh.desire == log.Desire.laneChangeLeft


def turn_prediction(left, right):
  prediction = [0.] * 32
  prediction[log.Desire.turnLeft] = left
  prediction[8 + log.Desire.turnRight] = right
  return prediction


class TestDriverInitiatedTurn(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    params = Params()
    params.put("LaneTurnDesire", True, block=True)
    params.put("LaneTurnValue", 20., block=True)
    self.helper = DesireHelper()
    self.car = SimpleNamespace(
      vEgo=3., leftBlinker=True, rightBlinker=False,
      leftBlindspot=False, rightBlindspot=False,
      steeringPressed=False, steeringTorque=0., steeringAngleDeg=0.,
      brakePressed=False,
    )

  def update(self, active=True, speed_plan=4., prediction=None, **car):
    for key, value in car.items():
      setattr(self.car, key, value)
    self.helper.update(self.car, active, 0., desire_prediction=prediction, plan_end_speed=speed_plan)
    return self.helper.desire

  def start_turn(self):
    self.update()
    return self.update(steeringPressed=True, steeringTorque=20., steeringAngleDeg=48.)

  def test_stopped_driver_torque_does_not_initiate(self):
    self.update(vEgo=0.4, steeringAngleDeg=11., speed_plan=0.1)
    assert self.update(vEgo=0.4, steeringPressed=True, steeringTorque=18., steeringAngleDeg=9.,
             speed_plan=0.1) == log.Desire.none

  def test_creep_after_stop_does_not_initiate(self):
    self.update(vEgo=0., speed_plan=0.)
    assert self.update(vEgo=0.6, speed_plan=0.) == log.Desire.none

  def test_blinker_only_arms_even_when_plan_drives_on(self):
    for _ in range(20):
      assert self.update(speed_plan=10.) == log.Desire.none

  def test_matching_torque_while_wheel_straightens_does_not_initiate(self):
    self.update(steeringAngleDeg=52.)
    assert self.update(steeringPressed=True, steeringTorque=20., steeringAngleDeg=51.) == log.Desire.none

  def test_brake_cancels_and_release_cannot_restart(self):
    assert self.start_turn() == log.Desire.turnLeft
    assert self.update(brakePressed=True, steeringAngleDeg=21.) == log.Desire.none
    assert self.update(brakePressed=False, steeringAngleDeg=21.) == log.Desire.none

  def test_opposing_driver_torque_cancels(self):
    assert self.start_turn() == log.Desire.turnLeft
    assert self.update(steeringTorque=-20., steeringAngleDeg=21.) == log.Desire.none

  def test_disengagement_cannot_leave_latent_turn(self):
    assert self.start_turn() == log.Desire.turnLeft
    assert self.update(active=False, steeringAngleDeg=21.) == log.Desire.none
    assert self.update(active=True, steeringAngleDeg=21.) == log.Desire.none

  def test_latched_turn_does_not_send_a_second_pulse(self):
    assert self.start_turn() == log.Desire.turnLeft
    for _ in range(105):
      assert self.update(steeringPressed=False, steeringTorque=0.) == log.Desire.turnLeft

  @parameterized.expand([
    ("left", True, False, 1, log.Desire.turnLeft),
    ("right", False, True, -1, log.Desire.turnRight),
  ])
  def test_driver_turns_both_ways(self, _, left, right, sign, desire):
    assert self.update(leftBlinker=left, rightBlinker=right) == log.Desire.none
    assert self.update(steeringPressed=True, steeringTorque=sign * 20., steeringAngleDeg=sign * 48.) == desire
    assert self.update(steeringPressed=False, steeringTorque=0.) == desire

  @parameterized.expand([
    ("stop", {"vEgo": 0.}),
    ("unwind", {"steeringAngleDeg": 2.}),
    ("no_blinker", {"leftBlinker": False}),
    ("both_blinkers", {"rightBlinker": True}),
    ("side_switch", {"leftBlinker": False, "rightBlinker": True}),
    ("blindspot", {"leftBlindspot": True}),
    ("above_speed", {"vEgo": 9.}),
  ])
  def test_turn_cancels(self, _, car):
    assert self.start_turn() == log.Desire.turnLeft
    assert self.update(**car) == log.Desire.none

  @parameterized.expand([0., float("nan"), float("inf")])
  def test_start_requires_a_valid_nonstopping_plan(self, plan_end_speed):
    self.update()
    assert self.update(steeringPressed=True, steeringTorque=20., steeringAngleDeg=48.,
                       speed_plan=plan_end_speed) == log.Desire.none

  def test_disabled_turn_cannot_be_latched(self):
    self.helper.lane_turn_controller.enabled = False
    self.helper.lane_turn_controller.param_read_counter = 1
    assert self.start_turn() == log.Desire.none
    self.helper.lane_turn_controller.enabled = True
    assert self.update() == log.Desire.none

  def test_brake_release_can_arm_a_new_deliberate_turn(self):
    assert self.start_turn() == log.Desire.turnLeft
    assert self.update(brakePressed=True, steeringAngleDeg=49.) == log.Desire.none
    assert self.update(brakePressed=False, steeringAngleDeg=49.) == log.Desire.none
    assert self.update(steeringAngleDeg=51.) == log.Desire.turnLeft

  def test_wheel_movement_on_first_signaled_frame_cannot_initiate(self):
    self.update(leftBlinker=False)
    assert self.update(leftBlinker=True, steeringPressed=True, steeringTorque=20.,
                       steeringAngleDeg=48.) == log.Desire.none

  def test_cannot_initiate_when_wheel_is_already_deep_into_turn(self):
    self.update(steeringAngleDeg=85.)
    assert self.update(steeringPressed=True, steeringTorque=20., steeringAngleDeg=95.) == log.Desire.none

  def test_small_steering_correction_does_not_initiate_a_turn(self):
    self.update(steeringAngleDeg=29.)
    assert self.update(steeringPressed=True, steeringTorque=27., steeringAngleDeg=34.) == log.Desire.none


  @parameterized.expand([
    ("left", True, False, 1, 0.8, 0.05, log.Desire.turnLeft),
    ("right", False, True, -1, 0.05, 0.8, log.Desire.turnRight),
  ])
  def test_model_agreement_allows_earlier_driver_initiated_turn(self, _, left, right, sign, p_left, p_right, desire):
    prediction = turn_prediction(p_left, p_right)
    self.update(leftBlinker=left, rightBlinker=right, prediction=prediction)
    assert self.update(steeringPressed=True, steeringTorque=sign * 20., steeringAngleDeg=sign * 21.,
                       prediction=prediction) == desire
    assert self.update(brakePressed=True, prediction=prediction) == log.Desire.none

  def test_intermediate_confidence_uses_an_intermediate_entry_angle(self):
    prediction = turn_prediction(0.525, 0.)
    self.update(prediction=prediction)
    assert self.update(steeringPressed=True, steeringTorque=20., steeringAngleDeg=31.,
                       prediction=prediction) == log.Desire.none
    assert self.update(steeringAngleDeg=34., prediction=prediction) == log.Desire.turnLeft

  @parameterized.expand([
    ("weak_agreement", 0.05, 0.),
    ("opposite_direction", 0., 0.95),
    ("invalid_confidence", float("inf"), 0.),
  ])
  def test_conservative_threshold_without_model_agreement(self, _, p_left, p_right):
    prediction = turn_prediction(p_left, p_right)
    self.update(steeringAngleDeg=29., prediction=prediction)
    assert self.update(steeringPressed=True, steeringTorque=27., steeringAngleDeg=34.,
                       prediction=prediction) == log.Desire.none
    assert self.update(steeringAngleDeg=46., prediction=prediction) == log.Desire.turnLeft

  def test_rising_model_confidence_cannot_start_with_a_still_wheel(self):
    self.update(steeringAngleDeg=30., steeringPressed=True, steeringTorque=20.)
    assert self.update(prediction=turn_prediction(0.95, 0.)) == log.Desire.none

  def test_model_agreement_cannot_start_while_plan_stops(self):
    prediction = turn_prediction(0.95, 0.)
    self.update(prediction=prediction, speed_plan=0.)
    assert self.update(steeringPressed=True, steeringTorque=20., steeringAngleDeg=25.,
                       prediction=prediction, speed_plan=0.) == log.Desire.none

  @parameterized.expand([
    ("brake", {"brakePressed": True}, True),
    ("opposing_torque", {"steeringTorque": -20.}, True),
    ("standstill", {"vEgo": 0.}, True),
    ("disengagement", {}, False),
    ("signal_off", {"leftBlinker": False}, True),
    ("blindspot", {"leftBlindspot": True}, True),
    ("unwind", {"steeringAngleDeg": 2.}, True),
  ])
  def test_pending_turn_cancels_before_model_consumes_it(self, _, car, active):
    assert self.start_turn() == log.Desire.turnLeft
    for key, value in car.items():
      setattr(self.car, key, value)
    assert self.helper.desire_for_model(self.car, active) == log.Desire.none
    # If inference returns no result, there is no update() to clear a rejected turn.
    self.car.brakePressed = False
    self.car.vEgo = 3.
    self.car.steeringTorque = 20.
    self.car.leftBlinker = True
    self.car.leftBlindspot = False
    self.car.steeringAngleDeg = 48.
    assert self.helper.desire_for_model(self.car, True) == log.Desire.none

  def test_valid_pending_turn_reaches_model(self):
    assert self.start_turn() == log.Desire.turnLeft
    assert self.helper.desire_for_model(self.car, True) == log.Desire.turnLeft

  def test_model_receives_only_one_turn_pulse_even_after_handoff(self):
    assert self.start_turn() == log.Desire.turnLeft
    assert self.helper.desire_for_model(self.car, True) == log.Desire.turnLeft
    # A new model instance could treat any nonzero input as a fresh rising edge.
    for _ in range(2):
      assert self.helper.desire_for_model(self.car, True) == log.Desire.none
      assert self.update() == log.Desire.turnLeft

  def test_invalid_input_clears_steering_baseline_before_next_update(self):
    self.update(steeringAngleDeg=40.)
    assert self.helper.desire_for_model(self.car, True, turn_inputs_ready=False) == log.Desire.none
    assert self.update(steeringPressed=True, steeringTorque=20., steeringAngleDeg=46.) == log.Desire.none
    assert self.update(steeringAngleDeg=48.) == log.Desire.turnLeft

  def test_stop_action_cancels_pending_turn_even_with_positive_plan_end_speed(self):
    assert self.start_turn() == log.Desire.turnLeft
    self.helper.update(self.car, True, 0., plan_end_speed=4., plan_should_stop=True)
    assert self.helper.desire_for_model(self.car, True) == log.Desire.none

  @parameterized.expand([
    ("fresh_valid", 0.01, 0.02, True, True),
    ("recent_but_invalid", 0.01, 0.02, False, False),
    ("stale_car_state", 0.08, 0.01, True, False),
    ("stale_car_control", 0.01, 0.08, True, False),
  ])
  def test_turn_inputs_require_validity_and_freshness(self, _, state_age, control_age, valid, expected):
    now = 1.
    sm = SimpleNamespace(
      recv_time={"carState": now - state_age, "carControl": now - control_age},
      all_checks=lambda services: valid and set(services) == {"carState", "carControl"},
    )
    assert DesireHelper.turn_inputs_ready(sm, now) == expected

  def test_nan_in_second_prediction_horizon_cannot_lower_threshold(self):
    prediction = turn_prediction(0.95, 0.)
    prediction[8 + log.Desire.turnLeft] = float("nan")
    self.update(prediction=prediction)
    assert self.update(steeringPressed=True, steeringTorque=20., steeringAngleDeg=30.,
                       prediction=prediction) == log.Desire.none

  @parameterized.expand([
    ("near_stop_then_recovery", [0., 1., 2., 3., 10.], [4., 2., 0.1, 2., 5.], True),
    ("slow_rolling_turn", [0., 1., 2., 3., 10.], [1., 0.7, 0.8, 1., 5.], False),
    ("invalid_near_speed", [0., 1., 2., 3., 10.], [1., float("nan"), 2., 2., 5.], True),
    ("unavailable_trajectory", [], [], True),
    ("malformed_trajectory", [0., 1., 2.], [1., 2.], True),
  ])
  def test_model_plan_stops(self, _, times, speeds, expected):
    velocity = log.ModelDataV2.new_message().velocity
    velocity.t = times
    velocity.x = speeds
    assert model_plan_stops(velocity) == expected

  @parameterized.expand([
    ("released", {"steeringPressed": False, "steeringTorque": 0.}),
    ("unwinding", {"steeringAngleDeg": 40.}),
    ("late", {"steeringAngleDeg": 70.}),
  ])
  def test_pending_first_pulse_requires_current_turn_entry(self, _, car):
    assert self.start_turn() == log.Desire.turnLeft
    for key, value in car.items():
      setattr(self.car, key, value)
    assert self.helper.desire_for_model(self.car, True) == log.Desire.none

  def test_model_abort_clears_latch_and_requires_fresh_maneuver(self):
    assert self.start_turn() == log.Desire.turnLeft
    assert self.helper.desire_for_model(self.car, True) == log.Desire.turnLeft
    self.helper.abort_model_turn()
    assert self.helper.desire == log.Desire.none
    assert self.update(steeringAngleDeg=50.) == log.Desire.none
    assert self.update(steeringAngleDeg=52.) == log.Desire.none
    assert self.update(steeringAngleDeg=4.) == log.Desire.none
    assert self.update(steeringAngleDeg=48.) == log.Desire.turnLeft

  def test_cancel_pending_turn_restores_active_lane_change(self):
    assert self.start_turn() == log.Desire.turnLeft
    self.helper.lane_change_state = LaneChangeState.laneChangeStarting
    self.helper.lane_change_direction = LaneChangeDirection.left
    self.car.brakePressed = True
    assert self.helper.desire_for_model(self.car, True) == log.Desire.laneChangeLeft

  @parameterized.expand([("at_model_input", True), ("after_model_output", False)])
  def test_input_loss_does_not_repeat_a_previously_consumed_turn(self, _, at_model_input):
    assert self.start_turn() == log.Desire.turnLeft
    assert self.helper.desire_for_model(self.car, True) == log.Desire.turnLeft
    if at_model_input:
      assert self.helper.desire_for_model(self.car, True, turn_inputs_ready=False) == log.Desire.none
    else:
      self.helper.update(self.car, True, 0., plan_end_speed=4., turn_inputs_ready=False)
    assert self.update(steeringAngleDeg=49.) == log.Desire.none
    assert self.update(steeringAngleDeg=51.) == log.Desire.none
    assert self.helper.desire_for_model(self.car, True) == log.Desire.none

  def test_model_stop_interruption_does_not_repeat_a_consumed_turn(self):
    assert self.start_turn() == log.Desire.turnLeft
    assert self.helper.desire_for_model(self.car, True) == log.Desire.turnLeft
    self.helper.update(self.car, True, 0., plan_end_speed=4., plan_should_stop=True)
    assert self.update(steeringAngleDeg=49.) == log.Desire.none
    assert self.update(steeringAngleDeg=51.) == log.Desire.none

  def test_fresh_signal_break_during_disengagement_releases_turn_lockout(self):
    assert self.start_turn() == log.Desire.turnLeft
    assert self.helper.desire_for_model(self.car, True) == log.Desire.turnLeft
    self.helper.abort_model_turn()
    assert self.update(active=False, leftBlinker=False, steeringAngleDeg=30.) == log.Desire.none
    assert self.update(leftBlinker=True, steeringAngleDeg=30.) == log.Desire.none
    assert self.update(steeringAngleDeg=48.) == log.Desire.turnLeft
