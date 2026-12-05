from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState, LaneChangeDirection
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire import LaneTurnController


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


class TestStarPilotSignalTurn(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    Params().put("LaneTurnDesire", True, block=True)
    Params().put("LaneTurnValue", 20., block=True)
    self.turn = LaneTurnController()
    self.now = 20_000_000_000
    self.car = SimpleNamespace(vEgo=5., standstill=False, canValid=True, canTimeout=False, gearShifter='drive',
                               leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False,
                               steeringPressed=False, steeringAngleDeg=0., steeringTorque=0.)
    self.control = SimpleNamespace(latActive=True)
    self.plan = SimpleNamespace(shouldStop=False, modelMonoTime=self.now - 1)
    self.state = fake_turn_inputs(self.car, self.control, self.plan, self.now)
    self.assertEqual(self.select(), log.Desire.none)
    self.car.leftBlinker = True

  def select(self, desire=log.Desire.none, *, plan_end_speed=5., model_stop=False):
    return self.turn.select(self.state, self.now, desire, plan_end_speed=plan_end_speed, model_stop=model_stop)

  def test_signal_starts_turn_without_driver_steering(self):
    self.assertEqual(self.select(), log.Desire.turnLeft)
    self.car.leftBlinker, self.car.rightBlinker = False, True
    self.assertEqual(self.select(), log.Desire.turnRight)

  def test_stopping_approach_holds_until_completed_stop(self):
    self.plan.shouldStop = True
    self.assertEqual(self.select(), log.Desire.none)
    self.plan.shouldStop = False
    self.assertEqual(self.select(), log.Desire.none)
    self.car.vEgo, self.car.standstill = 0., True
    self.assertEqual(self.select(), log.Desire.none)
    self.car.vEgo, self.car.standstill = 1., False
    self.assertEqual(self.select(), log.Desire.turnLeft)

  def test_stays_held_when_model_requests_stop(self):
    self.assertEqual(self.select(model_stop=True), log.Desire.none)
    self.assertEqual(self.select(), log.Desire.none)

  def test_requires_movement_and_a_valid_advance_plan(self):
    for plan in (None, float('nan'), 1.5):
      self.assertEqual(self.select(plan_end_speed=plan), log.Desire.none)
    self.car.vEgo = 0.49
    self.assertEqual(self.select(), log.Desire.none)
    self.car.vEgo = 0.5
    self.assertEqual(self.select(), log.Desire.turnLeft)

  def test_respects_blindspot_lateral_and_existing_lane_change(self):
    self.assertEqual(self.select(log.Desire.laneChangeLeft), log.Desire.laneChangeLeft)
    self.car.leftBlindspot = True
    self.assertEqual(self.select(), log.Desire.none)
    self.car.leftBlindspot = False
    self.control.latActive = False
    self.assertEqual(self.select(), log.Desire.none)

  def test_stale_planner_cannot_trigger_turn(self):
    self.state.logMonoTime['longitudinalPlan'] = self.now - 150_000_001
    self.assertEqual(self.select(), log.Desire.none)

  def test_model_interruption_preserves_delivered_turn_until_signal_changes(self):
    self.turn.record_model_result(self.select(), valid=True)
    self.turn.record_model_result(log.Desire.none, valid=False)
    self.assertEqual(self.select(), log.Desire.none)
    self.car.leftBlinker = False
    self.assertEqual(self.select(), log.Desire.none)
    self.car.leftBlinker = True
    self.assertEqual(self.select(), log.Desire.turnLeft)

  def test_unconsumed_turn_can_start_after_model_recovers(self):
    self.turn.record_model_result(self.select(), valid=False)
    self.assertEqual(self.select(), log.Desire.turnLeft)

  def test_first_turn_delivered_on_handoff_is_not_repeated(self):
    self.turn.record_model_result(self.select(), valid=True, interrupted=True)
    self.assertEqual(self.select(), log.Desire.none)

  def test_completed_stop_releases_approach_latch_even_without_fresh_planner(self):
    self.assertEqual(self.select(model_stop=True), log.Desire.none)
    self.state.valid['longitudinalPlan'] = False
    self.car.vEgo, self.car.standstill = 0., True
    self.assertEqual(self.select(), log.Desire.none)
    self.state.valid['longitudinalPlan'] = True
    self.car.vEgo, self.car.standstill = 1., False
    self.assertEqual(self.select(), log.Desire.turnLeft)

  def test_completed_stop_rearms_after_model_interruption(self):
    self.turn.record_model_result(self.select(), valid=True)
    self.turn.record_model_result(log.Desire.none, valid=False)
    self.car.vEgo, self.car.standstill = 0., True
    self.assertEqual(self.select(), log.Desire.none)
    self.car.vEgo, self.car.standstill = 1., False
    self.assertEqual(self.select(), log.Desire.turnLeft)

  def test_setting_limits_speed_and_disabled_does_not_trigger(self):
    self.car.vEgo = 9.
    self.assertEqual(self.select(), log.Desire.none)
    self.car.vEgo = 5.
    self.turn.enabled = False
    self.assertEqual(self.select(), log.Desire.none)


def fake_turn_inputs(car, control, plan, now):
  class State(dict):
    pass

  state = State(carState=car, carControl=control, longitudinalPlan=plan,
                deviceState=SimpleNamespace(started=True, startedMonoTime=1))
  state.valid = dict.fromkeys(state, True)
  state.alive = dict.fromkeys(state, True)
  state.logMonoTime = dict.fromkeys(state, now)
  return state
