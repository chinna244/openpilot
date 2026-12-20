import random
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
    self.controls = SimpleNamespace(curvature=0.)
    self.plan = SimpleNamespace(shouldStop=False, modelMonoTime=self.now - 1)
    self.state = fake_turn_inputs(self.car, self.control, self.plan, self.now, self.controls)
    self.assertEqual(self.select(), log.Desire.none)
    for _ in range(21):  # the plan has driven on for TURN_PLAN_HOLD_NS before the signal
      self.assertEqual(self.step(), log.Desire.none)
    self.car.leftBlinker = True

  def step(self, desire=log.Desire.none, *, plan_end_speed=5., model_stop=False, dt_ns=50_000_000):
    """One model frame dt_ns after the last one."""
    self.now += dt_ns
    self.plan.modelMonoTime = self.now - 1
    for service in self.state.logMonoTime:
      self.state.logMonoTime[service] = self.now
    return self.turn.select(self.state, self.now, desire, plan_end_speed=plan_end_speed, model_stop=model_stop)

  def select(self, desire=log.Desire.none, *, plan_end_speed=5., model_stop=False):
    return self.turn.select(self.state, self.now, desire, plan_end_speed=plan_end_speed, model_stop=model_stop)

  def test_done_stays_latched_after_the_window_with_the_signal_on(self):
    self.car.vEgo = 5.
    self.controls.curvature = -0.04
    for _ in range(90):  # 0.9 rad turned
      self.step()
    self.controls.curvature = 0.
    for _ in range(240):  # 12 s straight, signal still on: the turn has left the 10 s window
      self.assertEqual(self.step(), log.Desire.none)

  def test_turn_done_withdraws_and_does_not_restart_until_signal_cycles(self):
    self.car.vEgo = 5.
    for _ in range(12):
      d = self.step()
    self.assertEqual(d, log.Desire.turnLeft)
    # turn left: curvature negative (controlsState.curvature is positive to the right); 0.04 1/m at 5 m/s = 0.2 rad/s
    self.controls.curvature = -0.04
    seen = []
    for _ in range(80):
      seen.append(self.step())
    self.assertEqual(seen[-1], log.Desire.none)
    first_off = seen.index(log.Desire.none)
    # withdrawn at 45 deg: 0.785 rad / 0.2 rad/s = 3.9 s = ~78 frames, not before
    self.assertGreater(first_off, 70)
    self.controls.curvature = 0.
    for _ in range(40):
      self.assertEqual(self.step(), log.Desire.none)
    # a new signal cycle after the window may start again
    self.car.leftBlinker = False
    for _ in range(220):
      self.step()
    self.car.leftBlinker = True
    for _ in range(12):
      d = self.step()
    self.assertEqual(d, log.Desire.turnLeft)

  def test_no_start_once_in_the_turn_even_after_signal_off_and_on(self):
    # route 11 4194559ace: lane-change desire carried the turn, the turn desire came at 55 deg after it ended
    self.car.vEgo = 5.
    self.controls.curvature = -0.04
    for _ in range(40):  # 40 frames * 0.05 s * 0.2 rad/s = 23 deg, lane change desire still running
      self.assertEqual(self.step(log.Desire.laneChangeLeft), log.Desire.laneChangeLeft)
    for _ in range(15):  # past 20 deg: a turn desire is not started
      self.assertEqual(self.step(), log.Desire.none)
    self.car.leftBlinker = False
    self.step()
    self.car.leftBlinker = True
    for _ in range(40):
      self.assertEqual(self.step(), log.Desire.none)

  def test_start_allowed_under_started_heading(self):
    # 14 deg into the turn when the lane change desire ends: still before TURN_STARTED_HEADING, the turn desire may start
    self.car.vEgo = 5.
    self.controls.curvature = -0.04
    for _ in range(25):
      self.assertEqual(self.step(log.Desire.laneChangeLeft), log.Desire.laneChangeLeft)
    self.assertEqual(self.step(), log.Desire.turnLeft)

  def test_running_turn_survives_a_dropped_frame_past_started_heading(self):
    self.car.vEgo = 5.
    self.assertEqual(self.step(), log.Desire.turnLeft)
    self.controls.curvature = -0.04
    for _ in range(45):  # ~26 deg, desire running
      self.assertEqual(self.step(), log.Desire.turnLeft)
    self.car.leftBlindspot = True  # one blind-spot blip
    self.assertEqual(self.step(), log.Desire.none)
    self.car.leftBlindspot = False
    self.assertEqual(self.step(), log.Desire.turnLeft)
    self.assertEqual(self.step(plan_end_speed=None), log.Desire.none)  # one late model frame
    self.assertEqual(self.step(), log.Desire.turnLeft)

  def test_signal_cycle_clears_the_ran_latch(self):
    # a desire that ran before the signal was cycled does not let a new one start past TURN_STARTED_HEADING
    self.car.vEgo = 5.
    self.assertEqual(self.step(), log.Desire.turnLeft)
    self.car.leftBlinker = False
    self.assertEqual(self.step(), log.Desire.none)
    self.controls.curvature = -0.04
    for _ in range(45):  # ~26 deg with the signal off
      self.step()
    self.car.leftBlinker = True
    for _ in range(5):
      self.assertEqual(self.step(), log.Desire.none)

  def test_model_stall_mid_turn_does_not_reopen_a_start(self):
    self.car.vEgo = 5.
    self.controls.curvature = -0.04
    for _ in range(50):  # ~29 deg under a lane change desire: no turn start
      self.assertEqual(self.step(log.Desire.laneChangeLeft), log.Desire.laneChangeLeft)
    self.step(log.Desire.laneChangeLeft, dt_ns=300_000_000)  # model loop gap
    self.state.logMonoTime['controlsState'] = self.now - 150_000_000
    for _ in range(30):
      self.assertEqual(self.step(), log.Desire.none)

  def test_turn_other_way_does_not_count(self):
    self.car.vEgo = 5.
    self.controls.curvature = 0.04  # turning right with the left signal
    for _ in range(80):
      self.step(log.Desire.laneChangeLeft)
    self.controls.curvature = 0.
    for _ in range(12):
      d = self.step()
    self.assertEqual(d, log.Desire.turnLeft)

  def test_one_frame_over_the_gate_at_a_red_light_does_not_start_a_turn(self):
    # route 00000033 95623cb5af t=276.1-276.5: stopping for a red, one frame at 6.17 mph, then stopping again
    for mph in (1.03, 0.60, 0.65, 0.67, 0.88, 0.56, 0.51, 0.73, 6.17, 0.7, 0.6, 0.9):
      self.assertEqual(self.step(plan_end_speed=mph / 2.23694), log.Desire.none)

  def test_plan_must_drive_on_for_the_hold(self):
    self.assertEqual(self.step(plan_end_speed=1.), log.Desire.none)
    for _ in range(20):
      self.assertEqual(self.step(), log.Desire.none)
    self.assertEqual(self.step(), log.Desire.turnLeft)

  def test_hold_counts_at_a_standstill(self):
    # a green light: the plan drives on before the car moves, the turn starts as it moves off
    self.car.vEgo, self.car.standstill = 0., True
    self.step(plan_end_speed=0.)
    for _ in range(25):
      self.assertEqual(self.step(), log.Desire.none)
    self.car.vEgo, self.car.standstill = 0.6, False
    self.assertEqual(self.step(), log.Desire.turnLeft)

  def test_late_frame_keeps_the_hold_but_a_gap_starts_it_over(self):
    self.step(plan_end_speed=None)
    self.assertEqual(self.step(), log.Desire.turnLeft)
    # modeld passes None once the last model frame is over 150 ms old; the next good one comes ~50 ms after that
    self.assertEqual(self.step(plan_end_speed=None, dt_ns=160_000_000), log.Desire.none)
    self.assertEqual(self.step(), log.Desire.turnLeft)
    for _ in range(8):
      self.assertEqual(self.step(plan_end_speed=None), log.Desire.none)
    self.assertEqual(self.step(), log.Desire.none)

  def test_rolling_turn_waiting_on_the_hold_starts_in_the_junction(self):
    # review: a one-frame dip just before a tight rolling turn lost the desire for the whole signal cycle
    self.car.vEgo = 4.
    self.assertEqual(self.step(plan_end_speed=1.), log.Desire.none)
    self.controls.curvature = -1 / 9.
    seen = [self.step() for _ in range(35)]
    first = seen.index(log.Desire.turnLeft)
    self.assertGreaterEqual(first * 0.05 * 4. / 9., 0.349 - 0.03)  # not before 20 deg
    self.assertLess(first, 20)  # nor only once the hold is over

  def test_a_dip_in_the_junction_before_any_start_does_not_start_one(self):
    self.car.vEgo = 4.
    self.assertEqual(self.step(plan_end_speed=1.), log.Desire.none)
    self.controls.curvature = -1 / 9.
    for _ in range(10):
      self.assertEqual(self.step(), log.Desire.none)
    for _ in range(10):  # passes 20 deg planning to stop
      self.assertEqual(self.step(plan_end_speed=1.), log.Desire.none)
    for _ in range(25):
      self.assertEqual(self.step(), log.Desire.none)

  def test_running_turn_resumes_without_the_hold_only_once_in_the_turn(self):
    self.assertEqual(self.step(), log.Desire.turnLeft)
    self.assertEqual(self.step(plan_end_speed=1.), log.Desire.none)
    self.assertEqual(self.step(), log.Desire.none)  # still short of the junction: the hold starts over
    self.controls.curvature = -0.04
    for _ in range(45):  # ~26 deg
      self.step()
    self.assertEqual(self.step(plan_end_speed=1.), log.Desire.none)
    self.assertEqual(self.step(), log.Desire.turnLeft)

  def test_never_starts_within_the_hold_of_a_stopping_plan(self):
    rng = random.Random(0)
    last_low, last_good, run_start, starts = 0, self.now, self.now - 1_000_000_000, 0  # setUp has held it
    for _ in range(20000):
      plan = rng.choices((rng.uniform(1.6, 10.), rng.uniform(-0.2, 1.5), None, float('nan')), (200, 2, 4, 1))[0]
      dt_ns = rng.choices((50_000_000, 120_000_000, 400_000_000), (100, 3, 1))[0]
      d = self.step(plan_end_speed=plan, dt_ns=dt_ns)
      good = plan is not None and plan == plan and plan >= 3.5 / 2.23694
      if plan is not None and plan == plan and not good:
        last_low, run_start = self.now, None
      if good:
        if run_start is None or self.now - last_good > 350_000_000:
          run_start = self.now
        last_good = self.now
      if d == log.Desire.turnLeft:
        starts += 1
        self.assertTrue(good)
        self.assertGreater(self.now - last_low, 1_000_000_000)
        self.assertGreaterEqual(self.now - run_start, 1_000_000_000)
    self.assertGreater(starts, 1000)

  def test_stale_controls_state_cannot_trigger_turn(self):
    self.state.logMonoTime['controlsState'] = self.now - 100_000_001
    self.assertEqual(self.select(), log.Desire.none)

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
    for _ in range(21):  # the 1.5 m/s plan started the hold over
      self.assertEqual(self.step(), log.Desire.none)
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

  def steer(self, torque, frames):
    self.car.steeringPressed, self.car.steeringTorque = torque != 0, torque
    out = [self.step() for _ in range(frames)]
    self.car.steeringPressed, self.car.steeringTorque = False, 0.
    return out

  def test_guard_torque_against_the_turn_drops_it_until_the_signal_cycles(self):
    for _ in range(12):
      d = self.step()
    self.assertEqual(d, log.Desire.turnLeft)
    self.steer(-1., 6)  # torque right against a left turn for 0.3 s
    for _ in range(40):
      self.assertEqual(self.step(), log.Desire.none)
    self.car.leftBlinker = False
    self.step()
    self.car.leftBlinker = True
    self.assertIn(log.Desire.turnLeft, [self.step() for _ in range(25)])

  def test_guard_right_turn_uses_the_mirrored_sign(self):
    self.car.leftBlinker, self.car.rightBlinker = False, True
    for _ in range(12):
      d = self.step()
    self.assertEqual(d, log.Desire.turnRight)
    self.assertNotIn(log.Desire.none, self.steer(-1., 10))  # right torque is toward a right turn
    self.steer(1., 6)  # left torque against it
    self.assertEqual(self.step(), log.Desire.none)

  def test_guard_unarmed_torque_is_no_override(self):
    self.car.vEgo = 10.  # over LaneTurnValue (20 mph): the blinker does not arm the turn
    self.steer(-1., 10)
    self.car.vEgo = 5.
    self.assertIn(log.Desire.turnLeft, [self.step() for _ in range(25)])
    self.car.leftBlinker = False
    self.step()
    self.car.leftBlinker, self.car.leftBlindspot = True, True  # blind spot on that side: not armed either
    self.steer(-1., 10)
    self.car.leftBlindspot = False
    self.assertIn(log.Desire.turnLeft, [self.step() for _ in range(25)])

  def test_guard_starting_the_turn_clears_the_override(self):
    for _ in range(12):
      self.step()
    self.steer(-1., 6)
    self.assertEqual(self.step(), log.Desire.none)
    self.car.steeringAngleDeg = 50.  # the driver takes the turn: the desire comes back (heading still under 20 deg)
    self.assertEqual(self.step(), log.Desire.turnLeft)

  def test_guard_a_stop_clears_the_override(self):
    for _ in range(12):
      self.step()
    self.steer(-1., 6)
    self.assertEqual(self.step(), log.Desire.none)
    self.car.vEgo, self.car.standstill = 0., True
    self.step()
    self.car.vEgo, self.car.standstill = 5., False
    self.assertIn(log.Desire.turnLeft, [self.step() for _ in range(25)])

  def test_guard_ignores_short_toward_turning_and_unengaged_torque(self):
    for _ in range(12):
      self.step()
    self.assertNotIn(log.Desire.none, self.steer(-1., 5))  # 0.25 s against: not an override
    self.assertNotIn(log.Desire.none, self.steer(1., 20))  # torque toward the turn
    self.control.latActive = False
    self.steer(-1., 10)  # a press with lateral off is not counted
    self.control.latActive = True
    self.assertEqual(self.step(), log.Desire.turnLeft)
    self.car.steeringAngleDeg = 50.  # in the turn: torque against it is no override
    self.steer(-1., 10)
    self.assertEqual(self.step(), log.Desire.turnLeft)

  def test_setting_limits_speed_and_disabled_does_not_trigger(self):
    self.car.vEgo = 9.
    self.assertEqual(self.select(), log.Desire.none)
    self.car.vEgo = 5.
    self.turn.enabled = False
    self.assertEqual(self.select(), log.Desire.none)


def fake_turn_inputs(car, control, plan, now, controls=None):
  class State(dict):
    pass

  state = State(carState=car, carControl=control, longitudinalPlan=plan, controlsState=controls or SimpleNamespace(curvature=0.),
                deviceState=SimpleNamespace(started=True, startedMonoTime=1))
  state.valid = dict.fromkeys(state, True)
  state.alive = dict.fromkeys(state, True)
  state.logMonoTime = dict.fromkeys(state, now)
  return state
