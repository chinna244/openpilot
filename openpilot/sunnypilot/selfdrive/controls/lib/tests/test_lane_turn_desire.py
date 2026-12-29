import random
from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.common.constants import CV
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

  def approach(self, distance=35., state='armed', v_ego=11., frames=55):
    """A left signal over the speed setting with the pre-turn slowdown's junction `distance` ahead."""
    self.car.vEgo = v_ego
    self.map = self.state['longitudinalPlanSP'].zoompilot
    self.map.preTurnState, self.map.preTurnDistance = state, distance
    return [self.step() for _ in range(frames)]

  def test_map_turn_is_sent_over_the_speed_setting(self):
    out = self.approach()
    self.assertEqual(out[:49], [log.Desire.none] * 49)  # not in the signal's first 2.5 s: a signal to move over is shorter
    self.assertEqual(out[-1], log.Desire.turnLeft)
    self.car.vEgo = 8.  # down through the setting: the same request goes on, no second pulse
    self.assertEqual([self.step() for _ in range(10)], [log.Desire.turnLeft] * 10)

  def test_map_turn_needs_a_stable_junction_close_ahead(self):
    for kw in ({'distance': 41.}, {'distance': -1.}, {'distance': 0.}, {'distance': float('nan')}, {'v_ego': 13.5},
               {'state': 'idle'}, {'state': 'waiting'}, {'state': 'armed:unstable'}, {'state': 'armed:uncertain'},
               {'state': 'armed:nojunc'}, {'state': 'dead:turned'}):
      with self.subTest(kw):
        self.setUp()
        self.assertEqual(self.approach(**kw), [log.Desire.none] * 55)

  def test_map_turn_survives_a_short_loss_of_the_match(self):
    self.approach()
    self.map.preTurnState, self.map.preTurnDistance = 'armed:nomatch', 49.
    self.assertEqual([self.step() for _ in range(10)], [log.Desire.turnLeft] * 10)

  def put(self, obj, name, bad):
    good = getattr(obj, name)
    return lambda: setattr(obj, name, bad), lambda: setattr(obj, name, good)

  def test_one_map_turn_per_signal(self):
    self.approach()
    for name, bad in (('vEgo', 13.5), ('leftBlindspot', True), ('latActive', False), ('canValid', False), ('gearShifter', 'neutral'),
                      ('enabled', False), ('shouldStop', True), ('preTurnState', 'dead:turned'), ('preTurnDistance', 51.), ('preTurnDistance', -1.)):
      with self.subTest((name, bad)):
        self.setUp()
        self.approach(frames=1)
        obj = {'vEgo': self.car, 'leftBlindspot': self.car, 'latActive': self.control, 'canValid': self.car, 'gearShifter': self.car,
               'enabled': self.turn, 'shouldStop': self.plan, 'preTurnState': self.map, 'preTurnDistance': self.map}[name]
        self.assertEqual(self.approach()[-1], log.Desire.turnLeft)
        change, restore = self.put(obj, name, bad)
        change()
        self.assertEqual(self.step(), log.Desire.none)
        restore()
        self.assertEqual([self.step() for _ in range(60)], [log.Desire.none] * 60)
    self.car.leftBlinker = False
    self.step()
    self.car.leftBlinker = True
    self.assertIn(log.Desire.turnLeft, [self.step() for _ in range(60)])  # a new signal may have its own

  def test_a_late_planner_ends_a_map_turn_for_the_signal(self):
    for service in ('longitudinalPlan', 'longitudinalPlanSP'):
      with self.subTest(service):
        self.setUp()
        self.approach()
        self.now += 50_000_000
        self.plan.modelMonoTime = self.now - 200_000_001
        for s in self.state.logMonoTime:
          self.state.logMonoTime[s] = self.now - (200_000_000 if s == service else 0)
        self.assertEqual(self.select(), log.Desire.none)
        self.assertEqual([self.step() for _ in range(60)], [log.Desire.none] * 60)

  def test_nothing_sent_over_the_setting_is_kept_under_it(self):
    for end in ('none', 'refused', 'lost', 'passed'):
      with self.subTest(end):
        self.setUp()
        self.approach()
        if end == 'refused':
          self.steer(-1., 6)
        elif end == 'lost':
          self.turn.record_model_result(log.Desire.turnLeft, valid=True)
          self.turn.record_model_result(log.Desire.none, valid=False)
        elif end == 'passed':
          self.map.preTurnState, self.map.preTurnDistance = 'armed:nojunc', -1.
          self.controls.curvature = -0.06  # 27 deg into the turn over the setting
          for _ in range(14):
            self.step()
        self.car.vEgo = 8.
        self.assertEqual(self.step(), log.Desire.none if end == 'passed' else log.Desire.turnLeft)  # as without the map

  def test_no_map_turn_is_sent_into_torque_against_it(self):
    self.car.steeringPressed, self.car.steeringTorque = True, -20.
    self.assertEqual(self.approach(), [log.Desire.none] * 55)
    self.car.steeringPressed = False
    self.assertEqual([self.step() for _ in range(5)], [log.Desire.none] * 5)  # one frame under the press threshold is no release
    self.assertEqual(self.step(), log.Desire.turnLeft)

  def test_map_turn_takes_over_from_the_lane_change_to_its_side(self):
    self.approach(distance=60., frames=1)
    self.assertEqual([self.step(log.Desire.laneChangeLeft) for _ in range(60)], [log.Desire.laneChangeLeft] * 60)
    self.map.preTurnDistance = 40.
    self.assertEqual(self.step(log.Desire.laneChangeLeft), log.Desire.turnLeft)

  def test_map_turn_waits_for_a_lane_change_to_the_other_side(self):
    self.approach(frames=1)
    self.assertEqual([self.step(log.Desire.laneChangeRight) for _ in range(60)], [log.Desire.laneChangeRight] * 60)

  def test_a_turn_under_the_setting_waits_for_the_lane_change(self):
    self.approach(v_ego=8., frames=1)
    self.assertEqual([self.step(log.Desire.laneChangeLeft) for _ in range(60)], [log.Desire.laneChangeLeft] * 60)

  @parameterized.expand([(AutoLaneChangeMode.NUDGE,), (AutoLaneChangeMode.NUDGELESS,)])
  def test_no_second_lane_change_after_a_dropout(self, mode):
    """One frame without steering, or without the junction, while the turn is sent: the held signal starts no lane change again."""
    for drop in ('steering', 'junction'):
      for right in (False, True):
        with self.subTest((drop, right)):
          self.setUp()
          dh = DesireHelper()
          dh.alc.update_params = lambda: None
          dh.alc.lane_change_set_timer = mode
          self.car.brakePressed = False
          self.car.leftBlinker, self.car.rightBlinker = not right, right
          self.approach(distance=60., frames=0)
          side = -1. if right else 1.
          sent = []
          for i in range(160):
            self.car.steeringPressed = i >= 20 and i % 20 < 10
            self.car.steeringTorque = side * 20. * self.car.steeringPressed
            self.map.preTurnDistance = 35. if i >= 60 else 60.
            self.control.latActive = not (drop == 'steering' and i == 75)
            self.map.preTurnState = 'armed:nojunc' if drop == 'junction' and i == 75 else 'armed'
            if drop == 'junction' and i == 75:
              self.map.preTurnDistance = -1.
            sent.append(self.step(dh.desire))
            dh.update(self.car, self.control.latActive, 1., turning=sent[-1] in (log.Desire.turnLeft, log.Desire.turnRight))
            if i > 76:
              self.assertEqual(dh.lane_change_state, LaneChangeState.preLaneChange)  # not off: Blendful and the e2e lift wait
          turn, change = (log.Desire.turnRight, log.Desire.laneChangeRight) if right else (log.Desire.turnLeft, log.Desire.laneChangeLeft)
          self.assertEqual((sent[59], sent[60:75], sent[76:]), (change, [turn] * 15, [log.Desire.none] * 84))

  @parameterized.expand([(AutoLaneChangeMode.NUDGE,), (AutoLaneChangeMode.NUDGELESS,)])
  def test_the_turn_ends_the_lane_change_and_is_one_request(self, mode):
    """The real DesireHelper beside it: into the turn lane, turn over the setting, down through it."""
    dh = DesireHelper()
    dh.alc.update_params = lambda: None
    dh.alc.lane_change_set_timer = mode
    self.car.brakePressed = False
    self.approach(distance=60., frames=0)
    sent = []
    for i in range(160):
      self.car.steeringPressed = 20 <= i < 30  # the nudge
      self.car.steeringTorque = 20. * self.car.steeringPressed
      self.map.preTurnDistance = 60. - 0.4 * i if i < 145 else 1.
      self.car.vEgo = max(11. - 0.03 * max(i - 60, 0), 8.)
      sent.append(self.step(dh.desire))
      dh.update(self.car, True, 1., turning=sent[-1] in (log.Desire.turnLeft, log.Desire.turnRight))
      if sent[-1] == log.Desire.turnLeft:
        self.assertNotEqual(dh.lane_change_state, LaneChangeState.laneChangeStarting)
    first = sent.index(log.Desire.turnLeft)
    self.assertEqual(sent[first - 1], log.Desire.laneChangeLeft)
    self.assertGreater(self.map.preTurnDistance, 0.)
    self.assertEqual(sent[first:], [log.Desire.turnLeft] * (160 - first))  # no second pulse, no lane change after it

  def test_a_lane_change_ended_by_the_turn_needs_a_new_signal(self):
    """The junction went by over the setting: the driver's hand in the turn is no nudge (route 00000078 t=303)."""
    dh = DesireHelper()
    dh.alc.update_params = lambda: None
    dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGE
    cs = DummyCarState(vEgo=10., leftBlinker=True)

    def hand(on, side=1.):
      cs.steeringPressed, cs.steeringTorque = on, side * on

    dh.update(cs, True, 1.)
    hand(True)
    dh.update(cs, True, 1.)
    self.assertEqual(dh.desire, log.Desire.laneChangeLeft)
    dh.update(cs, True, 1., turning=True)
    for i in range(40):
      hand(i % 10 < 5)
      dh.update(cs, True, 1.)
      self.assertEqual((dh.lane_change_state, dh.desire), (LaneChangeState.preLaneChange, log.Desire.none))
    hand(False)
    cs.leftBlinker, cs.rightBlinker = False, True  # the other side is another signal
    dh.update(cs, True, 1.)
    hand(True, -1.)
    dh.update(cs, True, 1.)
    self.assertEqual(dh.desire, log.Desire.laneChangeRight)
    hand(False)
    dh.update(cs, True, 1., turning=True)
    for cs.leftBlinker, cs.rightBlinker in ((True, False), (False, True)):  # to the other side and back, with no frame between
      dh.update(cs, True, 1.)
    hand(True, -1.)
    dh.update(cs, True, 1.)
    self.assertEqual(dh.desire, log.Desire.laneChangeRight)
    dh.update(cs, True, 1., turning=True)
    hand(False)
    for signal in (False, True):  # and so is this one, off and on again
      cs.rightBlinker = signal
      dh.update(cs, True, 1.)
    hand(True, -1.)
    dh.update(cs, True, 1.)
    self.assertEqual(dh.desire, log.Desire.laneChangeRight)

  def test_a_turn_refused_under_the_setting_is_not_sent_for_the_map(self):
    self.approach(v_ego=8., frames=12)
    self.steer(-1., 6)
    self.assertEqual([self.step() for _ in range(60)], [log.Desire.none] * 60)

  def test_a_turn_refused_under_the_setting_is_not_sent_over_it(self):
    self.approach(v_ego=8.6)
    self.steer(-1., 6)
    self.car.vEgo = 9.2
    self.assertEqual([self.step() for _ in range(20)], [log.Desire.none] * 20)

  def test_a_refused_map_turn_is_forgotten_with_its_signal(self):
    self.approach()
    self.steer(-1., 6)
    self.car.leftBlinker = False
    for _ in range(20):
      self.step()
    self.car.leftBlinker = True
    self.assertEqual(self.approach()[-1], log.Desire.turnLeft)

  def test_map_turn_needs_the_plan_to_drive_on_for_the_hold(self):
    self.approach(distance=60.)
    self.step(plan_end_speed=1.)
    self.map.preTurnDistance = 35.
    self.assertEqual([self.step() for _ in range(20)], [log.Desire.none] * 20)
    self.assertEqual(self.step(), log.Desire.turnLeft)

  def test_no_map_turn_starts_in_the_turn(self):
    self.approach(distance=60.)
    self.controls.curvature = -0.06
    for _ in range(12):
      self.step()
    self.controls.curvature = 0.
    self.map.preTurnDistance = 35.
    self.assertEqual(self.step(), log.Desire.none)

  def test_no_lane_change_starts_while_a_map_turn_is_sent(self):
    dh = DesireHelper()
    dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGE
    cs = DummyCarState(vEgo=11., leftBlinker=True)
    dh.update(cs, True, 0.)
    cs.steeringPressed, cs.steeringTorque = True, 1.  # the driver helps the turn: not a nudge
    for _ in range(5):
      dh.update(cs, True, 0., turning=True)
      self.assertEqual((dh.lane_change_state, dh.desire), (LaneChangeState.preLaneChange, log.Desire.none))
    dh.update(cs, True, 0.)  # the junction went by without a turn: the lane change was never lost
    self.assertEqual(dh.desire, log.Desire.laneChangeLeft)

  def test_hazards_are_no_map_turn(self):
    self.car.rightBlinker = True
    self.assertEqual(self.approach(), [log.Desire.none] * 55)

  def test_torque_under_the_setting_is_left_to_the_guard(self):
    self.car.steeringPressed, self.car.steeringTorque = True, -20.
    self.assertEqual(self.step(), log.Desire.turnLeft)  # as before: turned down after 0.3 s of it

  def test_no_map_turn_with_a_lower_speed_setting(self):
    self.turn.lane_turn_value = 10. * CV.MPH_TO_MS
    self.turn.update_params = lambda: None
    self.assertEqual(self.approach(v_ego=7.), [log.Desire.none] * 55)

  def test_map_turn_is_turned_down_by_torque_against_it(self):
    self.approach()
    self.steer(-1., 6)
    self.assertEqual([self.step() for _ in range(10)], [log.Desire.none] * 10)

  def test_map_turn_of_the_other_side_is_not_taken_over(self):
    self.approach()
    self.car.leftBlinker, self.car.rightBlinker = False, True
    self.assertEqual([self.step() for _ in range(49)], [log.Desire.none] * 49)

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
                deviceState=SimpleNamespace(started=True, startedMonoTime=1),
                longitudinalPlanSP=SimpleNamespace(zoompilot=SimpleNamespace(preTurnState='idle', preTurnDistance=-1.)))
  state.valid = dict.fromkeys(state, True)
  state.alive = dict.fromkeys(state, True)
  state.logMonoTime = dict.fromkeys(state, now)
  return state
