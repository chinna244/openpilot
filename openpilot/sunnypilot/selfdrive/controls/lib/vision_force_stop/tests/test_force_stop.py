from dataclasses import replace
import math
import unittest

from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.force_stop import ForceStop, StopFrame, vehicle_tune


BASE = 100_000_000_000
TICK = 50_000_000


def frame(tick, **changes):
  return replace(StopFrame(BASE + tick * TICK, 10., 80., True, False, False, False, True, False,
                           False, False, 200., 30., False, 0., False, 0.), **changes)


class ForceStopTests(unittest.TestCase):
  def setUp(self):
    self.owner = ForceStop()
    self.tune = vehicle_tune('HYUNDAI_IONIQ_6')

  def test_original_approach_commit_kinematics_and_obstacle(self):
    for tick in range(40):
      plan = self.owner.step(frame(tick, model_should_stop=True), self.tune)
      # The existing 0.5s accumulator crosses .5 on frame 10 with binary floats.
      distance = 80. if tick < 10 else 80. - (tick - 9) * .5
      self.assertEqual(plan.forcing, tick >= 10)
      assert plan.speed_ceiling_mps is not None
      self.assertAlmostEqual(plan.speed_ceiling_mps, math.sqrt(1.3 * (distance - 6)))
      assert plan.obstacle_m is not None
      self.assertAlmostEqual(plan.obstacle_m, distance * .93)
      self.assertEqual(plan.jerk_scale, .32)
      self.assertFalse(plan.should_stop)

  def test_activation_threshold_hysteresis_preserves_commit_timer(self):
    for tick in range(20):
      plan = self.owner.step(frame(tick, horizon_m=99. if tick % 2 == 0 else 103.), self.tune)
    self.assertTrue(plan.forcing)
    self.assertGreaterEqual(self.owner.timer, .5)
    cold = ForceStop()
    for tick in range(20):
      plan = cold.step(frame(tick, horizon_m=103.), self.tune)
    self.assertFalse(plan.forcing)
    self.assertGreater(plan.approach_distance_m, 0)

  def test_lead_and_curve_veto_before_commit(self):
    for changes in ({'lead_present': True, 'lead_distance_m': 40., 'lead_speed_mps': 9.},
                    {'tracking_lead': True}, {'driving_in_curve': True}):
      with self.subTest(changes=changes):
        self.owner.reset()
        for tick in range(20):
          plan = self.owner.step(frame(tick, **changes), self.tune)
          self.assertFalse(plan.forcing)
          self.assertIsNone(plan.speed_ceiling_mps)
          self.assertIsNone(plan.obstacle_m)

  def test_lead_beyond_the_sign_does_not_veto_the_sign_stop(self):
    # route 6c t=102: a car 45 m ahead had gone through the junction; the sign's stop point was 16 m away
    lead = {'lead_present': True, 'lead_distance_m': 45., 'lead_speed_mps': 9.}
    for tick in range(15):
      plan = self.owner.step(frame(tick, horizon_m=40., sign=True, vision_distance_m=16. if tick == 0 else None, **lead), self.tune)
    self.assertTrue(plan.forcing)

  def test_lead_before_the_sign_still_vetoes_the_sign_stop(self):
    lead = {'lead_present': True, 'lead_distance_m': 12., 'lead_speed_mps': 9.}
    for tick in range(15):
      plan = self.owner.step(frame(tick, horizon_m=40., sign=True, vision_distance_m=16. if tick == 0 else None, **lead), self.tune)
      self.assertFalse(plan.forcing)

  def test_lead_vetoes_without_a_camera_range_to_the_sign(self):
    # review: the 27 m seed (no camera range) is not enough to tell the lead has gone through
    lead = {'lead_present': True, 'lead_distance_m': 45., 'lead_speed_mps': 9.}
    for tick in range(15):
      plan = self.owner.step(frame(tick, horizon_m=40., sign=True, **lead), self.tune)
      self.assertFalse(plan.forcing)

  def _ranged(self, tick, *, age_ns=100_000_000, **changes):
    # a braking lead 12 m ahead, before the sign: vetoes the sign unless the car's own braking covers the camera range
    base = {'speed_mps': 5., 'horizon_m': 40., 'sign': True, 'lead_present': True, 'lead_distance_m': 12.,
            'lead_speed_mps': 4., 'tracking_lead': True, 'vision_distance_m': 20., 'acceleration_mps2': -1.5,
            'actuator_delay_s': .2, 'vision_source_ns': BASE + tick * TICK - age_ns}
    base.update(changes)
    return frame(tick, **base)

  def test_braking_behind_lead_keeps_a_ranged_sign(self):
    # StarPilot 8124d8170: routes 47 t=44, 4b t=1116, 5e, 5f: real STOP signs behind a braking lead
    for tick in range(15):
      plan = self.owner.step(self._ranged(tick), self.tune)
    self.assertTrue(plan.forcing)
    self.assertTrue(self.owner.ranged_stop)

  def test_ranged_sign_needs_the_car_braking_enough(self):
    for changes in ({'acceleration_mps2': 0.}, {'acceleration_mps2': -1., 'vision_distance_m': 6.},
                    {'age_ns': 1_300_000_000}, {'vision_source_ns': 0}, {'actuator_delay_s': None}):
      with self.subTest(changes=changes):
        self.owner.reset()
        for tick in range(15):
          plan = self.owner.step(self._ranged(tick, **changes), self.tune)
          self.assertFalse(plan.forcing)

  def test_ranged_sign_is_never_kept_in_a_curve(self):
    for tick in range(15):
      plan = self.owner.step(self._ranged(tick, driving_in_curve=True), self.tune)
      self.assertFalse(plan.forcing)

  def test_a_repeated_camera_sample_is_averaged_once(self):
    for tick in range(3):
      self.owner.step(self._ranged(tick, vision_source_ns=BASE), self.tune)
    self.assertEqual(self.owner.vision_samples, 1)

  def test_lead_appearing_does_not_abandon_committed_stop(self):
    for tick in range(15):
      self.owner.step(frame(tick), self.tune)
    plan = self.owner.step(frame(15, lead_present=True, lead_distance_m=20, lead_speed_mps=0, tracking_lead=True), self.tune)
    self.assertTrue(plan.forcing)

  def test_accelerator_releases_then_suppresses_for_ten_seconds(self):
    for tick in range(15):
      self.owner.step(frame(tick), self.tune)
    for tick in range(15, 215):
      plan = self.owner.step(frame(tick, pedal_override=tick == 15), self.tune)
      self.assertFalse(plan.forcing)
      self.assertIsNone(plan.speed_ceiling_mps)
    resumed = self.owner.step(frame(215), self.tune)
    assert resumed.speed_ceiling_mps is not None

  def test_resume_releases_standstill_hold_but_does_not_create_override_when_idle(self):
    self.owner.step(frame(0, light=False, horizon_m=190., resume_requested=True), self.tune)
    self.assertEqual(self.owner.override_until_ns, 0)
    self.assertEqual(self.owner.resume_until_ns, 0)
    held = frame(1, speed_mps=0., horizon_m=30., standstill=True, raw_model_stopped=True)
    self.owner.reset()
    self.assertTrue(self.owner.step(held, self.tune).should_stop)
    released = self.owner.step(replace(held, model_ns=held.model_ns + TICK, resume_requested=True), self.tune)
    self.assertFalse(released.should_stop)
    self.assertFalse(released.forcing)
    self.assertTrue(released.resume_override)
    self.assertEqual(released.sign_resume_ns, 0)  # an unclassified hold: no planner RES launch (could be a red light)
    self.assertEqual(self.owner.override_until_ns, held.model_ns + TICK + 10_000_000_000)

  def test_light_release_requires_half_second_continuously_clear(self):
    for tick in range(15):
      self.owner.step(frame(tick), self.tune)
    for tick in range(15, 25):
      self.assertTrue(self.owner.step(frame(tick, light=False), self.tune).forcing)
    cleared = self.owner.step(frame(25, light=False), self.tune)
    self.assertFalse(cleared.forcing)
    self.assertIsNone(cleared.obstacle_m)

  def test_committed_stop_survives_unavailable_perception_and_uses_elapsed_odometry(self):
    for tick in range(15):
      previous = self.owner.step(frame(tick, horizon_m=30.), self.tune)
    # A valid current model event may have unusable predicted stop geometry.
    # Repeated unknown perception cannot become a clear-light release.
    for tick in range(15, 35):
      plan = self.owner.step(frame(tick, horizon_m=None, road_curvature=None,
                                   light=False, perception_available=False), self.tune)
      self.assertTrue(plan.forcing)
      self.assertAlmostEqual(plan.tracked_distance_m, max(0., previous.tracked_distance_m - .5))
      assert plan.speed_ceiling_mps is not None
      assert previous.speed_ceiling_mps is not None
      self.assertLessEqual(plan.speed_ceiling_mps, previous.speed_ceiling_mps)
      previous = plan
    held = self.owner.step(frame(35, speed_mps=0., standstill=True, horizon_m=None,
                                 road_curvature=None, light=False, perception_available=False), self.tune)
    self.assertTrue(held.should_stop)
    for tick in range(36, 75):
      self.assertTrue(self.owner.step(frame(tick, speed_mps=-1e-44, standstill=True, horizon_m=None,
                                          road_curvature=None, light=False, perception_available=False), self.tune).should_stop)
    expired = self.owner.step(frame(75, speed_mps=0., standstill=True, horizon_m=None,
                                    road_curvature=None, light=False, perception_available=False), self.tune)
    self.assertFalse(expired.forcing)
    self.assertFalse(expired.manual_hold)

  def test_missing_perception_distance_uses_actual_model_interval(self):
    for tick in range(15):
      previous = self.owner.step(frame(tick, horizon_m=30.), self.tune)
    # One skipped 20 Hz tick still carries fresh source authority. Odometry
    # integrates both intervals instead of moving the remembered stop line.
    plan = self.owner.step(frame(16, horizon_m=None, road_curvature=None, perception_available=False), self.tune)
    self.assertTrue(plan.forcing)
    self.assertAlmostEqual(plan.tracked_distance_m, previous.tracked_distance_m - 1.)

  def test_negative_light_with_stopping_path_cannot_release_commitment(self):
    for tick in range(15):
      self.owner.step(frame(tick, horizon_m=30.), self.tune)
    for tick in range(15, 55):
      plan = self.owner.step(frame(tick, horizon_m=30., light=False, raw_model_stopped=True), self.tune)
      self.assertTrue(plan.forcing)
    # It is not necessary to reach standstill after a qualified reopened path.
    for tick in range(55, 66):
      plan = self.owner.step(frame(tick, horizon_m=190., light=False), self.tune)
    self.assertFalse(plan.forcing)

  def test_unknown_perception_never_acquires_and_driver_release_still_works(self):
    for tick in range(20):
      plan = self.owner.step(frame(tick, horizon_m=None, road_curvature=None, perception_available=False), self.tune)
      self.assertFalse(plan.forcing)
      self.assertIsNone(plan.speed_ceiling_mps)
    for action in ('pedal_override', 'resume_requested'):
      self.owner.reset()
      for tick in range(15):
        self.owner.step(frame(tick), self.tune)
      plan = self.owner.step(frame(15, horizon_m=None, road_curvature=None, perception_available=False,
                                  **{action: True}), self.tune)
      self.assertFalse(plan.forcing)
      self.assertIsNone(plan.speed_ceiling_mps)

  def test_standstill_hold_expires_after_two_seconds_without_rearming(self):
    for tick in range(40):
      plan = self.owner.step(frame(tick, speed_mps=0., horizon_m=30., raw_model_stopped=True, standstill=True), self.tune)
      self.assertTrue(plan.forcing)
      self.assertTrue(plan.should_stop)
      self.assertTrue(plan.manual_hold)
      self.assertFalse(plan.sign_hold)  # not a sign: no stop-sign banner
    for tick in range(40, 240):
      plan = self.owner.step(frame(tick, speed_mps=0., horizon_m=30., raw_model_stopped=True, standstill=True), self.tune)
      self.assertFalse(plan.forcing)
      self.assertFalse(plan.should_stop)
      self.assertFalse(plan.manual_hold)

  def test_moving_stop_hold_expires_after_two_seconds(self):
    for tick in range(15):
      self.owner.step(frame(tick, horizon_m=30.), self.tune)
    for tick in range(15, 55):
      plan = self.owner.step(frame(tick, speed_mps=0., horizon_m=30., standstill=True), self.tune)
      self.assertTrue(plan.manual_hold)
    plan = self.owner.step(frame(55, speed_mps=0., horizon_m=30., standstill=True), self.tune)
    self.assertFalse(plan.forcing)
    self.assertFalse(plan.should_stop)

  def test_standstill_hold_releases_after_open_scene_dwell(self):
    self.assertTrue(self.owner.step(frame(0, speed_mps=0., horizon_m=30., raw_model_stopped=True,
                                         standstill=True), self.tune).manual_hold)
    for tick in range(1, 16):
      plan = self.owner.step(frame(tick, speed_mps=0., horizon_m=190., light=False, standstill=True), self.tune)
      self.assertTrue(plan.manual_hold)
    plan = self.owner.step(frame(16, speed_mps=0., horizon_m=190., light=False, standstill=True), self.tune)
    self.assertFalse(plan.manual_hold)
    self.assertFalse(plan.forcing)
    self.assertFalse(plan.should_stop)

  def test_manual_hold_survives_roll_until_each_driver_action(self):
    for action in ('resume_requested', 'pedal_override'):
      self.owner.reset()
      held = self.owner.step(frame(0, speed_mps=0., horizon_m=30., raw_model_stopped=True, standstill=True), self.tune)
      self.assertTrue(held.manual_hold)
      for tick in range(1, 31):
        plan = self.owner.step(frame(tick, speed_mps=.01, horizon_m=30., raw_model_stopped=True, standstill=False), self.tune)
        self.assertTrue(plan.manual_hold)
        self.assertEqual(plan.speed_ceiling_mps, 0.)
      release = self.owner.step(frame(31, speed_mps=0., horizon_m=30., raw_model_stopped=True, standstill=True,
                                     **{action: True}), self.tune)
      self.assertFalse(release.manual_hold)
      self.assertFalse(release.forcing)
      self.assertFalse(release.should_stop)

  def test_dashboard_sign_arms_only_slow_and_with_model_agreement(self):
    for changes, armed in (({}, True), ({'speed_mps': 18.5}, False), ({'horizon_m': 60.}, False),
                           ({'tracking_lead': True}, False)):
      with self.subTest(changes=changes):
        self.owner.reset()
        for tick in range(6):
          plan = self.owner.step(frame(tick, **{'speed_mps': 8., 'horizon_m': 45., 'light': False, 'sign': True, **changes}),
                                 self.tune)
        self.assertEqual(plan.forcing, armed)
        if armed:
          self.assertLessEqual(plan.tracked_distance_m, 27.)

  def test_dashboard_sign_hold_waits_for_each_driver_action(self):
    for action in ('pedal_override', 'resume_requested'):
      with self.subTest(action=action):
        self.owner.reset()
        for tick in range(15):
          self.owner.step(frame(tick, speed_mps=8., horizon_m=45., light=False, sign=True), self.tune)
        for tick in range(15, 415):
          plan = self.owner.step(frame(tick, speed_mps=0., horizon_m=190., light=False, standstill=True), self.tune)
          self.assertTrue(plan.manual_hold)
          self.assertTrue(plan.sign_hold)
          self.assertTrue(plan.should_stop)
        released = self.owner.step(frame(415, speed_mps=0., horizon_m=190., light=False, standstill=True,
                                         **{action: True}), self.tune)
        self.assertFalse(released.manual_hold)
        self.assertFalse(released.sign_hold)
        # RES at the sign opens the planner's RES launch for that press; the gas does not need one
        self.assertEqual(released.sign_resume_ns > 0, action == 'resume_requested')
        self.assertFalse(released.forcing)
        for tick in range(416, 600):
          plan = self.owner.step(frame(tick, speed_mps=0., horizon_m=190., light=False, standstill=True), self.tune)
          self.assertFalse(plan.forcing)

  def test_odometry_ceiling_bounds_reopened_model(self):
    for tick in range(15):
      self.owner.step(frame(tick), self.tune)
    cap = self.owner.distance_cap
    plan = self.owner.step(frame(15, horizon_m=190.), self.tune)
    self.assertAlmostEqual(self.owner.distance_cap, cap - .5)
    self.assertLessEqual(plan.tracked_distance_m, cap - .5 + 15)

  def test_offset_and_handoff_keep_native_should_stop(self):
    for offset in (-20, 0, 20):
      with self.subTest(offset=offset):
        self.owner.reset()
        for tick in range(15):
          plan = self.owner.step(frame(tick, horizon_m=12.), self.tune, offset)
        expected = max(0., plan.tracked_distance_m + offset * .3048 - 6)
        assert plan.speed_ceiling_mps is not None
        self.assertAlmostEqual(plan.speed_ceiling_mps, math.sqrt(1.3 * expected))
        assert plan.speed_ceiling_mps is not None
        self.assertEqual(plan.should_stop, plan.speed_ceiling_mps <= .5)

  def test_current_platform_rules(self):
    self.assertEqual(vehicle_tune('TOYOTA_CAMRY_TSS2').handoff_m, 4.5)
    self.assertEqual(vehicle_tune('TOYOTA_CAMRY_TSS2').distance_bias_m, 6.)
    self.assertEqual(vehicle_tune('HYUNDAI_ELANTRA_2021').lead_veto_m, 90.)
    self.assertEqual(vehicle_tune('HYUNDAI_ELANTRA_2021').jerk_scale, .8)
    santa_fe = vehicle_tune('HYUNDAI_SANTA_FE_2022')
    for tick in range(15):
      self.owner.step(frame(tick), santa_fe)
    for tick in range(15, 35):
      plan = self.owner.step(frame(tick, speed_mps=2., light=False, horizon_m=30.), santa_fe)
      self.assertTrue(plan.forcing)

  def test_old_duplicate_gap_and_disabled_clear_owner(self):
    for defect in ('duplicate', 'gap', 'disabled'):
      self.owner.reset()
      for tick in range(15):
        self.owner.step(frame(tick), self.tune)
      value = frame(14 if defect == 'duplicate' else 20 if defect == 'gap' else 15,
                    enabled=defect != 'disabled')
      self.assertFalse(self.owner.step(value, self.tune).forcing)
      self.assertFalse(self.owner.forcing)

  def test_resume_override_is_only_for_a_previous_hold_and_ends_at_speed_lead_or_timeout(self):
    for cause in ('speed', 'lead', 'tracked', 'timeout'):
      with self.subTest(cause=cause):
        self.owner.reset()
        held = frame(0, speed_mps=0., horizon_m=30., standstill=True, raw_model_stopped=True)
        self.owner.step(held, self.tune)
        self.assertTrue(self.owner.step(replace(held, model_ns=BASE + TICK, resume_requested=True), self.tune).resume_override)
        for tick in range(2, 123 if cause == 'timeout' else 3):
          changes = {'speed': {'speed_mps': 2.}, 'lead': {'lead_present': True},
                     'tracked': {'tracking_lead': True}, 'timeout': {}}[cause]
          result = self.owner.step(replace(held, model_ns=BASE + tick * TICK, **changes), self.tune)
        self.assertFalse(result.resume_override)
    self.owner.reset()
    first = self.owner.step(frame(0, speed_mps=0., horizon_m=30., standstill=True, raw_model_stopped=True, resume_requested=True), self.tune)
    self.assertFalse(first.resume_override)

  def _sign_hold_released(self):
    """a stop-sign hold ended by RES; the frame after it"""
    self.owner.reset()
    for tick in range(15):
      self.owner.step(frame(tick, speed_mps=8., horizon_m=45., sign=True), self.tune)
    held = frame(15, speed_mps=0., horizon_m=30., standstill=True, raw_model_stopped=True)
    self.assertTrue(self.owner.step(held, self.tune).sign_hold)
    first = self.owner.step(replace(held, model_ns=BASE + 16 * TICK, resume_requested=True), self.tune)
    self.assertGreater(first.sign_resume_ns, 0)
    return held, first.sign_resume_ns

  def test_res_again_at_the_same_stop_is_a_new_resume(self):
    # route 37 (2026-12-16) t=164.5: the first RES had ended the hold, the second did nothing
    for wait in (20, 200):  # within the first RES's 6 s window, and after it
      held, first = self._sign_hold_released()
      for tick in range(17, 17 + wait):
        self.owner.step(replace(held, model_ns=BASE + tick * TICK), self.tune)
      again = self.owner.step(replace(held, model_ns=BASE + (17 + wait) * TICK, resume_requested=True), self.tune)
      self.assertGreater(again.sign_resume_ns, first)
      self.assertFalse(again.forcing)

  def test_res_again_keeps_the_same_sign_from_stopping_the_launch(self):
    # review: RES at 0 s and 8 s, the sign still seen: it forced a stop again 10 s after the first, the car in the junction
    held, _ = self._sign_hold_released()
    for tick in range(17, 176):
      self.owner.step(replace(held, model_ns=BASE + tick * TICK, sign=True), self.tune)
    self.owner.step(replace(held, model_ns=BASE + 176 * TICK, sign=True, resume_requested=True), self.tune)
    for tick in range(177, 370):
      plan = self.owner.step(frame(tick, speed_mps=1.5, horizon_m=30., sign=True), self.tune)
      self.assertFalse(plan.forcing)

  def test_res_again_is_nothing_once_the_car_moved_or_the_gas_or_a_reset(self):
    for change in ({'standstill': False, 'speed_mps': .5}, {'pedal_override': True}, {'enabled': False}):
      held, first = self._sign_hold_released()
      self.owner.step(replace(held, model_ns=BASE + 17 * TICK, **change), self.tune)
      again = self.owner.step(replace(held, model_ns=BASE + 18 * TICK, resume_requested=True), self.tune)
      self.assertIn(again.sign_resume_ns, (0, first))

  def test_a_lead_does_not_close_a_sign_resume(self):
    # whether it holds the launch back is the planner's resume_launch to say
    for change in ({'lead_present': True}, {'tracking_lead': True}):
      held, first = self._sign_hold_released()
      plan = self.owner.step(replace(held, model_ns=BASE + 17 * TICK, **change), self.tune)
      self.assertEqual(plan.sign_resume_ns, first)

  def test_latched_sign_survives_light_and_sign_dropout(self):
    for tick in range(15):
      self.owner.step(frame(tick, speed_mps=8., horizon_m=45., sign=True), self.tune)
    self.assertTrue(self.owner.sign_confirmed)
    for tick in range(15, 45):
      plan = self.owner.step(frame(tick, speed_mps=1., horizon_m=190., light=False), self.tune)
      self.assertTrue(plan.forcing)

  def test_sign_seed_never_moves_the_stop_farther(self):
    for tick in range(50):
      previous = self.owner.step(frame(tick, speed_mps=8., horizon_m=45., sign=True), self.tune)
    self.assertLess(previous.tracked_distance_m, 20.)
    plan = self.owner.step(frame(50, speed_mps=8., horizon_m=20., sign=True), self.tune)
    self.assertLessEqual(plan.tracked_distance_m, previous.tracked_distance_m)

  def test_sign_latches_and_seeds_over_long_path_once_light_committed(self):
    for tick in range(15):
      plan = self.owner.step(frame(tick, horizon_m=60.), self.tune)
    self.assertTrue(plan.forcing)
    self.assertGreater(plan.tracked_distance_m, 50.)
    plan = self.owner.step(frame(15, horizon_m=60., sign=True), self.tune)
    self.assertTrue(self.owner.sign_confirmed)
    self.assertLessEqual(plan.tracked_distance_m, 27.)
    plan = self.owner.step(frame(16, horizon_m=60., light=False), self.tune)
    self.assertLess(plan.tracked_distance_m, 27.)

  def test_long_path_sign_needing_a_hard_stop_is_ignored(self):
    for tick in range(15):
      plan = self.owner.step(frame(tick, speed_mps=13., horizon_m=90.), self.tune)
    self.assertTrue(plan.forcing)
    for tick in range(15, 55):
      plan = self.owner.step(frame(tick, speed_mps=13., horizon_m=90., sign=True, dashboard_sign=True), self.tune)
      self.assertFalse(self.owner.sign_confirmed)
      self.assertGreater(plan.tracked_distance_m, 50.)

  def test_long_path_sign_alone_does_not_commit(self):
    for tick in range(20):
      plan = self.owner.step(frame(tick, horizon_m=60., light=False, sign=True), self.tune)
    self.assertFalse(plan.forcing)
    self.assertFalse(self.owner.sign_confirmed)

  def _slowing(self, tick, **changes):
    # route 2d t=146: 17 mph, braking -1.4, camera range 16 m to the STOP, model path 52-61 m (past 50 m but short of
    # holding speed), Mazda actuator delay 0.5 s: stopping at the sign takes ~2.6 m/s2
    base = {'speed_mps': 7.6, 'horizon_m': 60., 'light': False, 'sign': True, 'vision_distance_m': 15.9,
            'acceleration_mps2': -1.44, 'actuator_delay_s': .5}
    base.update(changes)
    return frame(tick, **base)

  def test_slowing_car_commits_a_ranged_sign_over_long_path(self):
    for tick in range(15):
      plan = self.owner.step(self._slowing(tick), self.tune)
    self.assertTrue(plan.forcing)
    self.assertTrue(self.owner.sign_confirmed)

  def test_long_path_ranged_sign_needs_slowing_and_a_firm_but_normal_stop(self):
    for changes in ({'acceleration_mps2': 0.}, {'acceleration_mps2': -.4}, {'acceleration_mps2': None},
                    {'vision_distance_m': None}, {'actuator_delay_s': None}, {'actuator_delay_s': 2.},
                    {'vision_distance_m': 12.},  # ~3.9 m/s2 after the delay: too hard
                    {'horizon_m': 80.},  # the model's path is as long as holding speed: the model is not slowing
                    {'speed_mps': 18.},  # 40 mph
                    {'vision_distance_m': -1., 'speed_mps': 2.}):  # already past the sign
      with self.subTest(changes=changes):
        self.owner.reset()
        for tick in range(15):
          plan = self.owner.step(self._slowing(tick, **changes), self.tune)
          self.assertFalse(plan.forcing)
          self.assertFalse(self.owner.sign_confirmed)

  def test_long_path_ranged_sign_keeps_lead_curve_and_override_vetoes(self):
    for changes in ({'lead_present': True, 'lead_distance_m': 10., 'lead_speed_mps': 4.}, {'tracking_lead': True},
                    {'driving_in_curve': True}, {'override': True}):
      with self.subTest(changes=changes):
        self.owner.reset()
        if changes.pop('override', False):
          self.owner.override_until_ns = BASE + 100 * TICK  # 10 s after the driver released a hold with gas or RES
        for tick in range(15):
          plan = self.owner.step(self._slowing(tick, **changes), self.tune)
          self.assertFalse(plan.forcing)

  def test_long_path_ranged_sign_stop_holds_until_the_driver_after_the_sign_drops(self):
    for tick in range(15):
      plan = self.owner.step(self._slowing(tick), self.tune)
    self.assertTrue(plan.forcing)
    for tick in range(15, 30):  # sign out of view, the car still rolling toward it
      plan = self.owner.step(frame(tick, speed_mps=3., horizon_m=60., light=False), self.tune)
      self.assertTrue(plan.forcing)
    for tick in range(30, 100):  # stopped: held past the 2 s unclassified hold
      plan = self.owner.step(frame(tick, speed_mps=0., horizon_m=60., light=False, standstill=True), self.tune)
      self.assertTrue(plan.should_stop)
    self.assertEqual(self.owner.standstill_reason, 'sign')
    plan = self.owner.step(frame(100, speed_mps=0., horizon_m=60., light=False, standstill=True, pedal_override=True), self.tune)
    self.assertFalse(plan.forcing)

  def test_vision_distance_replaces_assumed_sign_distance(self):
    for tick in range(15):
      plan = self.owner.step(frame(tick, horizon_m=60.), self.tune)
    plan = self.owner.step(frame(15, horizon_m=60., sign=True, vision_distance_m=35.), self.tune)
    self.assertTrue(self.owner.sign_confirmed)
    self.assertAlmostEqual(plan.tracked_distance_m, 35.)
    plan = self.owner.step(frame(16, horizon_m=60., sign=True), self.tune)
    self.assertAlmostEqual(plan.tracked_distance_m, 34.5)
    plan = self.owner.step(frame(17, horizon_m=60., sign=True, vision_distance_m=31.), self.tune)
    self.assertAlmostEqual(plan.tracked_distance_m, 32.5)

  def test_dashboard_and_vision_distances_are_averaged(self):
    for tick in range(15):
      self.owner.step(frame(tick, horizon_m=60.), self.tune)
    plan = self.owner.step(frame(15, horizon_m=60., sign=True, dashboard_sign=True), self.tune)
    self.assertAlmostEqual(plan.tracked_distance_m, 27.)
    plan = self.owner.step(frame(16, horizon_m=60., sign=True, dashboard_sign=True, vision_distance_m=35.), self.tune)
    self.assertAlmostEqual(plan.tracked_distance_m, (26.5 + 35.) / 2)

  def test_sign_distance_expires_without_evidence_and_never_jumps_back(self):
    for tick in range(15):
      self.owner.step(frame(tick, horizon_m=60.), self.tune)
    self.owner.step(frame(15, horizon_m=60., sign=True, vision_distance_m=30.), self.tune)
    for tick in range(16, 70):
      plan = self.owner.step(frame(tick, speed_mps=4., horizon_m=60., light=True), self.tune)
      self.assertLess(plan.tracked_distance_m, 30.)
    self.assertIsNone(self.owner.vision_distance)

  def queue_behind_lead(self, sign=True):
    for tick in range(10):
      plan = self.owner.step(frame(tick, speed_mps=8., horizon_m=45., light=False, sign=sign, lead_present=True,
                                   lead_distance_m=20., lead_speed_mps=0.), self.tune)
      self.assertFalse(plan.forcing)
    for tick in range(10, 30):
      plan = self.owner.step(frame(tick, speed_mps=0., horizon_m=5., light=False, standstill=True, lead_present=True,
                                   lead_distance_m=5., lead_speed_mps=0.), self.tune)
      self.assertFalse(plan.forcing)

  def test_sign_behind_stopped_lead_stops_at_line_after_lead_leaves(self):
    self.queue_behind_lead()
    self.assertAlmostEqual(self.owner.queue_line, 9.5)
    for tick in range(30, 35):
      plan = self.owner.step(frame(tick, speed_mps=0., horizon_m=12., light=False, standstill=True, lead_present=True,
                                   lead_distance_m=7., lead_speed_mps=3.), self.tune)
      self.assertFalse(plan.forcing)
    for tick in range(35, 45):
      plan = self.owner.step(frame(tick, speed_mps=1., horizon_m=15., light=False), self.tune)
    self.assertTrue(plan.forcing)
    self.assertTrue(self.owner.sign_confirmed)
    self.assertAlmostEqual(plan.tracked_distance_m, 9.5 - 10 * .05)
    for tick in range(45, 100):
      plan = self.owner.step(frame(tick, speed_mps=0., horizon_m=15., light=False, standstill=True), self.tune)
      self.assertTrue(plan.manual_hold)
    released = self.owner.step(frame(100, speed_mps=0., horizon_m=15., light=False, standstill=True,
                                     pedal_override=True), self.tune)
    self.assertFalse(released.manual_hold)
    self.assertIsNone(self.owner.queue_line)

  def test_lead_stop_without_sign_is_not_remembered(self):
    self.queue_behind_lead(sign=False)
    self.assertIsNone(self.owner.queue_line)
    for tick in range(30, 50):
      plan = self.owner.step(frame(tick, speed_mps=1., horizon_m=15., light=False), self.tune)
      self.assertFalse(plan.forcing)

  def test_lead_moving_up_the_queue_is_followed_not_stopped_for(self):
    self.queue_behind_lead()
    for tick in range(30, 60):
      plan = self.owner.step(frame(tick, speed_mps=1., horizon_m=15., light=False, lead_present=True,
                                   lead_distance_m=6., lead_speed_mps=1.5), self.tune)
      self.assertFalse(plan.forcing)
    plan = self.owner.step(frame(60, speed_mps=0., horizon_m=5., light=False, standstill=True, lead_present=True,
                                 lead_distance_m=4., lead_speed_mps=0.), self.tune)
    self.assertFalse(plan.forcing)
    self.assertAlmostEqual(self.owner.queue_line, 8.5)

  def test_lead_just_past_the_line_is_followed_not_stopped_for(self):
    # fork: QUEUE_CLEAR_M coverage, a lead inside 5 m past the line may still be moving up the queue
    self.queue_behind_lead()
    for tick in range(30, 60):
      plan = self.owner.step(frame(tick, speed_mps=1., horizon_m=15., light=False, lead_present=True,
                                   lead_distance_m=12., lead_speed_mps=1.5), self.tune)
      self.assertFalse(plan.forcing)

  def test_driver_gas_while_queued_forgets_the_sign(self):
    self.queue_behind_lead()
    self.owner.step(frame(30, speed_mps=0., horizon_m=5., light=False, standstill=True, pedal_override=True), self.tune)
    self.assertIsNone(self.owner.queue_line)
    for tick in range(31, 50):
      plan = self.owner.step(frame(tick, speed_mps=1., horizon_m=15., light=False), self.tune)
      self.assertFalse(plan.forcing)

  def test_queue_line_ignored_while_model_drives_on(self):
    # fork: route 19 t=424, a signal turned green; the model's path ran to 98 m and the queue line forced 0 mph
    self.queue_behind_lead()
    for tick in range(30, 60):
      plan = self.owner.step(frame(tick, speed_mps=1. + .1 * (tick - 30), horizon_m=98., light=False), self.tune)
      self.assertFalse(plan.forcing)
      self.assertIsNone(plan.speed_ceiling_mps)

  def test_queue_stop_released_when_model_shows_clear_road(self):
    self.queue_behind_lead()
    for tick in range(30, 40):
      plan = self.owner.step(frame(tick, speed_mps=1., horizon_m=15., light=False), self.tune)
    self.assertTrue(plan.forcing)
    for tick in range(40, 51):
      plan = self.owner.step(frame(tick, speed_mps=1., horizon_m=98., light=False), self.tune)
      self.assertEqual(plan.forcing, tick < 50)
    self.assertIsNone(self.owner.queue_line)
    for tick in range(51, 80):
      plan = self.owner.step(frame(tick, speed_mps=1., horizon_m=98., light=False), self.tune)
      self.assertFalse(plan.forcing)

  def test_queue_stop_kept_while_model_should_stop(self):
    self.queue_behind_lead()
    for tick in range(30, 60):
      plan = self.owner.step(frame(tick, speed_mps=1., horizon_m=98., light=False, model_should_stop=True), self.tune)
    self.assertTrue(plan.forcing)

  def test_queue_stop_kept_once_the_sign_is_seen_again(self):
    self.queue_behind_lead()
    for tick in range(30, 40):
      plan = self.owner.step(frame(tick, speed_mps=1., horizon_m=15., light=False), self.tune)
    self.assertTrue(plan.forcing)
    self.owner.step(frame(40, speed_mps=1., horizon_m=15., light=False, sign=True), self.tune)
    for tick in range(41, 70):
      plan = self.owner.step(frame(tick, speed_mps=1., horizon_m=98., light=False), self.tune)
    self.assertTrue(plan.forcing)

  def test_queue_stop_held_at_standstill_not_released_by_clear_road(self):
    self.queue_behind_lead()
    for tick in range(30, 40):
      plan = self.owner.step(frame(tick, speed_mps=1., horizon_m=15., light=False), self.tune)
    self.assertTrue(plan.forcing)
    for tick in range(40, 80):
      plan = self.owner.step(frame(tick, speed_mps=0., horizon_m=98., light=False, standstill=True), self.tune)
      self.assertTrue(plan.manual_hold)

  def test_sign_stop_not_released_by_clear_road(self):
    for tick in range(20):
      plan = self.owner.step(frame(tick, speed_mps=8., horizon_m=45., light=False, sign=True), self.tune)
    self.assertTrue(plan.forcing)
    for tick in range(20, 60):
      plan = self.owner.step(frame(tick, speed_mps=8., horizon_m=98., light=False), self.tune)
      self.assertTrue(plan.forcing)

  def test_positive_offset_keeps_stop_target_until_native_stop(self):
    for tick in range(40):
      plan = self.owner.step(frame(tick, horizon_m=12.), self.tune, 8)
      if plan.forcing:
        self.assertTrue(plan.should_stop or plan.obstacle_m is not None)
    self.assertTrue(plan.should_stop)


if __name__ == '__main__':
  unittest.main()
