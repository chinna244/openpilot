"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import random
import time

import pytest

from openpilot.common.parameterized import parameterized

from openpilot.cereal import custom
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import LIMIT_MAX_MAP_DATA_AGE

from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver, ALL_SOURCES, CAR_LIMIT_MIN, \
  LAST_LIMIT_SETTLE, NEW_MAP_WAIT_S, AHEAD_RAISE_S, AHEAD_TAKE_PAST_M, AHEAD_FAR_M, AHEAD_VANISH_S, DROPOUT_HOLD_MAX_M, \
  SCHOOL_CAR_MAX, SCHOOL_BLANK_M, REACHED_LEFT_M, MAP_SETTLE_S, STRETCH_PROMPT_S, CARD_LEFT_MAX_AGE
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Policy, OffsetType
from openpilot.common.test import OpenpilotTestCase

SpeedLimitSource = custom.LongitudinalPlanSP.SpeedLimit.Source


@pytest.fixture(autouse=True)
def _gps_service(mocker):
  # these tests feed 'gpsLocation'; the resolver picks its service from UbloxAvailable in the machine's real params
  mocker.patch('openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver.get_gps_location_service',
               return_value='gpsLocation')


def create_mock(properties, mocker):
  mock = mocker.MagicMock()
  for _property, value in properties.items():
    setattr(mock, _property, value)
  return mock


def setup_sm_mock(mocker, car_min=CAR_LIMIT_MIN):
  cruise_speed_limit = random.uniform(car_min, 120)
  live_map_data_limit = random.uniform(0, 120)

  car_state = create_mock({
    'gasPressed': False,
    'brakePressed': False,
    'standstill': False,
  }, mocker)
  car_state_sp = create_mock({
    'speedLimit': cruise_speed_limit,
  }, mocker)
  live_map_data = create_mock({
    'speedLimit': live_map_data_limit,
    'speedLimitValid': True,
    'speedLimitAhead': 0.,
    'speedLimitAheadValid': 0.,
    'speedLimitAheadDistance': 0.,
  }, mocker)
  gps_data = create_mock({
    'hasFix': True,
  }, mocker)
  vision = create_mock({
    'speedLimit': 0.,
  }, mocker)
  sm_mock = mocker.MagicMock()
  sm_mock.__getitem__.side_effect = lambda key: {
    'carState': car_state,
    'liveMapDataSP': live_map_data,
    'carStateSP': car_state_sp,
    'gpsLocation': gps_data,
    'customReserved11': vision,
    'customReserved12': create_mock({'cardLimitLeft': -1.}, mocker),
  }[key]
  sm_mock.logMonoTime = {'gpsLocation': int(time.monotonic() * 1e9), 'liveMapDataSP': int(time.monotonic() * 1e9),
                         'customReserved11': int(time.monotonic() * 1e9), 'customReserved12': int(time.monotonic() * 1e9)}
  return sm_mock


parametrized_policies = parameterized.expand(
  [
    (Policy.car_state_only, 'carStateSP', SpeedLimitSource.car),
    (Policy.car_state_priority, 'carStateSP', SpeedLimitSource.car),
    (Policy.map_data_only, 'liveMapDataSP', SpeedLimitSource.map),
    (Policy.map_data_priority, 'liveMapDataSP', SpeedLimitSource.map),
  ],
  names=["policy", "sm_key", "function_key"]
)


def resolver_class():
  return SpeedLimitResolver


class TestSpeedLimitResolverValidation(OpenpilotTestCase):

  @parameterized.expand(list(Policy), names=["policy"])
  def test_initial_state(self, resolver_class, policy):
    resolver = resolver_class()
    resolver.policy = policy
    for source in ALL_SOURCES:
      if source in resolver.limit_solutions:
        assert resolver.limit_solutions[source] == 0.
        assert resolver.distance_solutions[source] == 0.

  @parametrized_policies
  def test_resolver(self, resolver_class, policy, sm_key, function_key, mocker):
    resolver = resolver_class()
    resolver.policy = policy
    # car first sets a car reading of a school zone's 20 under a map 25+ aside (TestSpeedLimitResolverCarFirst)
    sm_mock = setup_sm_mock(mocker, SCHOOL_CAR_MAX + .5 if policy == Policy.car_state_priority else CAR_LIMIT_MIN)
    source_speed_limit = sm_mock[sm_key].speedLimit

    # Assert the resolver
    resolver.update(source_speed_limit, sm_mock)
    assert resolver.speed_limit == source_speed_limit
    assert resolver.source == ALL_SOURCES[function_key]

  def test_update_params_sanitizes_out_of_range_values(self, resolver_class, mocker):
    # review 2026-11-30: start sanitized these, the periodic re-read did not, and Policy(99) raised in plannerd
    resolver = resolver_class()
    real_get = resolver.params.get
    bad = {"SpeedLimitPolicy": 99, "SpeedLimitOffsetType": 99,  # a params file written outside Params.put's checks
           "SpeedLimitOffsetTier1": 100, "SpeedLimitOffsetTier2": -100, "SpeedLimitOffsetTier3": -10}
    mocker.patch.object(resolver.params, "get", side_effect=lambda k, *a, **kw: bad[k] if k in bad else real_get(k, *a, **kw))
    mocker.patch.object(resolver.params, "put")
    resolver.frame = 0
    resolver.update_params()
    assert Policy.min().value <= resolver.policy <= Policy.max().value
    assert OffsetType.min().value <= resolver.offset_type <= OffsetType.max().value
    assert resolver.tier_offsets[:3] == [30, -30, -10]  # the app's range: a typo cannot lift the cap 100 over the sign
    resolver.update(10., setup_sm_mock(mocker))  # no exception

  def test_resolver_combined(self, resolver_class, mocker):
    resolver = resolver_class()
    resolver.policy = Policy.combined
    sm_mock = setup_sm_mock(mocker)
    map_speed_limit = sm_mock['liveMapDataSP'].speedLimit

    # Assert the resolver: the map before the car, once its limit is past the new-map wait (the car contradicts it)
    resolver.update_params = lambda: None
    for _ in range(int(NEW_MAP_WAIT_S / DT_MDL) + 1):
      resolver.update(map_speed_limit, sm_mock)
    assert resolver.speed_limit == map_speed_limit
    assert resolver.source == SpeedLimitSource.map

  @parametrized_policies
  def test_parser(self, resolver_class, policy, sm_key, function_key, mocker):
    resolver = resolver_class()
    resolver.policy = policy
    sm_mock = setup_sm_mock(mocker)
    source_speed_limit = sm_mock[sm_key].speedLimit

    # Assert the parsing
    resolver.update(source_speed_limit, sm_mock)
    assert resolver.limit_solutions[ALL_SOURCES[function_key]] == source_speed_limit
    assert resolver.distance_solutions[ALL_SOURCES[function_key]] == 0.

  @parameterized.expand(list(Policy), names=["policy"])
  def test_resolve_interaction_in_update(self, resolver_class, policy, mocker):
    v_ego = 50
    resolver = resolver_class()
    resolver.policy = policy

    sm_mock = setup_sm_mock(mocker)
    resolver.update(v_ego, sm_mock)

    # After resolution
    assert resolver.speed_limit is not None
    assert resolver.distance is not None
    assert resolver.source is not None

  @parameterized.expand(list(Policy), names=["policy"])
  def test_old_map_data_ignored(self, resolver_class, policy, mocker):
    resolver = resolver_class()
    resolver.policy = policy
    sm_mock = mocker.MagicMock()
    sm_mock['gpsLocation'].hasFix = True
    sm_mock.logMonoTime = {'gpsLocation': int((time.monotonic() - 2 * LIMIT_MAX_MAP_DATA_AGE) * 1e9)}
    resolver._get_from_map_data(sm_mock)
    assert resolver.limit_solutions[SpeedLimitSource.map] == 0.
    assert resolver.distance_solutions[SpeedLimitSource.map] == 0.


MPH = 0.44704


def gps_sm(mocker, car_limit, map_limit, has_fix=True, fix_age=0., ahead_limit=0., ahead_distance=0., map_age=0., vision=0.,
           card=(0., -1., 0.)):
  """carStateSP, liveMapDataSP and gpsLocation as the resolver reads them; fix_age: seconds since the GPS message
  was logged, on the monotonic clock (negative: logged in the future); map_age: the same for liveMapDataSP;
  card: customReserved12's (cardLimit mph, cardLimitLeft m, cardLimitNext mph)."""
  car_state_sp = create_mock({'speedLimit': car_limit}, mocker)
  live_map_data = create_mock({
    'speedLimit': map_limit,
    'speedLimitValid': map_limit > 0.,
    'speedLimitAhead': ahead_limit,
    'speedLimitAheadValid': ahead_limit > 0.,
    'speedLimitAheadDistance': ahead_distance,
  }, mocker)
  gps_data = create_mock({'hasFix': has_fix}, mocker)
  sm_mock = mocker.MagicMock()
  sm_mock.__getitem__.side_effect = lambda key: {
    'carStateSP': car_state_sp,
    'liveMapDataSP': live_map_data,
    'gpsLocation': gps_data,
    'customReserved11': create_mock({'speedLimit': vision}, mocker),
    'customReserved12': create_mock({'cardLimit': card[0], 'cardLimitLeft': card[1], 'cardLimitNext': card[2]}, mocker),
  }[key]
  sm_mock.logMonoTime = {'gpsLocation': int((time.monotonic() - fix_age) * 1e9),
                         'liveMapDataSP': int((time.monotonic() - map_age) * 1e9),
                         'customReserved11': int(time.monotonic() * 1e9), 'customReserved12': int(time.monotonic() * 1e9)}
  return sm_mock


def seen_ahead(resolver, mocker, v, *args, ahead_distance=0., map_age=0., **kw):
  """mapd showed the same limit ahead one message (1 s) earlier, from 1 s of driving further back: a limit ahead counts
  only once mapd has kept it (AHEAD_TRACK_S)."""
  resolver.update(v, gps_sm(mocker, *args, ahead_distance=ahead_distance + v * 1., map_age=map_age + 1., **kw))


MAP_POLICIES = [Policy.map_data_only, Policy.map_data_priority, Policy.combined]
UNUSABLE_FIXES = [
  ("no_fix", False, 0.),
  ("stale_fix", True, 2 * LIMIT_MAX_MAP_DATA_AGE),
  ("future_fix", True, -5.),
]


class TestSpeedLimitResolverGpsFix(OpenpilotTestCase):
  """Map limits need a current GPS fix: without one mapd keeps the last road it matched, and that limit must not
  reach the planner (routes 00000152-159: no fix all drive, a stale 30 mph limit capped a 55 mph highway)."""

  @parameterized.expand([(p, n, f, a) for p in MAP_POLICIES for n, f, a in UNUSABLE_FIXES],
                        names=["policy", "case", "has_fix", "fix_age"])
  def test_map_limit_needs_a_current_fix(self, resolver_class, policy, case, has_fix, fix_age, mocker):
    resolver = resolver_class()
    resolver.policy = policy
    resolver.update(20., gps_sm(mocker, 0., 30 * MPH, has_fix=has_fix, fix_age=fix_age))
    assert resolver.limit_solutions[SpeedLimitSource.map] == 0.
    # nothing else to go on: no limit at all, never a low or zero target
    assert resolver.source == SpeedLimitSource.none
    assert resolver.speed_limit == 0. and not resolver.speed_limit_valid
    assert resolver.speed_limit_final == 0.

  @parameterized.expand([(p,) for p in MAP_POLICIES], names=["policy"])
  def test_map_limit_needs_a_current_map_message(self, resolver_class, policy, mocker):
    # plannerd ignores liveMapDataSP liveness, so a mapd that stopped publishing leaves its last limit in the
    # SubMaster; a fresh GPS fix must not make that limit current again
    resolver = resolver_class()
    resolver.policy = policy
    resolver.update(20., gps_sm(mocker, 0., 30 * MPH, fix_age=1., map_age=2 * LIMIT_MAX_MAP_DATA_AGE))
    assert resolver.limit_solutions[SpeedLimitSource.map] == 0.
    assert resolver.source == SpeedLimitSource.none
    assert resolver.speed_limit == 0.

  @parameterized.expand([(p,) for p in MAP_POLICIES], names=["policy"])
  def test_a_current_fix_uses_the_map(self, resolver_class, policy, mocker):
    resolver = resolver_class()
    resolver.policy = policy
    resolver.update(20., gps_sm(mocker, 0., 30 * MPH, fix_age=1.))
    assert resolver.source == SpeedLimitSource.map
    assert resolver.speed_limit == 30 * MPH

  @parameterized.expand([(Policy.combined,), (Policy.map_data_priority,), (Policy.car_state_priority,)], names=["policy"])
  def test_stale_map_limit_falls_back_to_the_car(self, resolver_class, policy, mocker):
    # route 00000159 t232: the car reads 55, mapd still holds 30 from a road left long ago, GPS has no fix
    resolver = resolver_class()
    resolver.policy = policy
    resolver.update(26.8, gps_sm(mocker, 55 * MPH, 30 * MPH, has_fix=False))
    assert resolver.source == SpeedLimitSource.car
    assert resolver.speed_limit == 55 * MPH

  @parameterized.expand([(p,) for p in Policy], names=["policy"])
  def test_a_misread_low_car_limit_is_ignored(self, resolver_class, policy, mocker):
    # route 00000169 t207: the camera read 5 mph, the map had no limit; the assist braked toward 6 mph
    resolver = resolver_class()
    resolver.policy = policy
    resolver.update(6.8, gps_sm(mocker, 5 * MPH, 0.))
    assert resolver.limit_solutions[SpeedLimitSource.car] == 0.
    assert resolver.source == SpeedLimitSource.none
    assert resolver.speed_limit == 0.

  @parameterized.expand([(p,) for p in Policy], names=["policy"])
  def test_a_10_mph_car_limit_still_counts(self, resolver_class, policy, mocker):
    resolver = resolver_class()
    resolver.policy = policy
    resolver.update(6.8, gps_sm(mocker, 10 * MPH, 0.))
    if policy == Policy.map_data_only:
      assert resolver.source == SpeedLimitSource.none
    else:
      assert resolver.source == SpeedLimitSource.car
      assert resolver.speed_limit == 10 * MPH

  def test_car_state_only_ignores_the_map(self, resolver_class, mocker):
    resolver = resolver_class()
    resolver.policy = Policy.car_state_only
    resolver.update(26.8, gps_sm(mocker, 55 * MPH, 30 * MPH, fix_age=1.))
    assert resolver.source == SpeedLimitSource.car
    assert resolver.speed_limit == 55 * MPH

  def test_combined_with_a_current_fix_takes_the_map(self, resolver_class, mocker):
    resolver = resolver_class()
    resolver.policy = Policy.combined
    resolver.update_params = lambda: None
    for _ in range(int(NEW_MAP_WAIT_S / DT_MDL) + 1):
      resolver.update(26.8, gps_sm(mocker, 55 * MPH, 45 * MPH, fix_age=1.))
    assert resolver.source == SpeedLimitSource.map
    assert resolver.speed_limit == 45 * MPH

  def test_distance_to_the_next_limit_counts_from_the_map_message(self, resolver_class, mocker):
    # 20 m/s, a 10 m/s limit 100 m ahead where mapd published 2 s ago: 60 m ahead now, inside the
    # 150 m it takes to slow at LIMIT_ADAPT_ACC, so the next limit applies
    resolver = resolver_class()
    resolver.policy = Policy.map_data_only
    seen_ahead(resolver, mocker, 20., 0., 15., ahead_limit=10., ahead_distance=100., map_age=2.)
    resolver.update(20., gps_sm(mocker, 0., 15., ahead_limit=10., ahead_distance=100., map_age=2.))
    assert resolver.speed_limit == 10.
    assert abs(resolver.distance - 60.) < 0.5

  def test_an_older_fix_does_not_advance_a_current_distance(self, resolver_class, mocker):
    # review: mapd's 200 m is from the localizer's position now; a 9 s old fix (still accepted) took 180 m off
    # and slowed for the 10 m/s limit 50 m before its 150 m braking distance
    resolver = resolver_class()
    resolver.policy = Policy.map_data_only
    resolver.update(20., gps_sm(mocker, 0., 15., fix_age=9., ahead_limit=10., ahead_distance=200.))
    assert resolver.speed_limit == 15.

  @parameterized.expand([(35.,), (29.,)], names=["v_ego"])
  def test_a_higher_limit_ahead_waits_for_its_sign(self, resolver_class, v_ego, mocker):
    # review: at 35 m/s in a 25 m/s zone with 30 m/s 100 m ahead, the higher limit replaced the current one
    # before the sign, and dropping under it brought 25 back: the limit followed the car's speed
    resolver = resolver_class()
    resolver.policy = Policy.map_data_only
    resolver.update(v_ego, gps_sm(mocker, 0., 25., ahead_limit=30., ahead_distance=100.))
    assert resolver.speed_limit == 25.
    assert resolver.distance == 0.

  def test_a_lower_limit_ahead_with_no_current_limit_still_applies(self, resolver_class, mocker):
    resolver = resolver_class()
    resolver.policy = Policy.map_data_only
    seen_ahead(resolver, mocker, 20., 0., 0., ahead_limit=10., ahead_distance=100.)
    resolver.update(20., gps_sm(mocker, 0., 0., ahead_limit=10., ahead_distance=100.))
    assert resolver.speed_limit == 10.

  # the last limit a source dropout falls back to must have held LAST_LIMIT_SETTLE

  def _feed(self, resolver, mocker, car_limit, map_limit, seconds):
    for _ in range(max(1, int(seconds / DT_MDL))):
      resolver.update(10., gps_sm(mocker, car_limit, map_limit))

  def test_a_blip_before_a_dropout_is_not_the_last_limit(self, resolver_class, mocker):
    # route 00000009 220.05 s: map 25 held, the camera read 35 for 0.72 s as the map dropped, then nothing
    resolver = resolver_class()
    resolver.policy = Policy.combined
    self._feed(resolver, mocker, 35 * MPH, 25 * MPH, 10.)
    self._feed(resolver, mocker, 35 * MPH, 0., 0.7)
    assert resolver.speed_limit == 35 * MPH and resolver.speed_limit_last == 35 * MPH  # a live reading still counts at once
    self._feed(resolver, mocker, 0., 0., 1.)
    assert resolver.speed_limit == 0.
    assert resolver.speed_limit_last == 25 * MPH
    assert resolver.speed_limit_final_last == 25 * MPH + resolver.speed_limit_offset

  def test_a_reading_that_held_stays_the_last_limit(self, resolver_class, mocker):
    resolver = resolver_class()
    resolver.policy = Policy.car_state_only
    self._feed(resolver, mocker, 25 * MPH, 0., 10.)
    self._feed(resolver, mocker, 35 * MPH, 0., LAST_LIMIT_SETTLE + 0.1)
    self._feed(resolver, mocker, 0., 0., 5.)
    assert resolver.speed_limit_last == 35 * MPH

  def test_a_short_lower_reading_still_lowers_the_last_limit(self, resolver_class, mocker):
    # it may be a real sign: a short reading never raises the last limit, it may lower it
    resolver = resolver_class()
    resolver.policy = Policy.car_state_only
    self._feed(resolver, mocker, 35 * MPH, 0., 10.)
    self._feed(resolver, mocker, 25 * MPH, 0., 0.7)
    self._feed(resolver, mocker, 0., 0., 1.)
    assert resolver.speed_limit_last == 25 * MPH

  def test_a_blip_with_nothing_held_before_stays(self, resolver_class, mocker):
    resolver = resolver_class()
    resolver.policy = Policy.car_state_only
    self._feed(resolver, mocker, 35 * MPH, 0., 0.5)
    self._feed(resolver, mocker, 0., 0., 1.)
    assert resolver.speed_limit_last == 35 * MPH

  def test_a_new_limit_still_applies_at_once(self, resolver_class, mocker):
    resolver = resolver_class()
    resolver.policy = Policy.car_state_only
    self._feed(resolver, mocker, 35 * MPH, 0., 10.)
    resolver.update(10., gps_sm(mocker, 25 * MPH, 0.))
    assert resolver.speed_limit_last == 25 * MPH

  def test_a_limit_from_before_a_dropout_is_never_brought_back(self, resolver_class, mocker):
    # a stale town 25 must not replace a real 65 seen briefly after minutes with no limit
    resolver = resolver_class()
    resolver.policy = Policy.car_state_only
    self._feed(resolver, mocker, 25 * MPH, 0., 60.)
    self._feed(resolver, mocker, 0., 0., 300.)
    self._feed(resolver, mocker, 65 * MPH, 0., 1.5)
    self._feed(resolver, mocker, 0., 0., 1.)
    assert resolver.speed_limit_last == 65 * MPH

  def test_a_flickering_new_limit_takes_over(self, resolver_class, mocker):
    # a road read in pieces: after its first gap the old limit is gone for good
    resolver = resolver_class()
    resolver.policy = Policy.car_state_only
    self._feed(resolver, mocker, 25 * MPH, 0., 10.)
    for _ in range(10):
      self._feed(resolver, mocker, 45 * MPH, 0., 1.5)
      self._feed(resolver, mocker, 0., 0., 0.5)
    assert resolver.speed_limit_last == 45 * MPH

  def test_a_chain_of_short_readings_falls_back_to_the_held_one(self, resolver_class, mocker):
    resolver = resolver_class()
    resolver.policy = Policy.car_state_only
    self._feed(resolver, mocker, 25 * MPH, 0., 10.)
    self._feed(resolver, mocker, 30 * MPH, 0., 0.5)
    self._feed(resolver, mocker, 35 * MPH, 0., 0.5)
    self._feed(resolver, mocker, 0., 0., 1.)
    assert resolver.speed_limit_last == 25 * MPH


class TestSpeedLimitResolverVision(OpenpilotTestCase):
  """A camera-read sign comes first in vision_priority; in combined it votes and comes last on order (user 2026-12-01)."""

  def _sm(self, mocker, car, map_limit, vision, vision_age=0.):
    sm_mock = setup_sm_mock(mocker)
    sm_mock['carStateSP'].speedLimit = car
    sm_mock['liveMapDataSP'].speedLimit = map_limit
    sm_mock['customReserved11'].speedLimit = vision
    sm_mock.logMonoTime['customReserved11'] = int((time.monotonic() - vision_age) * 1e9)
    return sm_mock

  def _resolve(self, mocker, policy, car, map_limit, vision, vision_age=0., frames=1):
    resolver = SpeedLimitResolver()
    resolver.policy = policy
    resolver.update_params = lambda: None
    for _ in range(frames):
      resolver.update(10., self._sm(mocker, car, map_limit, vision, vision_age))
    return resolver

  def test_vision_wins_higher_or_lower(self, mocker):
    for vision in (11., 25.):
      resolver = self._resolve(mocker, Policy.vision_priority, 15., 20., vision)
      assert resolver.source == SpeedLimitSource.vision
      assert resolver.speed_limit == vision

  def test_combined_an_unbacked_camera_does_not_beat_the_maps_own_limit(self, mocker):
    # 2026-11-28 (user): 7 of 15 camera-alone wins over the map's own limit were misreads (advisory, route shield, ...)
    for vision in (11., 25.):
      resolver = self._resolve(mocker, Policy.combined, 15., 20., vision, frames=int(6. / 0.05))
      assert resolver.source == SpeedLimitSource.map
      assert resolver.speed_limit == 20.

  def test_combined_without_a_map_limit_the_car_beats_an_unbacked_camera(self, mocker):
    resolver = self._resolve(mocker, Policy.combined, 15., 0., 25.)
    assert resolver.source == SpeedLimitSource.car and resolver.speed_limit == 15.

  def test_combined_a_camera_alone_still_counts(self, mocker):
    resolver = self._resolve(mocker, Policy.combined, 0., 0., 25.)
    assert resolver.source == SpeedLimitSource.vision and resolver.speed_limit == 25.

  def test_combined_map_and_car_outvote_the_camera(self, mocker):
    # routes 45/48: the camera read 40 on the highway while map and car both said 55
    resolver = self._resolve(mocker, Policy.combined, 55 * MPH, 55 * MPH, 40 * MPH)
    assert resolver.source == SpeedLimitSource.map and resolver.speed_limit == 55 * MPH
    resolver = self._resolve(mocker, Policy.combined, 54 * MPH, 55 * MPH, 40 * MPH)  # within 2 mph still agrees
    assert resolver.source == SpeedLimitSource.map

  def test_combined_camera_with_one_agreeing_source_wins(self, mocker):
    # the agreeing pair's limit wins; with map -> car -> camera the first of the pair names the source
    resolver = self._resolve(mocker, Policy.combined, 30 * MPH, 45 * MPH, 30 * MPH)
    assert resolver.source == SpeedLimitSource.car and resolver.speed_limit == 30 * MPH
    resolver = self._resolve(mocker, Policy.combined, 0., 45 * MPH, 45 * MPH)
    assert resolver.source == SpeedLimitSource.map and resolver.speed_limit == 45 * MPH

  def test_vision_priority_has_no_vote(self, mocker):
    resolver = self._resolve(mocker, Policy.vision_priority, 55 * MPH, 55 * MPH, 40 * MPH)
    assert resolver.source == SpeedLimitSource.vision

  def test_combined_votes_on_the_map_limit_not_the_one_ahead(self, mocker):
    # route 6a t=195: map 30 with 25 just ahead (already taken), car 30, camera read a school 20 -> map and car agree
    resolver = SpeedLimitResolver()
    resolver.policy = Policy.combined
    seen_ahead(resolver, mocker, 35 * MPH, 30 * MPH, 30 * MPH, ahead_limit=25 * MPH, ahead_distance=10., vision=20 * MPH)
    resolver.update(35 * MPH, gps_sm(mocker, 30 * MPH, 30 * MPH, ahead_limit=25 * MPH, ahead_distance=10., vision=20 * MPH))
    assert resolver.source == SpeedLimitSource.map
    assert resolver.speed_limit == 25 * MPH  # the early slow-down for the limit ahead stays

  def test_combined_car_agreeing_with_the_limit_ahead_keeps_the_early_slow_down(self, mocker):
    # routes 43-67 t~117: car 25, map 30 with 25 ahead, camera 30 -> the slow-down for the 25 ahead stays
    resolver = SpeedLimitResolver()
    resolver.policy = Policy.combined
    seen_ahead(resolver, mocker, 35 * MPH, 25 * MPH, 30 * MPH, ahead_limit=25 * MPH, ahead_distance=10., vision=30 * MPH)
    resolver.update(35 * MPH, gps_sm(mocker, 25 * MPH, 30 * MPH, ahead_limit=25 * MPH, ahead_distance=10., vision=30 * MPH))
    assert resolver.source == SpeedLimitSource.map and resolver.speed_limit == 25 * MPH

  def test_combined_limit_ahead_alone_still_votes(self, mocker):
    # no current map limit: the lower limit ahead is the map's value in the vote, as before
    resolver = SpeedLimitResolver()
    resolver.policy = Policy.combined
    seen_ahead(resolver, mocker, 35 * MPH, 25 * MPH, 0., ahead_limit=25 * MPH, ahead_distance=10., vision=20 * MPH)
    resolver.update(35 * MPH, gps_sm(mocker, 25 * MPH, 0., ahead_limit=25 * MPH, ahead_distance=10., vision=20 * MPH))
    assert resolver.source == SpeedLimitSource.map and resolver.speed_limit == 25 * MPH

  def test_combined_falls_back_to_map_then_car(self, mocker):
    resolver = self._resolve(mocker, Policy.combined, 15., 20., 0., frames=int(NEW_MAP_WAIT_S / DT_MDL) + 1)
    assert resolver.source == SpeedLimitSource.map and resolver.speed_limit == 20.
    resolver = self._resolve(mocker, Policy.combined, 15., 0., 0.)
    assert resolver.source == SpeedLimitSource.car and resolver.speed_limit == 15.

  def test_vision_priority_falls_back_to_car_then_map(self, mocker):
    assert self._resolve(mocker, Policy.vision_priority, 15., 20., 0.).source == SpeedLimitSource.car
    resolver = self._resolve(mocker, Policy.vision_priority, 0., 20., 0.)
    assert resolver.source == SpeedLimitSource.map and resolver.speed_limit == 20.

  @parameterized.expand([(Policy.combined,), (Policy.vision_priority,)], names=["policy"])
  def test_stale_vision_ignored(self, policy, mocker):
    resolver = self._resolve(mocker, policy, 15., 20., 25., vision_age=2.)
    assert resolver.source != SpeedLimitSource.vision

  def test_vision_below_min_ignored(self, mocker):
    resolver = self._resolve(mocker, Policy.combined, 15., 20., CAR_LIMIT_MIN - 0.1, frames=int(NEW_MAP_WAIT_S / DT_MDL) + 1)
    assert resolver.source == SpeedLimitSource.map

  @parameterized.expand([(p,) for p in Policy if p not in (Policy.combined, Policy.vision_priority)], names=["policy"])
  def test_other_policies_ignore_vision(self, policy, mocker):
    resolver = self._resolve(mocker, policy, 15., 20., 25.)
    assert resolver.source != SpeedLimitSource.vision

  # a sign the camera withdraws (a school 20 read before its plaque showed, route 12 484 s) is not the last limit

  def _feed(self, resolver, mocker, vision, seconds, vision_age=0.):
    resolver.update_params = lambda: None  # keep the policy the test set
    for _ in range(max(1, int(seconds / DT_MDL))):
      resolver.update(10., self._sm(mocker, 0., 0., vision, vision_age))

  def test_a_withdrawn_sign_gives_back_the_one_before(self, mocker):
    resolver = SpeedLimitResolver()
    resolver.policy = Policy.combined
    self._feed(resolver, mocker, 35 * MPH, 10.)
    self._feed(resolver, mocker, 20 * MPH, 1.5)
    assert resolver.speed_limit_last == 20 * MPH  # a live reading still counts at once
    self._feed(resolver, mocker, 0., 1.)
    assert resolver.speed_limit_last == 35 * MPH
    assert resolver.speed_limit_final_last == 35 * MPH + resolver.speed_limit_offset

  def test_a_withdrawn_first_sign_leaves_no_last_limit(self, mocker):
    resolver = SpeedLimitResolver()
    resolver.policy = Policy.combined
    self._feed(resolver, mocker, 20 * MPH, 1.5)
    self._feed(resolver, mocker, 0., 1.)
    assert resolver.speed_limit_last == 0.

  def test_a_short_sign_lost_with_the_camera_still_stays(self, mocker):
    # the camera stopped publishing: a dropout, not a withdrawal, and a lower short reading may be a real sign
    resolver = SpeedLimitResolver()
    resolver.policy = Policy.combined
    self._feed(resolver, mocker, 35 * MPH, 10.)
    self._feed(resolver, mocker, 20 * MPH, 1.5)
    self._feed(resolver, mocker, 0., 1., vision_age=5.)
    assert resolver.speed_limit_last == 20 * MPH

  def test_a_held_sign_the_camera_drops_stays(self, mocker):
    resolver = SpeedLimitResolver()
    resolver.policy = Policy.combined
    self._feed(resolver, mocker, 35 * MPH, 10.)
    self._feed(resolver, mocker, 25 * MPH, LAST_LIMIT_SETTLE + 0.5)
    self._feed(resolver, mocker, 0., 1.)
    assert resolver.speed_limit_last == 25 * MPH


class TestSpeedLimitResolverMapDropout(OpenpilotTestCase):
  """Combined: a source dropping out is no evidence of a new limit (routes 54/66/67/6a +41, 6c -29)."""

  def _resolver(self):
    resolver = SpeedLimitResolver()
    resolver.policy = Policy.combined
    resolver.update_params = lambda: None  # keep the policy across updates
    return resolver

  def _feed(self, resolver, mocker, seconds, v=10., **kw):
    for _ in range(max(1, int(seconds / DT_MDL))):
      resolver.update(v, gps_sm(mocker, **kw))

  def _settled_map(self, mocker, car, map_limit=25 * MPH, v=10.):
    resolver = self._resolver()
    self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., v=v, car_limit=car, map_limit=map_limit)
    assert resolver.source == SpeedLimitSource.map and resolver.speed_limit == map_limit
    return resolver

  def test_an_outvoted_car_reading_does_not_raise_at_a_dropout(self, mocker):
    resolver = self._settled_map(mocker, 35 * MPH)
    self._feed(resolver, mocker, 5., car_limit=35 * MPH, map_limit=0.)
    assert resolver.source == SpeedLimitSource.map and resolver.speed_limit == 25 * MPH

  def test_an_outvoted_car_reading_does_not_lower_at_a_dropout(self, mocker):
    # route 6c t=322: map 30, the car's 25 from 28 s before, map blank in the turn -> "Press - for 29"
    resolver = self._settled_map(mocker, 25 * MPH, map_limit=30 * MPH)
    self._feed(resolver, mocker, 3., car_limit=25 * MPH, map_limit=0.)
    assert resolver.speed_limit == 30 * MPH

  def test_a_sign_read_at_the_dropout_takes_over(self, mocker):
    # routes 45/4a/5e: onto a faster road, the car reads its 55 as the map goes blank
    resolver = self._settled_map(mocker, 30 * MPH, map_limit=30 * MPH)
    self._feed(resolver, mocker, 1., car_limit=55 * MPH, map_limit=0.)
    assert resolver.source == SpeedLimitSource.car and resolver.speed_limit == 55 * MPH

  def test_a_sign_read_just_before_the_dropout_takes_over(self, mocker):
    # route 69 t=897: the car read the 30 0.9 s before the junction
    resolver = self._settled_map(mocker, 35 * MPH, map_limit=35 * MPH)
    self._feed(resolver, mocker, .5, car_limit=30 * MPH, map_limit=35 * MPH)
    self._feed(resolver, mocker, 1., car_limit=30 * MPH, map_limit=0.)
    assert resolver.speed_limit == 30 * MPH

  def test_two_agreeing_sources_take_over(self, mocker):
    resolver = self._settled_map(mocker, 35 * MPH)
    self._feed(resolver, mocker, 1., car_limit=35 * MPH, map_limit=0., vision=35 * MPH)
    assert resolver.speed_limit == 35 * MPH and resolver.source != SpeedLimitSource.map

  def test_a_lone_camera_reading_waits(self, mocker):
    resolver = self._settled_map(mocker, 0.)
    self._feed(resolver, mocker, 1., car_limit=0., map_limit=0., vision=65 * MPH)
    assert resolver.source == SpeedLimitSource.map and resolver.speed_limit == 25 * MPH

  def test_the_map_back_with_a_new_limit_takes_over(self, mocker):
    resolver = self._settled_map(mocker, 35 * MPH)
    self._feed(resolver, mocker, 2., car_limit=35 * MPH, map_limit=0.)
    self._feed(resolver, mocker, .1, car_limit=35 * MPH, map_limit=30 * MPH)
    # the car contradicts the new 30: given at once (2026-12-06), not waited on
    assert resolver.source == SpeedLimitSource.map and resolver.speed_limit == 30 * MPH

  def test_a_map_limit_shown_briefly_is_not_held(self, mocker):
    # routes 119/14a: a 50 cross street named for 3-4 s before the blank; the 30 before it holds
    resolver = self._settled_map(mocker, 30 * MPH, map_limit=30 * MPH)
    self._feed(resolver, mocker, 2., car_limit=30 * MPH, map_limit=50 * MPH)
    self._feed(resolver, mocker, 1., car_limit=30 * MPH, map_limit=0.)
    assert resolver.speed_limit == 30 * MPH

  def test_a_cross_street_shown_past_the_settle_is_not_held_through_a_blank(self, mocker):
    # review 2026-12-06: with the new-map wait gone a 50 shown 3.5-4.5 s settled and a blank then held it for 1000 m
    for seconds in (3.5, 4.5):
      resolver = self._settled_map(mocker, 30 * MPH, map_limit=30 * MPH)
      self._feed(resolver, mocker, seconds, car_limit=30 * MPH, map_limit=50 * MPH)
      assert resolver.speed_limit == 50 * MPH
      self._feed(resolver, mocker, 20., car_limit=30 * MPH, map_limit=0.)
      assert resolver.speed_limit == 30 * MPH

  def test_the_hold_gives_way_after_the_backstop_distance(self, mocker):
    resolver = self._settled_map(mocker, 35 * MPH)
    self._feed(resolver, mocker, 45., v=20., car_limit=35 * MPH, map_limit=0.)
    assert resolver.speed_limit == 25 * MPH  # 900 m
    self._feed(resolver, mocker, 10., v=20., car_limit=35 * MPH, map_limit=0.)
    assert resolver.source == SpeedLimitSource.car and resolver.speed_limit == 35 * MPH

  def test_all_sources_gone_is_not_held_as_a_live_limit(self, mocker):
    resolver = self._settled_map(mocker, 0.)
    self._feed(resolver, mocker, 1., car_limit=0., map_limit=0.)
    assert resolver.source == SpeedLimitSource.none and resolver.speed_limit_last == 25 * MPH

  def test_an_on_ramp_raises_to_the_fast_road_ahead(self, mocker):
    # route 86 t=480: ramp with no map limit, "50 ahead @ 611 m", the town 30 held until the car read 50 at 498
    resolver = self._settled_map(mocker, 30 * MPH, map_limit=30 * MPH)
    ramp = dict(car_limit=30 * MPH, map_limit=0., ahead_limit=50 * MPH, ahead_distance=600.)
    self._feed(resolver, mocker, AHEAD_RAISE_S - .5, **ramp)
    assert resolver.speed_limit == 30 * MPH
    self._feed(resolver, mocker, 1., **ramp)
    assert resolver.source == SpeedLimitSource.map and resolver.speed_limit == 50 * MPH and resolver.distance == 0.
    self._feed(resolver, mocker, 5., **ramp)  # keeps raising once it gives the 50 (no flip back to 30)
    assert resolver.speed_limit == 50 * MPH

  def test_an_on_ramp_raise_needs_the_ahead_shown_long_enough(self, mocker):
    resolver = self._settled_map(mocker, 30 * MPH, map_limit=30 * MPH)
    self._feed(resolver, mocker, AHEAD_RAISE_S - 1., car_limit=30 * MPH, map_limit=0., ahead_limit=55 * MPH, ahead_distance=8.)
    self._feed(resolver, mocker, 2., car_limit=30 * MPH, map_limit=0.)
    self._feed(resolver, mocker, AHEAD_RAISE_S - 1., car_limit=30 * MPH, map_limit=0., ahead_limit=55 * MPH, ahead_distance=8.)
    assert resolver.speed_limit == 30 * MPH

  def test_a_slow_road_ahead_is_not_raised_to_early(self, mocker):
    # route 5e t=1075: town 35, "40 ahead" at 234-474 m: the 35 stays until its sign
    resolver = self._settled_map(mocker, 35 * MPH, map_limit=35 * MPH)
    self._feed(resolver, mocker, AHEAD_RAISE_S + 2., car_limit=35 * MPH, map_limit=0., ahead_limit=40 * MPH, ahead_distance=300.)
    assert resolver.speed_limit == 35 * MPH

  def test_a_lower_limit_ahead_does_not_take_over_the_ramp(self, mocker):
    # routes 45/184: the car read the ramp's 55, the map has 50 ahead: the 55 stays
    resolver = self._settled_map(mocker, 30 * MPH, map_limit=30 * MPH)
    self._feed(resolver, mocker, AHEAD_RAISE_S + 2., car_limit=55 * MPH, map_limit=0., ahead_limit=50 * MPH, ahead_distance=450.)
    assert resolver.source == SpeedLimitSource.car and resolver.speed_limit == 55 * MPH

  def test_a_sign_read_after_the_on_ramp_raise_takes_over(self, mocker):
    # review: a work-zone 40 the car reads on the ramp beat the raised 50
    resolver = self._settled_map(mocker, 30 * MPH, map_limit=30 * MPH)
    self._feed(resolver, mocker, AHEAD_RAISE_S + 1., car_limit=30 * MPH, map_limit=0., ahead_limit=50 * MPH, ahead_distance=600.)
    assert resolver.speed_limit == 50 * MPH
    self._feed(resolver, mocker, 1., car_limit=40 * MPH, map_limit=0., ahead_limit=50 * MPH, ahead_distance=500.)
    assert resolver.source == SpeedLimitSource.car and resolver.speed_limit == 40 * MPH
    self._feed(resolver, mocker, AHEAD_RAISE_S + 1., car_limit=40 * MPH, map_limit=0., ahead_limit=50 * MPH, ahead_distance=400.)
    assert resolver.speed_limit == 40 * MPH

  def test_a_fast_road_far_ahead_is_not_raised_to(self, mocker):
    # review: an untagged stretch with "70 ahead @ 3000 m" gave 70 kilometres before its sign
    resolver = self._settled_map(mocker, 30 * MPH, map_limit=30 * MPH)
    self._feed(resolver, mocker, AHEAD_RAISE_S + 2., car_limit=30 * MPH, map_limit=0., ahead_limit=70 * MPH, ahead_distance=3000.)
    assert resolver.speed_limit == 30 * MPH

  def test_an_ahead_missing_for_a_frame_does_not_flip_the_raise(self, mocker):
    resolver = self._settled_map(mocker, 30 * MPH, map_limit=30 * MPH)
    ramp = dict(car_limit=30 * MPH, map_limit=0., ahead_limit=50 * MPH, ahead_distance=600.)
    self._feed(resolver, mocker, AHEAD_RAISE_S + .5, **ramp)
    seen = []
    for i in range(int(4. / DT_MDL)):
      blip = i % 40 == 0
      resolver.update(10., gps_sm(mocker, car_limit=30 * MPH, map_limit=0., ahead_limit=0. if blip else 50 * MPH, ahead_distance=0. if blip else 500.))
      seen.append(round(resolver.speed_limit / MPH))
    assert set(seen) == {50}

  def test_the_on_ramp_raise_is_combined_only(self, mocker):
    resolver = self._resolver()
    resolver.policy = Policy.map_data_only
    self._feed(resolver, mocker, AHEAD_RAISE_S + 2., car_limit=0., map_limit=0., ahead_limit=50 * MPH, ahead_distance=600.)
    assert resolver.speed_limit == 0.

  def test_a_cross_match_far_below_the_speed_waits_for_the_car(self, mocker):
    # route 138 t=1160: on a 55 freeway at 67 mph the map named a 30 cross street for 14 s; the car still read 55
    v = 67 * MPH
    resolver = self._settled_map(mocker, 55 * MPH, map_limit=55 * MPH, v=v)
    self._feed(resolver, mocker, 14., v=v, car_limit=55 * MPH, map_limit=30 * MPH)
    assert resolver.speed_limit == 55 * MPH
    self._feed(resolver, mocker, 2., v=v, car_limit=55 * MPH, map_limit=30 * MPH)
    assert resolver.speed_limit == 30 * MPH  # it held past 15 s: taken

  def test_a_cross_match_the_car_agrees_with_is_taken_at_once(self, mocker):
    v = 67 * MPH
    resolver = self._settled_map(mocker, 55 * MPH, map_limit=55 * MPH, v=v)
    self._feed(resolver, mocker, .1, v=v, car_limit=30 * MPH, map_limit=30 * MPH)
    assert resolver.speed_limit == 30 * MPH

  def test_a_cross_match_the_camera_agrees_with_is_taken_at_once(self, mocker):
    # review 2026-12-01: with map -> car -> camera the vote names the map; the camera backing it still ends the wait
    v = 67 * MPH
    resolver = self._settled_map(mocker, 55 * MPH, map_limit=55 * MPH, v=v)
    self._feed(resolver, mocker, .1, v=v, car_limit=55 * MPH, map_limit=30 * MPH, vision=30 * MPH)
    assert resolver.speed_limit == 30 * MPH

  def test_a_lower_limit_ahead_is_not_a_cross_match(self, mocker):
    # route 18f t=2196: the expressway ending into a 35 street; the early slow-down stays
    v = 67 * MPH
    resolver = self._settled_map(mocker, 55 * MPH, map_limit=55 * MPH, v=v)
    seen_ahead(resolver, mocker, v, car_limit=55 * MPH, map_limit=55 * MPH, ahead_limit=35 * MPH, ahead_distance=50.)
    self._feed(resolver, mocker, .1, v=v, car_limit=55 * MPH, map_limit=55 * MPH, ahead_limit=35 * MPH, ahead_distance=50.)
    assert resolver.speed_limit == 35 * MPH

  def test_a_map_limit_the_camera_agreed_with_is_held(self, mocker):
    # review: the camera winning the vote for the same 25 must not leave the map's 25 unprotected
    resolver = self._resolver()
    self._feed(resolver, mocker, 10., car_limit=35 * MPH, map_limit=25 * MPH, vision=25 * MPH)
    self._feed(resolver, mocker, 1., car_limit=35 * MPH, map_limit=25 * MPH)
    self._feed(resolver, mocker, 2., car_limit=35 * MPH, map_limit=0.)
    assert resolver.speed_limit == 25 * MPH

  def test_a_map_limit_shown_briefly_twice_is_not_held(self, mocker):
    # review: a cross street's 50 for 2 s, a blank, then the 50 again for a frame must not count as 3 s held
    resolver = self._settled_map(mocker, 30 * MPH, map_limit=30 * MPH)
    self._feed(resolver, mocker, 2., car_limit=30 * MPH, map_limit=50 * MPH)
    self._feed(resolver, mocker, 1., car_limit=30 * MPH, map_limit=0.)
    self._feed(resolver, mocker, .05, car_limit=30 * MPH, map_limit=50 * MPH)
    self._feed(resolver, mocker, 1., car_limit=30 * MPH, map_limit=0.)
    assert resolver.speed_limit == 30 * MPH

  def test_a_cross_match_wait_survives_a_blank(self, mocker):
    v = 67 * MPH
    resolver = self._settled_map(mocker, 55 * MPH, map_limit=55 * MPH, v=v)
    self._feed(resolver, mocker, 2., v=v, car_limit=55 * MPH, map_limit=30 * MPH)
    self._feed(resolver, mocker, 1., v=v, car_limit=55 * MPH, map_limit=0.)
    self._feed(resolver, mocker, 2., v=v, car_limit=55 * MPH, map_limit=30 * MPH)
    assert resolver.speed_limit == 55 * MPH

  def test_a_lost_fix_is_a_dropout_too(self, mocker):
    resolver = self._settled_map(mocker, 35 * MPH)
    self._feed(resolver, mocker, 2., car_limit=35 * MPH, map_limit=25 * MPH, has_fix=False)
    assert resolver.speed_limit == 25 * MPH

  def test_an_old_reading_back_after_every_source_dropped_is_still_held(self, mocker):
    resolver = self._settled_map(mocker, 35 * MPH)
    self._feed(resolver, mocker, 1., car_limit=0., map_limit=0.)
    self._feed(resolver, mocker, 1., car_limit=35 * MPH, map_limit=0.)
    assert resolver.speed_limit == 25 * MPH

  def test_a_cross_match_wait_does_not_flicker(self, mocker):
    # review: vEgo either side of the 20 mph gap, and one frame with no car reading, must not release the wait
    resolver = self._settled_map(mocker, 55 * MPH, map_limit=55 * MPH, v=67 * MPH)
    seen = set()
    for i in range(100):
      v = (49.5 if i % 2 else 50.5) * MPH
      resolver.update(v, gps_sm(mocker, 0. if i == 50 else 55 * MPH, 30 * MPH))
      seen.add(round(resolver.speed_limit / MPH))
    assert seen == {55}

  def test_a_cross_street_at_the_start_of_a_drive_is_not_taken(self, mocker):
    # route 6d t=36: nothing settled yet, map blank then East Norwich 25 for 3 s on a 30 road the car read -> "Press - for 29"
    resolver = self._resolver()
    self._feed(resolver, mocker, 5., v=22 * MPH, car_limit=30 * MPH, map_limit=0.)
    seen = set()
    for map_limit, seconds in ((25 * MPH, 3.), (0., 2.)):
      for _ in range(int(seconds / DT_MDL)):
        resolver.update(22 * MPH, gps_sm(mocker, 30 * MPH, map_limit))
        seen.add(round(resolver.speed_limit / MPH))
    assert seen == {25, 30}  # the cross street is given at once (2026-12-06)
    assert round(resolver.speed_limit / MPH) == 30  # the blank after it does not hold it

  def test_a_cross_street_after_a_settled_limit_is_not_taken(self, mocker):
    # town cross streets (Hanson/Nevada 25 for 1-3 s on a 30 road): far less than 20 mph below the speed
    resolver = self._settled_map(mocker, 30 * MPH, map_limit=30 * MPH, v=30 * MPH)
    self._feed(resolver, mocker, 3., v=30 * MPH, car_limit=30 * MPH, map_limit=25 * MPH)
    assert resolver.speed_limit == 25 * MPH  # given at once (2026-12-06)
    self._feed(resolver, mocker, 1., v=30 * MPH, car_limit=30 * MPH, map_limit=0.)
    assert resolver.speed_limit == 30 * MPH  # but a blank holds the settled 30, not the cross street

  def test_a_new_map_limit_held_past_the_wait_is_taken(self, mocker):
    resolver = self._settled_map(mocker, 30 * MPH, map_limit=30 * MPH)
    self._feed(resolver, mocker, NEW_MAP_WAIT_S + .1, car_limit=30 * MPH, map_limit=25 * MPH)
    assert resolver.source == SpeedLimitSource.map and resolver.speed_limit == 25 * MPH

  def test_a_new_map_limit_the_camera_agrees_with_is_taken_at_once(self, mocker):
    resolver = self._settled_map(mocker, 30 * MPH, map_limit=30 * MPH)
    self._feed(resolver, mocker, .1, car_limit=30 * MPH, map_limit=25 * MPH, vision=25 * MPH)
    assert resolver.speed_limit == 25 * MPH

  def test_a_new_map_limit_the_car_agrees_with_is_taken_at_once(self, mocker):
    resolver = self._settled_map(mocker, 30 * MPH, map_limit=30 * MPH)
    self._feed(resolver, mocker, .1, car_limit=25 * MPH, map_limit=25 * MPH)
    assert resolver.speed_limit == 25 * MPH

  def test_a_new_map_limit_with_no_car_reading_is_taken_at_once(self, mocker):
    resolver = self._settled_map(mocker, 0., map_limit=30 * MPH)
    self._feed(resolver, mocker, .1, car_limit=0., map_limit=25 * MPH)
    assert resolver.speed_limit == 25 * MPH

  def test_a_lower_limit_ahead_during_the_wait_still_slows_early(self, mocker):
    # review: off-ramp, car still 55, the map's own limit just went 45 with a 30 50 m ahead -> the early 30 stays
    v = 50 * MPH
    resolver = self._settled_map(mocker, 55 * MPH, map_limit=55 * MPH, v=v)
    seen_ahead(resolver, mocker, v, car_limit=55 * MPH, map_limit=45 * MPH, ahead_limit=30 * MPH, ahead_distance=50.)
    self._feed(resolver, mocker, .1, v=v, car_limit=55 * MPH, map_limit=45 * MPH, ahead_limit=30 * MPH, ahead_distance=50.)
    assert resolver.source == SpeedLimitSource.map and resolver.speed_limit == 30 * MPH and resolver.distance > 0.

  def test_the_car_agreeing_with_the_limit_ahead_is_not_held_back(self, mocker):
    # review: map 45 -> 40, then the car reads the 25 sign while the map's 25 ahead is swapped in: 2 of 3 say 25
    v = 40 * MPH
    resolver = self._settled_map(mocker, 45 * MPH, map_limit=45 * MPH, v=v)
    self._feed(resolver, mocker, 1., v=v, car_limit=45 * MPH, map_limit=40 * MPH)
    seen_ahead(resolver, mocker, v, car_limit=25 * MPH, map_limit=40 * MPH, ahead_limit=25 * MPH, ahead_distance=20.)
    self._feed(resolver, mocker, .1, v=v, car_limit=25 * MPH, map_limit=40 * MPH, ahead_limit=25 * MPH, ahead_distance=20.)
    assert resolver.speed_limit == 25 * MPH

  def test_a_map_changing_value_does_not_restart_the_wait(self, mocker):
    # review: start of drive, car 30 (stale), map 45/40 every 3 s: the map is taken once the wait has run, not never
    resolver = self._resolver()
    for i in range(4):
      self._feed(resolver, mocker, 3., car_limit=30 * MPH, map_limit=(45 if i % 2 == 0 else 40) * MPH)
    assert resolver.source == SpeedLimitSource.map and resolver.speed_limit == 40 * MPH

  def test_a_short_blank_does_not_restart_the_wait(self, mocker):
    resolver = self._settled_map(mocker, 30 * MPH, map_limit=30 * MPH)
    self._feed(resolver, mocker, 3., car_limit=30 * MPH, map_limit=45 * MPH)
    self._feed(resolver, mocker, 1., car_limit=30 * MPH, map_limit=0.)
    self._feed(resolver, mocker, 1.5, car_limit=30 * MPH, map_limit=45 * MPH)
    assert resolver.speed_limit == 45 * MPH

  def test_two_cross_streets_close_together_both_wait(self, mocker):
    # review 2: junctions < 5 s apart shared one wait clock, so the second cross street was taken at once
    resolver = self._settled_map(mocker, 30 * MPH, map_limit=30 * MPH)
    seen = set()
    for map_limit, seconds in ((25 * MPH, 2.), (30 * MPH, 4.), (25 * MPH, 2.)):
      for _ in range(int(seconds / DT_MDL)):
        resolver.update(10., gps_sm(mocker, 30 * MPH, map_limit))
        seen.add(round(resolver.speed_limit / MPH))
    assert seen == {25, 30}  # each given at once (2026-12-06)
    self._feed(resolver, mocker, 1., car_limit=30 * MPH, map_limit=0.)
    assert resolver.speed_limit == 30 * MPH  # the blank after the second does not hold it

  def test_a_cross_street_after_a_real_change_waits(self, mocker):
    # review 2: a real 30 -> 25 taken after the wait, the car reads the 25, then a 35 cross street 3 s later
    resolver = self._settled_map(mocker, 30 * MPH, map_limit=30 * MPH)
    self._feed(resolver, mocker, NEW_MAP_WAIT_S + .5, car_limit=30 * MPH, map_limit=25 * MPH)
    self._feed(resolver, mocker, 3., car_limit=25 * MPH, map_limit=25 * MPH)
    self._feed(resolver, mocker, 2., car_limit=25 * MPH, map_limit=35 * MPH)
    self._feed(resolver, mocker, 1., car_limit=25 * MPH, map_limit=0.)
    assert resolver.speed_limit == 25 * MPH  # the blank holds the real 25, not the cross street

  def test_a_cross_street_after_a_change_the_car_missed_waits(self, mocker):
    # a real 45 taken after the wait while the car still read the old 30, then a 25 cross street 3 s later
    resolver = self._settled_map(mocker, 30 * MPH, map_limit=30 * MPH)
    self._feed(resolver, mocker, NEW_MAP_WAIT_S + .5, car_limit=30 * MPH, map_limit=45 * MPH)
    assert resolver.speed_limit == 45 * MPH
    self._feed(resolver, mocker, 3., car_limit=30 * MPH, map_limit=45 * MPH)
    self._feed(resolver, mocker, 2., car_limit=30 * MPH, map_limit=25 * MPH)
    self._feed(resolver, mocker, 1., car_limit=30 * MPH, map_limit=0.)
    assert resolver.speed_limit == 45 * MPH  # the blank holds the real 45, not the cross street

  def test_a_limit_ahead_given_last_is_not_held_as_the_current_one(self, mocker):
    # review 2: a 30 ahead was given at 100 m; the map's own limit goes 45 and the ahead drops: 45, not 30 at distance 0
    v = 50 * MPH
    resolver = self._settled_map(mocker, 55 * MPH, map_limit=55 * MPH, v=v)
    seen_ahead(resolver, mocker, v, car_limit=55 * MPH, map_limit=55 * MPH, ahead_limit=30 * MPH, ahead_distance=100.)
    self._feed(resolver, mocker, .1, v=v, car_limit=55 * MPH, map_limit=55 * MPH, ahead_limit=30 * MPH, ahead_distance=100.)
    assert resolver.speed_limit == 30 * MPH and resolver.distance > 0.
    self._feed(resolver, mocker, .1, v=v, car_limit=55 * MPH, map_limit=45 * MPH)
    assert resolver.speed_limit == 45 * MPH

  def test_the_wait_reports_where_the_held_limit_came_from(self, mocker):
    # review: a held map 55 equal to the car's reading was labelled car (it hides the UI's map-only boxes)
    resolver = self._settled_map(mocker, 55 * MPH, map_limit=55 * MPH)
    self._feed(resolver, mocker, .1, car_limit=55 * MPH, map_limit=45 * MPH)
    assert resolver.source == SpeedLimitSource.map and resolver.speed_limit == 45 * MPH  # given at once (2026-12-06)
    self._feed(resolver, mocker, 1., car_limit=55 * MPH, map_limit=0.)
    assert resolver.source == SpeedLimitSource.map and resolver.speed_limit == 55 * MPH

  def test_leaving_combined_forgets_the_hold(self, mocker):
    resolver = self._settled_map(mocker, 35 * MPH)
    resolver.policy = Policy.map_data_priority
    self._feed(resolver, mocker, .1, car_limit=35 * MPH, map_limit=25 * MPH)
    resolver.policy = Policy.combined
    self._feed(resolver, mocker, .1, car_limit=35 * MPH, map_limit=0.)
    assert resolver.source == SpeedLimitSource.car and resolver.speed_limit == 35 * MPH

  def test_other_policies_unchanged(self, mocker):
    resolver = SpeedLimitResolver()
    resolver.policy = Policy.map_data_priority
    resolver.update_params = lambda: None
    self._feed(resolver, mocker, 4., car_limit=0., map_limit=25 * MPH)
    self._feed(resolver, mocker, 1., car_limit=35 * MPH, map_limit=0.)
    assert resolver.source == SpeedLimitSource.car and resolver.speed_limit == 35 * MPH


class TestSpeedLimitResolverRampAhead(OpenpilotTestCase):
  """A lower limit ahead taken on a road with no limit of its own (an exit ramp: the street's limit at its end) holds to the
  street (AHEAD_TAKE_PAST_M, StarPilot 195d0258da). On a road with a limit of its own nothing changes."""

  def _resolver(self):
    resolver = SpeedLimitResolver()
    resolver.policy = Policy.combined
    resolver.update_params = lambda: None
    return resolver

  def _feed(self, resolver, mocker, seconds, v_mph, car=50., own=0., ahead=0., ahead_m=0., has_fix=True):
    for _ in range(max(1, int(seconds / DT_MDL))):
      resolver.update(v_mph * MPH, gps_sm(mocker, car * MPH, own * MPH, has_fix=has_fix, ahead_limit=ahead * MPH,
                                          ahead_distance=ahead_m))
    return round(resolver.speed_limit / MPH)

  def _on_ramp(self, mocker, car=50.):
    """Off a 50 freeway (car read 50) onto a ramp whose street is 30, 200 m on (inside the braking distance)."""
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 57, car=car, own=50) == 50
    seen_ahead(resolver, mocker, 57 * MPH, car * MPH, 0., ahead_limit=30 * MPH, ahead_distance=200.)  # mapd kept it 1 s
    assert self._feed(resolver, mocker, DT_MDL, 57, car=car, ahead=30, ahead_m=200) == 30
    return resolver

  def test_street_limit_holds_through_a_blank_map_and_a_slowed_car(self, mocker):
    resolver = self._on_ramp(mocker)
    assert self._feed(resolver, mocker, .5, 50) == 30  # the ramp's ahead value lost for 0.5 s
    assert self._feed(resolver, mocker, .5, 25, ahead=30, ahead_m=60) == 30  # slowed below the street limit
    assert self._feed(resolver, mocker, 1., 20, own=30) == 30  # the street matched

  def test_ends_on_a_new_car_reading(self, mocker):
    resolver = self._on_ramp(mocker)
    assert self._feed(resolver, mocker, .5, 40, car=40) == 40

  def test_ends_on_another_limit_ahead(self, mocker):
    resolver = self._on_ramp(mocker)
    self._feed(resolver, mocker, 2 * DT_MDL, 45, ahead=35, ahead_m=900)
    assert resolver._ahead_take is None

  def test_ends_past_the_ramp_end(self, mocker):
    resolver = self._on_ramp(mocker)
    metres = 200 + AHEAD_TAKE_PAST_M + 20
    self._feed(resolver, mocker, metres / (20 * MPH), 20)
    assert resolver._ahead_take is None

  def test_ends_without_gps(self, mocker):
    resolver = self._on_ramp(mocker)
    self._feed(resolver, mocker, DT_MDL, 40, has_fix=False)
    assert resolver._ahead_take is None

  def test_a_mapped_road_approach_is_not_held(self, mocker):
    # town: a 35 road with a 25 ahead. The limit ahead is used as before, and nothing is held once it is gone
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 38, car=35, own=35) == 35
    self._feed(resolver, mocker, DT_MDL, 38, car=35, own=35, ahead=25, ahead_m=60)
    assert resolver._ahead_take is None

  def test_an_untagged_town_street_is_not_held(self, mocker):
    # a 30 street, then an untagged piece with a 25 ahead: the limit ahead is used as before, nothing is held
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 33, car=30, own=30) == 30
    self._feed(resolver, mocker, DT_MDL, 33, car=30, ahead=25, ahead_m=30)
    assert resolver._ahead_take is None


class TestSpeedLimitResolverAheadTrack:
  """A limit ahead counts only once mapd has kept it (AHEAD_TRACK_S), and a source far from two that agree is left out
  of the vote (OUTLIER_GAP). Route 00000019 t=1776: on I-94 at 80 mph mapd, blank on the freeway, matched the overpass
  "38th Street" for one message (45 at 67 m); taken as an off-ramp's end it cut a confirmed 80 to 63."""

  def _resolver(self):
    resolver = SpeedLimitResolver()
    resolver.policy = Policy.combined
    resolver.update_params = lambda: None
    return resolver

  def _msg(self, resolver, v_mph, car=70., own=0., ahead=0., ahead_m=0., map_age=0., vision=0.):
    resolver.update(v_mph * MPH, gps_sm(self.mocker, car * MPH, own * MPH, ahead_limit=ahead * MPH, ahead_distance=ahead_m,
                                        map_age=map_age, vision=vision * MPH))
    return round(resolver.speed_limit / MPH)

  def _feed(self, resolver, seconds, v_mph, **kw):
    for _ in range(max(1, int(seconds / DT_MDL))):
      out = self._msg(resolver, v_mph, **kw)
    return out

  def _on_freeway_map_blank(self, mocker):
    self.mocker = mocker
    resolver = self._resolver()
    assert self._feed(resolver, NEW_MAP_WAIT_S + 4., 80, own=70) == 70
    assert self._feed(resolver, 3., 80) == 70  # mapd blank on the freeway: the 70 holds
    return resolver

  def test_an_overpass_limit_shown_once_is_not_taken(self, mocker):
    resolver = self._on_freeway_map_blank(mocker)
    assert self._feed(resolver, DT_MDL * 20, 80, ahead=45, ahead_m=67) == 70
    assert resolver._ahead_take is None
    assert self._feed(resolver, 5., 80) == 70

  def test_a_limit_ahead_whose_distance_does_not_count_down_is_not_taken(self, mocker):
    # a cross street's point, passed under at 36 m/s: 67 m, then 76 m a second later instead of ~31 m
    resolver = self._on_freeway_map_blank(mocker)
    self._msg(resolver, 80, ahead=45, ahead_m=67, map_age=1.)
    assert self._msg(resolver, 80, ahead=45, ahead_m=76) == 70
    assert resolver._ahead_take is None

  def test_a_limit_ahead_kept_and_counting_down_is_taken(self, mocker):
    resolver = self._on_freeway_map_blank(mocker)
    v = 80 * MPH
    self._msg(resolver, 80, ahead=45, ahead_m=120 + v, map_age=1.)
    assert self._msg(resolver, 80, ahead=45, ahead_m=120) == 45

  def test_a_far_first_sighting_counts_at_once(self, mocker):
    # off-ramps showed their street limit from 212-480 m out (routes 1c 5546, 60 898, 85 514, 89 871)
    resolver = self._on_freeway_map_blank(mocker)
    assert self._msg(resolver, 56, car=55, ahead=30, ahead_m=AHEAD_FAR_M + 10.) == 30

  def test_a_far_first_sighting_that_then_jumps_stops_counting(self, mocker):
    resolver = self._on_freeway_map_blank(mocker)
    self._msg(resolver, 80, ahead=45, ahead_m=AHEAD_FAR_M + 100., map_age=1.)
    self._msg(resolver, 80, ahead=45, ahead_m=AHEAD_FAR_M + 100.)  # not ~36 m closer a second later
    assert not resolver._ahead_counts(resolver._ahead_track)

  def test_a_counted_limit_ahead_survives_the_last_metres_jumping(self, mocker):
    # route 5e t=447: 9 m, then 20 m, as the car reached the on-ramp's end
    resolver = self._on_freeway_map_blank(mocker)
    v = 56 * MPH
    self._msg(resolver, 56, car=55, ahead=50, ahead_m=60 + v, map_age=1.)
    assert self._msg(resolver, 56, car=55, ahead=50, ahead_m=60) == 50
    assert self._msg(resolver, 56, car=55, ahead=50, ahead_m=20) == 50

  def test_a_taken_limit_ahead_that_vanishes_far_off_is_dropped(self, mocker):
    resolver = self._on_freeway_map_blank(mocker)
    assert self._msg(resolver, 70, ahead=45, ahead_m=AHEAD_FAR_M + 100.) == 45
    assert resolver._ahead_take is not None
    self._feed(resolver, AHEAD_VANISH_S + 0.2, 70)
    assert resolver._ahead_take is None

  def test_a_taken_far_sighting_whose_next_message_does_not_count_down_is_dropped(self, mocker):
    resolver = self._on_freeway_map_blank(mocker)
    assert self._msg(resolver, 70, ahead=45, ahead_m=AHEAD_FAR_M + 100., map_age=1.) == 45
    assert self._msg(resolver, 70, ahead=45, ahead_m=AHEAD_FAR_M + 100.) == 70  # 1 s on, not ~31 m closer: not our road
    assert resolver._ahead_take is None

  def test_a_brief_gap_does_not_drop_a_taken_limit_ahead(self, mocker):
    resolver = self._on_freeway_map_blank(mocker)
    assert self._msg(resolver, 70, ahead=45, ahead_m=AHEAD_FAR_M + 100.) == 45
    self._feed(resolver, AHEAD_VANISH_S - 0.5, 70)
    assert resolver._ahead_take is not None

  # OUTLIER_GAP

  def test_a_camera_far_from_map_and_car_is_left_out(self, mocker):
    # route 00000019 t=3141 (80 mph, Tri-State): camera 35 (an exit advisory), map 65, car 60 -> 65, not 35
    self.mocker = mocker
    resolver = self._resolver()
    assert self._feed(resolver, NEW_MAP_WAIT_S + 4., 80, car=60, own=65, vision=35) == 65

  def test_a_close_three_way_split_with_an_unbacked_camera_gives_the_map(self, mocker):
    # car 25, map 30, camera 20 that nothing ever agreed with: the map's 30 (2026-11-28); backed once, the camera's 20
    # (test_an_outvoted_camera_reading_confirmed_once_decides_on_order, routes 74/84 school zones)
    self.mocker = mocker
    resolver = self._resolver()
    assert self._feed(resolver, NEW_MAP_WAIT_S + 4., 34, car=25, own=30, vision=20) == 30

  # LEFT_ROAD_MAX_M: route 1e t=558 / route 20 t=1245 (2026-11-28), the camera and the car still on the freeway's 55

  def _off_ramp(self, mocker):
    self.mocker = mocker
    resolver = self._resolver()
    assert self._feed(resolver, NEW_MAP_WAIT_S + 4., 70, car=65, own=65, vision=65) == 65
    return resolver

  def test_an_exit_ramp_limit_ahead_beats_the_freeway_readings(self, mocker):
    resolver = self._off_ramp(mocker)
    assert self._feed(resolver, 0.5, 70, car=65, vision=65, ahead=40, ahead_m=AHEAD_FAR_M + 30.) == 40

  def test_the_freeway_readings_stay_out_past_the_ramp(self, mocker):
    resolver = self._off_ramp(mocker)
    self._feed(resolver, 0.5, 70, car=65, vision=65, ahead=40, ahead_m=AHEAD_FAR_M + 30.)
    d = AHEAD_FAR_M + 30.
    while d > 0.:  # down the ramp to the limit ahead, mapd counting it down
      self._msg(resolver, 30, car=65, vision=65, ahead=40, ahead_m=d)
      d -= 30 * MPH * DT_MDL
    self._feed(resolver, 15., 30, car=65, vision=65)  # past it, mapd blank, the readings unchanged
    assert round(resolver.speed_limit_last / MPH) == 40
    assert self._feed(resolver, 3., 30, car=65, vision=65, own=40) == 40  # the street's own limit

  def test_a_new_sign_read_on_the_ramp_votes(self, mocker):
    resolver = self._off_ramp(mocker)
    self._feed(resolver, 0.5, 70, car=65, vision=65, ahead=40, ahead_m=AHEAD_FAR_M + 30.)
    assert self._feed(resolver, 1., 60, car=35, vision=35, ahead=40, ahead_m=AHEAD_FAR_M) == 35  # camera and car read the ramp's 35

  def test_a_limit_ahead_that_vanishes_far_off_gives_the_freeway_back(self, mocker):
    resolver = self._off_ramp(mocker)
    assert self._feed(resolver, 0.5, 70, car=65, vision=65, ahead=40, ahead_m=AHEAD_FAR_M + 30.) == 40
    assert self._feed(resolver, AHEAD_VANISH_S + 1., 70, car=65, vision=65) == 65  # not this road's: the 65 holds again

  def test_a_new_limit_ahead_on_the_ramp_keeps_the_freeway_readings_out(self, mocker):
    # review 2026-11-28: "45 ahead" taken, then mapd switched to the next street's "30 ahead": the 65 must not come back
    resolver = self._off_ramp(mocker)
    assert self._feed(resolver, 0.5, 70, car=65, vision=65, ahead=45, ahead_m=AHEAD_FAR_M + 30.) == 45
    for _ in range(int(3. / DT_MDL)):
      assert self._msg(resolver, 70, car=65, vision=65, ahead=30, ahead_m=500.) != 65  # beyond its braking distance

  def test_a_limit_ahead_missing_briefly_while_slowing_down_the_ramp_keeps_the_freeway_out(self, mocker):
    # route 20 t=1254 (2026-11-28): mapd lost "40 ahead" for 2.2 s at 38 mph; the 55 came back ("+ for 65")
    resolver = self._off_ramp(mocker)
    self._feed(resolver, 0.5, 70, car=65, vision=65, ahead=40, ahead_m=AHEAD_FAR_M + 30.)
    d = AHEAD_FAR_M + 30.
    while d > 100.:
      self._msg(resolver, 38, car=65, vision=65, ahead=40, ahead_m=d)
      d -= 38 * MPH * DT_MDL
    for _ in range(int((AHEAD_VANISH_S + 1.) / DT_MDL)):
      assert self._msg(resolver, 38, car=65, vision=65) != 65

  def test_the_held_limit_stays_when_only_left_out_readings_remain(self, mocker):
    # route 1a t=2058: an earlier exit left the car's 50 out; the camera's sign cleared in a map gap, the 45 held
    resolver = self._off_ramp(mocker)
    self._feed(resolver, 0.5, 70, car=65, vision=65, ahead=40, ahead_m=AHEAD_FAR_M + 30.)
    assert self._feed(resolver, 6., 40, car=65, vision=65, own=40) == 40
    assert self._feed(resolver, 6., 40, car=65, vision=45, own=45) == 45  # the street's 45, the camera reads it too
    self._feed(resolver, 3., 40, car=65, vision=45)  # the map blanks
    assert self._feed(resolver, 3., 40, car=65) == 45  # the camera's sign clears: the 45 holds

  def test_an_unbacked_camera_reading_does_not_beat_an_exits_limit_ahead(self, mocker):
    # route 21 t=1059 (2026-11-28): a camera 45 read at the exit as the map blanked, the street's 35 ahead
    resolver = self._off_ramp(mocker)
    assert self._feed(resolver, 1., 70, car=65, vision=45, ahead=35, ahead_m=AHEAD_FAR_M + 30.) == 35

  # route 21 t=1116 (2026-11-28): the I-43 on-ramp, the car had read the freeway's 50, mapd "30 ahead @ 312 m"

  def test_a_lower_limit_ahead_does_not_beat_the_faster_roads_sign_read_on_the_ramp(self, mocker):
    self.mocker = mocker
    resolver = self._resolver()
    assert self._feed(resolver, NEW_MAP_WAIT_S + 4., 30, car=35, own=35) == 35
    assert self._feed(resolver, 3., 40, car=50) == 50  # map blank on the ramp, the car reads the freeway's 50
    assert self._feed(resolver, 2., 60, car=50, ahead=30, ahead_m=AHEAD_FAR_M + 30.) == 50  # inside its braking distance

  def test_the_faster_roads_own_next_limit_still_counts(self, mocker):
    # route 5e t=445: on the ramp the car read 55, the freeway's own 50 ahead: not a contradiction
    self.mocker = mocker
    resolver = self._resolver()
    assert self._feed(resolver, NEW_MAP_WAIT_S + 4., 30, car=35, own=35) == 35
    self._feed(resolver, 3., 45, car=55)
    assert self._feed(resolver, 1., 75, car=55, ahead=50, ahead_m=AHEAD_FAR_M + 30.) == 50

  def test_a_higher_sign_on_an_untagged_freeway_does_not_block_the_exit(self, mocker):
    # review 2026-11-28: map 55 then blank on the freeway, the car reads 65, an exit's "30 ahead"
    self.mocker = mocker
    resolver = self._resolver()
    assert self._feed(resolver, NEW_MAP_WAIT_S + 4., 60, car=55, own=55) == 55
    self._feed(resolver, 3., 65, car=65)
    assert self._feed(resolver, 1., 70, car=65, ahead=30, ahead_m=AHEAD_FAR_M + 30.) == 30

  def test_a_lower_sign_read_on_the_ramp_does_not_block_the_exit(self, mocker):
    resolver = self._off_ramp(mocker)
    self._feed(resolver, 1., 70, car=55, vision=65)  # the car reads a lower sign after the map blanked (a gore's)
    assert self._feed(resolver, 1., 70, car=55, vision=65, ahead=30, ahead_m=AHEAD_FAR_M + 30.) == 30

  # route 20 t=903 (2026-11-28): the camera read a white 55 as 45, outvoted by map and car until the map changed

  def test_a_camera_reading_outvoted_from_the_start_never_wins_on_order(self, mocker):
    self.mocker = mocker
    resolver = self._resolver()
    assert self._feed(resolver, NEW_MAP_WAIT_S + 4., 66, car=55, own=55) == 55
    assert self._feed(resolver, 10., 66, car=55, own=55, vision=45) == 55
    assert self._feed(resolver, NEW_MAP_WAIT_S + 1., 66, car=55, own=50, vision=45) == 50

  def test_an_outvoted_camera_reading_confirmed_once_decides_on_order(self, mocker):
    # route 84 t=564-576: school 20 read against map and car 25, then the car read 20 too, then 25 again with the map's 30
    self.mocker = mocker
    resolver = self._resolver()
    self._feed(resolver, NEW_MAP_WAIT_S + 4., 30, car=25, own=25)
    self._feed(resolver, 2., 30, car=25, own=25, vision=20)
    assert self._feed(resolver, 2., 30, car=20, own=25, vision=20) == 20
    # user 2026-12-01 chose map -> car -> camera knowing this: with no two agreeing, the map's 30 now beats the confirmed 20
    assert self._feed(resolver, NEW_MAP_WAIT_S + 1., 30, car=25, own=30, vision=20) == 30

  def test_an_outvoted_camera_reading_still_counts_when_a_source_agrees(self, mocker):
    self.mocker = mocker
    resolver = self._resolver()
    self._feed(resolver, NEW_MAP_WAIT_S + 4., 66, car=55, own=55)
    self._feed(resolver, 10., 66, car=55, own=55, vision=45)
    assert self._feed(resolver, 3., 50, car=45, own=55, vision=45) == 45  # the car reads 45 too: a real sign

  # cross street after a long map blank

  def test_the_cross_match_fallback_waits_for_a_long_map_blank(self, mocker):
    # at the start of a drive nothing has settled yet: a car-only limit is no reference for the cross-street hold
    self.mocker = mocker
    resolver = self._resolver()
    self._feed(resolver, NEW_MAP_WAIT_S + 4., 50, car=55)
    assert resolver._out_settled > 0. and resolver._map_settled == 0.
    assert self._feed(resolver, NEW_MAP_WAIT_S + 3., 50, car=55, own=15) == 15

  def test_a_cross_match_after_a_long_map_blank_waits_for_the_car(self, mocker):
    # route 0000001a t=2714: mapd blank 92 s on the Tri-State (past DROPOUT_HOLD_MAX_M), then "I 294 EXPR" 15 at 50 mph
    self.mocker = mocker
    resolver = self._resolver()
    assert self._feed(resolver, NEW_MAP_WAIT_S + 4., 50, car=55, own=55) == 55
    self._feed(resolver, DROPOUT_HOLD_MAX_M / (50 * MPH) + 5., 50, car=55)
    assert resolver._map_settled == 0.
    assert self._feed(resolver, NEW_MAP_WAIT_S + 3., 50, car=55, own=15) == 55



class TestSpeedLimitResolverAheadOffset:
  """On a road with its own limit a lower limit ahead is braked for to the speed a confirm sets there (limit + offset),
  and once taken holds to its sign. Route 23 t=160 (2026-11-30): 36 mph on a 30 toward a 25, "- for 30" 15 s early."""

  def _resolver(self, offset_mph):
    resolver = SpeedLimitResolver()
    resolver.policy = Policy.map_data_only
    resolver.update_params = lambda: None
    resolver.is_metric = False
    resolver.offset_type = OffsetType.fixed if offset_mph else OffsetType.off
    resolver.offset_value = offset_mph
    resolver._adapt_acc = -0.35  # openpilot long's coast (CP set)
    return resolver

  def _msg(self, resolver, v_mph, own, ahead=0., ahead_m=0., map_age=0.):
    resolver.update(v_mph * MPH, gps_sm(self.mocker, 0., own * MPH, ahead_limit=ahead * MPH, ahead_distance=ahead_m,
                                        map_age=map_age))
    return round(resolver.speed_limit / MPH)

  def _approach(self, mocker, offset_mph, v_mph, metres):
    self.mocker = mocker
    resolver = self._resolver(offset_mph)
    for _ in range(int((NEW_MAP_WAIT_S + 4.) / DT_MDL)):
      self._msg(resolver, v_mph, own=35)
    self._msg(resolver, v_mph, own=35, ahead=25, ahead_m=metres + v_mph * MPH, map_age=1.)
    return resolver, self._msg(resolver, v_mph, own=35, ahead=25, ahead_m=metres)

  def test_the_offset_target_waits_closer_to_the_sign(self, mocker):
    # 36 mph to 25 at the coast: ~190 m; to 25 + 5 = 30: ~110 m
    assert self._approach(mocker, 0, 36, 150.)[1] == 25
    assert self._approach(mocker, 5, 36, 150.)[1] == 35
    assert self._approach(mocker, 5, 36, 90.)[1] == 25

  def test_already_at_the_offset_target_waits_for_the_sign(self, mocker):
    assert self._approach(mocker, 5, 29, 60.)[1] == 35

  def test_a_taken_limit_ahead_holds_once_slowed_to_the_target(self, mocker):
    resolver, limit = self._approach(mocker, 5, 36, 100.)
    assert limit == 25
    for d in (80., 60., 40., 20.):  # a lead (or the driver's -) took the car to 30 before the sign
      assert self._msg(resolver, 30, own=35, ahead=25, ahead_m=d) == 25

  def test_a_limit_ahead_taken_in_an_own_limit_blank_does_not_flip_back(self, mocker):
    # between the two distances (~110 m with the offset, ~190 m bare) a blank own limit takes the bare one
    resolver, limit = self._approach(mocker, 5, 36, 150.)
    assert limit == 35
    assert self._msg(resolver, 36, own=0, ahead=25, ahead_m=140.) == 25
    assert self._msg(resolver, 36, own=35, ahead=25, ahead_m=130.) == 25

  def test_a_taken_limit_ahead_holds_through_a_missing_ahead_message(self, mocker):
    resolver, limit = self._approach(mocker, 5, 36, 100.)
    assert limit == 25
    assert self._msg(resolver, 30, own=35, ahead=25, ahead_m=70.) == 25
    assert self._msg(resolver, 30, own=35) == 25  # mapd missed the ahead value once
    assert self._msg(resolver, 30, own=35, ahead=25, ahead_m=55.) == 25

  def test_a_taken_limit_ahead_holds_through_a_gps_fix_blip(self, mocker):
    # review 2026-11-30: one frame without a fix 60 m out, the car already at the 30 target, put the 30 back
    for frames in (1, 10):
      resolver, limit = self._approach(mocker, 5, 36, 100.)
      assert limit == 25
      assert self._msg(resolver, 30, own=35, ahead=25, ahead_m=70.) == 25
      for _ in range(frames):
        resolver.update(30 * MPH, gps_sm(mocker, 0., 35 * MPH, has_fix=False, ahead_limit=25 * MPH, ahead_distance=60.))
      for d in (55., 40., 20.):
        assert self._msg(resolver, 30, own=35, ahead=25, ahead_m=d) == 25, frames

  def test_a_taken_limit_ahead_ends_after_a_long_gps_dropout(self, mocker):
    resolver, limit = self._approach(mocker, 5, 36, 100.)
    assert limit == 25
    for _ in range(int(AHEAD_VANISH_S / DT_MDL) + 1):
      resolver.update(30 * MPH, gps_sm(mocker, 0., 35 * MPH, has_fix=False, ahead_limit=25 * MPH, ahead_distance=60.))
    assert resolver._adapt_latch == 0.

  def test_a_taken_limit_ahead_ends_when_a_dropout_drives_past_its_sign(self, mocker):
    resolver, limit = self._approach(mocker, 5, 36, 100.)
    assert limit == 25
    assert self._msg(resolver, 30, own=35, ahead=25, ahead_m=10.) == 25
    for _ in range(int(1. / DT_MDL)):  # 1 s without a fix at 30 mph: ~13 m, past the sign 10 m on
      resolver.update(30 * MPH, gps_sm(mocker, 0., 35 * MPH, has_fix=False, ahead_limit=25 * MPH, ahead_distance=10.))
    assert resolver._adapt_latch == 0.

  def test_a_taken_limit_ahead_ends_when_the_ahead_stays_missing(self, mocker):
    resolver, limit = self._approach(mocker, 5, 36, 100.)
    assert limit == 25
    for _ in range(int(AHEAD_VANISH_S / DT_MDL) + 1):
      out = self._msg(resolver, 30, own=35)
    assert out == 35

  def test_a_taken_limit_ahead_holds_through_a_stop_before_its_sign(self, mocker):
    resolver, limit = self._approach(mocker, 5, 36, 100.)
    assert limit == 25
    for _ in range(int(10. / DT_MDL)):  # a red light 40 m before the 25
      assert self._msg(resolver, 0, own=35, ahead=25, ahead_m=40.) == 25

  def test_a_taken_limit_ahead_ends_at_its_sign(self, mocker):
    resolver, limit = self._approach(mocker, 5, 36, 100.)
    assert limit == 25
    assert self._msg(resolver, 30, own=25) == 25
    assert resolver._adapt_latch == 0.

  def test_a_taken_limit_ahead_holds_through_an_own_limit_blank_while_stopped(self, mocker):
    resolver, limit = self._approach(mocker, 5, 36, 100.)
    assert limit == 25
    for _ in range(int(3. / DT_MDL)):
      self._msg(resolver, 0, own=35, ahead=25, ahead_m=60.)
    self._msg(resolver, 0, own=0, ahead=25, ahead_m=60.)  # mapd blanked the road's own limit once
    for _ in range(int(3. / DT_MDL)):
      assert self._msg(resolver, 0, own=35, ahead=25, ahead_m=60.) == 25

  def test_a_taken_limit_ahead_ends_when_the_ahead_vanishes_on_the_same_road(self, mocker):
    resolver, limit = self._approach(mocker, 5, 36, 100.)
    assert limit == 25
    for _ in range(int(AHEAD_VANISH_S / DT_MDL) - 1):
      assert self._msg(resolver, 30, own=35) == 25
    for _ in range(2):
      out = self._msg(resolver, 30, own=35)
    assert out == 35


class TestSpeedLimitResolverCarFirst(OpenpilotTestCase):
  """Car first (policy 2) runs Combined's limit-ahead logic with the car first in order: route 1f t=621.6 (2026-12-12), the
  I-43 exit to Howard Ave, "30 ahead @ 309 m" with the map's own 55 and the car's 55 gave the car's 55 for 36 s."""

  def _resolver(self):
    resolver = SpeedLimitResolver()
    resolver.policy = Policy.car_state_priority
    resolver.update_params = lambda: None
    return resolver

  def _feed(self, resolver, mocker, seconds, v_mph, car=0., own=0., ahead=0., ahead_m=0.):
    for _ in range(max(1, int(seconds / DT_MDL))):
      resolver.update(v_mph * MPH, gps_sm(mocker, car * MPH, own * MPH, ahead_limit=ahead * MPH, ahead_distance=ahead_m))
    return round(resolver.speed_limit / MPH)

  def test_an_exit_with_the_map_agreeing_with_the_car_takes_the_limit_ahead(self, mocker):
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 53, car=55, own=55) == 55
    seen_ahead(resolver, mocker, 53 * MPH, 55 * MPH, 55 * MPH, ahead_limit=30 * MPH, ahead_distance=100.)
    assert self._feed(resolver, mocker, DT_MDL, 53, car=55, own=55, ahead=30, ahead_m=100) == 30
    assert resolver.source == SpeedLimitSource.map

  def test_an_exit_ramp_with_no_map_limit_holds_the_street_over_the_freeway_reading(self, mocker):
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 57, car=55, own=55) == 55
    seen_ahead(resolver, mocker, 57 * MPH, 55 * MPH, 0., ahead_limit=30 * MPH, ahead_distance=200.)
    assert self._feed(resolver, mocker, DT_MDL, 57, car=55, ahead=30, ahead_m=200) == 30
    assert self._feed(resolver, mocker, .5, 25, car=55, ahead=30, ahead_m=60) == 30
    assert self._feed(resolver, mocker, 3., 20, car=55, own=30) == 30  # the street matched, the car still on the freeway's 55
    assert self._feed(resolver, mocker, .5, 20, car=35, own=30) == 35  # a new sign: car first again

  def test_the_car_still_wins_a_plain_disagreement(self, mocker):
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 25, car=30, own=30) == 30
    assert self._feed(resolver, mocker, 5., 25, car=25, own=30) == 25
    assert resolver.source == SpeedLimitSource.car

  def test_a_school_20_on_a_mapped_30_road_is_not_the_limit(self, mocker):
    # route 1f t=732.7 (E Howard) and route 21 t=642 (W Morgan): the car read a school zone's 20, the map 30
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 30, car=30, own=30) == 30
    assert self._feed(resolver, mocker, 10., 30, car=20, own=30) == 30
    assert resolver.source == SpeedLimitSource.map
    assert self._feed(resolver, mocker, 10., 30, car=20, own=25) == 25  # SCHOOL_MAP_MIN: a 25 road too
    assert self._feed(resolver, mocker, 1., 30, car=30, own=30) == 30  # the zone ends: the car's sign again
    assert resolver.source == SpeedLimitSource.car

  def test_a_school_20_through_a_map_blank_is_not_a_new_sign(self, mocker):
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 30, car=30, own=30) == 30
    assert self._feed(resolver, mocker, 3., 30, car=20, own=30) == 30
    # mapd blank at a junction: the settled 30 still marks the 20 a school's; no limit, as any blank with no reading
    assert self._feed(resolver, mocker, 2., 30, car=20) == 0
    assert self._feed(resolver, mocker, 1., 30, car=20, own=30) == 30  # not a new sign once the map is back

  def test_a_real_20_after_leaving_a_mapped_30_road(self, mocker):
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 30, car=30, own=30) == 30
    assert self._feed(resolver, mocker, .2, 20, car=20, own=20) == 20  # a mapped 20: at once, not after MAP_SETTLE_S
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 30, car=30, own=30) == 30
    blank_s = SCHOOL_BLANK_M / (30 * MPH)
    assert self._feed(resolver, mocker, blank_s + 1., 30, car=30) == 30  # SCHOOL_BLANK_M blank (no map, no fix)
    assert self._feed(resolver, mocker, .2, 30, car=20) == 20  # a 20 read now: a real one

  def test_a_reading_set_aside_stays_aside_past_the_blank(self, mocker):
    # route 1a t=3021: a toll plaza's 15 on the map's 60, the map blank longer than SCHOOL_BLANK_M
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 50, car=60, own=60) == 60
    blank_s = SCHOOL_BLANK_M / (35 * MPH)
    assert self._feed(resolver, mocker, blank_s + 3., 35, car=15) != 15
    assert self._feed(resolver, mocker, .5, 35) != 15  # the TSR blanking for a moment is not another sign
    assert self._feed(resolver, mocker, .5, 35, car=15) != 15
    assert self._feed(resolver, mocker, .5, 35, car=55) == 55  # another sign: judged again

  def test_a_school_20_on_the_exit_ramp_does_not_end_the_take(self, mocker):
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 57, car=55, own=55) == 55
    seen_ahead(resolver, mocker, 57 * MPH, 55 * MPH, 0., ahead_limit=30 * MPH, ahead_distance=200.)
    assert self._feed(resolver, mocker, DT_MDL, 57, car=55, ahead=30, ahead_m=200) == 30
    assert self._feed(resolver, mocker, 1., 40, car=20, ahead=30, ahead_m=150) == 30

  def _reach(self, resolver, mocker, ahead, own_after, v_reach=25, v_after=20):
    # off a 50 road onto a ramp with no limit, the driver already under the limit ahead: no early slow-down, no take
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 50, car=50, own=50) == 50
    seen_ahead(resolver, mocker, v_reach * MPH, 50 * MPH, 0., ahead_limit=ahead * MPH, ahead_distance=40.)
    assert self._feed(resolver, mocker, 1., v_reach, car=50, ahead=ahead, ahead_m=40) == 50
    return self._feed(resolver, mocker, 1., v_after, car=50, own=own_after)

  def test_a_lower_limit_reached_without_slowing_ends_the_road_left(self, mocker):
    # route 21 (11-28) t=1430: "30 ahead" first at 100 m, already under 30; the map's 30 at 1458, the car's 50 kept 32 s
    resolver = self._resolver()
    assert self._reach(resolver, mocker, 30, 30) == 30
    assert resolver.source == SpeedLimitSource.map
    assert self._feed(resolver, mocker, 1., 20, car=35, own=30) == 35  # a new sign: car first again

  def test_a_reached_limit_needs_the_map_to_give_it_and_a_real_drop(self, mocker):
    resolver = self._resolver()
    assert self._reach(resolver, mocker, 30, 40) == 50  # the map gives another limit: a plain disagreement, the car
    resolver = self._resolver()
    assert self._reach(resolver, mocker, 45, 45) == 50  # under AHEAD_CONTRADICT_GAP below the car's reading
    resolver = self._resolver()
    self._reach(resolver, mocker, 30, 0)
    assert self._feed(resolver, mocker, REACHED_LEFT_M / (20 * MPH) + 1., 20, car=50) == 50  # REACHED_LEFT_M on
    assert self._feed(resolver, mocker, 1., 20, car=50, own=30) == 50

  def test_a_reached_limit_needs_the_car_under_it(self, mocker):
    # route 1a t=1998 (44 mph, map 40, car's 50 right), route 21 (11-28) t=470 (49 mph, map 45): faster than the new limit
    resolver = self._resolver()
    assert self._reach(resolver, mocker, 30, 30, v_reach=33) == 50  # over it when reached
    resolver = self._resolver()
    assert self._reach(resolver, mocker, 30, 30, v_after=33) == 50  # over it when the map gives it

  def test_the_road_left_ends_with_the_map_off_it_or_the_old_speed(self, mocker):
    resolver = self._resolver()
    assert self._reach(resolver, mocker, 30, 30) == 30
    assert self._feed(resolver, mocker, 1., 20, car=50, own=35) == 50  # the map's own limit changes off it
    # a wrong map 30 in slow freeway traffic: back at the road left's speed (LEFT_ROAD_SPEED_FRAC) for MAP_SETTLE_S
    resolver = self._resolver()
    assert self._reach(resolver, mocker, 30, 30) == 30
    assert self._feed(resolver, mocker, MAP_SETTLE_S - .5, 46, car=50, own=30) == 30
    assert self._feed(resolver, mocker, 1., 46, car=50, own=30) == 50
    resolver = self._resolver()
    assert self._reach(resolver, mocker, 30, 30) == 30
    assert self._feed(resolver, mocker, 5., 40, car=50, own=30) == 30  # a few over the street's 30: still the street

  def test_the_release_leaves_another_rules_road_left_alone(self, mocker):
    resolver = self._resolver()
    assert self._reach(resolver, mocker, 30, 30) == 30
    resolver._left_frame = resolver.frame  # another rule set the same road left anew (review 2026-12-13)
    self._feed(resolver, mocker, DT_MDL, 20, car=50, own=30)
    assert resolver._reached_left is None and resolver._left_limit > 0.

  def test_a_reached_limit_is_forgotten_without_a_fix(self, mocker):
    resolver = self._resolver()
    self._reach(resolver, mocker, 30, 0)
    resolver.update(20 * MPH, gps_sm(mocker, 50 * MPH, 0., has_fix=False))
    assert self._feed(resolver, mocker, 1., 20, car=50, own=30) == 50

  def test_a_low_reading_the_map_does_not_contradict_stays(self, mocker):
    # route 1a t=1664 (Foster Ave, Chicago): a real 20, the map 20 too; t=1899 Lawrence Ave: no map limit
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 20, car=20, own=20) == 20
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 20, car=20) == 20
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 20, car=25, own=30) == 25  # above SCHOOL_CAR_MAX: the car

  def test_combined_keeps_its_vote_for_a_low_reading(self, mocker):
    resolver = self._resolver()
    resolver.policy = Policy.combined
    for _ in range(int((NEW_MAP_WAIT_S + 4.) / DT_MDL)):
      resolver.update(30 * MPH, gps_sm(mocker, 20 * MPH, 30 * MPH))
    assert resolver.limit_solutions[SpeedLimitSource.car] > 0.  # the school rule is car first's only

  def test_a_higher_car_reading_beats_the_map_own_limit(self, mocker):
    # route 1f t=295.3: the car read the freeway's 70 on the on-ramp, the map still 35
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 21, car=70, own=35) == 70

  def test_an_on_ramp_raises_over_the_town_reading(self, mocker):
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 30, car=30, own=30) == 30
    ramp = dict(car=30, ahead=50, ahead_m=600)
    assert self._feed(resolver, mocker, AHEAD_RAISE_S - .5, 30, **ramp) == 30
    assert self._feed(resolver, mocker, 1., 30, **ramp) == 50
    assert self._feed(resolver, mocker, 1., 35, car=40, ahead=50, ahead_m=500) == 40  # a sign read on the ramp ends it

  def test_the_camera_does_not_vote(self, mocker):
    resolver = self._resolver()
    for _ in range(int(3. / DT_MDL)):
      resolver.update(30 * MPH, gps_sm(mocker, 30 * MPH, 0., vision=45 * MPH))
    assert round(resolver.speed_limit / MPH) == 30 and resolver.source == SpeedLimitSource.car

  def test_a_gore_sign_read_on_the_exit_ramp_does_not_end_the_take(self, mocker):
    # route 04 t=589.3: off the 50 freeway onto a ramp with no map limit, the car read the freeway's 55 at the gore
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 55, car=50, own=50) == 50
    seen_ahead(resolver, mocker, 55 * MPH, 50 * MPH, 0., ahead_limit=30 * MPH, ahead_distance=200.)
    assert self._feed(resolver, mocker, DT_MDL, 55, car=50, ahead=30, ahead_m=200) == 30
    for _ in range(int(2. / DT_MDL)):  # every frame: route 04 t=589.28 gave the gore's 55 for one
      assert self._feed(resolver, mocker, DT_MDL, 50, car=55, ahead=30, ahead_m=150) == 30
    assert resolver._ahead_take is not None  # the gore's 55 does not end the take
    assert self._feed(resolver, mocker, .5, 45, car=55) == 30  # mapd missing the ahead value for 0.5 s
    assert self._feed(resolver, mocker, 3., 20, car=55, own=30) == 30  # at the street, the car still on the gore's 55
    assert self._feed(resolver, mocker, .5, 20, car=25, own=30) == 25  # a new sign: car first again

  def test_a_lower_sign_read_on_the_exit_ramp_wins(self, mocker):
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 55, car=50, own=50) == 50
    seen_ahead(resolver, mocker, 55 * MPH, 50 * MPH, 0., ahead_limit=30 * MPH, ahead_distance=200.)
    assert self._feed(resolver, mocker, DT_MDL, 55, car=50, ahead=30, ahead_m=200) == 30
    assert self._feed(resolver, mocker, 1., 45, car=35, ahead=30, ahead_m=150) == 35  # the ramp's own 35

  def test_a_map_blank_does_not_bring_the_map_limit_back_over_the_car(self, mocker):
    # route 1a t=3012: the car read 30 on a 40 road, the map blanked 2.5 s later
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 20, car=40, own=40) == 40
    assert self._feed(resolver, mocker, 2.5, 20, car=30, own=40) == 30
    assert self._feed(resolver, mocker, 5., 24, car=30) == 30

  def test_an_on_ramp_raise_does_not_go_over_a_fast_road_sign(self, mocker):
    # route 1c t=2797: the car's 60 on a freeway with no map limit, "65 ahead @ 684 m"
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 72, car=60, own=60) == 60
    assert self._feed(resolver, mocker, AHEAD_RAISE_S + 2., 72, car=60, ahead=65, ahead_m=684) == 60

  def test_a_higher_limit_ahead_than_the_car_reading_is_not_a_take(self, mocker):
    # route 1c t=2216: the car's 55 on a freeway with no map limit, "60 ahead" while driving 69
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 69, car=55, own=60) == 55
    seen_ahead(resolver, mocker, 69 * MPH, 55 * MPH, 0., ahead_limit=60 * MPH, ahead_distance=60.)
    assert self._feed(resolver, mocker, 2., 69, car=55, ahead=60, ahead_m=40) == 55
    assert resolver._ahead_take is None

  def test_the_camera_does_not_end_a_limit_ahead(self, mocker):
    # review 2026-12-12: car blank, the map's 35 ends with "25 ahead"; a camera 45 zeroed the map's limit
    resolver = self._resolver()
    self._feed(resolver, mocker, 6., 40, own=35)
    seen_ahead(resolver, mocker, 40 * MPH, 0., 0., ahead_limit=25 * MPH, ahead_distance=80.)
    assert self._feed(resolver, mocker, 1., 40, ahead=25, ahead_m=60) == 25
    for _ in range(int(1. / DT_MDL)):
      resolver.update(40 * MPH, gps_sm(mocker, 0., 0., ahead_limit=25 * MPH, ahead_distance=40., vision=45 * MPH))
    assert round(resolver.speed_limit / MPH) == 25

  def test_a_freeway_limit_a_few_mph_lower_ahead_is_not_an_exit(self, mocker):
    # route 19 t=2384: 80 mph, car 70, map 70 with "65 ahead", the map blank 2 s at the sign, then its own 65
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 80, car=70, own=70) == 70
    seen_ahead(resolver, mocker, 80 * MPH, 70 * MPH, 70 * MPH, ahead_limit=65 * MPH, ahead_distance=60.)
    assert self._feed(resolver, mocker, .5, 80, car=70, own=70, ahead=65, ahead_m=40) == 65  # early slow-down
    self._feed(resolver, mocker, 2., 80, car=70, ahead=65, ahead_m=10)
    assert resolver._ahead_take is None
    assert self._feed(resolver, mocker, 3., 80, car=70, own=65) == 70  # past the sign: the car's 70 (car first)

  def test_at_the_street_the_freeway_reading_is_the_road_left(self, mocker):
    # route 04 t=619: the card's exit ramp 55 (agreeing with the car's 55), "30 ahead"; at the street the map's own 30, the car
    # still on the freeway's 55
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 53, car=55, own=55) == 55
    seen_ahead(resolver, mocker, 53 * MPH, 55 * MPH, 55 * MPH, ahead_limit=30 * MPH, ahead_distance=100.)
    assert self._feed(resolver, mocker, DT_MDL, 53, car=55, own=55, ahead=30, ahead_m=100) == 30
    assert self._feed(resolver, mocker, 1., 40, car=55, own=55, ahead=30, ahead_m=60) == 30
    for _ in range(int(3. / DT_MDL)):  # every frame on the street
      assert self._feed(resolver, mocker, DT_MDL, 15, car=55, own=30) == 30
    assert self._feed(resolver, mocker, .5, 20, car=35, own=30) == 35  # a new sign: car first again

  def test_a_small_step_down_gives_the_car_back_past_its_sign(self, mocker):
    # route 19 t=2386: 70 -> 65 on the freeway, the car still 70 past the map's sign: car first (no road left)
    resolver = self._resolver()
    assert self._feed(resolver, mocker, NEW_MAP_WAIT_S + 4., 72, car=70, own=70) == 70
    seen_ahead(resolver, mocker, 72 * MPH, 70 * MPH, 70 * MPH, ahead_limit=65 * MPH, ahead_distance=60.)
    assert self._feed(resolver, mocker, .5, 72, car=70, own=70, ahead=65, ahead_m=40) == 65
    assert self._feed(resolver, mocker, 2., 72, car=70, own=65) == 70


class TestSpeedLimitResolverShortStretch(OpenpilotTestCase):
  """Car first: a limit that ends before it is of use is not given (STRETCH_PROMPT_S)."""

  def _resolver(self, policy=Policy.car_state_priority):
    resolver = SpeedLimitResolver()
    resolver.policy = policy
    resolver.update_params = lambda: None
    resolver.offset_type = OffsetType.off
    return resolver

  def _feed(self, resolver, mocker, v_mph, limit, left=-1., after=0., seconds=.2, **kw):
    for _ in range(max(1, int(seconds / DT_MDL))):
      resolver.update(v_mph * MPH, gps_sm(mocker, limit * MPH, limit * MPH, card=(limit, left, after), **kw))
    return round(resolver.speed_limit / MPH)

  def test_a_raise_that_ends_with_the_road_keeps_the_limit_before(self, mocker):
    # S Iowa Ave southbound: 25, the last 91 m at 35
    resolver = self._resolver()
    assert self._feed(resolver, mocker, 20, 25, 95, 35, seconds=5.) == 25
    for left in range(90, 0, -5):
      assert self._feed(resolver, mocker, 20, 35, left) == 25

  def test_out_of_a_lot_the_lower_limit_after_it(self, mocker):
    # S Iowa Ave northbound: nothing before, 35 for 41 m, then 25; the card's first answer comes late at a crawl
    resolver = self._resolver()
    assert self._feed(resolver, mocker, 4, 0, seconds=5.) == 0
    assert self._feed(resolver, mocker, 4, 35) == 35
    assert self._feed(resolver, mocker, 8, 35, 38, 25) == 25
    assert self._feed(resolver, mocker, 15, 25, 900, 30) == 25

  def test_joined_just_before_a_lower_limit_gives_that_one(self, mocker):
    # S 27th St: from a 30 onto its 40, 35 in 107 m
    resolver = self._resolver()
    assert self._feed(resolver, mocker, 18, 30, 60, seconds=5.) == 30
    assert self._feed(resolver, mocker, 25, 40, 107, 35) == 35
    assert self._feed(resolver, mocker, 37, 35, 600) == 35

  def test_a_lower_limit_about_to_rise_keeps_the_one_before_not_the_one_after(self, mocker):
    resolver = self._resolver()
    assert self._feed(resolver, mocker, 20, 30, 600, seconds=5.) == 30
    assert self._feed(resolver, mocker, 20, 25, 40, 35) == 30
    assert self._feed(resolver, mocker, 20, 35, 600) == 35
    resolver = self._resolver()  # nothing before: its own, never the higher one before its sign
    assert self._feed(resolver, mocker, 20, 25, 40, 35) == 25

  def test_a_much_higher_limit_before_is_not_kept(self, mocker):
    # an exit's short street: the freeway's 55 is above both
    for after in (0, 35):
      resolver = self._resolver()
      assert self._feed(resolver, mocker, 30, 55, 600, seconds=5.) == 55
      assert self._feed(resolver, mocker, 30, 25, 60, after) == 25

  def test_a_long_enough_stretch_is_given(self, mocker):
    resolver = self._resolver()
    assert self._feed(resolver, mocker, 25, 30, 60, seconds=5.) == 30
    assert self._feed(resolver, mocker, 25, 40, 400, 35) == 40
    assert self._feed(resolver, mocker, 25, 40, 20, 35) == 40  # judged once, at its start

  def test_the_road_needed_grows_with_speed(self, mocker):
    for v, kept in ((60, False), (20, True)):
      resolver = self._resolver()
      assert self._feed(resolver, mocker, v, v + 5, 600, seconds=5.) == v + 5
      left = 20 * MPH * STRETCH_PROMPT_S + 60.
      assert (self._feed(resolver, mocker, v, v, left, v + 5) == v) is kept

  def test_slowing_down_on_it_does_not_bring_it_back(self, mocker):
    resolver = self._resolver()
    assert self._feed(resolver, mocker, 25, 25, 50, 35, seconds=5.) == 25
    for v, left in ((25, 104), (20, 103), (10, 102), (0, 101), (0, 101), (10, 95)):
      assert self._feed(resolver, mocker, v, 35, left) == 25

  def test_another_road_with_the_same_limit_is_judged_again(self, mocker):
    # past the bend at S Iowa Ave's end the next street is a 35 too
    resolver = self._resolver()
    assert self._feed(resolver, mocker, 20, 25, 50, 35, seconds=5.) == 25
    assert self._feed(resolver, mocker, 20, 35, 60) == 25
    assert self._feed(resolver, mocker, 12, 35, 10) == 25
    assert self._feed(resolver, mocker, 12, 35, 600) == 35

  def test_no_answer_changes_nothing(self, mocker):
    cases = [{'left': -1.}, {'left': 40., 'card_mph': 25}, {'left': 40., 'age': CARD_LEFT_MAX_AGE + .5}]
    for c in cases:
      resolver = self._resolver()
      assert self._feed(resolver, mocker, 20, 25, 600, seconds=5.) == 25
      sm = gps_sm(mocker, 35 * MPH, 35 * MPH, card=(c.get('card_mph', 35), c['left'], 0.))
      sm.logMonoTime['customReserved12'] = int((time.monotonic() - c.get('age', 0.)) * 1e9)
      resolver.update(20 * MPH, sm)
      assert round(resolver.speed_limit / MPH) == 35, c

  def test_a_blank_holds_it_until_the_card_answers_but_not_for_long(self, mocker):
    resolver = self._resolver()
    assert self._feed(resolver, mocker, 20, 25, 50, 35, seconds=5.) == 25
    assert self._feed(resolver, mocker, 20, 35, 60) == 25
    assert self._feed(resolver, mocker, 10, 0, seconds=10.) == 0  # ~45 m in a lot
    assert self._feed(resolver, mocker, 5, 35) == 25  # back out, the card not matched yet
    assert self._feed(resolver, mocker, 5, 35, 600) == 35  # a longer road: its own
    assert self._feed(resolver, mocker, 20, 0, seconds=SCHOOL_BLANK_M / (20 * MPH) + 1.) == 0
    assert self._feed(resolver, mocker, 5, 35) == 35

  def test_a_limit_already_driven_on_is_not_withdrawn(self, mocker):
    # route 00000160--28 t=1155 (review 2026-12-16): 40 given for 32 s, the card's first answer "154 m left": a lot's 15 came back
    resolver = self._resolver()
    assert self._feed(resolver, mocker, 45, 45, seconds=5.) == 45
    assert self._feed(resolver, mocker, 60, 55, seconds=5.) == 55  # 130 m with no card answer
    assert self._feed(resolver, mocker, 60, 55, 140, 65) == 55

  def test_a_blip_does_not_judge_a_given_limit_again(self, mocker):
    resolver = self._resolver()
    assert self._feed(resolver, mocker, 30, 30, 60, 45, seconds=5.) == 30
    assert self._feed(resolver, mocker, 40, 45, 500, 55) == 45
    assert self._feed(resolver, mocker, 40, 0, seconds=.1) == 0
    assert self._feed(resolver, mocker, 40, 45, 100, 55) == 45

  def test_a_long_blank_drops_the_hold(self, mocker):
    resolver = self._resolver()
    assert self._feed(resolver, mocker, 20, 25, 50, 35, seconds=5.) == 25
    assert self._feed(resolver, mocker, 20, 35, 60) == 25
    assert self._feed(resolver, mocker, 20, 0, seconds=SCHOOL_BLANK_M / (20 * MPH) + 1.) == 0
    assert self._feed(resolver, mocker, 5, 35) == 35

  def test_the_hold_ends_where_the_stretch_should_have(self, mocker):
    # route 00000018--65 t=277 (replay 2026-12-16): onto a 50 freeway from a 30, the card lost the road and the 30 stayed ~100 s
    resolver = self._resolver()
    assert self._feed(resolver, mocker, 45, 30, 50, 50, seconds=5.) == 30
    assert self._feed(resolver, mocker, 45, 50, 100) == 30
    assert self._feed(resolver, mocker, 45, 50, seconds=4.) == 30  # ~80 m on, no card answer
    assert self._feed(resolver, mocker, 45, 50, seconds=3.) == 50  # past its end, the limit still shown

  def test_a_limit_given_early_from_ahead_is_not_taken_back(self, mocker):
    resolver = self._resolver()
    assert self._feed(resolver, mocker, 35, 40, 600, 25, seconds=5.) == 40
    seen_ahead(resolver, mocker, 35 * MPH, 40 * MPH, 40 * MPH, ahead_limit=25 * MPH, ahead_distance=40.)
    assert self._feed(resolver, mocker, 35, 40, 40, 25, ahead_limit=25 * MPH, ahead_distance=40.) == 25
    assert self._feed(resolver, mocker, 25, 25, 50, 40) == 25

  def test_other_policies_do_not_skip(self, mocker):
    for policy in (p for p in Policy if p != Policy.car_state_priority):
      resolver = self._resolver(policy)
      self._feed(resolver, mocker, 20, 25, 95, 35, seconds=5.)
      out = self._feed(resolver, mocker, 20, 35, 60)
      assert out == (0 if out == 0 else 35)

  def test_never_above_the_stretch_and_the_limit_after_it(self, mocker):
    rng = random.Random(0)
    for _ in range(150):
      resolver = self._resolver()
      for _ in range(6):
        v, limit, after = rng.uniform(0, 75), rng.choice((0, 25, 30, 35, 45, 55, 70)), rng.choice((0, 25, 30, 35, 45, 55, 70))
        out = self._feed(resolver, mocker, v, limit, rng.uniform(0, 700), after, seconds=.1)
        raw = round(resolver._given / MPH)
        assert (out > 0) == (raw > 0)
        assert out <= max(raw, after)

  def test_the_constants_match_their_sources(self):
    from openpilot.sunnypilot.mapd.live_map_data.card_map import CARD_MAX_AGE_S
    from openpilot.sunnypilot.selfdrive.car.cruise_arbiter import PRE_ACTIVE_GUARD_PERIOD
    assert STRETCH_PROMPT_S == PRE_ACTIVE_GUARD_PERIOD and CARD_LEFT_MAX_AGE == CARD_MAX_AGE_S
