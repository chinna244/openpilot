"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.gps import get_gps_location_service
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD, get_sanitize_int_param
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import LIMIT_MAX_MAP_DATA_AGE, LIMIT_ADAPT_ACC
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.limits import COMMIT_FRAC, OP_LONG_COAST_A, get_planning_limits
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Policy, OffsetType, TIER_LIMITS_IMPERIAL, TIER_LIMITS_METRIC, TIER_PARAMS, \
  TIER_OFFSET_MAX

SpeedLimitSource = custom.LongitudinalPlanSP.SpeedLimit.Source

ALL_SOURCES = tuple(SpeedLimitSource.schema.enumerants.values())

# A GPS message logged further ahead of now than this is not trusted either.
MAP_FIX_FUTURE_TOLERANCE = 1.  # s

# The last limit a source dropout falls back to must have held this long: route 00000009 at 220.05 s the camera read 35
# for 0.72 s turning into a parking lot as the map dropped out, and that 35 stayed the last limit for 47 s ("Press + for 41"
# twice, no limit anywhere). A reading that ends sooner gives way to the held one it took over from without a gap, if that
# one is lower; a lower short reading stays (it may be a real sign), and one that began after a dropout stays as before.
# Unless the camera itself took it back: a school 20 read before its plaque showed (route 12 484 s) is withdrawn while
# the camera still publishes, and the last limit goes back to what it was before that reading.
LAST_LIMIT_SETTLE = 2.  # s

# A car (camera) limit below this is a misread sign, not a road limit: route 00000169 t207 and t234 read 5 mph
# with no map limit, and the assist braked at -1.2 m/s2 toward 6 mph. 9 mph keeps 10 mph and 15 km/h signs.
CAR_LIMIT_MIN = 9 * CV.MPH_TO_MS  # m/s

# Car first: a car reading this low on a road the map gives SCHOOL_MAP_MIN or more is a school zone's sign. The Mazda TSR
# reads "SCHOOL SPEED LIMIT 20" (times / when children present plaque) as a plain 20, no flag in CAM_TRAFFIC_SIGNS:
# 64 drives (2026-12-12) had 26 car 20s against a map 25/30, all at schools (E Howard x22, W Morgan x3 route 21 t=642/
# 673/900 night, S Pennsylvania), each a "Press - for 25". The one real 20 (Foster Ave, Chicago) has the map at 20 too.
# Judged as the car's reading is read, before the map's limit ahead (take, raise) sees it as a new sign. The map's own
# limit stands for SCHOOL_BLANK_M of a map blank (a junction), or the 20 would come back as one; not longer (review
# 2026-12-12: a real 20 on an unmapped street, or with no GPS fix, would be set aside for 1000 m by the map's settled limit).
# A reading is judged once, as it is read: set aside, it stays aside until the car reads another sign. Route 1a t=3021 a
# toll plaza's 15 set aside on the map's 60 came back as a new sign once the blank passed SCHOOL_BLANK_M (15 for 5 s at 36 mph).
SCHOOL_CAR_MAX = 20 * CV.MPH_TO_MS  # m/s
SCHOOL_MAP_MIN = 25 * CV.MPH_TO_MS  # m/s
SCHOOL_BLANK_M = 150.

# speed_limit_vision publishes at 5 Hz; a reading older than this means the process stopped or the toggle is off.
VISION_MAX_AGE = 1.  # s

# Combined policy: two sources this close agree on the limit (map and car round differently).
VOTE_TOLERANCE = 2 * CV.MPH_TO_MS  # m/s

# Combined policy: a source dropping out is no evidence of a new limit. When the map goes blank (mapd at a junction, a
# lost fix), the limit it gave holds until the map returns, two sources agree, or the car reads a sign since the dropout.
MAP_SETTLE_S = 3.  # a map limit is held through a dropout only once it held this long (a cross street shows for 2-4 s)
DROPOUT_FRESH_S = 1.  # a car reading this close before the dropout came with it (the junction's own sign)
DROPOUT_HOLD_MAX_M = 1000.  # backstop: driven this far with no map, the held limit gives way
# a map limit far below the speed driven, that the car's reading contradicts, is an overpass or cross street matched
# for a few seconds (routes 138/186: 25-30 for 4-14 s at 52-67 mph on a freeway); it waits for the car or this long
CROSS_MATCH_GAP = 20 * CV.MPH_TO_MS  # m/s
CROSS_MATCH_S = 15.
# a map limit just shown that the car's reading contradicts, with nothing backing it, is often a cross street matched at
# a junction for 1-4 s (route 6d t=36: East Norwich 25 on a 30 road at the start of the drive, nothing settled yet).
# It is given at once (2026-12-06: waiting delayed prompts 5 s), but it is not the limit a map blank holds until the map's
# has held this long or the car or camera agrees (review: a 50 shown 3.5 s before a blank was held for 1000 m)
NEW_MAP_WAIT_S = 5.
# an on-ramp has no limit of its own in the map: the town limit held through the blank stayed until the car read the
# freeway's sign near the merge (route 86 t=480-498: "50 ahead @ 611 m" for 18 s while 30 held). A fast road's limit
# ahead, shown this long with the map blank and above the limit given, is given as the limit now (Combined and car first)
AHEAD_RAISE_S = 4.
AHEAD_RAISE_MIN = 50 * CV.MPH_TO_MS  # m/s; a slower road's limit ahead is not raised to before its sign (town streets)
AHEAD_RAISE_MAX_M = 800.  # only a fast road this close (ramps 478-701 m: routes 44/86/18f); not one kilometres on
AHEAD_RAISE_GAP_S = 1.  # the ahead value missing this briefly (a mapd frame) neither ends the raise nor restarts its clock
# a lower limit ahead taken on a road with no limit of its own (a freeway ramp: the street's limit at its end) is held while
# braking toward it: it dropped back out once the car slowed to near it or the ahead value missed a fix, and the freeway's
# limit came back on the ramp (StarPilot replay 2026-11-25 routes 43/44/85/186: 30 -> 50 -> 30, a + to 50 can apply unasked).
# Held until the map gives a limit of its own, another limit ahead, the car reads a new sign, or the car is this far past it.
# Only on a road with no limit of its own, left from a 50+ road: approaches on mapped or slow roads are unchanged (StarPilot 195d0258da)
AHEAD_TAKE_PAST_M = 100.
# A limit ahead is used only once mapd has kept showing it, with its distance counting down as the car drives toward it.
# Route 00000019 t=1776 (I-94, 80 mph): mapd, blank on the freeway, matched the overpass "38th Street" for one message
# and gave its 45 at 67 m; taken as an off-ramp's end, the session cut 80 to 63. Real off-ramps (routes 1c 5546, 60 898,
# 85 514, 89 871) show their 30 from 212-480 m out, every second, the distance falling with the car's travel.
AHEAD_TRACK_S = 0.8       # s between the first and the latest message showing the same limit ahead (two mapd messages at 1 Hz)
AHEAD_TRACK_TOL_M = 30.   # m a message's distance may differ from the previous one less the distance driven
# a first sighting this far out counts at once (off-ramps 212-480 m; the overpass 67 m), until the next message: an exit's
# gore sign (the freeway's limit, car 55 at route 1c 5545) would otherwise settle as the limit for the wait and ask "+"
AHEAD_FAR_M = 150.
AHEAD_VANISH_S = 2.       # s a taken limit ahead may be missing from mapd before it is dropped (not reached: not our road)
AHEAD_VANISH_LEFT_M = 20.  # m: missing this far before reaching it
# Combined policy: a source this far from both others, while those two are close, is a misread, not a vote: route 00000019
# t=3141/3272 the camera read 35 (an exit advisory) at 80 mph on the Tri-State while the map said 65 and the car 60; with no
# pair inside VOTE_TOLERANCE the order alone gave the camera's 35 ("Press - for 41").
OUTLIER_GAP = 15 * CV.MPH_TO_MS   # m/s from each of the other two
OUTLIER_PAIR = 6 * CV.MPH_TO_MS  # m/s the other two may differ (route 19: map 65, car 60; mapd and TSR round apart)
# Combined policy, readings that only repeat the road left: the camera holds its sign until the road changes and the car's
# TSR holds its last sign, so on an exit ramp both still give the freeway's limit and outvote the map's limit ahead
# (route 1e t=558 and route 20 t=1245, 2026-11-28: "Press - for 47" 27 s late, at 22 and 17 mph at the ramp's end). Once a
# limit ahead is taken off a fast road (AHEAD_TAKE_PAST_M), a reading read before that equal to the limit given then or to
# the map's settled limit (a gore's sign read as the map blanked, the freeway's own) is the road left, not this one; it
# counts again once it reads a new sign, the map gives that limit again, or this far on
LEFT_ROAD_MAX_M = 2000.
AHEAD_CONTRADICT_GAP = 10 * CV.MPH_TO_MS  # m/s: a limit ahead this far below the faster road's sign (route 21: 30 vs 50);
# a closer one is that road's own next limit (route 5e t=445: the car's 55 on the ramp, the freeway's 50 ahead)
# car first, a lower limit ahead reached with no early slow-down (the car already under it): when the map's own limit becomes
# it, the car's reading from before is the road left, as after an early slow-down (route 04 t=619 rule). Route 21 (11-28)
# t=1458: an exit's "30 ahead" first at 100 m, the driver already under 30; the map gave the street's 30 and car first kept
# the freeway's 50 for 53 s. The evidence is the car's own speed, not a size of drop: all 328 local routes (2026-12-12),
# 44 such moments, the map right 36 times and wrong 7: at or under the new limit both when it is reached and when the map
# gives it, 13 right and none wrong (a fixed 15/20 mph drop gave a map 35 on a freeway at 58-67 mph, route 18f t=2225).
# It ends with the map's own limit changing off it, or the car back at the road left's speed (LEFT_ROAD_SPEED_FRAC) for
# MAP_SETTLE_S: a wrong map value under slow traffic.
REACHED_AHEAD_M = 50.   # the limit ahead shown this close: reached
REACHED_LEFT_M = 300.   # m after it the map's own limit may still become it
LEFT_ROAD_SPEED_FRAC = 0.9  # of the road left's limit: still driving it, not slowing down a ramp
# Combined policy, a sign read on a road with no limit of its own: route 21 t=1116 (2026-11-28) on the I-43 on-ramp mapd gave
# "30 ahead @ 312 m" while the car had read the freeway's 50 on the ramp ("Press - for 36"). A camera or car reading that
# began after a slow road's own limit (under AHEAD_RAISE_MIN) ended and stands above it is the faster road's sign being
# joined (an untagged freeway's own new sign, read after a fast road's limit ended, is not): a lower limit ahead
# it contradicts is not braked for early nor taken. Off-ramps are unchanged: the signs read there (a gore's freeway limit,
# a ramp's) are below the road left.
# Combined policy, a camera reading nothing has backed: across 67 drives (2026-11-28) the camera beat the map's own limit on
# order alone 15 times, 7 of them misreads (route 21 t=472 a backlit yellow "45 MPH" advisory read as 40, route 1a t=2026 a
# US-45 route shield, route 20 t=903 a white 55 read as 45, route 67 t=162 a 40 on a dead-end street, route 19 t=3821 a 45
# at 70 mph); the one checked right (route 21 t=670) and both school zones had the car agreeing. With the map giving a
# limit (its own or one ahead), a camera reading decides on order only once another source has agreed with it (user,
# 2026-11-28).

# Car first, a limit that ends before it is of use is not given: the road left on it (card_map.CardGraph.limit_left) is shorter
# than the prompt's own time plus the speed change to it (|target^2 - v^2| / 2a). The car's sign and the card are the same Mazda
# data, so both show such stretches: S Iowa Ave, Milwaukee, a 25 street with its last 91 m at 35, "Press + for 42" in and out on
# every drive (13 in 11 drives 2026-12-13..16, none answered); S 27th St joined ~100 m before its 40 becomes 35, "+ for 48" then "- for 42".
STRETCH_PROMPT_S = 5.  # s, cruise_arbiter.PRE_ACTIVE_GUARD_PERIOD
STRETCH_ACCEL = 1.0  # m/s^2
CARD_LEFT_MAX_AGE = 1.6  # s, card_map.CARD_MAX_AGE_S
# the card may answer late (a junction, a crawl); a limit driven on this far stands: route 00000160--28 t=1155 (replay), a 40
# given for 32 s gave way to the 15 of the lot before it
STRETCH_JUDGE_M = 50.


class SpeedLimitResolver:
  limit_solutions: dict[custom.LongitudinalPlanSP.SpeedLimit.Source, float]
  distance_solutions: dict[custom.LongitudinalPlanSP.SpeedLimit.Source, float]
  v_ego: float
  speed_limit: float
  speed_limit_last: float
  speed_limit_final: float
  speed_limit_final_last: float
  distance: float
  source: custom.LongitudinalPlanSP.SpeedLimit.Source
  speed_limit_offset: float

  def __init__(self, CP=None):
    self.params = Params()
    self.frame = -1
    # swap to the upcoming lower limit once we are inside the braking distance the
    # platform can actually deliver (openpilot long coasts to it); the fixed LIMIT_ADAPT_ACC remains the no-CP fallback
    if CP is None:
      self._adapt_acc = LIMIT_ADAPT_ACC
    else:
      a_budget = OP_LONG_COAST_A if CP.openpilotLongitudinalControl else get_planning_limits(CP).a_budget
      self._adapt_acc = -COMMIT_FRAC * a_budget

    self._gps_location_service = get_gps_location_service(self.params)
    self.limit_solutions = {}  # Store for speed limit solutions from different sources
    self._map_vote_limit = 0.
    # AHEAD_TRACK_S, every policy: (limit ahead, first msg ns, last msg ns, its distance, first distance)
    self._ahead_track: tuple[float, int, int, float, float] | None = None
    # the lower limit ahead already braked for on a road with its own limit (held to its sign), its distance, frames missing,
    # and the road's own limit then
    self._adapt_latch, self._adapt_latch_left, self._adapt_latch_miss, self._adapt_latch_own = 0., 0., 0, 0.
    self._reset_hold()
    self.distance_solutions = {}  # Store for distance to current speed limit start for different sources

    self.policy = self.params.get("SpeedLimitPolicy", return_default=True)
    self.policy = get_sanitize_int_param(
      "SpeedLimitPolicy",
      Policy.min().value,
      Policy.max().value,
      self.params
    )
    self._policy_to_sources_map = {
      Policy.car_state_only: [SpeedLimitSource.car],
      Policy.map_data_only: [SpeedLimitSource.map],
      Policy.car_state_priority: [SpeedLimitSource.car, SpeedLimitSource.map],
      Policy.map_data_priority: [SpeedLimitSource.map, SpeedLimitSource.car],
      # user 2026-12-01: map, then car, then camera when no two agree (replay of 11 routes: same limits and prompts)
      Policy.combined: [SpeedLimitSource.map, SpeedLimitSource.car, SpeedLimitSource.vision],
      Policy.vision_priority: [SpeedLimitSource.vision, SpeedLimitSource.car, SpeedLimitSource.map],
    }
    self.source = SpeedLimitSource.none
    for source in ALL_SOURCES:
      self._reset_limit_sources(source)

    self.is_metric = self.params.get_bool("IsMetric")
    self.offset_type = get_sanitize_int_param(
      "SpeedLimitOffsetType",
      OffsetType.min().value,
      OffsetType.max().value,
      self.params
    )
    self.offset_value = self.params.get("SpeedLimitValueOffset", return_default=True)
    self.tier_offsets = self._read_tier_offsets()

    self.speed_limit = 0.
    self.speed_limit_last = 0.
    self.speed_limit_final = 0.
    self.speed_limit_final_last = 0.
    self.speed_limit_offset = 0.
    self._reading = 0.  # the current non-zero limit, its final, and how many frames it has held
    self._reading_final = 0.
    self._reading_frames = 0
    self._fallback: tuple[float, float] | None = None  # the held (limit, final) the current reading took over from
    self._before = (0., 0.)  # the last (limit, final) when the current reading began
    self._reading_source = SpeedLimitSource.none
    self._vision_alive = False  # speed_limit_vision publishing, with or without a sign

  def update_speed_limit_states(self) -> None:
    self.speed_limit_final = self.speed_limit + self.speed_limit_offset

    settle = int(LAST_LIMIT_SETTLE / DT_MDL)
    if self.speed_limit > 0.:
      if self.speed_limit != self._reading:
        self._before = (self.speed_limit_last, self.speed_limit_final_last)
        self._reading_source = self.source
        # only a reading that took over from a held one, with no dropout between, can give way to it
        if self._reading_frames >= settle:
          self._fallback = (self._reading, self._reading_final)
        elif self._reading <= 0.:
          self._fallback = None
        self._reading = self.speed_limit
        self._reading_frames = 0
      self._reading_frames += 1
      self._reading_final = self.speed_limit_final
      self.speed_limit_last = self.speed_limit
      self.speed_limit_final_last = self.speed_limit_final
    elif self._reading > 0.:
      # every source dropped out: a reading that never held does not raise the last limit
      if self._reading_frames < settle and self._reading_source == SpeedLimitSource.vision and self._vision_alive:
        # the camera withdrew a sign it read moments ago
        self.speed_limit_last, self.speed_limit_final_last = self._before
      elif self._reading_frames < settle and self._fallback is not None and self._fallback[0] < self._reading:
        self.speed_limit_last, self.speed_limit_final_last = self._fallback
      self._reading = 0.
      self._reading_frames = 0
      self._fallback = None

  @property
  def speed_limit_valid(self) -> bool:
    return self.speed_limit > 0.

  @property
  def speed_limit_last_valid(self) -> bool:
    return self.speed_limit_last > 0.

  def update_params(self):
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      # sanitized as at start: an out-of-range value made Policy()/the offset raise in plannerd (review 2026-11-30)
      policy = get_sanitize_int_param("SpeedLimitPolicy", Policy.min().value, Policy.max().value, self.params)
      if policy != self.policy:
        self._reset_hold()  # car first and Combined share the hold state: a switch starts clean (car first reset it every frame)
      self.policy = policy
      self.is_metric = self.params.get_bool("IsMetric")
      self.offset_type = get_sanitize_int_param("SpeedLimitOffsetType", OffsetType.min().value, OffsetType.max().value, self.params)
      self.offset_value = self.params.get("SpeedLimitValueOffset", return_default=True)
      self.tier_offsets = self._read_tier_offsets()

  def _read_tier_offsets(self) -> list[int]:
    # the app allows -30..30; clipped here too so a bad stored value cannot lift the cap far above the sign
    return [max(-TIER_OFFSET_MAX, min(TIER_OFFSET_MAX, int(self.params.get(p, return_default=True)))) for p in TIER_PARAMS]

  def _get_per_speed_offset(self, speed_limit: float) -> float:
    if speed_limit <= 0.:
      return 0.

    # pick the tier in the driver's unit; round so e.g. 50 km/h (13.889 m/s) never lands in tier 2 from float error
    if self.is_metric:
      limit = round(speed_limit * CV.MS_TO_KPH)
      bounds, to_ms = TIER_LIMITS_METRIC, CV.KPH_TO_MS
    else:
      limit = round(speed_limit * CV.MS_TO_MPH)
      bounds, to_ms = TIER_LIMITS_IMPERIAL, CV.MPH_TO_MS

    tier = next((i for i, upper in enumerate(bounds) if limit <= upper), len(bounds))
    return float(self.tier_offsets[tier] * to_ms)

  def _get_speed_limit_offset(self, speed_limit: float | None = None) -> float:
    speed_limit = self.speed_limit if speed_limit is None else speed_limit
    if self.offset_type == OffsetType.off:
      return 0
    elif self.offset_type == OffsetType.fixed:
      return float(self.offset_value * (CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS))
    elif self.offset_type == OffsetType.percentage:
      return float(self.offset_value * 0.01 * speed_limit)
    elif self.offset_type == OffsetType.per_speed:
      return self._get_per_speed_offset(speed_limit)
    else:
      raise NotImplementedError("Offset not supported")

  def _reset_limit_sources(self, source: custom.LongitudinalPlanSP.SpeedLimit.Source) -> None:
    self.limit_solutions[source] = 0.
    self.distance_solutions[source] = 0.

  def _get_from_car_state(self, sm: messaging.SubMaster) -> None:
    self._reset_limit_sources(SpeedLimitSource.car)
    speed_limit = sm['carStateSP'].speedLimit
    self.limit_solutions[SpeedLimitSource.car] = speed_limit if speed_limit >= CAR_LIMIT_MIN else 0.
    car = self.limit_solutions[SpeedLimitSource.car]
    if car > 0. and abs(car - self._school_aside) > .1:  # a policy switch clears it (_reset_hold)
      self._school_aside = car if self._school_reading() else 0.
    if self._school_aside > 0.:
      self._reset_limit_sources(SpeedLimitSource.car)  # read as no sign at all: neither a limit, a vote nor a new reading
    self.distance_solutions[SpeedLimitSource.car] = 0.

  def _get_from_vision(self, sm: messaging.SubMaster) -> None:
    self._reset_limit_sources(SpeedLimitSource.vision)
    speed_limit = sm['customReserved11'].speedLimit
    age = time.monotonic() - sm.logMonoTime['customReserved11'] * 1e-9
    self._vision_alive = -MAP_FIX_FUTURE_TOLERANCE <= age <= VISION_MAX_AGE
    if speed_limit >= CAR_LIMIT_MIN and self._vision_alive:
      self.limit_solutions[SpeedLimitSource.vision] = speed_limit

  def _get_from_map_data(self, sm: messaging.SubMaster) -> None:
    self._reset_limit_sources(SpeedLimitSource.map)
    self._map_vote_limit = 0.
    self._process_map_data(sm)

  @staticmethod
  def _message_age(sm: messaging.SubMaster, service: str) -> float | None:
    """Seconds since the last message of a service, on the monotonic clock it was logged on; None if too old (or
    logged in the future). unixTimestampMillis is wall-clock time and cannot be aged against monotonic."""
    age = time.monotonic() - sm.logMonoTime[service] * 1e-9
    if not -MAP_FIX_FUTURE_TOLERANCE <= age <= LIMIT_MAX_MAP_DATA_AGE:
      return None
    return age

  def _gps_fix_age(self, sm: messaging.SubMaster) -> float | None:
    """Age of the last GPS message, which must carry a fix; None without a current fix. Without one mapd keeps
    the last road it matched, and its limit must not reach the planner (routes 00000152-159)."""
    if not sm[self._gps_location_service].hasFix:
      return None
    return self._message_age(sm, self._gps_location_service)

  def _process_map_data(self, sm: messaging.SubMaster) -> None:
    map_data = sm['liveMapDataSP']

    if self._gps_fix_age(sm) is None:
      self._reset_ahead_raise()
      self._reset_ahead_take()
      self._miss_adapt_latch()
      self._reached = None  # REACHED_LEFT_M is not counted without a fix
      return

    # plannerd ignores liveMapDataSP liveness: a mapd that stopped publishing leaves its last limit in the SubMaster
    map_data_age = self._message_age(sm, 'liveMapDataSP')
    if map_data_age is None:
      self._reset_ahead_raise()
      self._reset_ahead_take()
      self._miss_adapt_latch()
      self._reached = None  # REACHED_LEFT_M is not counted without a fix
      return

    speed_limit = map_data.speedLimit if map_data.speedLimitValid else 0.
    next_speed_limit = map_data.speedLimitAhead if map_data.speedLimitAheadValid else 0.

    self._calculate_map_data_limits(sm, speed_limit, next_speed_limit, map_data_age)

  def _calculate_map_data_limits(self, sm: messaging.SubMaster, speed_limit: float, next_speed_limit: float,
                                 map_data_age: float) -> None:
    map_data = sm['liveMapDataSP']

    # mapd measures the distance from the localizer's position as it publishes, not from the last GPS fix, which
    # the localizer has already driven past: only the message's own age is still to come off
    distance_since_publish = self.v_ego * max(map_data_age, 0.)
    distance_to_speed_limit_ahead = max(0., map_data.speedLimitAheadDistance - distance_since_publish)

    self._map_vote_limit = speed_limit  # the vote compares the road's own limit, not one swapped in early from ahead
    self.limit_solutions[SpeedLimitSource.map] = speed_limit
    self.distance_solutions[SpeedLimitSource.map] = 0.

    # AHEAD_TRACK_S: the limit ahead counts once mapd has kept it, its distance falling with the car's travel
    msg_t = sm.logMonoTime['liveMapDataSP']
    if next_speed_limit > 0. and (self._ahead_track is None or msg_t != self._ahead_track[2]):
      d = map_data.speedLimitAheadDistance
      tr = self._ahead_track
      # once it counts, the same limit keeps counting: mapd's distance jumps by tens of metres in the last 50 m
      # (route 5e t=447 9 -> 20 m, route 67 t=117 18 -> 33 m), and a ramp's value can miss a message or two
      # (AHEAD_VANISH_S); a value missing longer starts over
      same = tr is not None and abs(tr[0] - next_speed_limit) <= .1 and (msg_t - tr[2]) * 1e-9 <= AHEAD_VANISH_S + 1.
      # until it has counted AHEAD_TRACK_S, each message must agree with the last (a far first sighting included)
      confirmed = same and (tr[2] - tr[1]) * 1e-9 >= AHEAD_TRACK_S
      if same and (confirmed or abs(tr[3] - self.v_ego * (msg_t - tr[2]) * 1e-9 - d) <= AHEAD_TRACK_TOL_M):
        self._ahead_track = (tr[0], tr[1], msg_t, d, tr[4])
      else:
        # a new value may count at once from far away; the same value jumping about (not counting down) may not
        self._ahead_track = (next_speed_limit, msg_t, msg_t, d, 0. if same else d)
    tracked = next_speed_limit > 0. and self._ahead_track is not None and self._ahead_counts(self._ahead_track)

    # FIXME-SP: this is not working as expected
    # only a lower limit ahead is braked for early: above both, a higher one would lift the current limit before its sign
    swapped = False
    if tracked and 0. < next_speed_limit < self.v_ego and (speed_limit <= 0. or next_speed_limit < speed_limit):
      # on a road with its own limit, coast to the speed a confirm would set there (the limit plus the driver's offset),
      # not the bare limit: route 23 t=160 (2026-11-30) 36 mph toward a 25 asked "- for 30" 240 m / 15 s before the sign;
      # to 30 it is ~110 m. A road with none (an exit ramp) keeps the bare limit: it takes the street's limit at the ramp's
      # start (replay route 20 t=1247: with the offset the "- for 47" came at the ramp's end, 17 mph)
      target = next_speed_limit + (self._get_speed_limit_offset(next_speed_limit) if speed_limit > 0. else 0.)
      adapt_time = (target - self.v_ego) / self._adapt_acc
      adapt_distance = self.v_ego * adapt_time + 0.5 * self._adapt_acc * adapt_time ** 2

      latched = speed_limit > 0. and abs(self._adapt_latch - next_speed_limit) <= .1
      if distance_to_speed_limit_ahead <= adapt_distance or latched:
        if speed_limit > 0. or abs(self._adapt_latch - next_speed_limit) > .1:
          self._adapt_latch_own = speed_limit  # a one-frame own-limit blank keeps the road's limit it was taken on
        self._adapt_latch, self._adapt_latch_left, self._adapt_latch_miss = next_speed_limit, distance_to_speed_limit_ahead, 0
        swapped = True
        self.limit_solutions[SpeedLimitSource.map] = next_speed_limit
        self.distance_solutions[SpeedLimitSource.map] = distance_to_speed_limit_ahead
        # off a fast road only (the limit given is the freeway's): an untagged town street is unchanged (review 2026-11-26)
        # car first: only a limit well below the one given (AHEAD_CONTRADICT_GAP) is an exit's street. One above it is lower
        # only than the speed driven (route 1c t=2216: the car's 55, "60 ahead" at 69 mph), one a few mph under it is the same
        # road's next limit (route 19 t=2384: the car's 70, "65 ahead", the map blank 2 s): taken, the car was the road left
        # for 2000 m
        if speed_limit <= 0. and (self._ahead_take is not None or (self._given >= AHEAD_RAISE_MIN - .1 and (
            Policy(self.policy) != Policy.car_state_priority or next_speed_limit < self._given - AHEAD_CONTRADICT_GAP))):
          if self._ahead_take is None or abs(self._ahead_take[0] - next_speed_limit) > .1:
            self._ahead_take = (next_speed_limit, self.limit_solutions[SpeedLimitSource.car])
          self._ahead_take_left = distance_to_speed_limit_ahead
          self._ahead_take_frame = self.frame
    if self._adapt_latch > 0. and not swapped:
      # a lower limit ahead taken on a road with its own limit holds to its sign: the car slowed to the target early (a
      # lead, a curve, a red light, the driver's -), a one-frame own-limit blank, or mapd missing the ahead value a message
      # or two (AHEAD_VANISH_S) put the road's own limit back for the last ~110 m ("+ for 40" before the 25, review
      # 2026-11-30). It ends at the sign (the road's own limit changes: reaching it, or another stretch of road), on another
      # limit ahead, or either value missing longer (a blank own limit too: stopped before the sign, review 3)
      same = next_speed_limit <= 0. or abs(next_speed_limit - self._adapt_latch) <= .1
      own_same = self._adapt_latch_own > 0. and (speed_limit <= 0. or abs(speed_limit - self._adapt_latch_own) <= .1)
      self._adapt_latch_miss = self._adapt_latch_miss + 1 if next_speed_limit <= 0. or speed_limit <= 0. else 0
      self._adapt_latch_left = self._adapt_latch_left - self.v_ego * DT_MDL if next_speed_limit <= 0. else distance_to_speed_limit_ahead
      if own_same and same and self._adapt_latch_miss < int(AHEAD_VANISH_S / DT_MDL):
        self.limit_solutions[SpeedLimitSource.map] = self._adapt_latch
        self.distance_solutions[SpeedLimitSource.map] = max(0., self._adapt_latch_left)
      else:
        # car first: the sign reached (the road's own limit is now the one braked for), well below the road left: the car's
        # reading from before is that road's until it reads a new sign (route 04 t=619: on the street's 30 the car still
        # showed the freeway's 55 and car first gave it back; the card gives an exit ramp its own limit, so an exit ends here)
        if (Policy(self.policy) == Policy.car_state_priority and speed_limit > 0. and abs(speed_limit - self._adapt_latch) <= .1 and
            self._adapt_latch_own - self._adapt_latch >= AHEAD_CONTRADICT_GAP and self._left_limit <= 0.):
          self._left_limit, self._left_frame, self._left_m = self._adapt_latch_own, self.frame, 0.
          self._left_limits = (self._adapt_latch_own,)
        self._reset_adapt_latch()
    # REACHED_AHEAD_M: a lower limit ahead reached, then the map's own limit is it: the car's older reading is the road left
    car = self.limit_solutions[SpeedLimitSource.car]
    if Policy(self.policy) == Policy.car_state_priority:
      if (tracked and distance_to_speed_limit_ahead <= REACHED_AHEAD_M and self.v_ego <= next_speed_limit + .1 and
          0. < next_speed_limit <= car - AHEAD_CONTRADICT_GAP + .1):
        self._reached, self._reached_m = (next_speed_limit, car), 0.
      elif self._reached is not None:
        self._reached_m += self.v_ego * DT_MDL
        val, car_then = self._reached
        if (speed_limit > 0. and abs(speed_limit - val) <= .1 and self.v_ego <= val + .1 and
            self._left_limit <= 0.):  # a newer sign is no road left
          self._left_limit, self._left_frame, self._left_m = car_then, self.frame, 0.
          self._left_limits = (car_then,)
          self._reached = None
          self._reached_left, self._reached_fast = (val, car_then, self.frame), 0
        elif self._reached_m > REACHED_LEFT_M or (next_speed_limit > 0. and abs(next_speed_limit - val) > .1):
          self._reached = None
      if self._reached_left is not None:
        val, car_then, frame = self._reached_left
        self._reached_fast = self._reached_fast + 1 if self.v_ego >= LEFT_ROAD_SPEED_FRAC * car_then else 0
        if self._left_limit <= 0. or abs(self._left_limit - car_then) > .1 or self._left_frame != frame:
          self._reached_left = None  # ended another way (a new sign, LEFT_ROAD_MAX_M), or another rule's road left now
        elif (speed_limit > 0. and abs(speed_limit - val) > .1) or self._reached_fast >= int(MAP_SETTLE_S / DT_MDL):
          self._left_limit, self._left_frame, self._left_m, self._left_limits = 0., 0, 0., ()
          self._reached_left = None
    if self._ahead_take is not None and self._ahead_take_frame != self.frame:
      take, car_then = self._ahead_take
      car_now = self.limit_solutions[SpeedLimitSource.car]
      self._ahead_take_left -= self.v_ego * DT_MDL
      self._ahead_take_missing = self._ahead_take_missing + 1 if next_speed_limit <= 0. else 0
      vanished = self._ahead_take_missing >= int(AHEAD_VANISH_S / DT_MDL) and self._ahead_take_left > AHEAD_VANISH_LEFT_M
      if (speed_limit > 0. or (next_speed_limit > 0. and (abs(next_speed_limit - take) > .1 or not tracked)) or vanished or
          (car_now > 0. and abs(car_now - car_then) > VOTE_TOLERANCE) or self._ahead_take_left < -AHEAD_TAKE_PAST_M):
        # LEFT_ROAD_MAX_M: the same value no longer counting down, or gone far off with the car still at the road left's speed
        # (it did not exit), was not this road's limit ahead. Gone while slowing down the ramp is mapd missing a fix or two:
        # route 20 t=1254 (2026-11-28) "40 ahead" missing 2.2 s at 38 mph, the freeway's 55 came back ("+ for 65")
        at_left_speed = bool(self._left_limits) and self.v_ego >= LEFT_ROAD_SPEED_FRAC * max(self._left_limits)
        self._take_not_ours = ((vanished and at_left_speed) or
                               (next_speed_limit > 0. and abs(next_speed_limit - take) <= .1 and not tracked))
        self._reset_ahead_take()
      else:
        self.limit_solutions[SpeedLimitSource.map] = take
        self.distance_solutions[SpeedLimitSource.map] = max(0., self._ahead_take_left)

    # the on-ramp raise: its clock runs per value shown with the map blank; it starts raising only above the limit given,
    # and then keeps raising while that value shows (the limit given becomes the raised one)
    # a sign the car reads after the raise began ends it (review: a work-zone 40 on the ramp), until the ahead value changes
    car = self.limit_solutions[SpeedLimitSource.car]
    if speed_limit > 0.:
      self._reset_ahead_raise()
    elif next_speed_limit >= AHEAD_RAISE_MIN - .1 and distance_to_speed_limit_ahead <= AHEAD_RAISE_MAX_M:
      self._ahead_raise_seen = self.frame
      if abs(next_speed_limit - self._ahead_raise) > .1:
        self._reset_ahead_raise()
        self._ahead_raise, self._ahead_raise_frame, self._ahead_raise_seen = next_speed_limit, self.frame, self.frame
    elif self.frame - self._ahead_raise_seen > int(AHEAD_RAISE_GAP_S / DT_MDL):
      self._reset_ahead_raise()
    if self._ahead_raising and car > 0. and abs(car - self._ahead_raise_car) > VOTE_TOLERANCE:
      self._ahead_raising, self._ahead_raise_done = False, True
    if (self._votes() and self._ahead_raise > 0. and not self._ahead_raise_done and
        not self._ahead_raising and self.frame - self._ahead_raise_frame >= int(AHEAD_RAISE_S / DT_MDL) and
        self._ahead_raise > self._given + VOTE_TOLERANCE):
      self._ahead_raising, self._ahead_raise_car = True, car
    if self._ahead_raising:
      self.limit_solutions[SpeedLimitSource.map] = self._ahead_raise
      self.distance_solutions[SpeedLimitSource.map] = 0.

  @staticmethod
  def _ahead_counts(track: tuple[float, int, int, float, float]) -> bool:
    """AHEAD_TRACK_S: shown in messages AHEAD_TRACK_S apart, or first seen AHEAD_FAR_M or more away and every message since
    agreeing (a message that disagrees starts the track over with no far credit)."""
    _, first, last, _, first_d = track
    return (last - first) * 1e-9 >= AHEAD_TRACK_S or first_d >= AHEAD_FAR_M

  def _miss_adapt_latch(self) -> None:
    """No fix or no mapd: a dropout as short as a mapd gap (AHEAD_VANISH_S) keeps the swap to the sign. Review
    2026-11-30: one frame without a fix 60 m before a 25, the car already slowed under the 30 target, put the 30 back
    for the rest of the approach ("+ for 36" before the 25); 26 fix drops in 13 of 68 drives."""
    if self._adapt_latch <= 0.:
      return
    self._adapt_latch_miss += 1
    self._adapt_latch_left -= self.v_ego * DT_MDL
    if self._adapt_latch_miss >= int(AHEAD_VANISH_S / DT_MDL) or self._adapt_latch_left <= 0.:
      self._reset_adapt_latch()

  def _reset_adapt_latch(self) -> None:
    self._adapt_latch, self._adapt_latch_left, self._adapt_latch_miss, self._adapt_latch_own = 0., 0., 0, 0.

  def _reset_ahead_take(self) -> None:
    """AHEAD_TAKE_PAST_M: the (limit ahead, car's reading) when it was taken on a road with no limit, the metres still to it."""
    self._ahead_take: tuple[float, float] | None = None
    self._ahead_take_left, self._ahead_take_frame = 0., -1
    self._ahead_take_missing = 0  # frames mapd has shown no limit ahead while one is taken

  def _reset_ahead_raise(self) -> None:
    """The on-ramp raise (AHEAD_RAISE_S): the ahead limit, since when, last seen, raising, the car's reading then, ended."""
    self._ahead_raise, self._ahead_raise_frame, self._ahead_raise_seen = 0., 0, -10 ** 9
    self._ahead_raising, self._ahead_raise_car, self._ahead_raise_done = False, 0., False

  def _votes(self) -> bool:
    """Combined, and car first (policy 2) with its own order [car, map]: the limit ahead (early slow-down, an exit ramp's
    take, the on-ramp raise), the road left's readings, the map dropout hold and the cross match work the same in both.
    Car first ran none of it: route 1f t=621.6 (2026-12-12) on the I-43 exit to Howard Ave mapd gave "30 ahead @ 309 m"
    with the map's own 55 agreeing with the car's 55, and the car's 55 stayed the limit ("Press + for 65" on the ramp) until
    the car read the street's 30 at its end, 36 s later. Where car and map disagree with no limit ahead in play, the car
    still wins (order)."""
    return Policy(self.policy) in (Policy.combined, Policy.car_state_priority)

  def _get_source_solution_according_to_policy(self) -> custom.LongitudinalPlanSP.SpeedLimit.Source:
    sources = self._policy_to_sources_map[Policy(self.policy)]
    if self._votes():
      # 2 of 3 decide: routes 45/48 the camera read 40/45 on the highway for 10-14% of the time while map and car both
      # said 55/70; the first source in order that another agrees with wins, and only with no agreement the order alone
      # LEFT_ROAD_MAX_M: a reading repeating the road left is no vote here
      # car first: while the on-ramp raise runs, a town reading (under AHEAD_RAISE_MIN) is the one it started on (a new
      # one ends the raise): the raise is the limit, as the map first in order gives it under Combined. A fast road's sign
      # stays (route 1c t=2797: the car's 60 on a freeway with no map limit, "65 ahead @ 684 m")
      found = [s for s in sources if self.limit_solutions[s] > 0. and not (s in self._read and self._left_road(s)) and
               not (s == SpeedLimitSource.car and self._ahead_raising and Policy(self.policy) == Policy.car_state_priority and
                    self.limit_solutions[s] < AHEAD_RAISE_MIN - .1)]
      sources = [s for s in sources if s in found or self.limit_solutions[s] <= 0.]
      if len(found) == 3:
        # OUTLIER_GAP: one source far from both others, those two close, is left out of the vote and the order
        for s in found:
          a, b = (self.limit_solutions[o] for o in found if o != s)
          if abs(a - b) <= OUTLIER_PAIR and min(abs(self.limit_solutions[s] - a), abs(self.limit_solutions[s] - b)) > OUTLIER_GAP:
            sources = [o for o in sources if o != s]
            found = [o for o in found if o != s]
            break
      for source in found:
        if any(abs(self.limit_solutions[source] - self.limit_solutions[other]) <= VOTE_TOLERANCE for other in found if other != source):
          if source == SpeedLimitSource.vision:
            self._vision_outvoted = False  # backed once (route 84 t=564: the car read the school 20 too): a sign like any other
          return source
      # route 6a t=195: map had already taken its 25 ahead while map and car both said 30 -> no agreement, a school 20 won.
      # With no other majority, a source agreeing with the map's own limit (not the one ahead) still backs the map
      if SpeedLimitSource.map in found and self._map_vote_limit > 0. and any(
          abs(self._map_vote_limit - self.limit_solutions[other]) <= VOTE_TOLERANCE for other in found if other != SpeedLimitSource.map):
        return SpeedLimitSource.map
      # a camera reading nothing has backed does not decide on order against a limit the map gives: its own, or one ahead
      # it is braking for or has taken (route 21 t=1059: a camera 45 at the Fond du Lac exit over the street's 35 ahead)
      vision, map_limit = self.limit_solutions[SpeedLimitSource.vision], self.limit_solutions[SpeedLimitSource.map]
      if self._vision_outvoted and SpeedLimitSource.map in found and abs(vision - map_limit) > VOTE_TOLERANCE:
        sources = [s for s in sources if s != SpeedLimitSource.vision]
      for source in sources:
        if source in found:
          return source
      return SpeedLimitSource.none
    # They are ordered in the order of preference, so we pick the first that's non-zero
    for source in sources:
      if self.limit_solutions[source] > 0.:
        return source
    return SpeedLimitSource.none

  def _resolve_limit_sources(self, sm: messaging.SubMaster) -> tuple[float, float, custom.LongitudinalPlanSP.SpeedLimit.Source]:
    """Get limit solutions from each data source"""
    self._get_from_car_state(sm)
    self._get_from_map_data(sm)
    self._get_from_vision(sm)
    if self._map_vote_limit > 0.:
      self._school_ref, self._school_blank_m = self._map_vote_limit, 0.
    else:
      self._school_blank_m += self.v_ego * DT_MDL
      if self._school_blank_m > SCHOOL_BLANK_M:
        self._school_ref = 0.
    if self._votes():
      self._track_readings()

    source = self._get_source_solution_according_to_policy()
    speed_limit = self.limit_solutions[source] if source else 0.
    distance = self.distance_solutions[source] if source else 0.

    if self._votes():
      out = self._hold_on_evidence(speed_limit, distance, source)
      self._given, self._given_distance, self._given_source = out
      if Policy(self.policy) == Policy.car_state_priority:
        return self._skip_short_stretch(sm, *out)
      return out
    self._reset_hold()

    return speed_limit, distance, source

  def _card_left(self, sm: messaging.SubMaster, limit: float) -> tuple[float, float] | None:
    """(m left on this limit, the limit after it or 0) when the card has the car on a road with this very limit."""
    card = sm['customReserved12']
    age = self._message_age(sm, 'customReserved12')
    if card.cardLimitLeft < 0. or age is None or age > CARD_LEFT_MAX_AGE or abs(card.cardLimit * CV.MPH_TO_MS - limit) > VOTE_TOLERANCE:
      return None
    return max(0., card.cardLimitLeft - self.v_ego * max(age, 0.)), card.cardLimitNext * CV.MPH_TO_MS

  def _skip_short_stretch(self, sm: messaging.SubMaster, limit: float, distance: float, source):
    """STRETCH_PROMPT_S: in place of a limit that ends too soon, the one after it when that is lower, else the one before it.
    Never above both the stretch's own limit and the one after it (a freeway's limit is not kept on the street an exit ends
    at), and never the one after it before its sign when that is higher. With neither, the stretch's own limit as before.
    Judged once, at the card's first answer within STRETCH_JUDGE_M of the stretch's start: slowing down on it does not bring its prompt late."""
    if limit <= 0.:
      # a lot or an unmapped piece: a skipped limit after it is judged again, what stood for it holds until the card answers
      if self._stretch_held > 0.:
        self._stretch_judged, self._stretch_left, self._stretch_m = False, max(0., self._stretch_left), 0.
      self._stretch_blank_m += self.v_ego * DT_MDL
      if self._stretch_blank_m > SCHOOL_BLANK_M:
        self._reset_stretch()
      return limit, distance, source
    self._stretch_blank_m = 0.
    if abs(limit - self._stretch) > .1:
      # one given early from ahead was asked for before its sign: not judged
      self._stretch, self._stretch_before, self._stretch_held, self._stretch_judged = limit, self._stretch_out, 0., distance > 0.
      self._stretch_m = 0.
    self._stretch_m += self.v_ego * DT_MDL
    if self._stretch_m > STRETCH_JUDGE_M and self._stretch_held <= 0.:
      self._stretch_judged = True
    card = self._card_left(sm, limit)
    if card is not None:
      left, after = card
      if self._stretch_held > 0. and left > self._stretch_left + AHEAD_TRACK_TOL_M:
        self._stretch_judged = False  # more road left than before: another road with the same limit
      if not self._stretch_judged:
        self._stretch_judged, self._stretch_held = True, 0.
        target = limit + self._get_speed_limit_offset(limit)
        if left < self.v_ego * STRETCH_PROMPT_S + abs(target ** 2 - self.v_ego ** 2) / (2. * STRETCH_ACCEL):
          if 0. < after < limit:
            self._stretch_held = after
          elif self._stretch_before <= max(limit, after) + .1:
            self._stretch_held = self._stretch_before
      self._stretch_left = left
    else:
      self._stretch_left -= self.v_ego * DT_MDL
      if self._stretch_left < -AHEAD_TRACK_TOL_M:
        self._stretch_held = 0.  # driven past its end and the sources still give it: it goes on
    self._stretch_out = limit
    if self._stretch_held > 0.:
      self._stretch_out, distance = self._stretch_held, 0.
    return self._stretch_out, distance, source

  def _reset_stretch(self) -> None:
    self._stretch, self._stretch_out = 0., 0.  # the limit the sources give, and the one given for it
    self._stretch_before = 0.  # the one given before it
    self._stretch_held = 0.  # given in its place; 0: its own
    self._stretch_judged = False
    self._stretch_left, self._stretch_blank_m = 0., 0.
    self._stretch_m = 0.  # driven on it

  def _school_reading(self) -> bool:
    """Car first: SCHOOL_CAR_MAX, a car reading the map's own limit (last frame's, held SCHOOL_BLANK_M) is well above."""
    car = self.limit_solutions[SpeedLimitSource.car]
    return (Policy(self.policy) == Policy.car_state_priority and 0. < car <= SCHOOL_CAR_MAX + .1 and
            self._school_ref >= SCHOOL_MAP_MIN - .1)

  def _fresh_new(self, source) -> bool:
    """A reading that began after the map's own limit ended, above that limit: the faster road's sign."""
    limit, since = self._read[source]
    return (self.limit_solutions[source] > 0. and self._own_end_frame is not None and since >= self._own_end_frame and
            0. < self._map_settled < AHEAD_RAISE_MIN - .1 and limit > self._map_settled + VOTE_TOLERANCE)

  def _gore_reading(self, car: float) -> bool:
    """Car first: a sign the car reads while an exit ramp's limit ahead is taken, at or above the road left's limit, is the
    gore's (the freeway's own), not the ramp's. Route 04 t=589.3 (2026-12-03): the take of "30 ahead @ 313 m" began and
    0.05 s later the car read the freeway's 55; car first gave the 55 for 31 s down the ramp (Combined: the map first)."""
    return (Policy(self.policy) == Policy.car_state_priority and self._ahead_take is not None and self._left_limit > 0. and
            car >= self._left_limit - VOTE_TOLERANCE)

  def _left_road(self, source) -> bool:
    """LEFT_ROAD_MAX_M: a reading read before the limit ahead was taken that repeats the limit given then."""
    limit, since = self._read[source]
    return (self._left_limit > 0. and self.limit_solutions[source] > 0. and since < self._left_frame and
            any(abs(limit - left) <= VOTE_TOLERANCE for left in self._left_limits))

  def _track_readings(self) -> None:
    own = self._map_vote_limit
    for s in self._read:
      if s == SpeedLimitSource.vision and Policy(self.policy) == Policy.car_state_priority:
        continue  # car first: the camera is no source, its readings neither vote nor end a limit ahead (review 2026-12-12)
      limit = self.limit_solutions[s]
      if limit > 0. and abs(limit - self._read[s][0]) > .1:  # a reading gone and back with the same value is not new
        self._read[s] = (limit, self.frame)
        if s == SpeedLimitSource.vision:
          self._vision_outvoted = True  # a new reading: not backed yet
    if own <= 0. < self._own_prev:
      self._own_end_frame = self.frame
    self._own_prev = own
    limit, since = self._read[SpeedLimitSource.car]
    if self._ahead_take is not None and since == self.frame and self._gore_reading(limit):
      self._left_frame = self.frame + 1  # read now: the road left from here on (_left_road counts readings before it)
      self._left_limits += (limit,)

    # a lower limit ahead (early slow-down or take) on a road with no limit of its own, that a new sign read here contradicts
    map_limit = self.limit_solutions[SpeedLimitSource.map]
    if own <= 0. < map_limit and not self._ahead_raising and any(
        self._fresh_new(s) and self.limit_solutions[s] > map_limit + AHEAD_CONTRADICT_GAP for s in self._read):
      self.limit_solutions[SpeedLimitSource.map] = 0.
      self.distance_solutions[SpeedLimitSource.map] = 0.
      self._reset_ahead_take()

    if self._left_limit > 0.:
      self._left_m += self.v_ego * DT_MDL
      # a limit ahead dropped well before reaching it was not this road's (AHEAD_VANISH_S): the road left still holds
      dropped_far = self._ahead_take is None and own <= 0. and self._take_not_ours and self._left_take_left > AHEAD_VANISH_LEFT_M
      if ((own > 0. and any(abs(own - left) <= VOTE_TOLERANCE for left in self._left_limits)) or self._left_m >= LEFT_ROAD_MAX_M or
          dropped_far or
          not any(self._left_road(s) for s in self._read)):
        self._left_limit, self._left_frame, self._left_m = 0., 0, 0.
    if self._ahead_take is not None:
      self._left_take_left = self._ahead_take_left
    elif self._left_limit <= 0.:
      self._left_take_left = 0.
    take_began = self._ahead_take is not None and not self._take_prev
    self._take_prev = self._ahead_take is not None
    if take_began:
      self._take_not_ours = False
    if take_began and self._left_limit <= 0. and self._given >= AHEAD_RAISE_MIN - .1:
      self._left_limit, self._left_frame, self._left_m = self._given, self.frame, 0.
      self._left_limits = tuple(x for x in (self._given, self._map_settled) if x > 0.)
      if not any(self._left_road(s) for s in self._read):
        self._left_limit, self._left_frame = 0., 0

  def _usable_in_dropout(self, source: custom.LongitudinalPlanSP.SpeedLimit.Source) -> bool:
    """While the map is blank: a source another one agrees with, or the car having read a sign since (or just before)."""
    limit = self.limit_solutions[source]
    backed = any(abs(limit - self.limit_solutions[other]) <= VOTE_TOLERANCE
                 for other in ALL_SOURCES if other != source and self.limit_solutions[other] > 0.)
    # car first: the car's reading is not one the map outvoted, a blank map does not bring the map's limit back over it
    # (route 1a t=3012: the car read 30 on a 40 road 2.5 s before the map blanked; the 40 came back for 9 s)
    fresh = source == SpeedLimitSource.car and (Policy(self.policy) == Policy.car_state_priority or
                                                self._car_read_frame >= self._dropout_frame - int(DROPOUT_FRESH_S / DT_MDL))
    return limit > 0. and (backed or fresh)

  def _reset_hold(self) -> None:
    self._out, self._out_frame, self._out_settled = 0., 0, 0.  # the limit given, since when, and the last one that held
    self._map_own, self._map_own_frame, self._map_settled = 0., 0, 0.  # the same for the map's own limit
    self._dropout_frame: int | None = None
    self._map_cleared = False  # DROPOUT_HOLD_MAX_M cleared the map's settled limit (not the start of a drive)
    self._dropout_m = 0.
    self._dropout_limit = 0.
    self._cross: tuple[int, float, float] | None = None  # (since, the map limit waited on, the limit held)
    self._car_reading = 0.
    self._school_ref, self._school_blank_m = 0., 0.  # SCHOOL_BLANK_M: the map's own limit last shown, metres blank since
    self._school_aside = 0.  # the car's reading set aside as a school zone's, until it reads another sign
    self._reached: tuple[float, float] | None = None  # REACHED_AHEAD_M: (the lower limit ahead reached, the car's reading)
    self._reached_m = 0.
    self._reached_left: tuple[float, float, int] | None = None  # the road left this rule set: (limit given, car's reading, frame)
    self._reached_fast = 0  # frames at the road left's speed since
    self._given, self._given_distance, self._given_source = 0., 0., SpeedLimitSource.none  # the limit given last, held ones included
    self._wait_since: int | None = None  # the new-map wait: its first frame, the last frame it applied, the limit it holds
    self._wait_last = 0
    self._wait_held = 0.
    self._car_read_frame = -10 ** 9  # when the car last read a new limit
    self._read = {SpeedLimitSource.vision: (0., -10 ** 9), SpeedLimitSource.car: (0., -10 ** 9)}  # (reading, frame it began)
    self._vision_outvoted = False  # the camera's current reading has not been backed by another source yet
    self._left_take_left = 0.  # metres to the taken limit ahead, last frame it was taken
    self._take_prev = False  # a limit ahead was taken last frame: the road left is armed only as a take begins
    self._take_not_ours = False  # the take ended as not this road's: vanished far off, or no longer counting down
    self._own_prev = 0.
    self._own_end_frame: int | None = None  # when the map's own limit last ended
    self._left_limit, self._left_frame, self._left_m = 0., 0, 0.  # LEFT_ROAD_MAX_M: the road left, when, metres since
    self._left_limits: tuple[float, ...] = ()  # the limits that stand for the road left (given then, the map's settled)
    self._reset_ahead_raise()
    self._reset_ahead_take()
    self._reset_stretch()

  def _hold_on_evidence(self, speed_limit: float, distance: float, source: custom.LongitudinalPlanSP.SpeedLimit.Source):
    """Combined: the limit changes on evidence of a new one, not on a source dropping out. Routes 54/66/67/6a "Press +
    for 41" and 6c "Press - for 29": mapd blanked at a junction and the car's older reading, outvoted until then, took over."""
    settle = int(MAP_SETTLE_S / DT_MDL)
    car, own = self.limit_solutions[SpeedLimitSource.car], self._map_vote_limit
    # LEFT_ROAD_MAX_M: a car reading repeating the road left neither contradicts the map nor stands in for it
    car_now = 0. if self._left_road(SpeedLimitSource.car) else car
    if car > 0. and abs(car - self._car_reading) > .1:
      self._car_read_frame = self.frame
    if car > 0.:
      self._car_reading = car
    # the map's own limit settles on its own clock: which source won the vote (the camera agreeing with it) does not matter
    # a limit settles only while shown without a break: a blank restarts its clock (review: 50, blank, 50 for a frame)
    if own <= 0.:
      self._map_own = 0.
    elif abs(own - self._map_own) > .1:
      self._map_own, self._map_own_frame = own, self.frame
    elif self.frame - self._map_own_frame >= settle:
      self._map_settled = own
      self._map_cleared = False

    dropout = self.limit_solutions[SpeedLimitSource.map] <= 0. and self._map_settled > 0. and self._out_settled > 0.
    if not dropout:
      self._dropout_frame = None
      self._dropout_m = 0.
    else:
      if self._dropout_frame is None:
        self._dropout_frame, self._dropout_limit = self.frame, self._out_settled
      self._dropout_m += self.v_ego * DT_MDL
      if self._dropout_m >= DROPOUT_HOLD_MAX_M:
        self._map_settled = 0.  # no map this far: what the sources give now stands
        self._map_cleared = True
      elif source == SpeedLimitSource.none and any(self._left_road(s) for s in self._read):
        # LEFT_ROAD_MAX_M left out the only readings: the limit given last stays (a ramp's taken limit, not the road left's)
        self._out = 0.
        return (self._given, 0., self._given_source) if self._given > 0. else (self._dropout_limit, 0., SpeedLimitSource.map)
      elif source not in (SpeedLimitSource.map, SpeedLimitSource.none):
        usable = [s for s in self._policy_to_sources_map[Policy(self.policy)] if self._usable_in_dropout(s)]
        if not usable:
          self._out = 0.
          return self._dropout_limit, 0., SpeedLimitSource.map
        source = usable[0]
        speed_limit, distance = self.limit_solutions[source], self.distance_solutions[source]

    # once waiting on a cross match, it waits until the car agrees, the map moves on, or CROSS_MATCH_S: not re-judged
    # every frame on a speed or a car reading that flickers
    if self._cross is not None:
      since, waited_on, _ = self._cross
      if abs(own - waited_on) > .1 or (car > 0. and abs(car - own) <= VOTE_TOLERANCE) or self.frame - since >= int(CROSS_MATCH_S / DT_MDL):
        self._cross = None
    # against the map's settled limit, or after a long map blank cleared it (DROPOUT_HOLD_MAX_M) the limit settled since:
    # route 0000001a t=2714 the map came back after 92 s blank on the Tri-State with "I 294 EXPR" 15 at 50 mph, car 55
    ref = self._map_settled if self._map_settled > 0. else (self._out_settled if self._map_cleared else 0.)
    # a camera reading backing the map's own limit is evidence: no wait (map -> car -> camera now names the map there)
    vision = self.limit_solutions[SpeedLimitSource.vision]
    vision_backs = vision > 0. and abs(vision - own) <= VOTE_TOLERANCE and not (SpeedLimitSource.vision in self._read and
                                                                                 self._left_road(SpeedLimitSource.vision))
    if (self._cross is None and source == SpeedLimitSource.map and not vision_backs and self._out_settled > 0. and 0. < own < ref - VOTE_TOLERANCE and
        own < self.v_ego - CROSS_MATCH_GAP and abs(car_now - ref) <= VOTE_TOLERANCE):
      self._cross = (self.frame, own, self._out_settled)
    if self._cross is not None:
      self._out = 0.
      return self._cross[2], 0., SpeedLimitSource.map

    # a new map limit the car contradicts, that nothing backs, is given at once but for NEW_MAP_WAIT_S does not become the
    # limit a map blank holds (the one settled so far stays that). The
    # clock is per limit held: the map changing value or blanking for less than the wait does not restart it, another
    # source agreeing with the map ends it, and holding a different limit starts a new one (review: junctions < 5 s apart).
    # Not while a limit ahead is in play (review: an off-ramp's early slow-down, a car agreeing with the ahead, an ahead
    # limit held as the current one)
    waiting = False
    wait = int(NEW_MAP_WAIT_S / DT_MDL)
    backed = own > 0. and any(abs(own - self.limit_solutions[o]) <= VOTE_TOLERANCE
                              for o in ALL_SOURCES if o != SpeedLimitSource.map and self.limit_solutions[o] > 0.)
    if backed:
      self._wait_since = None
    if (source == SpeedLimitSource.map and own > 0. and not backed and abs(speed_limit - own) <= .1 and self._given_distance <= 0. and
        self.frame - self._map_own_frame < wait and car_now > 0. and abs(car_now - own) > VOTE_TOLERANCE):
      keep = self._out_settled  # the limit a blank holds now
      if self._wait_since is None or self.frame - self._wait_last > wait or abs(keep - self._wait_held) > .1:
        self._wait_since, self._wait_held = self.frame, keep
      self._wait_last = self.frame
      waiting = self.frame - self._wait_since < wait

    if source == SpeedLimitSource.none:
      self._out = 0.
    elif waiting:
      pass  # the limit settled before stays the one a blank holds
    elif abs(speed_limit - self._out) > .1:
      self._out, self._out_frame = speed_limit, self.frame
    elif self.frame - self._out_frame >= settle:
      self._out_settled = speed_limit
    return speed_limit, distance, source

  def update(self, v_ego: float, sm: messaging.SubMaster) -> None:
    self.v_ego = v_ego
    self.update_params()

    self.speed_limit, self.distance, self.source = self._resolve_limit_sources(sm)
    self.speed_limit_offset = self._get_speed_limit_offset()

    self.update_speed_limit_states()

    self.frame += 1

