"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
from collections import deque

from openpilot.cereal import custom, log
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_guard import OVERRIDE_TIME, LaneTurnGuard

TurnDirection = custom.ModelDataV2SP.TurnDirection
TURN_DIRECTIONS = {log.Desire.turnLeft: TurnDirection.turnLeft, log.Desire.turnRight: TurnDirection.turnRight}
# fork: the lane change to the turn's own side
LANE_CHANGE_TOWARD = {log.Desire.turnLeft: log.Desire.laneChangeLeft, log.Desire.turnRight: log.Desire.laneChangeRight}

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
TURN_MIN_SPEED = 0.5
TURN_MIN_PLAN_END_SPEED = 3.5 * CV.MPH_TO_MS
# The plan must have ended over TURN_MIN_PLAN_END_SPEED this long without a break before a turn starts: at a red light one
# frame at 6.2 mph between stopping plans (0.5-1.6 mph) started the turn, the plan then turned instead of stopping and the car
# rolled over the line (route 00000033 95623cb5af t=276.5). Of 462 engaged starts on all local drives this changes 75; of the
# 37 with video 17 were at a red light. It also counts at a standstill, so a green light's launch has it before the car moves.
# Past TURN_STARTED_HEADING the car is in the junction: a turn already run resumes without it, as before, and one that only
# waited for it starts there instead of being lost for the signal cycle.
TURN_PLAN_HOLD_NS = 1_000_000_000
TURN_PLAN_HOLD_MAX_GAP_NS = 350_000_000  # longer without a usable plan starts the hold over; one frame over TURN_PLAN_MAX_AGE_NS fits
TURN_PLAN_MAX_AGE_NS = 150_000_000
# The turn has happened once the car has turned this far toward the signal side within the last TURN_HEADING_WINDOW_NS
# (also before the signal came on): no desire is sent again until the signal cycles (route 11 4194559ace: a 0.2 s desire started at 55 deg made the
# model plan a second turn for 6.5 s, and SCC-V braked 20 -> 10 mph on the straight road after the turn).
# The heading is kept for TURN_HEADING_WINDOW_NS whatever the signal does, so a signal turned off and on again mid-turn
# (route 2f d98d9a8d64 t=258: back on at 42 deg) does not start a desire either.
TURN_DONE_HEADING = math.radians(45.)
# Past this the car is already in the turn: a desire started now only outlasts it (the model keeps planning the turn ~5-6 s
# after the desire ends), so none is started; one already running is kept to TURN_DONE_HEADING.
TURN_STARTED_HEADING = math.radians(20.)
TURN_HEADING_MAX_DT_NS = 200_000_000
TURN_HEADING_WINDOW_NS = 10_000_000_000
# fork: over the speed setting the signal alone may mean a lane change, so a turn is sent there only for a junction the pre-turn
# slowdown (pre_turn.py) has on the signalled side, this close to it, and once per signal: under the setting the turn is sent
# by the rules above alone, whatever was sent over it. At 20 mph it came 2 m before and 3 m after the driver's turn-in (routes
# 00000088 219615bcc5 t=120, 00000089 1cc7df02e8 t=141): the model planned straight on until the driver turned.
# 40 m, all 410 local drives: 174 of the 369 turns taken from 15 mph up are sent 1 s or more before them (115 without), 4 over 30 m early.
# The lane change into the turn lane is the usual way there: running to the signalled side, it does not hold the turn back, which
# ends it (DesireHelper). It held back 92 turns on those drives, by 1.0 s in the median (route 0000008c f4301b5aa8 t=277).
TURN_MAP_DISTANCE = 40.  # m to the junction node
TURN_MAP_HOLD_M = 10.  # a fix may move the junction this far without ending the turn; further on it is another junction
TURN_MAP_SPEED_MAX = 25 * CV.MPH_TO_MS  # over it a lane change past a side street is likelier; 30 mph would send 8 more of those turns in time
TURN_MAP_START_STATES = ('armed', 'armed:notneeded')  # a stable junction on that side, braking for it or already slow enough
TURN_MAP_SIGNAL_NS = 2_500_000_000  # a signal to move over is shorter: 2.0-2.1 s on the local drives
TURN_MAP_AGAINST_NS = int(OVERRIDE_TIME * 1e9)  # none is sent this soon after torque against it
TURN_INPUT_MAX_AGE_NS = {
  'carState': 100_000_000,
  'carControl': 100_000_000,
  'controlsState': 100_000_000,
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
    self.heading = 0.
    self.heading_ns = 0
    self.heading_hist = deque()
    self.turn_waiting = False  # before TURN_STARTED_HEADING a start waited only for the plan hold running now
    self.plan_go_ns = self.plan_seen_ns = 0  # since when, and when last, the plan ended over TURN_MIN_PLAN_END_SPEED
    self.guard = LaneTurnGuard()  # zoompilot's driver override: torque against the turn on the approach turns it down
    self.signal_ns = self.map_against_ns = 0  # since when the signal is on this side; the last torque against it
    self.plan_held = False
    self.reset_stop()
    self.reset_cycle()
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

  def reset_cycle(self):
    self.turn_done = False
    self.turn_started = False
    # a turn desire was sent in this signal cycle: past TURN_STARTED_HEADING it may resume after a dropped frame (blind
    # spot blip, late model frame, latActive flicker, a stop mid-turn); a first one is not started there
    self.turn_ran = False
    self.turn_waiting = False
    self.map_sent = self.map_over = False  # the one turn over the speed setting is sent; was sent and has ended
    self.map_guard = LaneTurnGuard()  # the driver's override of it

  def update_heading(self, sm, now_ns, signal_desire):
    """Track the heading (positive to the right, as controlsState.curvature) over the last TURN_HEADING_WINDOW_NS; the turn is
    done once the car has turned TURN_DONE_HEADING toward the signal side within that window."""
    dt_ns = now_ns - self.heading_ns if self.heading_ns else 0
    self.heading_ns = now_ns
    if not 0 < dt_ns <= TURN_HEADING_MAX_DT_NS or not self.input_is_fresh(sm, 'controlsState', now_ns, sm['deviceState'].startedMonoTime):
      pass  # the turn over a gap is not counted; the history before it is kept, so a stall mid-turn cannot reopen a start
    else:
      v_ego = sm['carState'].vEgo
      curvature = sm['controlsState'].curvature
      if math.isfinite(v_ego) and math.isfinite(curvature):
        self.heading += curvature * max(v_ego, 0.) * dt_ns * 1e-9
    self.heading_hist.append((now_ns, self.heading))
    while self.heading_hist[0][0] < now_ns - TURN_HEADING_WINDOW_NS:
      self.heading_hist.popleft()
    if signal_desire in TURN_DIRECTIONS:
      toward = 1. if signal_desire == log.Desire.turnRight else -1.
      turned = max(toward * (self.heading - h) for _, h in self.heading_hist)
      self.turn_started = turned >= TURN_STARTED_HEADING
      if turned >= TURN_DONE_HEADING:
        self.turn_done = True

  def update_plan_hold(self, now_ns, plan_end_speed):
    """Whether the plan has ended over TURN_MIN_PLAN_END_SPEED for TURN_PLAN_HOLD_NS. A plan under it starts the hold over; a
    missing one (a late model frame) does not, unless it lasts TURN_PLAN_HOLD_MAX_GAP_NS."""
    if plan_end_speed is None or not math.isfinite(plan_end_speed):
      return False
    if plan_end_speed < TURN_MIN_PLAN_END_SPEED:
      self.plan_go_ns = self.plan_seen_ns = 0
      return False
    if not self.plan_go_ns or not 0 <= now_ns - self.plan_seen_ns <= TURN_PLAN_HOLD_MAX_GAP_NS:
      self.plan_go_ns = now_ns
      self.turn_waiting = False
    self.plan_seen_ns = now_ns
    return now_ns - self.plan_go_ns >= TURN_PLAN_HOLD_NS

  def record_model_result(self, desire, *, valid, interrupted=False):
    if valid and desire in TURN_DIRECTIONS and not self.map_sent:
      self.delivered_turn = desire
    if interrupted or not valid:
      self.interrupted_turn = self.delivered_turn

  @staticmethod
  def input_is_fresh(sm, service, now_ns, started_ns, max_age_ns=None):
    stamp = sm.logMonoTime[service]
    return (sm.valid[service] and sm.alive[service] and
            0 < started_ns <= stamp <= now_ns <= stamp + (max_age_ns or TURN_INPUT_MAX_AGE_NS[service]))

  def select(self, sm, now_ns, current_desire, *, model_stop, plan_end_speed, supported=True):
    desire = self._select(sm, now_ns, current_desire, model_stop=model_stop, plan_end_speed=plan_end_speed, supported=supported)
    if desire in TURN_DIRECTIONS and desire != current_desire:
      self.turn_ran = True
    sent = self.map_turn(sm, now_ns, current_desire, model_stop=model_stop, plan_end_speed=plan_end_speed, supported=supported)
    if self.map_sent and not sent:
      self.map_over = True
    self.map_sent = sent
    return self.signal_desire if sent else desire

  def map_turn(self, sm, now_ns, current_desire, *, model_stop, plan_end_speed, supported) -> bool:
    """Whether the signalled turn is sent over the speed setting, also in place of a lane change to its side. Changes nothing _select
    reads. A setting under 20 mph asks for turns only below it: none here."""
    cs, cc, device, plan = (sm[name] for name in ('carState', 'carControl', 'deviceState', 'longitudinalPlan'))
    signal = self.signal_desire
    left = signal == log.Desire.turnLeft
    if signal not in TURN_DIRECTIONS or cs.leftBlinker == cs.rightBlinker or cs.leftBlinker != left:
      return False
    against = cc.latActive and cs.steeringPressed and cs.steeringTorque * (1. if left else -1.) < 0.
    if against:
      self.map_against_ns = now_ns
    self.map_guard.update(TURN_DIRECTIONS[signal] if self.map_sent else TurnDirection.none, cs.leftBlinker, cs.rightBlinker, cs.vEgo,
                          cc.latActive and cs.steeringPressed, cs.steeringTorque, cs.steeringAngleDeg)
    if (self.map_over or self.turn_done or not self.enabled or not self.applied or not supported or
        current_desire not in (log.Desire.none, LANE_CHANGE_TOWARD[signal]) or
        not device.started or not cs.canValid or cs.canTimeout or not cc.latActive or cs.standstill or str(cs.gearShifter) != 'drive' or
        self.lane_turn_value < LANE_CHANGE_SPEED_MIN or not self.lane_turn_value <= cs.vEgo < TURN_MAP_SPEED_MAX or
        (cs.leftBlindspot if left else cs.rightBlindspot) or TURN_DIRECTIONS[signal] in (self.map_guard.rejected, self.guard.rejected)):
      return False
    if (not all(self.input_is_fresh(sm, service, now_ns, device.startedMonoTime) for service in TURN_INPUT_MAX_AGE_NS) or
        not self.input_is_fresh(sm, 'longitudinalPlanSP', now_ns, device.startedMonoTime, TURN_PLAN_MAX_AGE_NS) or
        not device.startedMonoTime <= plan.modelMonoTime <= sm.logMonoTime['longitudinalPlan'] or
        model_stop or plan.shouldStop or not turn_drives_on(cs.vEgo, plan_end_speed)):
      return False
    ahead = sm['longitudinalPlanSP'].zoompilot
    state, distance = str(ahead.preTurnState), ahead.preTurnDistance
    if self.map_sent:
      return state.startswith('armed') and 0. < distance <= TURN_MAP_DISTANCE + TURN_MAP_HOLD_M
    return (state in TURN_MAP_START_STATES and 0. < distance <= TURN_MAP_DISTANCE and self.plan_held and not self.turn_started and
            now_ns - self.signal_ns >= TURN_MAP_SIGNAL_NS and now_ns - self.map_against_ns >= TURN_MAP_AGAINST_NS)

  def _select(self, sm, now_ns, current_desire, *, model_stop, plan_end_speed, supported):
    self.update_params()
    plan_held = self.plan_held = self.update_plan_hold(now_ns, plan_end_speed)
    cs, cc, device, plan = (sm[name] for name in ('carState', 'carControl', 'deviceState', 'longitudinalPlan'))
    if not cs.canValid or cs.canTimeout or not self.input_is_fresh(sm, 'carState', now_ns, device.startedMonoTime):
      return current_desire
    signal_desire = log.Desire.none
    if cs.leftBlinker != cs.rightBlinker:
      signal_desire = log.Desire.turnLeft if cs.leftBlinker else log.Desire.turnRight
    if self.signal_desire != signal_desire:
      self.signal_desire = signal_desire
      self.signal_ns = now_ns
      self.reset_stop()
      self.reset_cycle()
      self.delivered_turn = self.interrupted_turn = log.Desire.none
    self.update_heading(sm, now_ns, signal_desire)
    # the side the blinker and speed arm, as zoompilot's DesireHelper gives its guard; its renewals are not used here
    armed = TURN_DIRECTIONS.get(signal_desire, TurnDirection.none)
    if not (math.isfinite(cs.vEgo) and cs.vEgo < self.lane_turn_value) or (cs.leftBlindspot if cs.leftBlinker else cs.rightBlindspot):
      armed = TurnDirection.none
    self.guard.update(armed, cs.leftBlinker, cs.rightBlinker, cs.vEgo, cc.latActive and cs.steeringPressed,
                      cs.steeringTorque, cs.steeringAngleDeg)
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
    if self.turn_done:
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
        not turn_drives_on(cs.vEgo, plan_end_speed) or (self.turn_started and not (self.turn_ran or self.turn_waiting))):
      return current_desire
    if (cs.leftBlinker and cs.leftBlindspot) or (cs.rightBlinker and cs.rightBlindspot):
      return current_desire
    if self.guard.rejected != TurnDirection.none and self.guard.rejected == TURN_DIRECTIONS.get(signal_desire):
      return current_desire
    if not plan_held and not self.turn_started:
      self.turn_waiting = True
      return current_desire
    if cs.leftBlinker and not cs.leftBlindspot:
      return log.Desire.turnLeft
    if cs.rightBlinker and not cs.rightBlindspot:
      return log.Desire.turnRight
    return current_desire
