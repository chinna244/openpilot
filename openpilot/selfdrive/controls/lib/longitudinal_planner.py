#!/usr/bin/env python3
import math
import time
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource, get_T_FOLLOW
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop, smooth_value
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog
from openpilot.cereal import custom

from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.force_stop import StopPlan
from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.runtime import VisionForceStop
from openpilot.sunnypilot.selfdrive.controls.lib.pre_turn import PreTurnPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.card_stop_slow import CardStopSlow
from openpilot.sunnypilot.selfdrive.controls.lib.turn_launch import TurnLaunch

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
# SET pressed while gaining speed sets the speed rounded down, so the car is up to a mph or two over it at once; for
# ENGAGE_SETTLE_TIME after engaging (or after a gas held through SET), while that close over a plain set speed that has not
# been lowered, the cruise candidate lifts off instead of braking, then eases to what the set speed asks at its jerk limit
# (routes 00000152-00000186: 7 of 82 rolling engagements braked -0.2 to -0.5 for 0.6-1.6 s while the model asked more,
# route 00000184 t=1125: -0.43 at 0.9 mph over with the model at +0.53). Only the candidate is lifted, as for the gas
# handover: the cruise state and everything that reads it are unchanged.
ENGAGE_SETTLE_BAND = 1.0  # m/s over the set speed
ENGAGE_SETTLE_ACCEL = -0.15  # m/s^2
ENGAGE_SETTLE_TIME = 5.0  # s
# Lifting off the gas over the set speed, the cruise candidate went to A_CRUISE_MIN in 0.8 s and held it to the set speed:
# at 60-75 mph -0.86 at a jerk of 1.22 where this driver's own lift-off coasts at -0.42 and 0.61 (routes
# 00000160-0000018f; route 0000018b t=2689: 84 mph, set 77, -0.50 from 0.8 s on with the model at +0.1). Released
# GAS_COAST_BAND or more over the set speed, the candidate coasts instead: to GAS_COAST_ACCEL at GAS_COAST_JERK until the
# car is back at the set speed (or it is lowered), then eases to what the set speed asks at the cruise jerk limit. Like
# the settle it lifts only the candidate: leads, the model, curves and limits brake as before.
GAS_COAST_BAND = 0.5  # m/s over the set speed
GAS_COAST_ACCEL = -0.3  # m/s^2
GAS_COAST_JERK = 0.3  # m/s^3
# Rolling over the set speed on its own (downhill), the cruise candidate braked from 0.5 mph over back to it, and the
# climb after the dip sagged under it: 51 -> 49 -> 51 on hills (route 00000020 seg 12-13, set 66, -1.6..+1.0 mph;
# 54 hills in routes 16-23, -1..-6%). Crossing the set speed from below with it unchanged, the candidate lets the hill
# carry the car up to HILL_COAST_BAND over (only HILL_COAST_DRIFT, so a flat road still drifts back), braking past it
# as the set speed would; back at the set speed it eases out like the gas coast. Only the candidate is lifted: leads,
# the model, curves, limits and a lowered set speed brake as before (a curve or limit taking over mid-coast is reached at
# HILL_COAST_EXIT_JERK instead of a step down to the cruise state). Never toward a Vision Force Stop ceiling.
HILL_COAST_BAND = 4. * CV.MPH_TO_MS  # m/s over the set speed
HILL_COAST_DRIFT = -0.05  # m/s^2
HILL_COAST_EXIT_JERK = 2.0  # m/s^3
# Speed Limit Assist asking the set speed itself (limit + offset = set) is the set speed: it owns the plan by a rounding
# hair (route 00000045 seg 3: 30.00 mph target, 48.3 km/h = 30.01 mph set), so the hill coast runs as on cruise there
HILL_COAST_SLA_MATCH = 0.5 * CV.MPH_TO_MS  # m/s: SLA target this close under the set speed counts as the set speed
SLA_SOURCE = custom.LongitudinalPlanSP.LongitudinalPlanSource.speedLimitAssist
# Following a lead on the highway that is not braking, the lead MPC braked where lifting off would do: its desired gap adds
# (v_ego^2 - v_lead^2) / 5, so at 60 mph 4 mph of closing reads 1.8 s as too close (routes 19-21: 30 brake-light episodes
# in 3.0 h, median gap 1.79 s, closing 3.9 mph, -0.69 sent; engine braking alone is about -0.3). While coasting at
# FOLLOW_COAST_ACCEL still matches each radar lead's speed FOLLOW_COAST_T or more behind it (the leads holding their speed),
# the lead candidate is held there; into the hold at FOLLOW_COAST_JERK and out at FOLLOW_COAST_EXIT_JERK, but at once when
# a lead brakes hard, a gap is short, the MPC asks hard braking, a force-stop line, an FCW or a forced decel. The gap may
# close to FOLLOW_COAST_T, under the personality's follow time. Only the lead candidate is lifted: the model, cruise,
# curves and limits brake as before.
FOLLOW_COAST_ACCEL = -0.3  # m/s^2
FOLLOW_COAST_MIN_V = 20.  # m/s (45 mph)
FOLLOW_COAST_T = 1.2  # s behind the lead, at least, at the end of the coast
FOLLOW_COAST_LEAD_A = -0.5  # m/s^2: a lead slowing harder than this is braked for as before
FOLLOW_COAST_JERK = 1.0  # m/s^3, into the hold
FOLLOW_COAST_EXIT_JERK = 2.0  # m/s^3, out of it when a check fails
FOLLOW_COAST_HARD_LEAD_A = -1.0  # m/s^2: a lead braking this hard ends the hold at once
FOLLOW_COAST_HARD_T = 1.0  # s: closer than this ends the hold at once
FOLLOW_COAST_HARD_A = -1.0  # m/s^2: the MPC asking this much (a cut-in) ends the hold at once
FORCE_STOP_JERK = 4.0  # m/s^3, how fast the decel a STOP sign's distance needs comes in
FORCE_STOP_STOPPING_V = 0.3  # m/s: under it Vision Force Stop asks Mazda for the stopping state
# Vision Force Stop's RES launch from a stop-sign hold (StarPilot b45cc3a678, capped: its uncapped +2.0 ran to 7.3 mph into
# the junction on StarPilot route 10). Route 23 t=287: RES released the hold but the model's own stop kept the car braking.
RESUME_LAUNCH_ACCEL = 1.2  # m/s^2: the e2e candidate is lifted to at least this; the other candidates still cap it
RESUME_LAUNCH_MAX_V = 2.7  # m/s (6 mph): past this a launch the model has not taken over fades instead
RESUME_LAUNCH_FADE_JERK = 1.0  # m/s^3
RESUME_LAUNCH_MODEL_BRAKE = -1.0  # m/s^2: the model braking this hard is a new hazard, not its hold at the line
RESUME_LAUNCH_MAX_T = 6.0  # s: a launch the model has not taken over by then fades too
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN):
  target_accel = smooth_value(v_cruise - v_ego, a_cruise_prev, tau=1.0, dt=dt)
  target_accel = np.clip(target_accel, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner(LongitudinalPlannerSP):
  def __init__(self, CP, CP_SP, init_v=0.0, init_a=0.0, dt=DT_MDL, params=None):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc)
    self.fcw = False
    self.dt = dt
    self.vision_force_stop = VisionForceStop(params)
    self.force_stop_plan = StopPlan()
    self.pre_turn = PreTurnPlanner()
    self.pre_turn_error_logged = False
    self.pre_turn_logged = (None, False)  # (state, braking) last logged
    self.a_force_stop = None  # Vision Force Stop's needed decel, as asked last frame
    self.card_stop_slow = CardStopSlow()
    self.card_stop_slow_logged = False  # braking for a card stop sign, last logged
    self.turn_launch = TurnLaunch(dt)
    self.resume_launch_floor: float | None = None  # the RES launch's e2e floor while one runs
    self.resume_launch_t = 0.  # s since it started
    self.resume_launch_used_ns = 0  # the RES (force stop's sign_resume_ns) the last launch ran for: one launch per press
    self.force_stop_logged = (False, False)  # (STOP sign confirmed, forcing) last logged
    self.drive_id = time.monotonic_ns()
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.gas_override = False  # the last reset was the driver's gas while engaged, no brake
    self.gas_return = False  # since that handover, until the cruise state is back at its target's ask
    self.disengaged = False  # a reset while disengaged since the last control cycle: the next one is an engagement
    self.engage_settle_frames = 0  # what is left of the settle window after engaging
    self.engage_v_cruise = 0.  # the set speed the window opened on: lowering it ends the window
    self.a_settle = None  # the cruise candidate the settle lifted last cycle, while it eases back to the state
    self.gas_coast = False  # coasting down to the set speed after a gas release over it
    self.gas_coast_v_cruise = 0.  # the set speed the coast started on: lowering it ends the coast
    self.gas_v_cruise = 0.  # the set speed while the gas was held: one lowered at the release is braked to as before
    self.a_coast = 0.  # the coast's own ramp, lifted onto the candidate while above it
    self.hill_coast = False  # rolling over the set speed on a hill, up to HILL_COAST_BAND, with no gas
    self.hill_coast_v_cruise = 0.  # the set speed the hill coast started on: lowering it ends the coast
    self.hill_easing = False  # a_settle is the hill coast's ease out (kept running under SLA at the set speed)
    self.hill_prev = None  # (v_ego, v_cruise) last engaged cycle, to see the car cross the set speed from below
    self.a_hill_exit = None  # the coast's candidate ramping down to an SCC or SLA target that took over mid-coast
    self.a_follow_coast = None  # the lead candidate the follow coast holds (ramping in or out), while it holds one
    self.a_target_published = init_a  # the plan sent: the internal one, lifted while a gas override is held
    self.source_published = LongitudinalPlanSource.cruise
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def update(self, sm):
    LongitudinalPlannerSP.update(self, sm)

    v_ego = sm['carState'].vEgo
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN
    v_set = v_cruise  # the set speed, before SCC and SLA targets

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    # Get new v_cruise and a_target from Smart Cruise Control and Speed Limit Assist
    prev_output_a_target = self.output_a_target  # the cruise law's lower bound, before update_targets reseeds it
    v_cruise, self.output_a_target = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, self.output_a_target, v_cruise)

    # A gas override resets the cruise state to the measured accel, which in a turn or over a bump reads as braking nobody
    # asked for, and after the release it is the lowest candidate until it climbs back (route 00000177 t=183: -0.41 sent
    # while the model asked +0.24). The state keeps its own path; the cruise candidate is held at what its target asks this
    # cycle in the plan published while the gas is held (the first cycle after the release still uses it) and from the
    # handover until the state is back there: a target that turns restrictive at any point gets at least what it asks.
    # longControlState can trail the pedal by a cycle, so the gas is latched for the whole override.
    # An engagement starts from the same measured accel: engaging while slowing braked 0.2-0.3 s at -0.27 to -0.48 under a
    # set speed well above (routes 00000169-00000180, 5 of 82), so it hands over the same way.
    if reset_state:
      if not sm['selfdriveState'].enabled or sm['carState'].brakePressed:
        self.gas_override = False
      elif sm['carState'].gasPressed:
        self.gas_override = True
        self.gas_v_cruise = v_cruise
      self.gas_return = False
      # kept through the engaged cycles longControlState trails by and a gas held through SET; a brake ends it
      if not sm['selfdriveState'].enabled:
        self.disengaged = True
      elif sm['carState'].brakePressed:
        self.disengaged = False
      self.engage_settle_frames = 0
      self.a_settle = None
      self.gas_coast = False
      self.hill_coast, self.hill_prev, self.a_hill_exit, self.hill_easing = False, None, None, False
    elif self.gas_override or self.disengaged:
      if self.disengaged:
        self.engage_settle_frames = int(ENGAGE_SETTLE_TIME / self.dt)
        self.engage_v_cruise = v_cruise
        if self.gas_override and v_ego - v_cruise > ENGAGE_SETTLE_BAND:
          # a gas held through SET or RES, released further over than the settle covers: a lift-off like any other
          self.gas_coast, self.gas_coast_v_cruise, self.a_coast = True, v_cruise, min(self.a_cruise, 0.)
      elif v_ego - v_cruise >= GAS_COAST_BAND and v_cruise >= self.gas_v_cruise:
        self.gas_coast, self.gas_coast_v_cruise, self.a_coast = True, v_cruise, min(self.a_cruise, 0.)
      self.gas_override, self.disengaged, self.gas_return = False, False, True

    # Vision Force Stop (StarPilot's sign path): a speed ceiling toward the stop and the stop line for the MPC
    self.force_stop_plan = self.vision_force_stop.sample(sm, self.CP, now_ns=time.monotonic_ns(), drive_id=self.drive_id,
                                                         follow_seconds=get_T_FOLLOW(sm['selfdriveState'].personality))
    if reset_state or self.force_stop_plan.model_ns != sm.logMonoTime['modelV2']:
      self.force_stop_plan = StopPlan()
    # on-car record of what Vision Force Stop decided, one line per change: drives show whether it confirmed and stopped
    force_stop_state = (self.vision_force_stop.vision_stop.confirmed_ns > 0, self.force_stop_plan.forcing)
    if force_stop_state != self.force_stop_logged:
      self.force_stop_logged = force_stop_state
      cloudlog.event("vision_force_stop", confirmed=force_stop_state[0], forcing=force_stop_state[1], v_ego=round(v_ego, 2),
                     ceiling=self.force_stop_plan.speed_ceiling_mps, obstacle_m=self.force_stop_plan.obstacle_m)
    if self.force_stop_plan.speed_ceiling_mps is not None:
      v_cruise = min(v_cruise, self.force_stop_plan.speed_ceiling_mps)

    self.mpc.set_weights(prev_accel_constraint, personality=sm['selfdriveState'].personality,
                         stop_jerk_scale=self.force_stop_plan.jerk_scale)
    stop_bonus = LongitudinalPlannerSP.radar_stop_bonus(self, sm, v_ego)
    t_follow = LongitudinalPlannerSP.stock_t_follow(self, sm, v_ego, stop_bonus)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=sm['selfdriveState'].personality, t_follow=t_follow,
                      stop_bonus=stop_bonus, stop_line_m=self.force_stop_plan.obstacle_m)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=sm['selfdriveState'].personality, t_follow=t_follow, stop_bonus=stop_bonus,
                      stop_line_m=self.force_stop_plan.obstacle_m)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_a_target_mpc = self.follow_coast(output_a_target_mpc, v_ego, (sm['radarState'].leadOne, sm['radarState'].leadTwo),
                                            reset_state or sm['controlsState'].forceDecel or self.force_stop_plan.obstacle_m is not None)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll, v_ego)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    # zoompilot: Set Speed Assist shapes the model's accel itself, so the boost only applies with it off.
    # The boost runs every frame so its filters stay current when the driver turns Set Speed Assist off.
    output_a_target_e2e_boosted = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)
    if not self.e2e_set_speed.enabled:
      output_a_target_e2e = output_a_target_e2e_boosted
    output_should_stop_e2e = sm['modelV2'].action.shouldStop
    output_a_target_e2e, output_should_stop_e2e = LongitudinalPlannerSP.update_e2e_target(self, sm, output_a_target_e2e,
                                                                                          output_should_stop_e2e, reset_state)

    self.a_cruise = get_cruise_accel(v_cruise, v_ego, self.a_cruise, prev_output_a_target, self.dt, a_cruise_min)
    self.a_cruise = LongitudinalPlannerSP.update_cruise_accel(self, self.a_cruise)
    a_cruise = self.a_cruise
    if self.gas_override or self.gas_return:
      # what the target asks this cycle: the cruise accel without its jerk limit (SCC's budget included), never above 0
      cruise_ask = min(LongitudinalPlannerSP.update_cruise_accel(self, get_cruise_accel(v_cruise, v_ego, 0., 0., 1e3), unlimited=True), 0.)
      if self.gas_return and self.a_cruise >= cruise_ask:
        self.gas_return = False
      else:
        a_cruise = max(self.a_cruise, cruise_ask)
    if self.engage_settle_frames > 0:
      self.engage_settle_frames -= 1
      # once under the set speed, further over it than the band or with it lowered, the window is over: the lift only ever
      # starts on engaging, never as a step mid-way
      if v_ego <= v_cruise or v_ego - v_cruise > ENGAGE_SETTLE_BAND or v_cruise < self.engage_v_cruise:
        self.engage_settle_frames = 0
    if self.gas_coast and (self.source != LongitudinalPlanSource.cruise or v_ego <= v_cruise or v_cruise < self.gas_coast_v_cruise or
                           sm['controlsState'].forceDecel):
      # back at the set speed: ease on from where the coast is; a forced decel takes the state at once
      self.gas_coast = False
      self.a_settle = None if sm['controlsState'].forceDecel else self.a_coast
    force_stop_ceiling = self.force_stop_plan.speed_ceiling_mps is not None
    sla_at_set = self.source == SLA_SOURCE and v_set - v_cruise <= HILL_COAST_SLA_MATCH
    hill_cruise = self.source == LongitudinalPlanSource.cruise or sla_at_set
    if self.hill_coast and (not hill_cruise or v_ego <= v_cruise or v_set < self.hill_coast_v_cruise or
                            sm['controlsState'].forceDecel or force_stop_ceiling):
      # a curve or limit target ramps down from the coast; a forced decel or a stop takes the state at once
      self.hill_coast = False
      hard = sm['controlsState'].forceDecel or force_stop_ceiling
      self.a_hill_exit = self.a_coast if not hill_cruise and not hard else None
      self.a_settle = None if hard or self.a_hill_exit is not None else self.a_coast
      self.hill_easing = self.a_settle is not None
    elif (not reset_state and not self.hill_coast and not self.gas_coast and not self.gas_return and self.engage_settle_frames == 0 and
          self.hill_prev is not None and self.hill_prev[0] <= self.hill_prev[1] == v_cruise < v_ego and
          hill_cruise and not sm['controlsState'].forceDecel and not force_stop_ceiling):
      # crossed the set speed from below with it unchanged: the car is rolling over it on its own; it starts from the
      # candidate as sent (an ease still running included), never below it
      self.hill_coast, self.hill_coast_v_cruise, self.hill_easing = True, v_set, False
      self.a_coast = min(self.a_settle if self.a_settle is not None else a_cruise, 0.)
    self.hill_prev = None if reset_state else (v_ego, v_cruise)
    settle = None
    if self.source != LongitudinalPlanSource.cruise and not (sla_at_set and (self.hill_coast or self.hill_easing)):
      # SCC and SLA targets brake as they ask, from the cruise state; SLA at the set speed keeps only the hill coast and its
      # ease out running
      self.engage_settle_frames = 0
    elif self.engage_settle_frames > 0:
      settle = ENGAGE_SETTLE_ACCEL
    elif self.gas_coast:
      j = float(np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)) * self.dt
      self.a_coast = float(np.clip(GAS_COAST_ACCEL, self.a_coast - GAS_COAST_JERK * self.dt, self.a_coast + j))
      settle = self.a_coast
    elif self.hill_coast:
      # what the set speed asks, held to the drift, until past the band, then what the band asks; at the cruise jerk limit
      j = float(np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)) * self.dt
      ask = min(max(get_cruise_accel(v_cruise, v_ego, 0., 0., 1e3), HILL_COAST_DRIFT),
                get_cruise_accel(v_cruise + HILL_COAST_BAND, v_ego, 0., 0., 1e3), 0.)
      self.a_coast = float(np.clip(ask, self.a_coast - j, self.a_coast + j))
      settle = self.a_coast
    elif self.a_settle is not None:
      # toward what the set speed asks now (never above 0) at the cruise jerk limit: down while still over it, up once
      # under it (a raised set speed), until the state is back over the candidate
      j = float(np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)) * self.dt
      settle = float(np.clip(min(get_cruise_accel(v_cruise, v_ego, 0., 0., 1e3), 0.), self.a_settle - j, self.a_settle + j))
    if settle is not None and settle > a_cruise:
      a_cruise = settle
      self.a_settle = a_cruise
    else:
      self.a_settle = None
      self.hill_easing = False
    if self.a_hill_exit is not None:
      self.a_hill_exit -= HILL_COAST_EXIT_JERK * self.dt
      if sm['controlsState'].forceDecel or force_stop_ceiling or self.a_hill_exit <= a_cruise:
        self.a_hill_exit = None
      else:
        a_cruise = self.a_hill_exit
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e, output_should_stop_e2e = self.resume_launch(sm, v_ego, reset_state, output_a_target_e2e,
                                                                     output_should_stop_e2e, output_a_target_mpc, a_cruise)

    # while the gas is held only the published plan is lifted: the MPC and the filter restart from the plain one
    lift_published = reset_state and a_cruise > self.a_cruise
    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise if lift_published else a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    # on Mazda ForceStop's stop asks for the stopping state only as slow as every other stop does: above it Mazda's STOPPING
    # barely brakes (route 59 t=227.8, 0.64 m/s, -1.0 sent, 3.8 s to stand still), so its ceiling brakes it down
    force_should_stop = self.force_stop_plan.should_stop and (self.CP.brand != 'mazda' or v_ego < FORCE_STOP_STOPPING_V)
    self.output_should_stop = force_should_stop or any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)
    # the caps (pre-turn slowdown, card stop slowdown, a bend that needs firm braking, a STOP sign's distance): each only ever lowers the plan
    a_curve = self.update_curve_cap(reset_state, prev_output_a_target)
    caps = [c for c in (self.update_pre_turn(sm), self.update_card_stop_slow(sm), a_curve,
                      self.update_force_stop_accel(v_ego, prev_output_a_target)) if c is not None]
    a_cap = min(caps) if caps else None
    if a_cap is not None:
      self.output_a_target = np.clip(min(self.output_a_target, a_cap), ACCEL_MIN, ACCEL_MAX)
    self.a_target_published, self.source_published = float(self.output_a_target), self.mpc.source
    if lift_published:
      published = [candidates[0], (a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop)] + candidates[2:]
      a_published, self.source_published, _ = min(published, key=lambda c: c[0])
      if a_cap is not None:
        a_published = min(a_published, a_cap)
      self.a_target_published = float(np.clip(a_published, ACCEL_MIN, ACCEL_MAX))
    # the turn launch lifts only the published plan too: in the planner's own state it ran the speed filter ahead of the car, and
    # smart cruise vision slowed for a curve speed the car had not reached
    # (but the filter is never left under the real speed: unlifted it lagged a lifted car by 0.8 m/s, and a lead was braked for late)
    a_turn = self.update_turn_launch(sm, v_ego, reset_state, output_a_target_e2e, self.output_should_stop)
    if a_turn > output_a_target_e2e:
      a_published, source, _ = min(candidates[:2] + [(a_turn, LongitudinalPlanSource.e2e, False)], key=lambda c: c[0])
      if a_cap is not None:
        a_published = min(a_published, a_cap)
      if a_published > self.a_target_published:
        self.a_target_published, self.source_published = float(np.clip(a_published, ACCEL_MIN, ACCEL_MAX)), source
    lifted = self.a_target_published > self.output_a_target and a_turn > output_a_target_e2e

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0
    if lifted:
      self.v_desired_filter.x = max(self.v_desired_filter.x, v_ego + self.dt * self.output_a_target)

  def follow_coast(self, a_mpc, v_ego, leads, stop):
    """the lead candidate, held at FOLLOW_COAST_ACCEL while coasting there keeps FOLLOW_COAST_T behind every radar lead and
    none is braking; only ever raises it, into the hold at FOLLOW_COAST_JERK and out at FOLLOW_COAST_EXIT_JERK except on the
    hard exits. leads: (leadOne, leadTwo); stop: reset, forced decel or a force-stop line the MPC brakes for."""
    present = [lead for lead in leads if lead.present]
    hard = (stop or self.fcw or not self.CP.openpilotLongitudinalControl or not leads[0].present or a_mpc <= FOLLOW_COAST_HARD_A or
            any(lead.aLeadK <= FOLLOW_COAST_HARD_LEAD_A or lead.dRel < FOLLOW_COAST_HARD_T * v_ego for lead in present))
    ok = not hard and self.mpc.source in (LongitudinalPlanSource.lead0, LongitudinalPlanSource.lead1) and v_ego >= FOLLOW_COAST_MIN_V
    for lead in present if ok else ():
      room, closing = lead.dRel - FOLLOW_COAST_T * lead.vLead, v_ego - lead.vLead
      ok = ok and lead.aLeadK > FOLLOW_COAST_LEAD_A and room > 0. and (closing <= 0. or closing ** 2 / (2. * room) <= -FOLLOW_COAST_ACCEL)
    if hard:
      self.a_follow_coast = None
    elif self.a_follow_coast is not None:
      if ok:
        self.a_follow_coast = min(self.a_follow_coast + FOLLOW_COAST_JERK * self.dt, FOLLOW_COAST_ACCEL)
      else:
        self.a_follow_coast -= FOLLOW_COAST_EXIT_JERK * self.dt
      if self.a_follow_coast <= a_mpc:  # the MPC asks no more than the hold: it has the plan back
        self.a_follow_coast = None
    elif ok and a_mpc < FOLLOW_COAST_ACCEL:
      self.a_follow_coast = a_mpc  # starts from the MPC's own ask, then rises to the coast
    return a_mpc if self.a_follow_coast is None else max(a_mpc, self.a_follow_coast)

  def update_pre_turn(self, sm):
    """the pre-turn slowdown's accel cap (pre_turn.py), or None; only ever lowers the plan. On openpilot long only. An error
    disables only it, for the rest of the drive."""
    if not self.CP.openpilotLongitudinalControl or self.pre_turn is None:
      return None
    try:
      cap = self.pre_turn.update(sm, float(self.output_a_target))
      if cap is not None and not math.isfinite(cap):
        self.pre_turn.cap = cap = None  # dropped, and not logged as applied
      dbg = self.pre_turn.dbg
      braking = cap is not None and cap < float(self.output_a_target) - 0.05
      key = (dbg.get('state'), braking)
      # one line per state/braking change or rule event: drives show each turn ('lc_soft' repeats every frame of a lane change)
      if key != self.pre_turn_logged or any(e != 'lc_soft' for e in dbg.get('events') or ()):
        self.pre_turn_logged = key
        def r2(x):
          return None if x is None else round(float(x), 2)
        cloudlog.event("pre_turn", state=dbg.get('state'), braking=braking, reason=dbg.get('reason'), events=list(dbg.get('events') or []),
                       side=dbg.get('side'), fast=bool(dbg.get('fast')), v_ego=r2(sm['carState'].vEgo), tgt_d=r2(dbg.get('tgt_d')),
                       vt=r2(dbg.get('vt')), cap=r2(cap), plan=r2(self.output_a_target))
      return None if cap is None else float(cap)
    except Exception:
      if not self.pre_turn_error_logged:
        self.pre_turn_error_logged = True
        cloudlog.exception("pre_turn: disabled after an error")
      self.pre_turn = None
      return None

  def update_force_stop_accel(self, v_ego, a_prev):
    """the accel that stops the car at a confirmed STOP sign's aim (StopPlan.stop_accel), or None: the MPC and the speed ceiling
    ease the brake off over the last metres and roll past it. Only ever lowers the plan. In and out within FORCE_STOP_JERK; at
    once when the forced stop itself ends (gas, brake, disengaged)"""
    a_stop = self.force_stop_plan.stop_accel
    step = FORCE_STOP_JERK * self.dt
    if not self.force_stop_plan.forcing or not self.CP.openpilotLongitudinalControl or v_ego < FORCE_STOP_STOPPING_V:
      self.a_force_stop = None
    elif a_stop is not None:
      last = self.a_force_stop
      self.a_force_stop = max(a_stop, a_prev - step) if last is None else float(np.clip(a_stop, last - step, last + step))
    elif self.a_force_stop is not None:
      self.a_force_stop = self.a_force_stop + step if self.a_force_stop + step < 0. else None
    return self.a_force_stop

  def update_card_stop_slow(self, sm):
    """the card stop slowdown's accel cap (card_stop_slow.py), or None; only ever lowers the plan. On openpilot long with Vision
    Force Stop on only (it slows the car so VFS can stop at a sign the camera sees late). An error disables only it, for the
    rest of the drive."""
    if not self.CP.openpilotLongitudinalControl or self.card_stop_slow is None:
      return None
    try:
      cs = sm['carState']
      cap = self.card_stop_slow.update(sm, float(self.output_a_target), enabled=self.vision_force_stop.enabled,
                                       active=bool(sm['carControl'].longActive), gas=bool(cs.gasPressed), brake=bool(cs.brakePressed))
      if cap is not None and not math.isfinite(cap):
        self.card_stop_slow.out = cap = None
      braking = cap is not None and cap < float(self.output_a_target)
      if braking != self.card_stop_slow_logged:  # one line per change: drives show where it braked
        self.card_stop_slow_logged = braking
        cloudlog.event("card_stop_slow", braking=braking, v_ego=round(float(cs.vEgo), 2),
                       stop_m=None if self.card_stop_slow.rem is None else round(self.card_stop_slow.rem, 1))
      return None if cap is None else float(cap)
    except Exception:
      cloudlog.exception("card_stop_slow: disabled after an error")
      self.card_stop_slow = None
      return None

  def update_turn_launch(self, sm, v_ego, reset_state, a_e2e, stop_e2e):
    """the e2e candidate with the turn launch's lift (turn_launch.py); only ever raises it, and the other candidates and the
    caps still hold what is published. On Mazda openpilot long only. An error disables only it, for the rest of the drive."""
    if self.turn_launch is None or self.CP.brand != 'mazda' or not self.CP.openpilotLongitudinalControl:
      return a_e2e
    try:
      hazard = (stop_e2e or self.fcw or sm['controlsState'].forceDecel or self.force_stop_plan.forcing or
                self.force_stop_plan.obstacle_m is not None or self.force_stop_plan.speed_ceiling_mps is not None)
      lift = self.turn_launch.update(sm, v_ego, float(a_e2e), block=bool(reset_state), hazard=bool(hazard))
      return a_e2e + lift if math.isfinite(lift) and lift > 0. else a_e2e
    except Exception:
      cloudlog.exception("turn_launch: disabled after an error")
      self.turn_launch = None
      return a_e2e

  def resume_launch(self, sm, v_ego, reset_state, a_e2e, stop_e2e, a_mpc, a_cruise):
    """RES at a stop-sign hold (Vision Force Stop sign_resume_ns): the model's own stop at the line no longer holds the car
    and the e2e candidate is at least RESUME_LAUNCH_ACCEL. Once per RES press: ends for good on a hazard; handed back once the
    model asks as much; past RESUME_LAUNCH_MAX_V or RESUME_LAUNCH_MAX_T it fades down to the model's ask.
    A lead is a hazard when the lead MPC (a_mpc) holds the car back for it, or radar has it no faster than the car (a crossing
    car: the MPC alone ends it later). One driving away is none (route 37 t=162.5: it ended the launch, the car stayed), and a
    camera-only one is left to the MPC (the same stop: 0.6 s of one at 34 m, 1.8 m/s)."""
    model_accel = float(sm['modelV2'].action.desiredAcceleration)
    leads = [lead for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo) if lead.present]
    lead_hazard = bool(leads) and (a_mpc < min(a_cruise, RESUME_LAUNCH_ACCEL) or any(lead.radar and lead.vLead <= v_ego for lead in leads))
    hazard = (reset_state or self.fcw or lead_hazard or sm['carState'].brakePressed or self.force_stop_plan.forcing or
              model_accel <= RESUME_LAUNCH_MODEL_BRAKE)
    press = self.force_stop_plan.sign_resume_ns
    if press and (hazard or self.resume_launch_floor is not None):
      # a hazard while the press waits uses it up: no launch once it clears, RES again; so does a launch already running
      self.resume_launch_used_ns = press
    if self.resume_launch_floor is None and press and press != self.resume_launch_used_ns and not hazard:
      self.resume_launch_floor, self.resume_launch_t, self.resume_launch_used_ns = RESUME_LAUNCH_ACCEL, 0., press
    if self.resume_launch_floor is None:
      return a_e2e, stop_e2e
    self.resume_launch_t += self.dt
    fading = (v_ego >= RESUME_LAUNCH_MAX_V or self.resume_launch_t >= RESUME_LAUNCH_MAX_T or
              self.resume_launch_floor < RESUME_LAUNCH_ACCEL)
    if fading:
      self.resume_launch_floor -= RESUME_LAUNCH_FADE_JERK * self.dt
    # a fade ends at the model's ask even while it still says stop: the override never outlives the fade
    if hazard or (a_e2e >= self.resume_launch_floor and (fading or not stop_e2e)):
      self.resume_launch_floor = None
      return a_e2e, stop_e2e
    return max(a_e2e, self.resume_launch_floor), False

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.source_published
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.a_target_published)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)

    self.publish_longitudinal_plan_sp(sm, pm)
