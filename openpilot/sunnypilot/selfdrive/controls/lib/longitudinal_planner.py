"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import math

import numpy as np

from openpilot.cereal import messaging, custom
from opendbc.car import structs
from opendbc.car.interfaces import ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_set_speed.controller import E2ESetSpeedController
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_alerts_helper import E2EAlertsHelper
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.limits import OP_LONG_RELEASE_JERK_X, SCC_V_FIRM_JERK, \
  op_long_a_budget, op_long_cruise_jerk
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.zoompilot import make_smart_cruise_control
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.assist_mirror import SpeedLimitAssistMirror
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.helpers import pcm_machine_owns_sla
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.icbm_latch import icbm_active
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist_zp import SpeedLimitAssistZP
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver
from openpilot.sunnypilot.selfdrive.controls.lib.radar_stop import RadarStopBonus, stock_stop_bonus
from openpilot.sunnypilot.selfdrive.controls.lib.roll_in import RollIn
from openpilot.sunnypilot.selfdrive.controls.lib.stock_gap import StockGap
from openpilot.sunnypilot.selfdrive.controls.lib.stop_hold import StopHold
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.models.helpers import get_active_bundle

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource
SCC_SOURCES = (LongitudinalPlanSource.sccVision, LongitudinalPlanSource.sccMap)
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]


class NoCurveSpeed:
  def reset(self):
    pass

  def update(self, model, roll, v_ego) -> float:
    return 0.0


class LongitudinalPlannerSP:
  # set by the host planner before the e2e candidate is built
  CP: structs.CarParams
  dt: float
  a_cruise: float
  v_desired_trajectory: np.ndarray
  a_desired_trajectory: np.ndarray

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, mpc):
    self.events_sp = EventsSP()
    self.e2e_set_speed = E2ESetSpeedController()
    self.scc = make_smart_cruise_control(CP)
    self.CP = CP
    self.CP_SP = CP_SP
    self.resolver = SpeedLimitResolver(CP)
    # cars whose setpoint only the driver can move run the SLA machine here; everywhere
    # else it runs in card (the cruise arbiter, next to the buttons and the setpoint) and
    # gets mirrored (speed_limit.helpers.pcm_machine_owns_sla). On Mazda alpha long the owner
    # follows card's ICBM decision, which only moves between engagements.
    self.sla_machine = SpeedLimitAssistZP(CP, CP_SP) if pcm_machine_owns_sla(CP, icbm_active=False) else None
    self.sla_mirror = SpeedLimitAssistMirror(CP, CP_SP)
    self.sla = self._sla_owner(not CP_SP.pcmCruiseSpeed)
    self.generation = int(model_bundle.generation) if (model_bundle := get_active_bundle()) else None
    self.source = LongitudinalPlanSource.cruise
    self.a_curve_cap: float | None = None  # the cap for a bend that needs more than vision's budget, while it brakes or is let go
    self.e2e_alerts_helper = E2EAlertsHelper()
    self.openpilot_longitudinal = CP.openpilotLongitudinalControl
    # the room needs the radar's own tracks: on the Mazda that is the radar race, the teardown has none
    self.radar_stop = RadarStopBonus(stock_stop_bonus(CP.brand) if self.openpilot_longitudinal and not CP.radarUnavailable else 0.0)
    self.stock_gap = StockGap(CP.brand)
    self.roll_in = RollIn()

    self.output_v_target = 0.
    self.output_a_target = 0.
    self.seed_fault_logged = False
    self.a_cruise = 0.
    self.a_cruise_prev = 0.
    self.v_ego = 0.
    self.stop_hold = StopHold()

  def _sla_owner(self, icbm: bool):
    # the machine exists only on pcm openpilot-long cars, where it owns SLA while ICBM is passive
    return self.sla_machine if self.sla_machine is not None and not icbm else self.sla_mirror

  # LongitudinalPlanner assigns this every frame: a release shorter than the debounce keeps the stop
  @property
  def output_should_stop(self) -> bool:
    return self.stop_hold.should_stop

  @output_should_stop.setter
  def output_should_stop(self, should_stop: bool) -> None:
    self.stop_hold.update(should_stop)

  def update_targets(self, sm: messaging.SubMaster, v_ego: float, a_ego: float, v_cruise: float) -> tuple[float, float]:
    CS = sm['carState']
    v_cruise_cluster_kph = min(CS.vCruiseCluster, V_CRUISE_MAX)
    v_cruise_cluster = v_cruise_cluster_kph * CV.KPH_TO_MS

    long_enabled = sm['carControl'].enabled
    long_override = sm['carControl'].cruiseControl.override

    # Smart Cruise Control
    # SCC has nothing to act through without openpilot long or ICBM, the same condition
    # controlsd gates longActive on. Its params outlive that, so gate it here.
    icbm = icbm_active(sm['carStateSP'], self.CP_SP)
    scc_actionable = self.CP.openpilotLongitudinalControl or icbm
    self.scc.update(sm, long_enabled and scc_actionable, long_override, v_ego, a_ego, v_cruise)

    # Speed Limit Resolver
    self.resolver.update(v_ego, sm)

    # Speed Limit Assist
    sla = self._sla_owner(icbm)
    if sla is not self.sla:
      sla.reset()
      self.sla = sla
    self.sla_mirror.session = sm['carStateSP'].zoompilot.cruiseSession
    has_speed_limit = self.resolver.speed_limit_valid or self.resolver.speed_limit_last_valid
    self.sla.update(long_enabled, long_override, v_ego, a_ego, v_cruise_cluster, self.resolver.speed_limit,
                    self.resolver.speed_limit_final_last, has_speed_limit, self.resolver.distance, self.events_sp)

    targets = {
      LongitudinalPlanSource.cruise: (v_cruise, a_ego),
      LongitudinalPlanSource.sccVision: (self.scc.vision.output_v_target, self.scc.vision.output_a_target),
      LongitudinalPlanSource.sccMap: (self.scc.map.output_v_target, self.scc.map.output_a_target),
      # the mirror ramps a lower cap for the plan only; the pcm machine has no ramp
      LongitudinalPlanSource.speedLimitAssist: (getattr(self.sla, 'plan_v_target', self.sla.output_v_target), self.sla.output_a_target),
    }

    self.source = min(targets, key=lambda k: targets[k][0])
    v_target, a_target = targets[self.source]

    # The pair returned here becomes the MPC seed (set_cur_state pins stage 0 to it), and a
    # single NaN in the seed poisons HPIPM's memory past acados_reset: every solve after it
    # fails, the plan stays at zero and the car never resumes. No source may reach the
    # solver with a non-finite target; fall back to what the cruise path would have given.
    if not (math.isfinite(v_target) and math.isfinite(a_target)):
      if not self.seed_fault_logged:
        self.seed_fault_logged = True
        cloudlog.error(f"longitudinal_planner: non-finite target from {self.source}: v={v_target} a={a_target}")
      v_target = v_cruise if math.isfinite(v_cruise) else v_ego
      a_target = a_ego if math.isfinite(a_ego) else 0.
      if not math.isfinite(v_target):
        v_target = 0.
      self.source = LongitudinalPlanSource.cruise

    # The host seeds the MPC from a_target on openpilot long only (set_cur_state, and its starting
    # speed integrates it), so there a limiter may lower it below the plan's last output (a_ego),
    # never raise it. ICBM reads the per-source aTargets, untouched here.
    if self.CP.openpilotLongitudinalControl and math.isfinite(a_ego):
      a_target = min(a_target, a_ego)

    self.output_v_target, self.output_a_target = v_target, a_target
    # the host's cruise candidate inputs, before it overwrites a_cruise this frame
    self.a_cruise_prev, self.v_ego = self.a_cruise, CS.vEgo
    return self.output_v_target, self.output_a_target

  def update_cruise_accel(self, a_cruise: float, unlimited: bool = False) -> float:
    """Upstream caps the cruise candidate at A_CRUISE_MIN, gentle for a set-speed drop, and SLA
    coasts down to a lower limit the same way. SCC brakes for a curve through the same candidate by
    lowering v_cruise, planned on its own budget: while it is the target, rebuild the candidate from
    it with that budget as the floor. Its a_target is not a plan to take (the map passes a_ego through).
    Positive accel is released faster than brake is built, and never past one cruise step below zero.
    unlimited: what the target asks this cycle, without the jerk limit (the gas handover's ask)."""
    if self.source not in SCC_SOURCES:
      return a_cruise
    j = op_long_cruise_jerk(self.v_ego) * DT_MDL
    budget = op_long_a_budget(self.source == LongitudinalPlanSource.sccVision)
    a_limiter = np.clip(self.output_v_target - self.v_ego, -budget, ACCEL_MAX)
    if unlimited:
      return min(a_cruise, float(a_limiter))
    a_low = self.a_cruise_prev - j
    if self.a_cruise_prev > 0.:
      a_low = min(a_low, max(self.a_cruise_prev - OP_LONG_RELEASE_JERK_X * j, -j))
    return min(a_cruise, float(np.clip(a_limiter, a_low, self.a_cruise_prev + j)))

  def update_curve_cap(self, reset_state: bool, a_prev: float) -> float | None:
    """The plan's cap for a bend ahead that needs more than vision's comfort budget (firm_decel), None without one. It holds
    whichever target is the lowest: a set speed or limit lowered on a ramp must not end the braking the ramp needs. Built
    from the last plan and let go at SCC_V_FIRM_JERK; it only ever lowers the plan, so no other braking is eased by it."""
    firm = self.scc.vision.firm_decel if self.openpilot_longitudinal and not reset_state else 0.
    step = SCC_V_FIRM_JERK * DT_MDL
    if firm > 0.:
      # from the last plan, also where the need returns while the cap is let go; harder braking for something else is not taken over
      a = min(math.inf if self.a_curve_cap is None else self.a_curve_cap, max(a_prev, -firm))
      # positive accel comes off as under the other curve limiters
      a_low = min(a - step, max(a - OP_LONG_RELEASE_JERK_X * op_long_cruise_jerk(self.v_ego) * DT_MDL, -step))
      self.a_curve_cap = float(np.clip(-firm, a_low, a + step))
    elif self.a_curve_cap is not None:
      self.a_curve_cap += step
      if reset_state or self.a_curve_cap >= 0.:
        self.a_curve_cap = None
    return self.a_curve_cap

  def update_e2e_target(self, sm: messaging.SubMaster, a_model: float, should_stop_model: bool,
                        reset_state: bool) -> tuple[float, bool]:
    """The e2e candidate the host planner takes the minimum over. Without openpilot longitudinal it
    can never be the minimum (cruise, listed first, wins a tie) and never asks to stop."""
    is_e2e = self.CP.openpilotLongitudinalControl
    # lateral acceleration from the measured steering: controlsd's curvature from the learned steer
    # ratio, angle offset and roll
    steer_lat_accel = sm['controlsState'].curvature * sm['carState'].vEgo ** 2
    # chill mode's answer: the MPC candidate as the host takes it from this frame's solution (a lead,
    # or its synthetic one far ahead), and last frame's cruise candidate (the host builds this
    # frame's after the e2e candidate)
    a_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                action_t=self.CP.longitudinalActuatorDelay + DT_MDL)
    a_chill = min(float(a_mpc), self.a_cruise)
    # output_v_target is this frame's cruise target after SCC and SLA, which the lift's floor approaches
    a_e2e = self.e2e_set_speed.update(sm, a_model, a_chill, is_e2e, reset_state, steer_lat_accel, self.output_v_target)
    if not is_e2e:
      return ACCEL_MAX, False
    # the last metres behind a stopped lead with room earned belong to the lead MPC (roll_in). The room is
    # this frame's: the host steps radar_stop before it builds the e2e candidate
    return self.roll_in.update(self.v_ego, sm['radarState'].leadOne, self.radar_stop.agreed[0], float(self.radar_stop.bonus[0]),
                               sm['modelV2'], a_e2e, should_stop_model, float(a_mpc))

  def _update_curve_speed(self) -> None:
    # with Smart Cruise Control vision on, curve slowdown is its job, not upstream's e2e curve offset
    scc_curves = self.scc.vision.enabled and self.openpilot_longitudinal
    if scc_curves != isinstance(self.curve_speed, NoCurveSpeed):
      self.curve_speed = NoCurveSpeed() if scc_curves else CurveSpeed(self.dt)

  def stock_t_follow(self, sm: messaging.SubMaster, v_ego: float, stop_bonus) -> float | None:
    """The follow time of the stock cruise's distance setting, where the car reports one, on the stock
    cruise's own stop distance behind leads both sensors agree on (stock_follow, stock_gap)."""
    gap_bars = int(sm['carStateSP'].zoompilot.stockGapBars) if self.openpilot_longitudinal else 0
    return self.stock_gap.update(gap_bars, v_ego, sm['radarState'], sm['modelV2'].leadsV3, stop_bonus)

  def radar_stop_bonus(self, sm: messaging.SubMaster, v_ego: float):
    """Each lead's room under STOP_DISTANCE, earned where radar and camera agree on it (radar_stop)."""
    return self.radar_stop.update(v_ego, sm['carState'].aEgo, sm['radarState'], sm['modelV2'].leadsV3)

  def update(self, sm: messaging.SubMaster) -> None:
    self._update_curve_speed()

    self.events_sp.clear()
    # before the host's boost gate reads e2e_set_speed.enabled
    self.e2e_set_speed.refresh()

    self.e2e_alerts_helper.update(sm, self.events_sp)

  def publish_longitudinal_plan_sp(self, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    plan_sp_send = messaging.new_message('longitudinalPlanSP')

    plan_sp_send.valid = sm.all_checks(service_list=['carState', 'controlsState'])

    longitudinalPlanSP = plan_sp_send.longitudinalPlanSP
    longitudinalPlanSP.longitudinalPlanSource = self.source
    longitudinalPlanSP.vTarget = float(self.output_v_target)
    longitudinalPlanSP.aTarget = float(getattr(self, 'a_target_published', self.output_a_target))
    longitudinalPlanSP.events = self.events_sp.to_msg()

    # Smart Cruise Control
    smartCruiseControl = longitudinalPlanSP.smartCruiseControl
    # Vision Control
    sccVision = smartCruiseControl.vision
    sccVision.state = self.scc.vision.state
    sccVision.vTarget = float(self.scc.vision.output_v_target)
    sccVision.aTarget = float(self.scc.vision.output_a_target)
    sccVision.currentLateralAccel = float(self.scc.vision.current_lat_acc)
    sccVision.maxPredictedLateralAccel = float(self.scc.vision.max_pred_lat_acc)
    sccVision.enabled = self.scc.vision.is_enabled
    sccVision.active = self.scc.vision.is_active
    # Map Control
    sccMap = smartCruiseControl.map
    sccMap.state = self.scc.map.state
    sccMap.vTarget = float(self.scc.map.output_v_target)
    sccMap.aTarget = float(self.scc.map.output_a_target)
    sccMap.enabled = self.scc.map.is_enabled
    sccMap.active = self.scc.map.is_active

    # Speed Limit
    speedLimit = longitudinalPlanSP.speedLimit
    resolver = speedLimit.resolver
    resolver.speedLimit = float(self.resolver.speed_limit)
    resolver.speedLimitLast = float(self.resolver.speed_limit_last)
    resolver.speedLimitFinal = float(self.resolver.speed_limit_final)
    resolver.speedLimitFinalLast = float(self.resolver.speed_limit_final_last)
    resolver.speedLimitValid = self.resolver.speed_limit_valid
    resolver.speedLimitLastValid = self.resolver.speed_limit_last_valid
    resolver.speedLimitOffset = float(self.resolver.speed_limit_offset)
    resolver.distToSpeedLimit = float(self.resolver.distance)
    resolver.source = self.resolver.source
    assist = speedLimit.assist
    assist.state = self.sla.state
    assist.enabled = self.sla.is_enabled
    assist.active = self.sla.is_active
    assist.vTarget = float(self.sla.output_v_target)
    assist.aTarget = float(self.sla.output_a_target)

    # E2E Alerts
    e2eAlerts = longitudinalPlanSP.e2eAlerts
    e2eAlerts.greenLightAlert = self.e2e_alerts_helper.green_light_alert
    e2eAlerts.leadDepartAlert = self.e2e_alerts_helper.lead_depart_alert

    # zoompilot: experimental mode's Set Speed Assist
    zoompilot = longitudinalPlanSP.zoompilot
    self.e2e_set_speed.fill(zoompilot.e2eSetSpeed)
    # zoompilot's vision planner only; 0 tells the ICBM servo there is no lookahead
    zoompilot.sccVAheadMin = float(getattr(self.scc.vision, 'v_ahead_min', 0.))
    zoompilot.stockGapTFollow = float(self.stock_gap.t_follow or 0.)
    zoompilot.stockGapRoom = float(self.stock_gap.room)
    # banner only: the host planner's Vision Force Stop holds at a confirmed stop sign until the gas or RES
    force_stop_plan = getattr(self, 'force_stop_plan', None)
    zoompilot.stopSignHold = bool(force_stop_plan is not None and force_stop_plan.sign_hold and sm['carState'].standstill)
    # the pre-turn slowdown (host planner's pre_turn, pre_turn.py)
    pre_turn = getattr(self, 'pre_turn', None)
    if pre_turn is not None:
      dbg = pre_turn.dbg
      zoompilot.preTurnActive = pre_turn.cap is not None
      zoompilot.preTurnAccel = float(pre_turn.cap) if pre_turn.cap is not None else 0.
      zoompilot.preTurnState = str(dbg.get('state', 'idle')) + (f":{dbg['reason']}" if dbg.get('reason') else '')
      zoompilot.preTurnDistance = float(dbg['tgt_d']) if dbg.get('tgt_d') is not None else -1.
    zoompilot.radarStopRoom = float(self.radar_stop.bonus[0])
    self.roll_in.fill(zoompilot.rollIn)

    pm.send('longitudinalPlanSP', plan_sp_send)
