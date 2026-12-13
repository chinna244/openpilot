"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Card-side cruise arbiter on stock-ACC (ICBM) cars: press classification at the edges,
the confirm/dismiss/decline flow, the prompt freeze and its timers.
"""
import pytest

from openpilot.cereal import custom
from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import car as car_struct
from opendbc.car.toyota.values import CAR as TOYOTA
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.helpers import pcm_machine_owns_sla
from openpilot.sunnypilot.selfdrive.car import cruise_arbiter
from openpilot.sunnypilot.selfdrive.car.cruise_arbiter import CruiseArbiter, CONFIRM_FOLLOW_PERIOD, CONFIRM_REACTION_FRAMES, DRIVER_DIAL_FRAMES, \
  LATE_ANSWER_PERIOD, REPROMPT_COOLDOWN, REPROMPT_COOLDOWN_LONG, REPROMPT_HOLD, REPROMPT_MAX, \
  PRE_ACTIVE_GUARD_PERIOD as ARBITER_PROMPT_PERIOD, DISABLED_GUARD_PERIOD as ARBITER_GUARD_PERIOD
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode

SpeedLimitAssistState = custom.LongitudinalPlanSP.SpeedLimit.AssistState
ButtonType = car_struct.CarState.ButtonEvent.Type

DEFAULT_CAR = TOYOTA.TOYOTA_RAV4_TSS2


class TestCruiseArbiterNonPcm:
  """Stock-ACC (button-actuated) cars: pcmCruise=True, openpilotLongitudinalControl=False,
  pcmCruiseSpeed=False. The session runs in the card-side cruise arbiter, synchronous
  with the buttons: presses are classified once at their edges (dismiss at press,
  confirm/decline at release), so the confirm press's own dash step and ICBM-injected
  presses can never tear a session down (the seg16 F1 bug class)."""

  MPH = CV.MPH_TO_MS

  def setup_method(self, method):
    self.params = Params()
    self.params.put("IsReleaseSpBranch", True, block=True)
    self.params.put("SpeedLimitMode", int(Mode.assist), block=True)
    self.params.put_bool("IsMetric", False, block=True)

    CarInterface = interfaces[DEFAULT_CAR]
    CP = CarInterface.get_non_essential_params(DEFAULT_CAR)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, DEFAULT_CAR)
    CP.openpilotLongitudinalControl = False
    CP.pcmCruise = True
    CP_SP.pcmCruiseSpeed = False
    CP_SP.intelligentCruiseButtonManagementAvailable = True
    self.arb = CruiseArbiter(CP, CP_SP)
    self.arb.read_params(self.params)
    assert self.arb.applicable
    self.v_cruise_kph = 60 * CV.MPH_TO_KPH

  def _lp(self, limit_mph, has_limit=True, current=None):
    """current=False: no source has a limit now, only the resolver's last one (has_limit)."""
    lp = custom.LongitudinalPlanSP()
    lp.speedLimit.resolver.speedLimit = limit_mph * self.MPH
    lp.speedLimit.resolver.speedLimitFinalLast = limit_mph * self.MPH
    lp.speedLimit.resolver.speedLimitLastValid = has_limit
    lp.speedLimit.resolver.speedLimitValid = has_limit if current is None else current
    return lp

  def frame(self, cluster_mph, limit_mph, has_limit=True, events=None, v_mph=0., gas=False, current=None, steer_deg=0.):
    self.arb.update_limit(self._lp(limit_mph, has_limit, current))
    CS = car_struct.CarState()
    CS.buttonEvents = events or []
    CS.vEgo = v_mph * self.MPH
    CS.steeringAngleDeg = steer_deg
    CS.gasPressed = gas
    CS.standstill = v_mph < 0.1
    self.v_cruise_kph = self.arb.step(CS, True, self.v_cruise_kph, cluster_mph * CV.MPH_TO_KPH)

  def press(self, button_type, cluster_mph, limit_mph, has_limit=True):
    self.frame(cluster_mph, limit_mph, has_limit,
               [car_struct.CarState.ButtonEvent(type=button_type, pressed=True)])
    self.frame(cluster_mph, limit_mph, has_limit,
               [car_struct.CarState.ButtonEvent(type=button_type, pressed=False)])

  def go_pre_active(self, cluster_mph, limit_mph, read=True):
    self.frame(cluster_mph, limit_mph)
    self.arb._enter_prompt()
    self.frame(cluster_mph, limit_mph)
    assert self.arb.state == SpeedLimitAssistState.preActive
    if read:
      self.read_prompt(cluster_mph, limit_mph)

  def settle_dial(self, cluster_mph, limit_mph):
    # a prompt never opens under a driver who pressed within the last DRIVER_DIAL_PERIOD
    for _ in range(DRIVER_DIAL_FRAMES):
      self.frame(cluster_mph, limit_mph)

  def read_prompt(self, cluster_mph, limit_mph):
    # a press inside the reaction window is a plain press, not an answer
    for _ in range(CONFIRM_REACTION_FRAMES):
      self.frame(cluster_mph, limit_mph)

  def test_confirm_press_sticks(self):
    """F1 regression: one + press confirms; neither the press's own dash step nor ICBM
    walking the dash afterward may tear the session down."""
    self.go_pre_active(cluster_mph=40, limit_mph=45)

    self.press(ButtonType.accelCruise, 40, 45)
    assert self.arb.state == SpeedLimitAssistState.active

    # the ECU applies the confirm press's own +1 next frame
    self.frame(41, 45)
    assert self.arb.state == SpeedLimitAssistState.active
    # ICBM walks the dash to the target across the following seconds
    for cluster in (42, 43, 44, 45):
      self.frame(cluster, 45)
      assert self.arb.state == SpeedLimitAssistState.active

  def test_up_confirm_adopts_setpoint(self):
    """+ on a prompt above the setpoint raises v_cruise to the limit (never lowers it);
    the confirm press itself must not also increment."""
    self.v_cruise_kph = 40 * CV.MPH_TO_KPH
    self.go_pre_active(cluster_mph=40, limit_mph=45)

    self.press(ButtonType.accelCruise, 40, 45)
    assert self.arb.state == SpeedLimitAssistState.active
    assert round(self.v_cruise_kph * CV.KPH_TO_MPH) == 45

  def test_down_confirm_lowers_baseline(self):
    """- lowers the setpoint to the limit, as + raises it: nothing that later lifts the cap walks the car back up."""
    self.go_pre_active(cluster_mph=60, limit_mph=45)
    self.press(ButtonType.decelCruise, 60, 45)
    assert self.arb.state == SpeedLimitAssistState.active
    assert round(self.v_cruise_kph * CV.KPH_TO_MPH) == 45

  def test_press_inside_the_reaction_window_is_a_plain_press(self):
    """A + tap 0.25 s after the prompt opened was aimed at the setpoint, not the prompt
    (route 0000011c t=1677.3): it increments, owns nothing and the prompt stays open for
    a confirm once the driver has read it."""
    self.go_pre_active(40, 45, read=False)
    for _ in range(25):
      self.frame(40, 45)
    v_before = self.v_cruise_kph
    self.press(ButtonType.accelCruise, 40, 45)
    assert self.arb.state == SpeedLimitAssistState.preActive
    assert not self.arb.press_owned(ButtonType.accelCruise)
    assert self.v_cruise_kph == v_before, "the arbiter adopted the limit on an unread prompt"
    self.read_prompt(41, 45)
    self.press(ButtonType.accelCruise, 41, 45)
    assert self.arb.state == SpeedLimitAssistState.active

  def test_no_prompt_opens_under_a_dialing_driver(self):
    """From engagement and on a new limit alike, the prompt waits until the driver has
    not pressed for DRIVER_DIAL_PERIOD."""
    self.arb.state = SpeedLimitAssistState.inactive
    self.frame(40, 40)
    self.press(ButtonType.accelCruise, 40, 40)
    self.frame(41, 45)  # a new limit mid-dial
    assert self.arb.state == SpeedLimitAssistState.inactive
    self.settle_dial(41, 45)
    self.frame(41, 45)
    assert self.arb.state == SpeedLimitAssistState.preActive

  def test_wrong_direction_press_declines(self):
    """A release against the confirm direction is a decline: the session ends right away
    (instead of a prompt lingering over a driver who is dialing the other way), the press
    still increments, and the next limit change re-prompts normally."""
    self.go_pre_active(cluster_mph=40, limit_mph=45)

    self.press(ButtonType.decelCruise, 40, 45)  # limit is above: requires +
    assert self.arb.state == SpeedLimitAssistState.inactive
    assert not self.arb.press_owned(ButtonType.decelCruise)

    # declining is not a dismissal: a new limit re-prompts
    self.settle_dial(40, 45)
    self.frame(40, 35)
    assert self.arb.state == SpeedLimitAssistState.preActive

  def settled_press_deactivates(self):
    self.go_pre_active(cluster_mph=50, limit_mph=45)
    self.press(ButtonType.decelCruise, 50, 45)
    assert self.arb.state == SpeedLimitAssistState.active
    self.frame(45, 45)  # ICBM finished the move

    self.frame(45, 45, events=[car_struct.CarState.ButtonEvent(type=ButtonType.accelCruise, pressed=True)])
    assert self.arb.state == SpeedLimitAssistState.inactive
    assert self.arb.press_owned(ButtonType.accelCruise)  # the ECU step re-anchors, no increment
    self.frame(45, 45, events=[car_struct.CarState.ButtonEvent(type=ButtonType.accelCruise, pressed=False)])
    assert self.arb.press_owned(ButtonType.accelCruise)

  def test_settled_press_deactivates(self):
    """Settled at the limit, a press hands the buttons back at the press edge."""
    self.settled_press_deactivates()

  def mid_move_press_aborts(self):
    self.go_pre_active(cluster_mph=60, limit_mph=45)
    self.press(ButtonType.decelCruise, 60, 45)
    assert self.arb.state == SpeedLimitAssistState.active

    self.press(ButtonType.accelCruise, 52, 45)  # mid-walk
    assert self.arb.state == SpeedLimitAssistState.inactive

  def test_mid_move_press_aborts(self):
    """A + press while ICBM is still walking the dash down aborts the session; the servo
    then restores the driver's setpoint because the plan min releases."""
    self.mid_move_press_aborts()

  def test_rearms_on_next_limit_change(self):
    self.mid_move_press_aborts()

    self.frame(60, 45)  # same limit: stays down
    assert self.arb.state == SpeedLimitAssistState.inactive
    self.settle_dial(60, 45)
    self.frame(60, 35)  # new limit posted -> new session
    assert self.arb.state == SpeedLimitAssistState.preActive

  def test_only_a_press_resolves_a_prompt(self):
    """A dash the ICBM servo walks through the limit for a curve confirms nothing (route
    269: a prompt opened 4 s before an apex and the servo keeps braking through it); the
    driver's press toward the limit still does."""
    self.go_pre_active(cluster_mph=50, limit_mph=45)
    for cluster in (48, 46, 45, 44):
      self.frame(cluster, 45)
      assert self.arb.state == SpeedLimitAssistState.preActive, cluster
    self.press(ButtonType.accelCruise, 44, 45)
    assert self.arb.state == SpeedLimitAssistState.active

  def test_prompt_is_skipped_when_the_dash_already_shows_the_limit(self):
    self.frame(45, 50)
    self.arb._enter_prompt()
    assert self.arb.state == SpeedLimitAssistState.preActive
    self.frame(45, 45)
    self.arb._enter_prompt()
    assert self.arb.state == SpeedLimitAssistState.active

  def test_a_minus_of_two_or_less_is_not_asked(self):
    # route 20 t=916 (2026-12-12): "Press - for 65" at set 66, left there by a + that declined an earlier prompt
    for dash in (46, 47):
      self.setup_method(None)
      self.frame(dash, 45)
      self.arb._enter_prompt()
      assert self.arb.state == SpeedLimitAssistState.inactive
    self.setup_method(None)
    self.frame(48, 45)  # SMALL_DROP_MAX + 1: asked
    self.arb._enter_prompt()
    assert self.arb.state == SpeedLimitAssistState.preActive

  def test_a_session_cap_still_asks_a_small_gap_to_the_dash(self):
    # SMALL_DROP_MAX applies with no cap held: a session holding a confirmed 40 asks a new 38, or its cap moved unasked
    self.frame(40, 38)
    self.arb._set_state(SpeedLimitAssistState.active)
    self.arb.v_cap = 40 * self.MPH
    self.arb._enter_prompt()
    assert self.arb.state == SpeedLimitAssistState.preActive

  def test_an_open_prompt_with_a_cap_held_still_asks_a_small_gap(self):
    # a new limit inside a prompt that froze a session's cap: going inactive would drop the cap unasked (review 2026-12-12)
    self.frame(40, 38)
    self.arb._set_state(SpeedLimitAssistState.preActive)
    self.arb.v_cap = 40 * self.MPH
    self.arb._enter_prompt()
    assert self.arb.state == SpeedLimitAssistState.preActive

  def test_a_session_with_no_cap_still_asks_a_small_gap(self):
    self.frame(40, 38)
    self.arb._set_state(SpeedLimitAssistState.active)
    self.arb._enter_prompt()
    assert self.arb.state == SpeedLimitAssistState.preActive

  def test_a_skipped_small_minus_leaves_no_stale_reask(self):
    self.go_pre_active(cluster_mph=50, limit_mph=40)
    for _ in range(int(ARBITER_PROMPT_PERIOD / DT_CTRL) + 2):
      self.frame(50, 40)  # unanswered: re-asks armed
    self.frame(46, 45)
    self.arb._enter_prompt()  # skipped: 1 over
    assert self.arb.state == SpeedLimitAssistState.inactive
    assert not self.arb._ignored_prompt and self.arb._reprompts_left == REPROMPT_MAX

  def test_a_small_plus_is_still_asked(self):
    self.frame(44, 45)  # 3 of 3 "+" prompts this small were accepted
    self.arb._enter_prompt()
    assert self.arb.state == SpeedLimitAssistState.preActive

  def test_a_new_limit_just_under_the_dash_while_asking_closes_the_prompt(self):
    self.go_pre_active(cluster_mph=50, limit_mph=40)
    for _ in range(int(cruise_arbiter.LIMIT_SETTLE / DT_CTRL) + 1):
      self.frame(50, 49)
    assert self.arb.state == SpeedLimitAssistState.inactive

  def test_prompt_gate_blocks_up_moves_only(self):
    """Card's same-frame veto stops a restore raising the dash past the limit during the
    prompt; a down move (a curve) goes through (route 26b t=480: a whole approach was frozen)."""
    from opendbc.car import structs
    Send = structs.IntelligentCruiseButtonManagement.SendButtonState
    self.go_pre_active(cluster_mph=50, limit_mph=45)
    for send, expect in ((Send.increase, Send.none), (Send.decrease, Send.decrease)):
      cc_sp = structs.CarControlSP()
      cc_sp.intelligentCruiseButtonManagement.sendButton = send
      self.arb.gate_send_button(cc_sp)
      assert cc_sp.intelligentCruiseButtonManagement.sendButton == expect, str(send)

  def test_settled_dismissal_does_not_reactivate(self):
    """After a settled-press dismissal the cluster still equals the limit until the ECU's
    own +-1 step lands; the dial-to-target auto-confirm must not re-arm and fight the
    driver. Dismissal holds until the next limit change."""
    self.settled_press_deactivates()

    for cluster in (45, 45, 46, 46, 46):
      self.frame(cluster, 45)
      assert self.arb.state == SpeedLimitAssistState.inactive

    self.settle_dial(46, 45)
    self.frame(46, 35)  # a genuinely new limit re-arms
    assert self.arb.state == SpeedLimitAssistState.preActive

  def test_limit_dropout_holds_session(self):
    """Map dropout mid-session: the state survives; the cap releases only through the
    resolver's own last-limit semantics."""
    self.go_pre_active(cluster_mph=50, limit_mph=45)
    self.press(ButtonType.decelCruise, 50, 45)
    assert self.arb.state == SpeedLimitAssistState.active

    self.frame(45, 45, has_limit=False)
    assert self.arb.state == SpeedLimitAssistState.active

  def test_prompt_freezes_cap_out_of_session(self):
    """A limit change mid-session prompts and freezes the plan cap at the old session
    target until answered; a decline releases it."""
    self.go_pre_active(cluster_mph=48, limit_mph=40)
    self.press(ButtonType.decelCruise, 48, 40)
    assert self.arb.state == SpeedLimitAssistState.active
    self.frame(40, 40)
    old_cap = self.arb.v_cap
    assert abs(old_cap - 40 * self.MPH) < 0.1
    self.settle_dial(40, 40)

    self.frame(40, 45)  # limit rises: prompt
    assert self.arb.state == SpeedLimitAssistState.preActive
    for _ in range(CONFIRM_REACTION_FRAMES):
      self.frame(40, 45)
      assert self.arb.state == SpeedLimitAssistState.preActive
      assert self.arb.v_cap == old_cap, "prompt must freeze the plan cap"

    self.press(ButtonType.accelCruise, 40, 45)  # confirm up
    assert self.arb.state == SpeedLimitAssistState.active
    assert abs(self.arb.v_cap - 45 * self.MPH) < 0.1

  def test_prompt_times_out(self):
    self.go_pre_active(cluster_mph=50, limit_mph=45)
    for _ in range(int(ARBITER_PROMPT_PERIOD / DT_CTRL) + 2):
      self.frame(50, 45)
    assert self.arb.state == SpeedLimitAssistState.inactive

  def test_wall_clock_timers(self):
    """The arbiter runs at 100 Hz: the prompt window and engage guard must still be
    their wall-clock durations."""
    assert int(ARBITER_PROMPT_PERIOD / DT_CTRL) == 500   # 5 s at 100 Hz
    assert int(ARBITER_GUARD_PERIOD / DT_CTRL) == 50     # 0.5 s at 100 Hz

  @pytest.mark.parametrize("op_long, pcm_cruise, pcm_cruise_speed", [
    (False, True, False),  # ICBM (Mazda stock long)
    (True, True, False),   # ICBM under openpilot longitudinal (Mazda alpha long)
    (True, False, True),   # op-long, no pcmCruise (most ports)
    (True, True, True),    # pcm-op-long, driver-only setpoint (plannerd machine)
  ], ids=["icbm", "icbm_op_long", "op_long_non_pcm", "pcm_op_long"])
  def test_applicability_matches_planner_selection(self, op_long, pcm_cruise, pcm_cruise_speed):
    """The arbiter must cover exactly the cars plannerd mirrors: every car whose setpoint is
    reachable (openpilot's own, or the ICBM buttons). Only a pcm-op-long car with a
    driver-only setpoint keeps the planner machine. A mismatch leaves a car mirroring a
    permanently disabled session."""
    CarInterface = interfaces[DEFAULT_CAR]
    CP = CarInterface.get_non_essential_params(DEFAULT_CAR)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, DEFAULT_CAR)

    CP.openpilotLongitudinalControl = op_long
    CP.pcmCruise = pcm_cruise
    CP_SP.pcmCruiseSpeed = pcm_cruise_speed
    arb = CruiseArbiter(CP, CP_SP)
    mirrored_by_plannerd = not pcm_machine_owns_sla(CP, icbm_active=not pcm_cruise_speed)
    assert mirrored_by_plannerd == (not (op_long and pcm_cruise and pcm_cruise_speed))
    assert arb.applicable == mirrored_by_plannerd, (op_long, pcm_cruise, pcm_cruise_speed)

  def test_op_long_non_pcm_car_confirms(self):
    """Op-long without pcmCruise (e.g. most Hyundai/Honda ports): buttons are
    openpilot's own; the arbiter session and confirm flow must work there too."""
    CarInterface = interfaces[DEFAULT_CAR]
    CP = CarInterface.get_non_essential_params(DEFAULT_CAR)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, DEFAULT_CAR)
    CP.openpilotLongitudinalControl = True
    CP.pcmCruise = False
    CP_SP.pcmCruiseSpeed = True
    self.arb = CruiseArbiter(CP, CP_SP)
    self.arb.read_params(self.params)
    assert self.arb.applicable
    self.v_cruise_kph = 40 * CV.MPH_TO_KPH

    self.go_pre_active(cluster_mph=40, limit_mph=45)
    self.press(ButtonType.accelCruise, 40, 45)
    assert self.arb.state == SpeedLimitAssistState.active
    assert round(self.v_cruise_kph * CV.KPH_TO_MPH) == 45

  # announcements: the "Adjusting to" alert is raised only when the speed the car settles at
  # moves. `cluster` below is card's own setpoint, which the servo's dash moves leave alone.

  def active_at(self, cluster_mph, limit_mph):
    if limit_mph == cluster_mph:
      self.frame(cluster_mph, limit_mph)
      self.arb._enter_prompt()  # the dash already shows the limit: activates
    else:
      self.go_pre_active(cluster_mph, limit_mph)
      self.press(ButtonType.decelCruise, cluster_mph, limit_mph)
      self.settle_dial(cluster_mph, limit_mph)
    self.frame(cluster_mph, limit_mph)
    assert self.arb.state == SpeedLimitAssistState.active

  def announces(self, cluster_mph, limit_mph) -> bool:
    before = self.arb.announce_counter
    self.frame(cluster_mph, limit_mph)
    return self.arb.announce_counter != before

  def test_confirm_announces(self):
    self.go_pre_active(cluster_mph=60, limit_mph=45)
    before = self.arb.announce_counter
    self.press(ButtonType.decelCruise, 60, 45)
    assert self.arb.announce_counter == before + 1

  def test_limit_above_the_held_setpoint_asks(self):
    """Holding 60 under a 60 limit, a 65 limit asks before it raises anything (route 00000018 14:26)."""
    self.active_at(60, 60)
    self.frame(60, 65)
    assert self.arb.state == SpeedLimitAssistState.preActive

  def test_limit_rising_past_the_cap_asks(self):
    """Capped at 55, a 65 limit asks and holds 55 meanwhile (routes 00000017 15:59, 00000019 25:53 raised 35 to 64)."""
    self.active_at(60, 55)
    self.frame(60, 65)
    assert self.arb.state == SpeedLimitAssistState.preActive
    assert abs(self.arb.v_cap - 55 * self.MPH) < 0.1

  def test_limit_falling_asks_and_holds(self):
    """Every change asks, down too: route 00000019 t=1776 an unasked drop cut a confirmed 80 to 63 on I-94."""
    self.active_at(70, 65)
    v_cruise = self.v_cruise_kph
    for _ in range(int(cruise_arbiter.LIMIT_SETTLE / DT_CTRL) + 1):
      self.frame(70, 55)
    assert self.arb.state == SpeedLimitAssistState.preActive
    assert abs(self.arb.v_cap - 65 * self.MPH) < 0.1  # the confirmed target holds while asking
    assert self.v_cruise_kph == v_cruise  # the setpoint is not lowered unasked

  def test_an_unanswered_drop_changes_nothing(self):
    self.active_at(70, 65)
    v_cruise = self.v_cruise_kph
    for _ in range(int((cruise_arbiter.LIMIT_SETTLE + ARBITER_PROMPT_PERIOD) / DT_CTRL) + 2):
      self.frame(70, 55)
    assert self.arb.state == SpeedLimitAssistState.inactive
    assert self.v_cruise_kph == v_cruise

  def test_a_confirmed_drop_applies(self):
    self.active_at(70, 65)
    for _ in range(int(cruise_arbiter.LIMIT_SETTLE / DT_CTRL) + 1):
      self.frame(70, 55)
    self.read_prompt(70, 55)
    self.press(ButtonType.decelCruise, 70, 55)
    assert self.arb.state == SpeedLimitAssistState.active
    assert abs(self.arb.v_cap - 55 * self.MPH) < 0.1

  def test_a_new_limit_while_asking_reopens_with_a_full_window(self):
    """Route 0000001a t=3023: "Press - for 20" became "Press + for 70" with 2.7 s of the old window left."""
    self.go_pre_active(cluster_mph=50, limit_mph=20)
    for _ in range(int(3. / DT_CTRL)):
      self.frame(50, 20)
    for _ in range(int(cruise_arbiter.LIMIT_SETTLE / DT_CTRL) + 1):
      self.frame(50, 70)
    assert self.arb.state == SpeedLimitAssistState.preActive
    assert round(self.arb._slf / self.MPH) == 70
    assert self.arb.pre_active_timer >= int(ARBITER_PROMPT_PERIOD / DT_CTRL) - 2
    assert self.arb._reprompts_left == REPROMPT_MAX  # still the same question budget, not re-armed past it

  def test_a_dash_the_servo_walked_onto_a_new_target_changes_nothing(self):
    """Review 2026-11-27: confirmed 80, the servo walking the dash up shows 70 when a 70 target settles. Not the
    driver's choice: the confirmed 80 holds, and the 70 is asked once the dash moves off it."""
    self.active_at(80, 80)
    for _ in range(int(cruise_arbiter.LIMIT_SETTLE / DT_CTRL) + 1):
      self.frame(70, 70)
    assert self.arb.state == SpeedLimitAssistState.active and round(self.arb.v_cap / self.MPH) == 80
    self.frame(75, 70)
    assert self.arb.state == SpeedLimitAssistState.preActive and round(self.arb.v_cap / self.MPH) == 80

  def test_a_new_limit_matching_the_dash_while_asking_closes_the_prompt(self):
    self.go_pre_active(cluster_mph=50, limit_mph=40)
    for _ in range(int(cruise_arbiter.LIMIT_SETTLE / DT_CTRL) + 1):
      self.frame(50, 50)
    assert self.arb.state == SpeedLimitAssistState.active

  def test_limit_reaching_the_setpoint_below_the_threshold_announces(self):
    """Below the confirm threshold a limit equal to the setpoint skips the prompt, but a
    car capped under it still speeds up."""
    # the driver's dial onto the limit, inside the confirm press's dial window (active_at waits past it)
    self.go_pre_active(40, 35)
    self.press(ButtonType.decelCruise, 40, 35)
    self.frame(40, 35)
    assert self.announces(40, 40)
    assert self.arb.state == SpeedLimitAssistState.active

  # only the last limit left (a parking lot, a source dropout): it may ask to slow down, never to speed up

  def engage(self, seconds, cluster_mph, limit_mph, current):
    for _ in range(int(seconds / DT_CTRL)):
      self.frame(cluster_mph, limit_mph, current=current)

  def test_a_last_only_limit_never_asks_to_speed_up(self):
    """Route 00000025 246 s: engaged in a parking lot with no limit anywhere, "Press + for 41" from the road before."""
    self.engage(1., 29, 41, current=False)
    assert self.arb.state == SpeedLimitAssistState.inactive
    assert self.arb.v_cap == cruise_arbiter.V_CRUISE_UNSET

  def test_the_held_back_raise_asks_once_a_source_has_the_limit(self):
    self.engage(1., 29, 41, current=False)
    self.frame(29, 41)
    assert self.arb.state == SpeedLimitAssistState.preActive

  def test_a_short_rise_left_as_the_last_limit_does_not_raise_a_session(self):
    """Confirmed 35; a 45 shorter than LIMIT_SETTLE is all the resolver keeps after it: the session holds 35 until a
    source has the 45, then asks."""
    self.go_pre_active(45, 35)
    self.press(ButtonType.decelCruise, 45, 35)
    assert self.arb.state == SpeedLimitAssistState.active
    for _ in range(DRIVER_DIAL_FRAMES):  # past the confirm press's dial window: a prompt never opens under it
      self.frame(35, 45, current=False)
    assert self.arb.state == SpeedLimitAssistState.active and round(self.arb.v_cap / self.MPH) == 35
    self.frame(35, 45)
    assert self.arb.state == SpeedLimitAssistState.preActive

  def test_a_dismissal_cancels_the_held_back_raise(self):
    """Held back at engage, the driver dials onto the 41 and then dismisses: a source showing the 41 again asks nothing."""
    def tap(button, cluster):
      for pressed in (True, False):
        self.frame(cluster, 41, current=False, events=[car_struct.CarState.ButtonEvent(type=button, pressed=pressed)])
    self.engage(1., 29, 41, current=False)
    tap(ButtonType.accelCruise, 29)
    self.frame(41, 41, current=False)
    assert self.arb.state == SpeedLimitAssistState.active
    tap(ButtonType.decelCruise, 41)
    assert self.arb.state == SpeedLimitAssistState.inactive
    for _ in range(50):
      self.frame(40, 41)
    assert self.arb.state == SpeedLimitAssistState.inactive

  def test_a_last_only_limit_still_asks_to_slow_down(self):
    self.engage(1., 45, 30, current=False)
    assert self.arb.state == SpeedLimitAssistState.preActive

  # a new limit counts only once the resolver has held it for LIMIT_SETTLE

  def test_a_limit_flicker_inside_a_confirmed_session_asks_nothing(self, monkeypatch):
    """Route 00000167 t=120: confirmed at 25, the map came back on the road just left (30 for 1.0 s), then 25 again."""
    self.active_at(33, 25)
    monkeypatch.setattr(cruise_arbiter, "LIMIT_SETTLE", 2.)
    before = self.arb.announce_counter
    for limit, seconds in ((30, 1.0), (25, 3.0)):
      for _ in range(int(seconds / DT_CTRL)):
        self.frame(33, limit)
        assert self.arb.state == SpeedLimitAssistState.active
        assert round(self.arb.v_cap / self.MPH) == 25
    assert self.arb.announce_counter == before

  def test_a_held_limit_change_asks_after_the_settle_period(self, monkeypatch):
    self.active_at(70, 65)
    monkeypatch.setattr(cruise_arbiter, "LIMIT_SETTLE", 2.)
    for _ in range(int(2. / DT_CTRL) - 1):
      self.frame(70, 55)
    assert self.arb.state == SpeedLimitAssistState.active and round(self.arb.v_cap / self.MPH) == 65
    self.frame(70, 55)
    assert self.arb.state == SpeedLimitAssistState.preActive and round(self.arb.v_cap / self.MPH) == 65

  # a prompt nobody answered asks again while the set speed and the car are still over the limit's target

  def run(self, seconds, cluster_mph, limit_mph, v_mph, gas=False, steer_deg=0.):
    for _ in range(int(seconds / DT_CTRL)):
      self.frame(cluster_mph, limit_mph, v_mph=v_mph, gas=gas, steer_deg=steer_deg)

  # route 00000084: 29 asked twice unanswered on a 25 street, then a left turn onto another 25 street at set 35; the
  # re-ask waited for 24 mph (~403 s) while the driver tapped - from 396 s, 1 s after the wheel was straight
  def test_a_turn_onto_a_street_asks_without_waiting_for_speed(self):
    self.ignored_prompt(cluster_mph=35, limit_mph=25, v_mph=25.)
    self.run(REPROMPT_COOLDOWN, 35, 25, 3.)
    self.run(2., 35, 25, 5., steer_deg=390.)  # the turn
    self.run(cruise_arbiter.TURN_MAP_SETTLE + REPROMPT_HOLD + 0.1, 35, 25, 15.)  # straight again, pulling away at 15 mph
    assert self.arb.state == SpeedLimitAssistState.preActive

  def test_a_turn_onto_a_street_with_another_limit_asks_for_the_new_one(self):
    # route 00000054 167.3 s: the turn re-ask came 0.3 s before the new street's limit settled and asked the old target
    self.ignored_prompt(cluster_mph=35, limit_mph=25, v_mph=25.)
    self.run(REPROMPT_COOLDOWN, 35, 25, 3.)
    self.run(2., 35, 25, 5., steer_deg=390.)
    self.run(0.8, 35, 25, 15.)  # straight; the map still has the old street
    asked = []
    for _ in range(int(5. / DT_CTRL)):
      self.frame(35, 45, v_mph=15.)
      if self.arb.state == SpeedLimitAssistState.preActive:
        asked.append(self.arb._target_conv())
    assert asked and set(asked) == {45}

  def test_no_turn_still_waits_for_speed(self):
    self.ignored_prompt(cluster_mph=35, limit_mph=25, v_mph=25.)
    self.run(REPROMPT_COOLDOWN + 2 * REPROMPT_HOLD, 35, 25, 15.)
    assert self.arb.state == SpeedLimitAssistState.inactive

  @pytest.mark.parametrize("v_mph, steer_deg", [
    (60., 27.),  # a freeway interchange curve (routes 45-60 renames: <= 27 deg at >= 41 mph)
    (30., 90.),  # a wide sweep above the turn speed
  ])
  def test_not_a_turn(self, v_mph, steer_deg):
    self.ignored_prompt(cluster_mph=63, limit_mph=30, v_mph=30.)
    self.run(REPROMPT_COOLDOWN, 63, 30, 3.)
    self.run(REPROMPT_HOLD - 0.5, 63, 30, v_mph, steer_deg=steer_deg)  # shorter than the plain near re-ask's hold
    self.run(2 * REPROMPT_HOLD, 63, 30, 10.)
    assert self.arb.state == SpeedLimitAssistState.inactive

  def test_the_turn_window_ends(self):
    self.ignored_prompt(cluster_mph=35, limit_mph=25, v_mph=25.)
    self.run(2., 35, 25, 5., steer_deg=390.)  # turned during the cooldown
    self.run(REPROMPT_COOLDOWN + 2 * REPROMPT_HOLD, 35, 25, 15.)  # the window is long over once the cooldown ends
    assert self.arb.state == SpeedLimitAssistState.inactive

  def test_a_turn_does_not_skip_the_cooldown(self):
    self.ignored_prompt(cluster_mph=35, limit_mph=25, v_mph=25.)
    self.run(2., 35, 25, 5., steer_deg=390.)
    self.run(REPROMPT_HOLD + 0.1, 35, 25, 15.)
    assert self.arb.state == SpeedLimitAssistState.inactive

  def run_until_closed(self, cluster_mph, limit_mph, v_mph):
    for _ in range(int(ARBITER_PROMPT_PERIOD / 0.1) + 2):
      if self.arb.state != SpeedLimitAssistState.preActive:
        break
      self.run(0.1, cluster_mph, limit_mph, v_mph)
    assert self.arb.state == SpeedLimitAssistState.inactive

  def ignored_prompt(self, cluster_mph=63, limit_mph=30, v_mph=30.):
    self.go_pre_active(cluster_mph, limit_mph, read=False)  # the timeout runs from the prompt's opening
    self.run(ARBITER_PROMPT_PERIOD + 0.1, cluster_mph, limit_mph, v_mph)
    assert self.arb.state == SpeedLimitAssistState.inactive

  def test_an_unanswered_prompt_asks_again(self):
    self.ignored_prompt()
    self.run(REPROMPT_COOLDOWN - 1., 63, 30, 40.)
    assert self.arb.state == SpeedLimitAssistState.inactive  # not yet: the cooldown
    self.run(1. + REPROMPT_HOLD + 0.1, 63, 30, 40.)
    assert self.arb.state == SpeedLimitAssistState.preActive

  def test_the_second_prompt_resolves_like_the_first(self):
    self.ignored_prompt()
    self.run(REPROMPT_COOLDOWN + REPROMPT_HOLD + 0.1, 63, 30, 40.)
    assert self.arb.state == SpeedLimitAssistState.preActive
    self.press(ButtonType.decelCruise, 63, 30)
    assert self.arb.state == SpeedLimitAssistState.active

  def test_a_press_does_not_end_the_reasks(self):
    # route 1e t=331 (2026-11-28): a + 5 s after a "- for 60" timed out left the 50 zone unasked
    self.ignored_prompt()
    self.run(LATE_ANSWER_PERIOD, 63, 30, 40.)  # past the window in which a - would still confirm
    self.press(ButtonType.decelCruise, 63, 30)  # the driver steps the set speed down by hand
    self.run(REPROMPT_COOLDOWN + REPROMPT_HOLD + 0.1, 62, 30, 40.)
    assert self.arb.state == SpeedLimitAssistState.preActive

  def test_a_press_restarts_the_wait_for_a_reask(self):
    # replay 2026-11-28 route 76 t=249: a re-ask mid-dial onto the target turned the dial's activation into a decline
    self.ignored_prompt()
    self.run(REPROMPT_COOLDOWN - 3., 63, 30, 40.)
    self.press(ButtonType.decelCruise, 63, 30)  # the driver starts dialing down
    self.run(REPROMPT_COOLDOWN - 1., 50, 30, 40.)
    assert self.arb.state == SpeedLimitAssistState.inactive  # not while setting the speed
    self.run(1. + REPROMPT_HOLD + 0.1, 50, 30, 40.)
    assert self.arb.state == SpeedLimitAssistState.preActive

  def test_a_press_does_not_shorten_the_long_wait(self):
    self.go_pre_active(cluster_mph=40, limit_mph=50)
    self.press(ButtonType.decelCruise, 40, 50)  # a decline: the long wait
    self.run(REPROMPT_COOLDOWN_LONG - REPROMPT_COOLDOWN - 2., 39, 50, 39.)
    self.press(ButtonType.decelCruise, 39, 50)
    for _ in range(int((REPROMPT_COOLDOWN + 1.) / DT_CTRL)):
      self.frame(38, 50, v_mph=38.)
      assert self.arb.state == SpeedLimitAssistState.inactive
    self.run(1. + REPROMPT_HOLD, 38, 50, 38.)
    assert self.arb.state == SpeedLimitAssistState.preActive

  def test_the_second_reask_waits_longer(self):
    # replay 2026-11-30 route 1c t=2899/2912: an 8 s wait after each asked three times in ~26 s
    self.ignored_prompt()
    self.run(REPROMPT_COOLDOWN + REPROMPT_HOLD + 0.1, 63, 30, 40.)
    assert self.arb.state == SpeedLimitAssistState.preActive  # the first re-ask, 8 s on
    self.run_until_closed(63, 30, 40.)
    for _ in range(int((REPROMPT_COOLDOWN_LONG - 0.5) / DT_CTRL)):
      self.frame(63, 30, v_mph=40.)
      assert self.arb.state == SpeedLimitAssistState.inactive
    self.run(1., 63, 30, 40.)
    assert self.arb.state == SpeedLimitAssistState.preActive

  def test_a_press_into_the_margin_ends_the_reasks(self):
    self.ignored_prompt()
    self.run(LATE_ANSWER_PERIOD, 63, 30, 30.)
    self.press(ButtonType.decelCruise, 63, 30)
    self.run(REPROMPT_COOLDOWN + 2 * REPROMPT_HOLD, 32, 30, 30.)  # dialed to within the margin of the target
    assert self.arb.state == SpeedLimitAssistState.inactive

  def _active_at(self, cluster_mph, limit_mph):
    self.go_pre_active(cluster_mph, limit_mph)
    button = ButtonType.decelCruise if cluster_mph > limit_mph else ButtonType.accelCruise
    self.press(button, cluster_mph, limit_mph)
    assert self.arb.state == SpeedLimitAssistState.active
    self.run(CONFIRM_FOLLOW_PERIOD + 0.1, limit_mph, limit_mph, float(limit_mph))

  def test_a_dismiss_asks_again_while_off_the_limit(self):
    # routes 20 t=447/554/641 (2026-11-28): a + ended the session for the rest of the zone
    self._active_at(63, 30)
    self.press(ButtonType.accelCruise, 30, 30)
    assert self.arb.state == SpeedLimitAssistState.inactive
    self.run(REPROMPT_COOLDOWN_LONG - 1., 35, 30, 35.)
    assert self.arb.state == SpeedLimitAssistState.inactive  # not before the cooldown
    self.run(1. + REPROMPT_HOLD + 0.1, 35, 30, 35.)
    assert self.arb.state == SpeedLimitAssistState.preActive

  def test_a_dismiss_near_the_target_does_not_ask_again(self):
    self._active_at(63, 30)
    self.press(ButtonType.accelCruise, 30, 30)
    self.run(REPROMPT_COOLDOWN + 2 * REPROMPT_HOLD, 31, 30, 30.)
    assert self.arb.state == SpeedLimitAssistState.inactive

  def test_a_dismiss_asks_at_most_twice(self):
    self._active_at(63, 30)
    self.press(ButtonType.accelCruise, 30, 30)
    for _ in range(REPROMPT_MAX):
      self.run(REPROMPT_COOLDOWN_LONG + REPROMPT_HOLD + 0.1, 40, 30, 35.)
      assert self.arb.state == SpeedLimitAssistState.preActive
      self.run_until_closed(40, 30, 35.)
    self.run(2 * REPROMPT_COOLDOWN_LONG, 40, 30, 35.)
    assert self.arb.state == SpeedLimitAssistState.inactive

  def test_declining_the_reasks_ends_them(self):
    # review 2026-11-28: each decline re-armed two more, asking every cooldown for the rest of the zone
    self.go_pre_active(cluster_mph=40, limit_mph=50)
    self.press(ButtonType.decelCruise, 40, 50)
    asks = 0
    for _ in range(6):
      self.run(REPROMPT_COOLDOWN_LONG + REPROMPT_HOLD + 0.1, 39, 50, 39.)
      if self.arb.state == SpeedLimitAssistState.preActive:
        asks += 1
        self.press(ButtonType.decelCruise, 39, 50)
    assert asks == REPROMPT_MAX

  def test_confirm_dismiss_cycles_ask_at_most_twice(self):
    self._active_at(63, 30)
    asks = 0
    for _ in range(6):
      self.press(ButtonType.accelCruise, 30, 30)  # dismiss
      self.run(REPROMPT_COOLDOWN + REPROMPT_HOLD + 0.1, 40, 30, 35.)
      if self.arb.state == SpeedLimitAssistState.preActive:
        asks += 1
        self.press(ButtonType.decelCruise, 40, 30)  # confirm
        self.run(CONFIRM_FOLLOW_PERIOD + 0.1, 30, 30, 30.)
    assert asks == REPROMPT_MAX

  def test_a_decline_asks_again(self):
    self.go_pre_active(cluster_mph=40, limit_mph=50)
    self.press(ButtonType.decelCruise, 40, 50)  # the other way: a no
    assert self.arb.state == SpeedLimitAssistState.inactive
    self.run(REPROMPT_COOLDOWN_LONG + REPROMPT_HOLD + 0.1, 39, 50, 39.)
    assert self.arb.state == SpeedLimitAssistState.preActive

  def test_asks_at_most_twice_then_waits_for_the_next_limit(self):
    self.ignored_prompt()
    for wait in (REPROMPT_COOLDOWN, REPROMPT_COOLDOWN_LONG)[:REPROMPT_MAX]:
      self.run(wait + REPROMPT_HOLD + 0.1, 63, 30, 40.)
      assert self.arb.state == SpeedLimitAssistState.preActive
      self.run_until_closed(63, 30, 40.)
    self.run(2 * REPROMPT_COOLDOWN_LONG, 63, 30, 40.)
    assert self.arb.state == SpeedLimitAssistState.inactive
    self.frame(63, 35, v_mph=40.)  # a new limit prompts and re-arms
    assert self.arb.state == SpeedLimitAssistState.preActive

  @pytest.mark.parametrize("cluster_mph, v_mph, gas", [
    (33, 30., False),   # the set speed is within the margin of the 30 mph target
    (63, 10., False),   # the car is far below the limit: the set speed is not yet a problem
    (63, 30., True),    # the driver is on the throttle
    (63, 0., False),    # stopped
    (63, 33., False),   # a lead car (or a curve) holds the car within the margin of the target: not the set speed's doing
    (63, 26., False),   # held under the target
  ])
  def test_no_reprompt_when_there_is_nothing_to_ask(self, cluster_mph, v_mph, gas):
    self.ignored_prompt(cluster_mph=max(cluster_mph, 63))
    for _ in range(int((REPROMPT_COOLDOWN + 2 * REPROMPT_HOLD) / DT_CTRL)):  # a re-ask may open and close inside the run
      self.frame(cluster_mph, 30, v_mph=v_mph, gas=gas)
      assert self.arb.state == SpeedLimitAssistState.inactive

  def test_a_short_overshoot_does_not_ask(self):
    self.ignored_prompt()
    self.run(REPROMPT_COOLDOWN, 63, 30, 10.)  # well under the limit through the cooldown
    for _ in range(3):  # then over for less than the hold, dropping back below the near band each time
      self.run(REPROMPT_HOLD - 0.5, 63, 30, 30.)
      self.run(0.1, 63, 30, 10.)
    assert self.arb.state == SpeedLimitAssistState.inactive

  # the same for a set speed under the limit: route 00000009 + for 35 from a set speed of 19 went unanswered

  def test_an_unanswered_plus_prompt_asks_again(self):
    self.v_cruise_kph = 25 * CV.MPH_TO_KPH
    self.ignored_prompt(cluster_mph=25, limit_mph=35, v_mph=25.)
    self.run(REPROMPT_COOLDOWN + REPROMPT_HOLD + 0.1, 25, 35, 25.)
    assert self.arb.state == SpeedLimitAssistState.preActive
    self.press(ButtonType.accelCruise, 25, 35)
    assert self.arb.state == SpeedLimitAssistState.active
    assert round(self.v_cruise_kph * CV.KPH_TO_MPH) == 35

  @pytest.mark.parametrize("cluster_mph, v_mph, gas", [
    (33, 33., False),   # the set speed is within the margin of the 35 mph target
    (25, 15., False),   # still pulling away: the set speed is not yet what holds the car
    (25, 25., True),    # the driver is on the throttle
    (25, 0., False),    # stopped
  ])
  def test_no_plus_reprompt_when_there_is_nothing_to_ask(self, cluster_mph, v_mph, gas):
    self.ignored_prompt(cluster_mph=cluster_mph, limit_mph=35, v_mph=v_mph)
    self.run(REPROMPT_COOLDOWN + 2 * REPROMPT_HOLD, cluster_mph, 35, v_mph, gas=gas)
    assert self.arb.state == SpeedLimitAssistState.inactive

  # a press in the prompt's direction just after it closed unanswered still answers it, either way

  @pytest.mark.parametrize("cluster_mph, limit_mph, button", [
    (19, 35, ButtonType.accelCruise),   # route 00000009: + 0.53 s after the window
    (63, 30, ButtonType.decelCruise),
  ], ids=["plus", "minus"])
  def test_a_late_answer_confirms(self, cluster_mph, limit_mph, button):
    self.v_cruise_kph = cluster_mph * CV.MPH_TO_KPH
    self.ignored_prompt(cluster_mph, limit_mph, v_mph=18.)
    self.press(button, cluster_mph, limit_mph)
    assert self.arb.state == SpeedLimitAssistState.active
    assert self.arb.press_owned(button) or not self.arb._press  # the confirm press itself does not step the setpoint
    assert abs(self.arb.v_cap - limit_mph * self.MPH) < 0.1
    expected = limit_mph  # + raises the baseline to the limit, - lowers it
    assert round(self.v_cruise_kph * CV.KPH_TO_MPH) == expected

  @pytest.mark.parametrize("cluster_mph, limit_mph, button", [
    (19, 35, ButtonType.decelCruise),
    (63, 30, ButtonType.accelCruise),
  ], ids=["minus_on_plus_prompt", "plus_on_minus_prompt"])
  def test_a_late_press_the_other_way_is_a_plain_press(self, cluster_mph, limit_mph, button):
    self.ignored_prompt(cluster_mph, limit_mph, v_mph=18.)
    self.press(button, cluster_mph, limit_mph)
    assert self.arb.state == SpeedLimitAssistState.inactive
    assert not self.arb.press_owned(button)

  def test_a_press_after_the_late_window_is_a_plain_press(self):
    self.ignored_prompt(cluster_mph=19, limit_mph=35, v_mph=18.)
    self.run(LATE_ANSWER_PERIOD, 19, 35, 18.)
    self.press(ButtonType.accelCruise, 19, 35)
    assert self.arb.state == SpeedLimitAssistState.inactive
    assert not self.arb.press_owned(ButtonType.accelCruise)

  def test_a_late_answer_needs_the_same_limit(self):
    self.ignored_prompt(cluster_mph=19, limit_mph=35, v_mph=18.)
    self.frame(19, 40, v_mph=18.)  # a new limit opens its own prompt
    assert self.arb.state == SpeedLimitAssistState.preActive
    assert self.arb._late_answer_timer == 0

  def test_a_late_press_held_into_a_new_limit_does_not_confirm_it(self):
    self.ignored_prompt(cluster_mph=19, limit_mph=35, v_mph=18.)
    self.frame(19, 35, events=[car_struct.CarState.ButtonEvent(type=ButtonType.accelCruise, pressed=True)], v_mph=18.)
    self.frame(19, 45, v_mph=18.)  # a new limit waits while + is still held: no prompt under a dialing driver
    assert self.arb.state != SpeedLimitAssistState.preActive
    self.frame(19, 45, events=[car_struct.CarState.ButtonEvent(type=ButtonType.accelCruise, pressed=False)], v_mph=18.)
    assert not self.arb.press_owned(ButtonType.accelCruise)
    self.settle_dial(19, 45)
    assert self.arb.state == SpeedLimitAssistState.preActive  # asked once the dial settles, the press confirmed nothing

  def test_a_press_held_across_the_timeout_answers_the_prompt(self):
    self.v_cruise_kph = 19 * CV.MPH_TO_KPH
    self.go_pre_active(19, 35)
    self.run(ARBITER_PROMPT_PERIOD - 0.1, 19, 35, 18.)
    self.frame(19, 35, events=[car_struct.CarState.ButtonEvent(type=ButtonType.accelCruise, pressed=True)], v_mph=18.)
    self.run(0.2, 19, 35, 18.)  # the window closes under the held press
    self.frame(19, 35, events=[car_struct.CarState.ButtonEvent(type=ButtonType.accelCruise, pressed=False)], v_mph=18.)
    assert self.arb.state == SpeedLimitAssistState.active
    assert self.arb.press_owned(ButtonType.accelCruise)
    assert round(self.v_cruise_kph * CV.KPH_TO_MPH) == 35

  def test_a_press_the_other_way_held_across_the_timeout_is_a_plain_press(self):
    # review 2026-11-30: a - tapped 0.3 s before a "+ for 50" timed out confirmed 50 and swallowed the -1
    self.go_pre_active(19, 35)
    self.run(ARBITER_PROMPT_PERIOD - 0.1, 19, 35, 18.)
    self.frame(19, 35, events=[car_struct.CarState.ButtonEvent(type=ButtonType.decelCruise, pressed=True)], v_mph=18.)
    self.run(0.2, 19, 35, 18.)  # the window closes under the held press
    self.frame(19, 35, events=[car_struct.CarState.ButtonEvent(type=ButtonType.decelCruise, pressed=False)], v_mph=18.)
    assert self.arb.state == SpeedLimitAssistState.inactive
    assert self.arb.last_intent != cruise_arbiter.CruiseIntent.confirm
    assert not self.arb.press_owned(ButtonType.decelCruise)

  @pytest.mark.parametrize("button", [ButtonType.accelCruise, ButtonType.decelCruise], ids=["plus_declining", "minus_confirming"])
  def test_a_press_held_into_a_new_limit_answers_neither_prompt(self, button):
    # review 2026-11-30: "- for 30" at set 40, a + held while a 50 landed confirmed 50 (40 -> 50 unasked); a - held
    # the same way declined, and the 50 never got its own prompt
    self.v_cruise_kph = 40 * CV.MPH_TO_KPH
    self.go_pre_active(40, 30)
    self.frame(40, 30, events=[car_struct.CarState.ButtonEvent(type=button, pressed=True)], v_mph=40.)
    for _ in range(10):
      self.frame(40, 50, v_mph=40.)  # a new limit lands while the button is held
    self.frame(40, 50, events=[car_struct.CarState.ButtonEvent(type=button, pressed=False)], v_mph=40.)
    assert self.arb.state == SpeedLimitAssistState.preActive  # the 50 asks for itself
    assert not self.arb.press_owned(button)  # the driver's own step
    assert round(self.v_cruise_kph * CV.KPH_TO_MPH) != 50

  @pytest.mark.parametrize("hold_frames", [5, cruise_arbiter.LONG_PRESS_FRAMES - 1], ids=["released", "long_press_tick"])
  def test_a_press_resolving_as_a_new_limit_lands_answers_neither_prompt(self, hold_frames):
    # review 2026-11-30: the release (or the long-press tick) in the very frame a 50 replaced "- for 30" confirmed 50
    self.v_cruise_kph = 40 * CV.MPH_TO_KPH
    self.go_pre_active(40, 30)
    self.frame(40, 30, events=[car_struct.CarState.ButtonEvent(type=ButtonType.accelCruise, pressed=True)], v_mph=40.)
    for _ in range(hold_frames - 1):
      self.frame(40, 30, v_mph=40.)
    release = hold_frames < cruise_arbiter.LONG_PRESS_FRAMES - 1
    self.frame(40, 50, events=[car_struct.CarState.ButtonEvent(type=ButtonType.accelCruise, pressed=False)] if release else None, v_mph=40.)
    assert self.arb.state == SpeedLimitAssistState.preActive  # the 50 asks for itself
    assert not self.arb.press_owned(ButtonType.accelCruise)
    assert round(self.v_cruise_kph * CV.KPH_TO_MPH) != 50

  def test_no_reprompt_without_a_dash_speed(self):
    self.ignored_prompt(cluster_mph=19, limit_mph=35, v_mph=18.)
    self.run(REPROMPT_COOLDOWN + 2 * REPROMPT_HOLD, 0, 35, 3.)
    assert self.arb.state == SpeedLimitAssistState.inactive

  # after a confirm the dash walks to the target; a further press the same way does not end the session

  @pytest.mark.parametrize("cluster_mph, limit_mph, button", [
    (19, 35, ButtonType.accelCruise),
    (63, 30, ButtonType.decelCruise),
  ], ids=["plus", "minus"])
  def test_a_follow_up_press_toward_the_target_keeps_the_session(self, cluster_mph, limit_mph, button):
    self.go_pre_active(cluster_mph, limit_mph)
    self.press(button, cluster_mph, limit_mph)
    assert self.arb.state == SpeedLimitAssistState.active
    step = 1 if button == ButtonType.accelCruise else -1
    self.run(2., cluster_mph + step, limit_mph, 18.)
    self.press(button, cluster_mph + step, limit_mph)
    assert self.arb.state == SpeedLimitAssistState.active
    assert self.arb.press_owned(button) or not self.arb._press

  def test_a_follow_up_press_the_other_way_dismisses(self):
    self.go_pre_active(19, 35)
    self.press(ButtonType.accelCruise, 19, 35)
    self.press(ButtonType.decelCruise, 20, 35)
    assert self.arb.state == SpeedLimitAssistState.inactive

  def test_a_press_past_the_target_or_after_the_window_dismisses(self):
    self.go_pre_active(19, 35)
    self.press(ButtonType.accelCruise, 19, 35)
    self.press(ButtonType.accelCruise, 35, 35)  # the dash is at the target: + now asks for more
    assert self.arb.state == SpeedLimitAssistState.inactive
    self.frame(35, 40)
    self.settle_dial(35, 40)  # the prompt waits out the last press's dial window
    self.read_prompt(35, 40)
    self.press(ButtonType.accelCruise, 35, 40)
    assert self.arb.state == SpeedLimitAssistState.active
    self.run(CONFIRM_FOLLOW_PERIOD, 36, 40, 30.)
    self.press(ButtonType.accelCruise, 36, 40)
    assert self.arb.state == SpeedLimitAssistState.inactive

  def test_a_source_dropout_behind_an_unchanged_target_asks_nothing(self):
    """Route 00000009 227 s: the map dropped out (25 -> none) while the last limit stayed 25; the raw change re-prompted
    an active session at the same target."""
    self.go_pre_active(40, 45)
    self.press(ButtonType.accelCruise, 40, 45)
    assert self.arb.state == SpeedLimitAssistState.active
    lp = self._lp(45, current=False)
    lp.speedLimit.resolver.speedLimit = 0.  # no live source, the last limit holds
    for _ in range(5):
      self.arb.update_limit(lp)
      self.v_cruise_kph = self.arb.step(car_struct.CarState(), True, self.v_cruise_kph, 41 * CV.MPH_TO_KPH)
    assert self.arb.state == SpeedLimitAssistState.active
