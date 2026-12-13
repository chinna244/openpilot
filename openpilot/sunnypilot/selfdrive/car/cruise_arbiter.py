"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Cruise-button intent and speed-limit session arbitration for non-pcm cars.

The arbiter classifies each press once from the pre-frame session state and publishes
the result for the setpoint, planner, and ICBM paths. Confirmation prompts freeze the
session cap and block synthesized button output. See docs/zoompilot/cruise-arbiter.md.
"""
from dataclasses import dataclass

from openpilot.cereal import custom
from opendbc.car import structs
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import ACTIVE_STATES, V_CRUISE_UNSET
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.helpers import compare_cluster_target, pcm_machine_owns_sla, \
  settle_conv

ButtonType = car.CarState.ButtonEvent.Type
SessionState = custom.LongitudinalPlanSP.SpeedLimit.AssistState
CruiseIntent = custom.CarStateZP.CruiseSession.CruiseIntent

# Timers use 100 Hz control frames.
DISABLED_GUARD_PERIOD = 0.5   # s after engagement before the session may form
PRE_ACTIVE_GUARD_PERIOD = 5.  # s a confirm prompt stays open
# A prompt nobody answered asks again while the set speed still stands off the limit, either way: routes 00000160 (476 s,
# 28 s at 61-63 mph in a 58 mph target) and 00000163 (987 s, set speed 63 in a 35 mph target, 29 minus taps) went quiet
# after the one prompt, and route 00000009 (88 s, + for 35 from a set speed of 19) left the driver 10 plus taps.
# Twice at most per limit. A press does not end the re-asks, it restarts the cooldown (2026-11-28, driver: "it should ask me again"): route 1e t=331
# a + 5 s after a "- for 60" timed out (merging on the gas) left the 50 zone unasked. A + or - that ends a session or
# declines a prompt re-asks the same way: routes 20 t=447/554/641 a + ended the session for the rest of the zone.
# The margin keeps a set speed the driver dialed near the target from being asked again.
# A "-" for this little or less is not asked: the set speed just above the target is the driver's own (a + that declined
# a prompt adds 1). 65 drives (2026-12-12): 7 such "-" prompts, none answered with a -; route 20 t=916 "Press - for 65"
# at set 66. A "+" this small is still asked (3 of 3 accepted).
SMALL_DROP_MAX = 2      # display units
REPROMPT_MARGIN = 3     # display units the set speed must stand above or below the limit's target
REPROMPT_NEAR = 5       # display units: the car must be within this of the lower of set speed and target, or the set
                        # speed is not yet what holds it
# A press in the prompt's direction just after it closed unanswered is still its answer: route 00000009 the driver's
# + came 0.53 s after the 5 s window, counted as a plain +1, and the session stayed off.
LATE_ANSWER_PERIOD = 1.5  # s
# After a confirm the dash takes a few seconds to reach the target; a further press the same way is the driver still
# asking for it, not a dismissal: routes 00000009, 0000014c and 00000153 the driver's next + 1.2-2.4 s after the
# confirm would have ended the session it had just started.
CONFIRM_FOLLOW_PERIOD = 5.  # s
# The set speed must be what holds the car for REPROMPT_HOLD before a re-ask. 2026-11-30, 251 real prompts in 68 drives:
# 25 timed out with the set speed holding the car over the target; a 25 s wait (a guess, cbfe458aeb) re-asked 7, as
# most zones end sooner (route 23 t=160 Howard Ave 25: the zone ended 20 s after the prompt). 8 s wait, with the 3 s
# hold counted during it (a re-ask ~8 s after the prompt closes when the condition holds throughout): 16 of 25.
REPROMPT_HOLD = 3.      # s the condition must hold
REPROMPT_COOLDOWN = 8.  # s after a first prompt closes unanswered, or after a +/- press
# A re-ask that also went unanswered, a decline or a dismiss waits longer: replay 2026-11-30, 8 s after each asked
# three times in ~26 s (route 1c t=2899/2912). Real prompts: the first re-ask was confirmed 17 of 25 times, a second 2 of 6.
REPROMPT_COOLDOWN_LONG = 25.  # s
REPROMPT_MAX = 2
# Right after a turn onto a new street the re-ask does not wait for the car to come up near the speed: route 00000084
# (Howard -> Iowa Ave, both 25, set 35, 29 asked twice unanswered) the wheel was straight at 395 s and the re-ask came
# only at ~403 s (24 mph); the driver tapped - from 396 s. A turn: the wheel past TURN_STEER_DEG below TURN_MAX_SPEED,
# then back under TURN_STRAIGHT_DEG. Routes 40-84: town turns 86-430 deg at <= 16 mph, freeway renames <= 27 deg.
TURN_STEER_DEG = 60.
TURN_STRAIGHT_DEG = 20.
TURN_MAX_SPEED = 25. * CV.MPH_TO_MS
TURN_REPROMPT_WINDOW = 15.  # s after the wheel straightens
# The new street's limit can still be on its way (route 00000054 167.3 s: asked for the old street's 29 0.3 s before
# the map's 35 for South Clement Ave settled): the re-ask waits this long after the turn and for a limit reading held
# LIMIT_SETTLE; a different limit then asks through the new-limit prompt instead.
TURN_MAP_SETTLE = 1.  # s
# A new limit counts only once the resolver has held it this long: in route 00000167 the map came back on the road
# just left (30 for 1.0 s inside a 25 the driver had confirmed) and flicked 30-25-30 for 0.9 s, the camera read 25 for
# 1.8 s in a map gap, and each asked the driver again; in route 00000166 the camera flipped 5-35 in under 0.5 s.
LIMIT_SETTLE = 2.  # s
DRIVER_DIAL_PERIOD = 1.  # s after a wheel press edge in which a cluster match counts as the driver's dial
# A press this soon after a prompt opens was not aimed at it: the driver was still dialing
# (route 0000011c t=1677.3: a + tap 0.25 s after onset confirmed 36 -> 44 mid-dial).
# Fork: 0.3 s, not upstream's 1 s, so a deliberate answer is not swallowed.
CONFIRM_REACTION_TIME = 0.3  # s
CONFIRM_REACTION_FRAMES = int(CONFIRM_REACTION_TIME / DT_CTRL)
DRIVER_DIAL_FRAMES = int(DRIVER_DIAL_PERIOD / DT_CTRL)
PRE_ACTIVE_GUARD_FRAMES = int(PRE_ACTIVE_GUARD_PERIOD / DT_CTRL)
# Resolve a held prompt before cruise.py emits its first long-press repeat tick.
LONG_PRESS_FRAMES = 50 - 1

PLUS_BUTTONS = (ButtonType.accelCruise, ButtonType.resumeCruise)
MINUS_BUTTONS = (ButtonType.decelCruise, ButtonType.setCruise)

# Press classes are assigned at the press edge from the pre-frame state.
_PRESS_NORMAL = 0   # plain increment/decrement press
_PRESS_DISMISS = 1  # started while the session was active: owned, ends the session
_PRESS_PROMPT = 2   # started while a confirm prompt was open: resolves at release/tick


@dataclass
class _Press:
  cls: int
  frames: int = 0
  late: bool = False       # a prompt press made just after the prompt closed unanswered
  resolved: bool = False   # a resolved prompt press remains owned
  released: bool = False   # retain through the release frame for press_owned


class CruiseArbiter:
  def __init__(self, CP, CP_SP):
    # The planner-side machine keeps only the cars whose setpoint nobody but the driver can
    # move; a reachable setpoint (openpilot's own, or the ICBM buttons) is arbitrated here.
    self.CP = CP
    self.applicable = self._applicable_for(icbm_active=not CP_SP.pcmCruiseSpeed)
    # ICBM platforms adopt the ECU setpoint; non-pcm openpilot longitudinal writes it here.
    self.op_owns_setpoint = not CP.pcmCruise

    self.state = SessionState.disabled
    self.state_prev_frame = SessionState.disabled  # snapshot from before this frame's step
    self.v_cap = V_CRUISE_UNSET  # m/s; session target while active, frozen hold while prompting
    self.last_intent = CruiseIntent.none
    self.announce_counter = 0

    # The card params thread refreshes these outside the real-time path.
    self.enabled = False   # SpeedLimitMode == assist
    self.is_metric = False

    # longitudinalPlanSP updates these at the planning rate.
    self._speed_limit = 0.
    self._slf = 0.  # speedLimitFinalLast, m/s
    self._slf_prev = 0.
    self._has_limit = False
    self._current = False  # a source has a limit now, not only the last one held
    self._raise_deferred = False  # a raise prompt waits for a current limit
    self._match_held = False  # a new target met by a dash the servo was walking: the confirmed cap holds, asked once it moves
    self._limit_seen = (0., 0., False, False)  # the resolver's latest (speedLimit, speedLimitFinalLast, valid, current)
    self._limit_seen_frames = 0

    self.long_enabled_prev = False
    self.long_engaged_timer = 0
    self.pre_active_timer = 0
    self._driver_dismissed = False
    self._ignored_prompt = False  # re-asks are due: a prompt closed unanswered, or a press ended a session or declined one
    self._reprompts_left = 0
    self._reprompt_cooldown = 0
    self._reprompt_hold = 0
    self._turning = False
    self._after_turn_timer = 0  # frames left in which a re-ask does not wait for the car to come up near the speed
    self._late_answer_timer = 0  # frames since a prompt closed unanswered in which its direction still confirms
    self._confirm_follow_timer = 0  # frames after a confirm in which a press toward the target is still the confirm
    self._adopted_dir = 0  # +1/-1: the last confirm moved the setpoint onto the limit, so the dash walks that way
    self._cluster_conv = 0
    self._cluster_conv_prev = 0
    self._driver_dial_timer = 0  # frames since a wheel press edge: a cluster match is the driver's
    self._prompt_deferred = False  # a prompt asked for while the driver was dialing

    # Key by raw integers because capnp enums do not hash-match cruise.py's integers.
    self._press: dict[int, _Press] = {}
    self._pressed_now = False  # a wheel press edge this frame
    self._reask_slf = -1.  # the target the re-ask budget was last filled for
    # The cruise helper uses this to close reconciliation before it runs.
    self.adopted_this_frame = False

  def set_icbm_active(self, icbm_active: bool) -> None:
    """card's ICBM latch moved (only while disengaged): on Mazda alpha long the session owner
    moves with it between this arbiter and the plannerd machine."""
    applicable = self._applicable_for(icbm_active)
    if applicable != self.applicable:
      self.applicable = applicable
      self._set_state(SessionState.disabled)
      self.v_cap = V_CRUISE_UNSET
      self._press.clear()
      self._prompt_deferred = False

  def _applicable_for(self, icbm_active: bool) -> bool:
    return not pcm_machine_owns_sla(self.CP, icbm_active)

  def read_params(self, params):
    # read even while the plannerd machine owns the session: ICBM can hand it back here
    self.enabled = params.get("SpeedLimitMode", return_default=True) == Mode.assist
    self.is_metric = params.get_bool("IsMetric")

  def update_limit(self, LP_SP):
    if not self.applicable:
      return
    resolver = LP_SP.speedLimit.resolver
    seen = (float(resolver.speedLimit), float(resolver.speedLimitFinalLast), bool(resolver.speedLimitValid or resolver.speedLimitLastValid),
            bool(resolver.speedLimitValid))
    if seen != self._limit_seen:
      self._limit_seen = seen
      self._limit_seen_frames = 0
    self._limit_seen_frames += 1
    if self._limit_seen_frames >= int(LIMIT_SETTLE / DT_CTRL):
      self._current = seen[3]
      if self._has_limit and seen[2] and not seen[3] and seen[1] > self._slf:
        return  # a higher last limit no source has now (a reading shorter than LIMIT_SETTLE): wait for a source
      self._speed_limit, self._slf, self._has_limit, self._current = seen

  @property
  def _conv(self) -> float:
    return CV.MS_TO_KPH if self.is_metric else CV.MS_TO_MPH

  @property
  def prompting(self) -> bool:
    return self.state == SessionState.preActive

  @property
  def session_active(self) -> bool:
    return self.state in ACTIVE_STATES

  def _target_conv(self) -> int:
    return round(self._slf * self._conv)

  @property
  def target_kph(self) -> float:
    # Convert the display-rounded limit back to the setpoint's kph domain.
    conv = 1. if self.is_metric else CV.KPH_TO_MPH
    return round(self._slf * CV.MS_TO_KPH * conv) / conv

  @property
  def slf_kph(self) -> float:
    return self._slf * CV.MS_TO_KPH

  @property
  def _limit_changed(self) -> bool:
    # the target is what a prompt asks for: a source dropping out behind an unchanged last limit asks nothing
    return self._has_limit and self._slf != self._slf_prev

  def _set_state(self, state, announce=False):
    self.state = state
    if announce:
      self.announce_counter += 1

  def _raise_blocked(self) -> bool:
    """Only the last limit is left and it is above the dash: it may ask to slow down, never to speed up."""
    return not self._current and self._target_conv() > self._cluster_conv

  @property
  def _dialing(self) -> bool:
    return self._driver_dial_timer > 0 or any(not p.released for p in self._press.values())

  def _request_prompt(self):
    # never open a prompt under a driver who is mid-dial: the next tap would answer it. A dash already on the
    # target opens none: _enter_prompt takes the driver's dial onto it at once, while the dial timer still says so
    if self._dialing and self._target_conv() != self._cluster_conv:
      # a press still held answers neither the old question nor this one: it stays the driver's own +/-1, as when a new
      # limit reopens an open prompt (a late + held into a 45 confirmed the 35 it was late for)
      for press in self._press.values():
        if press.cls == _PRESS_PROMPT and not press.resolved:
          press.cls = _PRESS_NORMAL
      self._prompt_deferred = True
      return
    self._prompt_deferred = False
    self._enter_prompt()

  def _enter_prompt(self, rearm: bool = True):
    if self._raise_blocked():
      # only the last limit is left: it may ask to slow down, never to speed up. Route 00000025 246 s: engaged in a
      # parking lot with no limit anywhere, "Press + for 41" from the road before.
      self._raise_deferred = True
      if self.state not in ACTIVE_STATES:
        self._set_state(SessionState.inactive)
      return
    self._raise_deferred = False
    if rearm:
      self._reprompts_left = REPROMPT_MAX
      self._reask_slf = self._slf
      self._ignored_prompt = False
    # after the re-ask bookkeeping is reset for this limit (plan review 2026-12-12: no stale re-ask later), and
    # only with no session cap held: a session's cap moves to a new target only when asked (review 2026-12-12: confirmed
    # 40, dash still 52, the limit back to 50 would have lifted the cap unasked)
    if (self.state not in ACTIVE_STATES and self.v_cap >= V_CRUISE_UNSET and
        0 < self._cluster_conv - self._target_conv() <= SMALL_DROP_MAX):
      self._set_state(SessionState.inactive)
      return
    if self._target_conv() == self._cluster_conv:
      held_conv = round(self.v_cap * self._conv) if self.v_cap < V_CRUISE_UNSET else None
      if held_conv is None or held_conv == self._target_conv() or self._driver_dial_timer > 0:
        self._activate(from_prompt=False)  # the dash the driver set already shows the limit: nothing to confirm
        return
      # a session holds another cap and the servo (a confirm's walk, a curve) has the dash on the new target: not the
      # driver's choice. The confirmed cap stays; the new target is asked once the dash moves off it (review 2026-11-27)
      self._match_held = True
      self._set_state(SessionState.active)
      return
    # Preserve an active session's cap while prompting. From idle, leave the cap unset to
    # avoid round-trip error that would incorrectly classify cruise as a limiter.
    was_session = self.state in ACTIVE_STATES or self.v_cap < V_CRUISE_UNSET
    hold = self.v_cap if was_session else V_CRUISE_UNSET
    self._set_state(SessionState.preActive)
    self.v_cap = float(hold)
    self.pre_active_timer = PRE_ACTIVE_GUARD_FRAMES

  @property
  def _speed_moves(self) -> bool:
    # the current target against the cap published last frame
    return settle_conv(self._slf, self._cluster_conv, self.is_metric) != settle_conv(self.v_cap, self._cluster_conv, self.is_metric)

  def _arm_reask(self) -> None:
    """REPROMPT_MAX: ask again later, while the set speed stands off the limit's target. Twice per limit however the
    re-asks are armed (a decline of a re-ask, a confirm then a dismiss): not every cooldown for the rest of the zone."""
    self._ignored_prompt = True
    if self._reask_slf != self._slf:
      self._reask_slf = self._slf
      self._reprompts_left = REPROMPT_MAX
    self._reprompt_cooldown = int(REPROMPT_COOLDOWN_LONG / DT_CTRL)
    self._reprompt_hold = 0

  def _activate(self, from_prompt: bool):
    self._ignored_prompt = False
    self._raise_deferred = False
    self._match_held = False
    # Announce confirmations and sessions that move the speed, not an existing match.
    self._set_state(SessionState.active, announce=from_prompt or self._speed_moves)
    # only the ICBM servo walks the dash to the target; an openpilot-owned setpoint has nothing in transit
    self._confirm_follow_timer = int(CONFIRM_FOLLOW_PERIOD / DT_CTRL) if from_prompt and not self.op_owns_setpoint else 0

  def _classify_presses(self, CS, v_cruise_kph: float) -> float:
    """Consume button edges; decide intents from the pre-frame session snapshot.

    Returns v_cruise_kph, possibly raised by an upward confirm adoption. Unclipped: the cruise
    helper applies its floor to whatever the arbiter adopts."""
    self.adopted_this_frame = False
    self._pressed_now = False
    if self._press:
      # Release ownership lasts through the release frame.
      self._press = {btn: p for btn, p in self._press.items() if not p.released}

    for b in CS.buttonEvents:
      if b.type not in PLUS_BUTTONS and b.type not in MINUS_BUTTONS:
        continue
      btn = b.type.raw
      self._driver_dial_timer = DRIVER_DIAL_FRAMES
      if b.pressed:
        self._pressed_now = True  # the late-answer window closes at the next press
        # a press restarts the wait for a re-ask: not while the driver is still setting the speed (replay 2026-11-28 routes
        # 74 t=300 / 76 t=415: asked 2 s after a + to 35; route 76 t=249: asked mid-dial onto the target, the next - declined)
        self._reprompt_cooldown = max(self._reprompt_cooldown, int(REPROMPT_COOLDOWN / DT_CTRL))
        self._reprompt_hold = 0

      if b.pressed:
        if self.state_prev_frame in ACTIVE_STATES and self._toward_target(btn, self._confirm_follow_timer, follow=True):
          self._press[btn] = _Press(_PRESS_PROMPT, resolved=True)  # owned: the confirm stands, no step
        elif self.state_prev_frame in ACTIVE_STATES:
          # A press dismisses an active session. Re-anchor openpilot-owned setpoints to the
          # active cap before applying the press; ICBM platforms adopt the ECU's result.
          if self.op_owns_setpoint and self.v_cap < V_CRUISE_UNSET:
            v_cruise_kph = min(v_cruise_kph, self.target_kph)
            self.adopted_this_frame = True
            self._press[btn] = _Press(_PRESS_NORMAL)
          else:
            self._press[btn] = _Press(_PRESS_DISMISS)
          self._set_state(SessionState.inactive)
          self._driver_dismissed = True
          self._raise_deferred = False
          self.last_intent = CruiseIntent.dismiss
          self._arm_reask()
        elif self.state_prev_frame == SessionState.preActive and \
             PRE_ACTIVE_GUARD_FRAMES - self.pre_active_timer < CONFIRM_REACTION_FRAMES:
          self._press[btn] = _Press(_PRESS_NORMAL)  # too soon after the prompt opened to be aimed at it
        elif self.state_prev_frame == SessionState.preActive:
          self._press[btn] = _Press(_PRESS_PROMPT)
        elif self._late_answer(btn):
          self._press[btn] = _Press(_PRESS_PROMPT, late=True)
        else:
          self._press[btn] = _Press(_PRESS_NORMAL)

      else:  # release
        press = self._press.get(btn)
        if press is None:
          continue
        if press.cls == _PRESS_PROMPT and not press.resolved:
          v_cruise_kph = self._resolve_prompt_press(btn, press, v_cruise_kph)
        if press.cls == _PRESS_NORMAL and self.last_intent == CruiseIntent.none:
          self.last_intent = CruiseIntent.increment if btn in PLUS_BUTTONS else CruiseIntent.decrement
        press.released = True

    # Resolve a held prompt before the first repeated setpoint step.
    for btn, press in self._press.items():
      if press.released:
        continue
      press.frames += 1
      if press.cls == _PRESS_PROMPT and not press.resolved and press.frames >= LONG_PRESS_FRAMES:
        v_cruise_kph = self._resolve_prompt_press(btn, press, v_cruise_kph)

    return v_cruise_kph

  def _toward_target(self, button: int, window: int, follow: bool = False) -> bool:
    """Inside the window, with a limit, a press in the direction the dash still has to move to reach the target."""
    if window <= 0 or not self._has_limit or self._cluster_conv <= 0:
      return False
    req_plus, req_minus = compare_cluster_target(self._cluster_conv / self._conv, self._slf, self.is_metric)
    if follow and not (req_plus or req_minus):
      # the confirm already moved the setpoint onto the limit; the dash may still be walking there
      req_plus, req_minus = self._adopted_dir > 0, self._adopted_dir < 0
    return (req_plus and button in PLUS_BUTTONS) or (req_minus and button in MINUS_BUTTONS)

  def _late_answer(self, button: int) -> bool:
    """A press in the closed prompt's direction, inside the late-answer window, with the limit unchanged."""
    return self.state_prev_frame == SessionState.inactive and self._toward_target(button, self._late_answer_timer)

  def _resolve_prompt_press(self, button: int, press: _Press, v_cruise_kph: float) -> float:
    if press.late and self.state != SessionState.inactive:
      # a new prompt (or disengagement) since: this press answered the old one, not that
      press.cls = _PRESS_NORMAL
      return v_cruise_kph
    if press.late:
      # the prompt it answers already closed: confirm in its direction, as the open prompt would
      press.resolved = True
      self.last_intent = CruiseIntent.confirm
      v_cruise_kph = self._adopt_target(button in PLUS_BUTTONS, v_cruise_kph)
      self._activate(from_prompt=True)
      return v_cruise_kph

    if self.state != SessionState.preActive or self._limit_changed:
      # Treat an in-flight press as normal if another event resolved the prompt. A press resolving in the frame a new
      # limit lands answers neither (review 2026-11-30: a + released as a 50 replaced "- for 30" confirmed the 50)
      press.cls = _PRESS_NORMAL
      return v_cruise_kph

    req_plus, req_minus = compare_cluster_target(self._cluster_conv / self._conv, self._slf, self.is_metric)
    is_plus = button in PLUS_BUTTONS

    if (req_plus and is_plus) or (req_minus and not is_plus):
      press.resolved = True
      self.last_intent = CruiseIntent.confirm
      v_cruise_kph = self._adopt_target(is_plus, v_cruise_kph)
      self._activate(from_prompt=True)
    else:
      # A press in the opposite direction declines and resumes normal setpoint handling.
      press.cls = _PRESS_NORMAL
      self.last_intent = CruiseIntent.decline
      self._set_state(SessionState.inactive)
      self._arm_reask()

    return v_cruise_kph

  def _adopt_target(self, is_plus: bool, v_cruise_kph: float) -> float:
    """A confirmation moves the baseline to the limit, + up and - down. A - that only capped left the baseline
    above it, and whatever ended or raised the cap next walked the car back up to it unasked: routes 00000017 15:59
    and 00000019 25:53 confirmed 35 off a 60 mph highway, the map limit dropped out on the ramp, and ICBM pressed +
    toward the old set speed at 27 mph."""
    # an openpilot-owned setpoint re-anchors to the cap when the session ends, so only ICBM adopts a - here
    if (self.target_kph > v_cruise_kph) if is_plus else (not self.op_owns_setpoint and self.target_kph < v_cruise_kph):
      self.adopted_this_frame = True
      self._adopted_dir = 1 if is_plus else -1
      return self.target_kph
    self._adopted_dir = 0
    return v_cruise_kph

  def press_owned(self, button_type: int) -> bool:
    """True when this press must not increment v_cruise (confirm- or dismiss-owned).
    Takes the raw enumerant int (as cruise.py's button paths carry); valid for release
    events and long-press repeat ticks in the same frame."""
    press = self._press.get(button_type)
    if press is None:
      return False
    if press.cls == _PRESS_DISMISS:
      return True
    return press.cls == _PRESS_PROMPT and press.resolved

  def _reprompt_due(self, CS) -> bool:
    """An unanswered prompt, the set speed still more than the margin over or under the limit's target, and the car at
    or near the lower of the two (the one that holds it)."""
    target = self._target_conv()
    off_limit = self._cluster_conv > 0 and abs(self._cluster_conv - target) > REPROMPT_MARGIN
    after_turn = (0 < self._after_turn_timer <= int((TURN_REPROMPT_WINDOW - TURN_MAP_SETTLE) / DT_CTRL)
                  and self._limit_seen_frames >= int(LIMIT_SETTLE / DT_CTRL))
    # a slow-down asks only while the car is over the target: a lead car, a curve or a stop holding it near or under the
    # target is not the set speed's doing (no nagging in traffic with the shorter wait)
    v_conv = round(CS.vEgo * self._conv)
    if target < self._cluster_conv:
      near = v_conv > target + REPROMPT_MARGIN or after_turn
    else:
      near = v_conv > self._cluster_conv - REPROMPT_NEAR or after_turn
    due = (self._ignored_prompt and self._reprompts_left > 0 and self._has_limit and target > 0
           and off_limit and near and not CS.gasPressed and not CS.standstill)
    self._reprompt_hold = self._reprompt_hold + 1 if due else 0
    return self._reprompt_cooldown <= 0 and self._reprompt_hold >= int(REPROMPT_HOLD / DT_CTRL)

  def step(self, CS, long_enabled: bool, v_cruise_kph: float, v_cruise_cluster_kph: float) -> float:
    """Classify presses, advance the session, and publish its cap in a fixed order."""
    if not self.applicable:
      return v_cruise_kph

    self.state_prev_frame = self.state
    conv = CV.KPH_TO_MS * self._conv
    self._cluster_conv_prev = self._cluster_conv
    self._cluster_conv = round(v_cruise_cluster_kph * conv) if v_cruise_cluster_kph not in (V_CRUISE_UNSET, -1) else 0
    self.last_intent = CruiseIntent.none

    v_cruise_kph = self._classify_presses(CS, v_cruise_kph)

    self.long_engaged_timer = max(0, self.long_engaged_timer - 1)
    self.pre_active_timer = max(0, self.pre_active_timer - 1)
    self._driver_dial_timer = max(0, self._driver_dial_timer - 1)
    self._reprompt_cooldown = max(0, self._reprompt_cooldown - 1)
    self._late_answer_timer = max(0, self._late_answer_timer - 1)
    self._confirm_follow_timer = max(0, self._confirm_follow_timer - 1)
    self._after_turn_timer = max(0, self._after_turn_timer - 1)
    steer = abs(CS.steeringAngleDeg)
    if steer >= TURN_STEER_DEG and CS.vEgo < TURN_MAX_SPEED:
      self._turning = True
    elif self._turning and steer < TURN_STRAIGHT_DEG:
      self._turning = False
      self._after_turn_timer = int(TURN_REPROMPT_WINDOW / DT_CTRL)
    if self._pressed_now or self._limit_changed:
      self._late_answer_timer = 0  # answered, or the limit it asked about is gone

    if self.state != SessionState.disabled:
      limit_edge = self._limit_changed or self._prompt_deferred
      if not long_enabled or not self.enabled:
        self._set_state(SessionState.disabled)
        self._raise_deferred = False
        self._driver_dismissed = False
        self._ignored_prompt = False
        self._late_answer_timer = 0
        self._prompt_deferred = False

      elif self.state in ACTIVE_STATES:
        # a target above the speed the session holds asks first, at any speed: route 00000018 14:26 raised a
        # confirmed 58 to 64 unasked
        held_conv = round(self.v_cap * self._conv) if self.v_cap < V_CRUISE_UNSET else self._cluster_conv
        # every change asks, down as well as up: route 00000019 t=1776 an unasked drop cut a confirmed 80 to 63 on I-94
        # from a map mismatch, and t=2206/2262 a 5 s camera 65 dropped 80 to 75 with only a + prompt to get back
        if limit_edge and self._target_conv() != held_conv:
          self._match_held = False
          self._request_prompt()
        elif self._match_held and self._target_conv() != self._cluster_conv:
          self._match_held = False
          if self._target_conv() != held_conv:
            self._request_prompt()
        elif self._prompt_deferred:
          self._prompt_deferred = False  # the limit no longer needs a confirm

      elif self.state == SessionState.preActive:
        # a press resolves the prompt (above); the ICBM servo may walk the dash through the
        # limit for a curve meanwhile, which confirms nothing
        if self._limit_changed:
          # a new limit while asking is a new question: its own full window (the alert re-sounds, assist_mirror), not the
          # old one's remainder. Route 0000001a t=3023 "Press - for 20" became "Press + for 70" with 2.7 s left.
          # A press still held answers neither: it stays the driver's own +/-1 (review 2026-11-30: a + declining
          # "- for 30" held as a 50 landed confirmed 50, a 10 mph raise nobody asked for)
          for p in self._press.values():
            if p.cls == _PRESS_PROMPT and not p.resolved:
              p.cls = _PRESS_NORMAL
          self._enter_prompt()
        elif self.pre_active_timer <= 0 and any(p.cls == _PRESS_PROMPT and not p.released and self._toward_target(b, 1)
                                                for b, p in self._press.items()):
          # a press held across the timeout answers this prompt at its release; one the other way stays the driver's
          # own +/-1 (review 2026-11-30: a - tapped 0.3 s before a "+ for 50" timed out confirmed 50)
          for b, p in self._press.items():
            if p.cls == _PRESS_PROMPT and not p.released and self._toward_target(b, 1):
              p.late = True
          self._set_state(SessionState.inactive)
        elif self.pre_active_timer <= 0:
          if self.op_owns_setpoint and self.v_cap < V_CRUISE_UNSET:
            # an unanswered prompt changes nothing: openpilot's setpoint re-anchors to the cap held, or ending the
            # session would release the car up to the old set speed unasked (review 2026-11-27; ICBM's dash already is it)
            v_cruise_kph = min(v_cruise_kph, self.v_cap * CV.MS_TO_KPH)
            self.adopted_this_frame = True
          self._set_state(SessionState.inactive)
          self._ignored_prompt = True
          first = self._reprompts_left == REPROMPT_MAX  # the first prompt, not a re-ask
          self._reprompt_cooldown = int((REPROMPT_COOLDOWN if first else REPROMPT_COOLDOWN_LONG) / DT_CTRL)
          self._reprompt_hold = 0
          self._late_answer_timer = int(LATE_ANSWER_PERIOD / DT_CTRL)

      elif self.state == SessionState.inactive:
        if limit_edge:
          self._driver_dismissed = False
          self._request_prompt()
        elif self._raise_deferred and self._current and not self._driver_dismissed:
          self._request_prompt()  # a source has the limit again: ask now
        elif not self._driver_dismissed and self._has_limit and self._target_conv() == self._cluster_conv \
             and not self._press and self._driver_dial_timer > 0:
          # The driver dialed onto the limit: wait for release so they can continue through
          # it. A dash the servo walked onto it is not a dial.
          self._activate(from_prompt=False)
        elif self._reprompt_due(CS) and not self._raise_blocked():
          self._reprompts_left -= 1
          self._reprompt_hold = 0
          self._enter_prompt(rearm=False)

    else:
      if long_enabled and self.enabled:
        if not self.long_enabled_prev or self._cluster_conv != self._cluster_conv_prev:
          self.long_engaged_timer = int(DISABLED_GUARD_PERIOD / DT_CTRL)
        elif self.long_engaged_timer <= 0 and not self._dialing:
          if self._has_limit and self._target_conv() == self._cluster_conv:
            self._activate(from_prompt=False)
          elif self._has_limit:
            self._enter_prompt()
          else:
            self._set_state(SessionState.inactive)

    # Prompts retain the previous cap; active sessions publish the current target.
    if self.state in ACTIVE_STATES:
      # a deferred raise, a servo-met target or a prompt waiting out the driver's dial keeps the confirmed cap until asked
      if not ((self._raise_deferred or self._match_held or self._prompt_deferred) and self.v_cap < V_CRUISE_UNSET):
        self.v_cap = float(self._slf) if self._has_limit else V_CRUISE_UNSET
    elif self.state != SessionState.preActive:  # a prompt keeps its frozen hold
      self.v_cap = V_CRUISE_UNSET

    if self.state not in ACTIVE_STATES:
      self._match_held = False
    self._slf_prev = self._slf
    self.long_enabled_prev = long_enabled
    return v_cruise_kph

  def fill_msg(self, cs_sp) -> None:
    if not self.applicable:
      return
    session = cs_sp.zoompilot.cruiseSession
    session.state = self.state
    # the target the arbiter judges a press against: the resolver's live value can move (or flip direction) while the
    # prompt is up (routes 55/6a/76/79/82/86, e.g. 86 t=857 'Press + for 64' then 'Press - for 29'). Published whenever
    # the arbiter has a limit, not only while prompting: the alert (20 Hz events) and the arrow's fade outlive the
    # prompt by a frame or more and must not fall back to the live value then (review 2026-11-26)
    session.offerTarget = float(self._slf) if self._has_limit else 0.
    session.vCap = float(self.v_cap)
    session.lastIntent = self.last_intent
    session.announceCounter = self.announce_counter

  def gate_send_button(self, CC_SP) -> None:
    """Block synthesized up moves at prompt onset before CI.apply: the servo's view of the
    session is a hop stale, and a dash raised past the limit would be adopted on an upward
    confirm. Down moves (a curve) go through; nothing confirms on a dash the servo moved."""
    Send = structs.IntelligentCruiseButtonManagement.SendButtonState
    icbm = CC_SP.intelligentCruiseButtonManagement
    if self.applicable and self.prompting and icbm.sendButton == Send.increase:
      icbm.sendButton = Send.none
