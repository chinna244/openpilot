"""Card stop slowdown (card map phase 3b): before a stop sign the card map knows (customReserved12.cardStopDistance), slow to
V_TARGET by TARGET_M before the card's intersection node and hold it there, so the camera's late sign hit (33-43 m before the
node) still leaves Vision Force Stop room to stop at the line. Only ever lowers the plan; the stop itself stays VFS's / the
model's (the card has the intersection node, not the stop line).

Arms once per sign, only when the car is under ARM_MAX_V when the sign first shows (the card looks 150 m ahead): on faster roads
the card signs the car does not stop at are mostly wrong ones (all-drive study ~/scratch/card3b: 33 mph gate, 1 slowed no-stop
of 233 engaged approaches vs 2 at 35 / 3 ungated). From there to ARM_MODEL_MAX_V it arms once the driving model slows too (its
path ends well short of the speed held): on all 411 drives at 40 mph the model was slowing at the 11 added real stops, not at
the added wrong sign (route 86); routes 8c, 48 and 35 came to one sign at 36-39 mph and got no slowdown. Braking starts as
late as a firm, ordinary stop approach would (A_CURVE, at most A_MAX): from 26 mph about 70 m before the node, so cars behind
see one normal slowdown.
Ends for that sign: node passed, the car stopped near the line (the gate replay: the hold braked pulling away from a stop 25 m
short of the node; a stop farther out is a queue and does not end it), the card no longer confirming it (CARD_MAX_AGE_NS, once
braking LAPSE_NS), gas, brake or openpilot not driving; it eases off at JERK_OFF (no step), and the same sign does not arm again.

CardStopSlow().update(sm, a_plan, enabled, active, gas, brake) -> accel cap or None. The caller applies min(plan, cap).
"""

import math

from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.runtime import MODEL_SLOWING_RATIO, model_horizon

MPH = 0.44704
SERVICE = 'customReserved12'
CARD_MAX_AGE_NS = 1_600_000_000  # as Vision Force Stop's card input (runtime.CARD_MAX_AGE_NS)
ARM_MAX_V = 33 * MPH
ARM_MODEL_MAX_V = 40 * MPH  # up to here only with the driving model slowing as well
V_TARGET = 18 * MPH
TARGET_M = 40.0  # m before the card node: V_TARGET reached here, held to the node
A_CURVE = 1.2  # m/s^2, braking starts where this constant decel just reaches V_TARGET at TARGET_M (the jerk-limited ramp-in
# and the catch-up to A_MAX land within 1 mph of it there)
A_MAX = 1.5  # m/s^2, never harder
JERK_ON = 1.5  # m/s^3, as pre_turn
JERK_OFF = 2.5  # m/s^3, as pre_turn
PULL_T = 1.0  # s, the hold's time constant (as pre_turn)
STOP_V = 0.3  # m/s, stopped: the sign is handled (VFS / the model stopped the car), no hold when pulling away from it
D_MIN = 5.0  # m, distance floor in the decel law
NEAR_LINE_M = TARGET_M + 10.  # m, a stop this close to the node is the stop at the sign (farther: a queue or a light)
LAPSE_NS = 3_000_000_000  # once braking, fixes may lapse this long (1 Hz GPS with one fix missing) before it ends for good
JUMP_M = 15.0  # m, a tracked sign's distance moving more than this from the reckoned one needs a second fix
NEW_FIXES = 2  # fixes that must name a new node (no other sign in between) before it is the tracked sign (review 2026-12-11) ...
NEW_NS = 500_000_000  # ... over at least this long (10 Hz: 5 fixes; a cross-street match lasting a moment never takes over)
FINISHED_KEEP_M = 300.  # m driven: a finished sign stays finished (GPS jumps back to it) for this long, not forever (the way
# back through the same all-way stop is the same node)


class CardStopSlow:
  """One slowdown per sign, one brake per slowdown. A sign is its card node (customReserved12.cardStopLatitude/Longitude), so a
  GPS jump, a lapse or the next sign right past the node never mixes two signs. Once braking it brakes on (the decel still
  needed to reach V_TARGET at TARGET_M, however much slower another source made the car) to the node, and any end (gas, brake,
  disengage, stopped near the line, node passed, the card not confirming it for LAPSE_NS) is for good: the same node does not
  arm again within FINISHED_KEEP_M. Reviews 2026-12-11."""

  def __init__(self):
    self.fix_ns = 0  # the last fix read
    self.seen_ns = 0  # the last fix that confirmed the tracked sign
    self.node: tuple[float, float] | None = None  # the tracked sign
    self.rem: float | None = None  # m to its node, dead-reckoned every frame
    self.armed = False
    self.waiting = False  # first seen between ARM_MAX_V and ARM_MODEL_MAX_V: arms when the model slows
    self.done = False
    self.braking = False  # its slowdown has started
    self.odo = 0.  # m driven
    self.finished: dict[tuple[float, float], float] = {}  # node -> odo when it finished
    # (a new node, fixes naming it, first and last fix ns): no other sign in between, no gap over LAPSE_NS
    self.pending: tuple[tuple[float, float], int, int, int] | None = None
    self.jump: tuple[float, float] | None = None  # (a jumped distance, odo then) waiting for the next fix to agree
    self.out: float | None = None
    self.t_prev: int | None = None

  def _release(self, a_plan: float, dt: float):
    if self.out is not None:
      self.out += JERK_OFF * dt
      if self.out >= a_plan:
        self.out = None

  def _finish(self):
    self.done = True
    if self.node is not None:
      self.finished[self.node] = self.odo

  def update(self, sm, a_plan: float, *, enabled: bool, active: bool, gas: bool, brake: bool) -> float | None:
    now = int(sm.logMonoTime['modelV2'])
    v = max(0., float(sm['carState'].vEgo))
    dt = 0. if self.t_prev is None else min(max((now - self.t_prev) * 1e-9, 0.), 0.2)
    self.t_prev = now
    self.odo += v * dt
    if self.rem is not None:
      self.rem -= v * dt

    # the card's answer for a new fix: a stop sign only when it matched confidently. A fix stamped after this frame is read
    # on the next one
    if sm.logMonoTime.get(SERVICE, 0) > 0:
      m = sm[SERVICE]
      fix = int(m.fixMonoTime)
      if fix != self.fix_ns and fix <= now:
        self.fix_ns = fix
        d = float(m.cardStopDistance)
        node = (round(float(m.cardStopLatitude), 6), round(float(m.cardStopLongitude), 6))
        valid = m.cardMatched and math.isfinite(d) and d >= 0. and node != (0., 0.) and now - fix <= CARD_MAX_AGE_NS
        kept = valid and self.odo - self.finished.get(node, -FINISHED_KEEP_M) < FINISHED_KEEP_M  # finished, not long ago
        d_now = d - v * (now - fix) * 1e-9
        if valid and node == self.node and (kept or not self.done):
          # the tracked sign; a fix that moves it more than JUMP_M from where the car reckons it is counts only when the next
          # fix agrees (one GPS jump into the hold zone must not brake)
          jump_ok = self.jump is not None and abs(d_now - (self.jump[0] - (self.odo - self.jump[1]))) <= JUMP_M
          if self.rem is None or abs(d_now - self.rem) <= JUMP_M or jump_ok:
            self.rem, self.jump = d_now, None
          else:
            self.jump = (d_now, self.odo)
          self.seen_ns = fix  # a jumped fix still shows the sign is there (LAPSE_NS counts from it)
          if not self.done:
            self.pending = None  # the tracked sign itself in between: another node's fixes were strays
        elif valid and not kept:
          # another sign, or this one met again FINISHED_KEEP_M after it finished (the way back): taken over only when
          # NEW_FIXES fixes in a row name it (one stray fix, a GPS jump or a cross-street match, never ends the tracked sign);
          # its own gate at first sight
          same = self.pending is not None and self.pending[0] == node and fix - self.pending[3] <= LAPSE_NS
          self.pending = (node, self.pending[1] + 1, self.pending[2], fix) if same else (node, 1, fix, fix)
          if self.pending[1] >= NEW_FIXES and fix - self.pending[2] >= NEW_NS:
            if self.node is not None and not self.done:
              self._finish()
            self.finished = {k: o for k, o in self.finished.items() if self.odo - o < FINISHED_KEEP_M}
            self.node, self.braking, self.done, self.pending = node, False, False, None
            self.armed = v < ARM_MAX_V
            self.waiting = ARM_MAX_V <= v < ARM_MODEL_MAX_V
            self.rem, self.seen_ns, self.jump = d_now, fix, None
        # else: no sign, or one recently finished (a stray fix naming it): ignored, a new node's count kept

    age = now - self.seen_ns
    confirmed = self.rem is not None and age <= (LAPSE_NS if self.braking else CARD_MAX_AGE_NS)
    if not self.done and self.rem is not None and (self.rem < 0. or ((self.armed or self.waiting) and (
        gas or brake or not active or (not confirmed and self.braking) or (v < STOP_V and self.rem <= NEAR_LINE_M)))):
      self._finish()  # passed (armed or not: an unarmed sign met again later is a new pass), or ended for good
    if self.waiting and confirmed and not self.done:
      horizon = model_horizon(sm['modelV2'])
      if horizon is not None and horizon < MODEL_SLOWING_RATIO * 10. * v:
        self.armed, self.waiting = True, False
    if not enabled or not active:
      self.out = None  # nothing held while openpilot does not drive (as pre_turn)
      return None
    if not (confirmed and self.armed and not self.done):
      self._release(a_plan, dt)
      return self.out

    d_eff = self.rem - TARGET_M
    if d_eff <= 0.:
      raw = max((V_TARGET - v) / PULL_T, -A_MAX)  # held to the node, no release-and-rebrake
      self.braking = self.braking or v > V_TARGET  # braking here is this sign's slowdown: it brakes on, never re-brakes
    elif self.braking or (v > V_TARGET and v > math.sqrt(V_TARGET ** 2 + 2 * A_CURVE * d_eff)):
      self.braking = True
      raw = -min((v * v - V_TARGET ** 2) / (2 * max(d_eff, D_MIN)), A_MAX) if v > V_TARGET else (V_TARGET - v) / PULL_T
    else:
      self._release(a_plan, dt)
      return self.out
    base = a_plan if self.out is None else min(self.out, a_plan)
    if raw < base:
      self.out = max(raw, base - JERK_ON * dt)
    else:
      self.out = min(raw, (self.out if self.out is not None else raw) + JERK_OFF * dt)
    return self.out
