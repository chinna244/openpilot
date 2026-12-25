"""
A firmer pull-away into a signalled turn (fork, Mazda CX-5).

Pulling away from a stop into a signalled left the model asks about 0.9 m/s^2 where this driver pulls 1.25-1.5: 0.3 to 10 mph
took a median 5.2 s on openpilot (35 launches) and 3.5 s by the driver (32), open road, all local drives; route 00000033
95623cb5af t=292 took 6.9 s. Set Speed Assist is off there on purpose (under 5 m/s, and in a bend).

This lifts the e2e candidate toward LAUNCH_ACCEL_V while the model itself pulls and plans to drive on. Going at all stays the
model's decision: nothing here sees oncoming traffic, so the lift only follows a model already pulling: it goes at once when
the model stops pulling (asks 0 or less), and at LIFT_FALL when the plan stops gaining speed. It never fills in what another
limit (curve speed, Set Speed Assist) took off the model.
Rights get the same launch, mirrored but for camera-only leads (LEAD_PATH_OFFSET; 2026-12-24, lefts only before). Replayed on
237 op road rights: it acts in 70, most with the driver's gas; to 12 mph 7.5 -> 6.6 s from a stop and 5.4 -> 4.6 s rolling, peak
lateral p90 under 2.6 m/s^2. Nothing here sees the crosswalk a right turns into, or traffic crossing it, that no lead reports.
Through the turn the model eases to 0.3-0.6 while the driver keeps pulling: 26 of 81 open-road op lefts from a stop (all local
drives) got the driver's gas mid-turn (route 00000046 d6e3d195df t=304: 0.5 asked at a 150 deg wheel gave none, stuck at 9 mph).
So the lift fills up to the profile while the model asks 0.1 or more (part of it under that), to 15 mph, through the turn force a
driver uses.
Replayed on those 81 (car calibrated on 55 of them): gas lefts 6.7 -> 6.1 s to 12 mph, 8.5 -> 7.7 s to 15, the other 55
6.3 -> 5.6 and 8.2 -> 7.4; peak lateral median 1.56 -> 2.07 m/s^2, p90 2.81, inside the driver's own 1.94 / 2.88 in the
same turns. With smart cruise vision starting under 20 mph only at 3.0 (it was 2.8, and braked 10 of these lefts back
mid-turn, 4 without the lift) it brakes 2; let-offs mid-turn 18 -> 17, accel dips over 0.5 18 -> 20.
Of 6 such slowdowns on video, 4 were the model braking for a car it yields to, which ends the lift at once; in the other 2 the
model only eased, and those are filled in. A yield to a left starting under ROLLING_END_SPEED is unchanged (11 mph).

A left the model slowed for without stopping (a yield to oncoming traffic) gets the same lift to ROLLING_END_SPEED, once the wheel
is turned into it:
route 00000038 b4f0380725 t=295 rolled at 5 mph behind a passed van and took 5.2 s to 10 mph, the driver 3.3 s (39 such lefts).
With the wheel still straight it is a queue creeping up to the light, where the model often eases off again.
It is one lift a turn: a model that eases off after it is hesitating, and gets none again.
"""
import math

import numpy as np

from openpilot.common.constants import CV
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA

ARM_SPEED = 0.3 * CV.MPH_TO_MS  # a stop under this arms one launch
END_SPEED = 15. * CV.MPH_TO_MS  # the launch is over
ROLLING_END_SPEED = 11. * CV.MPH_TO_MS  # a yield (rolling launch) is looked for, and lifted, only under this
LAUNCH_ACCEL_BP = [0., 3. * CV.MPH_TO_MS, 6. * CV.MPH_TO_MS, 10. * CV.MPH_TO_MS, 15. * CV.MPH_TO_MS]  # m/s
LAUNCH_ACCEL_V = [1.1, 1.25, 1.2, 1.05, 0.8]  # m/s^2
LIFT_MAX = 0.8  # m/s^2 over the model
# With the wheel turned the car gives about 0.15 less than asked (9560 samples under 15 mph, next to 0.04 straight).
STEER_DRAG = 0.15  # m/s^2
STEER_DRAG_ANGLE = 60.  # deg
ROLLING_ANGLE = 60.  # deg to the signalled side: a rolling launch starts past this
ROLLING_SLOWED_T = 1.  # s the model held the car back without a break, so one frame under zero is no yield
LIFT_RISE = 0.8  # m/s^3
LIFT_FALL = 2.4  # m/s^3
MODEL_FADE_BP = [0., 0.1]  # m/s^2: the lift needs the model pulling at all; a model easing through the turn is filled in
MODEL_DROP_ACCEL = 0.  # m/s^2: at or under this (the model not pulling) what is left of the lift goes at once
ROLLING_EASE_ACCEL = 0.2  # m/s^2: a model easing under this after a rolling lift is hesitating, and gets no second one
ROLLING_RAMP_SLACK = 0.05  # m/s^2: still ramping up to it, a model falling back this far under its own peak is hesitating too
PLAN_END_MIN = 12. * CV.MPH_TO_MS  # the plan ends at least this fast
PLAN_GAIN_T = 2.0  # s
PLAN_GAIN_MIN = 1. * CV.MPH_TO_MS  # and is this much over the current speed PLAN_GAIN_T from now
LEAD_D = 25.  # m
LEAD_V_REL = 6. * CV.MPH_TO_MS  # a lead inside LEAD_D must be pulling away this fast
# Turning left over an empty junction the model reports a lead that is not there: 13-25 m ahead, 3 mph faster, 1-13 m beside the
# path the car is about to drive (22 of 56 launches; route 00000036 8ad3cb9477 t=376). The ones really ahead were within 0.3 m of
# it. So a lead the radar does not confirm holds the lift only on the path, close, or no
# faster than the car (one stopped in the junction or crossing it); the lead MPC still follows every one.
# Lefts only: on a right on red the camera-only lead beside the path was a pickup crossing from the left (route 0000006b 9f6c02acad
# seg 1 t=3.9, the driver braked). Holding the lift for all of them on rights keeps 70 of 71 launches in replay, as quick.
LEAD_PATH_OFFSET = 1.5  # m
LEAD_NEAR_D = 8.  # m
PATH_T = np.linspace(0., 10., 101)  # s
# Faded over the turn force the driver uses in these lefts (median 1.94, p90 2.88 m/s^2). Under 20 mph smart cruise vision
# starts on the curve only at 3.0 (its low-speed cutoff); in replay the lift let off mid-turn in 13 of 26 lefts, 12 without it.
LAT_FADE_BP = [1.6, 2.4]  # m/s^2


def beside_path(lead, v_ego, position) -> bool:
  """Whether a lead only the camera sees is off the path the model plans to drive and leaving. False when it cannot be told."""
  x, y, t = (np.asarray(list(v), dtype=float) for v in (position.x, position.y, position.t))
  if lead.radar or not lead.dRel >= LEAD_NEAR_D or not lead.vLead > v_ego or len(t) == 0 or not len(x) == len(y) == len(t):
    return False
  off = np.hypot(np.interp(PATH_T, t, x) - (lead.dRel + RADAR_TO_CAMERA), np.interp(PATH_T, t, y) + lead.yRel).min()
  return bool(math.isfinite(off) and off > LEAD_PATH_OFFSET)


class TurnLaunch:
  def __init__(self, dt):
    self.dt = dt
    self.armed = False
    self.side = 0  # the signalled side: 1 left, -1 right, 0 none (or both)
    self.rolling = False  # the model slowed the car for this turn and it never stopped
    self.rolling_used = False  # it was lifted for it
    self.rolling_peak = 0.  # the most the model asked since it was lifted (the driver's gas included)
    self.slowed_t = 0.
    self.barred = False  # a brake, a hazard or a model backing off under ROLLING_END_SPEED: no rolling launch until a stop or over it
    self.lift = 0.

  def _allowed(self, sm, v_ego, a_model, lat) -> bool:
    cs, md = sm['carState'], sm['modelV2']
    vel, t = md.velocity.x, md.velocity.t
    if cs.leftBlinker == cs.rightBlinker or len(vel) == 0 or len(vel) != len(t):
      return False
    v_end, v_soon = float(vel[len(vel) - 1]), float(np.interp(PLAN_GAIN_T, t, vel))
    if not all(math.isfinite(x) for x in (a_model, v_end, v_soon, lat, cs.steeringAngleDeg)):
      return False
    for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
      if lead.present and not (lead.dRel >= LEAD_D or lead.vLead - v_ego >= LEAD_V_REL or
                               (cs.leftBlinker and beside_path(lead, v_ego, md.position))):
        return False
    return a_model > MODEL_FADE_BP[0] and v_end > PLAN_END_MIN and v_soon > v_ego + PLAN_GAIN_MIN

  def update(self, sm, v_ego, a_e2e, *, block, hazard=False) -> float:
    """m/s^2 to add to the e2e candidate a_e2e, never negative. block: no lift this frame (a reset, the gas).
    hazard: no lift, and none until the next stop (a stop request, an FCW, a forced decel, a force stop)."""
    cs = sm['carState']
    a_model = float(sm['modelV2'].action.desiredAcceleration)
    slowing = False
    side = int(cs.leftBlinker) - int(cs.rightBlinker)
    flipped, self.side = side != 0 and side == -self.side, side
    if v_ego < ARM_SPEED:
      self.armed = not cs.brakePressed
      self.rolling = self.barred = False
    elif cs.brakePressed or hazard or v_ego > END_SPEED:
      self.armed = self.rolling = False
      self.barred = not v_ego > ROLLING_END_SPEED
    elif v_ego > ROLLING_END_SPEED:  # a stop launch runs on to END_SPEED; no yield up here, and a new approach after it
      self.rolling = self.barred = False
    elif block or side == 0 or flipped:  # a signal to the other side is another turn
      self.rolling = False
    else:
      # the driver's gas is no yield; after a rolling lift the model is hesitating when it backs off, eases under
      # ROLLING_EASE_ACCEL once it asked that much, or, still ramping up to it, falls back under its own peak: the lift starts as
      # the model passes 0 and the model takes about 1 s to ramp past ROLLING_EASE_ACCEL, so a model still under it is no
      # hesitation while it keeps rising (route 00000048 9f2db2ce0c t=279.7: barred on the lift's second frame)
      slowing = a_model <= 0. and not cs.gasPressed
      eased = a_model < (ROLLING_EASE_ACCEL if self.rolling_peak >= ROLLING_EASE_ACCEL else self.rolling_peak - ROLLING_RAMP_SLACK)
      if self.rolling and self.rolling_used and (a_model <= 0. or eased):
        self.rolling, self.barred = False, True
    self.slowed_t = self.slowed_t + self.dt if slowing else 0.
    if self.slowed_t > ROLLING_SLOWED_T and not self.barred and not self.rolling:
      self.rolling, self.rolling_used = True, False
    if self.rolling and self.rolling_used and math.isfinite(a_model):
      self.rolling_peak = max(self.rolling_peak, a_model)
    if block or hazard or cs.brakePressed or cs.gasPressed or not a_model > MODEL_DROP_ACCEL or not math.isfinite(a_e2e):
      self.lift = 0.
      return 0.
    target = 0.
    lat = v_ego ** 2 * abs(sm['controlsState'].curvature)
    rolling = self.rolling and side * cs.steeringAngleDeg > ROLLING_ANGLE
    if (self.armed or rolling) and self._allowed(sm, v_ego, a_model, lat):
      drag = STEER_DRAG if abs(cs.steeringAngleDeg) > STEER_DRAG_ANGLE else 0.
      # from the model's own ask when a limit cut a_e2e under it: the cut stays (curve speed, Set Speed Assist)
      ask = max(a_e2e, a_model)
      target = min(max(float(np.interp(v_ego, LAUNCH_ACCEL_BP, LAUNCH_ACCEL_V)) + drag - ask, 0.), LIFT_MAX + drag)
      target *= float(np.interp(lat, LAT_FADE_BP, [1., 0.]) * np.interp(a_model, MODEL_FADE_BP, [0., 1.]))
      if rolling and target > 0. and not self.rolling_used:
        self.rolling_used, self.rolling_peak = True, a_model
    self.lift = float(np.clip(target, self.lift - LIFT_FALL * self.dt, self.lift + LIFT_RISE * self.dt))
    return self.lift
