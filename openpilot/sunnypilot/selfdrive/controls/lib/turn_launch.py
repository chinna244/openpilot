"""
A firmer pull-away into a signalled turn (fork, Mazda CX-5).

Pulling away from a stop into a signalled left the model asks about 0.9 m/s^2 where this driver pulls 1.25-1.5: 0.3 to 10 mph
took a median 5.2 s on openpilot (35 launches) and 3.5 s by the driver (32), open road, all local drives; route 00000033
95623cb5af t=292 took 6.9 s. Set Speed Assist is off there on purpose (under 5 m/s, and in a bend).

This lifts the e2e candidate toward LAUNCH_ACCEL_V while the model itself pulls and plans to drive on. Going at all stays the
model's decision: nothing here sees oncoming traffic, so the lift only follows a model already pulling, and goes when it eases.

A left the model slowed for without stopping (a yield to oncoming traffic) gets the same lift, once the wheel is turned into it:
route 00000038 b4f0380725 t=295 rolled at 5 mph behind a passed van and took 5.2 s to 10 mph, the driver 3.3 s (39 such lefts).
With the wheel still straight it is a queue creeping up to the light, where the model often eases off again.
It is one lift a turn: a model that eases off after it is hesitating, and gets none again. Not for rights: 0.3 s gained in replay.
"""
import math

import numpy as np

from openpilot.common.constants import CV
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA

ARM_SPEED = 0.3 * CV.MPH_TO_MS  # a stop under this arms one launch
END_SPEED = 11. * CV.MPH_TO_MS  # the launch is over
LAUNCH_ACCEL_BP = [0., 3. * CV.MPH_TO_MS, 6. * CV.MPH_TO_MS, 10. * CV.MPH_TO_MS, 15. * CV.MPH_TO_MS]  # m/s
LAUNCH_ACCEL_V = [1.1, 1.25, 1.2, 1.05, 0.8]  # m/s^2
LIFT_MAX = 0.4  # m/s^2 over the model
# With the wheel turned the car gives about 0.15 less than asked (9560 samples under 15 mph, next to 0.04 straight).
STEER_DRAG = 0.15  # m/s^2
STEER_DRAG_ANGLE = 60.  # deg
ROLLING_ANGLE = 60.  # deg to the left: a rolling launch starts past this
ROLLING_SLOWED_T = 1.  # s the model held the car back without a break, so one frame under zero is no yield
LIFT_RISE = 0.8  # m/s^3
LIFT_FALL = 2.4  # m/s^3
MODEL_FADE_BP = [0.5, 0.7]  # m/s^2: the lift comes in with the model's own pull, so a model easing off is eased off with, not filled in
MODEL_DROP_ACCEL = 0.2  # m/s^2: under this what is left of the lift goes at once
PLAN_END_MIN = 12. * CV.MPH_TO_MS  # the plan ends at least this fast
PLAN_GAIN_T = 2.0  # s
PLAN_GAIN_MIN = 1. * CV.MPH_TO_MS  # and is this much over the current speed PLAN_GAIN_T from now
LEAD_D = 25.  # m
LEAD_V_REL = 6. * CV.MPH_TO_MS  # a lead inside LEAD_D must be pulling away this fast
# Turning left over an empty junction the model reports a lead that is not there: 13-25 m ahead, 3 mph faster, 1-13 m beside the
# path the car is about to drive (22 of 56 launches; route 00000036 8ad3cb9477 t=376). The ones really ahead were within 0.3 m of
# it. So a lead the radar does not confirm holds the lift only on the path, close, or no
# faster than the car (one stopped in the junction or crossing it); the lead MPC still follows every one.
LEAD_PATH_OFFSET = 1.5  # m
LEAD_NEAR_D = 8.  # m
PATH_T = np.linspace(0., 10., 101)  # s
# Gone before smart cruise vision limits the curve (it acts from 1.3 predicted, 1.6 measured, for 2.0): lifting up to it made the
# car pull and then let off mid-turn. Fading this early costs no launch time in replay (39 launches, median 5.4 -> 4.4 s).
LAT_FADE_BP = [0.6, 1.1]  # m/s^2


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
    self.rolling = False  # the model slowed the car for this left and it never stopped
    self.rolling_used = False  # it was lifted for it
    self.slowed_t = 0.
    self.barred = False  # a brake, a hazard or a model backing off under END_SPEED: no rolling launch until a stop or END_SPEED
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
      if lead.present and not (lead.dRel >= LEAD_D or lead.vLead - v_ego >= LEAD_V_REL or beside_path(lead, v_ego, md.position)):
        return False
    return a_model > MODEL_FADE_BP[0] and v_end > PLAN_END_MIN and v_soon > v_ego + PLAN_GAIN_MIN

  def update(self, sm, v_ego, a_e2e, *, block, hazard=False) -> float:
    """m/s^2 to add to the e2e candidate a_e2e, never negative. block: no lift this frame (a reset, the gas).
    hazard: no lift, and none until the next stop (a stop request, an FCW, a forced decel, a force stop)."""
    cs = sm['carState']
    a_model = float(sm['modelV2'].action.desiredAcceleration)
    slowing = False
    if v_ego < ARM_SPEED:
      self.armed = not cs.brakePressed
      self.rolling = self.barred = False
    elif cs.brakePressed or hazard or v_ego > END_SPEED:
      self.armed = self.rolling = False
      self.barred = not v_ego > END_SPEED
    elif block or not cs.leftBlinker or cs.rightBlinker:
      self.rolling = False
    else:
      # the driver's gas is no yield; a model easing off after the lift is hesitating
      slowing = a_model <= 0. and not cs.gasPressed
      if self.rolling and self.rolling_used and a_model < MODEL_DROP_ACCEL:
        self.rolling, self.barred = False, True
    self.slowed_t = self.slowed_t + self.dt if slowing else 0.
    if self.slowed_t > ROLLING_SLOWED_T and not self.barred and not self.rolling:
      self.rolling, self.rolling_used = True, False
    if block or hazard or cs.brakePressed or cs.gasPressed or not a_model >= MODEL_DROP_ACCEL or not math.isfinite(a_e2e):
      self.lift = 0.
      return 0.
    target = 0.
    lat = v_ego ** 2 * abs(sm['controlsState'].curvature)
    rolling = self.rolling and cs.steeringAngleDeg > ROLLING_ANGLE
    if (self.armed or rolling) and self._allowed(sm, v_ego, a_model, lat):
      drag = STEER_DRAG if abs(cs.steeringAngleDeg) > STEER_DRAG_ANGLE else 0.
      target = min(max(float(np.interp(v_ego, LAUNCH_ACCEL_BP, LAUNCH_ACCEL_V)) + drag - a_e2e, 0.), LIFT_MAX + drag)
      target *= float(np.interp(lat, LAT_FADE_BP, [1., 0.]) * np.interp(a_model, MODEL_FADE_BP, [0., 1.]))
      self.rolling_used |= rolling and target > 0.
    self.lift = float(np.clip(target, self.lift - LIFT_FALL * self.dt, self.lift + LIFT_RISE * self.dt))
    return self.lift
