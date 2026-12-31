"""Power steering for a signaled turn: the steering request stays ahead of the wheel by the driver's own push.

The angle EPS assists toward its target. While the driver guides a tight turn the model often asks for less than the
wheel already has, so the target sits level with the wheel or behind it, and the assist drops to nothing or pulls
against the hand. Here the request is the wheel, plus LEAD_S of its own speed, plus a lead that grows with the push
(LEAD_PER_PUSH, at most LEAD_MAX). The hand sets the amount: neither the model's drawn path, which jumps, nor the map does.
- The lead goes as the wheel is already being turned in (TURN_IN_SPEED), and all help as it comes back (RETURN_SPEED).
- At most MAX_ADD over the model's request, more at walking speed, and never under that request.
- Nothing without a push toward the signal, or with the hands off.
- The wheel has to be toward the signal (TURN_BP) and the drawn path has to end turned that way (TURN_YAW_BP): a lane
  change's path ends straight again, whatever the hand does. The path only says whether, never how much.
- A hand against the turn ends the help faster than it came (AGAINST_ALPHA).
The signal may cancel itself in a tight turn: the help stays SIGNAL_HOLD longer while the wheel is still far over, then
fades, and comes back no faster should the signal return.

turning, the help's share now, is also what may end the lane change slowdown (controls_lateral_zp).
"""
from collections import deque

import numpy as np

from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.modeld.constants import ModelConstants

# 0.00038 1/m is about 1 deg of wheel
MAX_SPEED = 9.          # m/s
LEAD_S = 0.1            # s
LEAD_PER_PUSH = 0.00076  # 1/m per unit of carState.steeringTorque over PUSH_BP[0], 2 deg
LEAD_MAX = 0.019        # 1/m, 50 deg
TURN_IN_SPEED = 0.057   # 1/m per s, 150 deg/s of wheel being turned in: no lead left
RETURN_SPEED = 0.0114   # 1/m per s, 30 deg/s of wheel coming back: no help left
TURN_BP = [0.005, 0.015]  # 1/m, about 13 to 40 deg of wheel toward the signal: no help to all of it
MAX_ADD_BP, MAX_ADD_V = [2., 4.5], [0.14, 0.09]     # m/s, 1/m
SIGNAL_HOLD = 1.5       # s after the signal went off
SIGNAL_FADE = 0.5       # s, the end of the hold, and the way back
HOLD_WHEEL = 0.023      # 1/m, about 60 deg of wheel: with less the hold ends
TURN_YAW_BP = [0.35, 0.8]  # rad the drawn path ends turned toward the signal: a lane change to a turn
PUSH_BP = [5., 15.]     # carState.steeringTorque: no help to all of it (HANDS_ON is 15)
SHARE_ALPHA = 0.1       # per frame, 0.1 s: a hesitating hand is not felt as a tug
AGAINST_ALPHA = 0.3     # per frame, 0.03 s
WHEEL_FRAMES = round(0.1 / DT_CTRL)


class GuidedTurn:
  def __init__(self):
    self.wheel = deque(maxlen=WHEEL_FRAMES + 1)
    self.reset()

  def reset(self) -> None:
    self.wheel.clear()
    self.share = 0.
    self.lead = 0.
    self.fade = 1.
    self.side = 0.
    self.hold = 0

  def update(self, CS, model_v2, lat_active: bool, curvature: float, desired_curvature: float) -> float:
    """desired_curvature with the help added. curvature is the wheel's own; right is positive in both."""
    if not lat_active or CS.vEgo >= MAX_SPEED:
      self.reset()
      return desired_curvature
    if CS.leftBlinker != CS.rightBlinker:
      side = 1. if CS.rightBlinker else -1.
      if side != self.side:
        self.reset()
      self.side, self.hold = side, round((SIGNAL_HOLD + SIGNAL_FADE) / DT_CTRL)
    else:
      self.hold -= 1
      if CS.leftBlinker or not curvature * self.side > HOLD_WHEEL:
        self.hold = min(self.hold, round(SIGNAL_FADE / DT_CTRL))
      if self.hold <= 0:
        self.reset()
        return desired_curvature
    yaw = model_v2.orientation.z
    if len(yaw) != ModelConstants.IDX_N or not np.all(np.isfinite((CS.vEgo, CS.steeringTorque, curvature, desired_curvature, yaw[-1]))):
      self.reset()
      return desired_curvature

    side = self.side
    push = -CS.steeringTorque * side
    wheel = curvature * side
    self.wheel.append(curvature)
    wheel_speed = (self.wheel[-1] - self.wheel[0]) * side / (WHEEL_FRAMES * DT_CTRL)
    alpha = SHARE_ALPHA if push >= 0. else AGAINST_ALPHA

    lead = min(LEAD_MAX, LEAD_PER_PUSH * max(0., push - PUSH_BP[0])) * float(np.clip(1. - wheel_speed / TURN_IN_SPEED, 0., 1.))
    self.lead += alpha * (lead - self.lead)

    share = float(np.interp(push, PUSH_BP, [0., 1.]))
    share *= float(np.clip(1. + wheel_speed / RETURN_SPEED, 0., 1.))
    share *= float(np.interp(wheel, TURN_BP, [0., 1.])) * float(np.interp(yaw[-1] * side, TURN_YAW_BP, [0., 1.]))
    self.share += alpha * (share - self.share)

    self.fade = min(1., self.hold * DT_CTRL / SIGNAL_FADE, self.fade + DT_CTRL / SIGNAL_FADE)
    add = min(float(np.interp(CS.vEgo, MAX_ADD_BP, MAX_ADD_V)), wheel + LEAD_S * wheel_speed + self.lead - desired_curvature * side)
    return desired_curvature + side * self.fade * self.share * max(0., add)

  @property
  def turning(self) -> float:
    return self.fade * self.share
