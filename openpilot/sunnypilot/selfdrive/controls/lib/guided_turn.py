"""Keeps the steering request from falling behind the wheel while the driver guides a signaled turn.

The model's steering output often asks for much less than its own drawn path in a tight turn. When the driver turns the
wheel faster than that, the angle EPS holds a target behind the wheel: its assist drops to nothing, or pulls against
the hand. Here the request may move toward the drawn path, by no more than the least of
- what the path shows PATH_T ahead,
- the wheel plus LEAD_S of its own speed: a held wheel is held, a returning one gets a request behind it,
- MAX_ADD over the model's request, more at walking speed,
scaled by the driver's own push toward the turn, and down to nothing as the wheel
comes back. It needs the wheel clearly turned toward the signal, so a lane change or a resting hand gets nothing. It never
lowers the request and does nothing with the hands off. The signal may cancel itself in a tight turn: the help stays
SIGNAL_HOLD longer while the wheel is still far over, then fades.

turning is the share of the help in a real turn, where the drawn path ends turned toward the signal. A lane change's path
ends straight again, whatever the hand does: it is what may end the lane change slowdown (controls_lateral_zp).
"""
from collections import deque

import numpy as np

from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.modeld.constants import ModelConstants

MAX_SPEED = 9.          # m/s
MIN_PATH_SPEED = 1.     # m/s, the path's curvature is not divided by less
PATH_T = 0.75           # s
LEAD_S = 0.1            # s
RETURN_SPEED = 0.0114   # 1/m per s, 30 deg/s of wheel coming back: no help left
TURN_BP = [0.005, 0.015]  # 1/m, about 13 to 40 deg of wheel toward the signal: no help to all of it
MAX_ADD_BP, MAX_ADD_V = [2., 4.5], [0.07, 0.045]     # m/s, 1/m
SIGNAL_HOLD = 1.5       # s after the signal went off
SIGNAL_FADE = 0.5       # s, the end of the hold
HOLD_WHEEL = 0.023      # 1/m, about 60 deg of wheel: with less the hold ends
TURN_YAW_BP = [0.35, 0.8]  # rad the drawn path ends turned toward the signal: a lane change to a turn
PUSH_BP = [5., 15.]     # carState.steeringTorque: no help to all of it (HANDS_ON is 15)
SHARE_ALPHA = 0.1       # per frame, 0.1 s: a hesitating hand is not felt as a tug
WHEEL_FRAMES = round(0.1 / DT_CTRL)


class GuidedTurn:
  def __init__(self):
    self.wheel = deque(maxlen=WHEEL_FRAMES + 1)
    self.share = 0.
    self.turning = 0.
    self.side = 0.
    self.hold = 0

  def reset(self) -> None:
    self.wheel.clear()
    self.share = 0.
    self.turning = 0.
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
    side = self.side
    if not np.all(np.isfinite((CS.vEgo, CS.steeringTorque, curvature, desired_curvature))):
      self.reset()
      return desired_curvature
    self.wheel.append(curvature)

    yaw, yaw_rate = model_v2.orientation.z, model_v2.orientationRate.z
    if len(yaw) != ModelConstants.IDX_N or len(yaw_rate) != ModelConstants.IDX_N:
      self.reset()
      return desired_curvature
    v = max(CS.vEgo, MIN_PATH_SPEED)
    path = 2. * float(np.interp(PATH_T, ModelConstants.T_IDXS, yaw)) / (v * PATH_T) - yaw_rate[0] / v
    if not np.isfinite((path, yaw[-1])).all():
      self.reset()
      return desired_curvature
    wheel_speed = (self.wheel[-1] - self.wheel[0]) / (WHEEL_FRAMES * DT_CTRL)
    lead = (curvature + LEAD_S * wheel_speed - desired_curvature) * side
    add = min(float(np.interp(CS.vEgo, MAX_ADD_BP, MAX_ADD_V)), (path - desired_curvature) * side, lead)
    share = float(np.interp(-CS.steeringTorque * side, PUSH_BP, [0., 1.]))
    share *= float(np.clip(1. + wheel_speed * side / RETURN_SPEED, 0., 1.))
    share *= float(np.interp(min(curvature * side, path * side), TURN_BP, [0., 1.]))
    self.share += SHARE_ALPHA * (share - self.share)
    fade = min(1., self.hold * DT_CTRL / SIGNAL_FADE)
    self.turning = fade * self.share * float(np.interp(yaw[-1] * side, TURN_YAW_BP, [0., 1.]))
    return desired_curvature + side * fade * self.share * max(0., add)
