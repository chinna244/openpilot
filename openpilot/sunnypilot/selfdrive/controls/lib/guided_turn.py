"""Keeps the steering request from falling behind the wheel while the driver guides a signaled turn.

The model's steering output often asks for much less than its own drawn path in a tight turn. When the driver turns the
wheel faster than that, the angle EPS holds a target behind the wheel: its assist drops to nothing, or pulls against
the hand. Here the request may move toward the drawn path, by no more than the least of
- what the path shows PATH_T ahead,
- the wheel plus LEAD_S of its own speed, less a MARGIN that grows with the model's own request: the help fades as the
  hand slows, before the wheel comes back (the EPS lets go of torque slowly, so a release that waits is late),
- MAX_ADD over the model's request,
scaled by the driver's own push toward the turn, and down to nothing as the wheel
comes back. It needs the wheel clearly turned toward the signal, so a lane change or a resting hand gets nothing. It never
lowers the request and does nothing with the hands off.
"""
from collections import deque

import numpy as np

from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.modeld.constants import ModelConstants

MAX_SPEED = 9.          # m/s
MIN_PATH_SPEED = 1.     # m/s, the path's curvature is not divided by less
PATH_T = 0.75           # s
LEAD_S = 0.1            # s
MARGIN = 0.07           # of the model's request: the help ends before the request has caught up with the wheel
RETURN_SPEED = 0.0114   # 1/m per s, 30 deg/s of wheel coming back: no help left
TURN_BP = [0.005, 0.015]  # 1/m, about 13 to 40 deg of wheel toward the signal: no help to all of it
MAX_ADD = 0.045         # 1/m
PUSH_BP = [5., 15.]     # carState.steeringTorque: no help to all of it (HANDS_ON is 15)
SHARE_ALPHA = 0.1       # per frame, 0.1 s: a hesitating hand is not felt as a tug
WHEEL_FRAMES = round(0.1 / DT_CTRL)


class GuidedTurn:
  def __init__(self):
    self.wheel = deque(maxlen=WHEEL_FRAMES + 1)
    self.share = 0.

  def reset(self) -> None:
    self.wheel.clear()
    self.share = 0.

  def update(self, CS, model_v2, lat_active: bool, curvature: float, desired_curvature: float) -> float:
    """desired_curvature with the help added. curvature is the wheel's own; right is positive in both."""
    if not lat_active or CS.leftBlinker == CS.rightBlinker or CS.vEgo >= MAX_SPEED:
      self.reset()
      return desired_curvature
    side = 1. if CS.rightBlinker else -1.
    if not np.all(np.isfinite((CS.vEgo, CS.steeringTorque, curvature, desired_curvature))):
      self.reset()
      return desired_curvature
    self.wheel.append(curvature)

    yaw, yaw_rate = model_v2.orientation.z, model_v2.orientationRate.z
    if len(yaw) != ModelConstants.IDX_N or len(yaw_rate) != ModelConstants.IDX_N:
      return desired_curvature
    v = max(CS.vEgo, MIN_PATH_SPEED)
    path = 2. * float(np.interp(PATH_T, ModelConstants.T_IDXS, yaw)) / (v * PATH_T) - yaw_rate[0] / v
    if not np.isfinite(path):
      return desired_curvature
    wheel_speed = (self.wheel[-1] - self.wheel[0]) / (WHEEL_FRAMES * DT_CTRL)
    lead = (curvature + LEAD_S * wheel_speed - desired_curvature) * side - MARGIN * abs(desired_curvature)
    add = min(MAX_ADD, (path - desired_curvature) * side, lead)
    share = float(np.interp(-CS.steeringTorque * side, PUSH_BP, [0., 1.]))
    share *= float(np.clip(1. + wheel_speed * side / RETURN_SPEED, 0., 1.))
    share *= float(np.interp(min(curvature * side, path * side), TURN_BP, [0., 1.]))
    self.share += SHARE_ALPHA * (share - self.share)
    return desired_curvature + side * self.share * max(0., add)
