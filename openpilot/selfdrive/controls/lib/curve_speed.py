import numpy as np

from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY

MAX_LAT_ACCEL = 2.8
MAX_ACCEL_OFFSET = 0.5
MAX_OFFSET_JERK = 0.5
LOOKAHEAD_TIME = 6.0
# The model's planned speed includes its own pull-away out of a corner, so on every town turn exit the plan read as a
# curve taken too fast and the offset took back the acceleration the model asked for (86 rolling op turns, 0-6 s after
# mid-turn: the e2e candidate held 0.5 under the model for 66 s; route 0000012c t=395.6 -0.5 for 5 s at a measured
# 1.4-2.0 m/s2). A point is judged at the speed the car reaches by then holding the model's ask, never above the plan: a
# plan that slows into a curve reads exactly as before, and a car that keeps accelerating into one is still caught.


class CurveSpeed:
  def __init__(self, dt):
    self.dt = dt
    self.accel_offset = 0.0

  def reset(self):
    self.accel_offset = 0.0

  def update(self, model, roll, v_ego):
    target = 0.0
    a_ask = max(model.action.desiredAcceleration, 0.)
    for t, v, yaw_rate in zip(model.position.t, model.velocity.x, model.orientationRate.z, strict=False):
      v_reach = min(v, v_ego + a_ask * t)
      scale = (v_reach / v) ** 2 if v > 0.5 else 1.
      # lat_accel = v * yaw_rate - ACCELERATION_DUE_TO_GRAVITY * (roll + predicted_roll)
      lat_accel = v * yaw_rate * scale - ACCELERATION_DUE_TO_GRAVITY * roll
      if t < LOOKAHEAD_TIME and abs(lat_accel) >= MAX_LAT_ACCEL:
        target = -MAX_ACCEL_OFFSET
        break
    max_step = MAX_OFFSET_JERK * self.dt
    self.accel_offset = float(np.clip(target, self.accel_offset - max_step, self.accel_offset + max_step))
    return self.accel_offset
