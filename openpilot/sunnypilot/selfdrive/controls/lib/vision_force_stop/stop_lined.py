#!/usr/bin/env python3
"""stop_lined: near a STOP sign the camera confirmed, finds the painted line (stop_line.py) and publishes its distance as
customReserved13 for Vision Force Stop's aim. Awake only with a STOP box in the last SIGN_KEEP_S and under MAX_SPEED: 10 camera
frames a second, 2 ms each and a 16 ms search per 0.5 m on the comma four's small cores (2026-12-28, parked). Optional: without
it Vision Force Stop aims from the sign."""
import os
import time

import numpy as np

from msgq.visionipc import VisionIpcClient
from openpilot.cereal import messaging
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.common.realtime import Ratekeeper, set_core_affinity
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.stop_confirm import (ROAD_FOCAL_PX, STOP_RANGE_OFFSET_M,
                                                                                         read_stop_evidence, stop_distance)
from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.stop_line import SIGN_BEHIND_M, RoadProfile, StopLineFinder
from openpilot.common.hardware import PC

RATE = 10
SIGN_KEEP_S = 4.  # after the last STOP box; the sign leaves the picture some 6 m before the line
MAX_SPEED = 18.  # m/s, as Vision Force Stop's signs
FRAME_MAX_AGE_S = .3


class StopLined:
  """tick() per loop with the latest messages; frame() gives (luma, width, height, age in s) or None."""

  def __init__(self, frame):
    self.frame = frame
    self.finder = StopLineFinder()
    self.profile: RoadProfile | None = None
    self.last_t = 0.
    self.sign_ns = 0
    self.sign_t = -1e9

  def tick(self, sm, now: float) -> tuple[float | None, float | None]:
    """(line, sign) distance from the camera now, m"""
    v = max(0., float(sm['carState'].vEgo))
    f = self.finder
    f.travel(v * min(max(now - self.last_t, 0.), .5) if self.last_t else 0.)
    self.last_t = now
    if f.sign is not None and f.sign - f.odometer < -SIGN_BEHIND_M:
      f.reset()  # done with it, before a next one is taken
    evidence = read_stop_evidence(sm, now_ns=int(now * 1e9), drive_id=1)
    if evidence is not None and evidence.boxes and evidence.observed_ns > self.sign_ns:
      distance = stop_distance(evidence, max(evidence.boxes, key=lambda b: b.confidence))
      if distance is not None:
        self.sign_ns, self.sign_t = evidence.observed_ns, now
        distance -= STOP_RANGE_OFFSET_M + v * (now - evidence.observed_ns * 1e-9)
        if not f.is_next_sign(distance):
          f.see_sign(distance)
    if f.sign is None:
      return None, None
    sign = f.sign - f.odometer
    # not seen for a while with the car still far away
    if (now - self.sign_t > SIGN_KEEP_S and sign > 10.) or v > MAX_SPEED:
      f.reset()
      return None, None
    calibration = sm['extrinsicsCalibration']
    if sm.logMonoTime['extrinsicsCalibration'] and len(calibration.rpyCalib) == 3 and len(calibration.height) and v > .2:
      got = self.frame()
      if got is not None and 0. <= got[3] < FRAME_MAX_AGE_S and (got[1], got[2]) in ROAD_FOCAL_PX:
        luma, width, height, age = got
        key = (width, height, ROAD_FOCAL_PX[width, height], *(round(float(x), 3) for x in (
          calibration.rpyCalib[1], calibration.rpyCalib[2], calibration.height[0])))
        if self.profile is None or self.profile.key != key:
          self.profile = RoadProfile(*key)
        f.add(self.profile.read(luma), v * age)
    f.search()
    return f.distance(), sign


class RoadCamera:
  def __init__(self):
    self.client: VisionIpcClient | None = None

  def __call__(self):
    if self.client is None:
      self.client = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_NARROW_ROAD, True)
    if not self.client.is_connected() and not self.client.connect(False):
      return None
    buf = self.client.recv()
    if buf is None:
      return None
    age = time.monotonic() - self.client.timestamp_eof * 1e-9
    luma = np.frombuffer(buf.data, dtype=np.uint8)[:self.client.stride * self.client.height]
    return luma.reshape(self.client.height, self.client.stride), self.client.width, self.client.height, age


def main():
  if not PC:
    set_core_affinity([0, 1, 2, 3])
    os.nice(10)
  pm = messaging.PubMaster(['customReserved13'])
  sm = messaging.SubMaster(['carState', 'customReserved11', 'extrinsicsCalibration'])
  finder, failed = StopLined(RoadCamera()), False
  rk = Ratekeeper(RATE, None)
  while True:
    sm.update(0)
    line = sign = None
    now = time.monotonic()
    if not failed:
      try:
        line, sign = finder.tick(sm, now)
      except Exception:
        cloudlog.exception("stop_lined: off after an error")
        failed = True
    msg = messaging.new_message('customReserved13', valid=not failed)
    m = msg.customReserved13
    m.lineFound, m.signTracked = line is not None, sign is not None
    m.lineDistance, m.signDistance = float(line or 0.), float(sign or 0.)
    m.measuredMonoTime = int(now * 1e9)
    pm.send('customReserved13', msg)
    rk.keep_time()


if __name__ == "__main__":
  main()
