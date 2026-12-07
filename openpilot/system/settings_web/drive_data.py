"""Driving data of one segment for the drive page: 10 samples a second from the C4's own qlog.

Columns follow carState (10 Hz in qlogs); slower messages (lead ~4 Hz, speed limit 2 Hz) hold their last value.
Read on request, parked only (the caller checks), one segment at a time; recent segments are cached.
"""
import math
import os
import threading
from collections import OrderedDict

from openpilot.system.settings_web.drive_report import _read_qlog

CACHE_SEGS = 12
REMOTE_MAX_BYTES = 8_000_000  # a qlog is about 0.6 MB
MAP_W, MAP_H = 640, 360  # route map picture, CSS px (fetched @2x)
LEAD_STALE_S = 1.0
SLOW_STALE_S = 2.0
COLS = ("t", "v", "vc", "sa", "dt", "ot", "st", "law", "laa", "ped", "ld", "lv", "ly", "sl")
# t s from the segment's first carState · v m/s · vc set speed m/s (None: not set) · sa steering angle deg · dt driver torque
# ot openpilot torque % · st 0 driver / 1 engaged, not steering / 2 openpilot steering · law/laa lateral accel wanted/actual m/s^2
# ped 1 gas, 2 brake · ld/lv/ly lead distance m / speed m/s / lateral m (left +) · sl speed limit m/s
# For the openpilot view drawn over the video: "cam" (3x3, car space -> 0..1 of the picture, from this segment's calibration and the
# road camera) and "mdl", 2 a second: [t, path x/y/z polynomial coefficients over the model's time steps (3 x 5),
# left/right lane y, left/right lane probability]

_cache: OrderedDict = OrderedDict()
_lock = threading.Lock()


def route_files(root: str, route: str, seg: int) -> dict:
  """For the drive page: segments with driving data / with video, and the log files of this segment (bytes)."""
  segs, vsegs, files = [], [], {}
  try:
    for n in os.listdir(root):
      r, sep, s = n.rpartition("--")
      if not (sep and r == route and s.isdecimal()):
        continue
      d = os.path.join(root, n)
      if any(os.path.isfile(os.path.join(d, f)) for f in ("qlog.zst", "qlog")):
        segs.append(int(s))
      if os.path.isfile(os.path.join(d, "qcamera.ts")):
        vsegs.append(int(s))
      if int(s) == seg:
        for f in ("qlog.zst", "rlog.zst"):
          fp = next((p for p in (os.path.join(d, f), os.path.join(d, f[:-4])) if os.path.isfile(p)), None)
          if fp:
            files[os.path.basename(fp)] = os.path.getsize(fp)
  except OSError:
    pass
  return {"segs": sorted(segs), "vsegs": sorted(vsegs), "files": files}


def _speed_limit(sp):
  try:
    r = sp.speedLimit.resolver
    return r.speedLimit if r.speedLimitValid and 0 < r.speedLimit < 60 else None
  except Exception:
    return None


def parse(fp: str) -> dict:
  rows: dict[str, list] = {c: [] for c in COLS}
  t0 = None
  enabled = mads = lat_active = False
  torque = 0.0
  curv = dcurv = 0.0
  lead = None  # (t, dRel, vLead, yRel)
  calib = None  # (rpy, height)
  dev = sensor = ""
  mdl: list[list] = []
  sl = (None, -1e9)
  events = sorted(_read_qlog(fp), key=lambda e: e.logMonoTime)
  for e in events:
    w = e.which()
    t = e.logMonoTime / 1e9
    if w == "selfdriveState":
      enabled = e.selfdriveState.enabled
    elif w == "selfdriveStateSP":
      mads = e.selfdriveStateSP.mads.enabled
    elif w == "carControl":
      lat_active, torque = e.carControl.latActive, e.carControl.actuators.torque
    elif w == "controlsState":
      curv, dcurv = e.controlsState.curvature, e.controlsState.desiredCurvature
    elif w == "radarState":
      l1 = e.radarState.leadOne
      lead = (t, l1.dRel, l1.vLead, l1.yRel) if l1.present else None
    elif w == "extrinsicsCalibration":
      c = e.extrinsicsCalibration
      if str(c.calStatus) == "calibrated" and len(c.rpyCalib) == 3:
        calib = (list(c.rpyCalib), c.height[0] if len(c.height) else 1.22)
    elif w == "deviceState" and not dev:
      dev = str(e.deviceState.deviceType)
    elif w == "narrowRoadCameraState" and not sensor:
      sensor = str(e.narrowRoadCameraState.sensor)
    elif w == "drivingModelData" and t0 is not None:
      p, m = e.drivingModelData.path, e.drivingModelData.laneLineMeta
      if len(p.xCoefficients) == len(p.yCoefficients) == len(p.zCoefficients) == 5:
        mdl.append([round(t - t0, 2), *[round(x, 5) for x in (*p.xCoefficients, *p.yCoefficients, *p.zCoefficients)],
                    round(m.leftY, 2), round(m.rightY, 2), round(m.leftProb, 2), round(m.rightProb, 2)])
    elif w == "longitudinalPlanSP":
      sl = (_speed_limit(e.longitudinalPlanSP), t)
    elif w == "carState":
      cs = e.carState
      if t0 is None:
        t0 = t
      v = max(0.0, cs.vEgo)
      vc = cs.vCruise / 3.6 if 0 < cs.vCruise < 250 else None
      st = 2 if lat_active else 1 if (enabled or mads) else 0
      fresh_lead = lead if lead and t - lead[0] <= LEAD_STALE_S else None
      fresh_sl = sl[0] if t - sl[1] <= SLOW_STALE_S else None
      for c, x in zip(COLS, (round(t - t0, 2), round(v, 2), None if vc is None else round(vc, 2), round(cs.steeringAngleDeg, 1),
                             round(cs.steeringTorque), round(torque * 100) if lat_active else 0, st,
                             round(dcurv * v * v, 2), round(curv * v * v, 2), (1 if cs.gasPressed else 0) | (2 if cs.brakePressed else 0),
                             None if fresh_lead is None else round(fresh_lead[1], 1), None if fresh_lead is None else round(fresh_lead[2], 1),
                             None if fresh_lead is None else round(fresh_lead[3], 1),
                             None if fresh_sl is None else round(fresh_sl, 2)), strict=True):
        rows[c].append(x)
  return {"cols": rows, "cam": _cam(dev, sensor, calib), "mdl": mdl}


def _cam(dev: str, sensor: str, calib) -> dict | None:
  """Car space (calibrated frame, m) -> 0..1 across/down the road camera picture, as the openpilot UI projects its path."""
  if calib is None:
    return None
  import numpy as np
  from openpilot.common.transformations.camera import DEVICE_CAMERAS, view_frame_from_device_frame
  from openpilot.common.transformations.orientation import rot_from_euler
  cam = DEVICE_CAMERAS.get((dev, sensor)) or DEVICE_CAMERAS.get(("unknown", sensor))
  if cam is None:
    return None
  nr = cam.narrow_road
  m = np.diag([1 / nr.width, 1 / nr.height, 1.0]) @ nr.intrinsics @ view_frame_from_device_frame @ rot_from_euler(calib[0])
  return {"m": [round(float(x), 6) for x in m.flatten()], "h": round(calib[1], 3)}


def _remember(key, data: dict) -> dict:
  with _lock:
    _cache[key] = data
    while len(_cache) > CACHE_SEGS:
      _cache.popitem(last=False)
  return data


def remote_segment(key: tuple, url: str, route: str, seg: int) -> dict | None:
  """Driving data of a segment that is only in the cloud: its qlog through the signed link the server gave the C4 (never one from the phone)."""
  import requests
  import tempfile
  with _lock:
    if key in _cache:
      _cache.move_to_end(key)
      return _cache[key]
  try:
    with requests.get(url, stream=True, timeout=15) as r, tempfile.NamedTemporaryFile(suffix=".zst") as f:
      if r.status_code != 200:
        return None
      n = 0
      for chunk in r.iter_content(65536):
        n += len(chunk)
        if n > REMOTE_MAX_BYTES:
          return None
        f.write(chunk)
      f.flush()
      data = parse(f.name)
      return _remember(key, {"route": route, "seg": seg, **data}) if data["cols"]["t"] else None
  except Exception:
    return None


def segment(root: str, route: str, seg: int) -> dict | None:
  """Driving data of route--seg from the C4's log folder, or None when it has no readable qlog."""
  from openpilot.system.loggerd import konik_queue
  if not konik_queue.valid_route(route) or not isinstance(seg, int) or not 0 <= seg < 10000:
    return None
  res = konik_queue.resolve_recording(root, f"{route}--{seg}/qlog.zst", allow_locked=True)
  if not res:
    return None
  fp = res[1]
  try:
    st = os.stat(fp)
  except OSError:
    return None
  key = (fp, st.st_size, st.st_mtime_ns)
  with _lock:
    if key in _cache:
      _cache.move_to_end(key)
      return _cache[key]
  try:
    data = parse(fp)
  except Exception:
    return None
  return _remember(key, {"route": route, "seg": seg, **data}) if data["cols"]["t"] else None


def _merc(lat, lng):
  sn = math.sin(math.radians(max(-85.0, min(85.0, lat))))
  return (lng + 180) / 360, 0.5 - math.log((1 + sn) / (1 - sn)) / (4 * math.pi)


def map_view(path: list, w: int = MAP_W, h: int = MAP_H) -> dict | None:
  """Center and zoom (512 px web-mercator tiles, as Mapbox static images use) that fit the whole drive with a margin."""
  pts = [_merc(p[2], p[3]) for p in path]
  if not pts:
    return None
  xs, ys = [p[0] for p in pts], [p[1] for p in pts]
  dx, dy = max(xs) - min(xs), max(ys) - min(ys)
  fit = min((w * 0.8) / (512 * dx) if dx > 0 else 1e9, (h * 0.8) / (512 * dy) if dy > 0 else 1e9)
  zoom = round(max(1.0, min(16.0, math.log2(fit))), 2)
  cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
  lat = math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * cy))))
  return {"lat": round(lat, 6), "lng": round(cx * 360 - 180, 6), "zoom": zoom, "w": w, "h": h}
