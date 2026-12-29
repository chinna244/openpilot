#!/usr/bin/env python3
"""
Runs parked: looks at each finished drive's log once and keeps the wheel of every tire up to date (tire_rotation.py). The
drive itself is not touched. Each log is read in a process of its own at the lowest priority, so nothing stays in memory.
"""
import multiprocessing
import os
import re
import time

import numpy as np

from openpilot.common.hardware.hw import Paths
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.car import tire_rotation
from openpilot.sunnypilot.selfdrive.car.tire_pressure import RESTART, ROTATION_PARAM
from openpilot.sunnypilot.selfdrive.car.tpms_read import BUS, DIDS, RX_ADDR, TEMP_DIDS, parse_reply, to_celsius, to_psi

WHEEL_SPEEDS = 0x215   # FL FR RL RR, 0.01 kph from -100
NEW_ROUTES = 10        # only the last drives on the device
MAX_SEGMENTS = 20      # the tires are warm by then
SEEN = 40
SETTLE_S = 60.0        # after parking, the log is still being closed
POLL_S = 60.0
READ_TIMEOUT_S = 1200.0
SEGMENT = re.compile(r"^([0-9a-f]{8}--[0-9a-f]{10})--(\d+)$")


def on_device(root: str) -> list[str]:
  """Every route with a segment here, the one being recorded too, oldest first."""
  found: dict[str, float] = {}
  for entry in os.scandir(root):
    if m := SEGMENT.match(entry.name):
      found[m[1]] = max(found.get(m[1], 0.0), entry.stat().st_mtime)
  return sorted(found, key=found.__getitem__)


def routes(root: str) -> list[tuple[str, list[str]]]:
  """[(route, its rlogs in order)] of the finished drives, oldest first."""
  found: dict[str, dict[int, str]] = {}
  for entry in os.scandir(root):
    m = SEGMENT.match(entry.name)
    if m and entry.is_dir(follow_symlinks=False):
      found.setdefault(m[1], {})[int(m[2])] = entry.path
  out = []
  for route, segments in found.items():
    names = {n: os.listdir(p) for n, p in segments.items()}
    if any(f.endswith(".lock") for files in names.values() for f in files):
      continue
    logs = [os.path.join(segments[n], f) for n in sorted(segments) for f in ("rlog.zst", "rlog") if f in names[n]]
    if logs:
      out.append((max(os.stat(p).st_mtime for p in logs), route, logs[:MAX_SEGMENTS]))
  return [(route, logs) for _, route, logs in sorted(out)]


def read_drive(logs: list[str]) -> dict:
  from openpilot.tools.lib.logreader import LogReader
  t, speeds, t_cs, steer, accel = [], [], [], [], []
  tires: dict[int, list[tuple[float, float]]] = {did: [] for did in DIDS + TEMP_DIDS}
  for path in logs:
    for msg in LogReader(path):
      which = msg.which()
      now = msg.logMonoTime * 1e-9
      if which == "carState":
        t_cs.append(now)
        steer.append(msg.carState.steeringAngleDeg)
        accel.append(msg.carState.aEgo)
      elif which == "can":
        for frame in msg.can:
          if frame.src != BUS:
            continue
          if frame.address == WHEEL_SPEEDS and len(frame.dat) == 8:
            t.append(now)
            speeds.append(np.frombuffer(frame.dat, ">u2") * 0.01 - 100.0)
          elif frame.address == RX_ADDR:
            for did, readings in tires.items():
              reply = parse_reply(frame.dat, did)
              value = to_psi(reply) if did in DIDS else to_celsius(reply)
              if value is not None and reply[1] != 0:
                readings.append((now, float(value)))
  return tire_rotation.summarize(t, speeds, t_cs, steer, accel, [tires[d] for d in DIDS], [tires[d] for d in TEMP_DIDS])


def _read_to(logs: list[str], conn) -> None:
  os.nice(19)
  conn.send(read_drive(logs))


def read_apart(logs: list[str]) -> dict | None:
  """read_drive in its own process; None when it fails or hangs."""
  ctx = multiprocessing.get_context("spawn")
  ours, theirs = ctx.Pipe(duplex=False)
  worker = ctx.Process(target=_read_to, args=(logs, theirs), daemon=True)
  worker.start()
  theirs.close()
  try:
    return ours.recv() if ours.poll(READ_TIMEOUT_S) else None
  except EOFError:
    return None
  finally:
    worker.kill()
    worker.join()


def check(params: Params, root: str, read=read_apart) -> int:
  """Look at the drives not seen yet, saving after each one. Returns how many."""
  saved = params.get(ROTATION_PARAM)
  state = tire_rotation.new_state(saved)
  if isinstance(saved, dict) and saved.get(RESTART):  # the driver swapped two tires: what was driven before says nothing about now
    state["seen"] = on_device(root)[-SEEN:]
    params.put(ROTATION_PARAM, state, block=True)
  new = [(route, logs) for route, logs in routes(root)[-NEW_ROUTES:] if route not in state["seen"]]
  for n, (route, logs) in enumerate(new):
    drive = read(logs)
    saved = params.get(ROTATION_PARAM)  # the driver may have set a side in the app meanwhile
    if isinstance(saved, dict) and saved.get(RESTART):  # or swapped two tires on the C4: the next check starts over
      return n
    state = tire_rotation.new_state(saved)
    before = state["order"]
    if drive is not None and any(x is not None for x in drive.values()):
      try:
        state = tire_rotation.update(state, {"route": route, **drive})
      except Exception:  # a damaged saved state: keep the wheels, start over with the rest
        cloudlog.exception("tire_rotationd state")
        state = tire_rotation.new_state({"order": state["order"]}) | {"seen": state["seen"]}
    state["seen"] = [*state["seen"], route][-SEEN:]
    params.put(ROTATION_PARAM, state, block=True)
    cloudlog.event("tire_rotation", route=route, drive=drive, order=state["order"], changed=state["order"] != before, proven=state["proven"])
  return len(new)


def is_read_car(params: Params) -> bool:
  from opendbc.car.structs import car
  cp = params.get("CarParamsPersistent")
  if not cp:
    return False
  with car.CarParams.from_bytes(cp) as CP:
    return CP.carFingerprint == "MAZDA_CX5_2022"


def main():
  params = Params()
  time.sleep(SETTLE_S)
  while True:
    try:
      if is_read_car(params):
        check(params, Paths.log_root())
    except Exception:
      cloudlog.exception("tire_rotationd")
    time.sleep(POLL_S)


if __name__ == "__main__":
  main()
