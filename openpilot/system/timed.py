#!/usr/bin/env python3
import datetime
import fcntl
import json
import math
import os
import re
import subprocess
import threading
import time
from typing import NoReturn

import openpilot.cereal.messaging as messaging
from openpilot.common.serial import Serial
from openpilot.common.time_helpers import min_date, MAX_DATE, system_time_valid
from openpilot.common.swaglog import cloudlog
from openpilot.common.params import Params
from openpilot.common.gps import get_gps_location_service

MODEM_STATE_PATH = "/dev/shm/modem"  # written by the AGNOS modem daemon
AT_PORT = "/dev/modem_at0"
AT_LOCK = "/dev/shm/modem.lock"  # shared with the AGNOS modem daemon, qcomgpsd and LPA
NITZ_POLL_INTERVAL = 10.0
NTP_SYNCED_PATH = "/run/systemd/timesync/synchronized"  # created by systemd-timesyncd after its first sync
MAX_CELLULAR_SAMPLE_AGE = 120.0
GPS_TIME_MAX_AGE = 2.0

# AT+QLTS=1: "YYYY/MM/DD,HH:MM:SS±TZ,DST"; the timestamp is already UTC, ±TZ/DST are only the local offset
_QLTS_RE = re.compile(r'^"?(\d+)/(\d+)/(\d+),(\d+):(\d+):(\d+)[+-]\d+,\d+"?$')


def set_time(new_time) -> bool:
  diff = datetime.datetime.now(datetime.UTC).replace(tzinfo=None) - new_time
  if abs(diff) < datetime.timedelta(seconds=10):
    cloudlog.debug(f"Time diff too small: {diff}")
    return True

  cloudlog.debug(f"Setting time to {new_time}")
  try:
    subprocess.run(f"TZ=UTC date -s '{new_time}'", shell=True, check=True)
    return True
  except subprocess.CalledProcessError:
    cloudlog.exception("timed.failed_setting_time")
    return False


def gps_time_if_valid(gps, updated: bool, age_s: float) -> datetime.datetime | None:
  if not updated or age_s > GPS_TIME_MAX_AGE:
    return None
  if not getattr(gps, "hasFix", False):
    return None
  gps_time = datetime.datetime.fromtimestamp(gps.unixTimestampMillis / 1000., datetime.UTC).replace(tzinfo=None)
  if gps_time < min_date() or gps_time > MAX_DATE:
    return None
  return gps_time


def parse_cellular_time(state: dict, now_mono: float | None = None) -> datetime.datetime | None:
  raw = state.get("network_time_utc") or ""
  if not isinstance(raw, str) or not raw:
    return None
  try:
    sample = datetime.datetime.strptime(raw, "%Y-%m-%dT%H:%M:%SZ")
  except ValueError:
    return None

  mono = state.get("network_time_monotonic")
  if isinstance(mono, bool) or not isinstance(mono, (int, float)) or not math.isfinite(mono):
    return None

  now = time.monotonic() if now_mono is None else now_mono
  age = now - float(mono)
  if age < 0 or age > MAX_CELLULAR_SAMPLE_AGE:
    return None

  cellular_time = sample + datetime.timedelta(seconds=age)
  if cellular_time < min_date() or cellular_time > MAX_DATE:
    return None
  return cellular_time


def parse_qlts_utc(value: str | None) -> str | None:
  """Parse an AT+QLTS=1 payload ("YYYY/MM/DD,HH:MM:SS±TZ,DST", already UTC) into ISO-8601 UTC."""
  if not isinstance(value, str) or not value:
    return None
  m = _QLTS_RE.match(value.strip())
  if not m:
    return None
  try:
    dt = datetime.datetime(*(int(x) for x in m.groups()))
  except ValueError:
    return None
  # unsynced modems report placeholders like 2070/01/01; parse_cellular_time also range-checks
  if dt < min_date() or dt > MAX_DATE:
    return None
  return dt.strftime("%Y-%m-%dT%H:%M:%SZ")


def modem_registered(path: str = MODEM_STATE_PATH) -> bool:
  """True when the AGNOS modem daemon reports home/roaming registration (NITZ is only valid then)."""
  try:
    with open(path) as f:
      state = json.load(f)
  except (OSError, ValueError):
    return False
  return isinstance(state, dict) and state.get("registration") in ("home", "roaming")


def query_qlts(port: str = AT_PORT, lock: str = AT_LOCK) -> str | None:
  """Send AT+QLTS=1 if the shared AT lock is free. Never waits for the modem daemon."""
  fd = os.open(lock, os.O_CREAT | os.O_RDWR, 0o666)
  try:
    try:
      fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
      return None
    with Serial(port, baudrate=115200, timeout=2) as ser:
      ser.reset_input_buffer()
      ser.write(b"AT+QLTS=1\r")
      value = None
      while True:
        raw = ser.readline()
        if not raw:
          return None
        line = raw.decode('utf-8', errors='replace').strip()
        if line.startswith("+QLTS:"):
          value = line.split(":", 1)[1].strip()
        elif line == "OK":
          return value
        elif line == "ERROR" or line.startswith("+CME ERROR"):
          return None
  finally:
    os.close(fd)


class CellularTimeSampler:
  """Background NITZ poller so a slow or busy modem never delays the clocks publish loop."""
  def __init__(self, registered_fn=modem_registered, query_fn=query_qlts, interval: float = NITZ_POLL_INTERVAL):
    self._registered_fn = registered_fn
    self._query_fn = query_fn
    self._interval = interval
    self._lock = threading.Lock()
    self._sample: dict = {}
    self._stop = threading.Event()

  def poll_once(self) -> None:
    if not self._registered_fn():
      return
    try:
      utc = parse_qlts_utc(self._query_fn())
    except Exception:
      cloudlog.exception("timed.nitz_query_failed")
      return
    if utc is not None:
      with self._lock:
        self._sample = {"network_time_utc": utc, "network_time_monotonic": time.monotonic()}

  def _run(self) -> None:
    while not self._stop.is_set():
      self.poll_once()
      self._stop.wait(self._interval)

  def start(self) -> None:
    threading.Thread(target=self._run, daemon=True, name="timed-nitz").start()

  def stop(self) -> None:
    self._stop.set()

  def read(self, now_mono: float | None = None) -> datetime.datetime | None:
    with self._lock:
      sample = dict(self._sample)
    return parse_cellular_time(sample, now_mono=now_mono)


def apply_clock_sources(gps_time: datetime.datetime | None, cellular_time: datetime.datetime | None,
                       cellular_applied: bool = False, set_time_fn=set_time) -> tuple[bool, bool]:
  """Apply GPS if present, otherwise one-shot cellular NITZ.

  Returns (gps_used, cellular_applied). Cellular NITZ is an initial/boot source only;
  after the first processed sample it is not applied again in this process.
  """
  if gps_time is not None:
    set_time_fn(gps_time)
    return True, True  # GPS is more accurate; never let a later NITZ sample step it back
  if cellular_time is not None and not cellular_applied:
    return False, bool(set_time_fn(cellular_time))
  return False, cellular_applied


def main() -> NoReturn:
  """
    timed has two responsibilities:
    - getting the current time from GPS and cellular network (NITZ)
    - publishing the time in the logs

    AGNOS will also use NTP to update the time.
  """

  params = Params()
  gps_location_service = get_gps_location_service(params)

  pm = messaging.PubMaster(['clocks'])
  sm = messaging.SubMaster([gps_location_service])
  cellular_initial_time_applied = False
  sampler = CellularTimeSampler()
  if os.path.exists(AT_PORT):
    sampler.start()
  while True:
    sm.update(1000)

    msg = messaging.new_message('clocks')
    msg.valid = system_time_valid()
    msg.clocks.wallTimeNanos = time.time_ns()
    pm.send('clocks', msg)

    gps = sm[gps_location_service]
    gps_age = time.monotonic() - sm.logMonoTime[gps_location_service] / 1e9
    gps_time = gps_time_if_valid(gps, sm.updated[gps_location_service], gps_age)
    if os.path.exists(NTP_SYNCED_PATH):
      cellular_initial_time_applied = True  # NTP already set the clock; NITZ is coarser
    gps_used, cellular_initial_time_applied = apply_clock_sources(
      gps_time, sampler.read(), cellular_initial_time_applied)
    if cellular_initial_time_applied:
      sampler.stop()  # NITZ is a one-shot boot source
    if gps_used:
      time.sleep(10)

if __name__ == "__main__":
  main()
