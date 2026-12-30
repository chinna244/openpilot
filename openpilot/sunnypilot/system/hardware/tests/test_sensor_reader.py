import queue
import threading
import time
from itertools import pairwise

import pytest

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.cereal.messaging import FrequencyTracker
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.hardware.base import ThermalConfig, ThermalZone
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.realtime import DT_HW
from openpilot.sunnypilot.system.hardware import sensor_reader, step_timer
from openpilot.sunnypilot.system.hardware.sensor_reader import FAN_AGE_S, MAX_AGE_S, Reading, SensorReader
from openpilot.system.hardware import hardwared


class Zone(ThermalZone):
  """A sensor that reads 50 C, waits on hold() first, or fails."""
  def __init__(self, name):
    super().__init__(name)
    self.value = 50.
    self.free = threading.Event()
    self.free.set()
    self.waiting = threading.Event()
    self.error = None

  def read(self):
    if not self.free.is_set():
      self.waiting.set()
      self.free.wait(30)
    if self.error is not None:
      raise self.error
    return self.value


@pytest.fixture
def rig(monkeypatch):
  events = []
  monkeypatch.setattr(step_timer.cloudlog, "event", lambda name, **kw: events.append((name, kw)))
  end, gnss = threading.Event(), Zone("gnss")
  config = ThermalConfig(cpu=[Zone("cpu")] * 8, gpu=[Zone("gpu")], pmic=[Zone("pmic")], memory=Zone("mem"), gnss=gnss)
  with OpenpilotPrefix():
    yield config, gnss, end, events
    end.set()
    gnss.free.set()


def wait_for(cond, timeout=5.):
  end = time.monotonic() + timeout
  while not cond():
    assert time.monotonic() < end, "timed out"
    time.sleep(0.01)


def test_a_frozen_sensor_keeps_the_last_values_and_is_named(rig):
  config, gnss, end, events = rig
  reader = SensorReader(config, end)
  reader.start()
  gnss.free.clear()
  assert gnss.waiting.wait(5)
  frozen = reader.latest
  assert frozen.temps["gnssTempC"] == 50.
  time.sleep(step_timer.SLOW_S + 0.1)
  assert reader.latest is frozen
  gnss.value = 60.
  gnss.free.set()
  wait_for(lambda: reader.latest.temps["gnssTempC"] == 60.)
  assert [kw["step"] for _, kw in events] == ["gnss temperature"]


def test_a_failed_read_does_not_end_the_thread(rig, monkeypatch):
  config, gnss, end, _ = rig
  logged = []
  monkeypatch.setattr(sensor_reader.cloudlog, "exception", lambda *a: logged.append(a))
  reader = SensorReader(config, end)
  reader.start()
  gnss.error = OSError("I/O error")
  wait_for(lambda: logged)
  before = reader.latest
  time.sleep(3 * DT_HW)
  assert reader.latest is before   # it ages, so deviceState turns invalid
  assert len(logged) == 1
  gnss.error, gnss.value = None, 61.
  wait_for(lambda: reader.latest.temps["gnssTempC"] == 61.)


def test_stale_only_past_the_age_limit(monkeypatch):
  monkeypatch.setattr(sensor_reader.time, "monotonic", lambda: 100.)
  assert not SensorReader.is_stale(Reading(100. - MAX_AGE_S, {}, 0., 0.))
  assert SensorReader.is_stale(Reading(100. - MAX_AGE_S - 0.1, {}, 0., 0.))
  assert not SensorReader.needs_fan(Reading(100. - FAN_AGE_S, {}, 0., 0.))
  assert SensorReader.needs_fan(Reading(100. - FAN_AGE_S - 0.1, {}, 0., 0.))


FREEZE_T = 3.


def drive_loop(rig, monkeypatch, freeze_s, run_s, ignition=False):
  """The real hardware_thread on 10 Hz pandaStates. The sensor freezes at FREEZE_T. Returns (time since the start, message)
  of each deviceState."""
  config, gnss, end, _ = rig
  monkeypatch.setattr(hardwared.HARDWARE, "get_thermal_config", lambda: config, raising=False)
  thread = threading.Thread(target=hardwared.hardware_thread, args=(end, queue.Queue(maxsize=1)), daemon=True)
  pm = messaging.PubMaster(["pandaStates"])
  sock = messaging.sub_sock("deviceState", conflate=False)
  thread.start()
  out, t0 = [], time.monotonic()
  while (t := time.monotonic() - t0) < run_s:
    if t > FREEZE_T + freeze_s:
      gnss.free.set()
    elif t > FREEZE_T:
      gnss.free.clear()
    msg = messaging.new_message("pandaStates", 1)
    msg.pandaStates[0].pandaType = log.PandaState.PandaType.cuatro
    msg.pandaStates[0].ignitionLine = ignition
    pm.send("pandaStates", msg)
    time.sleep(1. / SERVICE_LIST["pandaStates"].frequency)
    out += [(time.monotonic() - t0, m) for m in messaging.drain_sock(sock)]
  assert thread.is_alive()
  end.set()
  thread.join(5)
  assert not thread.is_alive()
  return out


def test_device_state_keeps_its_rate_through_a_freeze(rig, monkeypatch):
  out = drive_loop(rig, monkeypatch, freeze_s=3.2, run_s=8.5)
  assert rig[1].waiting.is_set()
  assert len(out) >= 5
  tracker = FrequencyTracker(SERVICE_LIST["deviceState"].frequency, 100., False)
  for t, m in out:
    tracker.record_recv_time(t)
    assert m.valid
    if t > FREEZE_T:   # the first intervals are the start-up
      assert tracker.valid   # what raises commIssueAvgFreq
  assert max(b - a for (a, _), (b, _) in pairwise(out)) < 3 * DT_HW


def test_a_long_freeze_runs_the_fan_and_keeps_device_state_valid(rig, monkeypatch):
  """Route 00000092, t+504: 7.7 s in the power draw made deviceState invalid, and commIssue dropped cruise and MADS."""
  out = drive_loop(rig, monkeypatch, freeze_s=7.7, run_s=13., ignition=True)
  assert rig[1].waiting.is_set()
  assert all(m.valid for _, m in out)
  assert max(b - a for (a, _), (b, _) in pairwise(out)) < 3 * DT_HW
  fan = [(t, m.deviceState.fanSpeedPercentDesired) for t, m in out]
  assert all(f < 100 for t, f in fan if t < FREEZE_T + FAN_AGE_S - 2 * DT_HW)
  assert all(f == 100 for t, f in fan if FREEZE_T + FAN_AGE_S + 2 * DT_HW < t < FREEZE_T + 7.7)
  assert fan[-1][1] < 100


def test_a_sensor_that_stays_frozen_invalidates_device_state_and_runs_the_fan(rig, monkeypatch):
  monkeypatch.setattr(sensor_reader, "FAN_AGE_S", 1.)
  monkeypatch.setattr(sensor_reader, "MAX_AGE_S", 1.5)
  out = drive_loop(rig, monkeypatch, freeze_s=3., run_s=8., ignition=True)
  invalid = [m for _, m in out if not m.valid]
  assert out[0][1].valid and invalid and out[-1][1].valid
  assert all(m.deviceState.fanSpeedPercentDesired == 100 for m in invalid)
  assert out[-1][1].deviceState.fanSpeedPercentDesired < 100


def test_a_parked_device_does_not_run_the_fan_on_a_frozen_sensor(rig, monkeypatch):
  monkeypatch.setattr(sensor_reader, "FAN_AGE_S", 0.5)
  monkeypatch.setattr(sensor_reader, "MAX_AGE_S", 1.)
  invalid = [m for _, m in drive_loop(rig, monkeypatch, freeze_s=3., run_s=6.) if not m.valid]
  assert invalid and all(m.deviceState.fanSpeedPercentDesired < 100 for m in invalid)


def test_a_hot_reading_still_raises_the_thermal_status(rig, monkeypatch):
  memory = rig[0].memory
  heat = threading.Timer(1.5, lambda: setattr(memory, "value", 400.))
  heat.start()
  out = drive_loop(rig, monkeypatch, freeze_s=0., run_s=5.)
  assert out[0][1].deviceState.thermalStatus == log.DeviceState.ThermalStatus.ok
  assert out[-1][1].deviceState.thermalStatus == log.DeviceState.ThermalStatus.critical
