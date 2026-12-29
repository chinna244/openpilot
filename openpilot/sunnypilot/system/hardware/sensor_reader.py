"""Reads the temperatures and the power draw in a thread of its own. A read can freeze for seconds with the disk and the
CPU idle, and deviceState waited with it: over 3 s of that raised commIssueAvgFreq (route 0000008d, t+320)."""
import threading
import time
from typing import NamedTuple

from openpilot.common.hardware import HARDWARE
from openpilot.common.realtime import DT_HW
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.system.hardware.step_timer import StepTimer

MAX_AGE_S = 5.   # as long as deviceState may stay away before commIssue (10 periods). The longest freeze seen was 2.6 s


class Reading(NamedTuple):
  t: float   # when the read began: no value in it is older
  temps: dict
  power_draw_w: float
  som_power_draw_w: float


class SensorReader:
  def __init__(self, thermal_config, end_event: threading.Event) -> None:
    self.thermal_config = thermal_config
    self.end_event = end_event
    self.latest = self._read()   # the first one is waited for, there is nothing to send before it
    self.thread = threading.Thread(target=self._run, daemon=True)

  def start(self) -> None:
    self.thread.start()

  def _read(self) -> Reading:
    t = time.monotonic()
    steps = StepTimer()   # names the sensor that froze
    temps = self.thermal_config.get_msg(steps.mark)
    power_draw = HARDWARE.get_current_power_draw()
    steps.mark("power draw")
    som_power_draw = HARDWARE.get_som_power_draw()
    steps.mark("som power draw")
    return Reading(t, temps, power_draw, som_power_draw)

  def _run(self) -> None:
    failing = False
    while not self.end_event.wait(DT_HW):
      try:
        self.latest = self._read()
        failing = False
      except Exception:
        if not failing:   # once per failure, not at 2 Hz for as long as it lasts
          cloudlog.exception("Error reading the hardware sensors")
        failing = True

  @staticmethod
  def is_stale(reading: Reading) -> bool:
    return time.monotonic() - reading.t > MAX_AGE_S
