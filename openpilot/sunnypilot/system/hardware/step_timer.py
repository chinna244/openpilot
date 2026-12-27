"""Names the step hardware_thread froze in. A freeze of a few seconds stops deviceState, which raises commIssue and ends
the engagement (route 0000007b, t+367 and t+739), and the logs could not say where it was or if the storage was slow."""
import resource
import time

from openpilot.common.swaglog import cloudlog

SLOW_S = 0.5
SLOW_LOOP_S = 1.5   # a full loop runs every 0.5 s
DISK_STAT = "/sys/block/sda/stat"
SCHED_STAT = "/proc/thread-self/schedstat"


def _numbers(path: str) -> list[int]:
  try:
    with open(path) as f:
      return [int(x) for x in f.read().split()]
  except (OSError, ValueError):
    return []


def disk_counters() -> dict[str, int]:
  disk = _numbers(DISK_STAT)     # kernel Documentation/block/stat.txt
  if len(disk) < 11:
    return {}
  return {"reads": disk[0], "read_ms": disk[3], "writes": disk[4], "write_ms": disk[7], "busy_ms": disk[9], "queue_ms": disk[10]}


class StepTimer:
  """mark(name) after each step, end() once per full loop. A step over SLOW_S is logged, or the whole loop when it took
  over SLOW_LOOP_S besides such steps. The counters are the change since the last end(), so they cover the slow step and
  at most one loop before it."""

  def __init__(self) -> None:
    self.last = self.base_t = time.monotonic()
    self.base = self._counters()
    self.logged_s = 0.

  @staticmethod
  def _counters() -> dict[str, int]:
    out = disk_counters()
    sched = _numbers(SCHED_STAT)   # ns on a core, ns ready but waiting for one
    if len(sched) >= 2:
      out.update(run_ms=sched[0] // 1000000, cpu_wait_ms=sched[1] // 1000000)
    out["major_faults"] = resource.getrusage(resource.RUSAGE_THREAD).ru_majflt if hasattr(resource, "RUSAGE_THREAD") else 0
    return out

  def _log(self, step: str, took: float) -> None:
    counters = {k: v - self.base[k] for k, v in self._counters().items() if k in self.base}
    cloudlog.event("hardwared slow step", step=step, took_s=round(took, 2), counted_s=round(self.last - self.base_t, 2), **counters, error=True)
    self.logged_s += took

  def mark(self, step: str) -> None:
    now = time.monotonic()
    took, self.last = now - self.last, now
    if took > SLOW_S:
      self._log(step, took)
      self.last = time.monotonic()

  def end(self) -> None:
    base = self._counters()
    self.mark("step timer")
    if self.last - self.base_t - self.logged_s > SLOW_LOOP_S:
      self._log("whole loop", self.last - self.base_t)
    self.base, self.base_t, self.logged_s = base, self.last, 0.
