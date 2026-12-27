#!/usr/bin/env python3
"""Logs the storage chip's own counters while driving, to tell why writes stall for seconds in the first minutes after
some boots (routes 0000007b, 0000007d): the chip's background clean-up (flag 0x04 set and cleared, attributes 0x05 and 0x0E
read when the chip asks for it), or the kernel's queue. Its own process: reading the counters needs sudo and may stall too."""
import os
import re
import signal
import subprocess
import time

from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.system.hardware.step_timer import disk_counters

STATS = "/sys/kernel/debug/1d84000.ufshc/stats"
UFS = "/sys/devices/platform/soc/1d84000.ufshc"    # the same chip where no root is needed
EVERY_S = 10.
HEARTBEAT_S = 300.
SLOW_WRITE_MS = 50     # the mean over one interval; 0.4-0.6 ms when healthy, 70 ms over the first boot measured with stalls
READ_TIMEOUT_S = 30     # by timeout as root: this process may not kill a root child


def should_run(started: bool, params, CP) -> bool:
  return started and os.path.isdir(UFS)


def parse_queries(text: str) -> dict[str, int]:
  """{"SET_FLAG 0x04": 1, ...} from query_stats."""
  out = {}
  for line in text.splitlines():
    if m := re.match(r"QUERY_OPCODE_(\w+):", line):
      out.update({f"{m[1]} {idn}": int(n) for idn, n in re.findall(r"IDN (0x\w+): (\d+)", line)})
  return out


def parse_max_us(text: str) -> dict[str, int]:
  """{"Write": 11556, ...}, the longest request of each kind since the boot, from req_stats."""
  lines = [line.split() for line in text.splitlines() if line.strip()]
  kinds = next((line for line in lines if line[0] == "All"), [])
  longest = next((line[1:] for line in lines if line[0] == "Max:"), [])
  return {kind: int(us) for kind, us in zip(kinds, longest, strict=False) if us.isdigit()}


def read_chip() -> tuple[dict[str, int], dict[str, int]]:
  try:
    out = subprocess.run(["sudo", "-n", "timeout", "-s", "KILL", str(READ_TIMEOUT_S), "cat", f"{STATS}/query_stats", f"{STATS}/req_stats"],
                         capture_output=True, encoding="utf8").stdout
  except OSError:
    return {}, {}
  return parse_queries(out), parse_max_us(out)


class StorageLog:
  def __init__(self) -> None:
    self.queries: dict[str, int] | None = None
    self.max_us: dict[str, int] = {}
    self.disk: dict[str, int] = {}
    self.logged_t = 0.

  def step(self) -> None:
    t0 = time.monotonic()
    disk = disk_counters()
    queries, max_us = read_chip()
    now = time.monotonic()
    delta = {k: v - self.disk.get(k, v) for k, v in disk.items()}
    first = self.queries is None
    # a failed read is no change
    asked = {k: v - (self.queries or {}).get(k, 0) for k, v in queries.items() if v != (self.queries or {}).get(k, 0)}
    longer = any(v > self.max_us.get(k, 0) for k, v in max_us.items())
    slow = delta.get("write_ms", 0) > SLOW_WRITE_MS * max(delta.get("writes", 0), 1)
    if first or asked or longer or slow or now - self.logged_t >= HEARTBEAT_S:
      cloudlog.event("storage counters", first=first, asked=asked, max_us=max_us, read_s=round(now - t0, 2), **delta)
      self.logged_t = now
    # until a read works the next one is still the first: its totals since the boot are no change
    self.queries, self.max_us, self.disk = queries or self.queries, max_us or self.max_us, disk or self.disk


def main() -> None:
  # nothing to clean up: end at manager's SIGINT also in the middle of a slow read
  signal.signal(signal.SIGINT, signal.SIG_DFL)
  log = StorageLog()
  while True:
    log.step()
    time.sleep(EVERY_S)


if __name__ == "__main__":
  main()
