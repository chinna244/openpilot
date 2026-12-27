import inspect
import signal
from types import SimpleNamespace

import pytest

from openpilot.sunnypilot.selfdrive.car.tests.fakes import FakeClock
from openpilot.sunnypilot.system.hardware import storage_log
from openpilot.sunnypilot.system.hardware.storage_log import EVERY_S, HEARTBEAT_S, StorageLog, parse_max_us, parse_queries

# from the C4
QUERIES = """The following table shows how many TIMES each IDN was sent to device for each QUERY OPCODE:
QUERY_OPCODE_NOP:
QUERY_OPCODE_READ_ATTR:       IDN 0x05: 1,\tIDN 0x0A: 1,\tIDN 0x0E: 1,\t
QUERY_OPCODE_SET_FLAG:        IDN 0x01: 1,\tIDN 0x04: 1,\t
QUERY_OPCODE_CLEAR_FLAG:      IDN 0x04: 1,\t
"""
REQUESTS = """\tAll        Write      Read       Read(urg)  Write(urg) Flush
Min:\t24         67         24         0          0          30
Max:\t11556      11556      5967       0          0          7315
Avg.:\t932        1346       747        0          0          275
Count:\t90537      36459      41865      0          0          11946
"""
QUIET = {"reads": 0, "read_ms": 0, "writes": 0, "write_ms": 0, "busy_ms": 0, "queue_ms": 0}


def test_the_chip_s_tables():
  assert parse_queries(QUERIES) == {"READ_ATTR 0x05": 1, "READ_ATTR 0x0A": 1, "READ_ATTR 0x0E": 1,
                                    "SET_FLAG 0x01": 1, "SET_FLAG 0x04": 1, "CLEAR_FLAG 0x04": 1}
  assert parse_max_us(REQUESTS) == {"All": 11556, "Write": 11556, "Read": 5967, "Read(urg)": 0, "Write(urg)": 0, "Flush": 7315}


@pytest.mark.parametrize("text", ["", "\n", "garbage", "Max:\n", "cat: No such file or directory\n"])
def test_other_text_is_nothing(text):
  assert parse_queries(text) == {} and parse_max_us(text) == {}


@pytest.fixture
def rig(monkeypatch):
  clock, events = FakeClock(), []
  chip, disk = [{"SET_FLAG 0x04": 1}, {"Write": 11556}], dict(QUIET, writes=100, write_ms=100)
  monkeypatch.setattr(storage_log.time, "monotonic", clock)
  monkeypatch.setattr(storage_log.cloudlog, "event", lambda name, **kw: events.append((name, kw)))
  monkeypatch.setattr(storage_log, "read_chip", lambda: (dict(chip[0]), dict(chip[1])))
  monkeypatch.setattr(storage_log, "disk_counters", lambda: dict(disk))
  log = StorageLog()

  def step():
    clock.t += EVERY_S
    events.clear()
    log.step()
    return [kw for _, kw in events]
  return step, chip, disk


def test_first_then_only_changes(rig):
  step, chip, disk = rig
  first = step()
  assert len(first) == 1 and first[0]["first"] and first[0]["write_ms"] == 0
  disk["writes"] += 1000
  disk["write_ms"] += 600
  assert step() == []
  chip[0]["SET_FLAG 0x04"] = 2
  assert [e["asked"] for e in step()] == [{"SET_FLAG 0x04": 1}]
  chip[1]["Write"] = 4_000_000
  assert [e["max_us"] for e in step()] == [{"Write": 4_000_000}]
  assert step() == []


def test_a_stall_is_logged_each_time(rig):
  step, _, disk = rig
  step()
  for _ in range(2):
    disk["writes"] += 7
    disk["write_ms"] += 11190
    assert [(e["writes"], e["write_ms"]) for e in step()] == [(7, 11190)]


def test_a_failed_read_is_no_change(rig):
  step, chip, _ = rig
  step()
  good = [dict(c) for c in chip]
  chip[0], chip[1] = {}, {}
  assert step() == []
  chip[0], chip[1] = good
  assert step() == []


def test_until_a_read_works_the_next_is_the_first(rig):
  step, chip, _ = rig
  good = [dict(c) for c in chip]
  chip[0], chip[1] = {}, {}
  assert step()[0]["first"]
  chip[0], chip[1] = good
  assert step()[0]["first"]
  assert step() == []


def test_both_files_in_one_read(monkeypatch):
  monkeypatch.setattr(storage_log.subprocess, "run", lambda *a, **k: SimpleNamespace(stdout=QUERIES + REQUESTS))
  assert storage_log.read_chip() == (parse_queries(QUERIES), parse_max_us(REQUESTS))
  assert parse_queries(QUERIES + REQUESTS) == parse_queries(QUERIES) and parse_max_us(QUERIES + REQUESTS) == parse_max_us(REQUESTS)


def test_it_may_die_without_a_word():
  from openpilot.selfdrive.selfdrived import selfdrived
  from openpilot.system.manager.process_config import managed_processes
  from openpilot.system.updated.proven import OPTIONAL_PROCS
  assert "storage_log" in managed_processes and "storage_log" in OPTIONAL_PROCS
  assert "'storage_log'" in inspect.getsource(selfdrived.SelfdriveD.__init__)


def test_a_stop_ends_it_in_the_middle_of_a_read(monkeypatch):
  handlers = {}

  def read(self):
    raise SystemExit
  monkeypatch.setattr(storage_log.signal, "signal", handlers.__setitem__)
  monkeypatch.setattr(StorageLog, "step", read)
  with pytest.raises(SystemExit):
    storage_log.main()
  assert handlers == {signal.SIGINT: signal.SIG_DFL}


def test_a_heartbeat(rig):
  step, _, _ = rig
  step()
  assert sum(len(step()) for _ in range(int(HEARTBEAT_S / EVERY_S))) == 1


def test_only_while_driving_with_the_chip(monkeypatch, tmp_path):
  monkeypatch.setattr(storage_log, "UFS", str(tmp_path))
  assert storage_log.should_run(True, None, None) and not storage_log.should_run(False, None, None)
  monkeypatch.setattr(storage_log, "UFS", str(tmp_path / "none"))
  assert not storage_log.should_run(True, None, None)
