import pytest

from openpilot.sunnypilot.selfdrive.car.tests.fakes import FakeClock
from openpilot.sunnypilot.system.hardware import step_timer
from openpilot.sunnypilot.system.hardware.step_timer import SLOW_S, StepTimer


@pytest.fixture
def rig(monkeypatch, tmp_path):
  clock, events = FakeClock(), []
  monkeypatch.setattr(step_timer.time, "monotonic", clock)
  monkeypatch.setattr(step_timer.cloudlog, "event", lambda name, **kw: events.append((name, kw)))
  disk, sched = tmp_path / "stat", tmp_path / "schedstat"
  monkeypatch.setattr(step_timer, "DISK_STAT", str(disk))
  monkeypatch.setattr(step_timer, "SCHED_STAT", str(sched))
  disk.write_text("10 0 80 5 20 0 160 7 0 11 12\n")
  sched.write_text("1000000 2000000 3\n")
  return clock, events, disk, sched


def test_a_normal_loop_logs_nothing(rig):
  clock, events, _, _ = rig
  steps = StepTimer()
  for _ in range(100):
    clock.t += SLOW_S / 2
    steps.mark("a")
    clock.t += SLOW_S / 2
    steps.mark("b")
    steps.end()
  assert events == []


def test_the_slow_step_is_named_with_what_the_disk_did(rig):
  clock, events, disk, sched = rig
  steps = StepTimer()
  steps.mark("before")
  clock.t += 5.7
  disk.write_text("13 0 80 905 24 0 160 4007 2 5011 6012\n")
  sched.write_text("4000000 9000000 9\n")
  steps.mark("slow")
  steps.mark("after")
  assert [(n, e["step"], e["took_s"]) for n, e in events] == [("hardwared slow step", "slow", 5.7)]
  e = events[0][1]
  assert (e["reads"], e["read_ms"], e["writes"], e["write_ms"], e["busy_ms"], e["queue_ms"]) == (3, 900, 4, 4000, 5000, 6000)
  assert (e["run_ms"], e["cpu_wait_ms"]) == (3, 7)


def test_the_counters_start_over_each_loop(rig):
  clock, events, disk, _ = rig
  steps = StepTimer()
  disk.write_text("110 0 80 5 20 0 160 7 0 11 12\n")
  clock.t += 0.4
  steps.mark("fast")
  steps.end()
  disk.write_text("111 0 80 5 20 0 160 7 0 11 12\n")
  clock.t += 1.
  steps.mark("slow")
  assert events[0][1]["reads"] == 1 and events[0][1]["counted_s"] == 1.


@pytest.mark.parametrize("text", [None, "", "1 2 3", "not a number"])
def test_unreadable_counters_still_name_the_step(rig, text):
  clock, events, disk, sched = rig
  for f in (disk, sched):
    f.unlink() if text is None else f.write_text(text)
  steps = StepTimer()
  clock.t += 2.
  steps.mark("slow")
  assert events[0][1]["step"] == "slow" and "read_ms" not in events[0][1]


def test_a_freeze_spread_over_the_steps_is_logged_once(rig):
  clock, events, _, _ = rig
  steps = StepTimer()
  for _ in range(18):
    clock.t += 0.45
    steps.mark("a")
  steps.end()
  assert [(e["step"], e["took_s"]) for _, e in events] == [("whole loop", 8.1)]
  clock.t += 0.45
  steps.mark("a")
  steps.end()
  assert len(events) == 1


def test_a_named_step_is_not_logged_again_as_the_loop(rig):
  clock, events, _, _ = rig
  steps = StepTimer()
  for _ in range(2):
    clock.t += 3.
    steps.mark("slow")
    steps.end()
  assert [e["step"] for _, e in events] == ["slow", "slow"]


def test_a_freeze_in_the_timer_itself_is_its_own(rig, monkeypatch):
  clock, events, _, _ = rig
  steps = StepTimer()
  read = StepTimer._counters

  def slow_read():
    clock.t += 2.
    monkeypatch.setattr(steps, "_counters", read)
    return read()
  monkeypatch.setattr(steps, "_counters", slow_read)
  steps.end()
  steps.mark("panda wait")
  assert [(e["step"], e["took_s"]) for _, e in events] == [("step timer", 2.)]


def test_one_slow_step_does_not_hide_a_spread_freeze(rig):
  clock, events, _, _ = rig
  steps = StepTimer()
  for i in range(18):
    clock.t += 0.55 if i == 2 else 0.45
    steps.mark(f"s{i}")
  steps.end()
  assert [(e["step"], e["took_s"]) for _, e in events] == [("s2", 0.55), ("whole loop", 8.2)]
