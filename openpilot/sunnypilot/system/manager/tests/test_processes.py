"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import os
import sys
from copy import copy
from multiprocessing import Event
from types import SimpleNamespace

import pytest

from openpilot.cereal import custom
from openpilot.common.test import OpenpilotTestCase
from openpilot.system.manager.process import NativeProcess, PythonProcess
from openpilot.system.manager.process_config import always_run, managed_processes
from openpilot.sunnypilot.system.manager.processes import AudioProcess, EncoderdProcess, RestartingPythonProcess


class FakeClock:
  t = 0.0
  starts = 0

  def now(self) -> float:
    return self.t

  def die(self):
    self.proc.exitcode = 1


class FakeRestarting(FakeClock, RestartingPythonProcess):
  pass


class FakeEncoderd(FakeClock, EncoderdProcess):
  pass


class FakeAudio(FakeClock, AudioProcess):
  card = False

  def sound_card_present(self) -> bool:
    return self.card


def fake_start(self):
  self.starts += 1
  self.proc = SimpleNamespace(exitcode=None, pid=1, is_alive=lambda: True)


def fake_stop(self, *args, **kwargs):
  self.proc = None


class TestRestartingProcess(OpenpilotTestCase):
  def setup_method(self):
    monkeypatch = self._fixture("monkeypatch")
    monkeypatch.setattr(PythonProcess, "start", fake_start)
    monkeypatch.setattr(PythonProcess, "stop", fake_stop)
    monkeypatch.setattr(NativeProcess, "start", fake_start)
    monkeypatch.setattr(NativeProcess, "stop", fake_stop)

  def test_backoff_doubles_then_resets_after_a_long_run(self):
    p = FakeRestarting("fake", "openpilot.fake", always_run)
    p.start()
    for expected in (p.BACKOFF, 2 * p.BACKOFF):
      p.t += 1.
      p.die()
      p.start()
      assert p.backoff == expected and p.proc is None
      p.t = p.next_start - 0.1
      p.start()
      assert p.proc is None
      p.t = p.next_start
      p.start()
      assert p.proc is not None
    p.t += p.QUICK_DEATH + 1.
    p.die()
    p.start()
    assert p.backoff == 0. and p.proc is not None

  def test_a_stop_manager_asked_for_is_not_a_crash(self):
    # onroad, offroad, onroad within one manager loop: the non-blocking stop is reaped by start()
    p = FakeRestarting("fake", "openpilot.fake", always_run)
    p.start()
    p.t += 1.
    p.shutting_down = True
    p.die()
    p.start()
    assert p.backoff == 0. and p.proc is not None and p.starts == 2

  def test_backoff_is_capped(self):
    p = FakeRestarting("fake", "openpilot.fake", always_run)
    p.start()
    for _ in range(8):
      p.die()
      p.start()
      p.t = p.next_start
      p.start()
    assert p.backoff == p.BACKOFF_MAX

  def test_audio_processes_wait_for_the_sound_card(self):
    for name in ("micd", "soundd"):
      assert isinstance(managed_processes[name], AudioProcess), name

  def test_no_card_blocks_engagement(self):
    p = FakeAudio("fake", "openpilot.fake", always_run)
    p.start()
    state = p.get_process_state_msg()
    assert p.starts == 0 and state.shouldBeRunning and not state.running
    p.card = True
    p.start()
    state = p.get_process_state_msg()
    assert p.starts == 1 and state.shouldBeRunning and state.running

  def test_backoff_blocks_engagement(self):
    p = FakeAudio("fake", "openpilot.fake", always_run)
    p.card = True
    p.start()
    p.t = 1.
    p.die()
    p.start()
    state = p.get_process_state_msg()
    assert p.proc is None and state.shouldBeRunning and not state.running

  def test_stop_is_not_reported_down(self):
    p = FakeAudio("fake", "openpilot.fake", always_run)
    p.start()
    p.stop(block=False)
    assert not p.get_process_state_msg().shouldBeRunning

  def test_encoderd_restarts_after_a_hang(self):
    assert isinstance(managed_processes["encoderd"], EncoderdProcess)
    assert not isinstance(managed_processes["stream_encoderd"], EncoderdProcess)
    p = FakeEncoderd("fake", ".", ["true"], always_run)
    p.start()
    p.t = 120.  # hung after a long run
    p.die()
    assert not p.get_process_state_msg().shouldBeRunning  # dead, not yet reaped: no processNotRunning
    p.start()
    assert p.starts == 2 and p.proc.exitcode is None

  def test_encoderd_quick_death_waits_unreported(self):
    p = FakeEncoderd("fake", ".", ["true"], always_run)
    p.start()
    p.t = 1.
    p.die()
    p.start()
    state = p.get_process_state_msg()
    assert p.proc is None and not state.shouldBeRunning
    p.t = p.next_start - 0.1
    p.start()
    assert p.proc is None
    p.t = p.next_start
    p.start()
    assert p.starts == 2 and p.get_process_state_msg().shouldBeRunning
    p.t += 8.  # hangs again soon after the restart: the wait doubles
    p.die()
    p.start()
    assert p.proc is None and p.backoff == 2 * p.BACKOFF


@pytest.mark.parametrize("mici", [True, False])
def test_sunnylink_restore_confirmation_restarts_ui(monkeypatch, mici):
  from openpilot.selfdrive.ui.sunnypilot.layouts.settings import sunnylink as tici_layout
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts import sunnylink as mici_layout
  from openpilot.system.ui.lib.application import GuiApplication
  from openpilot.system.ui.widgets import DialogResult

  app = GuiApplication()
  dialogs = []
  monkeypatch.setattr(app, "push_widget", dialogs.append)
  monkeypatch.setattr(app, "texture", lambda *args: None)
  status = custom.BackupManagerSP.new_message(restoreStatus="completed", restoreProgress=100.0)
  module = mici_layout if mici else tici_layout
  monkeypatch.setattr(module, "gui_app", app)
  monkeypatch.setattr(module, "ui_state", SimpleNamespace(sm={"backupManagerSP": status}))

  if mici:
    monkeypatch.setattr(module, "BigConfirmationDialog", lambda **kwargs: kwargs["confirm_callback"])
    layout = module.SunnylinkLayoutMici.__new__(module.SunnylinkLayoutMici)
  else:
    monkeypatch.setattr(module, "ConfirmDialog", lambda *args, **kwargs: kwargs["callback"])
    layout = module.SunnylinkLayout.__new__(module.SunnylinkLayout)

  layout._restore_in_progress = True
  layout._backup_in_progress = False
  layout._backup_btn = layout._restore_btn = SimpleNamespace(set_enabled=lambda enabled: None)
  layout.handle_backup_restore_progress()

  process = copy(managed_processes["ui"])
  release = Event()
  replacement_started = Event()

  def confirm_restore(*_):
    if mici:
      dialogs[0]()
    else:
      dialogs[0](DialogResult.CANCEL)
      assert not app._window_close_requested
      dialogs[0](DialogResult.CONFIRM)
    list(app.render())

  def show_replacement(*_):
    replacement_started.set()
    release.wait(5)

  process.launcher = confirm_restore
  process.start()
  first = process.proc
  try:
    first.join(3)
    assert first.exitcode is not None
    process.launcher = show_replacement
    process.start()
    assert process.proc is not first
    assert replacement_started.wait(3)
  finally:
    release.set()
    process.proc.join(3)
    process.stop()


@pytest.mark.parametrize(("name", "exit_code"), [("ui", 0), ("ui", 1), ("deleter", os.EX_TEMPFAIL)])
def test_normal_exits_do_not_restart_process(name, exit_code):
  process = copy(managed_processes[name])
  process.launcher = lambda *_: sys.exit(exit_code)
  process.start()
  first = process.proc
  try:
    first.join(3)
    assert first.exitcode == exit_code
    process.start()
    assert process.proc is first
  finally:
    process.stop()
