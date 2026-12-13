"""Key-off in Park hides the canError and controlsMismatch alerts for a short window; the events themselves are untouched."""
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived import selfdrived as sd
from openpilot.selfdrive.selfdrived.events import ET

GearShifter = sd.GearShifter
PandaType = log.PandaState.PandaType


def cs(gear=GearShifter.park, v=0.0):
  return SimpleNamespace(gearShifter=gear, vEgo=v)


def panda(ign_can=False, ign_line=False):
  return SimpleNamespace(pandaType=PandaType.tres, ignitionCan=ign_can, ignitionLine=ign_line)


class _Sm:
  def __init__(self):
    self.frame = 0
    self.pandas = [panda()]

  def __getitem__(self, k):
    assert k == 'pandaStates'
    return self.pandas


class _Events:
  def __init__(self, types):
    self.types = types

  def create_alerts(self, *_):
    return [SimpleNamespace(alert_type=t) for t in self.types]


class _AM:
  def __init__(self):
    self.shown = []

  def add_many(self, frame, alerts):
    self.shown = [a.alert_type for a in alerts]

  def process_alerts(self, *_):
    pass


def rig(alerts=("canError/immediateDisable", "commIssue/softDisable"), enabled=False):
  return SimpleNamespace(
    state_machine=SimpleNamespace(current_alert_types=[ET.PERMANENT, ET.IMMEDIATE_DISABLE], soft_disable_timer=0),
    personality=log.LongitudinalPersonality.standard, CP=None, is_metric=False, enabled=enabled,
    sm=_Sm(), events=_Events(list(alerts)), events_sp=_Events([]), AM=_AM(), key_off_frame=None)


def step(r, CS):
  sd.SelfdriveD.update_alerts(r, CS)
  r.sm.frame += 1
  return r.AM.shown


@pytest.mark.parametrize("gear,v,enabled,ign_on,expected", [
  (GearShifter.park, 0.0, False, False, True),
  (GearShifter.drive, 0.0, False, False, False),
  (GearShifter.park, 0.5, False, False, False),
  (GearShifter.park, 0.0, True, False, False),
  (GearShifter.park, 0.0, False, True, False),
])
def test_key_off_in_park_guards(gear, v, enabled, ign_on, expected):
  assert sd.key_off_in_park(cs(gear, v), enabled, ign_on) == expected


def test_key_off_hides_can_error_only_within_grace():
  r = rig()
  shown = step(r, cs())
  assert shown == ["commIssue/softDisable"]  # other alerts are never hidden
  r.sm.frame = int(sd.KEY_OFF_ALERT_GRACE_S / DT_CTRL)
  assert "canError/immediateDisable" in step(r, cs())


def test_can_bus_missing_hidden_too():
  r = rig(alerts=("canBusMissing/immediateDisable",))
  assert step(r, cs()) == []


@pytest.mark.parametrize("ign_can,ign_line", [(True, False), (False, True)])
def test_ignition_on_shows_can_error(ign_can, ign_line):
  r = rig()
  r.sm.pandas = [panda(ign_can, ign_line)]
  assert "canError/immediateDisable" in step(r, cs())


def test_driving_shows_can_error():
  r = rig()
  assert "canError/immediateDisable" in step(r, cs(GearShifter.drive, 20.0))


def test_engaged_shows_can_error():
  r = rig(enabled=True)
  assert "canError/immediateDisable" in step(r, cs())


def test_window_restarts_after_leaving_park():
  r = rig()
  step(r, cs())
  r.sm.frame = int(sd.KEY_OFF_ALERT_GRACE_S / DT_CTRL) + 10
  assert "canError/immediateDisable" in step(r, cs())
  step(r, cs(GearShifter.drive, 0.0))  # condition false -> window resets
  assert step(r, cs()) == ["commIssue/softDisable"]


def test_controls_mismatch_hidden_at_key_off():
  # route 00000023 t=279: the panda went to noOutput in Park, ignition off, as selfdrived was still running
  r = rig(alerts=("controlsMismatch/immediateDisable", "canError/immediateDisable"))
  assert step(r, cs()) == []
  r.sm.frame = int(sd.KEY_OFF_ALERT_GRACE_S / DT_CTRL)
  assert "controlsMismatch/immediateDisable" in step(r, cs())


@pytest.mark.parametrize("case", ["driving", "engaged", "ignition on"])
def test_controls_mismatch_shown_outside_key_off(case):
  r = rig(alerts=("controlsMismatch/immediateDisable",), enabled=case == "engaged")
  if case == "ignition on":
    r.sm.pandas = [panda(ign_can=True)]
  shown = step(r, cs(GearShifter.drive, 20.0) if case == "driving" else cs())
  assert "controlsMismatch/immediateDisable" in shown


def test_lateral_mismatch_stays_shown():
  r = rig(alerts=("controlsMismatchLateral/immediateDisable",))
  assert "controlsMismatchLateral/immediateDisable" in step(r, cs())



def test_lateral_mismatch_from_events_sp_stays_shown():
  # its real path: MADS raises it through events_sp, which is never filtered
  r = rig(alerts=())
  r.events_sp = _Events(["controlsMismatchLateral/immediateDisable"])
  assert "controlsMismatchLateral/immediateDisable" in step(r, cs())


def test_controls_mismatch_no_entry_hidden_at_key_off():
  r = rig(alerts=("controlsMismatch/noEntry",))
  assert step(r, cs()) == []


def test_a_mismatch_after_the_window_is_shown():
  r = rig(alerts=())
  step(r, cs())                                    # key-off: the window starts with nothing to hide
  r.sm.frame = int(sd.KEY_OFF_ALERT_GRACE_S / DT_CTRL) + 1
  r.events = _Events(["controlsMismatch/immediateDisable"])
  assert "controlsMismatch/immediateDisable" in step(r, cs())
