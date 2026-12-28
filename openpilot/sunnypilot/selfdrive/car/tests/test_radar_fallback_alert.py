"""fork: what the driver is told as the radar race hands over from a faulted radar (opendbc car/mazda/radar_fallback.py)."""
import pytest

from openpilot.cereal import custom, messaging
from opendbc.car import structs
from opendbc.car.mazda.radar_fallback import FallbackAlert
from opendbc.sunnypilot.car.mazda.values import MazdaFlagsSP
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.selfdrive.car.tests.test_stock_ecu_alert import _car_events
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import ET, AudibleAlert
from openpilot.sunnypilot.selfdrive.selfdrived.events_zp import EVENTS_ZP

EventNameZP = custom.OnroadEventZP.EventName
EVENTS = {"cameraOnly": EventNameZP.radarOffCameraOnly, "pressSet": EventNameZP.radarOffPressSet,
          "pressMain": EventNameZP.radarOffPressMain, "cruiseLost": EventNameZP.radarFaultCruiseLost}


def _run(states, ecu="ready", sp_flags=MazdaFlagsSP.RADAR_FALLBACK):
  car_events = _car_events(sp_flags=sp_flags)
  out = []
  for s in states:
    CS_SP = messaging.new_message('carStateSP').carStateSP
    CS_SP.zoompilot.radarFallback = s
    CS_SP.zoompilot.stockEcu = "notNeeded" if s == "none" else ecu
    CS_SP.zoompilot.stockEcuOff = s != "none"
    out.append(car_events.update(structs.CarState(), Events(), CS_SP.as_reader()).zp)  # as selfdrived reads it
  return out


def test_the_enums_match():
  assert {str(a) for a in FallbackAlert} == set(custom.CarStateZP.RadarFallback.schema.enumerants)


@pytest.mark.parametrize("state", EVENTS)
def test_each_is_said_once_and_the_takeovers_own_line_is_not(state):
  zp = _run(["none", state, state, state])
  assert [e.has(EVENTS[state]) for e in zp] == [False, True, False, False]
  assert not any(e.has(EventNameZP.stockEcuReady) for e in zp)


@pytest.mark.parametrize("state", EVENTS)
def test_behind_the_filter_a_lost_cruise_names_the_board(state):
  zp = _run(["none", state, state], sp_flags=MazdaFlagsSP.RADAR_FALLBACK | MazdaFlagsSP.CAN_FILTER)
  said = EventNameZP.stockEcuLost if state == "cruiseLost" else EVENTS[state]
  assert [e.has(said) for e in zp] == [False, True, False]
  assert not any(e.has(EVENTS["cruiseLost"]) for e in zp)


def test_restarting_is_silent():
  assert not any(e.has(ev) for e in _run(["none", "restarting", "restarting"]) for ev in EVENTS.values())


def test_shapes():
  for ev in EVENTS.values():
    alert = EVENTS_ZP[ev][ET.PERMANENT]
    assert list(EVENTS_ZP[ev]) == [ET.PERMANENT] and alert.sound_once and alert.audible_alert != AudibleAlert.none
  assert EVENTS_ZP[EVENTS["cruiseLost"]][ET.PERMANENT].audible_alert == AudibleAlert.warningImmediateSystem
