"""fork: the alert for the EPS letting go of a rolling car (CarStateZP.steerDropout, opendbc carstate.update_steer_dropout)."""
from openpilot.cereal import custom, messaging
from opendbc.car import structs
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.selfdrive.car.tests.test_stock_ecu_alert import _car_events
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import ET, AudibleAlert, VisualAlert
from openpilot.sunnypilot.selfdrive.selfdrived.events_zp import EVENTS_ZP

EventNameZP = custom.OnroadEventZP.EventName


def _zp(dropout):
  car_events = _car_events()
  CS_SP = messaging.new_message('carStateSP').carStateSP
  CS_SP.zoompilot.steerDropout = dropout
  return car_events.update(structs.CarState(), Events(), CS_SP.as_reader()).zp


def test_it_is_there_while_the_eps_is_away():
  assert _zp(True).has(EventNameZP.steerDropout)
  assert not _zp(False).has(EventNameZP.steerDropout)


def test_shape():
  # heard whether or not cruise is on, and nothing goes to the car's own dash or camera for it
  assert list(EVENTS_ZP[EventNameZP.steerDropout]) == [ET.PERMANENT]
  alert = EVENTS_ZP[EventNameZP.steerDropout][ET.PERMANENT]
  assert alert.priority > EVENTS_ZP[EventNameZP.radarOffCameraOnly][ET.PERMANENT].priority  # which can come in the same second
  assert alert.audible_alert not in (AudibleAlert.none,) and alert.visual_alert == VisualAlert.none
