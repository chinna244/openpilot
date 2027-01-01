import openpilot.cereal.messaging as messaging
from opendbc.car.car_helpers import interfaces
from opendbc.car.mazda.values import CAR
from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD

EventName = log.OnroadEvent.EventName


class TestCachedChecks(OpenpilotTestCase):
  """selfdrived works out the stopped processes and a radar fault once per message: an event has to start and end in the
  cycle its message comes in."""
  def setUp(self):
    super().setUp()
    CI = interfaces[CAR.MAZDA_CX5_2022]
    CP = CI.get_non_essential_params(CAR.MAZDA_CX5_2022)
    CP_SP = CI.get_non_essential_params_sp(CP, CAR.MAZDA_CX5_2022)
    CP.openpilotLongitudinalControl = True
    self.sd = SelfdriveD(CP, convert_to_capnp(CP_SP))
    self.sd.initialized = True
    self.t = 100.

  def cycle(self, *msgs):
    self.t += 0.01
    self.sd.sm.update_msgs(self.t, [m.as_reader() for m in msgs])
    self.sd.update_events(self.sd.CS_prev)
    return self.sd.events.names

  @staticmethod
  def manager(running):
    msg = messaging.new_message('managerState', valid=True)
    msg.managerState.processes = [{'name': 'controlsd', 'running': running, 'shouldBeRunning': True},
                                  {'name': 'mapd', 'running': False, 'shouldBeRunning': True},
                                  {'name': 'joystickd', 'running': False, 'shouldBeRunning': False}]
    return msg

  @staticmethod
  def radar(**errors):
    msg = messaging.new_message('radarState', valid=True)
    for name, value in errors.items():
      setattr(msg.radarState.radarErrors, name, value)
    return msg

  def test_process_not_running(self):
    assert EventName.processNotRunning not in self.cycle(self.manager(True))
    assert EventName.processNotRunning in self.cycle(self.manager(False))
    assert EventName.processNotRunning in self.cycle()
    assert EventName.processNotRunning not in self.cycle(self.manager(True))
    assert EventName.processNotRunning not in self.cycle()

  def test_radar_fault(self):
    assert EventName.radarFault not in self.cycle(self.radar())
    for error in ("radarFault", "wrongConfig"):
      assert EventName.radarFault in self.cycle(self.radar(**{error: True}))
      assert EventName.radarFault in self.cycle()
      assert EventName.radarFault not in self.cycle(self.radar())

  def test_messages_that_came_while_initializing(self):
    self.sd.initialized = False
    self.cycle(self.manager(True), self.radar())
    self.cycle(self.manager(False), self.radar(radarFault=True))
    self.sd.initialized = True
    events = self.cycle()
    assert EventName.processNotRunning in events and EventName.radarFault in events
