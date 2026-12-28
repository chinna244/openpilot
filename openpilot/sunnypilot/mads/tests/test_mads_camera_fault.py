"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from opendbc.car import structs
from openpilot.cereal import custom
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.mads.helpers import MadsSteeringModeOnBrake
from openpilot.sunnypilot.mads.state import State
from openpilot.sunnypilot.mads.tests.mads_harness import car_state, make_mads

EventNameSP = custom.OnroadEventSP.EventName
EventNameZP = custom.OnroadEventZP.EventName
ButtonType = structs.CarState.ButtonEvent.Type


class TestMadsCameraFault(OpenpilotTestCase):
  """The Mazda camera's fault holds lateral paused and resumes it when it clears (mads.py)."""

  def setup_method(self):
    self.mads, self.sd = make_mads(self._fixture("mocker"), "mazda", True)
    self.mads.steering_mode_on_brake = MadsSteeringModeOnBrake.REMAIN_ACTIVE

  def frame(self, cs=None, fault=False, selfdrive_enabled=False):
    sd = self.sd
    sd.events.clear()
    sd.events_sp.clear()
    sd.enabled = selfdrive_enabled
    if fault:
      sd.events_sp.zp.add(EventNameZP.cameraLkasFault)
    self.mads.update(cs if cs is not None else car_state(True))
    return self.mads.state_machine.state

  def engage(self):
    self.mads.state_machine.state = State.enabled
    self.mads.enabled, self.mads.active = True, True

  def has(self, event):
    return self.sd.events_sp.zp.has(event)

  def test_fault_pauses_and_keeps_mads_enabled(self):
    for selfdrive_enabled in (False, True):
      self.engage()
      self.mads.camera_fault_prev = False
      assert self.frame(fault=True, selfdrive_enabled=selfdrive_enabled) == State.paused
      assert self.mads.enabled, "the panda drops lateral on the MADS heartbeat if this goes false"
      assert not self.mads.active
      assert self.has(EventNameZP.cameraLkasFaultOnset)

  def test_onset_is_raised_once(self):
    self.engage()
    self.frame(fault=True)
    for _ in range(50):
      assert self.frame(fault=True) == State.paused
      assert not self.has(EventNameZP.cameraLkasFaultOnset)
      assert not self.sd.events_sp.has(EventNameSP.silentLkasEnable)

  def test_no_onset_when_not_steering(self):
    assert self.frame(fault=True) == State.disabled
    assert not self.has(EventNameZP.cameraLkasFaultOnset)

  def test_clear_resumes_with_the_chime_once(self):
    self.engage()
    self.frame(fault=True, selfdrive_enabled=True)
    self.frame(fault=True, selfdrive_enabled=True)
    assert self.frame(selfdrive_enabled=True) == State.enabled
    assert self.mads.active
    assert self.has(EventNameZP.cameraLkasResumed)
    self.frame(selfdrive_enabled=True)
    assert not self.has(EventNameZP.cameraLkasResumed)

  def test_flicker_pauses_and_resumes_each_time(self):
    self.engage()
    for _ in range(3):
      assert self.frame(fault=True) == State.paused
      assert self.has(EventNameZP.cameraLkasFaultOnset)
      assert self.frame() == State.enabled
      assert self.has(EventNameZP.cameraLkasResumed)

  def test_mads_button_while_faulted_disables_for_good(self):
    self.engage()
    self.frame(fault=True)
    assert self.frame(car_state(True, button=ButtonType.lkas), fault=True) == State.disabled
    assert self.frame() == State.disabled
    assert not self.has(EventNameZP.cameraLkasResumed)

  def test_enable_after_a_disable_in_the_fault_is_not_a_resume(self):
    self.engage()
    self.frame(fault=True)
    self.frame(car_state(True, button=ButtonType.lkas), fault=True)
    self.frame()
    assert self.frame(car_state(True, button=ButtonType.lkas)) == State.enabled
    assert not self.has(EventNameZP.cameraLkasResumed)

  def test_main_off_while_faulted_disables(self):
    self.engage()
    self.frame(fault=True)
    assert self.frame(car_state(False), fault=True) == State.disabled

  def test_request_while_faulted_waits_in_paused(self):
    assert self.frame(car_state(True, button=ButtonType.lkas), fault=True) == State.paused
    assert self.frame(fault=True) == State.paused
    assert self.frame() == State.enabled
    assert self.has(EventNameZP.cameraLkasResumed)

  def test_lateral_held_while_faulted(self):
    self.engage()
    self.frame(fault=True)
    assert self.mads.lateral_held
    self.frame()
    assert not self.mads.lateral_held

  def test_onset_is_loud_in_a_brake_pause(self):
    self.mads.state_machine.state = State.paused
    self.mads.enabled = True
    self.frame(fault=True)
    assert self.has(EventNameZP.cameraLkasFaultOnset)

  def test_a_fault_already_there_at_engage_is_not_an_onset(self):
    self.frame(fault=True)
    assert self.frame(car_state(True, button=ButtonType.lkas), fault=True) == State.paused
    assert not self.has(EventNameZP.cameraLkasFaultOnset)

  def test_brake_pause_is_not_announced_as_a_camera_resume(self):
    self.mads.steering_mode_on_brake = MadsSteeringModeOnBrake.PAUSE
    self.mads.state_machine.state = State.paused
    self.mads.enabled = True
    braking = car_state(True)
    braking.brakePressed = True
    assert self.frame(braking) == State.paused
    assert self.frame() == State.enabled
    assert not self.has(EventNameZP.cameraLkasResumed)

  def engage_angle(self):
    self.mads.CP.steerControlType = structs.CarParams.SteerControlType.angle
    self.frame()
    self.engage()

  @staticmethod
  def cs(fault=True, pressed=False, brake=False, torque=0.):
    cs = car_state(True)
    cs.steerFaultTemporary, cs.steeringPressed, cs.brakePressed, cs.steeringTorque = fault, pressed, brake, torque
    return cs

  def test_a_temporary_fault_is_told_until_the_driver_answers(self):
    for answer in ({"pressed": True}, {"brake": True}):
      self.engage_angle()
      for i in range(500):
        # carstate's own fault reads clear under 12 mph; the pause and the alert stay
        assert self.frame(self.cs(fault=i < 200), fault=True, selfdrive_enabled=True) == State.paused
        assert self.has(EventNameZP.steerFaultSteerNow)
      for i in range(100):
        self.frame(self.cs(**(answer if i == 0 else {})), fault=True, selfdrive_enabled=True)
        assert not self.has(EventNameZP.steerFaultSteerNow)
      assert self.frame(self.cs(fault=False), selfdrive_enabled=True) == State.enabled
      assert self.has(EventNameZP.cameraLkasResumed)

  def test_holding_the_wheel_lightly_stops_it(self):
    for torque, held in ((4., False), (5.9, False), (6., True), (-6., True), (-14., True)):
      self.engage_angle()
      told = []
      for _ in range(100):
        self.frame(self.cs(torque=torque), fault=True, selfdrive_enabled=True)
        told.append(self.has(EventNameZP.steerFaultSteerNow))
        assert not self.has(EventNameZP.cameraLkasFaultOnset)
      assert told[0] and any(told[60:]) != held, torque
      self.frame(self.cs(fault=False))
    # a bump shorter than 0.1 s is no hand
    self.engage_angle()
    for i in range(100):
      self.frame(self.cs(torque=20. if i % 20 < 9 else 0.), fault=True)
      assert self.has(EventNameZP.steerFaultSteerNow)

  def test_an_unanswered_fault_ends_with_mads_or_the_fault(self):
    self.engage_angle()
    self.frame(self.cs(), fault=True)
    assert self.frame(car_state(True, button=ButtonType.lkas), fault=True) == State.disabled
    self.frame(self.cs(), fault=True)
    assert not self.has(EventNameZP.steerFaultSteerNow)
    self.engage_angle()
    self.frame(self.cs(), fault=True)
    self.frame(self.cs(fault=False))
    assert not self.has(EventNameZP.steerFaultSteerNow)

  def test_it_is_heard_with_a_hand_or_a_foot_already_there(self):
    for there in ({"pressed": True, "torque": 30.}, {"torque": 8.}, {"brake": True}):
      self.engage_angle()
      for _ in range(200):
        self.frame(self.cs(fault=False, **there))
      told = []
      for _ in range(200):
        self.frame(self.cs(**there), fault=True, selfdrive_enabled=True)
        told.append(self.has(EventNameZP.steerFaultSteerNow))
      assert all(told[:50]) and not any(told[61:]), there

  def test_mads_turned_on_into_the_fault_is_told(self):
    self.engage_angle()
    self.mads.state_machine.state = State.disabled
    self.mads.enabled, self.mads.active = False, False
    for _ in range(50):
      self.frame(self.cs(), fault=True, selfdrive_enabled=True)
      assert not self.has(EventNameZP.steerFaultSteerNow)
    on = car_state(True, button=ButtonType.lkas)
    on.steerFaultTemporary = True
    assert self.frame(on, fault=True, selfdrive_enabled=True) == State.paused
    self.frame(self.cs(), fault=True, selfdrive_enabled=True)
    assert self.has(EventNameZP.steerFaultSteerNow)

  def test_a_permanent_fault_is_always_told_once(self):
    # on its own, in the same frame as a temporary one with a hand on the wheel, and after an answered temporary one
    for before in (None, 0, 300):
      self.engage_angle()
      for _ in range(before or 0):
        self.frame(self.cs(torque=8.), fault=True)
        assert not self.has(EventNameZP.cameraLkasFaultOnset)
      told = 0
      for _ in range(100):
        cs = self.cs(fault=before is not None, torque=8.)
        cs.steerFaultPermanent = True
        self.frame(cs, fault=True)
        told += self.has(EventNameZP.cameraLkasFaultOnset)
      assert told == 1, before

  def test_a_torque_eps_keeps_its_onset(self):
    self.engage()
    cs = self.cs(torque=8.)
    cs.steerFaultPermanent = True
    for i in range(50):
      self.frame(cs, fault=True)
      assert self.has(EventNameZP.cameraLkasFaultOnset) == (i == 0) and not self.has(EventNameZP.steerFaultSteerNow)
