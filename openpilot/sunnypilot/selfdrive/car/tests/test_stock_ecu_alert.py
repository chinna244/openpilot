"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

A SET/RES press before openpilot owns the stock ECU it stands in for is answered by an alert
in the shape of upstream's no-entry conditions, keyed on the published state, whatever
selfdrived and MADS are doing. Route 0000021b (2026-09-11): three minutes of presses under
parkToTakeOver with lateral off, nothing shown.
"""
import copy

import pytest

from openpilot.cereal import custom, log, messaging
from opendbc.car import DT_CTRL, structs
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.selfdrive.selfdrived.state import StateMachine
from opendbc.sunnypilot.car.mazda.values import MazdaFlagsSP
from openpilot.sunnypilot.selfdrive.car.car_specific import CarSpecificEventsSP
from openpilot.sunnypilot.selfdrive.car.stock_ecu_handback import FAILED_KEY
from openpilot.sunnypilot.selfdrive.car.tests.fakes import FakeParams
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.events_zp import EVENTS_ZP, EngagementEvents
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import ET, AudibleAlert

EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName
EventNameZP = custom.OnroadEventZP.EventName
ButtonType = structs.CarState.ButtonEvent.Type


def _car_events(brand: str = 'mazda', sp_flags: int = 0, **params) -> CarSpecificEventsSP:
  CP = structs.CarParams()
  CP.brand = brand
  CP_SP = structs.CarParamsSP()
  CP_SP.flags = sp_flags
  return CarSpecificEventsSP(CP, CP_SP, FakeParams(**params))


def _update(car_events: CarSpecificEventsSP, state: str, button=None, pressed: bool = True, standstill: bool = False,
            stock_ecu_off: bool | None = None, race_read: str = "none"):
  CS = structs.CarState()
  CS.standstill = standstill
  if button is not None:
    CS.buttonEvents = [structs.CarState.ButtonEvent(type=button, pressed=pressed)]
  CS_SP = messaging.new_message('carStateSP').carStateSP
  CS_SP.zoompilot.stockEcu = state
  # the UDS takeover's ready is a silenced radar: AEB off
  CS_SP.zoompilot.stockEcuOff = state == "ready" if stock_ecu_off is None else stock_ecu_off
  CS_SP.zoompilot.raceRead = race_read
  return car_events.update(CS, Events(), CS_SP)


def _events_for(state: str, button=ButtonType.accelCruise, pressed: bool = True, brand: str = 'mazda'):
  return _update(_car_events(brand), state, button, pressed)


def _car_state_sp(state: str):
  CS_SP = messaging.new_message('carStateSP').carStateSP
  CS_SP.zoompilot.stockEcu = state
  CS_SP.zoompilot.stockEcuOff = state == "ready"
  return CS_SP


def _lines(event) -> dict[str, str]:
  """An event's own line per alert type (the title of a disable or a no-entry is upstream's)."""
  return {et: alert.alert_text_2 for et, alert in EVENTS_ZP[event].items()}


def _shown(events_sp, state: str) -> list[str]:
  """Alert types a disabled selfdrived would create from these events."""
  machine = StateMachine()
  machine.update(Events())
  args = [structs.CarParams(), structs.CarState(), {'carStateSP': _car_state_sp(state)}, False, 0, None]
  return [a.alert_type for a in events_sp.create_alerts(machine.current_alert_types, args)]


def _alert(state: str, standstill: bool):
  CS = structs.CarState()
  CS.standstill = standstill
  alert = EVENTS_ZP[EventNameZP.stockEcuNotReady][ET.PERMANENT](structs.CarParams(), CS, {'carStateSP': _car_state_sp(state)}, False, 0, None)
  return alert, {alert.alert_text_1, alert.alert_text_2}  # mici swaps the two lines


class TestStockEcuNotReady:
  @pytest.mark.parametrize("state", ["starting", "parkToTakeOver", "restoring", "failed"])
  def test_a_set_press_before_ownership_raises_it(self, state):
    assert _events_for(state).zp.has(EventNameZP.stockEcuNotReady)

  @pytest.mark.parametrize("state", ["notNeeded", "ready", "restored", "stockCruiseOn"])
  def test_an_owned_or_stock_body_engages_without_comment(self, state):
    assert not _events_for(state).zp.has(EventNameZP.stockEcuNotReady)

  def test_only_set_and_resume_presses_count(self):
    assert not _events_for("parkToTakeOver", button=ButtonType.mainCruise).zp.has(EventNameZP.stockEcuNotReady)
    assert not _events_for("parkToTakeOver", button=ButtonType.cancel).zp.has(EventNameZP.stockEcuNotReady)
    assert _events_for("parkToTakeOver", button=ButtonType.resumeCruise).zp.has(EventNameZP.stockEcuNotReady)
    assert not _events_for("parkToTakeOver", pressed=False).zp.has(EventNameZP.stockEcuNotReady)

  def test_brand_independent(self):
    assert _events_for("starting", brand='honda').zp.has(EventNameZP.stockEcuNotReady)

  def test_shows_with_nothing_engaged(self):
    # selfdrived disabled, MADS not active: the state a driver presses SET in before the
    # takeover, and the one the *AlertOnly WARNING convention never reaches
    assert _shown(_events_for("parkToTakeOver"), "parkToTakeOver") == ["stockEcuNotReady/permanent"]

  def test_the_no_entry_shape(self):
    alert, _ = _alert("parkToTakeOver", standstill=False)
    assert alert.audible_alert == AudibleAlert.refuse
    assert alert.duration == int(3. / DT_CTRL)  # frames

  @pytest.mark.parametrize("state, standstill, expected", [
    ("starting", True, {"Longitudinal Enabling", "Stay stopped"}),
    ("starting", False, {"Longitudinal Enabling", "Wait"}),  # rolling with the moving takeover in flight
    ("parkToTakeOver", False, {"Longitudinal Not Ready", "Stop to enable"}),
    ("stockCruiseOn", False, {"Longitudinal Not Ready", "Turn off cruise"}),
    ("restoring", False, {"Longitudinal Disabling", "Wait a few seconds"}),
    ("failed", True, {"Longitudinal Failed", "Restart the car"}),
  ])
  def test_text_names_what_the_driver_has_to_do(self, state, standstill, expected):
    assert _alert(state, standstill)[1] == expected


class TestStockEcuUnprompted:
  """Two alerts need no press: stopped with the takeover still starting (waiting helps; route
  0000021b pulled away 5 s short of it), and the edge into ready."""

  def test_stopped_and_starting_shows_the_line_every_frame(self):
    car_events = _car_events()
    for _ in range(3):
      events_sp = _update(car_events, "starting", standstill=True)
      assert events_sp.zp.has(EventNameZP.stockEcuInitializing)
      assert not events_sp.zp.has(EventNameZP.stockEcuNotReady)  # no press, no press alert

  def test_smart_can_filter_never_says_aeb_turning_off(self):
    # fork: the radar stays online behind the filter, and a board that never answers stays starting:
    # no standing banner and no "AEB turning off" on a press, stopped or rolling
    car_events = _car_events(sp_flags=MazdaFlagsSP.CAN_FILTER)
    for standstill in (True, False):
      for _ in range(3):
        events_sp = _update(car_events, "starting", ButtonType.accelCruise, standstill=standstill)
        assert not events_sp.zp.has(EventNameZP.stockEcuInitializing)
        assert not events_sp.zp.has(EventNameZP.stockEcuNotReady)

  def test_the_filter_bit_on_another_brand_changes_nothing(self):
    car_events = _car_events('toyota', sp_flags=MazdaFlagsSP.CAN_FILTER)
    assert _update(car_events, "starting", standstill=True).zp.has(EventNameZP.stockEcuInitializing)

  def test_filter_ready_says_no_aeb_off(self):
    # fork: ready with the radar online (stockEcuOff stays False under the filter)
    car_events = _car_events(sp_flags=MazdaFlagsSP.CAN_FILTER)
    _update(car_events, "starting", stock_ecu_off=False)
    assert not _update(car_events, "ready", stock_ecu_off=False).zp.has(EventNameZP.stockEcuReady)

  def test_moving_clears_it(self):
    car_events = _car_events()
    assert _update(car_events, "starting", standstill=True).zp.has(EventNameZP.stockEcuInitializing)
    assert not _update(car_events, "starting", standstill=False).zp.has(EventNameZP.stockEcuInitializing)

  def test_uds_takeover_still_says_it(self):
    car_events = _car_events()
    assert _update(car_events, "starting", standstill=True).zp.has(EventNameZP.stockEcuInitializing)
    assert _update(car_events, "starting", ButtonType.accelCruise, standstill=True).zp.has(EventNameZP.stockEcuNotReady)

  @pytest.mark.parametrize("state", ["notNeeded", "parkToTakeOver", "stockCruiseOn", "ready", "restoring", "restored", "failed", "handedBack"])
  def test_only_the_starting_state(self, state):
    assert not _update(_car_events(), state, standstill=True).zp.has(EventNameZP.stockEcuInitializing)

  def test_ready_edge_fires_once(self):
    car_events = _car_events()
    assert not _update(car_events, "starting", standstill=True).zp.has(EventNameZP.stockEcuReady)
    assert _update(car_events, "ready").zp.has(EventNameZP.stockEcuReady)
    assert not _update(car_events, "ready").zp.has(EventNameZP.stockEcuReady)
    # a returned radar (accFaulted) and a fresh ownership: told again
    _update(car_events, "starting")
    assert _update(car_events, "ready").zp.has(EventNameZP.stockEcuReady)

  def test_ready_with_the_stock_ecu_online_says_nothing(self):
    # a stock ECU kept online: ready with AEB on, so no "AEB off"
    car_events = _car_events()
    _update(car_events, "starting", stock_ecu_off=False)
    assert not _update(car_events, "ready", stock_ecu_off=False).zp.has(EventNameZP.stockEcuReady)
    assert not _update(car_events, "ready", stock_ecu_off=False).zp.has(EventNameZP.stockEcuReady)

  def test_longitudinal_handed_back_is_told_once_and_asks_nothing(self):
    # the radar race taken off the car mid-drive (race_trial.py): one line, then SET engages the car's cruise as ever
    car_events = _car_events()
    _update(car_events, "notNeeded")
    assert _update(car_events, "handedBack").zp.has(EventNameZP.raceOff)
    events = _update(car_events, "handedBack", button=ButtonType.setCruise)
    assert not events.zp.has(EventNameZP.raceOff) and not events.zp.has(EventNameZP.stockEcuNotReady)

  def test_longitudinal_handed_back_disengages_with_its_own_words(self):
    machine = StateMachine()
    machine.state = log.SelfdriveState.OpenpilotState.enabled
    events_sp = EventsSP()
    events_sp.zp.add(EventNameZP.raceOff)
    enabled, _ = machine.update(EngagementEvents(Events(), events_sp))
    assert not enabled and ET.IMMEDIATE_DISABLE in machine.current_alert_types
    assert _lines(EventNameZP.raceOff) == {ET.IMMEDIATE_DISABLE: "Longitudinal Failed: Use Mazda Cruise", ET.PERMANENT: "Using Mazda cruise this drive"}

  @pytest.mark.parametrize("state, race_lost, cruise_fault, race_lost_event", [
    ("notNeeded", "radarTaken", False, True),    # a lost race: its own words
    ("handedBack", "frozen", False, False),      # the one that ended the trial: raceOff's
    ("notNeeded", "inhibit", True, False),       # the PCM's own inhibit is a cruise fault
    ("notNeeded", "none", True, False),          # and so is any other
  ])
  def test_a_lost_race_is_not_a_cruise_fault(self, state, race_lost, cruise_fault, race_lost_event):
    CS_SP = _car_state_sp(state)
    CS_SP.zoompilot.raceLost = race_lost
    events = Events()
    events.add(EventName.accFaulted)
    events_sp = _car_events().update(structs.CarState(), events, CS_SP)
    assert events.has(EventName.accFaulted) == cruise_fault
    assert events_sp.zp.has(EventNameZP.raceLost) == race_lost_event

  def test_a_lost_race_ends_and_refuses_engagement(self):
    events_sp = EventsSP()
    events_sp.zp.add(EventNameZP.raceLost)
    machine = StateMachine()
    machine.state = log.SelfdriveState.OpenpilotState.enabled
    assert machine.update(EngagementEvents(Events(), events_sp)) == (False, False)
    pressing = Events()
    pressing.add(EventName.buttonEnable)
    assert machine.update(EngagementEvents(pressing, events_sp)) == (False, False) and ET.NO_ENTRY in machine.current_alert_types
    assert machine.update(EngagementEvents(pressing, EventsSP()))[0]   # the race is back
    assert _lines(EventNameZP.raceLost) == {ET.IMMEDIATE_DISABLE: "Longitudinal Fault: Engage Again", ET.NO_ENTRY: "Longitudinal Fault"}

  def test_our_other_no_entries_do_not_refuse_engagement(self):
    events_sp = EventsSP()
    events_sp.zp.add(EventNameZP.stockLkasOff)
    assert events_sp.zp.contains(ET.NO_ENTRY) and not EngagementEvents(Events(), events_sp).contains(ET.NO_ENTRY)

  def test_boot_straight_into_ready_is_still_told(self):
    # first frame of a session already owned (comma restart onroad adopting a quiet radar)
    assert _update(_car_events(), "ready").zp.has(EventNameZP.stockEcuReady)

  def test_shape(self):
    initializing = EVENTS_ZP[EventNameZP.stockEcuInitializing][ET.PERMANENT](structs.CarParams(), structs.CarState(), {'carStateSP': _car_state_sp("starting")},
                                                                             False, 0, None)
    ready = EVENTS_ZP[EventNameZP.stockEcuReady][ET.PERMANENT]
    assert initializing.audible_alert == AudibleAlert.none
    assert ready.audible_alert == AudibleAlert.prompt
    assert ready.priority >= EVENTS_ZP[EventNameZP.stockEcuNotReady][ET.PERMANENT](
      structs.CarParams(), structs.CarState(), {'carStateSP': _car_state_sp("starting")}, False, 0, None).priority
    assert {initializing.alert_text_1, initializing.alert_text_2} == {"Longitudinal Enabling", "Stay stopped"}
    assert {ready.alert_text_1, ready.alert_text_2} == {"Longitudinal Ready", "Car's radar disabled"}
    assert ready.duration == int(2. / DT_CTRL)

  def test_both_show_with_nothing_engaged(self):
    car_events = _car_events()
    _update(car_events, "starting", standstill=True)
    assert _shown(_update(car_events, "starting", standstill=True), "starting") == ["stockEcuInitializing/permanent"]
    assert _shown(_update(car_events, "ready"), "ready") == ["stockEcuReady/permanent"]

  def test_before_selfdrived_initializes(self):
    # selfdrived runs the stock ECU block ahead of its init gate; the ready edge carries over
    car_events = _car_events()
    for state, standstill, expected in (("starting", True, True), ("starting", False, False), ("notNeeded", True, False)):
      CS = structs.CarState(standstill=standstill)
      events_sp = EventsSP()
      car_events.update_stock_ecu(CS, _car_state_sp(state), events_sp)
      assert events_sp.zp.has(EventNameZP.stockEcuInitializing) == expected
    car_events.update_stock_ecu(structs.CarState(), _car_state_sp("ready"), EventsSP())
    assert not _update(car_events, "ready").zp.has(EventNameZP.stockEcuReady)  # told once, pre-init

  def test_not_covered_by_the_boot_banners(self):
    # startup (LOWER, frame 0) and the big model banner (LOW, raised later) both lose to it
    machine = StateMachine()
    machine.update(Events())
    sm = {'carStateSP': _car_state_sp("starting"), 'modelDataV2SP': messaging.new_message('modelDataV2SP').modelDataV2SP}
    args = [structs.CarParams(), structs.CarState(), sm, False, 0, None]
    startup, initializing, big_model = Events(), EventsSP(), EventsSP()
    startup.add(EventName.startup)
    initializing.zp.add(EventNameZP.stockEcuInitializing)
    big_model.add(EventNameSP.bigModelReady)
    AM = AlertManager()
    for frame, events in enumerate((startup, initializing, big_model)):
      AM.add_many(frame, events.create_alerts(machine.current_alert_types, args))
    AM.process_alerts(2, set())
    assert AM.current_alert.alert_type == "stockEcuInitializing/permanent"


class TestStockCruiseChimes:
  """The car's own cruise on the stock radar plays nothing itself (route 0000012e): openpilot
  mirrors its engagement with the sound-only engage and disengage chimes, once per edge."""

  def test_engage_and_disengage_chime_once(self):
    car_events = _car_events()
    _update(car_events, "notNeeded")
    assert _update(car_events, "stockCruiseOn").zp.has(EventNameZP.longitudinalEnableChime)
    held = _update(car_events, "stockCruiseOn")
    assert not held.zp.has(EventNameZP.longitudinalEnableChime) and not held.zp.has(EventNameZP.longitudinalDisableChime)
    assert _update(car_events, "notNeeded").zp.has(EventNameZP.longitudinalDisableChime)
    assert not _update(car_events, "notNeeded").zp.has(EventNameZP.longitudinalDisableChime)

  def test_end_of_drive_hand_back_under_the_car_cruise_is_silent(self):
    car_events = _car_events()
    _update(car_events, "stockCruiseOn")
    assert not _update(car_events, "restored").zp.has(EventNameZP.longitudinalDisableChime)

  @pytest.mark.parametrize("state", ["notNeeded", "parkToTakeOver", "starting", "ready", "restoring", "restored", "failed"])
  def test_other_states_are_silent(self, state):
    car_events = _car_events()
    _update(car_events, "notNeeded")
    events_sp = _update(car_events, state)
    assert not events_sp.zp.has(EventNameZP.longitudinalEnableChime) and not events_sp.zp.has(EventNameZP.longitudinalDisableChime)


def _update_silenced(car_events: CarSpecificEventsSP, silenced: bool, state: str = "notNeeded", setting_off: bool = False):
  CS_SP = messaging.new_message('carStateSP').carStateSP
  CS_SP.zoompilot.stockEcu = state
  CS_SP.zoompilot.stockEcuOff = silenced
  CS_SP.zoompilot.aebSettingOff = setting_off
  return car_events.update(structs.CarState(), Events(), CS_SP)


class TestStockEcuHandedBack:
  """The stock ECU back in its default session (Mazda AEB on again) is said once, with a chime."""

  def test_said_once_on_the_edge(self):
    car_events = _car_events()
    assert not _update_silenced(car_events, False).zp.has(EventNameZP.stockEcuHandedBack)
    assert not _update_silenced(car_events, True, "ready").zp.has(EventNameZP.stockEcuHandedBack)
    assert _update_silenced(car_events, False, "restoring").zp.has(EventNameZP.stockEcuHandedBack)
    assert not _update_silenced(car_events, False, "restoring").zp.has(EventNameZP.stockEcuHandedBack)

  def test_not_said_while_the_driver_has_aeb_off(self):
    car_events = _car_events()
    _update_silenced(car_events, True, "ready", setting_off=True)
    assert not _update_silenced(car_events, False, "restoring", setting_off=True).zp.has(EventNameZP.stockEcuHandedBack)

  def test_shape(self):
    alert = EVENTS_ZP[EventNameZP.stockEcuHandedBack][ET.PERMANENT]
    assert (alert.alert_text_1, alert.alert_text_2) == ("AEB on", "radar back to car")
    assert alert.audible_alert == AudibleAlert.prompt


class TestAlphaLongNextStop:
  """RES registered as a request for alpha long is said once, with a soft chime, while driving."""

  def update(self, car_events, requested, standstill=False):
    CS_SP = messaging.new_message('carStateSP').carStateSP
    CS_SP.zoompilot.alphaLongRequested = requested
    CS = structs.CarState()
    CS.standstill = standstill
    return car_events.update(CS, Events(), CS_SP)

  def test_said_once_per_request(self):
    car_events = _car_events()
    assert not self.update(car_events, False).zp.has(EventNameZP.alphaLongNextStop)
    assert self.update(car_events, True).zp.has(EventNameZP.alphaLongNextStop)
    assert not self.update(car_events, True).zp.has(EventNameZP.alphaLongNextStop)
    assert not self.update(car_events, True, standstill=True).zp.has(EventNameZP.alphaLongNextStop)
    assert not self.update(car_events, True).zp.has(EventNameZP.alphaLongNextStop)  # same request
    self.update(car_events, False)
    assert self.update(car_events, True).zp.has(EventNameZP.alphaLongNextStop)  # a new one

  def test_pressed_at_a_stop_is_said_on_pulling_away(self):
    car_events = _car_events()
    assert not self.update(car_events, True, standstill=True).zp.has(EventNameZP.alphaLongNextStop)
    assert self.update(car_events, True).zp.has(EventNameZP.alphaLongNextStop)

  def test_shape(self):
    alert = EVENTS_ZP[EventNameZP.alphaLongNextStop][ET.PERMANENT]
    assert (alert.alert_text_1, alert.alert_text_2) == ("Alpha long", "next stop, 2 s")
    assert alert.audible_alert == AudibleAlert.prompt


class TestSoundOnce:
  """An AEB message interrupted by another alert (the car's cruise engage chime, a gear change)
  comes back silent, not with a second chime (route 00000133, 163.3 s and 271.2 s)."""

  @staticmethod
  def entry(event, name):
    alert = copy.copy(EVENTS_ZP[event][ET.PERMANENT])
    alert.alert_type = f"{name}/permanent"
    return alert

  def run(self, ours):
    from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
    chime = self.entry(EventNameZP.longitudinalEnableChime, "longitudinalEnableChime")
    am, sounds = AlertManager(), []
    for frame in range(ours.duration - 5):
      am.add_many(frame, [ours] if frame == 0 else [chime] if frame == 50 else [])
      am.process_alerts(frame, set())
      if am.current_alert.alert_text_1 == ours.alert_text_1:
        sounds.append(am.current_alert.audible_alert)
    return sounds

  @pytest.mark.parametrize("event", ["stockEcuReady", "stockEcuHandedBack", "alphaLongNextStop", "stockEcuLostIdle"])
  def test_back_silent_after_an_interruption(self, event):
    sounds = self.run(self.entry(getattr(EventNameZP, event), event))
    assert sounds[0] == AudibleAlert.prompt and sounds[-1] == AudibleAlert.none
    assert len(sounds) < self.entry(getattr(EventNameZP, event), event).duration - 5  # it was interrupted

  def test_other_alerts_keep_their_sound(self):
    ours = self.entry(EventNameZP.stockEcuHandedBack, "notSoundOnce")
    ours.sound_once = False
    sounds = self.run(ours)
    assert sounds[-1] == AudibleAlert.prompt


class TestStockEcuTextFits:
  """mici sizes the first line by length: 12 characters or fewer is one line at its largest font.
  The no-entry's big line there is the action (mici swaps the two), so it must stay that short."""

  def test_actions_are_one_big_line(self):
    # STOCK_ECU_ALERT_TEXT, stockEcuInitializing and stockEcuReady carry upstream's wording as it is (merge 2026-11-30)
    for event in (EventNameZP.stockEcuHandedBack, EventNameZP.alphaLongNextStop):
      assert len(EVENTS_ZP[event][ET.PERMANENT].alert_text_1) <= 12
class TestStockCruiseFailed:
  """A stop that went ahead on a failed hand-back leaves stock cruise blocked until ignition:
  the next session says so for as long as it runs."""

  def test_raised_every_frame_of_the_next_session(self):
    car_events = _car_events(**{FAILED_KEY: True})
    for state in ("notNeeded", "notNeeded", "starting"):
      assert _update(car_events, state).zp.has(EventNameZP.stockCruiseFailed)

  def test_not_without_the_flag(self):
    assert not _update(_car_events(), "notNeeded").zp.has(EventNameZP.stockCruiseFailed)

  def test_shape(self):
    alert = EVENTS_ZP[EventNameZP.stockCruiseFailed][ET.PERMANENT]
    assert {alert.alert_text_1, alert.alert_text_2} == {"Stock Cruise Failed", "Restart the car"}
    assert alert.audible_alert == AudibleAlert.prompt

  def test_shows_with_nothing_engaged(self):
    events_sp = _update(_car_events(**{FAILED_KEY: True}), "notNeeded")
    assert _shown(events_sp, "notNeeded") == ["stockCruiseFailed/permanent"]


class TestRaceReadWording:
  """The radar race waiting for the panda to measure the PCM's read: the takeover's states, its own words."""

  @staticmethod
  def _alert(state: str, standstill: bool):
    CS = structs.CarState()
    CS.standstill = standstill
    CS_SP = _car_state_sp(state)
    CS_SP.zoompilot.raceRead = "waiting"
    alert = EVENTS_ZP[EventNameZP.stockEcuNotReady][ET.PERMANENT](structs.CarParams(), CS, {'carStateSP': CS_SP}, False, 0, None)
    return {alert.alert_text_1, alert.alert_text_2}

  @pytest.mark.parametrize("state, standstill, expected", [
    ("starting", True, {"Calibrating Radar", "Stay stopped"}),
    ("starting", False, {"Radar Not Ready", "Stop to calibrate"}),
    ("parkToTakeOver", False, {"Radar Not Ready", "Stop to calibrate"}),
    ("stockCruiseOn", False, {"Radar Not Ready", "Turn off cruise"}),
  ])
  def test_a_press_names_the_race(self, state, standstill, expected):
    assert self._alert(state, standstill) == expected

  def test_stopped_and_measuring_shows_the_races_line(self):
    car_events = _car_events()
    for _ in range(3):
      assert _update(car_events, "starting", standstill=True, race_read="waiting").zp.has(EventNameZP.stockEcuInitializing)
    for race_read, expected in (("waiting", {"Calibrating Radar", "Stay stopped"}), ("none", {"Longitudinal Enabling", "Stay stopped"})):
      CS_SP = _car_state_sp("starting")
      CS_SP.zoompilot.raceRead = race_read
      alert = EVENTS_ZP[EventNameZP.stockEcuInitializing][ET.PERMANENT](structs.CarParams(), structs.CarState(), {'carStateSP': CS_SP}, False, 0, None)
      assert {alert.alert_text_1, alert.alert_text_2} == expected

  def test_no_banner_while_only_the_pandas_first_word_is_missing(self):
    # a drive with a stored read, 12-30: "Calibrating Radar" for up to a second on 22 of 35 starts, with nothing to wait for
    assert not _update(_car_events(), "starting", standstill=True, race_read="linking").zp.has(EventNameZP.stockEcuInitializing)

  def test_one_line_when_the_measurement_lands(self):
    car_events = _car_events()
    _update(car_events, "starting", standstill=True, race_read="waiting")
    events_sp = _update(car_events, "notNeeded", standstill=True, race_read="measured")
    assert events_sp.zp.has(EventNameZP.raceReadReady)
    assert not events_sp.zp.has(EventNameZP.stockEcuReady)
    assert not _update(car_events, "notNeeded", standstill=True, race_read="measured").zp.has(EventNameZP.raceReadReady)
    alert = EVENTS_ZP[EventNameZP.raceReadReady][ET.PERMANENT]
    assert {alert.alert_text_1, alert.alert_text_2} == {"Radar Ready", "Calibrated"}

  def test_no_line_on_a_drive_that_never_waited(self):
    # a later drive measures silently; a wait that ends without a measurement says nothing either
    car_events = _car_events()
    assert not _update(car_events, "notNeeded", race_read="measured").zp.has(EventNameZP.raceReadReady)
    car_events = _car_events()
    _update(car_events, "starting", standstill=True, race_read="waiting")
    assert not _update(car_events, "notNeeded", standstill=True, race_read="none").zp.has(EventNameZP.raceReadReady)


def _lost_update(car_events: CarSpecificEventsSP, state: str, lost: bool, engaged: bool):
  CS = structs.CarState()
  CS.cruiseState.enabled = engaged
  CS_SP = messaging.new_message('carStateSP').carStateSP
  CS_SP.zoompilot.stockEcu = state
  CS_SP.zoompilot.stockEcuLost = lost
  return car_events.update(CS, Events(), CS_SP)


class TestFilterAlertsSoundOnce:
  def test_registered(self):
    for event in (EventNameZP.radarLostCameraOnly, EventNameZP.stockEcuLost, EventNameZP.stockEcuLostIdle):
      assert EVENTS_ZP[event][ET.PERMANENT].sound_once


class TestStockEcuLost:
  """fork: behind Mazda's Smart CAN Filter a lost board drops the car's cruise with no fault, and MADS strips
  pcmDisable's chime: the loss is said once, loud if openpilot was engaged within the last 0.5 s."""

  def _events(self, engaged: bool):
    car_events = _car_events(sp_flags=MazdaFlagsSP.CAN_FILTER)
    assert not _lost_update(car_events, "ready", False, engaged).zp.events
    # the loss frame: carstate already shows the cruise dropped
    first = _lost_update(car_events, "restoring", True, False)
    later = [_lost_update(car_events, s, True, False) for s in ("restoring", "restored", "restored")]
    return first, later

  def test_loud_once_when_engaged(self):
    first, later = self._events(engaged=True)
    assert first.zp.has(EventNameZP.stockEcuLost) and not first.zp.has(EventNameZP.stockEcuLostIdle)
    assert not any(e.zp.has(EventNameZP.stockEcuLost) or e.zp.has(EventNameZP.stockEcuLostIdle) for e in later)

  def test_loud_when_carstatesp_trails_carstate(self):
    # selfdrived reads carState first; carStateSP can be a frame behind it, after the cruise already dropped
    car_events = _car_events(sp_flags=MazdaFlagsSP.CAN_FILTER)
    _lost_update(car_events, "ready", False, True)
    assert not _lost_update(car_events, "ready", False, False).zp.events
    assert _lost_update(car_events, "restoring", True, False).zp.has(EventNameZP.stockEcuLost)

  def test_quiet_past_the_window(self):
    car_events = _car_events(sp_flags=MazdaFlagsSP.CAN_FILTER)
    _lost_update(car_events, "ready", False, True)
    for _ in range(CarSpecificEventsSP.LOST_ENGAGED_FRAMES):
      _lost_update(car_events, "ready", False, False)
    assert _lost_update(car_events, "restoring", True, False).zp.has(EventNameZP.stockEcuLostIdle)

  def test_window_is_half_a_second(self):
    assert CarSpecificEventsSP.LOST_ENGAGED_FRAMES == int(0.5 / DT_CTRL)

  def test_quiet_once_when_not_engaged(self):
    # also the board that never confirmed: 10 s of starting, then lost
    first, later = self._events(engaged=False)
    assert first.zp.has(EventNameZP.stockEcuLostIdle) and not first.zp.has(EventNameZP.stockEcuLost)
    assert not any(e.zp.has(EventNameZP.stockEcuLostIdle) for e in later)

  def test_a_handback_says_nothing(self):
    car_events = _car_events(sp_flags=MazdaFlagsSP.CAN_FILTER)
    for state in ("ready", "restoring", "restored", "notNeeded"):
      events = _lost_update(car_events, state, False, False)
      assert not events.zp.has(EventNameZP.stockEcuLost) and not events.zp.has(EventNameZP.stockEcuLostIdle)

  def test_shapes(self):
    loud = EVENTS_ZP[EventNameZP.stockEcuLost][ET.PERMANENT]
    # events_zp writes the car enum's warningImmediate (5): the selfdrive enum's warningImmediateSystem
    assert loud.audible_alert == AudibleAlert.warningImmediateSystem and loud.alert_text_1 == "Cruise Lost"
    quiet = EVENTS_ZP[EventNameZP.stockEcuLostIdle][ET.PERMANENT]
    assert quiet.audible_alert == AudibleAlert.prompt
    radar = EVENTS_ZP[EventNameZP.radarLostCameraOnly][ET.PERMANENT]
    assert radar.alert_text_1 == "Radar lost" and radar.audible_alert == AudibleAlert.prompt

  @pytest.mark.parametrize("event", ["stockEcuLost", "stockEcuLostIdle", "radarLostCameraOnly"])
  def test_shows_with_nothing_engaged(self, event):
    # MADS lateral on, selfdrived already disengaged by the dropped cruise: PERMANENT still reaches the driver
    events_sp = EventsSP()
    events_sp.zp.add(getattr(EventNameZP, event))
    assert _shown(events_sp, "restoring") == [f"{event}/permanent"]
