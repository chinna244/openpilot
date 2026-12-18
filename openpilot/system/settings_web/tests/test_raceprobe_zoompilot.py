"""Developer > Radar Race Test and C4 > zoompilot on the phone.

Race test: the C4's own page rules (race_probe/view.py) decide what may be sent; the page's poll is the heartbeat
(RaceProbePage) that holds the C4 offroad and keeps a run going, only where the C4's page may (offroad, or stopped in
park), and only on a Mazda with openpilot longitudinal; a start goes only from a page that holds the C4, as a command
raceprobed itself takes. zoompilot: only a drive still new on the C4 is queued, through zoomlink's own outbox."""
import datetime
import random

import pytest

from opendbc.car.structs import car
import openpilot.system.settings_web.settings_web as sw
from openpilot.sunnypilot.system.race_probe import raceprobed, view as race_view
from openpilot.sunnypilot.zoomlink import outbox, view as zp_view
from openpilot.system.settings_web.tests.test_epsflash import P, Clock

IDLE = {"state": "idle"}
RUNNING = {"state": "running", "progress": 0.25, "eta_s": 1800}


class TestRaceProbe:
  @pytest.fixture(autouse=True)
  def _env(self, monkeypatch):
    self.params = P()
    self.clock = Clock()
    monkeypatch.setattr(sw, "params", self.params)
    monkeypatch.setattr(sw, "APP", None)
    monkeypatch.setattr(sw.time, "monotonic", self.clock)
    monkeypatch.setattr(sw, "_race", {"pages": {}, "wrote": None})
    monkeypatch.setattr(outbox, "queued", lambda name: False)
    self.car("mazda", True)
    self.params.put_bool("IsOffroad", True)
    self.status(IDLE)

  def car(self, brand, op_long):
    cp = car.CarParams.new_message(brand=brand, openpilotLongitudinalControl=op_long)
    self.params.put("CarParamsPersistent", cp.to_bytes())

  def status(self, st):
    self.params.put("RaceProbeStatus", {**st, "t": self.clock.t})

  def drive(self, speed=8.0, gear="drive", enabled=True):
    self.params.put_bool("IsOffroad", False)
    sw.APP = type("A", (), {"live": {"t": self.clock.t, "speed": speed, "gear": gear, "enabled": enabled}})()

  def open(self, page="p1"):
    return sw.raceprobe_state(page=page)

  def act(self, page="p1", **body):
    return sw.raceprobe_action({"page": page, **body})[0]

  def sent(self):
    return self.params.get("RaceProbeCommand")

  def test_poll_holds_offroad_and_start_is_a_command_raceprobed_takes(self, tmp_path):
    s = self.open()
    assert s["offered"] and s["held"] and self.params.get("RaceProbePage") == self.clock.t
    assert [b["action"] for b in s["buttons"]] == ["start"] and s["buttons"][0]["enabled"]
    assert self.act(action="start")
    # raceprobed itself, on the same clock: it takes the command and, with the page held, begins a run
    d = raceprobed.Daemon(self.params, now=self.clock, root=str(tmp_path))
    d.tick()
    assert d.state != "idle"

  def test_not_offered_off_a_mazda_or_without_openpilot_longitudinal(self):
    for brand, op_long in (("toyota", True), ("mazda", False)):
      self.car(brand, op_long)
      s = self.open()
      assert not s["offered"] and not s["held"]
      assert not self.act(action="start")
      assert self.sent() is None and self.params.get("RaceProbePage") is None

  def test_no_hold_or_start_while_driving_hold_when_stopped_in_park(self):
    self.drive()
    assert not self.open()["held"] and not self.act(action="start")
    assert self.params.get("RaceProbePage") is None and self.sent() is None
    self.drive(speed=0.0, gear="park", enabled=False)
    assert self.open()["held"] and self.act(action="start")

  def test_start_only_from_an_open_page(self):
    assert not self.act(action="start")              # never polled
    self.open()
    assert not self.act(page="other", action="start")
    self.clock.t += sw.EPS_FRESH_S + 0.1             # this page stopped polling
    self.status(IDLE)
    assert not self.act(action="start")
    assert self.sent() is None

  def test_a_link_poll_never_holds(self):
    s = sw.raceprobe_state(page=None)
    assert not s["held"] and self.params.get("RaceProbePage") is None

  def test_running_offers_stop_only_and_stop_needs_no_hold(self):
    self.status(RUNNING)
    s = self.open()
    assert [b["action"] for b in s["buttons"]] == ["stop"] and s["bar"] == 0.25
    assert not self.act(action="start")
    self.drive()                                     # whatever the car, a stop always goes
    assert self.act(page="gone", action="stop") and self.sent()["cmd"] == "stop"

  def test_leave_ends_the_hold_unless_another_page_still_holds(self):
    self.open("p1")
    self.open("p2")
    sw.raceprobe_action({"action": "leave", "page": "p1"})
    assert self.params.get("RaceProbePage") is not None
    sw.raceprobe_action({"action": "leave", "page": "p2"})
    assert self.params.get("RaceProbePage") is None

  def test_hold_ends_after_the_c4_page_timeout_unless_a_run_is_on(self):
    self.open()
    for _ in range(int(sw.RACE_HOLD_MAX_S) // 5 + 1):
      self.clock.t += 5
      self.status(IDLE)
      s = self.open()
    assert not s["held"]
    sw._race["pages"].clear()
    self.open()
    for _ in range(int(sw.RACE_HOLD_MAX_S) // 5 + 1):
      self.clock.t += 5
      self.status(RUNNING)
      s = self.open()
    assert s["held"]

  def test_car_leaving_park_releases_the_hold_unless_a_run_is_on(self):
    self.open()
    self.status({**IDLE, "drive": True})           # raceprobed saw the car move: the C4's page closes itself
    s = self.open()
    assert not s["held"] and not s["may_hold"] and not self.act(action="start")
    self.status({**RUNNING, "drive": True})        # a run ends by itself (interrupted); the hold stays until then
    assert self.open()["held"]

  def test_leave_keeps_the_c4_pages_own_heartbeat(self):
    self.open()
    self.clock.t += 0.5
    self.params.put("RaceProbePage", self.clock.t)  # the C4's own page, open too
    sw.raceprobe_action({"action": "leave", "page": "p1"})
    assert self.params.get("RaceProbePage") == self.clock.t

  def test_a_page_that_died_without_leave_does_not_make_a_new_one_stale(self):
    self.params.remove("RaceProbeStatus")
    self.open("dead")
    self.clock.t += 600
    s = self.open("new")                           # raceprobed's first status is still on its way: not "not running"
    assert s["title"].lower() != "not running" and "dead" not in sw._race["pages"]

  def test_card_is_the_c4_card(self):
    for st in (IDLE, RUNNING, {"state": "waiting", "blocker": "park"}, {"state": "idle", "end": "error", "why": "bus_errors"}):
      self.status(st)
      s = self.open()
      c = race_view.card(self.params.get("RaceProbeStatus"), False, "")
      assert s["title"].lower() == c.title and s["detail"] == c.detail

  def test_fuzz_no_command_from_a_page_that_does_not_hold(self):
    rng = random.Random(7)
    for _ in range(3000):
      self.params.pop("RaceProbeCommand", None)
      sw._race["pages"].clear()
      self.car(rng.choice(["mazda", "toyota"]), rng.random() < 0.8)
      if rng.random() < 0.5:
        self.params.put_bool("IsOffroad", True)
        sw.APP = None
      else:
        self.drive(speed=rng.choice([0.0, 5.0]), gear=rng.choice(["park", "drive"]), enabled=rng.random() < 0.5)
      st = rng.choice([IDLE, RUNNING, {"state": "waiting", "blocker": "engine"}])
      self.status({**st, "drive": True} if rng.random() < 0.3 else st)
      polled = rng.random() < 0.7
      held = self.open()["held"] if polled else False
      cur = self.params.get("RaceProbeStatus")
      if held and cur.get("drive"):
        assert race_view.running(cur)               # never a hold for a car that left park, but under a run
      self.clock.t += rng.choice([0.0, 1.0, 5.0])
      a = rng.choice(["start", "stop", "bogus"])
      ok = self.act(action=a)
      cmd = self.sent()
      if a == "start" and ok:
        assert held and sw._race_offered() and sw._eps_may_hold() and cmd["cmd"] == "start"
      if a == "bogus":
        assert not ok
      if not ok:
        assert cmd is None


class TestZoompilot:
  @pytest.fixture(autouse=True)
  def _env(self, monkeypatch):
    self.params = P()
    monkeypatch.setattr(sw, "params", self.params)
    t = datetime.datetime(2026, 12, 17, 9, 30)
    self.rows = [zp_view.Row("a--1", t, 12, "new", 0, "2 faults"), zp_view.Row("b--2", t, 5, "sending", 40),
                 zp_view.Row("c--3", t, 3, "sent", 0)]
    monkeypatch.setattr(zp_view, "rows", lambda: self.rows)
    monkeypatch.setattr(zp_view, "megabytes", lambda r: 321)
    self.sent = []
    monkeypatch.setattr(outbox, "send_drive", self.sent.append)

  def test_state_lists_the_drives(self):
    z = sw.zoompilot_state()
    assert z["sending"] == 1 and [d["route"] for d in z["drives"]] == ["a--1", "b--2", "c--3"]
    assert z["drives"][0]["issues"] == "2 faults" and z["drives"][1]["pct"] == 40
    assert sw.zoompilot_state(route="a--1")["megabytes"] == 321
    assert sw.zoompilot_state(route="nope")["megabytes"] is None

  def test_only_a_new_drive_on_the_c4_is_sent(self):
    assert sw.zoompilot_action({"action": "send", "route": "a--1"})[0] and self.sent == ["a--1"]
    for body in ({"action": "send", "route": "b--2"}, {"action": "send", "route": "c--3"}, {"action": "send", "route": "x--9"},
                 {"action": "send", "route": ["a--1"]}, {"action": "delete", "route": "a--1"}, {}):
      assert not sw.zoompilot_action(body)[0], body
    assert self.sent == ["a--1"]
