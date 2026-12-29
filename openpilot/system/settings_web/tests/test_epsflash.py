"""Steering > EPS Firmware on the phone: the C4's own page rules (eps_flash/view.py) decide what may be sent, an erase needs
the hold confirmation, an action only goes from an open page that holds the C4 on a live flasher status, and the page's poll
holds the C4 offroad only where the C4's page may (offroad, or stopped in park), for at most as long as that page does."""
import json

import pytest

from opendbc.car.structs import car
import openpilot.system.settings_web.settings_web as sw

# upstream's fixture shape (test_mici_eps_flash.APP_STOCK): a stock EPS, backed up, that offers a flash
STOCK_READY = {"identity": {"where": "app", "f188": "KSD5-3210X-C-00", "modified": False}, "offers": {"flash": True, "backup": True},
               "gates_erase": [], "gates_backup": []}


class P(dict):
  """Params in memory (the JSON and FLOAT keys hold their Python values, as Params.get returns them)"""
  def get(self, k, return_default=False):
    return super().get(k)

  def get_bool(self, k):
    return bool(super().get(k))

  def put(self, k, v):
    self[k] = v

  def put_bool(self, k, v):
    self[k] = bool(v)

  def remove(self, k):
    self.pop(k, None)


class Clock:
  def __init__(self):
    self.t = 1000.0

  def __call__(self):
    return self.t


class TestEpsFlash:
  @pytest.fixture(autouse=True)
  def _env(self, monkeypatch):
    self.params = P()
    self.clock = Clock()
    monkeypatch.setattr(sw, "params", self.params)
    monkeypatch.setattr(sw, "APP", None)
    monkeypatch.setattr(sw.time, "monotonic", self.clock)
    monkeypatch.setattr(sw, "_eps", {"pages": {}})
    self.brand("mazda")
    self.params.put_bool("IsOffroad", True)
    self.status(STOCK_READY)

  def brand(self, brand):
    cp = car.CarParams.new_message(brand=brand, carFingerprint="MAZDA_CX5_2022" if brand == "mazda" else "MOCK")
    self.params.put("CarParamsPersistent", cp.to_bytes())

  def status(self, st):
    self.params.put("EpsFlashStatus", {**st, "t": self.clock.t})

  def sent(self):
    return self.params.get("EpsFlashCommand")

  def drive(self, enabled=True, speed=8.0, gear="drive"):
    self.params.put_bool("IsOffroad", False)
    sw.APP = type("A", (), {"live": {"t": self.clock.t, "speed": speed, "gear": gear, "enabled": enabled}})()

  def open(self, page="p1"):
    return sw.epsflash_state(page=page)

  def act(self, **body):
    return sw.epsflash_action({"page": "p1", **body})[0]

  # the hold
  def test_page_poll_holds_offroad_and_reads_the_eps_once(self):
    s = self.open()
    assert s["mazda"] and s["held"]
    assert self.params.get("EpsFlashPage") == self.clock.t
    assert self.sent()["cmd"] == "identify"
    self.params.remove("EpsFlashCommand")
    self.clock.t += 1
    self.open()
    assert self.sent() is None          # the next poll of the same opening reads nothing again

  def test_a_new_opening_reads_again(self):
    self.open()
    self.params.remove("EpsFlashCommand")
    self.clock.t += sw.EPS_PAGE_GAP_S + 1
    self.open()
    assert self.sent()["cmd"] == "identify"

  def test_a_plain_read_holds_nothing(self):
    s = sw.epsflash_state()
    assert not s["held"] and self.params.get("EpsFlashPage") is None and self.sent() is None

  def test_driving_never_holds(self):
    self.drive()
    s = self.open()
    assert not s["held"] and not s["may_hold"] and self.params.get("EpsFlashPage") is None

  def test_stopped_in_park_may_hold(self):
    self.drive(enabled=False, speed=0., gear="park")
    assert self.open()["held"]

  def test_the_hold_ends_after_the_c4_pages_limit(self):
    s = self.open()
    for _ in range(int(sw.EPS_HOLD_MAX_S) + 5):
      self.clock.t += 1
      s = self.open()
    assert not s["held"]

  def test_a_running_job_keeps_the_hold(self):
    s = self.open()
    for _ in range(int(sw.EPS_HOLD_MAX_S) + 5):
      self.clock.t += 1
      self.status({**STOCK_READY, "state": "running", "action": "backup"})
      s = self.open()
    assert s["held"]

  def test_one_page_leaving_keeps_anothers_hold(self):
    self.open("a")
    self.open("b")
    assert sw.epsflash_action({"action": "leave", "page": "a"})[0]
    assert self.params.get("EpsFlashPage") is not None
    assert sw.epsflash_action({"action": "leave", "page": "b"})[0]
    assert self.params.get("EpsFlashPage") is None

  def test_car_leaving_park_releases_the_hold_unless_a_job_runs(self):
    self.open()
    self.status({**STOCK_READY, "drive": True})     # epsflashd saw the car move: the C4's page closes itself
    s = self.open()
    assert not s["held"] and not s["may_hold"]
    self.status({**STOCK_READY, "state": "running", "action": "backup", "drive": True})
    assert self.open()["held"]                       # never under a job

  def test_leave_keeps_the_c4_pages_newer_heartbeat(self):
    self.open()
    self.clock.t += 0.5
    self.params.put("EpsFlashPage", self.clock.t)    # the C4's own page, open too
    sw.epsflash_action({"action": "leave", "page": "p1"})
    assert self.params.get("EpsFlashPage") == self.clock.t

  # what may be sent
  def test_not_a_mazda(self):
    self.brand("toyota")
    s = self.open()
    assert not s["mazda"] and not s["held"]
    assert not self.act(action="backup") and self.sent() is None

  def test_only_the_buttons_the_c4_page_shows(self):
    self.open()
    self.params.remove("EpsFlashCommand")
    # a stock EPS that offers a flash shows "install" only; backup is not offered then
    for body in ({"action": "backup"}, {"action": "restore_stock", "confirm": "restore_stock"}, {"action": "identify"},
                 {"action": "log"}, {"action": "rm -rf"}):
      assert not self.act(**body)
    assert self.sent() is None

  def test_an_erase_needs_the_hold_confirmation(self):
    self.open()
    self.params.remove("EpsFlashCommand")
    assert not self.act(action="install")
    assert not self.act(action="install", confirm="backup")
    assert self.sent() is None
    assert self.act(action="install", confirm="install")
    assert self.sent()["cmd"] == "install"

  def test_gates_grey_an_action(self):
    self.status({**STOCK_READY, "gates_erase": ["ignition off: turn the ignition on"]})
    self.open()
    self.params.remove("EpsFlashCommand")
    assert not self.act(action="install", confirm="install") and self.sent() is None

  def test_backup_when_offered(self):
    self.status({**STOCK_READY, "offers": {"backup": True}})
    self.open()
    assert self.act(action="backup") and self.sent()["cmd"] == "backup"

  @pytest.mark.parametrize("case", ["no page", "another page", "page closed", "driving", "stale status"])
  def test_never_from_a_page_that_does_not_hold_the_c4(self, case):
    """A request left from another time (a stale tab, a replay) never queues an erase for the next park."""
    self.open()
    self.params.remove("EpsFlashCommand")
    body = {"action": "install", "confirm": "install"}
    if case == "no page":
      ok = sw.epsflash_action(body)[0]
    elif case == "another page":
      ok = sw.epsflash_action({**body, "page": "x"})[0]
    elif case == "page closed":
      self.clock.t += sw.EPS_FRESH_S + 1
      self.status(STOCK_READY)
      ok = self.act(**body)
    elif case == "driving":
      self.drive()
      ok = self.act(**body)
    else:
      self.clock.t += 2.0
      self.open()
      self.clock.t += 2.0
      self.open()                       # the page still polls, the flasher's status is 4 s old
      self.params.remove("EpsFlashCommand")
      ok = self.act(**body)
    assert not ok and self.sent() is None

  def test_stop_is_always_allowed_while_a_job_runs(self):
    self.status({**STOCK_READY, "state": "running", "action": "backup", "busy": True})
    assert sw.epsflash_action({"action": "stop"})[0]
    assert self.sent()["cmd"] == "stop"

  def test_a_command_is_one_the_flasher_takes(self):
    """The flasher drops a command without the boot and the time it was given in (epsflashd.stale_command)."""
    from openpilot.sunnypilot.system.eps_flash.epsflashd import stale_command
    self.open()
    assert self.sent()["cmd"] == "identify" and stale_command(self.sent()) is None
    assert self.act(action="install", confirm="install")
    assert stale_command(self.sent()) is None and "parked" not in self.sent()

  ANGLE = {"identity": {"where": "app", "f188": "KSD5+3210X+C+00", "modified": True, "recognized": True},
           "offers": {"update": True, "restore": True}, "gates_erase": [], "gates_backup": []}

  def test_v61_is_named_and_sent_as_the_c4_page_sends_it(self):
    self.status(self.ANGLE)
    b = {x["action"]: x for x in self.open()["buttons"]}
    assert b["update"]["title"] == "update to V6.1" and b["update"]["ask"].startswith("Update to V6.1?") and "install_v6" not in b
    self.params.remove("EpsFlashCommand")
    assert not self.act(action="update") and not self.act(action="update", confirm="install_v6") and self.sent() is None
    assert not self.act(action="install_v6", confirm="install_v6") and self.sent() is None          # not offered
    assert self.act(action="update", confirm="update")
    assert self.sent()["cmd"] == "update" and not {"rom", "build", "stage"} & set(self.sent())      # the flasher refuses a command with one

  def test_upstreams_v6_says_what_it_costs_and_has_its_own_confirmation(self):
    from openpilot.sunnypilot.system.eps_flash.session import V6_RESULT_SHA256
    st = {**self.ANGLE, "offers": {"restore": True, "other_v6": True}}
    st["identity"] = {**st["identity"], "f188": "KSD5+3210X+D+00", "result_sha256": V6_RESULT_SHA256}
    self.status(st)
    s = self.open()
    assert s["line"] == "V6.1" and [x["action"] for x in s["buttons"]] == ["restore_stock", "install_v6"]
    b = s["buttons"][1]
    assert b["title"] == b["slider"] == "install V6, less torque" and "less steering torque than V6.1 below about 35 mph" in b["ask"]
    assert "never been done on a car" in b["ask"] and "pdate" not in b["ask"]
    self.params.remove("EpsFlashCommand")
    for confirm in (None, "install", "update", True):
      assert not self.act(action="install_v6", confirm=confirm)
    assert not self.act(action="update", confirm="update") and self.sent() is None                  # V6.1 has no update
    assert self.act(action="install_v6", confirm="install_v6") and self.sent()["cmd"] == "install_v6"

  def test_the_parked_question_is_asked_and_only_an_answer_is_sent(self):
    self.status({**self.ANGLE, "ask_parked": True})
    b = {x["action"]: x for x in self.open()["buttons"]}
    assert b["restore_stock"]["parked"] and "engine off" in b["restore_stock"]["ask"]
    self.params.remove("EpsFlashCommand")
    for parked in (None, False, "yes", 1):
      assert not self.act(action="restore_stock", confirm="restore_stock", parked=parked)
    assert self.sent() is None
    assert self.act(action="restore_stock", confirm="restore_stock", parked=True) and self.sent()["parked"] is True
    # an answer nobody asked for is not passed on
    self.status(self.ANGLE)
    assert self.act(action="restore_stock", confirm="restore_stock", parked=True) and "parked" not in self.sent()

  def test_a_running_backup_can_be_stopped_without_the_hold(self):
    self.status({**STOCK_READY, "state": "running", "action": "backup", "busy": True, "pct": 40, "eta_s": 300})
    s = self.open()
    assert "40%" in s["line"] and [(b["action"], b["slider"]) for b in s["buttons"]] == [("stop", None)]
    assert s["buttons"][0]["ask"].startswith("Stop the backup?")
    self.status({**STOCK_READY, "state": "running", "action": "update", "busy": True})
    assert [(b["action"], b["ask"]) for b in self.open()["buttons"]] == [("stop", None)]   # no backup to ask about

  # what is shown
  def test_state_matches_the_c4_page_and_serialises(self):
    from openpilot.sunnypilot.system.eps_flash import view
    st = self.params.get("EpsFlashStatus")
    s = sw.epsflash_state()
    c = view.card(st, False)
    assert s["title"].lower() == c.title.lower() and s["line"] == c.detail
    assert [(b["action"], b["enabled"]) for b in s["buttons"]] == view.buttons(st)
    json.dumps(s)

  def test_the_guided_step_and_the_log_path_are_shown(self):
    self.status({**STOCK_READY, "log": "/data/eps_flash/VIN/logs/x.log", "battery_v": 12.6,
                 "car": {"ignition": False, "engine_off_s": 60.0, "rest_s": 120.0, "rested": False}})
    s = sw.epsflash_state()
    assert s["title"] == "Engine off" and s["line"].startswith("1:00 left.")
    assert s["log_path"] == "eps_flash/logs/x.log"

  def test_the_backup_reminder_and_the_eps_title(self):
    assert sw.epsflash_state()["note"] == ""
    self.status({**STOCK_READY, "backup": "/data/eps_flash/VIN/backup"})
    assert "copy it off the comma" in sw.epsflash_state()["note"].lower()
    self.status({"state": "failed", "action": "install", "result": {"reason": "programming"}})
    assert sw.epsflash_state()["title"] == "EPS not ready"

  @pytest.mark.parametrize("seed", range(200))
  def test_fuzz_a_command_only_from_a_page_holding_the_c4_now(self, seed):
    """Invariant: any command but stop is written only when the requesting page polled within EPS_FRESH_S, holds the C4
    (within its limit, offroad or stopped in park) and the flasher's status is live; the C4 is never held while driving."""
    import random
    rng = random.Random(seed)
    pages = ["a", "b"]
    last_poll = {}
    for _ in range(3000):
      self.clock.t += rng.choice([0.2, 0.5, 1.0, 2.0, 4.0, 12.0])
      r = rng.random()
      if r < 0.1:
        self.drive(enabled=rng.random() < 0.5, speed=rng.choice([0., 0., 5., 20.]), gear=rng.choice(["park", "drive"]))
      elif r < 0.2:
        self.params.put_bool("IsOffroad", True)
        sw.APP = None
      if rng.random() < 0.7:
        self.status(rng.choice([STOCK_READY, {**STOCK_READY, "offers": {"backup": True}}]))
      p = rng.choice(pages)
      if rng.random() < 0.5:
        s = self.open(p)
        last_poll[p] = (self.clock.t, s["held"])
        if s["held"]:
          assert sw._eps_may_hold()
      if rng.random() < 0.05:
        sw.epsflash_action({"action": "leave", "page": p})
        last_poll.pop(p, None)
      self.params.remove("EpsFlashCommand")
      a = rng.choice(["install", "backup", "restore_stock"])
      ok = sw.epsflash_action({"action": a, "confirm": a, "page": p})[0]
      st = self.params.get("EpsFlashStatus")
      if ok:
        t, held = last_poll.get(p, (-1e9, False))
        assert held and self.clock.t - t < sw.EPS_FRESH_S and sw._eps_may_hold() and self.clock.t - st["t"] <= 3.0
        assert self.sent()["cmd"] == a
      else:
        assert self.sent() is None
