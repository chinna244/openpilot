import itertools
import json
import os
import random
import time
from unittest import mock

import pytest

from opendbc.car.can_definitions import CanData
from opendbc.car.mazda.values import CAR, MazdaSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
from openpilot.sunnypilot.selfdrive.car import tire_pressure as TP
from openpilot.sunnypilot.selfdrive.car import tpms_read as T

CX5 = CAR.MAZDA_CX5_2022
DT = 0.01


def ok(did, raw):
  return bytes([4, 0x62, did >> 8, did & 0xFF, raw, 0, 0, 0])


class Drive:
  """card's loop at 100 Hz around the poller, with a cluster that answers by `answer(did)` after `delay` seconds."""
  def __init__(self, answer, delay=0.01, src=0, **kwargs):
    self.poller = T.TpmsPoller(kwargs.pop("fingerprint", CX5), **kwargs)
    self.answer, self.delay, self.src = answer, delay, src
    self.t = 1000.0
    self.sent: list[tuple[float, CanData]] = []
    self.pending: list[tuple[float, bytes]] = []
    self.events: list[dict] = []

  def run(self, seconds):
    with mock.patch.object(T.cloudlog, "event", lambda name, **kw: self.events.append({"name": name, **kw})):
      for _ in range(round(seconds / DT)):
        self.t += DT
        due = [(T.RX_ADDR, dat, self.src) for t, dat in self.pending if t <= self.t]
        self.pending = [(t, dat) for t, dat in self.pending if t > self.t]
        self.poller.recv([(0, [(0x9F, b"\x00" * 8, 0)]), (0, due)])
        out = self.poller.send(self.t)
        assert len(out) <= 1
        for m in out:
          self.sent.append((self.t, m))
          self.pending += [(self.t + self.delay, dat) for dat in self.answer(m.dat[2] << 8 | m.dat[3])]
    return self

  @property
  def psi(self):
    return [e["psi"] for e in self.events]


def test_four_pressures_every_period():
  d = Drive(lambda did: [ok(did, 0xB0 + (did & 0xF))]).run(T.PERIOD_S * 3 - 1)
  assert d.psi == [[36.0, 36.2, 36.4, 36.6]] * 3
  assert [m.dat.hex() for _, m in d.sent] == [f"03222a{x}00000000" for x in ("05", "06", "07", "08", "0a", "0b", "0c", "0d")] * 3
  starts = [t for t, m in d.sent if m.dat[3] == 5]
  assert starts[0] - 1000.0 < 0.1
  assert [e["celsius"] for e in d.events] == [[136, 137, 138, 139]] * 3
  assert all(b - a == pytest.approx(T.PERIOD_S, abs=2 * DT) for a, b in itertools.pairwise(starts))


def test_zero_is_an_answer():
  # sensors asleep: keep asking, they wake up when the car rolls
  d = Drive(lambda did: [ok(did, 0)]).run(T.PERIOD_S * 10 - 1)
  assert d.psi == [[0.0] * 4] * 10


@pytest.mark.parametrize(("delay", "psi"), [(T.REPLY_S - 0.05, [35.8] * 4), (T.REPLY_S + 0.05, [None])])
def test_a_slow_answer_is_waited_for(delay, psi):
  assert Drive(lambda did: [ok(did, 0xB4)], delay=delay).run(5).psi == [psi]


def test_silent_cluster_is_given_up_on():
  d = Drive(lambda did: []).run(T.PERIOD_S * 10)
  assert d.psi == [[None] * 1] * T.MAX_MISSES and len(d.sent) == T.MAX_MISSES
  assert [e["active"] for e in d.events] == [True, True, False]


def test_a_refusing_cluster_is_given_up_on():
  d = Drive(lambda did: [bytes([3, 0x7F, 0x22, 0x31, 0, 0, 0, 0])]).run(T.PERIOD_S * 10)
  assert d.psi == [[None] * 4] * T.MAX_MISSES


def test_one_good_round_resets_the_misses():
  d = Drive(lambda did: [])
  d.answer = lambda did: [ok(did, 0xB4)] if len(d.events) % 3 == 2 else []
  d.run(T.PERIOD_S * 12 - 1)
  assert len(d.events) == 12 and d.events[-1]["active"]


def test_pending_then_answer():
  d = Drive(lambda did: [bytes([3, 0x7F, 0x22, 0x78, 0, 0, 0, 0]), ok(did, 0xB4)]).run(5)
  assert d.psi == [[35.8] * 4]


@pytest.mark.parametrize("frame", [ok(0x2A0F, 1), bytes.fromhex("027e000000000000"), bytes.fromhex("10622a0501000000"), b"\x04", b""])
def test_other_frames_are_ignored(frame):
  assert Drive(lambda did: [frame]).run(5).psi == [[None]]


def test_other_bus_is_ignored():
  assert Drive(lambda did: [ok(did, 0xB4)], src=2).run(5).psi == [[None]]


@pytest.mark.parametrize("kwargs", [{"fingerprint": CAR.MAZDA_CX5}, {"fingerprint": CAR.MAZDA_CX9_2021}, {"fingerprint": "TOYOTA_RAV4_TSS2"},
                                    {"replay": True}])
def test_not_asked(kwargs):
  d = Drive(lambda did: [ok(did, 0xB4)], **kwargs).run(T.PERIOD_S * 3)
  assert not d.sent and not d.events


@pytest.mark.parametrize("name", ["parse_reply", "request"])
def test_never_raises(monkeypatch, name):
  monkeypatch.setattr(T, name, mock.Mock(side_effect=RuntimeError))
  d = Drive(lambda did: [ok(did, 0xB4)]).run(T.PERIOD_S * 3)
  assert not d.poller.active and len(d.sent) <= 1


def test_fuzz_only_the_eight_reads_and_one_at_a_time():
  rng = random.Random(0)
  allowed = {T.request(did) for did in T.DIDS + T.TEMP_DIDS}
  for _ in range(60):
    def answer(did):
      return [bytes(rng.choice([rng.randrange(256), 0x62, 0x7F, 0x22, 0x2A, did & 0xFF, 3, 4]) for _ in range(rng.randrange(9)))
              if rng.random() < 0.5 else ok(did, rng.randrange(256)) for _ in range(rng.randrange(4))]
    d = Drive(answer, delay=rng.uniform(0, 1.0)).run(T.PERIOD_S * 3)
    assert {m for _, m in d.sent} <= allowed and len(d.sent) <= 8 * 3
    assert all(len(p) <= 4 and all(x is None or 0 <= x <= 51 for x in p) for p in d.psi)


def test_panda_lets_every_request_out_in_the_car_mode():
  from opendbc.car.car_helpers import interfaces
  safety = libsafety_py.libsafety
  CI = interfaces[CX5]
  no_fw = {bus: {} for bus in range(7)}
  params = [CI.get_params(CX5, no_fw, [], alpha_long=a, is_release=False, docs=False).safetyConfigs[0].safetyParam for a in (False, True)]
  assert all(p & MazdaSafetyFlags.TPMS for p in params)  # the rule the reads need
  for model, param in ((CarParams.SafetyModel.elm327, 1), *((CarParams.SafetyModel.mazda, p) for p in params)):
    safety.set_safety_hooks(model, param)
    safety.init_tests()
    for m in map(T.request, T.DIDS + T.TEMP_DIDS):
      assert safety.safety_tx_hook(libsafety_py.make_CANPacket(m.address, m.src, m.dat))


@pytest.mark.parametrize("replay", [False, True])
def test_card_polls_with_its_other_frames(monkeypatch, replay):
  """The real card over msgq: the reads ride in card's own sendcan next to its steering frames, and none in process replay."""
  from openpilot.cereal import messaging
  from openpilot.common.params import Params
  from openpilot.common.prefix import OpenpilotPrefix
  from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp
  from opendbc.car.car_helpers import interfaces

  if replay:
    monkeypatch.setenv("REPLAY", "1")
  else:
    monkeypatch.delenv("REPLAY", raising=False)
  with OpenpilotPrefix(create_dirs_on_enter=True, clean_dirs_on_exit=True):
    from openpilot.selfdrive.car.card import Car
    from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces
    params = Params()
    params.put_bool("OpenpilotEnabledToggle", True, block=True)
    CarInterface = interfaces[CX5]
    fingerprints = {bus: {} for bus in range(7)}
    CP = CarInterface.get_params(CX5, fingerprints, [], alpha_long=True, is_release=False, docs=False)
    CP_SP = CarInterface.get_params_sp(CP, CX5, fingerprints, [], alpha_long=True, is_release_sp=False, docs=False)
    CI = CarInterface(CP, CP_SP)
    sunnypilot_interfaces.setup_interfaces(CI, params)
    pm = messaging.PubMaster(['can', 'carControl', 'carControlSP', 'onroadEvents'])
    card = Car(CI, CarInterface.RadarInterface(CI.CP, CI.CP_SP))
    sock = messaging.sub_sock('sendcan', timeout=1)
    events, reads, steers, answer = [], [], 0, []
    monkeypatch.setattr(T.cloudlog, "event", lambda name, **kw: events.append(kw["psi"]))
    for _ in range(90):
      pm.send('can', can_list_to_can_capnp([(0x9F, b"\x00" * 8, 0), *answer]))
      answer = []
      for service in ('carControl', 'carControlSP'):
        msg = messaging.new_message(service)
        msg.valid = True
        pm.send(service, msg)
      pm.send('onroadEvents', messaging.new_message('onroadEvents', 0))
      time.sleep(DT)
      card.step()
      for _, frames in can_capnp_to_list(messaging.drain_sock_raw(sock), msgtype='sendcan'):
        steers += any(addr == 0x243 for addr, _, _ in frames)
        for addr, dat, src in frames:
          if addr == T.TX_ADDR:
            reads.append(dat)
            assert src == 0 and len(frames) > 1
            answer.append((T.RX_ADDR, ok(dat[2] << 8 | dat[3], 0xB4), 0))
    assert steers > 20
    assert reads == ([] if replay else [T.request(did).dat for did in T.DIDS + T.TEMP_DIDS])
    assert events == ([] if replay else [[35.8] * 4])
    assert "REPLAY" in os.environ or not replay


@pytest.mark.parametrize("temp_answer", [lambda did: [], lambda did: [bytes([3, 0x7F, 0x22, 0x31, 0, 0, 0, 0])]])
def test_a_cluster_without_temperatures_still_gives_every_pressure(temp_answer):
  saved, temps = [], []
  d = Drive(lambda did: [ok(did, 0xB0)] if did in T.DIDS else temp_answer(did),
            save=lambda psi, celsius: saved.append(psi) or temps.append(celsius)).run(T.PERIOD_S * 8 - 1)
  assert d.psi == [[35.0] * 4] * 8 == saved and temps == [[None] * 4] * 8 and d.events[-1]["active"]
  assert not {m.dat[3] for t, m in d.sent if t > 1000.0 + T.PERIOD_S * T.MAX_MISSES} & {x & 0xFF for x in T.TEMP_DIDS}


def test_temperatures_alone_do_not_keep_the_reads_going():
  d = Drive(lambda did: [ok(did, 80)] if did in T.TEMP_DIDS else [bytes([3, 0x7F, 0x22, 0x31, 0, 0, 0, 0])]).run(T.PERIOD_S * 10)
  assert len(d.events) == T.MAX_MISSES and not d.poller.active


def test_celsius():
  assert [T.to_celsius(r) for r in (("raw", 75), ("raw", 45), ("raw", 0), ("raw", 0xFF), ("refused", 0x31), None)] == [25, -5, None, None, None, None]


def saved_by(answer, seconds):
  saved = []
  d = Drive(answer, save=lambda psi, celsius: saved.append(psi)).run(seconds)
  return d, saved


def test_real_pressures_are_saved_and_sleeping_sensors_are_not():
  assert saved_by(lambda did: [ok(did, 0xB0)], 5)[1] == [[35.0] * 4]
  assert saved_by(lambda did: [ok(did, 0)], T.PERIOD_S * 3)[1] == []
  # one awake: the others have no reading
  assert saved_by(lambda did: [ok(did, 0xB0 if did == 0x2A06 else 0)], 5)[1] == [[None, 35.0, None, None]]
  # the cluster goes silent after two answers
  assert saved_by(lambda did: [ok(did, 0xB0)] if did < 0x2A07 else [], 5)[1] == [[35.0, 35.0, None, None]]


def test_the_temperatures_are_saved_with_their_pressures():
  saved = []
  temps = {0x2A0A: 66, 0x2A0B: 0, 0x2A0C: 0xFF, 0x2A0D: 44}
  Drive(lambda did: [ok(did, temps.get(did, 0xB0))], save=lambda *a: saved.append(a)).run(5)
  assert saved == [([35.0] * 4, [16, None, None, -6])]
  # the cluster goes silent after the first temperature
  saved.clear()
  Drive(lambda did: [ok(did, temps.get(did, 0xB0))] if did < 0x2A0B else [], save=lambda *a: saved.append(a)).run(5)
  assert saved == [([35.0] * 4, [16, None, None, None])]


def test_ff_is_no_reading_but_an_answer():
  d, saved = saved_by(lambda did: [ok(did, 0xFF)], T.PERIOD_S * 6 - 1)
  assert d.psi == [[None] * 4] * 6 and d.events[-1]["active"] and saved == []


def test_a_failing_save_stops_the_reads_quietly():
  d = Drive(lambda did: [ok(did, 0xB0)], save=mock.Mock(side_effect=OSError)).run(T.PERIOD_S * 3)
  assert not d.poller.active and len(d.events) == 1


class TestTirePressure:
  def test_wheels_as_found_on_the_car(self):
    # 2026-12-23, route 00000069--1435eae754: front right, rear right, rear left let out in turn: tires 1, 2, 3 fell
    assert dict(zip(TP.WHEELS, T.DIDS, strict=True)) == {"front_right": 0x2A05, "rear_right": 0x2A06, "rear_left": 0x2A07, "front_left": 0x2A08}

  @pytest.mark.parametrize(("psi", "level"), [(None, None), (29.9, "very_low"), (30.0, "low"), (31.9, "low"), (32.0, "good"), (35.2, "good")])
  def test_level(self, psi, level):
    assert TP.level(psi) == level

  def test_view(self):
    v = TP.view({"psi": [35.4, 28.6, None, 31.0], "t": [9.0, 5.0, None, 7.0]})
    assert v["t"] == 5.0 and v["wheels"]["rear_right"] == {"psi": 28.6, "level": "very_low", "celsius": None}
    assert v["wheels"]["rear_left"] == {"psi": None, "level": None, "celsius": None} and v["wheels"]["front_left"]["level"] == "low"
    assert v["recommended"] == 35

  @pytest.mark.parametrize("saved", [None, {}, [], "x", {"psi": None}, {"psi": [35.0]}, {"psi": ["x", {}, 0, -1], "t": None},
                                     {"psi": [None] * 4, "celsius": [20] * 4},
                                     {"psi": [float("nan")] * 4, "t": ["x"] * 4}])
  def test_view_of_nothing_usable(self, saved):
    v = TP.view(saved)
    assert v["t"] is None and set(v["wheels"]) == set(TP.WHEELS) and all(x == {"psi": None, "level": None, "celsius": None} for x in v["wheels"].values())

  @pytest.mark.parametrize("t", ["x", None, 5.0, ["x", 1.0, 1.0, 1.0], [float("nan"), 1.0, 1.0, 1.0], [1.0]])
  def test_unknown_time(self, t):
    v = TP.view({"psi": [35.0] * 4, "t": t})
    assert v["t"] is None and all(x["psi"] == 35.0 for x in v["wheels"].values())

  @pytest.mark.parametrize("celsius", [None, "x", [1.0], ["x", None, -50, float("nan")]])
  def test_unusable_temperatures(self, celsius):
    v = TP.view({"psi": [35.0] * 4, "celsius": celsius, "t": [1.0] * 4})
    assert v["t"] == 1.0 and all(x["psi"] == 35.0 and x["celsius"] is None for x in v["wheels"].values())

  def test_swap(self):
    first = TP.swap(None, "front_left", "rear_right")
    assert first == {"order": ["front_right", "front_left", "rear_left", "rear_right"], TP.RESTART: True,
                     "drives": [], "pairs": [], "proven": [False, False], "seen": []}
    known = {"order": list(TP.WHEELS), "drives": [1], "pairs": [2], "proven": [True, True], "seen": ["a"]}
    assert TP.swap(known, "front_left", "front_left")["order"] == list(TP.WHEELS)
    assert TP.swap(known, "front_left", "front_right") | {"seen": 0} == first | {"order": ["front_left", "rear_right", "rear_left", "front_right"], "seen": 0}
    # the view shows tire 1 rear left and tire 4 rear right, sides not known: the driver says it is the other way round
    open_ = {"order": ["rear", "front_right", "front_left", "rear"]}
    assert TP.swap(open_, "rear_left", "rear_right")["order"] == ["rear_right", "front_right", "front_left", "rear_left"]
    assert TP.swap(open_, "rear_left", "front_left")["order"] == ["front_left", "front_right", "rear", "rear"]

  def test_fuzz_a_swap_trades_two_places_and_the_order_stays_whole(self):
    rng = random.Random(0)
    rotation = None
    for _ in range(3000):
      if rng.random() < 0.1:  # an axle whose sides are not known any more
        axle = rng.choice(("front", "rear"))
        rotation = {"order": [axle if w.startswith(axle) else w for w in TP.order(rotation)]}
      before = TP.view(None, rotation)
      a, b = rng.sample(TP.WHEELS, 2)
      rotation = json.loads(json.dumps(TP.swap(rotation, a, b)))
      after = TP.view(None, rotation)
      assert list(TP.order(rotation)) == rotation["order"]
      if not before["unsure"]:
        assert after["tire"] == before["tire"] | {a: before["tire"][b], b: before["tire"][a]}
      elif {a, b} == set(before["unsure"]):
        assert (after["tire"][a], after["tire"][b]) == (before["tire"][b], before["tire"][a]) and not after["unsure"]
      side = rng.choice(("left", "right"))
      rotation = TP.set_side(rotation, rng.randint(1, 4), side) or rotation

  @pytest.mark.parametrize("rotation", [None, {}, "x", {"order": None}, {"order": ["front_left"] * 4}, {"order": [1, 2, 3, 4]}, {"order": ["front_left"]},
                                        {"order": ["front", "front_left", "rear", "rear"]}, {"order": ["front_left", "front_right", "rear", "x"]},
                                        {"order": ["front_x", "front_right", "rear", "rear"]}, {"order": [[], {}, 1, None]}])
  def test_an_unusable_order_is_the_first_one(self, rotation):
    assert TP.order(rotation) == TP.WHEELS

  def test_view_after_a_rotation(self):
    saved = {"psi": [31.0, 32.0, 33.0, 34.0], "t": [1.0] * 4}
    v = TP.view(saved, {"order": ["rear_right", "front_left", "front_right", "rear_left"]})
    assert {w: x["psi"] for w, x in v["wheels"].items()} == {"rear_right": 31.0, "front_left": 32.0, "front_right": 33.0, "rear_left": 34.0}
    assert v["unsure"] == [] and v["tire"] == {"rear_right": 1, "front_left": 2, "front_right": 3, "rear_left": 4}
    v = TP.view(saved, {"order": ["rear", "front_left", "front_right", "rear"]})
    assert v["unsure"] == ["rear_left", "rear_right"] and set(v["wheels"]) == set(TP.WHEELS)
    assert TP.name("rear_left", v["unsure"]) == "one rear tire" and TP.name("front_left", v["unsure"]) == "front left"

  @pytest.mark.parametrize("tire", [1, 4])
  @pytest.mark.parametrize("side", ["left", "right"])
  def test_set_side(self, tire, side):
    rotation = {"order": ["rear", "front_right", "front_left", "rear"], "drives": [1], "seen": ["a"]}
    new, other = TP.set_side(rotation, tire, side), {"left": "right", "right": "left"}[side]
    assert new == rotation | {"order": [f"rear_{side if tire == 1 else other}", "front_right", "front_left", f"rear_{side if tire == 4 else other}"]}
    assert TP.order(new) == tuple(new["order"]) and rotation["order"][0] == "rear"
    assert TP.set_side(new, tire, side) is None  # only once

  @pytest.mark.parametrize("tire", [0, 5, -1, 2, True, 1.0, "1", None, [1]])
  @pytest.mark.parametrize("rotation", [None, "x", {"order": ["rear", "front_right", "front_left", "rear"]}])
  def test_set_side_refused(self, rotation, tire):
    assert TP.set_side(rotation, tire, "left") is None
    assert TP.set_side(rotation, 1, "up") is None and TP.set_side(rotation, 1, ["left"]) is None

  def test_fuzz_a_tire_shows_its_last_real_reading_and_never_looks_newer(self):
    rng = random.Random(0)
    for _ in range(200):
      saved, last, warm = None, dict.fromkeys(TP.WHEELS, (None, None)), dict.fromkeys(TP.WHEELS)
      for t in range(1, 30):
        psi, temps = [rng.choice([None, 0.0, 28.6, 31.0, 35.0]) for _ in range(4)], [rng.choice([None, -12, 0, 25]) for _ in range(4)]
        saved = json.loads(json.dumps(TP.merge(saved, psi, temps, float(t))))  # as the param keeps it
        last |= {w: (p, t) for w, p in zip(TP.WHEELS, psi, strict=True) if p}
        warm |= {w: c for w, p, c in zip(TP.WHEELS, psi, temps, strict=True) if p}
        v = TP.view(saved)
        assert {w: x["psi"] for w, x in v["wheels"].items()} == {w: p for w, (p, _) in last.items()}
        assert {w: x["celsius"] for w, x in v["wheels"].items()} == warm
        assert v["t"] == min((a for _, a in last.values() if a), default=None)

  def test_card_saves_and_keeps_a_low_tire_that_did_not_answer(self):
    from openpilot.selfdrive.car.card import Car
    card = mock.Mock(tires={"psi": [34.8, 27.9, 35.0, 35.0], "t": [5.0] * 4})
    with mock.patch("openpilot.selfdrive.car.card.system_time_valid", return_value=True), mock.patch("time.time", return_value=9.0):
      Car.save_tire_pressures(card, [34.6, None, None, None], [16, None, None, None])
    card.params.put.assert_called_once_with("TirePressures", {"psi": [34.6, 27.9, 35.0, 35.0], "celsius": [16, None, None, None], "t": [9.0, 5.0, 5.0, 5.0]})
    with mock.patch("openpilot.selfdrive.car.card.system_time_valid", return_value=False):
      Car.save_tire_pressures(card, [34.6, 28.0, None, None], [None] * 4)
    assert card.tires["t"] == [None, None, 5.0, 5.0]
