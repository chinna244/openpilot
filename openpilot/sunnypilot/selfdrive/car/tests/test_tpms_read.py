import itertools
import os
import random
import time
from unittest import mock

import pytest

from opendbc.car.can_definitions import CanData
from opendbc.car.mazda.values import CAR
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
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
  assert [m.dat.hex() for _, m in d.sent] == ["03222a0500000000", "03222a0600000000", "03222a0700000000", "03222a0800000000"] * 3
  starts = [t for t, m in d.sent if m.dat[3] == 5]
  assert starts[0] - 1000.0 < 0.1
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


def test_fuzz_only_the_four_reads_and_one_at_a_time():
  rng = random.Random(0)
  allowed = {T.request(did) for did in T.DIDS}
  for _ in range(60):
    def answer(did):
      return [bytes(rng.choice([rng.randrange(256), 0x62, 0x7F, 0x22, 0x2A, did & 0xFF, 3, 4]) for _ in range(rng.randrange(9)))
              if rng.random() < 0.5 else ok(did, rng.randrange(256)) for _ in range(rng.randrange(4))]
    d = Drive(answer, delay=rng.uniform(0, 1.0)).run(T.PERIOD_S * 3)
    assert {m for _, m in d.sent} <= allowed and len(d.sent) <= 4 * 3
    assert all(len(p) <= 4 and all(x is None or 0 <= x <= 51 for x in p) for p in d.psi)


def test_panda_lets_every_request_out_in_the_car_mode():
  safety = libsafety_py.libsafety
  for model, param in ((CarParams.SafetyModel.elm327, 1), (CarParams.SafetyModel.mazda, 0)):
    safety.set_safety_hooks(model, param)
    safety.init_tests()
    for m in map(T.request, T.DIDS):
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
    for _ in range(60):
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
    assert reads == ([] if replay else [T.request(did).dat for did in T.DIDS])
    assert events == ([] if replay else [[35.8] * 4])
    assert "REPLAY" in os.environ or not replay
