import random

import pytest

from opendbc.car.can_definitions import CanData
from opendbc.car.mazda.values import CAR
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.car.structs import CarParams
from openpilot.sunnypilot.selfdrive.car import tpms_read as T

CX5 = CAR.MAZDA_CX5_2022
POLL_S = 0.02  # card's can socket timeout


class Cluster:
  """card's can callbacks on a fake clock, with a cluster that answers by `answer(did)` after `delay` seconds."""
  def __init__(self, monkeypatch, answer, delay=0.01):
    self.t, self.answer, self.delay = 0.0, answer, delay
    self.sent: list[CanData] = []
    self.pending: list[tuple[float, CanData]] = []
    monkeypatch.setattr(T.time, "monotonic", lambda: self.t)

  def send(self, msgs):
    self.sent += msgs
    for m in msgs:
      for dat in self.answer(m.dat[2] << 8 | m.dat[3]):
        self.pending.append((self.t + self.delay, CanData(T.RX_ADDR, dat, 0)))

  def recv(self, wait_for_one=False):
    if wait_for_one:
      self.t += POLL_S
    out = [m for t, m in self.pending if t <= self.t]
    self.pending = [(t, m) for t, m in self.pending if t > self.t]
    return [[CanData(0x9F, b"\x00" * 8, 0)] + out]

  def read(self, fingerprint=CX5):
    return T.read_tpms(self.recv, self.send, fingerprint)


def ok(did, raw):
  return bytes([4, 0x62, did >> 8, did & 0xFF, raw, 0, 0, 0])


def test_four_pressures(monkeypatch):
  c = Cluster(monkeypatch, lambda did: [ok(did, 0xB0 + (did & 0xF))])
  assert c.read() == [36.0, 36.2, 36.4, 36.6]
  assert [m.dat.hex() for m in c.sent] == ["03222a0500000000", "03222a0600000000", "03222a0700000000", "03222a0800000000"]
  assert c.t < 0.2


def test_slow_answers_stay_in_the_budget(monkeypatch):
  c = Cluster(monkeypatch, lambda did: [ok(did, 0xB4)], delay=0.13)
  psi = c.read()
  assert psi[:3] == [35.8] * 3 and c.t <= T.BUDGET_S + POLL_S


def test_silent_cluster_is_asked_once(monkeypatch):
  monkeypatch.setattr(T.cloudlog, "exception", lambda *_: pytest.fail("no answer is not an error"))
  c = Cluster(monkeypatch, lambda did: [])
  assert c.read() == [None] * 4
  assert len(c.sent) == 1 and c.t <= T.REPLY_S + POLL_S


def test_refusal_is_not_a_pressure(monkeypatch):
  c = Cluster(monkeypatch, lambda did: [bytes([3, 0x7F, 0x22, 0x31, 0, 0, 0, 0])])
  assert c.read() == [None] * 4 and len(c.sent) == 4


def test_pending_then_answer(monkeypatch):
  c = Cluster(monkeypatch, lambda did: [bytes([3, 0x7F, 0x22, 0x78, 0, 0, 0, 0]), ok(did, 0xB4)])
  assert c.read() == [35.8] * 4


def test_other_frames_are_ignored(monkeypatch):
  # another DID, a tester present answer, a multi-frame start, a short frame
  c = Cluster(monkeypatch, lambda did: [ok(did ^ 0xF, 1), bytes.fromhex("027e000000000000"), bytes([0x10, 0x62, 0x2A, did & 0xFF, 1, 0, 0, 0]), b"\x04"])
  assert c.read() == [None] * 4


def test_other_bus_is_ignored(monkeypatch):
  c = Cluster(monkeypatch, lambda did: [])
  monkeypatch.setattr(c, "recv", lambda wait_for_one=False: (setattr(c, "t", c.t + POLL_S), [[CanData(T.RX_ADDR, ok(0x2A05, 9), 2)]])[1])
  assert c.read() == [None] * 4


@pytest.mark.parametrize("fingerprint", [CAR.MAZDA_CX5, CAR.MAZDA_CX9_2021, "TOYOTA_RAV4_TSS2", "MOCK"])
def test_other_cars_are_not_asked(monkeypatch, fingerprint):
  c = Cluster(monkeypatch, lambda did: [ok(did, 0xB4)])
  assert c.read(fingerprint) is None and not c.sent


@pytest.mark.parametrize("broken", ["send", "recv"])
def test_never_raises(monkeypatch, broken):
  c = Cluster(monkeypatch, lambda did: [ok(did, 0xB4)])

  def boom(*_, **__):
    raise RuntimeError("socket")
  monkeypatch.setattr(c, broken, boom)
  assert c.read() == [None] * 4


def test_fuzz_bounded_and_read_only(monkeypatch):
  rng = random.Random(0)
  for _ in range(2000):
    def answer(did):
      return [bytes(rng.choice([rng.randrange(256), 0x62, 0x7F, 0x22, 0x2A, did & 0xFF, 3, 4]) for _ in range(rng.randrange(9)))
              for _ in range(rng.randrange(4))]
    c = Cluster(monkeypatch, answer, delay=rng.uniform(0, 0.3))
    psi = c.read()
    assert len(psi) == 4 and c.t <= T.BUDGET_S + POLL_S
    assert len(c.sent) <= 4
    assert all(m.address == 0x720 and m.src == 0 and len(m.dat) == 8 and m.dat[:3] == b"\x03\x22\x2a" for m in c.sent)


def test_panda_allows_it_only_before_the_car_mode():
  safety = libsafety_py.libsafety
  for model, allowed in ((CarParams.SafetyModel.elm327, True), (CarParams.SafetyModel.mazda, False)):
    safety.set_safety_hooks(model, 1 if allowed else 0)
    safety.init_tests()
    for did in T.DIDS:
      pkt = libsafety_py.make_CANPacket(T.TX_ADDR, T.BUS, bytes([3, 0x22, did >> 8, did & 0xFF, 0, 0, 0, 0]))
      assert bool(safety.safety_tx_hook(pkt)) is allowed


@pytest.mark.parametrize(("answers", "replay"), [(True, False), (False, False), (True, True)])
def test_card_start_reads_before_leaving_elm327(monkeypatch, answers, replay):
  """The real card start over msgq: the read goes out while FirmwareQueryDone is unset, and card starts either way.
  Process replay sets REPLAY after card is imported; the read would eat its lock-step CAN messages."""
  import threading
  import time

  from openpilot.cereal import messaging
  from openpilot.common.params import Params
  from openpilot.common.prefix import OpenpilotPrefix
  from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp

  monkeypatch.setenv("SKIP_FW_QUERY", "1")
  with OpenpilotPrefix(create_dirs_on_enter=True, clean_dirs_on_exit=True):
    from openpilot.selfdrive.car import card
    params = Params()
    params.put_bool("OpenpilotEnabledToggle", True, block=True)
    params.put("CarPlatformBundle", {"platform": "MAZDA_CX5_2022"}, block=True)
    asked, results, stop = [], [], threading.Event()
    monkeypatch.setattr(card, "REPLAY", False)  # as imported before process replay sets it
    if replay:
      monkeypatch.setenv("REPLAY", "1")
    else:
      monkeypatch.delenv("REPLAY", raising=False)
    monkeypatch.setattr(card, "read_tpms", lambda *a: results.append(T.read_tpms(*a)))

    def car_bus():
      pm, sock = messaging.PubMaster(["can"]), messaging.sub_sock("sendcan", timeout=1)
      while not stop.is_set():
        frames = [(0x9F, b"\x00" * 8, 0)]
        for _, sent in can_capnp_to_list(messaging.drain_sock_raw(sock), msgtype="sendcan"):
          for addr, dat, _bus in sent:
            if addr == T.TX_ADDR:
              asked.append(params.get_bool("FirmwareQueryDone"))
              if answers:
                frames.append((T.RX_ADDR, ok(dat[2] << 8 | dat[3], 0xB4), 0))
        pm.send("can", can_list_to_can_capnp(frames))
        time.sleep(0.01)

    t = threading.Thread(target=car_bus, daemon=True)
    t.start()
    try:
      c = card.Car()
    finally:
      stop.set()
      t.join(2)
    assert c.CP.carFingerprint == "MAZDA_CX5_2022" and params.get_bool("FirmwareQueryDone")
    assert results == ([] if replay else [[35.8] * 4 if answers else [None] * 4])
    assert asked == [False] * (0 if replay else 4 if answers else 1)
