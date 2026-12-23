import random
from unittest import mock

import pytest

from opendbc.car.mazda.values import CAR
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
from openpilot.sunnypilot.selfdrive.car import engine_temps as E

OIL_94C, TRANS_48C = "0562131034900000", "05621e1c03080000"  # recorded 2025 CX-5 replies (OBDb): 94.56 and 48.5 C


class Drive:
  """card's loop at 100 Hz around the poller; answer(addr) gives the frames that come back after `delay` seconds."""
  def __init__(self, answer=None, delay=0.02, src=0, fp=CAR.MAZDA_CX5_2022, **kw):
    self.p = E.EngineTempsPoller(fp, **kw)
    self.answer = answer or (lambda a: [(a + 8, bytes.fromhex(OIL_94C if a == 0x7E0 else TRANS_48C))])
    self.delay, self.src, self.t = delay, src, 1000.0
    self.sent, self.pending = [], []

  def run(self, seconds):
    for _ in range(round(seconds * 100)):
      self.t += 0.01
      due = [(a, d, self.src) for t, a, d in self.pending if t <= self.t]
      self.pending = [x for x in self.pending if x[0] > self.t]
      self.p.recv([(0, [(0x9F, b"\0" * 8, 0), *due])])
      out = self.p.send(self.t)
      assert len(out) <= 1
      for m in out:
        self.sent.append((self.t, m))
        self.pending += [(self.t + self.delay, a, d) for a, d in self.answer(m.address)]
    return self

  def count(self, addr):
    return sum(m.address == addr for _, m in self.sent)


def test_recorded_replies():
  assert E.parse_reply(0x7E8, bytes.fromhex(OIL_94C)) == ("oil", pytest.approx(94.56))
  assert E.parse_reply(0x7E9, bytes.fromhex(TRANS_48C)) == ("trans", 48.5)
  assert E.parse_reply(0x7E9, bytes.fromhex("05621e1cff600000")) == ("trans", -10.0)
  for addr, dat in ((0x7E9, OIL_94C), (0x7E8, TRANS_48C), (0x7E8, "037f221000000000"), (0x7E8, ""), (0x7E8, "0562131034"), (0x7E8, "0561131034900000")):
    assert E.parse_reply(addr, bytes.fromhex(dat)) is None


def test_both_asked_every_period_and_let_out_by_the_panda():
  d = Drive().run(E.PERIOD_S * 4 - 1)
  assert [m.dat.hex() for _, m in d.sent] == ["03221e1c00000000", "0322131000000000"] * 4
  safety = libsafety_py.libsafety
  safety.set_safety_hooks(CarParams.SafetyModel.mazda, 0)
  safety.init_tests()
  assert all(m.src == 0 and safety.safety_tx_hook(libsafety_py.make_CANPacket(m.address, m.src, m.dat)) for _, m in d.sent)


def test_a_silent_computer_is_given_up_on_and_the_other_is_not():
  d = Drive(lambda a: [(0x7E8, bytes.fromhex(OIL_94C))] if a == 0x7E0 else []).run(E.PERIOD_S * 10 - 1)
  assert d.count(0x7E1) == E.MAX_MISSES and d.count(0x7E0) == 10


@pytest.mark.parametrize("frames", [["037f223100000000"], ["04621310ff000000"], []])
def test_refused_or_useless_answers_stop_it(frames):
  d = Drive(lambda a: [(a + 8, bytes.fromhex(f)) for f in frames]).run(E.PERIOD_S * 10)
  assert len(d.sent) == E.MAX_MISSES * 2


def test_answer_after_pending():
  d = Drive()
  good = d.answer
  d.answer = lambda a: [(a + 8, bytes.fromhex("037f227800000000")), *good(a)]
  assert len(d.run(E.PERIOD_S * 10 - 1).sent) == 20


def test_only_misses_in_a_row_count():
  d = Drive()
  good = d.answer
  d.answer = lambda a: good(a) if d.count(a) % 3 == 0 else []
  assert len(d.run(E.PERIOD_S * 12 - 1).sent) == 24


@pytest.mark.parametrize("kw", [{"fp": CAR.MAZDA_CX9_2021}, {"replay": True}])
def test_not_asked(kw):
  assert not Drive(**kw).run(20).sent


def test_other_bus_is_not_an_answer():
  assert len(Drive(src=2).run(E.PERIOD_S * 10).sent) == E.MAX_MISSES * 2


@pytest.mark.parametrize("name", ["parse_reply", "request"])
def test_never_raises(monkeypatch, name):
  monkeypatch.setattr(E, name, mock.Mock(side_effect=RuntimeError))
  d = Drive().run(20)
  assert len(d.sent) <= 1 and not d.p.misses


def test_fuzz_only_the_two_reads_one_at_a_time():
  rng = random.Random(0)
  allowed = {E.request(n) for n in E.READS}
  for _ in range(60):
    d = Drive(lambda a: [(a + 8, bytes(rng.choice([rng.randrange(256), 3, 5, 0x62, 0x7F, 0x22]) for _ in range(rng.randrange(9))))
                         for _ in range(rng.randrange(3))], delay=rng.uniform(0, 1)).run(E.PERIOD_S * 4)
    assert {m for _, m in d.sent} <= allowed and len(d.sent) <= 8
    assert all(b - a >= 0.01 for (a, _), (b, _) in zip(d.sent, d.sent[1:], strict=False))
