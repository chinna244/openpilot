import random

import pytest

from opendbc.car.mazda.values import CAR
from openpilot.sunnypilot.selfdrive.car import trip_fuel
from openpilot.sunnypilot.selfdrive.car.trip_fuel import KEEP_ROUTES, SAVE_S, TripFuel, last, view

A, B = "00000001--aaaaaaaaaa", "00000002--bbbbbbbbbb"


class Params(dict):
  def put(self, k, v):
    self[k] = v


class Rig:
  """A car with real totals (dist, fuel) whose counters wrap, and the listener on its CAN."""
  def __init__(self, params=None, fp=CAR.MAZDA_CX5_2022, **kw):
    self.t, self.dist, self.fuel = 100.0, 250, 250
    self.params = Params(CurrentRoute=A) if params is None else params
    self.restart(fp, **kw)

  def restart(self, fp=CAR.MAZDA_CX5_2022, **kw):
    self.trip = TripFuel(fp, self.params, clock=lambda: self.t, **kw)

  def can(self, level=100, src=0):
    self.trip.recv([(0, [(0x420, bytes([90, self.dist % 256, self.fuel % 256, 0, 0, 0, 0, 0]), src),
                         (0x4F6, bytes([0, 0, level, 0, 0, 0, 0, 0]), src)])])

  def drive(self, seconds, dist=10, fuel=3, level=100):
    for _ in range(round(seconds * 10)):
      self.t += 0.1
      self.dist += dist
      self.fuel += fuel
      self.can(level)
      self.trip.save()

  def entry(self, route=A):
    return self.params.get("TripFuel", {}).get(route)


def test_counts_across_wraps_and_saves_every_period():
  r = Rig()
  r.can()
  r.drive(SAVE_S - 0.5)
  assert r.entry() is None
  r.drive(50, level=99)
  e = r.entry()
  n = round((r.t - 100) * 10)
  assert 0 <= n * 3 - e["counts"] <= SAVE_S * 30 + 3 and e["m"] == pytest.approx(e["counts"] / 3 * 10 * 0.2, abs=1)
  assert e["start"] == 49.5 and e["end"] == 49.5  # the level at the first save


def test_random_drives_with_restarts_and_gaps():
  rng = random.Random(1)
  for _ in range(30):
    r = Rig()
    want = 0
    for _ in range(rng.randint(1, 4)):
      r.can()  # reference frame: nothing counted yet
      f0 = r.fuel
      for _ in range(rng.randint(1, 30)):
        r.drive(1, dist=rng.randint(0, 25), fuel=rng.randint(0, 25))
      r.t += SAVE_S
      r.trip.save()
      want += r.fuel - f0
      assert r.entry()["counts"] == want
      r.fuel += rng.randint(0, 1000)  # not seen: no frames for a while, or card restarted
      r.t += 5
      if rng.random() < 0.5:
        r.restart()


def test_a_long_gap_is_not_counted():
  r = Rig()
  r.can()
  r.t += 1.5
  r.fuel += 100
  r.can()
  assert r.trip.total == (0, 0)


def test_new_route_while_card_runs_starts_from_zero():
  r = Rig()
  r.can()
  r.drive(30)
  a = dict(r.entry())
  r.params["CurrentRoute"] = B
  r.drive(30.5, level=90)
  assert r.entry() == a and r.entry(B)["counts"] <= 30.5 * 30 + 3 and r.entry(B)["m"] <= 30.5 * 20 + 2 and r.entry(B)["start"] == 45


def test_card_restart_keeps_the_start_level():
  r = Rig()
  r.can()
  r.drive(11, level=100)
  r.restart()
  r.drive(11, level=90)
  assert (r.entry()["start"], r.entry()["end"]) == (50, 45)


def test_start_and_end_times(monkeypatch):
  off = [None]  # wall clock minus the rig's; None: not set
  r = Rig()
  monkeypatch.setattr(trip_fuel, "system_time_valid", lambda: off[0] is not None)
  monkeypatch.setattr(trip_fuel.time, "time", lambda: r.t + off[0])

  def times(route=A):
    r.drive(11)
    e = r.entry(route)
    return e["t0"], e["t"]
  r.can()
  assert times() == (None, None)
  off[0] = 1000.0  # weeks off, until the C4 gets the time
  assert times()[0] == pytest.approx(1100, abs=0.2)
  off[0] = 9e6
  t0, t = times()
  assert t0 == pytest.approx(9e6 + 100, abs=0.2) and t == pytest.approx(9e6 + r.t, abs=SAVE_S)
  r.restart()
  assert times()[0] == t0  # still the same drive
  r.params["CurrentRoute"], began = B, r.t
  assert times(B)[0] == pytest.approx(9e6 + began, abs=SAVE_S + 1) and r.entry()["t0"] == t0


def test_refuel_and_level_limits():
  r = Rig()
  r.can()
  r.drive(20, level=60)
  r.drive(20, level=200)
  assert (r.entry()["start"], r.entry()["end"]) == (30, 100)
  for bad in (0, 201, 255):
    r.drive(11, level=bad)
    assert r.entry()["end"] == 100


def test_nothing_saved_without_a_route_or_a_level():
  r = Rig(Params())
  r.can()
  r.drive(30)
  assert "TripFuel" not in r.params
  r = Rig()
  r.drive(30, level=0)
  assert "TripFuel" not in r.params and r.trip.active
  r.drive(11)
  assert r.entry()["start"] == 50


def test_keeps_the_newest_routes_and_survives_bad_values():
  p = Params(CurrentRoute=A, TripFuel={A: "x", **{f"r{i}": {} for i in range(KEEP_ROUTES)}})
  r = Rig(p)
  r.can()
  r.drive(11)
  assert len(p["TripFuel"]) == KEEP_ROUTES and list(p["TripFuel"])[-1] == A and "r0" not in p["TripFuel"]
  p["TripFuel"] = "broken"
  r.drive(11)
  assert list(p["TripFuel"]) == [A] and r.trip.active


@pytest.mark.parametrize("kw", [{"fp": CAR.MAZDA_CX9_2021}, {"replay": True}])
def test_off_on_other_cars_and_in_replay(kw):
  r = Rig(**kw)
  r.can()
  r.drive(30)
  assert "TripFuel" not in r.params and r.trip.total == (0, 0)


def test_other_buses_ignored():
  r = Rig()
  for _ in range(5):
    r.t += 0.1
    r.fuel += 5
    r.can(src=2)
    r.can(src=128)
  assert r.trip.total == (0, 0) and r.trip.level is None


def test_errors_never_reach_card(monkeypatch):
  monkeypatch.setattr(trip_fuel.cloudlog, "exception", lambda *a: None)
  r = Rig()
  r.trip.recv([(0, [(0x420,)])])
  assert not r.trip.active
  r.can()
  r = Rig()
  r.can()

  def fail(*a):
    raise OSError
  r.params.put = fail
  r.drive(11)
  assert not r.trip.active


def test_view():
  e = {"counts": 15959, "m": 40877, "start": 47.5, "end": 39.5}
  assert view({A: e}, A) == {"miles": 25.4, "gallons": 1.05, "mpg": 24, "start": 48, "end": 40}
  assert view({A: {**e, "m": 700}}, A)["mpg"] is None and view({A: {**e, "counts": 0}}, A)["mpg"] is None
  for bad in (None, "x", {}, {A: None}, {A: {}}, {A: {**e, "m": None}},
              {A: {**e, "end": float("nan")}}, {A: {**e, "end": float("inf")}}, {A: {**e, "counts": -1}}):
    assert view(bad, A) is None


def test_last():
  e = {"counts": 15959, "m": 40877, "start": 47.5, "end": 39.5}
  assert last({B: e, A: {**e, "end": 30, "t": 9.0}, "c": {}})["end"] == 30 and last({A: {**e, "t": 9.0}})["t"] == 9.0
  assert last({A: {**e, "t": "x"}})["t"] is None and last({A: "x"}) is None and last(None) is None
