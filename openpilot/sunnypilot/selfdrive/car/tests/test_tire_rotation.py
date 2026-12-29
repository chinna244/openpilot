import json
import os
import random
from unittest import mock

import numpy as np
import pytest

from openpilot.sunnypilot.selfdrive.car import tire_rotation as R
from openpilot.sunnypilot.selfdrive.car import tire_rotationd as D
from openpilot.sunnypilot.selfdrive.car.tire_pressure import WHEELS, order, set_side, swap, view

CORNERS = ("front_left", "front_right", "rear_left", "rear_right")
SIZE = {1: 0.04, 2: 0.1, 3: -0.1, 4: -0.04}   # each tire's own rolling size in %: front L-R -0.08, rear L-R -0.20 as on the car
# new wheel of what was on each wheel
STRAIGHT = {"front_left": "rear_left", "front_right": "rear_right", "rear_left": "front_left", "rear_right": "front_right"}
FORWARD_CROSS = {"front_left": "rear_left", "front_right": "rear_right", "rear_left": "front_right", "rear_right": "front_left"}
REARWARD_CROSS = {"front_left": "rear_right", "front_right": "rear_left", "rear_left": "front_left", "rear_right": "front_right"}
X = {"front_left": "rear_right", "front_right": "rear_left", "rear_left": "front_right", "rear_right": "front_left"}
PATTERNS = {"straight": STRAIGHT, "forward cross": FORWARD_CROSS, "rearward cross": REARWARD_CROSS, "x": X}


class Store:
  """Params that keep JSON."""
  def __init__(self, **values):
    self.values = json.loads(json.dumps(values))

  def get(self, key):
    return json.loads(json.dumps(self.values.get(key)))

  def put(self, key, value, block=True):
    self.values[key] = json.loads(json.dumps(value))


def drive(wheels, heat=5.0, gain=0.3, noise=0.0, rng=random, size=SIZE):
  """What a drive with the tires on these wheels measures."""
  at = {w: size[i + 1] + rng.gauss(0, noise) for i, w in enumerate(wheels)}
  front = [w.startswith("front") for w in wheels]
  return {"side": [at["front_left"] - at["front_right"], at["rear_left"] - at["rear_right"]],
          "celsius": None if heat is None else [30.0 + heat * f for f in front],
          "psi": None if gain is None else [0.3 + gain * f for f in front]}


def run(state, drives):
  for d in drives:
    state = json.loads(json.dumps(R.update(state, d)))  # as the param keeps it
  return state


def moved(wheels, pattern):
  return [pattern[w] for w in wheels]


@pytest.mark.parametrize("kwargs", [{}, {"heat": None}, {"gain": None}])
@pytest.mark.parametrize("pattern", PATTERNS.values(), ids=PATTERNS)
def test_any_rotation_is_seen_after_three_drives_and_named_after_four(pattern, kwargs):
  s = run(R.new_state(), [drive(WHEELS, **kwargs)] * 9)
  assert s["order"] == list(WHEELS)
  now = moved(WHEELS, pattern)
  s = run(s, [drive(now, **kwargs)] * 2)
  assert s["order"] == list(WHEELS)
  s = run(s, [drive(now, **kwargs)])
  assert s["order"] == [w.split("_")[0] for w in now]
  s = run(s, [drive(now, **kwargs)])
  assert s["order"] == now
  s = run(s, [drive(now, **kwargs)] * 40)
  assert s["order"] == now and len(s["drives"]) == R.KEEP_DRIVES


def test_rotation_after_rotation():
  s, wheels = R.new_state(), list(WHEELS)
  for p in (FORWARD_CROSS, X, STRAIGHT, REARWARD_CROSS, FORWARD_CROSS):
    s = run(s, [drive(wheels)] * 9)
    wheels = moved(wheels, p)
    s = run(s, [drive(wheels)] * 6)
    assert s["order"] == wheels


def test_a_pair_with_no_side_stays_open_and_is_named_later():
  # the old fronts turn alike at the rear at first
  s = run(R.new_state(), [drive(WHEELS)] * 9)
  now = moved(WHEELS, FORWARD_CROSS)
  unclear = drive(now)
  unclear["side"][1] = 0.01
  s = run(s, [unclear] * 4)
  assert s["order"] == ["rear", "front_left", "front_right", "rear"] == list(order(s))
  assert run(s, [drive(now)] * R.SIDE_DRIVES)["order"] == now


def test_a_side_that_comes_and_goes_is_not_named():
  s = run(R.new_state(), [drive(WHEELS)] * 9)
  now = moved(WHEELS, STRAIGHT)
  other = drive(now)
  other["side"] = [-x for x in other["side"]]
  assert run(s, [drive(now), other, drive(now)])["order"] == ["rear", "front", "front", "rear"]


def test_odd_drives_before_the_rotation_leave_the_side_open():
  odd = drive(WHEELS) | {"side": [0.08, 0.2]}
  for n, ok in ((2, True), (3, False)):
    s = run(R.new_state(), [drive(WHEELS)] * 9 + [odd] * n + [drive(moved(WHEELS, STRAIGHT))] * 5)
    assert s["order"] == (moved(WHEELS, STRAIGHT) if ok else ["rear", "front", "front", "rear"])


# the review's sequences of 2026-12-23
CITY, STRAY = {"side": None}, {k: drive(WHEELS)[k] for k in ("celsius", "psi")}


@pytest.mark.parametrize("n", [1, 4, 12])
@pytest.mark.parametrize("pattern", PATTERNS.values(), ids=PATTERNS)
def test_city_drives_before_the_rotation(pattern, n):
  s, now = run(R.new_state(), [drive(WHEELS)] * 15 + [drive(WHEELS) | CITY] * n), moved(WHEELS, pattern)
  assert run(s, [drive(now)] * 6)["order"] == now


@pytest.mark.parametrize("n", range(5))
@pytest.mark.parametrize("pattern", PATTERNS.values(), ids=PATTERNS)
def test_a_stray_just_before_the_rotation(pattern, n):
  now = moved(WHEELS, pattern)
  hot = {k: drive(now)[k] for k in NO_HEAT}
  s = run(R.new_state(), [drive(WHEELS)] * 12 + [drive(WHEELS) | hot] + [drive(WHEELS) | NO_HEAT] * n + [drive(now) | CITY] * 2)
  for _ in range(20):
    s = run(s, [drive(now)])
    assert all(w in (r, r.split("_")[0]) for w, r in zip(s["order"], now, strict=True))
  assert s["order"] == now


@pytest.mark.parametrize("n", range(4))
@pytest.mark.parametrize("pattern", PATTERNS.values(), ids=PATTERNS)
def test_two_strays_after_the_rotation(pattern, n):
  now = moved(WHEELS, pattern)
  s = run(R.new_state(), [drive(WHEELS)] * 20 + [drive(now)] * 2 + [drive(now) | NO_HEAT] * n + [drive(now) | STRAY] * 2 + [drive(now) | NO_HEAT] * 3)
  assert run(s, [drive(now)] * 20)["order"] == now


def test_no_straight_road_names_only_the_axle():
  s = run(R.new_state(), [drive(WHEELS)] * 9)
  now = moved(WHEELS, STRAIGHT)
  s = run(s, [drive(now) | {"side": None}] * 5)
  assert s["order"] == ["rear", "front", "front", "rear"]
  assert run(s, [drive(now)] * 3)["order"] == now


def test_a_wrong_swap_is_taken_back():
  s = run(R.new_state(), [drive(WHEELS)] * 9)
  s = run(s, [drive(moved(WHEELS, X)) | {"side": None}] * 3)
  assert s["order"] == ["rear", "front", "front", "rear"]
  assert run(s, [drive(WHEELS)] * 4)["order"] == list(WHEELS)


NO_HEAT = {"celsius": None, "psi": None}


@pytest.mark.parametrize("between", [[{**NO_HEAT}] * n for n in (1, 3, 5, 8, 12)] +
                         [[{}, {}, "stray"], [{}, "stray", {}], ["stray"], [{**NO_HEAT}, "stray", {**NO_HEAT}]], ids=str)
@pytest.mark.parametrize("before", [9, 12, 20, 40])
@pytest.mark.parametrize("pattern", PATTERNS.values(), ids=PATTERNS)
def test_unclear_drives_after_the_rotation(pattern, before, between):
  """review 2026-12-23: such drives were taken for drives before the rotation (wrong sides) or hid it for good."""
  s, now = run(R.new_state(), [drive(WHEELS)] * before), moved(WHEELS, pattern)
  hot_rear = {k: drive(WHEELS)[k] for k in NO_HEAT}
  s = run(s, [drive(now) | (hot_rear if b == "stray" else b) for b in between])
  for _ in range(8):
    s = run(s, [drive(now)])
    assert s["order"] in (list(WHEELS), now) or all(w in (r, r.split("_")[0]) for w, r in zip(s["order"], now, strict=True))
  assert s["order"] == now


def test_second_rotation_with_a_side_still_open():
  s, first = run(R.new_state(), [drive(WHEELS)] * 9), moved(WHEELS, STRAIGHT)
  unclear = drive(first)
  unclear["side"][1] = 0.01
  s = run(s, [unclear] * 8)
  assert s["order"].count("rear") == 2
  second = moved(first, FORWARD_CROSS)
  s = run(s, [drive(second)] * 6)
  assert s["order"] == second


def test_an_old_run_is_not_found_again_when_the_history_is_cut():
  s = R.new_state()
  for d in [drive(moved(WHEELS, X))] * 3 + [drive(WHEELS)] * 22 + [drive(moved(WHEELS, X))] * 2 + [drive(WHEELS)] * 40:
    s = run(s, [d])
    assert s["order"] == list(WHEELS)


@pytest.mark.parametrize("d", [
  {}, {"side": [0.3, 0.3]}, {"side": [0.08, 0.2]}, {"celsius": [30.0] * 4}, {"psi": [0.1, 0.15, 0.15, 0.1]},
  {"celsius": [30.0, 35.0, 35.0, 30.0], "psi": [0.6, 0.3, 0.3, 0.6]}])
def test_air_new_tires_or_a_contradiction_do_not_move_names(d):
  blank = {"side": None, "celsius": None, "psi": None}
  s = run(R.new_state(), [drive(WHEELS)] * 9)
  for _ in range(10):
    s = run(s, [blank | d])
    assert s["order"] == list(WHEELS)


def test_heat_means_nothing_before_the_front_was_warmer():
  assert run(R.new_state(), [drive(moved(WHEELS, X))] * 20)["order"] == list(WHEELS)


def test_a_signal_that_changes_its_mind_is_not_trusted():
  now = drive(moved(WHEELS, X), heat=None)
  assert run(R.new_state(), [drive(WHEELS, heat=None)] * 9 + ([now] * 2 + [drive(WHEELS, heat=None)] * 2) * 3 + [now] * 9)["order"] == list(WHEELS)
  # and a steady one next to it still works
  s = run(R.new_state(), [drive(WHEELS), drive(WHEELS) | {"psi": [0.3, 0.6, 0.6, 0.3], "celsius": None}] * 9)
  assert run(s, [drive(moved(WHEELS, X))] * 4)["order"] == moved(WHEELS, X)


def test_one_drive_against_only_takes_one_back():
  now = drive(moved(WHEELS, X))
  stray = now | {k: drive(WHEELS)[k] for k in NO_HEAT}
  s = run(R.new_state(), [drive(WHEELS)] * 9 + [now, now, stray, now])
  assert s["order"] == list(WHEELS)
  assert run(s, [now])["order"] == moved(WHEELS, X)


def test_the_newest_difference_of_a_pair_counts():
  # new tires between two rotations: the pairs now differ the other way round
  first, new = moved(WHEELS, STRAIGHT), {k: -v for k, v in SIZE.items()}
  s = run(R.new_state(), [drive(WHEELS)] * 9 + [drive(first)] * 9)
  assert s["order"] == first
  second = moved(first, FORWARD_CROSS)
  assert run(s, [drive(first, size=new)] * 9 + [drive(second, size=new)] * 6)["order"] == second


def test_now_and_then_is_not_a_swap():
  now = drive(moved(WHEELS, X))
  assert run(R.new_state(), [drive(WHEELS)] * 9 + [now, now, drive(WHEELS), drive(WHEELS)] * 6)["order"] == list(WHEELS)


def test_fuzz_a_named_wheel_is_right_and_unclear_ones_are_not_named():
  """Rule: with the car's measured noise and any mix of drives without heat, without straight road or with one stray vote, every
  name with a side is either from before the swap was seen or the right one. Tires that turn alike never get a side."""
  rng = random.Random(1)
  named = 0
  for _ in range(500):
    f, r = rng.choice([0.0, 0.02, 0.08, 0.15]) * rng.choice([-1, 1]), rng.choice([0.0, 0.02, 0.12, 0.21]) * rng.choice([-1, 1])
    size = {4: f / 2, 1: -f / 2, 3: r / 2, 2: -r / 2}
    def some(wheels):
      d = drive(wheels, noise=0.01, rng=rng, size=size)  # noqa: B023
      return d | (NO_HEAT if rng.random() < 0.3 else {}) | ({"side": None} if rng.random() < 0.2 else {})
    wheels = list(WHEELS)
    s = run(R.new_state(), [some(wheels) for _ in range(rng.randrange(18, 30))])
    assert s["order"] == wheels
    for _ in range(rng.randrange(1, 4)):
      old, wheels, seen = s["order"], moved(wheels, rng.choice(list(PATTERNS.values()))), False
      stray = rng.randrange(12)
      for i in range(rng.randrange(14, 30)):
        d = some(wheels)
        if i == stray:
          d |= {k: drive(moved(wheels, STRAIGHT))[k] for k in NO_HEAT}
        s = run(s, [d])
        assert tuple(s["order"]) == order(s)
        seen = seen or s["order"] != old
        if seen:
          assert all(w in (real, real.split("_")[0]) for w, real in zip(s["order"], wheels, strict=True)), (size, s, wheels)
      assert seen
    named += sum("_" in w for w in s["order"])
    # with this noise a difference this small never passes for a side
    assert all(w == w.split("_")[0] for i, w in enumerate(s["order"]) if abs(f if i in (0, 3) else r) <= 0.02)
  assert named > 700


@pytest.mark.parametrize("saved", [None, [], "x", {"order": ["a"]}, {"order": list(WHEELS)},
                                   {"order": list(WHEELS), "drives": "x", "pairs": [], "proven": [], "seen": []}])
def test_an_unusable_state_starts_over(saved):
  assert R.new_state(saved) == {"order": list(WHEELS), "drives": [], "pairs": [], "proven": [False, False], "seen": []}


class TestSummarize:
  def make(self, seconds=600, kph=100.0, dev=(0.048, 0.123, -0.189, 0.018), steer=0.0, accel=0.0, psi=None):
    t = np.arange(0, seconds, 0.01)
    speeds = kph * (1 + np.array(dev) / 100) * np.ones((len(t), 1))
    at = np.arange(5, seconds, 30.0)
    psi = psi or [[(a, 34.0 + min(a / 300, 1) * g) for a in at] for g in (0.8, 0.4, 0.4, 0.8)]
    return R.summarize(t, speeds, t, np.full(len(t), steer), np.full(len(t), accel), psi, [[(a, c) for a in at] for c in (35, 30, 30, 35)])

  def test_a_normal_drive(self):
    d = self.make()
    assert d["side"] == pytest.approx([-0.075, -0.207], abs=1e-3) and d["celsius"] == [35, 30, 30, 35]
    assert d["psi"][0] > d["psi"][1] + 0.3
    json.dumps(d)

  @pytest.mark.parametrize("kwargs", [{"steer": 5.0}, {"accel": 2.0}, {"seconds": 20}, {"kph": 40.0}])
  def test_no_side_without_straight_steady_road(self, kwargs):
    assert self.make(**kwargs)["side"] is None

  def test_readings_while_parked_or_too_few_do_not_count(self):
    d = self.make(kph=5.0)
    assert d["celsius"] is None and d["psi"] is None
    assert self.make(seconds=100)["celsius"] is None

  def test_air_let_out_is_not_warming_up(self):
    at = np.arange(5, 600, 30.0)
    assert self.make(psi=[[(a, 35.0 - (1.1 if a > 300 and i == 0 else 0)) for a in at] for i in range(4)])["psi"] is None

  def test_nothing(self):
    assert R.summarize([], [], [], [], [], [[]] * 4, [[]] * 4) == {"side": None, "celsius": None, "psi": None}


class TestDaemon:
  def route(self, root, n, segments=2, files=("rlog.zst",), t=None):
    name = f"{n:08x}--0123456789"
    for i in range(segments):
      p = root / f"{name}--{i}"
      p.mkdir()
      for f in files:
        (p / f).write_bytes(b"x")
        os.utime(p / f, (t or 1000 + n * 100 + i,) * 2)
    return name

  def test_only_finished_drives_oldest_first(self, tmp_path):
    a = self.route(tmp_path, 9, 12, t=5000)  # the counter restarts after a reflash: time decides
    b = self.route(tmp_path, 1, t=6000)
    self.route(tmp_path, 3, files=("rlog.zst", "rlog.zst.lock"))
    self.route(tmp_path, 4, files=("qlog.zst",))
    (tmp_path / "boot").mkdir()
    got = D.routes(str(tmp_path))
    assert [r for r, _ in got] == [a, b]
    assert [p.split("--")[-1] for p in got[0][1]] == [f"{i}/rlog.zst" for i in range(12)]

  def test_each_drive_once_and_a_broken_one_is_skipped(self, tmp_path):
    names = [self.route(tmp_path, n) for n in range(1, 15)]
    params = mock.Mock(store={})
    params.get = lambda k: json.loads(json.dumps(params.store.get(k)))
    params.put = lambda k, v, block: params.store.update({k: v})
    read = mock.Mock(side_effect=lambda logs: None if "0000000a--" in logs[0] else drive(WHEELS))
    assert D.check(params, str(tmp_path), read) == D.NEW_ROUTES
    s = params.store["TireRotation"]
    assert s["seen"] == names[-D.NEW_ROUTES:] and len(s["drives"]) == D.NEW_ROUTES - 1 and s["order"] == list(WHEELS)
    assert D.check(params, str(tmp_path), read) == 0 and read.call_count == D.NEW_ROUTES

  def test_a_side_set_in_the_app_during_a_read_is_kept(self, tmp_path):
    from openpilot.sunnypilot.selfdrive.car import tire_pressure
    names = [self.route(tmp_path, n) for n in (1, 2)]
    now = moved(WHEELS, STRAIGHT)
    state = R.new_state({"order": [w.split("_")[0] for w in now]})
    params = mock.Mock(store={"TireRotation": state | {"proven": [True, True]}})
    params.get, params.put = params.store.get, lambda k, v, block: params.store.update({k: v})
    def read(logs):
      if names[0] in logs[0]:  # the driver taps while the first log is read
        for tire in (1, 2):
          params.store["TireRotation"] = tire_pressure.set_side(params.store["TireRotation"], tire, now[tire - 1].split("_")[1])
      return drive(now)
    assert D.check(params, str(tmp_path), read) == 2
    s = params.store["TireRotation"]
    assert s["order"] == now and s["seen"] == names and len(s["drives"]) == 2
    # and the next rotation starts from there
    s = run(s, [drive(now)] * 9 + [drive(moved(now, X))] * 6)
    assert s["order"] == moved(now, X)

  def test_a_swap_during_a_read_starts_over(self, tmp_path):
    names = [self.route(tmp_path, n) for n in (1, 2)]
    params = Store()
    def read(logs):
      params.put("TireRotation", swap(params.get("TireRotation"), "front_left", "rear_left"))
      return drive(WHEELS)
    assert D.check(params, str(tmp_path), read) == 0
    swapped = params.get("TireRotation")["order"]
    assert D.check(params, str(tmp_path), lambda logs: pytest.fail("a drive from before the swap")) == 0
    s = params.get("TireRotation")
    assert s == {"order": swapped, "drives": [], "pairs": [], "proven": [False, False], "seen": names}

  def test_a_swap_leaves_out_the_drive_still_being_recorded(self, tmp_path):
    self.route(tmp_path, 1)
    now = self.route(tmp_path, 2, files=("rlog.zst", "rlog.zst.lock"))
    params = Store(TireRotation=swap(None, "front_left", "rear_left"))
    D.check(params, str(tmp_path), lambda logs: pytest.fail("before the swap"))
    assert now in params.get("TireRotation")["seen"]

  @pytest.mark.parametrize("seed", range(12))
  def test_fuzz_swaps_sides_and_rotations(self, tmp_path, seed):
    """The driver's order stands against everything driven before it, right drives never change it, and a rotation later on is
    found once there are enough drives after the last swap."""
    rng = random.Random(seed)
    params, wheels, logs, n = Store(), list(WHEELS), {}, 0
    def went(k):
      nonlocal n
      for _ in range(k):
        n += 1
        logs[self.route(tmp_path, n, t=n * 100.0)] = drive(wheels)
    def check():
      D.check(params, str(tmp_path), lambda paths: json.loads(json.dumps(logs[paths[0].split("/")[-2].rsplit("--", 1)[0]])))
      o = params.get("TireRotation")["order"]
      assert list(order({"order": o})) == o
      return o
    def driver_corrects():
      """Swaps until the page shows every tire where it is, like a person: hold the wrong one, tap where it belongs."""
      for _ in range(8):
        shown = view(None, params.get("TireRotation"))
        wrong = [w for w in WHEELS if wheels[shown["tire"][w] - 1] != w]
        if not wrong:
          break
        w = rng.choice(wrong)
        params.put("TireRotation", swap(params.get("TireRotation"), w, wheels[shown["tire"][w] - 1]))
      assert not wrong
    went(9)
    assert check() == wheels
    for _ in range(6):
      wheels = moved(wheels, rng.choice(list(PATTERNS.values())))
      if rng.random() < 0.5:  # the driver is faster, with some drives on the new wheels looked at, some not
        went(rng.randrange(5))
        if rng.random() < 0.5:
          check()
        went(rng.randrange(3))
        driver_corrects()
        # sides the view only guessed right stay open; the app's Set sides names them
        for axle in ("front", "rear"):
          tire = wheels.index(f"{axle}_left") + 1
          params.put("TireRotation", set_side(params.get("TireRotation"), tire, "left") or params.get("TireRotation"))
        assert check() == wheels
        for _ in range(9):
          went(1)
          assert check() == wheels
      else:
        went(6)
        assert check() == wheels
        went(9)
        assert check() == wheels

  def test_a_damaged_state_keeps_the_wheels_and_goes_on(self, tmp_path):
    name = self.route(tmp_path, 1)
    now = moved(WHEELS, X)
    params = mock.Mock(store={"TireRotation": {"order": now, "drives": [1], "pairs": [], "proven": [True, True], "seen": ["a"]}})
    params.get, params.put = params.store.get, lambda k, v, block: params.store.update({k: v})
    D.check(params, str(tmp_path), lambda logs: drive(now))
    s = params.store["TireRotation"]
    assert s["order"] == now and s["drives"] == [] and s["seen"] == ["a", name]

  def test_a_failing_reader_ends_quietly(self):
    assert D.read_apart(["/nonexistent/rlog.zst"]) is None

  @pytest.mark.parametrize(("fingerprint", "ok"), [("MAZDA_CX5_2022", True), ("MAZDA_CX9_2021", False), (None, False)])
  def test_car(self, fingerprint, ok):
    from opendbc.car.structs import car
    raw = fingerprint and car.CarParams.new_message(carFingerprint=fingerprint).to_bytes()
    assert D.is_read_car(mock.Mock(get=lambda k: raw)) == ok
