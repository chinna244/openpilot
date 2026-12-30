import random
import time

import pytest

import openpilot.cereal.messaging as messaging
from opendbc.can import CANPacker, CANParser
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.pandad import can_list_to_can_capnp
from openpilot.system.settings_web import settings_web as sw
from openpilot.system.settings_web import vehicle_live as V


def counters(dist, fuel, coolant=122, outside=532):
  return 0x420, bytes([coolant, dist % 256, fuel % 256, 0, 0, 0, outside >> 8, outside & 0xFF]), 0


def level(raw):
  return 0x4F6, bytes([0x20, 0x41, raw, 0, 0, 0, 0, 0]), 0


OIL, TRANS = (0x7E8, bytes.fromhex("0562131034900000"), 0), (0x7E9, bytes.fromhex("05621e1c03080000"), 0)


def engine(p, rpm=2184, kph=104.6):
  return tuple(p.make_can_msg("ENGINE_DATA", 0, {"RPM": rpm, "SPEED": kph}))


def test_drive_values():
  p, live = CANPacker("mazda_2017"), V.VehicleLive()
  for i in range(80):  # 0.1 s steps, 29 m/s, 12 fuel counts a second
    live.feed([(0, [engine(p), counters(i * 14, i), level(89), tuple(p.make_can_msg("GEAR", 0, {"GEAR": 4, "GEAR_BOX": 6})),
                    tuple(p.make_can_msg("DOORS", 0, {})), OIL, TRANS])], i / 10)
  v = live.view(8.0)
  assert v == {"on": True, "rpm": 2180, "mph": 65, "gear": "D6", "mpg": round(14 * 0.2 / 1609.34 / (0.25 / 3785.41)), "fuel": 45,
               "doors": [], "coolant_f": 180, "oil_f": 202, "trans_f": 119, "outside_f": 41,
               "coolant_c": 82, "oil_c": 95, "trans_c": 48, "outside_c": 5}
  assert live.view(7.9 + V.STALE_S + 0.1) == {"on": False}


def test_temps_and_missing_values():
  p, live = CANPacker("mazda_2017"), V.VehicleLive()
  live.feed([(0, [engine(p, 750, 0), OIL])], 0.0)
  v = live.view(0.0)
  live.feed([(0, [level(80), level(0), level(255)])], 0.0)
  assert live.view(0.0)["fuel"] == 40  # not a level
  assert v["oil_f"] == 202 and all(v[k] is None for k in ("trans_f", "coolant_f", "fuel", "gear", "doors", "mpg"))
  for t in range(1, 30):
    live.feed([(0, [engine(p, 750, 0)])], float(t))
    assert (live.view(float(t))["oil_f"] is None) == (t > V.TEMP_STALE_S)


def test_mpg_stopped_coasting_and_after_a_gap():
  p, live = CANPacker("mazda_2017"), V.VehicleLive()
  for i in range(60):
    live.feed([(0, [engine(p), counters(250, i)])], i / 10)
  assert live.view(6.0)["mpg"] is None  # idling
  fast = V.VehicleLive()
  for i in range(30):
    fast.feed([(0, [engine(p), counters(i * 14, i)])], i / 10)
    assert (fast.view(i / 10)["mpg"] is None) == (i < 20)
  for i in range(60, 120):
    live.feed([(0, [engine(p), counters(i * 10, 59)])], i / 10)
  assert live.view(12.0)["mpg"] == V.MPG_MAX  # no fuel
  before = live.dist, live.fuel
  live.feed([(0, [engine(p), counters(3, 3)])], 13.5)  # more than a second without counters: they may have wrapped
  assert (live.dist, live.fuel) == before
  live.feed([(0, [engine(p), counters(7, 7)])], 20.0)
  assert live.view(20.0)["mpg"] is None


def test_gear_shown_through_a_shift():
  p, live = CANPacker("mazda_2017"), V.VehicleLive()
  seen = []
  for shifter, box in ((1, 0), (2, 14), (3, 15), (4, 15), (4, 1), (4, 15), (4, 2), (1, 0)):
    live.feed([(0, [engine(p), tuple(p.make_can_msg("GEAR", 0, {"GEAR": shifter, "GEAR_BOX": box}))])], 0.0)
    seen.append(live.view(0.0)["gear"])
  assert seen == ["P", "R", "N", "D", "D1", "D1", "D2", "P"]


def test_fuzz_matches_the_dbc():
  rng = random.Random(0)
  parser = CANParser("mazda_2017", [("ENGINE_DATA", 0), ("GEAR", 0), ("DOORS", 0), ("CHECK_AND_TEMP", 0)], 0)
  for i in range(300):
    frames = [(a, rng.randbytes(8), 0) for a in (V.ENGINE_DATA, V.GEAR, V.DOORS, V.trip_fuel.COUNTER_ADDR)]
    live = V.VehicleLive()
    live.feed([(i, frames)], 0.0)
    parser.update([(i * 10 ** 7 + 1, frames)])
    e, g, d = (parser.vl[k] for k in ("ENGINE_DATA", "GEAR", "DOORS"))
    v = live.view(0.0)
    assert (live.vals["rpm"][1], live.vals["kph"][1]) == pytest.approx((e["RPM"], e["SPEED"]))
    out = parser.vl["CHECK_AND_TEMP"]
    assert live.vals["coolant"][1] == out["COOLANT_TEMP"]
    assert live.vals.get("outside", (0, None))[1] == (out["OUTDOOR_TEMP"] if -40 < out["OUTDOOR_TEMP"] <= 60 else None)
    letter = V.GEARS.get(int(g["GEAR"]))
    assert v["gear"] == (f"D{int(g['GEAR_BOX'])}" if letter == "D" and 1 <= g["GEAR_BOX"] <= 6 else letter)
    assert v["doors"] == [n for n, s in zip(("Front left", "Front right", "Rear left", "Rear right", "Liftgate"), ("FL", "FR", "BL", "BR", "LEFTGATE"),
                                            strict=True) if d[s]]


def test_other_buses_and_short_frames_ignored():
  p, live = CANPacker("mazda_2017"), V.VehicleLive()
  live.feed([(0, [(a, d, s) for a, d, _ in (engine(p), counters(1, 1), OIL) for s in (2, 128)] + [(0x202, b"\1", 0)])], 0.0)
  assert live.view(0.0) == {"on": False}


def test_reads_the_bus_only_while_asked(monkeypatch):
  monkeypatch.setattr(V, "KEEP_S", 0.6)
  monkeypatch.setattr(V, "FIRST_S", 0.3)
  with OpenpilotPrefix():
    p, live = CANPacker("mazda_2017"), V.VehicleLive()
    assert live.read()["on"] is False  # car off
    thread = live.thread
    pm = messaging.PubMaster(["can"])
    for _ in range(10):
      pm.send("can", can_list_to_can_capnp([engine(p), level(80)]))
      time.sleep(0.05)
      v = live.read()
    assert v["on"] and v["fuel"] == 40 and live.thread is thread
    thread.join(3)
    assert not thread.is_alive() and live.thread is None
    t = time.monotonic()
    live.read(wait=False)  # the C4's page: never held up
    assert time.monotonic() - t < 0.1
    live.thread.join(3)
    sock = live.sock
    for _ in range(5):
      pm.send("can", can_list_to_can_capnp([engine(p), level(60)]))  # while nobody looks: old by the time the page opens
    assert live.read() == {"on": False}
    assert live.thread is not None and live.thread is not thread and live.sock is sock  # never a second reader slot
    pm.send("can", can_list_to_can_capnp([engine(p), level(70)]))
    time.sleep(0.25)
    assert live.read()["fuel"] == 35
    live.thread.join(3)


FUEL = {"counts": 15959, "m": 40877, "start": 47.5, "end": 39.5, "t": 5.0}
REPORT = {"version": 1, "miles": 25.3, "duration_s": 1975, "engaged_pct": 80, "mads_pct": 5, "avg_mph": 46, "max_mph": 72, "path": []}


@pytest.fixture
def drives(monkeypatch):
  """(newest first) finished drives the C4 has, their reports, the TripFuel param and the route being recorded."""
  def setup(routes, reports=None, fuel=None, current=None, on=False, recording=()):
    monkeypatch.setattr(sw, "_last_drive_cache", (-1e9, False, None))
    monkeypatch.setattr(sw.VEHICLE_LIVE, "read", lambda: {"on": on})
    monkeypatch.setattr(sw, "scan_drives", lambda: [{"route": r, "end": 100.0 - i, "recording": r in recording} for i, r in enumerate(routes)])
    monkeypatch.setattr(sw.drive_report, "summary", lambda r: (reports or {}).get(r))
    monkeypatch.setattr(sw, "params", {"TripFuel": fuel, "CurrentRoute": current})
    return sw.vehicle_live_state()
  return setup


def test_parked_shows_the_last_drive_and_the_tank(drives):
  s = drives(["idle", "b", "a"], {"idle": {**REPORT, "miles": 0.0}, "b": REPORT, "a": {**REPORT, "miles": 3}},
             {"b": FUEL, "idle": {**FUEL, "m": 0, "end": 90}}, current="idle")
  assert s["tank"] == 90  # filled up, then started without driving
  assert s["last"] == {"route": "b", "t": 99.0, "miles": 25.3, "duration_s": 1975, "avg_mph": 46, "max_mph": 72, "engaged_pct": 80,
                       "gallons": 1.05, "mpg": 24, "end": 40}


def test_a_drive_from_before_the_fuel_numbers(drives):
  s = drives(["a"], {"a": REPORT})
  assert s["tank"] is None and s["last"]["miles"] == 25.3 and s["last"]["mpg"] is None


def test_just_parked_before_the_report(drives):
  s = drives(["b", "a"], {"a": REPORT}, {"b": FUEL}, current="b")
  assert (s["last"]["route"], s["last"]["miles"], s["last"]["mpg"], s["last"]["duration_s"]) == ("b", 25.4, 24, None)


def test_while_driving_it_is_the_drive_before(drives):
  s = drives(["now", "b"], {"b": REPORT}, {"b": FUEL, "now": {**FUEL, "end": 30}}, current="now", on=True, recording=("now",))
  assert s["last"]["route"] == "b" and s["last"]["end"] == 40


def test_key_on_while_current_route_still_names_the_last_drive(drives):
  assert drives(["b", "a"], {"b": REPORT, "a": REPORT}, current="b", on=True)["last"]["route"] == "b"


def test_openpilot_share_is_the_rings(drives):
  ring = {"both": 40, "steer": 10, "cruise": 0, "stop": 10, "help": 10, "you": 30}
  assert drives(["a"], {"a": {**REPORT, "ring": ring}})["last"]["engaged_pct"] == 60
  assert drives(["a"], {"a": {**REPORT, "ring": None}})["last"]["engaged_pct"] == 80


def test_old_fuel_numbers_come_from_the_report(drives):
  assert drives(["a"], {"a": {**REPORT, "fuel": {"gallons": 0.5, "mpg": 30, "start": 50, "end": 45}}})["last"]["mpg"] == 30


def test_nothing_yet(drives):
  assert drives([]) == {"on": False, "last": None, "tank": None}


def test_a_new_start_is_noticed_at_once(drives, monkeypatch):
  drives(["b"], {"b": REPORT}, current="b")
  monkeypatch.setattr(sw, "scan_drives", lambda: pytest.fail("cached"))
  assert sw.vehicle_live_state()["last"]["route"] == "b"
  monkeypatch.setattr(sw.VEHICLE_LIVE, "read", lambda: {"on": True})
  monkeypatch.setattr(sw, "scan_drives", lambda: [{"route": "c", "end": 1.0, "recording": True}, {"route": "a", "end": 0.0, "recording": False}])
  monkeypatch.setattr(sw.drive_report, "summary", lambda r: REPORT)
  assert sw.vehicle_live_state()["last"]["route"] == "a"
