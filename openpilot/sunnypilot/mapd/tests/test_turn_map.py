"""The pre-turn map (live_map_data/turn_map.py): road match and junctions ahead from offline tiles, and its message."""
import math
import os

import pytest

from openpilot.cereal import messaging
from openpilot.sunnypilot.mapd.live_map_data import turn_map as TM
from openpilot.sunnypilot.mapd.live_map_data.ramp_end import tile_path

LAT0, LON0 = 42.9, -87.9  # tile 42.75..43.0 / -88.0..-87.75
KX = 111195. * math.cos(math.radians(LAT0))

def ll(x, y):
  return LAT0 + y / 111195., LON0 + x / KX

def write_tile(root, lat, lon, ways):
  """ways: [(id, hw, oneway, lanes, [(x, y), ...])] in metres from (LAT0, LON0)"""
  path = tile_path(str(root), lat, lon)
  la, lo = math.floor(lat / .25) * .25, math.floor(lon / .25) * .25
  msg = TM._offline.Offline.new_message(minLat=la, minLon=lo, maxLat=la + .25, maxLon=lo + .25)
  wl = msg.init('ways', len(ways))
  for w, (wid, hw, oneway, lanes, pts) in zip(wl, ways, strict=True):
    lls = [ll(*p) for p in pts]
    w.id, w.highwayClass, w.oneWay, w.lanes = wid, hw, oneway, lanes
    w.minLat, w.maxLat = min(p[0] for p in lls), max(p[0] for p in lls)
    w.minLon, w.maxLon = min(p[1] for p in lls), max(p[1] for p in lls)
    nl = w.init('nodes', len(lls))
    for n, (a, b) in zip(nl, lls, strict=True):
      n.latitude, n.longitude = a, b

  os.makedirs(os.path.dirname(path), exist_ok=True)
  with open(path, 'wb') as f:
    f.write(msg.to_bytes_packed())

def test_match_and_right_junction_ahead(tmp_path):
  write_tile(tmp_path, LAT0, LON0, [(1, 'residential', False, 2, [(0, -500), (0, 0), (0, 500)]),
                                    (2, 'residential', False, 2, [(0, 0), (300, 0)])])
  m = TM.TurnMap(str(tmp_path))
  road, amb = m.match(*ll(0, -120), 0.)
  assert road == {'hw': 'residential', 'oneway': False, 'lanes': 2} and not amb
  js = m.ahead()
  assert len(js) == 1 and abs(js[0]['d'] - 120.) < 1.
  assert [round(b['angle']) for b in js[0]['branches']] == [90]

def test_wrong_bearing_or_far_away_matches_nothing(tmp_path):
  write_tile(tmp_path, LAT0, LON0, [(1, 'residential', True, 1, [(0, -500), (0, 500)])])
  m = TM.TurnMap(str(tmp_path))
  assert m.match(*ll(0, 0), 180.) == (None, False)  # against a one-way
  assert m.match(*ll(40, 0), 0.) == (None, False)  # 40 m off the road
  assert m.ahead() == []

def test_missing_tile_gives_no_map(tmp_path):
  m = TM.TurnMap(str(tmp_path))
  assert m.match(*ll(0, 0), 0.) == (None, False)

def test_junction_across_a_tile_edge(tmp_path):
  """the box indexes every tile it touches: a side street just over the edge is found from the first tile"""
  y_edge = (43.0 - LAT0) * 111195.
  main = (1, 'secondary', False, 2, [(0, y_edge - 400), (0, y_edge), (0, y_edge + 60), (0, y_edge + 400)])  # tiles store a crossing way whole in both
  write_tile(tmp_path, LAT0, LON0, [main])
  write_tile(tmp_path, 43.05, LON0, [main,
                                     (2, 'residential', False, 0, [(0, y_edge + 60), (200, y_edge + 60)])])
  m = TM.TurnMap(str(tmp_path))
  road, _ = m.match(*ll(0, y_edge - 150), 0.)
  assert road is not None
  ds = [round(j['d']) for j in m.ahead()]
  assert any(abs(d - 210) <= 1 for d in ds), ds

def test_fill_round_trip():
  road = {'hw': 'primary', 'oneway': True, 'lanes': 3}
  js = [{'d': 80.5, 'pos': (42.9, -87.9), 'branches': [{'angle': 88., 'hw': 'residential', 'enter': True, 'lanes': 0, 'oneway': False},
                                                        {'angle': -90., 'hw': 'residential', 'enter': False, 'lanes': 1, 'oneway': True}]}]
  msg = messaging.new_message(TM.SERVICE)
  TM.fill(msg.customReserved12, road, False, js)
  m = messaging.log_from_bytes(msg.to_bytes()).customReserved12
  assert m.matched and not m.ambiguous and m.roadClass == 'primary' and m.roadOneWay and m.roadLanes == 3
  j = m.junctions[0]
  assert abs(j.distance - 80.5) < 1e-3 and [round(b.angle) for b in j.branches] == [88, -90]
  assert [b.enter for b in j.branches] == [True, False]
  msg = messaging.new_message(TM.SERVICE)
  TM.fill(msg.customReserved12, None, True, [])
  assert not msg.customReserved12.matched and msg.customReserved12.ambiguous and len(msg.customReserved12.junctions) == 0

def test_bearing_held_while_slow():
  pub = TM.TurnMapPublisher.__new__(TM.TurnMapPublisher)
  pub.held_bearing = None
  assert pub.bearing(123., 1.) == 123.  # nothing held yet: the raw one
  assert pub.bearing(10., 5.) == 10.
  assert pub.bearing(200., 1.) == 10.


def test_thread_survives_errors(mocker):
  """an error in a step (or building the publisher) is logged once and the loop keeps running"""
  calls = []

  class Pub:
    def __init__(self, *a):
      pass

    def step(self, now):
      calls.append(now)
      if len(calls) == 1:
        raise RuntimeError("boom")

  class RK:
    frame = 0

    def __init__(self, *a, **k):
      pass

    def keep_time(self):
      RK.frame += 1
      if RK.frame >= 3:
        raise KeyboardInterrupt  # BaseException: ends the test loop, not caught by the thread's except Exception

  mocker.patch.object(TM, 'TurnMapPublisher', Pub)
  mocker.patch.object(TM, 'Ratekeeper', RK)
  mocker.patch.object(TM, 'Params')
  mocker.patch.object(TM, 'get_gps_location_service', return_value='gpsLocationExternal')
  log = mocker.patch.object(TM.cloudlog, 'exception')
  with pytest.raises(KeyboardInterrupt):
    TM.turn_map_thread('root')
  assert len(calls) == 3 and log.call_count == 1
