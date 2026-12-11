"""The card map: card_db_build.py on a synthetic source database (same tables and columns as the decoded card), read back by
live_map_data/card_map.py."""
import math
import os
import sqlite3
import struct

import pytest

from openpilot.sunnypilot.mapd import card_db_build as B
from openpilot.sunnypilot.mapd.live_map_data import card_map as CM

LAT0, LON0 = 42.9, -87.9
KX = 111195. * math.cos(math.radians(LAT0))
SP = 50


def ll(x, y):
  return LAT0 + y / 111195., LON0 + x / KX


def geom(pts):
  return b''.join(struct.pack('<ii', round(ll(*p)[0] * 1e7), round(ll(*p)[1] * 1e7)) for p in pts)


def build(tmp_path, links, stops=(), spaces=(SP,)):
  """links: [(link_id, tile, pts in m, oneway 0/1/2, road_type, speed_fwd, speed_bwd, start_node, end_node[, space])];
  stops: [(link_id, (x, y)[, space])]"""
  src = sqlite3.connect(str(tmp_path / 'src.sqlite'))
  src.executescript('''
    CREATE TABLE links(space INT, tile INT, idx INT, link_id INT, attr INT, start_node INT, end_node INT, geom BLOB,
                       min_lat REAL, min_lon REAL, max_lat REAL, max_lon REAL);
    CREATE TABLE attrs(space INT, attr INT, oneway INT, road_type INT, ramp INT, lanes INT, lanes_fwd INT, lanes_bwd INT,
                       speed_fwd INT, speed_bwd INT);
    CREATE TABLE relations(space INT, link_id INT, lat REAL, lon REAL, is_stop_sign INT, kind TEXT);
  ''')
  for i, (lid, tile, pts, ow, rt, vf, vb, sn, en, *sp) in enumerate(links):
    s = sp[0] if sp else SP
    src.execute('INSERT INTO attrs VALUES (?, ?, ?, ?, 0, 2, 1, 1, ?, ?)', (s, i, ow, rt, vf, vb))
    la, lo = [ll(*p)[0] for p in pts], [ll(*p)[1] for p in pts]
    src.execute('INSERT INTO links VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)',
                (s, tile, i, lid, i, sn, en, geom(pts), min(la), min(lo), max(la), max(lo)))
  for lid, (x, y), *sp in stops:
    src.execute('INSERT INTO relations VALUES (?, ?, ?, ?, 1, ?)', (sp[0] if sp else SP, lid, *ll(x, y), 'traffic_sign'))
  src.commit()
  out_path = str(tmp_path / 'card.sqlite')
  B.main([str(tmp_path / 'src.sqlite'), out_path, *map(str, spaces)])
  return out_path


# a north-south main road (secondary, 30 mph) through a junction at (0, 0) with an east street (residential, 25 mph)
MAIN = [(1, 1, [(0, -400), (0, 0)], 0, 1, 30, 30, 10, 11), (2, 1, [(0, 0), (0, 400)], 0, 1, 30, 30, 11, 12),
        (3, 1, [(0, 0), (300, 0)], 0, 15, 25, 25, 11, 13)]


def test_speed_limit_and_direction(tmp_path):
  m = CM.CardMap(build(tmp_path, MAIN + [(4, 1, [(-100, -300), (-100, 300)], 1, 1, 40, 0, 20, 21)]))
  r = m.update(*ll(0, -150), 0., 3.)
  assert r['matched'] and r['speed_limit'] == 30.
  r = m.update(*ll(-100, 0), 0., 3.)  # one-way along its geometry, driven along it
  assert r['speed_limit'] == 40.
  assert m.update(*ll(-100, 0), 180., 3.)['speed_limit'] == 0.  # against a one-way: no match


def test_one_way_against_geometry_is_turned_around_with_its_speeds(tmp_path):
  # oneway 2: travel only against the stored geometry (north to south here); its limit is speed_bwd
  path = build(tmp_path, [(5, 1, [(0, -300), (0, 300)], 2, 1, 0, 35, 30, 31)])
  db = sqlite3.connect(path)
  ow, vf, vb, g = db.execute('SELECT oneway, speed_fwd, speed_bwd, geom FROM links').fetchone()
  first_lat = struct.unpack_from('<i', g, 0)[0] / 1e7
  assert (ow, vf, vb) == (1, 35, 0) and first_lat > LAT0  # now stored north to south
  m = CM.CardMap(path)
  assert m.update(*ll(0, 0), 180., 3.)['speed_limit'] == 35.
  assert m.update(*ll(0, 0), 0., 3.)['speed_limit'] == 0.


def test_cross_tile_end_is_snapped_and_the_junction_found(tmp_path):
  # the east street lies in tile 2; its first point stops 12 m short of the main road's node (unresolved node ref -7)
  links = MAIN[:2] + [(3, 2, [(12, 0), (300, 0)], 0, 15, 25, 25, -7, 13)]
  m = CM.CardMap(build(tmp_path, links))
  m.update(*ll(0, -150), 0., 3.)
  js = m.main.ahead()
  assert js and abs(js[0]['d'] - 150.) < 3.
  assert any(abs(b['angle'] - 90.) < 5. for b in js[0]['branches'])


def test_unsnapped_without_the_fix_has_no_junction(tmp_path):
  links = MAIN[:2] + [(3, 2, [(12, 0), (300, 0)], 0, 15, 25, 25, 99, 13)]  # a resolved node ref: no snapping
  m = CM.CardMap(build(tmp_path, links))
  m.update(*ll(0, -150), 0., 3.)
  assert not any(abs(b['angle'] - 90.) < 5. for j in m.main.ahead() for b in j['branches'])


def test_main_road_first_service_road_only_when_alone(tmp_path):
  # a service road (5 mph) 6 m east of and along the main road, and one far away on its own
  links = MAIN + [(6, 1, [(6, -300), (6, -50)], 0, 3, 5, 5, 40, 41), (7, 1, [(500, -300), (500, 300)], 0, 3, 5, 5, 42, 43)]
  m = CM.CardMap(build(tmp_path, links))
  assert m.update(*ll(4, -150), 0., 3.)['speed_limit'] == 30.
  r = m.update(*ll(500, 0), 0., 3.)
  assert r['speed_limit'] == 5. and not r['matched'] and r['stop_m'] is None
  # junctions never see the service road
  m.update(*ll(0, -350), 0., 3.)
  assert all(b['hw'] != 'service' for j in m.main.ahead() for b in j['branches'])


def test_straight_continuation_is_not_ambiguous_a_parallel_road_is(tmp_path):
  m = CM.CardMap(build(tmp_path, MAIN))
  assert m.update(*ll(0, 2), 0., 3.)['matched']  # next to the node: link 1 and link 2 are one road
  par = MAIN + [(8, 1, [(10, -300), (10, 300)], 0, 1, 45, 45, 50, 51)]
  tmp2 = tmp_path / 'b'
  tmp2.mkdir()
  m = CM.CardMap(build(tmp2, par))
  r = m.update(*ll(5, -150), 0., 3.)
  assert not r['matched'] and r['speed_limit'] == 0.


def test_stop_ahead_on_link_and_on_straight_continuation(tmp_path):
  m = CM.CardMap(build(tmp_path, MAIN, stops=[(1, (0, 0))]))
  assert m.update(*ll(0, -100), 0., 3.)['stop_m'] == pytest.approx(100., abs=1.)
  assert m.main.stop_node == pytest.approx(ll(0, 0), abs=1e-6)  # the sign's identity (card stop slowdown)
  assert m.update(*ll(0, -100), 180., 3.)['stop_m'] is None  # driving away from it
  assert m.main.stop_node is None
  assert m.update(*ll(0, -300), 0., 3.)['stop_m'] is None  # beyond 150 m
  tmp2 = tmp_path / 'b'
  tmp2.mkdir()
  m = CM.CardMap(build(tmp2, MAIN, stops=[(2, (0, 400))]))  # on the next link, at its far end
  assert m.update(*ll(0, -50), 0., 3.)['stop_m'] is None  # 450 m away
  assert m.update(*ll(0, 290), 0., 3.)['stop_m'] == pytest.approx(110., abs=1.)
  assert m.main.stop_node == pytest.approx(ll(0, 400), abs=1e-6)


def test_stop_not_on_a_turn(tmp_path):
  m = CM.CardMap(build(tmp_path, MAIN, stops=[(3, (300, 0))]))  # the east street's sign: reached only by turning
  assert m.update(*ll(0, -50), 0., 3.)['stop_m'] is None


def test_poor_fix_gives_nothing(tmp_path):
  m = CM.CardMap(build(tmp_path, MAIN, stops=[(1, (0, 0))]))
  for hacc in (0., 15.1, 50.):
    assert m.update(*ll(0, -100), 0., hacc) == {'speed_limit': 0., 'stop_m': None, 'matched': False, 'service': False}
  assert m.update(*ll(0, -100), 0., 15.)['matched']


def test_schema_and_missing_file(tmp_path):
  path = build(tmp_path, MAIN)
  db = sqlite3.connect(path)
  db.execute("UPDATE meta SET value = '99' WHERE key = 'schema_version'")
  db.commit()
  with pytest.raises(ValueError):
    CM.CardMap(path)


def test_stop_not_around_a_corner(tmp_path):
  # the road itself turns 90 deg at (0, 0) (no straight on); the sign at the far end of the east leg is not on our road ahead
  corner = [MAIN[0], (3, 1, [(0, 0), (100, 0)], 0, 1, 30, 30, 11, 13)]
  m = CM.CardMap(build(tmp_path, corner, stops=[(3, (100, 0))]))
  assert m.update(*ll(0, -40), 0., 3.)['stop_m'] is None


def test_main_graph_snaps_to_the_junction_not_a_driveway(tmp_path):
  # the east street (tile 2) stops 12 m short of the main road's node; a driveway end sits 9 m from that node, closer to it
  links = MAIN[:2] + [(3, 2, [(12, 0), (300, 0)], 0, 15, 25, 25, -7, 13), (9, 1, [(9, 2), (9, 60)], 0, 3, 5, 5, 60, 61)]
  m = CM.CardMap(build(tmp_path, links))
  m.update(*ll(0, -150), 0., 3.)
  js = m.main.ahead()
  assert js and abs(js[0]['d'] - 150.) < 3. and any(abs(b['angle'] - 90.) < 5. for b in js[0]['branches'])


def test_one_way_against_with_a_cross_tile_end(tmp_path):
  # oneway 2 link in tile 2 whose stored START is unresolved (-7): after turning it around that is its END, snapped to (0, 0)
  links = MAIN[:2] + [(3, 2, [(12, 0), (300, 0)], 2, 15, 0, 25, -7, 13)]
  m = CM.CardMap(build(tmp_path, links))
  m.update(*ll(150, 0), 270., 3.)  # driving west along it, toward the main road
  assert m.main.speed_limit() == 25.
  js = m.main.ahead()
  assert js and abs(js[0]['d'] - 150.) < 3.


def test_stop_sign_of_another_region_with_the_same_link_id(tmp_path):
  links = MAIN + [(1, 7, [(5000, -400), (5000, 0)], 0, 1, 30, 30, 70, 71, 14)]
  m = CM.CardMap(build(tmp_path, links, stops=[(1, (5000, 0), 14)], spaces=(SP, 14)))
  assert m.update(*ll(0, -100), 0., 3.)['stop_m'] is None  # Illinois link 1's sign is not on Wisconsin link 1
  assert m.update(*ll(5000, -100), 0., 3.)['stop_m'] == pytest.approx(100., abs=1.)


def test_main_road_without_a_limit_does_not_take_the_service_road(tmp_path):
  links = [(1, 1, [(0, -400), (0, 400)], 0, 1, 0, 0, 10, 11), (6, 1, [(6, -300), (6, 300)], 0, 3, 5, 5, 40, 41)]
  r = CM.CardMap(build(tmp_path, links)).update(*ll(3, 0), 0., 3.)
  assert r['matched'] and r['speed_limit'] == 0.


def test_unreadable_files_and_read_errors(tmp_path):
  bad = tmp_path / 'bad.sqlite'
  bad.write_bytes(b'not a database' * 100)
  bad_dir = tmp_path / 'bad'
  bad_dir.mkdir()
  os.replace(bad, bad_dir / 'card_XX.sqlite')
  sqlite3.connect(str(bad_dir / 'card_YY.sqlite')).execute('CREATE TABLE x(a)')
  (bad_dir / 'card_ZZ.sqlite.part').write_bytes(b'partial')
  assert CM.open_card_map(str(bad_dir)) is None
  assert CM.open_card_map(str(tmp_path / 'missing')) is None
  folder = tmp_path / 'navsd'
  folder.mkdir()
  os.replace(build(tmp_path, MAIN), folder / 'card_WI.sqlite')
  m = CM.open_card_map(str(folder))
  assert m is not None and m.update(*ll(0, -100), 0., 3.)['matched']
  m.db.close()
  m.main._center = None  # force a rebuild on the closed connection
  assert m.update(*ll(0, -100), 0., 3.) == {'speed_limit': 0., 'stop_m': None, 'matched': False, 'service': False}


# ---------- wiring: the turn map publisher and the liveMapDataSP speed limit
import time
from types import SimpleNamespace

from openpilot.sunnypilot.mapd.live_map_data import turn_map as TM
from openpilot.sunnypilot.mapd.tests.test_turn_map import write_tile


class FakeSM:
  def __init__(self, g):
    self.g, self.updated, self.logMonoTime = g, {'gpsLocation': True}, {'gpsLocation': 5}

  def update(self, timeout):
    pass

  def __getitem__(self, k):
    return self.g


class FakePM:
  def send(self, svc, msg):
    self.msg = msg


def publisher(tmp_path, card, x, y, bearing=0., speed=10., hacc=3.):
  pub = TM.TurnMapPublisher.__new__(TM.TurnMapPublisher)
  pub.map, pub.card, pub.gps_service = TM.TurnMap(str(tmp_path / 'tiles')), card, 'gpsLocation'
  pub.held_bearing, pub.error_logged, pub.pm = None, False, FakePM()
  la, lo = ll(x, y)
  pub.sm = FakeSM(SimpleNamespace(hasFix=True, latitude=la, longitude=lo, bearingDeg=bearing, speed=speed, horizontalAccuracy=hacc))
  assert pub.step(0.)
  return pub.pm.msg.customReserved12


def test_publisher_uses_the_card_and_shares_its_limit(tmp_path):
  card = CM.CardMap(build(tmp_path, MAIN, stops=[(1, (0, 0))]))
  m = publisher(tmp_path, card, 0, -100)
  assert m.cardMatched and m.matched and m.roadClass == 'secondary'
  assert len(m.junctions) and abs(m.junctions[0].distance - 100.) < 2.
  assert abs(m.cardStopDistance - 100.) < 2.
  assert (m.cardStopLatitude, m.cardStopLongitude) == pytest.approx(ll(0, 0), abs=1e-6)
  assert CM.SHARED_LIMIT.get(time.monotonic()) == (30., False)


def test_publisher_falls_back_to_osm_and_shares_no_limit(tmp_path):
  write_tile(tmp_path / 'tiles', LAT0, LON0, [(1, 'residential', False, 2, [(0, -500), (0, 0), (0, 500)]),
                                              (2, 'residential', False, 2, [(0, 0), (300, 0)])])
  card = CM.CardMap(build(tmp_path, MAIN, stops=[(1, (0, 0))]))
  m = publisher(tmp_path, card, 0, -100, hacc=20.)  # too poor for the card; OSM matches as today (pre-turn gates on hacc)
  assert not m.cardMatched and m.matched and m.roadClass == 'residential' and m.cardStopDistance == -1.
  assert m.cardStopLatitude == 0. and m.cardStopLongitude == 0.
  m = publisher(tmp_path, None, 0, -100)  # no card file at all
  assert not m.cardMatched and m.matched and m.cardStopDistance == -1.


def test_publisher_holds_the_card_limit_through_poor_fixes_and_stops(tmp_path, mocker):
  shared = CM.SharedLimit()
  mocker.patch.object(CM, 'SHARED_LIMIT', shared)
  card = CM.CardMap(build(tmp_path, MAIN))
  publisher(tmp_path, card, 0, -100)
  assert shared.get(time.monotonic()) == (30., False)
  publisher(tmp_path, card, 0, -100, hacc=20.)  # one poor fix (Jetson fallback): the card limit stays
  assert shared.get(time.monotonic()) == (30., False)
  publisher(tmp_path, card, 500, 0)  # a confident fix with no card road: not an answer either
  assert shared.get(time.monotonic()) == (30., False)
  shared.put(time.monotonic() - 1.5, 30., False)
  publisher(tmp_path, card, 0, -100, speed=1.)  # stopped: held (refreshed), never replaced by mapd's at every stop
  assert shared.get(time.monotonic() + 1.) == (30., False)
  shared.put(time.monotonic() - 2., 30., False)
  publisher(tmp_path, card, 0, -100, hacc=20.)
  assert shared.get(time.monotonic()) is None  # only poor fixes for 1.6 s: mapd's


def test_shared_limit_ages_out():
  s = CM.SharedLimit()
  assert s.get(10.) is None
  s.put(10., 30., False)
  assert s.get(11.6) == (30., False) and s.get(11.7) is None and s.get(9.) is None
  s.hold(11.5)  # stopping while fresh: kept
  assert s.get(13.) == (30., False)
  s.hold(300.)  # stopping after it expired (minutes later, maybe another road): not revived
  assert s.get(300.5) is None


@pytest.fixture
def osm(mocker):
  from openpilot.sunnypilot.mapd.live_map_data import osm_map_data as O
  d = O.OsmMapData.__new__(O.OsmMapData)
  d.mem_params = SimpleNamespace(get=lambda k: {'MapSpeedLimit': 11.0}.get(k))
  d.policy = 2
  shared = CM.SharedLimit()
  mocker.patch.object(CM, 'SHARED_LIMIT', shared)
  return d, shared


def test_speed_limit_card_first_then_mapd(osm):
  d, shared = osm
  assert d.get_current_speed_limit() == 11.0  # no card value: mapd's
  shared.put(time.monotonic(), 30., False)
  assert d.get_current_speed_limit() == pytest.approx(30. * 0.44704)
  shared.put(time.monotonic(), 0., False)  # the card has no limit here: mapd's
  assert d.get_current_speed_limit() == 11.0
  shared.put(time.monotonic() - 2., 30., False)  # stale
  assert d.get_current_speed_limit() == 11.0


def test_service_road_limit_not_used_under_combined(osm):
  d, shared = osm
  shared.put(time.monotonic(), 15., True)
  assert d.get_current_speed_limit() == pytest.approx(15. * 0.44704)  # car first (2)
  d.policy = 4
  assert d.get_current_speed_limit() == 11.0
  shared.put(time.monotonic(), 30., False)
  assert d.get_current_speed_limit() == pytest.approx(30. * 0.44704)


@pytest.mark.parametrize("service", [False, True])
def test_parking_lot_5_mph_never_used(osm, service):
  # replay 2026-12-10: the card's 5 mph (parking lots) became the limit on 5,256 moving points and made 280 of 332 limit swaps;
  # mapd's value there was often the road beside the lot (more raise prompts than no limit at all)
  d, shared = osm
  for policy in (2, 4):
    d.policy = policy
    shared.put(time.monotonic(), 5., service)
    assert d.get_current_speed_limit() == (11.0 if service and policy == 4 else 0.)  # Combined skips service roads: mapd's
    shared.put(time.monotonic(), 8.9, service)
    assert d.get_current_speed_limit() == (11.0 if service and policy == 4 else 0.)
    shared.put(time.monotonic(), CM.LIMIT_MIN_MPH, False)
    assert d.get_current_speed_limit() == pytest.approx(CM.LIMIT_MIN_MPH * 0.44704)


def test_ramp_end_gets_mapds_own_limit(osm, mocker):
  d, shared = osm
  shared.put(time.monotonic(), 30., False)
  d.mem_params = SimpleNamespace(get=lambda k: {'MapSpeedLimit': 11.0, 'RoadName': 'x'}.get(k))
  d.localizer_valid, d.last_bearing = True, 0.
  from openpilot.sunnypilot.navd.helpers import Coordinate
  d.last_position = Coordinate(LAT0, LON0)
  d.ramp_end = SimpleNamespace(update=mocker.Mock(return_value=(0., 0.)))
  d.get_next_speed_limit_and_distance()
  assert d.ramp_end.update.call_args.args[3] == 11.0


def test_turn_map_imports_first():
  # mapd_manager imports turn_map before anything imports card_map (card_map subclasses TurnMap): no import cycle
  import subprocess
  import sys
  code = 'import openpilot.sunnypilot.mapd.live_map_data.turn_map, openpilot.sunnypilot.mapd.mapd_manager; ' + \
         'import openpilot.sunnypilot.mapd.live_map_data.card_map as c; print(c.CardGraph.__mro__[1].__name__)'
  r = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True, timeout=120)
  assert r.returncode == 0, r.stderr[-2000:]
  assert r.stdout.strip() == 'TurnMap'


def test_read_error_backs_off(tmp_path, mocker):
  m = CM.CardMap(build(tmp_path, MAIN))
  calls = mocker.spy(m.main, 'match')
  m.db.close()
  m.main._center = None
  assert not m.update(*ll(0, -100), 0., 3.)['matched']
  assert not m.update(*ll(0, -100), 0., 3.)['matched']
  assert calls.call_count == 1  # the second fix is not tried


def test_per_state_files_overlap_at_the_border_and_list_in_the_manifest(tmp_path):
  import json
  # WI (space 50) north of y=0, IL (space 14) south; a road crosses the border at y=0, split into one link per state;
  # a far IL road 20 km south is not WI's business
  links = [(1, 1, [(0, 0), (0, 2000)], 0, 1, 45, 45, 10, 11, 50), (2, 7, [(0, -2000), (0, 0)], 0, 1, 55, 55, 12, 10, 14),
           (3, 7, [(5000, -22000), (5000, -20000)], 0, 1, 30, 30, 20, 21, 14)]
  build(tmp_path, links, spaces=(50, 14))
  src = sqlite3.connect(str(tmp_path / 'src.sqlite'))
  src.execute('CREATE TABLE regions(space INT, name TEXT)')
  src.executemany('INSERT INTO regions VALUES (?, ?)', [(50, 'USA_WI'), (14, 'USA_IL'), (99, 'CAN_ON')])
  src.commit()
  out = tmp_path / 'states'
  B.main(['--states', str(tmp_path / 'src.sqlite'), str(out)])
  man = json.load(open(out / 'manifest.json'))
  assert sorted(man['states']) == ['IL', 'WI'] and man['schema_version'] == CM.SCHEMA_VERSION
  for st in ('WI', 'IL'):
    e = man['states'][st]
    assert os.path.getsize(out / e['file']) == e['size'] and B.sha256(str(out / e['file'])) == e['sha256']
  wi = sqlite3.connect(str(out / 'card_WI.sqlite'))
  assert sorted(r[0] for r in wi.execute('SELECT link_id FROM links')) == [1, 2]  # IL's border link is in WI's file, the far one not
  assert wi.execute("SELECT value FROM meta WHERE key = 'state'").fetchone()[0] == 'WI'
  # resumable: a second run builds nothing new
  mtime = os.path.getmtime(out / 'card_WI.sqlite')
  B.main(['--states', str(tmp_path / 'src.sqlite'), str(out)])
  assert os.path.getmtime(out / 'card_WI.sqlite') == mtime


def test_several_state_files_are_one_map_without_doubles(tmp_path):
  # two state files sharing the border link 2 (WI's carries it as its neighbour margin) and its stop sign
  links = [(1, 1, [(0, -400), (0, 0)], 0, 1, 30, 30, 10, 11), (2, 1, [(0, 0), (0, 400)], 0, 1, 40, 40, 11, 12)]
  folder = tmp_path / 'navsd'
  folder.mkdir()
  a, b = tmp_path / 'a', tmp_path / 'b'
  a.mkdir()
  b.mkdir()
  os.replace(build(a, links, stops=[(2, (0, 400))]), folder / 'card_WI.sqlite')
  os.replace(build(b, links[1:], stops=[(2, (0, 400))]), folder / 'card_IL.sqlite')
  m = CM.open_card_map(str(folder))
  assert len(m.dbs) == 2
  r = m.update(*ll(0, 300), 0., 3.)
  assert r['speed_limit'] == 40. and r['matched'] and r['stop_m'] == pytest.approx(100., abs=1.)
  assert len(m.main.ways) == 2  # link 2 once
  assert len(m._stops_near(*ll(0, 300))[(SP, 2)]) == 1  # its stop sign once
  sig = CM.folder_signature(str(folder))
  os.remove(folder / 'card_IL.sqlite')
  assert CM.folder_signature(str(folder)) != sig


def test_a_state_file_far_away_is_not_read(tmp_path):
  folder = tmp_path / 'navsd'
  folder.mkdir()
  os.replace(build(tmp_path, MAIN), folder / 'card_WI.sqlite')
  db = sqlite3.connect(str(folder / 'card_WI.sqlite'))
  db.execute("INSERT INTO meta VALUES ('bbox', '[30.0, 31.0, -100.0, -99.0]')")  # says it covers Texas
  db.commit()
  m = CM.open_card_map(str(folder))
  assert not m.update(*ll(0, -100), 0., 3.)['matched']


def test_a_border_link_comes_from_its_own_states_file(tmp_path):
  # link 7 is Wisconsin's (space 50). IL's file carries a cut copy (border margin), WI's file the whole link.
  folder = tmp_path / 'navsd'
  folder.mkdir()
  a, b = tmp_path / 'a', tmp_path / 'b'
  a.mkdir()
  b.mkdir()
  os.replace(build(a, [(7, 1, [(0, -400), (0, 400)], 0, 1, 30, 30, 10, 11)]), folder / 'card_WI.sqlite')
  os.replace(build(b, [(7, 1, [(0, -400), (0, 100)], 0, 1, 30, 30, 10, 11)]), folder / 'card_IL.sqlite')
  for f, st, spaces in (('card_WI.sqlite', 'WI', '50,14'), ('card_IL.sqlite', 'IL', '14,50')):
    db = sqlite3.connect(str(folder / f))
    db.execute("UPDATE meta SET value = ? WHERE key = 'spaces'", (spaces,))
    db.execute("INSERT INTO meta VALUES ('state', ?)", (st,))
    db.commit()
  m = CM.open_card_map(str(folder))
  m.update(*ll(0, -100), 0., 3.)
  far = max(m.main.ll[i][0] for i in m.main.ways[0]['ids'])
  assert abs(far - ll(0, 400)[0]) < 1e-6  # WI's own whole copy, not IL's cut one (IL's file is read first)
