#!/usr/bin/env python3
"""Build the on-device card map database from the decoded Mazda nav SD card (PC tool; the card data is licensed for personal
use: never commit or share the input or the output).

  python card_db_build.py <us_roads.sqlite> <out.sqlite> <space> [<space> ...]   (Wisconsin 50, Illinois 14)

Output schema (read by sunnypilot/mapd/live_map_data/card_map.py):
  meta(key, value)                      schema version, source, spaces
  links(id, link_id, road_type, ramp, oneway, lanes, speed_fwd, speed_bwd, service, geom)
      geom: int32 (lat, lon) * 1e7 pairs in travel order for one-way links (oneway = 1: only along geom; 0: both ways)
      speed_fwd / speed_bwd: mph along / against geom (0 = none)
      geom_main: the same link snapped within the graph without service roads (NULL for service roads)
  links_rtree(id, min_lat, max_lat, min_lon, max_lon)
  stop_signs(space, link_id, lat, lon)    card traffic_sign code 1 at the intersection node; link = the approach link
  signals(space, link_id, lat, lon)

At build time:
  - a link whose node lies in another tile is stored by the card with a negative node ref and its geometry stops at the last
    shape point (about 2% of links): every end sharing one (space, tile, ref) gets the link end in another tile nearest to all of
    them, within SNAP_M, so the junction is connected
  - one-way links against their geometry are turned around, and their two speeds swapped with them
"""
import math
import sqlite3
import struct
import sys

SCHEMA_VERSION = 2
SNAP_M = 45.
SERVICE_ROAD_TYPE = 3


def _pts(g: bytes) -> list[tuple[int, int]]:
  return list(struct.iter_unpack('<ii', g))


def _geom(pts) -> bytes:
  return b''.join(struct.pack('<ii', a, b) for a, b in pts)


def _box(pts):
  la = [p[0] / 1e7 for p in pts]
  lo = [p[1] / 1e7 for p in pts]
  return min(la), max(la), min(lo), max(lo)


def create(out: sqlite3.Connection) -> None:
  out.executescript('''
    CREATE TABLE meta(key TEXT PRIMARY KEY, value TEXT);
    CREATE TABLE links(id INTEGER PRIMARY KEY, link_id INTEGER, road_type INTEGER, ramp INTEGER, oneway INTEGER, lanes INTEGER,
                       speed_fwd INTEGER, speed_bwd INTEGER, service INTEGER, geom BLOB, geom_main BLOB,
                       space INTEGER, tile INTEGER, start_ref INTEGER, end_ref INTEGER);
    CREATE VIRTUAL TABLE links_rtree USING rtree(id, min_lat, max_lat, min_lon, max_lon);
    CREATE TABLE stop_signs(space INTEGER, link_id INTEGER, lat REAL, lon REAL);
    CREATE TABLE signals(space INTEGER, link_id INTEGER, lat REAL, lon REAL);
  ''')


def copy_space(src: sqlite3.Connection, out: sqlite3.Connection, space: int) -> int:
  """links of one region, one-way-against turned around; returns the count"""
  n = 0
  rows = src.execute('SELECT l.link_id, l.geom, l.tile, l.start_node, l.end_node, a.oneway, a.road_type, a.ramp, a.lanes, ' +
                     'a.lanes_fwd, a.lanes_bwd, a.speed_fwd, a.speed_bwd FROM links l JOIN attrs a ON a.space = l.space AND ' +
                     'a.attr = l.attr WHERE l.space = ?', (space,))
  batch = []
  for lid, g, tile, sn, en, ow, rt, rp, ln, lf, lb, vf, vb in rows:
    pts = _pts(g)
    if len(pts) < 2:
      continue
    s_ref = sn if sn is not None and sn < 0 else None
    e_ref = en if en is not None and en < 0 else None
    if ow == 2:
      pts, vf, vb, s_ref, e_ref = pts[::-1], vb, vf, e_ref, s_ref
    lanes = int(ln or (lf or 0) + (lb or 0))
    batch.append((lid, rt, rp, 1 if ow in (1, 2) else 0, lanes, vf or 0, vb or 0, int(rt == SERVICE_ROAD_TYPE), pts, space, tile,
                  s_ref, e_ref))
    if len(batch) >= 50000:
      n += _insert(out, batch)
      batch = []
  n += _insert(out, batch)
  for kind, table in (('stop', 'stop_signs'), ('signal', 'signals')):
    cond = 'is_stop_sign = 1' if kind == 'stop' else "kind = 'traffic_signals'"
    out.executemany(f'INSERT INTO {table} VALUES (?, ?, ?, ?)',
                    src.execute(f'SELECT space, link_id, lat, lon FROM relations WHERE space = ? AND {cond}', (space,)))
  return n


def _insert(out, batch) -> int:
  for lid, rt, rp, ow, ln, vf, vb, sv, pts, sp, tl, s_ref, e_ref in batch:
    g = _geom(pts)
    cur = out.execute('INSERT INTO links(link_id, road_type, ramp, oneway, lanes, speed_fwd, speed_bwd, service, geom, geom_main, ' +
                      'space, tile, start_ref, end_ref) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)',
                      (lid, rt, rp, ow, ln, vf, vb, sv, g, None if sv else g, sp, tl, s_ref, e_ref))
    out.execute('INSERT INTO links_rtree VALUES (?, ?, ?, ?, ?)', (cur.lastrowid, *_box(pts)))
  return len(batch)


def snap_cross_tile(out: sqlite3.Connection, main: bool) -> tuple[int, int]:
  """snap the unresolved ends of one graph: main = without service roads (column geom_main; service ends are neither
  snapped nor targets, as in the replayed main graph), else all roads (column geom). -> (groups snapped, groups left)"""
  col, only = ('geom_main', ' AND service = 0') if main else ('geom', '')
  groups: dict[tuple[int, int, int], list[tuple[int, int]]] = {}
  for rid, sp, tl, s_ref, e_ref in out.execute('SELECT id, space, tile, start_ref, end_ref FROM links ' +
                                                f'WHERE (start_ref IS NOT NULL OR end_ref IS NOT NULL){only}'):
    if s_ref is not None:
      groups.setdefault((sp, tl, s_ref), []).append((rid, 0))
    if e_ref is not None:
      groups.setdefault((sp, tl, e_ref), []).append((rid, -1))
  done = left = 0
  for (sp, tl, _ref), mem in groups.items():
    geoms = {rid: _pts(out.execute(f'SELECT {col} FROM links WHERE id = ?', (rid,)).fetchone()[0]) for rid, _ in mem}
    ends = [geoms[rid][k] for rid, k in mem]
    la = ends[0][0] / 1e7
    kx = 111320. * math.cos(math.radians(la)) / 1e7
    ky = 111320. / 1e7
    d_deg = SNAP_M / 111320.
    lo_d = d_deg / max(math.cos(math.radians(la)), .1)
    cla, clo = ends[0][0] / 1e7, ends[0][1] / 1e7
    best = None
    for g, sp2, tl2, s_ref, e_ref in out.execute(
        f'SELECT l.{col}, l.space, l.tile, l.start_ref, l.end_ref FROM links_rtree r JOIN links l ON l.id = r.id ' +
        f'WHERE r.max_lat >= ? AND r.min_lat <= ? AND r.max_lon >= ? AND r.min_lon <= ?{only.replace("service", "l.service")}',
        (cla - d_deg, cla + d_deg, clo - lo_d, clo + lo_d)):
      if (sp2, tl2) == (sp, tl):
        continue
      p = _pts(g)
      for q, ref in ((p[0], s_ref), (p[-1], e_ref)):
        if ref is not None:
          continue  # an end that is itself unresolved is not a node position
        dm = max(math.hypot((q[0] - e[0]) * ky, (q[1] - e[1]) * kx) for e in ends)
        if dm <= SNAP_M and (best is None or dm < best[0]):
          best = (dm, q)
    if best is None:
      left += 1
      continue
    done += 1
    for rid, k in mem:
      p = geoms[rid]
      if p[k] == best[1]:
        continue
      p = [best[1]] + p if k == 0 else p + [best[1]]
      geoms[rid] = p
      out.execute(f'UPDATE links SET {col} = ? WHERE id = ?', (_geom(p), rid))
  return done, left


def update_boxes(out: sqlite3.Connection) -> None:
  """R-tree box = both geometries (a snapped end can reach past the stored box)"""
  for rid, g, gm in out.execute('SELECT id, geom, geom_main FROM links WHERE start_ref IS NOT NULL OR end_ref IS NOT NULL').fetchall():
    pts = _pts(g) + (_pts(gm) if gm is not None else [])
    out.execute('UPDATE links_rtree SET min_lat = ?, max_lat = ?, min_lon = ?, max_lon = ? WHERE id = ?', (*_box(pts), rid))


def main(argv: list[str]) -> None:
  src_path, out_path, spaces = argv[0], argv[1], [int(s) for s in argv[2:]]
  src = sqlite3.connect(f'file:{src_path}?mode=ro', uri=True)
  out = sqlite3.connect(out_path)
  out.execute('PRAGMA journal_mode = OFF')
  out.execute('PRAGMA synchronous = OFF')
  create(out)
  for sp in spaces:
    print('space', sp, 'links', copy_space(src, out, sp), flush=True)
  out.commit()
  print('snap main (groups snapped, left)', snap_cross_tile(out, True), flush=True)
  print('snap all (groups snapped, left)', snap_cross_tile(out, False), flush=True)
  update_boxes(out)
  out.execute('CREATE INDEX stop_signs_lat ON stop_signs(lat)')
  out.execute('CREATE INDEX signals_lat ON signals(lat)')
  out.executemany('INSERT INTO meta VALUES (?, ?)', [('schema_version', str(SCHEMA_VERSION)), ('spaces', ','.join(map(str, spaces))),
                                                      ('source', 'HERE NA 26Q1 (Mazda nav SD), personal use only')])
  out.commit()
  out.execute('VACUUM')
  out.close()


if __name__ == '__main__':
  main(sys.argv[1:])
