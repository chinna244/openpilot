"""
The card map: the decoded Mazda nav SD card (built by sunnypilot/mapd/card_db_build.py) as a road graph around the car.

CardGraph is the turn map's TurnMap (turn_map.py) with its road index built from card links instead of OSM tiles: one card
link is one way, so matching and the junction walk are TurnMap's own. Two differences, both replayed on all local drives
(2026-12-10, ~/scratch/navsd HANDOFF sections 17-19):
  - "ambiguous" counts a nearby candidate only when it is not a straight continuation (< STRAIGHT_DEG) of the matched link
    within AMB_HOPS links: card links end at every junction, so TurnMap's shared-node test flagged the next link of the
    same road; a road reached by turning (a ramp to a frontage road) stays ambiguous
  - road classes from the card's road type (CARD_HW); the card has one class for primary, secondary and tertiary
CardMap keeps two graphs: with service roads (speed limits, a service road only when no other road matches) and without
(junctions, stop signs: service roads made false junctions before real turns).
"""
import json
import math
import os
import sqlite3
import struct
import threading
import time
from types import SimpleNamespace

from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.mapd.live_map_data import turn_map as tm

DEFAULT_DIR = "/data/media/0/navsd"
FILE_MARGIN_DEG = .05  # a state file is read when the car is within this of its own box (it carries ~.03 deg of neighbours)
SCHEMA_VERSION = 2
# card road type -> OSM highway class; 5 routes, 1,368 fixes against the logged OSM class: 9 motorway 528/537, (10, ramp)
# motorway 51/51, 2 motorway link 60/67, 14 motorway link 4/5, 1 secondary 394/555 (tertiary 118, primary 34), 15 residential
# 103/103. The ramp flag adds 'Link' except on motorway types.
CARD_HW = {9: 'motorway', 10: 'motorway', 2: 'motorwayLink', 14: 'motorwayLink', 13: 'trunk', 1: 'secondary', 15: 'residential',
           3: 'service'}
STRAIGHT_DEG = 30.
AMB_HOPS = 2
STOP_AHEAD_M = 150.  # a card stop sign on the matched link or its straight continuation within this distance
STOP_NODE_M = 20.    # a continuation link's stop sign must sit at its far end
GPS_MAX_HACC = 15.   # m, as pre_turn.py's: a fix less accurate than this gives no card answer
CARD_MAX_AGE_S = 1.6  # s, a card value older than this is not used (pre_turn.py's GPS_MAX_AGE)
LIMIT_MIN_SPEED = 2.  # m/s, below this the last card speed limit is held (the replay gave mapd's there)
LIMIT_MIN_MPH = 9.  # a card limit under this (parking lots are 5 mph) publishes no limit: the resolver's CAR_LIMIT_MIN drops the
                    # car's own sign there, which shows the same 5 from the same nav data, so car first fell through to the card's 5
RETRY_S = 5.  # s without card answers after a read error


def card_hw(road_type: int, ramp: int) -> str:
  hw = CARD_HW.get(road_type, 'unclassified')
  if ramp and road_type not in (9, 10) and not hw.endswith('Link'):
    hw += 'Link'
  return hw


class CardGraph(tm.TurnMap):
  def __init__(self, dbs: list, service: bool):
    super().__init__('')
    self.dbs = dbs  # [(connection, (min_lat, max_lat, min_lon, max_lon) or None, own spaces)]
    self.service = service
    self.col = 'geom' if service else 'geom_main'
    self.info: list[tuple[tuple[int, int], int, int, int]] = []  # per way: ((space, link_id), speed along, against, service)
    self.bearing = 0.
    self.stop_node: tuple[float, float] | None = None  # stop_ahead's node

  def _clear(self):
    super()._clear()
    self.info = []

  def _rebuild(self, lat: float, lon: float, now: float) -> bool:
    dlat = tm.BOX_M / tm.EARTH_R * 180. / math.pi
    dlon = dlat / max(math.cos(math.radians(lat)), .1)
    # each graph has its own tile-border snapping (card_db_build.py): geom with service roads, geom_main without.
    # State files overlap at their borders: a link is added once, by (space, link_id)
    box = (lat - dlat, lat + dlat, lon - dlon, lon + dlon)
    rows = []
    for db, fb, own in self.dbs:
      if fb is not None and (fb[1] < box[0] or fb[0] > box[1] or fb[3] < box[2] or fb[2] > box[3]):
        continue
      rows += [(r[0] not in own, *r) for r in db.execute(
        f'SELECT l.space, l.link_id, l.road_type, l.ramp, l.oneway, l.lanes, l.speed_fwd, l.speed_bwd, l.service, l.{self.col} ' +
        'FROM links_rtree r JOIN links l ON l.id = r.id WHERE r.max_lat >= ? AND r.min_lat <= ? AND r.max_lon >= ? AND r.min_lon <= ?'
        + ('' if self.service else ' AND l.service = 0'), box)]
    # a border link is in both states' files: its own state's copy first (snapped against its own neighbours there)
    rows.sort(key=lambda r: r[0])
    self._clear()
    seen = set()
    for _, sp, lid, rt, rp, ow, ln, vf, vb, sv, g in rows:
      if (sp, lid) in seen:
        continue
      seen.add((sp, lid))
      pts = list(struct.iter_unpack('<ii', g))
      w = SimpleNamespace(id=lid, oneWay=bool(ow), highwayClass=card_hw(rt, rp), lanes=int(ln),
                          nodes=[SimpleNamespace(latitude=a / 1e7, longitude=b / 1e7) for a, b in pts])
      n0 = len(self.ways)
      self._add_way(w)
      if len(self.ways) > n0:
        self.info.append(((sp, lid), vf, vb, sv))
    self._center = (lat, lon)
    return True

  def _straight_ways(self, wi: int) -> set[int]:
    seen, front = {wi}, {wi}
    for _ in range(AMB_HOPS):
      nxt = set()
      for w in front:
        ids = self.ways[w]['ids']
        for end, inner in ((ids[0], ids[1]), (ids[-1], ids[-2])):
          h_in = tm._brg(self.ll[inner], self.ll[end])
          for wj, q in self.node_ways[end]:
            if wj in seen:
              continue
            idj = self.ways[wj]['ids']
            nb = idj[q + 1] if q + 1 < len(idj) else idj[q - 1]
            if abs(tm._wrap(tm._brg(self.ll[end], self.ll[nb]) - h_in)) < STRAIGHT_DEG:
              nxt.add(wj)
      seen |= nxt
      front = nxt
    return seen

  def _match(self, lat: float, lon: float, b: float):
    best, amb = super()._match(lat, lon, b)
    if best is None or not amb:
      return best, amb
    near = self._straight_ways(best[1])
    for wi, p in self._near_segs(lat, lon):
      r = self._seg_proj(lat, lon, wi, p)
      if r is None or r[0] > tm.MATCH_MAX_M or wi in near:
        continue
      af = abs(tm._wrap(r[2] - b))
      ab = abs(tm._wrap(r[2] + 180. - b))
      if af <= tm.MATCH_MAX_DEG or (ab <= tm.MATCH_MAX_DEG and not self.ways[wi]['oneway']):
        return best, True
    return best, False

  def match(self, lat: float, lon: float, bearing: float, now: float = 0.):
    self.bearing = bearing
    return super().match(lat, lon, bearing, now)

  def speed_limit(self) -> float:
    """mph of the matched link in the travel direction, 0 = none"""
    if self.m is None:
      return 0.
    _, vf, vb, _ = self.info[self.m[1]]
    return float(vf if self.m[4] == 1 else vb)

  def _walk_end(self, wi: int, q: int, dr: int, a, dist: float):
    ids = self.ways[wi]['ids']
    while 0 <= q + dr < len(ids):
      b = self.ll[ids[q + dr]]
      dist += math.hypot(*tm._xy(b[0], b[1], a[0], a[1]))
      a = b
      q += dr
    return q, a, dist

  def stop_ahead(self, stops: dict[tuple[int, int], list[tuple[float, float]]]) -> float | None:
    """distance (m) to the nearest card stop-sign node on the matched link (node ahead) or on its straight continuation
    within STOP_AHEAD_M; stops: (space, link_id) -> [(lat, lon)]. The node found is left in stop_node ((lat, lon) or None): the
    sign's identity for the card stop slowdown"""
    self.stop_node = None
    if self.m is None:
      return None
    lat, lon = self.pos
    _, wi, p, _, dr = self.m
    best = None
    for node in stops.get(self.info[wi][0], []):
      dx, dy = tm._xy(node[0], node[1], lat, lon)
      d = math.hypot(dx, dy)
      if abs(tm._wrap(math.degrees(math.atan2(dx, dy)) - self.bearing)) <= 90. and d <= STOP_AHEAD_M and (best is None or d < best):
        best, self.stop_node = d, node  # the node ahead on the course, not this link's other end
    if best is not None:
      return best
    q = p + 1 if dr == 1 else p
    a = self.ll[self.ways[wi]['ids'][q]]
    q, a, dist = self._walk_end(wi, q, dr, a, math.hypot(*tm._xy(a[0], a[1], lat, lon)))
    seen = {wi}
    while dist < STOP_AHEAD_M:
      ids = self.ways[wi]['ids']
      n = ids[q]
      pb = self._pt_along(wi, q, -dr)
      if pb == self.ll[n]:
        return None
      b_in = tm._brg(pb, self.ll[n])
      opts = []
      for wj, qq in self.node_ways[n]:
        if wj in seen:
          continue
        for d2 in (1, -1):
          if not 0 <= qq + d2 < len(self.ways[wj]['ids']) or (d2 == -1 and self.ways[wj]['oneway']):
            continue
          opts.append((abs(tm._wrap(tm._brg(self.ll[n], self._pt_along(wj, qq, d2)) - b_in)), wj, qq, d2))
      if not opts:
        return None
      ang, wi, q, dr = min(opts)
      if ang >= STRAIGHT_DEG:
        return None
      seen.add(wi)
      q, a, dist = self._walk_end(wi, q, dr, self.ll[self.ways[wi]['ids'][q]], dist)
      for node in stops.get(self.info[wi][0], []):
        if math.hypot(*tm._xy(node[0], node[1], a[0], a[1])) <= STOP_NODE_M and dist <= STOP_AHEAD_M:
          self.stop_node = node
          return dist
    return None


class CardMap:
  """the card's answers for one GPS fix: current speed limit (main road first) and the stop sign ahead"""

  def __init__(self, paths):
    """paths: one card map file or a list (state files; those failing to open or of another schema are skipped, the first
    error raised when none opens)"""
    self.dbs = []
    err = None
    for path in [paths] if isinstance(paths, str) else paths:
      db = sqlite3.connect(f'file:{path}?mode=ro', uri=True, check_same_thread=False)
      try:
        v = db.execute("SELECT value FROM meta WHERE key = 'schema_version'").fetchone()
        if v is None or int(v[0]) != SCHEMA_VERSION:
          raise ValueError(f'card map schema {v} != {SCHEMA_VERSION}: {path}')
        meta = dict(db.execute("SELECT key, value FROM meta").fetchall())
        sps = [int(x) for x in str(meta.get('spaces', '')).split(',') if x]
        own = set(sps[:1] if 'state' in meta else sps)  # a state file's own region (the rest is its border margin)
        b = (meta['bbox'],) if 'bbox' in meta else None
        # a state file carries ~3 km of its neighbours: its own box, widened, decides whether it is read
        fb = None if b is None else [float(x) for x in json.loads(b[0])]
        if fb is not None:
          fb = (fb[0] - FILE_MARGIN_DEG, fb[1] + FILE_MARGIN_DEG, fb[2] - 2 * FILE_MARGIN_DEG, fb[3] + 2 * FILE_MARGIN_DEG)
        self.dbs.append((db, fb, own))
      except Exception as e:
        db.close()
        err = err or e
    if not self.dbs:
      raise err if err is not None else ValueError('no card map file')
    self.db = self.dbs[0][0]
    self.main = CardGraph(self.dbs, service=False)
    self.all = CardGraph(self.dbs, service=True)
    self._stops: dict[tuple[int, int], list[tuple[float, float]]] = {}
    self._stops_center = None
    self.error_logged = False
    self._retry_at = 0.
    self.main_road: dict | None = None  # the main graph's road for the last update (turn map message)

  def _stops_near(self, lat: float, lon: float) -> dict[tuple[int, int], list[tuple[float, float]]]:
    if self._stops_center is None or math.hypot(*tm._xy(lat, lon, *self._stops_center)) > tm.REBUILD_M:
      d = tm.BOX_M / tm.EARTH_R * 180. / math.pi
      dl = d / max(math.cos(math.radians(lat)), .1)
      self._stops = {}
      seen = set()
      for db, fb, _own in self.dbs:
        if fb is not None and (fb[1] < lat - d or fb[0] > lat + d or fb[3] < lon - dl or fb[2] > lon + dl):
          continue
        for sp, lid, la, lo in db.execute('SELECT space, link_id, lat, lon FROM stop_signs WHERE lat BETWEEN ? AND ? ' +
                                          'AND lon BETWEEN ? AND ?', (lat - d, lat + d, lon - dl, lon + dl)):
          if (sp, lid, la, lo) not in seen:
            seen.add((sp, lid, la, lo))
            self._stops.setdefault((sp, lid), []).append((la, lo))
      self._stops_center = (lat, lon)
    return self._stops

  def update(self, lat: float, lon: float, bearing: float, hacc: float) -> dict:
    """{'speed_limit': mph or 0, 'stop_m': m or None, 'matched': bool, 'service': bool} for one GPS fix; nothing without a
    confident fix or on any read error (then nothing for RETRY_S). matched: the main graph (no service roads) matched; otherwise speed_limit may come
    from a service road (service True).
    The caller holds the bearing below 2.5 m/s (as TurnMapPublisher.bearing) and decides which speeds to ask at (the
    speed-limit replay asked from 2 m/s)."""
    out = {'speed_limit': 0., 'stop_m': None, 'matched': False, 'service': False}
    self.main_road = None
    if not 0. < hacc <= GPS_MAX_HACC or time.monotonic() < self._retry_at:
      return out
    try:
      return self._update(lat, lon, bearing, out)
    except Exception:
      self._retry_at = time.monotonic() + RETRY_S  # a failing read (and its 2 km rebuild) is not repeated on every fix
      if not self.error_logged:
        self.error_logged = True
        cloudlog.exception("card_map: update failed")
      self.main_road = None
      return {'speed_limit': 0., 'stop_m': None, 'matched': False, 'service': False}

  def _update(self, lat: float, lon: float, bearing: float, out: dict) -> dict:
    road, amb = self.main.match(lat, lon, bearing)
    self.main_road = road if road is not None and not amb else None
    if self.main_road is not None:
      out['matched'] = True
      out['speed_limit'] = self.main.speed_limit()
      out['stop_m'] = self.main.stop_ahead(self._stops_near(lat, lon))
      return out
    road, amb = self.all.match(lat, lon, bearing)
    if road is not None and not amb:
      out['speed_limit'] = self.all.speed_limit()
      out['service'] = True
    return out


class SharedLimit:
  """the card's speed limit from the turn map thread (per GPS fix) to the liveMapDataSP publisher (mapd_manager's 1 Hz loop)"""

  def __init__(self):
    self._lock = threading.Lock()
    self._v: tuple[float, float, bool] | None = None  # (monotonic s, mph, from a service road)

  def put(self, t: float, mph: float, service: bool) -> None:
    with self._lock:
      self._v = (t, mph, service)

  def hold(self, t: float) -> None:
    """keep the last value as current (stopped or crawling: the GPS course and position are noise there)"""
    with self._lock:
      if self._v is not None and 0. <= t - self._v[0] <= CARD_MAX_AGE_S:  # an expired value is never revived
        self._v = (t, self._v[1], self._v[2])

  def get(self, now: float) -> tuple[float, bool] | None:
    """(mph, from a service road) when at most CARD_MAX_AGE_S old, else None"""
    with self._lock:
      v = self._v
    if v is None or not 0. <= now - v[0] <= CARD_MAX_AGE_S:
      return None
    return v[1], v[2]


SHARED_LIMIT = SharedLimit()


def card_files(folder: str = DEFAULT_DIR) -> list[str]:
  """the card map files in the folder (state files card_<ST>.sqlite and the first WI+IL file), not downloads in progress"""
  try:
    return sorted(os.path.join(folder, f) for f in os.listdir(folder) if f.startswith('card_') and f.endswith('.sqlite'))
  except OSError:
    return []


def folder_signature(folder: str = DEFAULT_DIR) -> tuple:
  """changes when a file is added, replaced or removed (the turn map thread reopens the map then)"""
  out = []
  for p in card_files(folder):
    try:
      st = os.stat(p)
      out.append((p, st.st_size, st.st_mtime_ns))
    except OSError:
      pass
  return tuple(out)


def open_card_map(folder: str = DEFAULT_DIR) -> CardMap | None:
  """the card map over every file in the folder, or None when there is none that opens (features then run as without it)"""
  files = card_files(folder)
  if not files:
    return None
  try:
    return CardMap(files)
  except Exception:
    cloudlog.exception("card_map: cannot open %s", folder)
    return None
