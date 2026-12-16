"""
The pre-turn map: per raw GPS fix, the road the car is on in the offline OSM tiles and the junctions ahead along it, published
as customReserved12 for the planner's pre-turn slowdown (sunnypilot/selfdrive/controls/lib/pre_turn.py).

Port of the 2026-11-30 study's osm3.py (~/scratch/preturn3b), replayed over 22.65 engaged h. The study indexed whole tiles; here
only the ways whose box meets BOX_M around the car are indexed (every tile that box touches, so junctions across a tile edge are
found), rebuilt once the car is REBUILD_M from the box centre, so time and memory stay bounded. A walk ahead reaches at most
REBUILD_M + HORIZON_M + BRANCH_PT_M from the centre, inside BOX_M.

Runs as a 10 Hz thread in mapd_manager (the raw GPS service is 10 Hz; mapd's own loop is 1 Hz). Any error publishes an unmatched
fix, which the planner treats as no map.
"""
import math
import os
import threading
import time
from collections import OrderedDict

import capnp

import openpilot.cereal.messaging as messaging
from openpilot.common.gps import get_gps_location_service
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.mapd.live_map_data.ramp_end import tile_path

SERVICE = "customReserved12"
EARTH_R = 6371000.
CELL = 0.0005             # deg, spatial grid cell for segment lookup
MATCH_MAX_M = 15.         # fix to road centre line
MATCH_MAX_DEG = 30.       # fix bearing to road direction
HORIZON_M = 300.          # junctions ahead along the road
BRANCH_PT_M = 20.         # a branch's direction is taken this far along it
WALK_STEPS = 200
BOX_M = 1000.             # index the ways meeting this half-size box around the centre
REBUILD_M = 500.          # re-centre the box once the car is this far from its centre
TILE_SIZE = .25           # deg (mapd AREA_BOX_DEGREES)
TILE_CACHE = 4            # parsed tiles kept
TILE_RETRY_S = 30.        # a missing tile is looked for again after this long (mapd may download it)
SLOW_BEARING_V = 2.5      # m/s: below this the fix bearing is noise; the last one from above is held
CARD_CHECK_FRAMES = 600   # 30 s at 20 Hz: the card map folder is checked for new or removed state files

capnp.remove_import_hook()
_offline = capnp.load(os.path.join(os.path.dirname(__file__), "offline.capnp"))


def _xy(lat: float, lon: float, lat0: float, lon0: float) -> tuple[float, float]:
  """metres east/north of (lat0, lon0)"""
  return (lon - lon0) * math.cos(math.radians(lat0)) * EARTH_R * math.pi / 180., (lat - lat0) * EARTH_R * math.pi / 180.


def _brg(a, b) -> float:
  x, y = _xy(b[0], b[1], a[0], a[1])
  return math.degrees(math.atan2(x, y)) % 360.


def _wrap(a: float) -> float:
  return (a + 180.) % 360. - 180.


class TurnMap:
  """match(lat, lon, bearing) -> (road dict | None, ambiguous); ahead() -> junctions from the last match (pre_turn.py's map
  interface)."""

  def __init__(self, root: str):
    self.root = root
    self._tiles: OrderedDict[str, object] = OrderedDict()  # path -> list of ways
    self._missing: dict[str, float] = {}  # path -> monotonic time it was found missing
    self._center = None
    self._clear()
    self.m = None
    self.pos = None

  def _clear(self):
    self.node_id: dict[tuple[int, int], int] = {}
    self.ll: list[tuple[float, float]] = []
    self.node_ways: list[list[tuple[int, int]]] = []
    self.ways: list[dict] = []
    self.way_ids: set[int] = set()
    self.grid: dict[tuple[int, int], list[tuple[int, int]]] = {}
    self._ahead_cache: dict = {}

  # ---------- tiles and the box index
  def _tile(self, path: str, now: float):
    if path in self._tiles:
      self._tiles.move_to_end(path)
      return self._tiles[path]
    if path in self._missing and now - self._missing[path] < TILE_RETRY_S:
      return None
    try:
      with open(path, "rb") as f:
        ways = _offline.Offline.from_bytes_packed(f.read(), traversal_limit_in_words=2 ** 62).ways
    except Exception:
      self._missing[path] = now
      return None
    self._missing.pop(path, None)
    self._tiles[path] = ways
    while len(self._tiles) > TILE_CACHE:
      self._tiles.popitem(last=False)
    return ways

  def _rebuild(self, lat: float, lon: float, now: float) -> bool:
    dlat = BOX_M / EARTH_R * 180. / math.pi
    dlon = dlat / max(math.cos(math.radians(lat)), .1)
    lo_lat, hi_lat, lo_lon, hi_lon = lat - dlat, lat + dlat, lon - dlon, lon + dlon
    paths = []
    la = math.floor(lo_lat / TILE_SIZE) * TILE_SIZE
    while la < hi_lat:
      lo = math.floor(lo_lon / TILE_SIZE) * TILE_SIZE
      while lo < hi_lon:
        paths.append(tile_path(self.root, la + TILE_SIZE / 2, lo + TILE_SIZE / 2))
        lo += TILE_SIZE
      la += TILE_SIZE
    own = tile_path(self.root, lat, lon)
    tiles = {p: self._tile(p, now) for p in paths}
    if tiles.get(own) is None:
      return False  # no tile under the car: no map (the study's load() gave none)
    self._clear()
    for ways in tiles.values():
      if ways is None:
        continue
      for w in ways:
        if w.maxLat < lo_lat or w.minLat > hi_lat or w.maxLon < lo_lon or w.minLon > hi_lon or w.id in self.way_ids:
          continue
        self._add_way(w)
    self._center = (lat, lon)
    return True

  def _add_way(self, w) -> None:
    self.way_ids.add(w.id)
    ids = []
    for n in w.nodes:
      k = (round(n.latitude * 1e7), round(n.longitude * 1e7))
      i = self.node_id.get(k)
      if i is None:
        i = len(self.ll)
        self.node_id[k] = i
        self.ll.append((n.latitude, n.longitude))
        self.node_ways.append([])
      if ids and ids[-1] == i:
        continue
      ids.append(i)
    if len(ids) < 2:
      return
    wi = len(self.ways)
    self.ways.append({"ids": ids, "oneway": bool(w.oneWay), "hw": str(w.highwayClass), "lanes": int(w.lanes)})
    for p, i in enumerate(ids):
      self.node_ways[i].append((wi, p))
    for p in range(len(ids) - 1):
      a, b = self.ll[ids[p]], self.ll[ids[p + 1]]
      n = max(1, int(math.hypot(*_xy(b[0], b[1], a[0], a[1])) / 20.))
      cells = set()
      for s in range(n + 1):
        la = a[0] + (b[0] - a[0]) * s / n
        lo = a[1] + (b[1] - a[1]) * s / n
        cells.add((int(math.floor(la / CELL)), int(math.floor(lo / CELL))))
      for c in cells:
        self.grid.setdefault(c, []).append((wi, p))

  def _ensure(self, lat: float, lon: float, now: float) -> bool:
    if self._center is not None and math.hypot(*_xy(lat, lon, *self._center)) < REBUILD_M:
      return True
    return self._rebuild(lat, lon, now)

  # ---------- matching
  def _near_segs(self, lat: float, lon: float):
    cy, cx = int(math.floor(lat / CELL)), int(math.floor(lon / CELL))
    seen = set()
    for dy in (-1, 0, 1):
      for dx in (-1, 0, 1):
        for s in self.grid.get((cy + dy, cx + dx), ()):
          if s not in seen:
            seen.add(s)
            yield s

  def _seg_proj(self, lat: float, lon: float, wi: int, p: int):
    ids = self.ways[wi]['ids']
    a, b = self.ll[ids[p]], self.ll[ids[p + 1]]
    ax, ay = _xy(a[0], a[1], lat, lon)
    bx, by = _xy(b[0], b[1], lat, lon)
    vx, vy = bx - ax, by - ay
    l2 = vx * vx + vy * vy
    if l2 < 1e-6:
      return None
    u = min(1., max(0., -(ax * vx + ay * vy) / l2))
    return math.hypot(ax + u * vx, ay + u * vy), u, math.degrees(math.atan2(vx, vy)) % 360.

  def _match(self, lat: float, lon: float, b: float):
    """(best, ambiguous); best = (d, wi, p, u, dr), dr = +1 along node order"""
    cands = []
    for wi, p in self._near_segs(lat, lon):
      r = self._seg_proj(lat, lon, wi, p)
      if r is None or r[0] > MATCH_MAX_M:
        continue
      d, u, sb = r
      af = abs(_wrap(sb - b))
      ab = abs(_wrap(sb + 180. - b))
      if af <= MATCH_MAX_DEG:
        cands.append((d + .2 * af, d, wi, p, u, 1))
      if ab <= MATCH_MAX_DEG and not self.ways[wi]['oneway']:
        cands.append((d + .2 * ab, d, wi, p, u, -1))
    if not cands:
      return None, False
    cands.sort()
    best = cands[0]
    bset = set(self.ways[best[2]]['ids'])
    amb = any(c[2] != best[2] and not (bset & set(self.ways[c[2]]['ids'])) for c in cands[1:])
    return best[1:], amb

  def _pt_along(self, wi: int, p: int, dr: int, dist: float = BRANCH_PT_M):
    """point ~dist m from node index p along way wi in direction dr (this way only)"""
    ids = self.ways[wi]['ids']
    a = self.ll[ids[p]]
    acc, q = 0., p
    while 0 <= q + dr < len(ids):
      nb = self.ll[ids[q + dr]]
      s = math.hypot(*_xy(nb[0], nb[1], a[0], a[1]))
      if acc + s >= dist:
        return nb
      acc += s
      a = nb
      q += dr
    return a

  def _ahead(self, best, lat: float, lon: float):
    """walk along the matched road: [(dist, node, branches)]. branches: dict(angle, hw, enter, lanes, oneway);
    enter=False is a one-way pointing toward the junction."""
    _, wi, p, _, dr = best
    ids = self.ways[wi]['ids']
    nxt = p + 1 if dr == 1 else p
    n = ids[nxt]
    b = self.ll[n]
    dist = math.hypot(*_xy(b[0], b[1], lat, lon))
    prev = (lat, lon)
    out, visited, steps = [], set(), 0
    while dist <= HORIZON_M and steps < WALK_STEPS:
      steps += 1
      if n in visited:
        break
      visited.add(n)
      pb = self._pt_along(wi, nxt, -dr)
      b_in = _brg(pb, self.ll[n]) if pb != self.ll[n] else _brg(prev, self.ll[n])
      opts, noent = [], []
      for wj, q in self.node_ways[n]:
        for d2 in (1, -1):
          if not 0 <= q + d2 < len(self.ways[wj]['ids']):
            continue
          if wj == wi and d2 == -dr:
            continue
          po = self._pt_along(wj, q, d2)
          rel = _wrap(_brg(self.ll[n], po) - b_in)
          if d2 == -1 and self.ways[wj]['oneway']:
            noent.append((rel, wj, q, d2))
            continue
          opts.append((rel, wj, q, d2))
      if not opts:
        break
      same = [o for o in opts if o[1] == wi and abs(o[0]) < 60.]
      cont = same[0] if same else min(opts, key=lambda o: abs(o[0]))

      def branch(o, enter):
        w = self.ways[o[1]]
        return {"angle": o[0], "hw": w['hw'], "enter": enter, "lanes": w['lanes'], "oneway": w['oneway']}
      br = [branch(o, True) for o in opts if o is not cont] + [branch(o, False) for o in noent]
      if abs(cont[0]) >= 45.:
        br.append(branch(cont, True))  # forced corner: the road itself turns here
      if br:
        out.append((dist, n, br))
      if abs(cont[0]) >= 60.:
        break  # the road ends (T)
      _, wi, q, dr = cont
      ids = self.ways[wi]['ids']
      nxt = q + dr
      prev = self.ll[n]
      n2 = ids[nxt]
      dist += math.hypot(*_xy(self.ll[n2][0], self.ll[n2][1], self.ll[n][0], self.ll[n][1]))
      n = n2
    return out

  # ---------- interface
  def match(self, lat: float, lon: float, bearing: float, now: float = 0.):
    self.m, self.pos = None, (lat, lon)
    if not self._ensure(lat, lon, now):
      return None, False
    m, amb = self._match(lat, lon, bearing)
    self.m = m
    if m is None:
      return None, amb
    w = self.ways[m[1]]
    return {"hw": w['hw'], "oneway": w['oneway'], "lanes": w['lanes']}, amb

  def ahead(self) -> list[dict]:
    if self.m is None:
      return []
    k = (self.m[1], self.m[2], self.m[4], round(self.pos[0], 6), round(self.pos[1], 6))
    if k not in self._ahead_cache:
      if len(self._ahead_cache) > 2000:
        self._ahead_cache.clear()
      self._ahead_cache[k] = [{"d": d, "pos": self.ll[n], "branches": br} for d, n, br in self._ahead(self.m, *self.pos)]
    return self._ahead_cache[k]


def fill(out, road: dict | None, amb: bool, js: list[dict]) -> None:
  """a TurnMap match and its junctions ahead into a customReserved12 message"""
  out.ambiguous = bool(amb)
  out.matched = road is not None
  if road is None:
    return
  out.roadClass, out.roadOneWay, out.roadLanes = road['hw'], road['oneway'], road['lanes']
  jl = out.init('junctions', len(js))
  for j, src in zip(jl, js, strict=True):
    j.distance = float(src['d'])
    j.latitude, j.longitude = src['pos']
    bl = j.init('branches', len(src['branches']))
    for b, sb in zip(bl, src['branches'], strict=True):
      b.angle, b.roadClass, b.enter, b.lanes, b.oneWay = float(sb['angle']), sb['hw'], sb['enter'], sb['lanes'], sb['oneway']


class TurnMapPublisher:
  """one message per new raw GPS fix (the study matched each fix)"""

  def __init__(self, root: str, gps_service: str, card=None):
    self.map = TurnMap(root)
    self.card = card  # the card map (card_map.py): its road and junctions when it matches the fix, else OSM's
    self.gps_service = gps_service
    self.sm = messaging.SubMaster([gps_service])
    self.pm = messaging.PubMaster([SERVICE])
    self.held_bearing = None
    self.error_logged = False

  def bearing(self, bearing: float, speed: float) -> float:
    """the fix bearing above SLOW_BEARING_V, else the last one from above it (the study's heading), else the raw one"""
    if speed > SLOW_BEARING_V and 0. <= bearing <= 360.:
      self.held_bearing = bearing
      return bearing
    return self.held_bearing if self.held_bearing is not None else bearing

  def step(self, now: float) -> bool:
    self.sm.update(0)
    if not self.sm.updated[self.gps_service]:
      return False
    g = self.sm[self.gps_service]
    if not g.hasFix or g.latitude == 0.:
      return False
    msg = messaging.new_message(SERVICE)
    out = getattr(msg, SERVICE)
    out.fixMonoTime = self.sm.logMonoTime[self.gps_service]
    out.latitude, out.longitude = g.latitude, g.longitude
    out.bearingDeg, out.speed = float(g.bearingDeg), float(g.speed)
    out.horizontalAccuracy = float(g.horizontalAccuracy) if 0. < g.horizontalAccuracy < 1e5 else 0.
    out.cardStopDistance = -1.
    try:
      b = self.bearing(float(g.bearingDeg), float(g.speed))
      card = None
      if self.card is not None:
        from openpilot.sunnypilot.mapd.live_map_data import card_map  # card_map builds on this module: imported here, not at the top
        card = self.card.update(g.latitude, g.longitude, b, out.horizontalAccuracy)
        # only a confident answer replaces the shared limit; a poor fix leaves the last one to age out (CARD_MAX_AGE_S), so one
        # bad fix (the Jetson fallback's accuracy swings across 15 m each second) does not flip SLA between card and mapd
        if g.speed < card_map.LIMIT_MIN_SPEED:
          card_map.SHARED_LIMIT.hold(time.monotonic())
          card_map.SHARED_AHEAD.hold(time.monotonic())
        else:
          if card['matched'] or card['service']:
            card_map.SHARED_LIMIT.put(time.monotonic(), card['speed_limit'], card['service'])
            # matched: the card's answer (None when it cannot tell: mapd's then); a poor fix leaves the last to age out
            card_map.SHARED_AHEAD.put(time.monotonic(), card['ahead'] if card['matched'] else None, float(g.speed))
        if card['ahead'] is not None:
          out.cardLimitAhead, out.cardLimitAheadDistance = float(card['ahead'][0]), float(card['ahead'][1])
        if card['left'] is not None:
          out.cardLimit = float(card['speed_limit'])
          out.cardLimitLeft, out.cardLimitNext = float(card['left'][0]), float(card['left'][1])
        if card['stop_m'] is not None:
          out.cardStopDistance = float(card['stop_m'])
          node = self.card.main.stop_node
          if node is not None:
            out.cardStopLatitude, out.cardStopLongitude = float(node[0]), float(node[1])
      if card is not None and card['matched']:
        out.cardMatched = True
        fill(out, self.card.main_road, False, self.card.main.ahead())
      else:
        road, amb = self.map.match(g.latitude, g.longitude, b, now)
        fill(out, road, amb, self.map.ahead() if road is not None else [])
    except Exception:
      if not self.error_logged:
        self.error_logged = True
        cloudlog.exception("turn_map: match failed")
      out.matched, out.ambiguous, out.cardMatched, out.cardStopDistance = False, False, False, -1.
      out.cardLimitLeft = -1.
      out.init('junctions', 0)
    self.pm.send(SERVICE, msg)
    return True


def turn_map_thread(root: str) -> None:
  # mapd_manager runs real-time (config_realtime_process); a tile rebuild here must not preempt normal processes
  try:
    os.sched_setscheduler(threading.get_native_id(), os.SCHED_OTHER, os.sched_param(0))
  except (AttributeError, OSError):
    pass
  rk = Ratekeeper(20, print_delay_threshold=None)  # polls faster than the 10 Hz fixes so each is matched soon after it arrives
  pub, logged, sig = None, False, None
  while True:
    # an error must not end the thread for the drive: log the first, keep going (the planner drops a stale map after 1.6 s)
    try:
      if pub is None or rk.frame % CARD_CHECK_FRAMES == 0:
        from openpilot.sunnypilot.mapd.live_map_data import card_map  # card_map builds on this module
        s = card_map.folder_signature()
        if pub is None:
          pub = TurnMapPublisher(root, get_gps_location_service(Params()), card_map.open_card_map())
        elif s != sig:  # a state file downloaded (parked only) or removed: reopen the card map
          pub.card = card_map.open_card_map()
        sig = s
      pub.step(rk.frame / 20.)
    except Exception:
      if not logged:
        logged = True
        cloudlog.exception("turn_map: loop error")
    rk.keep_time()


def start(root: str) -> threading.Thread:
  t = threading.Thread(target=turn_map_thread, args=(root,), name="turn_map", daemon=True)
  t.start()
  return t
