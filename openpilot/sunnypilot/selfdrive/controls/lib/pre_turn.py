"""Pre-turn slowdown: with the blinker held toward a turn the map shows ahead, slow smoothly to the turn speed before it, at any
speed up to V_MAX, and never for a lane change. Only ever lowers the plan.

The 2026-11-30 study's rule v3b + the TOO_CLOSE_S fix (~/scratch/preturn3b/preturn.py), unchanged: replayed over 22.65 engaged h
it capped 39 of 127 turns that needed slowing before entry, picked the right junction on 57%, and braked for no lane change.
Blinker intent: armed after ARM_S of continuous blinker (93% of lane-change blinks are under 2.2 s), or ARM_FAST_S on either
side when there is no lane to change into (lefts since 2026-12-18: on ~35 mph roads they braked from 58-81 m at ~2.0
m/s^2; ~/scratch/turn-consist, 0 new slowdowns over the local blinker-without-turn episodes). Brake law: constant decel to reach the turn speed at the stop line (STOP_LINE_M before the
junction node by the road crossed, 2026-12-01), at most A_MAX; from the stop line to the junction the turn speed is held.

PreTurn(map_iface).update(inputs) -> (accel_cap or None, debug)
  The caller applies final = min(plan aTarget, cap). Output only ever lowers the plan.

inputs (dict, one per frame):
  t, v_ego, a_target, left_blinker, right_blinker, gas, engaged,
  lc_state (0 off,1 pre,2 starting,3 finishing), lc_dir (0 none,1 left,2 right),
  heading (deg, may be None),
  gps: None or dict(lat, lon, bearing, speed, hacc (None ok), t_fix)   age = t - t_fix
  model: None or dict(edge_l, edge_r, std_l, std_r, ll_prob (4), ll_y (4))   y-right frame (left negative)

map interface:
  match(lat, lon, bearing) -> (road dict(hw, oneway, lanes) or None, ambiguous)
  ahead() -> [dict(d, node, pos=(lat,lon), branches=[dict(angle, hw, enter, lanes, oneway)])]  (angle + = right)
On the car the map is matched in mapd_manager per raw GPS fix (sunnypilot/mapd/live_map_data/turn_map.py, customReserved12);
PreTurnPlanner below feeds those matches back through this interface.
"""

import math
from collections import deque

MPH = 0.44704
# A. intent / arming
MERGE_GAP = 1.5  # s, blinker gaps shorter than this are one episode
ARM_S = 2.5  # s continuous blinker -> arm
ARM_FAST_S = 0.5  # s, arm when there is no lane to change into on that side
NO_LANE_EDGE_GAP = 2.5  # m, near lane line -> road edge gap below this = no room for a lane
DEFAULT_HALF_LANE = 1.8  # m, near lane line offset when the model line is weak
EDGE_STD_MAX = 0.8  # model edge usable together with map evidence
EDGE_STD_CONF = 0.5  # model edge confident enough on its own
LINE_PROB_MIN = 0.5
MODEL_WIN = 1.0  # s, median window for model evidence
LC_SOFT_CAP = -1.5  # m/s^2, no harder while an op lane change toward the side runs
LC_AFTER_S = 1.0  # s after the lane change before the full rule
STOP_V = 0.3  # m/s, counts as stopped
PULL_T = 1.0  # s, pull-away limit time constant (never negative)
# B. target
V_TURN = 15 * MPH
V_SLIP = 20 * MPH
# 2026-12-03 (~/scratch/turnspeed): driver's slowest speed in shallow right turns (< 70 deg, n 24) p75 18 / p90 20 mph vs 10 / 13
# in other turns; replayed 15 -> 20 on 2212 episodes: only shallow rights changed, no new brakes outside turns
V_SHALLOW = 20 * MPH  # right turn where every enterable branch is under SHALLOW_ANG
SHALLOW_ANG = 70.0
ANG_MIN, ANG_MAX, SLIP_ANG_MIN = 45.0, 135.0, 15.0
UNCERTAIN_M = 40.0
V_MAX = 45 * MPH
OFF_HW = {'motorway', 'trunk', 'motorwayLink', 'trunkLink'}
GPS_MAX_AGE = 1.6
GPS_MAX_HACC = 15.0
GPS_STILL_M, GPS_STILL_S, GPS_STILL_V = 0.5, 1.0, 2.0
STABLE_S = 0.5
SAME_M = 10.0
# C. disarm
HEAD_OFF = 45.0
PASS_M = -5.0
FORGET_S, FORGET_V, FORGET_FRAC = 60.0, 5.0, 0.5
RETARGET_AFTER_BRAKED = False  # True = literal rule 14 (re-target once even after a slowdown for the passed junction)
# D. braking
A_TURN = 0.8
A_MAX = 1.5
JERK_ON = 1.5  # m/s^3, cap may fall at most this fast
JERK_OFF = 2.5  # m/s^3, release rate
GAS_ENGAGED_ONLY = True  # rule 16 counts gas presses only while engaged (an override); manual driving presses do not drop junctions
D_MIN = 5.0  # m, distance floor in the cap law (numerical guard; no braking once d <= 0)
TOO_CLOSE_S = 1.5  # s, a NEW target must be at least this far ahead (a side street we are already at is not the turn being signalled)
KEEP_NEAR_M = 30.0  # m, keep a target that left the map list while it is this close (pass detection)
# E. stop line (2026-12-01, route 2b t=338: 31 mph 72 m out, aimed at the junction node): the turn speed is reached at the stop
# line, set back from the node by the size of the road crossed (highest class among the junction's cross branches). Closest
# stops at 116 turn junctions in the logs: secondary p25 16.0 m (n 97), tertiary 15.2 m, residential 8.4 m. A slip lane has none.
STOP_LINE_M = {'tertiary': 12.0, 'tertiaryLink': 12.0, 'secondary': 15.0, 'secondaryLink': 15.0, 'primary': 15.0, 'primaryLink': 15.0,
               'trunk': 15.0, 'trunkLink': 15.0, 'motorway': 15.0, 'motorwayLink': 15.0}
STOP_LINE_MIN_M = 8.0  # m, residential / unclassified / untagged cross roads
CROSS_ANG_MIN = 45.0  # deg, a branch this far off the travel direction is part of the road crossed


def wrap(a):
  return (a + 180.0) % 360.0 - 180.0


def dist_m(a, b):
  return math.hypot((a[0] - b[0]) * 111195.0, (a[1] - b[1]) * 111195.0 * math.cos(math.radians(a[0])))


def stop_line_m(branches):
  """m from the junction node back to the stop line, from the largest road crossed there"""
  return max([STOP_LINE_M.get(str(b['hw']), STOP_LINE_MIN_M) for b in branches if abs(b['angle']) >= CROSS_ANG_MIN] or [STOP_LINE_MIN_M])


def median(x):
  s = sorted(x)
  n = len(s)
  return None if n == 0 else (s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2]))


class Episode:
  def __init__(self, side, t):
    self.side = side
    self.start = t
    self.last_on = t
    self.armed_t = None
    self.fast = False
    self.h_arm = None
    self.dead = None  # None | 'turned' | 'forgotten'
    self.excluded = []  # positions of passed / gas-dropped junctions
    self.uncertain = []  # positions of junction pairs found too close together
    self.n_pass = 0
    self.braked_tgt = False
    self.tgt = None  # dict(pos, d, vt, since)
    self.lc_active = False
    self.lc_end = None
    self.lc_seen = False
    self.stopped = False
    self.mov_t = 0.0
    self.tot_t = 0.0
    self.oneway_seen = []


class PreTurn:
  def __init__(self, map_iface):
    self.map = map_iface
    self.ep = None
    self.t_prev = None
    self.out = None
    self.fixes = deque()
    self.last_fix_t = None
    self.good_fix_t = None  # t_fix of the last fix that passed the checks (and was matched)
    self.road = None
    self.amb = False
    self.js = []
    self.trav = 0.0
    self.map_ok = False
    self.mbuf = deque()
    self.gas_prev = False

  # ---------- helpers
  def _side_ok(self, b, sg):
    hw = str(b['hw'])
    link = hw.endswith('Link') and not hw.startswith('motorway')
    a = sg * b['angle']
    return (SLIP_ANG_MIN if link else ANG_MIN) <= a <= ANG_MAX, link

  def _model_ev(self, side, t):
    """True = no room for a lane on that side, False = room, None = unknown; plus confidence flag"""
    rows = [m for tt, m in self.mbuf if t - tt <= MODEL_WIN]
    if not rows:
      return None, False
    gaps, stds, probs = [], [], []
    for m in rows:
      if side == 'L':
        e, s, p, y = m['edge_l'], m['std_l'], m['ll_prob'][1], m['ll_y'][1]
      else:
        e, s, p, y = m['edge_r'], m['std_r'], m['ll_prob'][2], m['ll_y'][2]
      if e is None or s is None:
        continue
      near = abs(y) if (p is not None and p >= LINE_PROB_MIN and y is not None) else DEFAULT_HALF_LANE
      gaps.append(abs(e) - near)
      stds.append(s)
      probs.append(p or 0.0)
    if not gaps:
      return None, False
    g, s, p = median(gaps), median(stds), median(probs)
    if s > EDGE_STD_MAX:
      return None, False
    return g < NO_LANE_EDGE_GAP, (s <= EDGE_STD_CONF and p >= LINE_PROB_MIN)

  def no_lane(self, side, t):
    ep = self.ep
    if ep.lc_seen:
      return False
    r = self.road if self.map_ok else None
    map_ev = None
    two_way = r is not None and not r.get('oneway', False)
    if r is not None and r.get('lanes', 0) > 0:
      map_ev = (r['lanes'] == 1) if r.get('oneway') else (r['lanes'] <= 2)
    if side == 'L' and two_way:
      mod, conf = None, False  # left of you is oncoming traffic: model edge says nothing
    else:
      mod, conf = self._model_ev(side, t)
    if map_ev is True:
      return mod is not False
    if map_ev is False:
      return False
    return mod is True and conf

  def _gps_valid(self, x, t, v):
    g = x.get('gps')
    if not g or g.get('lat') is None:
      return False, 'gps_none'
    if t - g['t_fix'] > GPS_MAX_AGE:
      return False, 'gps_stale'
    if g.get('hacc') is not None and g['hacc'] > GPS_MAX_HACC:
      return False, 'gps_hacc'
    if v > GPS_STILL_V and len(self.fixes) >= 2:
      tl, la, lo = self.fixes[-1]
      old = [f for f in self.fixes if f[0] <= tl - GPS_STILL_S]
      if old and dist_m(old[-1][1:], (la, lo)) < GPS_STILL_M:
        return False, 'gps_still'
    return True, None

  def _release(self, plan, dt):
    if self.out is None:
      return
    self.out = self.out + JERK_OFF * dt
    if self.out >= plan:
      self.out = None

  # ---------- main
  def update(self, x):
    t = x['t']
    v = x['v_ego']
    plan = x['a_target']
    dt = 0.1 if self.t_prev is None else min(max(t - self.t_prev, 0.0), 0.2)
    self.t_prev = t
    ev = []
    dbg = {'state': 'idle', 'reason': None, 'events': ev, 'tgt_d': None, 'raw': None, 'vt': None, 'fast': False}
    if x.get('model'):
      self.mbuf.append((t, x['model']))
    while self.mbuf and t - self.mbuf[0][0] > MODEL_WIN + 0.5:
      self.mbuf.popleft()

    # GPS fixes history
    g = x.get('gps')
    new_fix = False
    if g and g.get('lat') is not None and g['t_fix'] != self.last_fix_t:
      new_fix = True
      self.last_fix_t = g['t_fix']
      self.fixes.append((g['t_fix'], g['lat'], g['lon']))
      while self.fixes and self.fixes[-1][0] - self.fixes[0][0] > 3.0:
        self.fixes.popleft()

    # ---- A1 / C12 blinker episodes
    L, R = bool(x.get('left_blinker')), bool(x.get('right_blinker'))
    side = 'L' if (L and not R) else 'R' if (R and not L) else None
    if side is not None:
      if self.ep is None or self.ep.side != side or t - self.ep.last_on >= MERGE_GAP:
        self.ep = Episode(side, t)
        ev.append('ep_start')
      self.ep.last_on = t
    elif self.ep is not None and t - self.ep.last_on >= MERGE_GAP:
      self.ep = None
    gas = bool(x.get('gas')) and (bool(x.get('engaged', True)) or not GAS_ENGAGED_ONLY)
    gas_edge = gas and not self.gas_prev
    self.gas_prev = gas
    ep = self.ep
    if ep is None:
      self.map_ok = False
      self._release(plan, dt)
      return self.out, dbg
    sg = 1 if ep.side == 'R' else -1

    # ---- map (only while an episode is open)
    ok, why = self._gps_valid(x, t, v)
    if ok and new_fix:
      b = g['bearing'] if (g.get('speed') or 0) > 2.5 or x.get('heading') is None else x['heading'] % 360
      self.road, self.amb = self.map.match(g['lat'], g['lon'], b)
      self.js = self.map.ahead() if self.road is not None else []
      self.trav = v * max(t - g['t_fix'], 0.0)
      self.good_fix_t = g['t_fix']
    else:
      self.trav += v * dt
    # a fix that fails the checks is no news about the road: keep the last match, advanced by wheel speed, for as long as a
    # fix itself may be used (GPS_MAX_AGE), as between fixes
    held = not ok and self.good_fix_t is not None and t - self.good_fix_t <= GPS_MAX_AGE
    self.map_ok = (ok or held) and self.road is not None and not self.amb
    if not ok and not held:
      map_why = why
    elif self.road is None:
      map_why = 'nomatch'
    elif self.amb:
      map_why = 'amb'
    else:
      map_why = None

    # ---- bookkeeping
    ep.tot_t += dt
    ep.mov_t += dt if v > FORGET_V else 0.0
    if v < STOP_V:
      ep.stopped = True
    lc_now = x.get('lc_state', 0) in (2, 3) and x.get('lc_dir', 0) == (1 if ep.side == 'L' else 2)
    if lc_now:
      ep.lc_seen = True
    if ep.lc_active and not lc_now:
      ep.lc_end = t
    ep.lc_active = lc_now

    # ---- A2/A3 arming
    el = t - ep.start
    if ep.armed_t is None and side is not None:
      if el >= ARM_S:
        ep.armed_t = t
        ev.append('arm')
      elif el >= ARM_FAST_S and self.no_lane(ep.side, t):
        ep.armed_t = t
        ep.fast = True
        ev.append('arm_fast')
      if ep.armed_t is not None:
        ep.h_arm = x.get('heading')
    dbg['fast'] = ep.fast
    dbg['side'] = ep.side
    if ep.armed_t is None:
      dbg['state'] = 'waiting'
      self._release(plan, dt)
      return self.out, dbg
    if ep.h_arm is None:
      ep.h_arm = x.get('heading')

    # ---- C13 heading, C15 forgotten
    h = x.get('heading')
    if ep.dead is None and h is not None and ep.h_arm is not None and sg * wrap(h - ep.h_arm) >= HEAD_OFF:
      ep.dead = 'turned'
      ev.append('turned')
    if ep.dead is None and el > FORGET_S and ep.mov_t > FORGET_FRAC * ep.tot_t:
      ep.dead = 'forgotten'
      ev.append('forgot_60s')

    # ---- candidates
    cands = []
    if self.map_ok:
      for j in self.js:
        d = j['d'] - self.trav
        if d < PASS_M or any(dist_m(j['pos'], p) < SAME_M for p in ep.excluded):
          continue
        good = []
        bad = False
        for br in j['branches']:
          a_ok, link = self._side_ok(br, sg)
          if not a_ok:
            continue
          if br.get('enter', True):
            good.append((link, sg * br['angle']))
          else:
            bad = True
        if good:
          slip = all(lk for lk, _ in good)
          shallow = sg > 0 and max(a for _, a in good) < SHALLOW_ANG
          vt = V_SLIP if slip else (V_SHALLOW if shallow else V_TURN)
          cands.append({'pos': j['pos'], 'd': d, 'vt': vt, 'sl': 0.0 if slip else stop_line_m(j['branches'])})
        elif bad and not any(dist_m(j['pos'], p) < SAME_M for p in ep.oneway_seen):
          ep.oneway_seen.append(j['pos'])
          ev.append('oneway_ignored')

    # ---- C14 passed target (dead reckoning when the target is no longer in the list)
    tg = ep.tgt
    if tg is not None:
      m = [c for c in cands if dist_m(c['pos'], tg['pos']) < SAME_M]
      d_pred = tg['d'] - v * dt
      if m and abs(m[0]['d'] - d_pred) <= SAME_M:
        tg['d'] = m[0]['d']
      elif m:
        tg['d'] = m[0]['d']
        tg['since'] = None  # jump in distance: restart stability
      else:
        tg['d'] = d_pred
      if ep.dead is None and tg['d'] < PASS_M:
        ep.excluded.append(tg['pos'])
        ep.n_pass += 1
        ev.append('passed')
        if ep.n_pass >= 2 or (ep.braked_tgt and not RETARGET_AFTER_BRAKED):
          ep.dead = 'forgotten'
          ev.append('forgot_pass')
        ep.tgt = tg = None
        ep.braked_tgt = False
        cands = [c for c in cands if not any(dist_m(c['pos'], p) < SAME_M for p in ep.excluded)]

    # ---- C16 gas press drops the current junction
    if gas_edge and ep.dead is None:
      p = tg['pos'] if tg is not None else (cands[0]['pos'] if cands else None)
      if p is not None:
        ep.excluded.append(p)
        ev.append('gas_drop')
        ep.tgt = tg = None
        ep.braked_tgt = False
        cands = [c for c in cands if dist_m(c['pos'], p) >= SAME_M]

    if ep.dead is not None:
      dbg['state'] = 'dead:' + ep.dead
      self._release(plan, dt)
      return self.out, dbg
    dbg['state'] = 'armed'

    # ---- B target selection + B11 stability
    if not self.map_ok:
      if tg is not None:
        tg['since'] = None
      dbg['reason'] = map_why
      self._release(plan, dt)
      return self.out, dbg
    if tg is None or tg['d'] >= max(D_MIN, TOO_CLOSE_S * v):
      cands = [c for c in cands if (tg is not None and dist_m(c['pos'], tg['pos']) < SAME_M) or c['d'] >= max(D_MIN, TOO_CLOSE_S * v)]
    if cands:
      c0 = cands[0]
      keep = tg is not None and PASS_M <= tg['d'] < KEEP_NEAR_M and not any(dist_m(c['pos'], tg['pos']) < SAME_M for c in cands) and c0['d'] > tg['d']
      if keep:
        pass  # target just left the map list (we are at/inside it): keep it until passed
      elif tg is None or dist_m(c0['pos'], tg['pos']) >= SAME_M:
        # a stop line found less than TOO_CLOSE_S ahead is not aimed at: the node as v3b, never firmer (review 2026-12-01)
        sl = c0['sl'] if c0['d'] - c0['sl'] >= max(D_MIN, TOO_CLOSE_S * v) else 0.0
        ep.tgt = tg = {'pos': c0['pos'], 'd': c0['d'], 'vt': c0['vt'], 'sl': sl, 'since': t}
        ep.braked_tgt = False
      elif tg['since'] is None:
        tg['since'] = t
      if len(cands) > 1 and cands[1]['d'] - c0['d'] <= UNCERTAIN_M:
        for c in cands[:2]:
          if not any(dist_m(c['pos'], p) < SAME_M for p in ep.uncertain):
            ep.uncertain.append(c['pos'])
    elif tg is not None and tg['d'] > 0:
      tg['since'] = None  # target vanished from the map ahead (jitter / match change)
    dbg['tgt_d'] = tg['d'] if tg is not None else None

    reason = None
    if side is None:
      reason = 'blinker_off'
    elif str(self.road.get('hw')) in OFF_HW:
      reason = 'hw'
    elif v > V_MAX:
      reason = 'fast'
    elif tg is None:
      reason = 'nojunc'
    elif any(dist_m(tg['pos'], p) < SAME_M for p in ep.uncertain):
      reason = 'uncertain'
    elif tg['since'] is None or t - tg['since'] < STABLE_S:
      reason = 'unstable'
    elif tg['d'] <= 0:
      reason = 'at_junction'
    if reason is not None:
      dbg['reason'] = reason
      self._release(plan, dt)
      return self.out, dbg

    # ---- D17 cap
    d_line = tg['d'] - tg['sl']  # to the stop line
    past_line = d_line < D_MIN
    d = max(d_line, D_MIN)
    vt = tg['vt']
    dbg['vt'] = vt
    va = math.sqrt(vt * vt + 2 * A_TURN * d)
    raw = None
    if past_line:
      if v >= STOP_V:
        # from the stop line to the junction: hold the turn speed, continuously (below it only the climb is limited), so there
        # is no release-and-rebrake around it
        raw = max((vt - v) / PULL_T, -A_MAX)
    elif ep.stopped:
      if v >= STOP_V:
        raw = (va - v) / PULL_T if v <= va else -min((v * v - vt * vt) / (2 * d), A_MAX)  # v3b: pull-away limit, may brake if it overshoots
    elif v > va and v > vt:
      raw = -min((v * v - vt * vt) / (2 * d), A_MAX)
    if raw is not None and (ep.lc_active or (ep.lc_end is not None and t - ep.lc_end < LC_AFTER_S)):
      if raw < LC_SOFT_CAP:
        ev.append('lc_soft')
      raw = max(raw, LC_SOFT_CAP)
    dbg['raw'] = raw
    if raw is None:
      dbg['reason'] = 'stopped' if v < STOP_V else 'notneeded'
      self._release(plan, dt)
      return self.out, dbg
    base = plan if self.out is None else min(self.out, plan)
    if raw < base:
      out = max(raw, base - JERK_ON * dt)
    else:
      out = min(raw, (self.out if self.out is not None else raw) + JERK_OFF * dt)
    self.out = out
    if out < plan - 0.05 and out < -0.3:
      ep.braked_tgt = True
    return self.out, dbg


def final(plan, cap):
  return plan if cap is None else min(plan, cap)


MAP_SERVICE = 'customReserved12'


class MsgMap:
  """the map interface over turn_map.py's message: match() and ahead() give its result for the fix it carries (PreTurn matches
  only on a new fix, and the message is that fix's match)"""

  def __init__(self):
    self.road, self.amb, self.js = None, False, []

  def load(self, m):
    self.amb = bool(m.ambiguous)
    self.road = {'hw': str(m.roadClass), 'oneway': bool(m.roadOneWay), 'lanes': int(m.roadLanes)} if m.matched else None
    self.js = [
      {
        'd': float(j.distance),
        'pos': (float(j.latitude), float(j.longitude)),
        'branches': [
          {'angle': float(b.angle), 'hw': str(b.roadClass), 'enter': bool(b.enter), 'lanes': int(b.lanes), 'oneway': bool(b.oneWay)}
          for b in j.branches
        ],
      }
      for j in m.junctions
    ] if m.matched else []

  def match(self, lat, lon, bearing):
    return self.road, self.amb

  def ahead(self):
    return self.js


def model_inputs(md):
  """road edges and lane lines at the car, raw modelV2 frame (the study's extraction), or None"""
  re, ll, sd, lp = md.roadEdges, md.laneLines, md.roadEdgeStds, md.laneLineProbs
  if len(re) < 2 or len(ll) < 4 or len(sd) < 2 or len(lp) < 4 or len(re[0].y) == 0 or len(re[1].y) == 0:
    return None
  if any(len(ll[i].y) == 0 for i in range(4)):
    return None
  return {'edge_l': float(re[0].y[0]), 'edge_r': float(re[1].y[0]), 'std_l': float(sd[0]), 'std_r': float(sd[1]),
          'll_prob': [float(lp[i]) for i in range(4)], 'll_y': [float(ll[i].y[0]) for i in range(4)]}


class PreTurnPlanner:
  """PreTurn on the planner's SubMaster, once per model frame"""

  def __init__(self):
    self.map = MsgMap()
    self.rule = PreTurn(self.map)
    self.gps = None
    self.fix_ns = None
    self.held_bearing = None
    self.cap = None
    self.dbg = {}

  def update(self, sm, a_plan):
    """the accel cap for this frame or None; a_plan: the plan's aTarget before it"""
    if sm.logMonoTime.get(MAP_SERVICE, 0) > 0:  # received at least once (a SubMaster keeps 0 until then)
      m = sm[MAP_SERVICE]
      if m.fixMonoTime != self.fix_ns:
        self.fix_ns = m.fixMonoTime
        self.map.load(m)
        if m.speed > 2.5 and 0. <= m.bearingDeg <= 360.:
          self.held_bearing = float(m.bearingDeg)  # the study's heading: the GPS bearing, held while slow
        hacc = float(m.horizontalAccuracy)
        self.gps = {'lat': float(m.latitude), 'lon': float(m.longitude), 'bearing': float(m.bearingDeg), 'speed': float(m.speed),
                    'hacc': hacc if hacc > 0. else None, 't_fix': m.fixMonoTime * 1e-9}
    cs, meta = sm['carState'], sm['modelV2'].meta
    active = bool(sm['carControl'].longActive)
    x = {'t': sm.logMonoTime['modelV2'] * 1e-9, 'v_ego': float(cs.vEgo), 'a_target': float(a_plan),
         'left_blinker': bool(cs.leftBlinker), 'right_blinker': bool(cs.rightBlinker), 'gas': bool(cs.gasPressed),
         'engaged': bool(cs.cruiseState.enabled), 'lc_state': int(meta.laneChangeState.raw), 'lc_dir': int(meta.laneChangeDirection.raw),
         'heading': self.held_bearing, 'gps': self.gps, 'model': model_inputs(sm['modelV2'])}
    self.cap, self.dbg = self.rule.update(x)
    if not active:
      # the episode keeps being tracked, but no cap is held while openpilot does not drive: on engaging it ramps in from the
      # plan at JERK_ON instead of stepping to where it would have got to (review 2026-12-01)
      self.rule.out = self.cap = None
    return self.cap
