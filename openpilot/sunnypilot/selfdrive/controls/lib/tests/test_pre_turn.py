"""Scenario tests for the pre-turn slowdown rule (pre_turn.PreTurn): synthetic maps + synthetic 10 Hz drives.
Ported unchanged from the 2026-11-30 study (~/scratch/preturn3b/test_preturn.py)."""

import math

import openpilot.sunnypilot.selfdrive.controls.lib.pre_turn as P

MPH = P.MPH
LAT0, LON0 = 42.97, -87.88
KX = 111195.0 * math.cos(math.radians(LAT0))


def ll(x, y):
  return (LAT0 + y / 111195.0, LON0 + x / KX)


def xy(lat, lon):
  return ((lon - LON0) * KX, (lat - LAT0) * 111195.0)


def br(angle, hw='residential', enter=True, lanes=0, oneway=False):
  return {'angle': angle, 'hw': hw, 'enter': enter, 'lanes': lanes, 'oneway': oneway}


class Road:
  def __init__(self, x0=0.0, y0=0.0, bearing=0.0, length=2000.0, hw='residential', oneway=False, lanes=0, junctions=()):
    self.x0, self.y0, self.b, self.L = x0, y0, bearing, length
    self.hw, self.oneway, self.lanes = hw, oneway, lanes
    self.junctions = sorted(junctions, key=lambda j: j[0])  # (s, [branches])

  def ux(self):
    return math.sin(math.radians(self.b)), math.cos(math.radians(self.b))

  def at(self, s):
    u = self.ux()
    return self.x0 + u[0] * s, self.y0 + u[1] * s

  def proj(self, x, y):
    u = self.ux()
    dx, dy = x - self.x0, y - self.y0
    return dx * u[0] + dy * u[1], -dx * u[1] + dy * u[0]


class SynthMap:
  """match: nearest road within 15 m lateral and 30 deg; amb_zone (y0,y1) forces ambiguous"""

  def __init__(self, roads, amb_zone=None):
    self.roads = roads
    self.amb_zone = amb_zone
    self.cur = None

  def match(self, lat, lon, bearing):
    x, y = xy(lat, lon)
    best = None
    for r in self.roads:
      s, lat_off = r.proj(x, y)
      if -5 <= s <= r.L and abs(lat_off) < 15 and abs(P.wrap(bearing - r.b)) < 30:
        if best is None or abs(lat_off) < best[2]:
          best = (r, s, abs(lat_off))
    self.cur = best
    if best is None:
      return None, False
    amb = self.amb_zone is not None and self.amb_zone[0] <= y <= self.amb_zone[1]
    r = best[0]
    return {'hw': r.hw, 'oneway': r.oneway, 'lanes': r.lanes}, amb

  def ahead(self):
    if self.cur is None:
      return []
    r, s, _ = self.cur
    return [{'d': sj - s, 'node': (id(r), sj), 'pos': ll(*r.at(sj)), 'branches': b} for sj, b in r.junctions if 0 <= sj - s <= 300]


def model(gap_l=4.0, gap_r=4.0, std=0.3, prob=0.9):
  return {'edge_l': -(1.8 + gap_l), 'edge_r': 1.8 + gap_r, 'std_l': std, 'std_r': std, 'll_prob': [0.5, prob, prob, 0.5], 'll_y': [-5.4, -1.8, 1.8, 5.4]}


def cruise(vset):
  return lambda t, v: max(min(0.6 * (vset - v), 1.0), -1.0)


def drive(mp, road, s0, v0, T, blink=None, plan=None, gas=None, lc=None, gps=None, mdl=None, turn=None, closed=True, dt=0.1):
  """blink: list of (side, t_on, t_off). plan(t,v). gas(t)->bool. lc(t)->(state,dir). gps(t,x,y)->dict overrides or None.
  turn: (s_turn, new_road, side) -> leave road at s_turn onto new_road (s=0) with heading ramp.
  Returns list of frame dicts with cap/final/dbg."""
  plan = plan or cruise(v0)
  pt = P.PreTurn(mp)
  out = []
  s = s0
  v = v0
  cur = road
  hd = road.b
  t = 0.0
  turned = False
  while t < T:
    side = None
    for sd, a, b in blink or []:
      if a <= t < b:
        side = sd
    x, y = cur.at(s)
    lat, lon = ll(x, y)
    g = {'lat': lat, 'lon': lon, 'bearing': hd % 360, 'speed': v, 'hacc': 2.5, 't_fix': t}
    if gps:
      o = gps(t, x, y)
      if o is None:
        g = None
      else:
        g.update(o)
    if turn and not turned and cur is road and s >= turn[0]:
      cur, s, turned = turn[1], 0.0, True
    if turned:
      hd = P.wrap(hd + (1 if turn[2] == 'R' else -1) * min(45.0 * dt, abs(P.wrap(turn[1].b - hd))))
    a_plan = plan(t, v)
    st, dr = lc(t) if lc else (0, 0)
    inp = {
      't': t,
      'v_ego': v,
      'a_target': a_plan,
      'left_blinker': side == 'L',
      'right_blinker': side == 'R',
      'gas': bool(gas and gas(t)),
      'engaged': True,
      'lc_state': st,
      'lc_dir': dr,
      'heading': hd,
      'gps': g,
      'model': mdl(t) if callable(mdl) else mdl,
    }
    cap, dbg = pt.update(inp)
    f = P.final(a_plan, cap)
    out.append({'t': t, 's': s, 'v': v, 'plan': a_plan, 'cap': cap, 'final': f, 'dbg': dict(dbg, events=list(dbg['events'])), 'road': cur})
    if closed:
      v = max(v + f * dt, 0.0)
    s += v * dt
    t = round(t + dt, 3)
  return out


def binds(tr, thr=0.05):
  return [f for f in tr if f['cap'] is not None and f['final'] < f['plan'] - thr]


def worst(tr):
  return min([f['final'] for f in binds(tr)] or [0.0])


def events(tr):
  return [e for f in tr for e in f['dbg']['events']]


def slowdowns(tr, thr=-0.3):
  n = 0
  prev = False
  for f in tr:
    on = f['cap'] is not None and f['final'] < f['plan'] - 0.05 and f['final'] < thr
    if on and not prev:
      n += 1
    prev = on
  return n


def at_s(tr, s):
  return min(tr, key=lambda f: abs(f['s'] - s))


def single_lane(junctions, **kw):
  return Road(lanes=1, oneway=True, junctions=junctions, **kw)


def multi_lane(junctions, **kw):
  return Road(lanes=4, oneway=False, hw='primary', junctions=junctions, **kw)


# ---------------- rule tests ----------------
def test_r1_merge_gap_keeps_episode():
  rd = multi_lane([(200, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 8, blink=[('R', 0, 1.6), ('R', 2.6, 8)], closed=False)
  arm = next(f['t'] for f in tr if 'arm' in f['dbg']['events'])
  assert abs(arm - 2.5) < 0.15  # gap of 1.0 s merged: armed 2.5 s after the first press


def test_r1_long_gap_restarts():
  rd = multi_lane([(200, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 8, blink=[('R', 0, 1.6), ('R', 3.4, 8)], closed=False)
  arm = next(f['t'] for f in tr if 'arm' in f['dbg']['events'])
  assert abs(arm - 5.9) < 0.15


def test_r1_one_touch_never_arms():
  rd = multi_lane([(60, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 6, blink=[('R', 0, 2.0)], mdl=model())
  assert not any(e.startswith('arm') for e in events(tr)) and not binds(tr)


def test_r2_fast_arm_map_and_model():
  rd = single_lane([(300, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 3, blink=[('R', 0, 3)], mdl=model(gap_r=0.5), closed=False)
  arm = next(f['t'] for f in tr if 'arm_fast' in f['dbg']['events'])
  assert abs(arm - 0.5) < 0.15


def test_r2_model_room_blocks_fast_arm():
  rd = single_lane([(300, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 3, blink=[('R', 0, 3)], mdl=model(gap_r=3.6), closed=False)
  assert 'arm_fast' not in events(tr) and 'arm' in events(tr)


def test_r2_map_unknown_model_confident():
  rd = Road(lanes=0, junctions=[(300, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 1, blink=[('R', 0, 3)], mdl=model(gap_r=0.6), closed=False)
  assert 'arm_fast' in events(tr)
  tr = drive(mp, rd, 0, 30 * MPH, 2, blink=[('R', 0, 3)], mdl=model(gap_r=0.6, std=0.7), closed=False)
  assert 'arm_fast' not in events(tr)  # not confident -> lane may exist


def test_r2_both_unknown_waits():
  rd = Road(lanes=0, junctions=[(300, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 2.4, blink=[('R', 0, 3)], mdl=None, closed=False)
  assert not any(e.startswith('arm') for e in events(tr))


def test_r2_left_two_way_oncoming():
  # 2026-12-18: lefts fast-arm too. On a two-way road of at most 2 lanes the lane to the left is oncoming traffic, so the model's
  # room there is ignored and the map decides (a centre turn lane tagged into lanes=2 is entered to turn anyway)
  rd = Road(lanes=2, oneway=False, junctions=[(300, [br(-90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 1, blink=[('L', 0, 3)], mdl=model(gap_l=3.6), closed=False)  # model sees oncoming lane as room
  arm = next(f['t'] for f in tr if 'arm_fast' in f['dbg']['events'])
  assert abs(arm - P.ARM_FAST_S) < 0.15
  tr = drive(mp, rd, 0, 30 * MPH, 1, blink=[('L', 0, 3)], mdl=None, closed=False)
  assert 'arm_fast' in events(tr)


def test_r2_left_more_lanes_or_unknown_waits():
  for lanes, oneway, mdl in ((3, False, None), (4, False, model(gap_l=0.5)), (0, False, model(gap_l=0.5)),  # two-way: map only
                             (1, True, model(gap_l=3.6)),  # one-way single lane, model sees room on the left: veto
                             (2, True, None), (2, True, model(gap_l=0.5)),  # one-way 2 lanes: a left lane change is possible
                             (0, True, model(gap_l=3.6, gap_r=0.5))):  # one-way untagged: the LEFT edge decides, not the right
    rd = Road(lanes=lanes, oneway=oneway, junctions=[(300, [br(-90)])])
    mp = SynthMap([rd])
    tr = drive(mp, rd, 0, 30 * MPH, 2.4, blink=[('L', 0, 3)], mdl=mdl, closed=False)
    assert not any(e.startswith('arm') for e in events(tr)), (lanes, oneway)


def test_r2_left_oneway_no_room_fast_arms():
  rd = Road(lanes=0, oneway=True, junctions=[(300, [br(-90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 1, blink=[('L', 0, 3)], mdl=model(gap_l=0.5, gap_r=3.6), closed=False)
  assert 'arm_fast' in events(tr)


def test_r2_left_op_lane_change_blocks_fast_arm():
  rd = Road(lanes=2, oneway=False, junctions=[(300, [br(-90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 2.4, blink=[('L', 0, 3)], lc=lambda t: (2, 1) if t >= 0.2 else (0, 0), closed=False)
  assert 'arm_fast' not in events(tr)


def test_r2_left_short_blink_releases():
  # a 1.5 s left blink (overtake) with a left street 80 m ahead: no cap before ARM_FAST_S + STABLE_S, and gone within the
  # JERK_OFF release once the blinker is off
  rd = Road(lanes=2, oneway=False, junctions=[(80, [br(-90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 4, blink=[('L', 0, 1.5)], closed=False, plan=lambda t, v: 0.0)
  assert any(f['cap'] is not None for f in tr)  # it does brake for the street while the blink lasts
  assert all(f['cap'] is None for f in tr if f['t'] < P.ARM_FAST_S + P.STABLE_S)
  off = 1.5 + P.MERGE_GAP + 1.5 / P.JERK_OFF + 0.2
  assert all(f['cap'] is None for f in tr if f['t'] >= off)


def test_r3_arm_at_2_5():
  rd = multi_lane([(300, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 4, blink=[('R', 0, 4)], mdl=model(gap_r=0.5), closed=False)
  arm = next(f['t'] for f in tr if 'arm' in f['dbg']['events'])
  assert abs(arm - 2.5) < 0.15 and 'arm_fast' not in events(tr)


def test_r4_lane_change_no_soft_cap():
  # v3b: no soft cap during an op lane change toward the turn (moving into a turn lane is the normal way to turn)
  rd = multi_lane([(110, [br(90)])])
  mp = SynthMap([rd])
  def lc(t):
    return (2, 2) if 3.0 <= t < 6.0 else (0, 0)

  tr = drive(mp, rd, 0, 30 * MPH, 9, blink=[('R', 0, 9)], lc=lc)
  during = [f for f in tr if 3.0 <= f['t'] < 6.0 and f['cap'] is not None]
  assert during and min(f['cap'] for f in during) < -0.5
  assert 'lc_soft' not in events(tr)


def test_r5_no_brake_when_stopped_or_slow():
  rd = single_lane([(30, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 0.0, 4, blink=[('R', 0, 4)], plan=lambda t, v: 0.0, mdl=model(0.5, 0.5))
  assert not binds(tr)
  tr = drive(mp, rd, 0, 12 * MPH, 4, blink=[('R', 0, 4)], plan=lambda t, v: 0.0, mdl=model(0.5, 0.5))
  assert not binds(tr)


def test_r6_branch_angle_and_slip():
  rd = Road(lanes=4, hw='primary', junctions=[(150, [br(30)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 35 * MPH, 12, blink=[('R', 0, 12)])
  assert not binds(tr)  # 30 deg street is not a turn
  rd = Road(lanes=4, hw='primary', junctions=[(150, [br(30, hw='primaryLink')])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 35 * MPH, 12, blink=[('R', 0, 12)])
  b = binds(tr)
  assert b and abs(b[0]['dbg']['vt'] - P.V_SLIP) < 1e-6


def test_r7_oneway_toward_ignored():
  rd = multi_lane([(150, [br(90, enter=False, oneway=True)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 15, blink=[('R', 0, 15)])
  assert not binds(tr) and 'oneway_ignored' in events(tr)


def test_r8_two_candidates_uncertain():
  rd = multi_lane([(150, [br(90)]), (180, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 20, blink=[('R', 0, 20)])
  assert not binds(tr)


def test_r9_motorway_and_speed():
  rd = Road(lanes=3, oneway=True, hw='motorway', junctions=[(300, [br(60, hw='motorwayLink')])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 40 * MPH, 15, blink=[('R', 0, 15)])
  assert not binds(tr)
  rd = multi_lane([(300, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 50 * MPH, 6, blink=[('R', 0, 6)], plan=lambda t, v: 0.0)
  assert not binds(tr)


def test_r10_gps_validity():
  rd = multi_lane([(120, [br(90)])])
  mp = SynthMap([rd])
  base = drive(mp, rd, 0, 30 * MPH, 12, blink=[('R', 0, 12)])
  assert binds(base)
  stale = drive(mp, rd, 0, 30 * MPH, 12, blink=[('R', 0, 12)], gps=lambda t, x, y: {'t_fix': t - 2.0})
  assert not binds(stale)
  hacc = drive(mp, rd, 0, 30 * MPH, 12, blink=[('R', 0, 12)], gps=lambda t, x, y: {'hacc': 20.0})
  assert not binds(hacc)
  frozen = ll(*rd.at(5.0))
  still = drive(mp, rd, 0, 30 * MPH, 12, blink=[('R', 0, 12)], gps=lambda t, x, y: {'lat': frozen[0], 'lon': frozen[1]})
  assert not binds(still)
  amb = drive(SynthMap([rd], amb_zone=(-10, 1000)), rd, 0, 30 * MPH, 12, blink=[('R', 0, 12)])
  assert not binds(amb)


def test_r10_rejected_fix_keeps_last_match():
  # route 00000014 t=222: the Jetson's 1 Hz fix, projected and published at 10 Hz by the GPS arbiter, read 10-18 m each second; fixes over GPS_MAX_HACC dropped the
  # target's stability each second and nothing was braked. A rejected fix is no news about the road: same as between fixes.
  rd = multi_lane([(120, [br(90)])])
  mp = SynthMap([rd])
  base = drive(mp, rd, 0, 30 * MPH, 12, blink=[('R', 0, 12)])
  flap = drive(mp, rd, 0, 30 * MPH, 12, blink=[('R', 0, 12)], gps=lambda t, x, y: {'hacc': 20.0} if int(t * 2) % 2 else {})
  assert binds(flap)
  assert binds(flap)[0]['t'] == binds(base)[0]['t']
  assert max(abs((a['cap'] or 0.0) - (b['cap'] or 0.0)) for a, b in zip(base, flap)) < 1e-6
  # rejected for longer than a fix may be used: released as before
  gap = drive(mp, rd, 0, 30 * MPH, 12, blink=[('R', 0, 12)], gps=lambda t, x, y: {'hacc': 20.0} if 4.0 <= t < 7.0 else {})
  assert any(f['cap'] is not None for f in gap if 3.5 <= f['t'] < 4.0)
  late = [f for f in gap if 4.0 + P.GPS_MAX_AGE + 0.05 < f['t'] < 7.0]
  assert late and all(f['dbg']['reason'] == 'gps_hacc' for f in late)
  assert all(f['cap'] is None or f['cap'] >= f['plan'] for f in late if f['t'] > 4.0 + P.GPS_MAX_AGE + 1.5)
  assert any(f['cap'] is not None and f['final'] < f['plan'] for f in gap if 7.0 + P.STABLE_S < f['t'])  # back after good fixes


def test_r11_target_stable_half_second():
  rd = single_lane([(40, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 4, blink=[('R', 0, 4)], mdl=model(0.5, 0.5))
  armt = next(f['t'] for f in tr if 'arm_fast' in f['dbg']['events'])
  b = binds(tr)
  assert b and b[0]['t'] >= armt + P.STABLE_S - 1e-6


def test_r12_blinker_off_releases():
  rd = multi_lane([(120, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 12, blink=[('R', 0, 6.0)])
  assert any(f['t'] < 6 for f in binds(tr))
  late = [f for f in tr if f['t'] >= 6.0 + (-P.A_MAX) / -P.JERK_OFF + 0.2]
  assert all(f['cap'] is None for f in late)


def test_r13_heading_disarms():
  side = Road(x0=0, y0=100, bearing=90, junctions=[(60, [br(90)])])
  rd = multi_lane([(100, [br(90)])])
  mp = SynthMap([rd, side])
  tr = drive(mp, rd, 0, 15 * MPH, 20, blink=[('R', 0, 20)], turn=(100, side, 'R'))
  assert 'turned' in events(tr)
  assert not [f for f in binds(tr) if f['road'] is side]


def test_r14_pass_retarget_then_forget():
  P.RETARGET_AFTER_BRAKED = True
  try:
    rd = multi_lane([(150, [br(90)]), (300, [br(90)]), (450, [br(90)])])
    mp = SynthMap([rd])
    tr = drive(mp, rd, 0, 25 * MPH, 40, blink=[('R', 0, 40)], plan=lambda t, v: max(min(0.6 * (25 * MPH - v), 1), -1))
    ev = events(tr)
    assert ev.count('passed') == 2 and 'forgot_pass' in ev
    assert not [f for f in binds(tr) if f['s'] > 310]
  finally:
    P.RETARGET_AFTER_BRAKED = False


def test_r15_forgotten_after_60s():
  rd = multi_lane([(1500, [br(90)])], length=3000)
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 20 * MPH, 75, blink=[('R', 0, 75)], plan=lambda t, v: 0.0)
  assert 'forgot_60s' in events(tr) and not binds(tr)


def test_r16_gas_drops_junction():
  rd = multi_lane([(120, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 12, blink=[('R', 0, 12)], gas=lambda t: 3.0 <= t < 3.5)
  assert 'gas_drop' in events(tr) and not [f for f in binds(tr) if f['t'] > 3.5]


def test_r17_cap_law_jerk_and_never_raises():
  rd = multi_lane([(120, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 12, blink=[('R', 0, 12)])
  b = binds(tr)
  assert b
  for f in tr:
    assert f['final'] <= f['plan'] + 1e-9
  for a, c in zip(tr, tr[1:], strict=False):
    if c['cap'] is not None and a['cap'] is not None:
      assert c['cap'] >= min(a['cap'], a['plan']) - P.JERK_ON * 0.1 - 1e-6
  assert worst(tr) >= -P.A_MAX - 1e-6
  f = b[5]
  raw = f['dbg']['raw']
  d = max(f['dbg']['tgt_d'] - P.STOP_LINE_MIN_M, P.D_MIN)  # to the stop line (residential cross road)
  assert abs(raw - -min((f['v'] ** 2 - P.V_TURN**2) / (2 * d), P.A_MAX)) < 1e-6
  ent = at_s(tr, 120)
  assert ent['v'] < 17 * MPH


# ---------------- scenarios ----------------
def test_s_one_touch_lane_change_near_side_street():
  rd = multi_lane([(50, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 6, blink=[('R', 0, 2.0)], lc=lambda t: (2, 2) if 0.6 <= t < 3.5 else (0, 0), mdl=model())
  assert not binds(tr)


HELD_LC = {}


def test_s_held_lane_change_side_street_40m():
  """2 lanes per direction, op lane change starts at 0.5 s, blinker held 5 s, side street ~40 m ahead when the change ends"""
  v0 = 30 * MPH
  lc_end = 3.5
  s_j = v0 * lc_end + 40
  rd = multi_lane([(s_j, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, v0, 10, blink=[('R', 0, 5.0)], lc=lambda t: (2, 2) if 0.5 <= t < lc_end else (0, 0), mdl=model())
  during = [f['final'] for f in binds(tr) if f['t'] < lc_end + P.LC_AFTER_S]
  HELD_LC.update(worst=worst(tr), worst_during=min(during or [0]), n=len(binds(tr)), first=(binds(tr) or [{'t': None}])[0]['t'])
  print('HELD_LC', HELD_LC)
  assert min(during or [0]) >= P.LC_SOFT_CAP - 1e-6


def test_s_forgotten_blinker_three_streets():
  rd = multi_lane([(150, [br(90)]), (300, [br(90)]), (450, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 25 * MPH, 40, blink=[('R', 0, 40)], plan=lambda t, v: max(min(0.6 * (25 * MPH - v), 1), -1))
  assert slowdowns(tr) <= 1


def test_s_oneway_toward_you():
  rd = single_lane([(100, [br(90, enter=False, oneway=True)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 12, blink=[('R', 0, 12)], mdl=model(0.5, 0.5))
  assert not binds(tr)


def test_s_highway_exit_60mph():
  rd = Road(lanes=3, oneway=True, hw='motorway', junctions=[(250, [br(25, hw='motorwayLink')])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 60 * MPH, 10, blink=[('R', 0, 10)], mdl=model(0.5, 0.5))
  assert not binds(tr)
  rd2 = Road(lanes=3, oneway=True, hw='primary', junctions=[(250, [br(60, hw='motorwayLink')])])
  mp2 = SynthMap([rd2])
  tr = drive(mp2, rd2, 0, 60 * MPH, 10, blink=[('R', 0, 10)])
  assert not binds(tr)  # > 45 mph


def test_s_gps_jump_40m():
  rd = multi_lane([(180, [br(90)])])
  mp = SynthMap([rd])
  ref = drive(mp, rd, 0, 30 * MPH, 14, blink=[('R', 0, 14)])
  def jump(t, x, y):
    return (lambda p: {'lat': p[0], 'lon': p[1]})(ll(x, y + 40)) if 5.0 <= t < 5.6 else {}

  tr = drive(mp, rd, 0, 30 * MPH, 14, blink=[('R', 0, 14)], gps=jump)
  for a, c in zip(tr, tr[1:], strict=False):
    if c['cap'] is not None:
      assert c['final'] >= min(a['final'], c['plan']) - P.JERK_ON * 0.1 - 1e-6
  assert worst(tr) >= worst(ref) - 0.3


def test_s_two_side_streets_30m():
  rd = multi_lane([(150, [br(90)]), (180, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 20, blink=[('R', 0, 20)])
  assert not binds(tr)


def test_s_late_blinker_single_lane():
  v0 = 30 * MPH
  s_j = v0 * 1.0 + 45
  rd = single_lane([(s_j, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, v0, 8, blink=[('R', 1.0, 8)], mdl=model(0.5, 0.5))
  armt = next(f['t'] for f in tr if 'arm_fast' in f['dbg']['events'])
  assert abs(armt - 1.5) < 0.15 and binds(tr) and binds(tr)[0]['s'] < s_j


def test_s_turn_then_next_junction_new_road():
  side = Road(x0=0, y0=120, bearing=90, junctions=[(50, [br(90)])])
  rd = multi_lane([(120, [br(90)])])
  mp = SynthMap([rd, side])
  tr = drive(mp, rd, 0, 25 * MPH, 20, blink=[('R', 0, 20)], turn=(120, side, 'R'))
  assert not [f for f in binds(tr) if f['road'] is side and f['final'] < -0.3]


def test_s_gas_press():
  rd = multi_lane([(150, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 30 * MPH, 15, blink=[('R', 0, 15)], gas=lambda t: 2.8 <= t < 3.2)
  assert 'gas_drop' in events(tr) and not binds(tr)


def test_s_red_light_then_green():
  rd = single_lane([(45, [br(90)])])
  mp = SynthMap([rd])
  def plan(t, v):
    return 0.0 if t < 8 else 1.5

  tr = drive(mp, rd, 0, 0.0, 18, blink=[('R', 0, 18)], plan=plan, mdl=model(0.5, 0.5))
  st = [f for f in tr if f['v'] < 0.3]
  assert all(f['cap'] is None or f['cap'] >= 0 for f in st)
  assert any(f['final'] < f['plan'] - 0.05 for f in tr if f['t'] > 8)  # pull-away limited
  free = math.sqrt(2 * 1.5 * 45)
  ent = at_s(tr, 45 - P.STOP_LINE_MIN_M)['v']  # at the stop line
  print('RED_LIGHT entry mph', round(ent / MPH, 1), 'unlimited', round(free / MPH, 1))
  assert ent < 16 * MPH  # v3b: may brake after the pull-away so the turn is entered near 15 mph


def test_s_stop_line_15mph_secondary_cross_road():
  """route 2b t=338: 35 mph toward a left turn onto a secondary road, blinker held; the turn speed is reached at the stop line
  (15 m before the node), held to the junction, and braking starts earlier than the node target would"""
  v0 = 35 * MPH
  rd = single_lane([(200, [br(-90, hw='secondary', lanes=3), br(90, hw='secondary', lanes=3)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, v0, 20, blink=[('L', 0, 20)])
  line = at_s(tr, 200 - 15)['v']
  assert line < 16 * MPH, line / MPH  # 15 mph target, jerk-limited
  assert all(f['v'] < 16 * MPH for f in tr if 200 - 15 <= f['s'] <= 200)  # held to the junction
  assert worst(tr) >= -P.A_MAX - 1e-6
  first = binds(tr)[0]['s']
  assert 200 - first > (v0 ** 2 - P.V_TURN ** 2) / (2 * P.A_TURN)  # starts further out than the node target needs


def test_stop_line_found_too_late_aims_at_the_node():
  """review 2026-12-01: armed at 18 mph ~20 m from a secondary cross road; its stop line is then under 1.5 s ahead, so the node is
  the target as in v3b (its law, never firmer) instead of the stop-line hold past the line"""
  v0 = 18 * MPH
  s_j = v0 * P.ARM_S + 20
  rd = Road(lanes=0, oneway=False, junctions=[(s_j, [br(-90, hw='secondary'), br(90, hw='secondary')])])  # lanes unknown:
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, v0, 10, blink=[('L', 0, 10)], plan=lambda t, v: 0.0)  # armed after ARM_S (no fast arm)
  assert 'arm' in events(tr) and binds(tr)
  for f in binds(tr):
    if f['dbg']['raw'] is not None and f['dbg']['tgt_d'] >= P.D_MIN:  # the last D_MIN m: the hold
      assert abs(f['dbg']['raw'] - -min((f['v'] ** 2 - P.V_TURN ** 2) / (2 * max(f['dbg']['tgt_d'], P.D_MIN)), P.A_MAX)) < 1e-6


def test_pull_away_from_the_stop_line_held_without_cycling():
  """stopped at the stop line (red), then the plan pulls away hard: the climb is limited toward 15 mph through the junction,
  continuously (no release-and-rebrake)"""
  rd = single_lane([(15, [br(-90, hw='secondary'), br(90, hw='secondary')])])
  mp = SynthMap([rd])

  def plan(t, v):
    return 0.0 if t < 6 else 2.0

  tr = drive(mp, rd, 0, 0.0, 14, blink=[('L', 0, 14)], plan=plan, mdl=model(0.5, 0.5))
  inside = [f for f in tr if f['t'] > 6 and f['s'] <= 15]
  assert inside and max(f['v'] for f in inside) < 16 * MPH
  assert slowdowns(tr) == 0
  on = [f['cap'] is not None for f in inside if f['v'] > 0.3]
  assert all(on)  # held the whole way, no release in between


def test_stop_line_setback_by_cross_road():
  assert P.stop_line_m([br(90, hw='secondary'), br(0, hw='primary')]) == 15.0  # straight-on branch is not crossed
  assert P.stop_line_m([br(-90, hw='tertiary'), br(90, hw='residential')]) == 12.0
  assert P.stop_line_m([br(90)]) == P.STOP_LINE_MIN_M
  assert P.stop_line_m([br(90), br(5, hw='secondary')]) == P.STOP_LINE_MIN_M  # the road ahead is not crossed
  assert P.stop_line_m([]) == P.STOP_LINE_MIN_M


def test_s_slip_lane_20mph():
  rd = Road(lanes=2, oneway=False, hw='secondary', junctions=[(160, [br(35, hw='secondaryLink')])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 38 * MPH, 14, blink=[('R', 0, 14)])
  b = binds(tr)
  assert b and abs(b[0]['dbg']['vt'] - P.V_SLIP) < 1e-6
  assert abs(at_s(tr, 160)['v'] - P.V_SLIP) < 2.5 * MPH
  f = b[5]  # a slip lane has no stop line: the law aims at the node
  assert abs(f['dbg']['raw'] - -min((f['v'] ** 2 - P.V_SLIP ** 2) / (2 * max(f['dbg']['tgt_d'], P.D_MIN)), P.A_MAX)) < 1e-6


def _first_vt(junction, side):
  rd = Road(lanes=2, oneway=False, hw='secondary', junctions=[(200, junction)])
  tr = drive(SynthMap([rd]), rd, 0, 38 * MPH, 16, blink=[(side, 0, 16)])
  b = binds(tr)
  assert b
  return b[0]['dbg']['vt'], tr


def test_s_shallow_right_20mph():
  vt, tr = _first_vt([br(60)], 'R')
  assert abs(vt - P.V_SHALLOW) < 1e-6
  assert worst(tr) >= -P.A_MAX - 1e-6
  _, tr90 = _first_vt([br(90)], 'R')
  # starts later; the peak is the same ~A_TURN law (a later, jerk-limited entry overshoots it by < 0.01 m/s^2)
  assert worst(tr) >= worst(tr90) - 0.05 and binds(tr)[0]['s'] > binds(tr90)[0]['s']
  assert at_s(tr, 200 - P.STOP_LINE_MIN_M)['v'] > at_s(tr90, 200 - P.STOP_LINE_MIN_M)['v'] + 3 * MPH
  assert abs(_first_vt([br(60), br(100, enter=False, oneway=True)], 'R')[0] - P.V_SHALLOW) < 1e-6  # a branch you cannot enter


def test_shallow_only_right_and_every_branch_shallow():
  assert abs(_first_vt([br(-60)], 'L')[0] - P.V_TURN) < 1e-6  # shallow left stays at the turn speed
  assert abs(_first_vt([br(60), br(100)], 'R')[0] - P.V_TURN) < 1e-6  # a sharper branch to the same side: the slower speed
  assert abs(_first_vt([br(90)], 'R')[0] - P.V_TURN) < 1e-6
  assert abs(_first_vt([br(69.9)], 'R')[0] - P.V_SHALLOW) < 1e-6 and abs(_first_vt([br(70)], 'R')[0] - P.V_TURN) < 1e-6


def test_s_side_street_already_at_is_skipped():
  # route 00000017 t=1158: armed 10 m before a side street it was passing at 35 mph -> passed -> 'forgotten' -> real turn missed
  rd = single_lane([(22, [br(90)]), (170, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 35 * MPH, 14, blink=[('R', 0, 14)], mdl=model(0.5, 0.5), plan=lambda t, v: 0.0)
  ev = events(tr)
  assert 'forgot_pass' not in ev and 'passed' not in ev
  b = binds(tr)
  assert b and all(f['s'] > 30 for f in b)  # no braking for the street it was already at
  assert at_s(tr, 165)['v'] < 20 * MPH  # slowed for the real turn


def test_s_close_turn_at_low_speed_still_targeted():
  # 1.5 s at 15 mph is ~10 m: a turn 30 m ahead at 22 mph (1.5 s = 15 m) must still be the target
  rd = single_lane([(32, [br(90)])])
  mp = SynthMap([rd])
  tr = drive(mp, rd, 0, 22 * MPH, 6, blink=[('R', 0, 6)], mdl=model(0.5, 0.5), plan=lambda t, v: 0.0)
  assert binds(tr)


# ---------- on the car: turn_map's message -> MsgMap -> PreTurnPlanner -> the host planner's cap
from types import SimpleNamespace

from openpilot.cereal import messaging
from openpilot.sunnypilot.mapd.live_map_data import turn_map as TM
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner


class FakeSM:
  def __init__(self):
    cc = messaging.new_message('carControl').carControl
    cc.longActive = True
    self.msgs = {'carState': messaging.new_message('carState').carState, 'modelV2': messaging.new_message('modelV2').modelV2, 'carControl': cc}
    self.logMonoTime = {'modelV2': 0}

  def __getitem__(self, k):
    return self.msgs[k]

  def map_fix(self, t, x, y, v, junction_y, road='residential'):
    msg = messaging.new_message(TM.SERVICE)
    m = msg.customReserved12
    m.fixMonoTime = int(t * 1e9)
    m.latitude, m.longitude = ll(x, y)
    m.bearingDeg, m.speed, m.horizontalAccuracy = 0., v, 3.
    js = [{'d': junction_y - y, 'pos': ll(x, junction_y), 'branches': [br(90.)]}] if junction_y - y > -5 else []
    TM.fill(m, {'hw': road, 'oneway': False, 'lanes': 2}, False, js)
    self.msgs[TM.SERVICE] = messaging.log_from_bytes(msg.to_bytes()).customReserved12
    self.logMonoTime[TM.SERVICE] = int(t * 1e9)

  def car(self, t, v, right):
    cs = messaging.new_message('carState').carState
    cs.vEgo, cs.rightBlinker = v, right
    cs.cruiseState.enabled = True
    self.msgs['carState'] = cs
    self.logMonoTime['modelV2'] = int(t * 1e9)


def drive_planner(v0=30 * MPH, junction_y=200., road='residential', blink=True, secs=20.):
  sm, ptp, out, y, v = FakeSM(), P.PreTurnPlanner(), [], 0., v0
  for k in range(int(secs * 20)):
    t = 100. + k * .05
    if k % 2 == 0:
      sm.map_fix(t, 0., y, v, junction_y, road)
    sm.car(t, v, blink)
    cap = ptp.update(sm, 0.)
    a = 0. if cap is None else min(0., cap)
    out.append((t, y, v, cap))
    v = max(v + a * .05, 0.)
    y += v * .05
  return out, ptp


def test_planner_wrapper_slows_for_a_signalled_turn():
  out, ptp = drive_planner()
  caps = [c for _, y, _, c in out if c is not None and y < 200.]
  assert caps and min(caps) >= -P.A_MAX - 1e-6 and min(caps) < -0.5
  v_at = next(v for _, y, v, _ in out if y >= 200.)
  assert v_at < 20 * MPH


def test_planner_wrapper_quiet_without_blinker_or_on_a_motorway():
  for kw in ({'blink': False}, {'road': 'motorway'}):
    out, _ = drive_planner(**kw)
    assert all(c is None for *_, c in out)


def test_planner_wrapper_no_map_message_no_cap():
  sm, ptp = FakeSM(), P.PreTurnPlanner()
  for k in range(200):
    sm.car(100. + k * .05, 13., True)
    assert ptp.update(sm, 0.) is None


def test_planner_wrapper_stale_map_releases():
  """map messages stop (mapd down): the fix ages out and the cap releases"""
  sm, ptp, y, v = FakeSM(), P.PreTurnPlanner(), 0., 30 * MPH
  caps = []
  for k in range(400):
    t = 100. + k * .05
    if k % 2 == 0 and k < 150:
      sm.map_fix(t, 0., y, v, 200.)
    sm.car(t, v, True)
    caps.append(ptp.update(sm, 0.))
    y += v * .05
  assert caps[-1] is None


def test_msg_map_reads_the_message():
  sm = FakeSM()
  sm.map_fix(1., 0., 0., 10., 80.)
  mm = P.MsgMap()
  mm.load(sm[TM.SERVICE])
  road, amb = mm.match(0., 0., 0.)
  assert road == {'hw': 'residential', 'oneway': False, 'lanes': 2} and not amb
  (j,) = mm.ahead()
  assert abs(j['d'] - 80.) < 1e-3 and j['branches'][0]['angle'] == 90. and j['branches'][0]['enter']


def _host(cap_or_exc, long=True):
  class Rule:
    dbg = {}

    def update(self, sm, a):
      if isinstance(cap_or_exc, Exception):
        raise cap_or_exc
      return cap_or_exc
  return SimpleNamespace(CP=SimpleNamespace(openpilotLongitudinalControl=long), pre_turn=Rule(), pre_turn_error_logged=False,
                         pre_turn_logged=(None, False), output_a_target=0.5)


_HOST_SM = {'carState': SimpleNamespace(vEgo=10.)}


def test_host_update_pre_turn_gates_and_fails_safe():
  assert LongitudinalPlanner.update_pre_turn(_host(-1.0), _HOST_SM) == -1.0
  assert LongitudinalPlanner.update_pre_turn(_host(-1.0, long=False), _HOST_SM) is None
  h = _host(float('nan'))
  assert LongitudinalPlanner.update_pre_turn(h, _HOST_SM) is None and h.pre_turn.cap is None  # not logged as applied
  h = _host(RuntimeError('boom'))
  assert LongitudinalPlanner.update_pre_turn(h, _HOST_SM) is None
  assert h.pre_turn is None and LongitudinalPlanner.update_pre_turn(h, _HOST_SM) is None  # disabled for the drive


def test_host_log_lc_soft_not_every_frame(monkeypatch):
  # review 2026-12-18: 'lc_soft' is appended on every frame of an op lane change; it must not log a line per frame
  from openpilot.selfdrive.controls.lib import longitudinal_planner as LP
  lines = []
  monkeypatch.setattr(LP.cloudlog, 'event', lambda name, **kw: lines.append(kw) if name == 'pre_turn' else None)
  h = _host(-1.5)
  h.pre_turn.dbg = {'state': 'armed', 'events': ['lc_soft'], 'side': 'R'}
  for _ in range(40):
    assert LongitudinalPlanner.update_pre_turn(h, _HOST_SM) == -1.5
  assert len(lines) == 1 and lines[0]['events'] == ['lc_soft']
  h.pre_turn.dbg = {'state': 'armed', 'events': ['passed'], 'side': 'R'}
  LongitudinalPlanner.update_pre_turn(h, _HOST_SM)
  assert len(lines) == 2  # any other event still logs


def test_manual_approach_does_not_count_as_a_slowdown():
  """while openpilot does not drive no cap is held, and the junction is not marked as braked for (which would forget the
  episode once it is passed)"""
  for active in (True, False):
    sm, ptp, y, v = FakeSM(), P.PreTurnPlanner(), 0., 30 * MPH
    sm.msgs['carControl'].longActive = active
    braked = False
    for k in range(240):
      t = 100. + k * .05
      if k % 2 == 0:
        sm.map_fix(t, 0., y, v, 200.)
      sm.car(t, v, True)
      cap = ptp.update(sm, 0.)
      assert active or cap is None
      braked |= ptp.rule.ep is not None and ptp.rule.ep.braked_tgt
      y += v * .05
    assert braked == active
