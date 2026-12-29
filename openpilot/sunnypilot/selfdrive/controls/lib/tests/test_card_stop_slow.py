"""Card stop slowdown (card_stop_slow.py) on a simulated approach: the car follows min(plan, cap), the card reports the stop sign
once per 0.2 s fix."""
import itertools
import os
import math
import random
from types import SimpleNamespace

from openpilot.cereal import messaging
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib import card_stop_slow as C

MPH = 0.44704
NODE_A, NODE_B = (42.97, -87.88), (42.98, -87.88)


class SM(dict):
  def __init__(self):
    super().__init__()
    self.logMonoTime = {}


def drive(v0=26 * MPH, node_m=150., secs=25., plan=0., fix_every=2, card=None, gas_at=None, brake_at=None, active=None,
          enabled=True, follow=True, fix_lead_ns=0, model=1.):
  """closed loop: v' = min(plan, cap). card(i, d) -> (matched, distance or -1) or None for no new fix; returns rows
  (i, d, v, cap). model(t, d) or a number: the model's 10 s path over the speed held (1: it does not slow)"""
  cs = C.CardStopSlow()
  sm = SM()
  v, x, rows = v0, 0., []
  for i in range(int(secs / DT_MDL)):
    now = int((100. + i * DT_MDL) * 1e9)
    sm.logMonoTime['modelV2'] = now
    d = node_m - x
    ans = (True, d if d >= -5 else -1.) if card is None else card(i, d)
    if i % fix_every == 0 and ans is not None:
      msg = messaging.new_message('customReserved12')
      m = msg.customReserved12
      m.fixMonoTime, m.cardMatched, m.cardStopDistance = now + fix_lead_ns, ans[0], ans[1]
      if ans[1] >= 0.:
        m.cardStopLatitude, m.cardStopLongitude = ans[2] if len(ans) > 2 else NODE_A
      sm['customReserved12'] = m
      sm.logMonoTime['customReserved12'] = now
    sm['carState'] = SimpleNamespace(vEgo=v)
    t = i * DT_MDL
    path = (model(t, d) if callable(model) else model) * 10. * v
    sm['modelV2'] = SimpleNamespace(position=SimpleNamespace(x=[path * k / 32 for k in range(33)]))
    act = True if active is None else active(t)
    p = plan(t) if callable(plan) else plan
    cap = cs.update(sm, p, enabled=enabled, active=act, gas=gas_at is not None and gas_at[0] <= t < gas_at[1],
                    brake=brake_at is not None and brake_at <= t)
    rows.append((i, d, v, cap, p))
    a = p if cap is None or not follow else min(p, cap)
    v = max(0., v + a * DT_MDL)
    x += v * DT_MDL
  return rows


def v_at(rows, d):
  return min(rows, key=lambda r: abs(r[1] - d))[2]


def first_brake_m(rows):
  return next((r[1] for r in rows if r[3] is not None and r[3] < -0.05), None)


def test_reaches_target_by_target_m_and_holds_to_node():
  rows = drive()
  assert v_at(rows, C.TARGET_M) <= C.V_TARGET + 1.0 * MPH
  assert all(r[2] <= C.V_TARGET + 1.0 * MPH for r in rows if 0. <= r[1] <= C.TARGET_M)
  # late, not from the look-ahead's start: 26 mph starts braking about 65 m out
  assert 55. < first_brake_m(rows) < 80.


def test_never_harder_than_a_max_and_jerk_limited():
  for v0 in (20, 26, 30, 32.9):
    rows = drive(v0=v0 * MPH)
    caps = [r[3] for r in rows if r[3] is not None]
    assert min(caps) >= -C.A_MAX - 1e-6
    # falls no faster than JERK_ON, rises no faster than JERK_OFF (from the plan, 0)
    prev = 0.
    for r in rows:
      c = 0. if r[3] is None else min(r[3], 0.)
      assert c - prev >= -C.JERK_ON * DT_MDL - 1e-6
      assert c - prev <= C.JERK_OFF * DT_MDL + 1e-6
      prev = c


def test_speed_gate():
  rows = drive(v0=34 * MPH)
  assert all(r[3] is None or r[3] >= 0. for r in rows)  # never brakes
  rows = drive(v0=32 * MPH)
  assert first_brake_m(rows) is not None


def test_over_the_gate_it_slows_only_with_the_model():
  for v0 in (33.5, 36, 39.5):
    assert first_brake_m(drive(v0=v0 * MPH)) is None  # the model holds its speed: a wrong sign (route 86)
    assert first_brake_m(drive(v0=v0 * MPH, model=.81)) is None
    rows = drive(v0=v0 * MPH, model=lambda t, d: .65 if d < 120. else .95)  # route 8c: slowing from about 120 m
    assert 60. < first_brake_m(rows) < 121.
    # at A_MAX from 115 m (0.5 s of ramp-in): under 36 mph the target, from 39.5 mph about 22 mph
    assert v_at(rows, C.TARGET_M) <= max(C.V_TARGET, math.sqrt(max((v0 * MPH) ** 2 - 2 * C.A_MAX * 75., 0.))) + 1.5 * MPH
    assert min(r[3] for r in rows if r[3] is not None) >= -C.A_MAX - 1e-6
  assert first_brake_m(drive(v0=40.5 * MPH, model=.5)) is None


def test_over_the_gate_gas_brake_or_disengage_end_the_wait():
  def slows(t, d):
    return .6 if t > 3. else 1.

  assert first_brake_m(drive(v0=36 * MPH, model=slows)) is not None
  assert first_brake_m(drive(v0=36 * MPH, model=slows, gas_at=(1., 1.5))) is None
  assert first_brake_m(drive(v0=36 * MPH, model=slows, brake_at=1.)) is None
  assert first_brake_m(drive(v0=36 * MPH, model=slows, active=lambda t: not 1. <= t < 1.5)) is None


def test_fuzz_over_the_gate():
  # whatever the model, gas and card do: no brake without the model having slowed, never over A_MAX, none at 40 mph and up
  rng = random.Random(8)
  for _ in range(300):
    v0, agree, gas = rng.uniform(33.1, 44.) * MPH, rng.uniform(0., 9.), rng.uniform(0., 12.)
    rows = drive(v0=v0, secs=14., node_m=rng.uniform(60., 150.), fix_every=rng.choice((2, 4, 20)),
                 model=lambda t, d, agree=agree: .6 if t >= agree else rng.uniform(.8, 1.2),
                 gas_at=(gas, gas + .5) if rng.random() < .5 else None)
    first = next((r[0] * DT_MDL for r in rows if r[3] is not None), None)
    assert first is None or (first >= agree - 1e-6 and v0 < C.ARM_MODEL_MAX_V)
    assert all(r[3] is None or r[3] >= -C.A_MAX - 1e-6 for r in rows)


def test_over_the_gate_an_invalid_model_path_never_arms():
  assert first_brake_m(drive(v0=36 * MPH, model=float('nan'))) is None


def test_gate_is_at_first_sight_only():
  # armed under the gate, the car speeding up past it afterwards (cap not followed) is still slowed
  cs = C.CardStopSlow()
  sm = SM()
  v = 30 * MPH
  out = []
  for i in range(60):
    now = int((100. + i * DT_MDL) * 1e9)
    sm.logMonoTime['modelV2'] = now
    if i % 2 == 0:
      m = messaging.new_message('customReserved12').customReserved12
      m.fixMonoTime, m.cardMatched, m.cardStopDistance = now, True, 120. - i * 1.5
      m.cardStopLatitude, m.cardStopLongitude = NODE_A
      sm['customReserved12'], sm.logMonoTime['customReserved12'] = m, now
    sm['carState'] = SimpleNamespace(vEgo=v)
    out.append(cs.update(sm, 0., enabled=True, active=True, gas=False, brake=False))
    v = 36 * MPH if i * DT_MDL >= 0.6 else v  # the sign is taken after NEW_NS, still under the gate
  assert min(c for c in out if c is not None) < -1.


def test_gas_ends_it_for_that_sign_only():
  rows = drive(gas_at=(3.0, 3.5))  # pressed before braking would start
  assert first_brake_m(rows) is None
  # a GPS jump (the same sign 20 m off) does not bring it back
  rows = drive(gas_at=(5.0, 5.3), card=lambda i, d: (True, d + 20. if i == int(6. / DT_MDL) else d))
  assert first_brake_m([r for r in rows if r[0] * DT_MDL >= 5.3]) is None
  # the next sign (another node) arms again, even when the card jumps to it before this node is reached (lateral offset)
  rows = drive(gas_at=(1.0, 1.5), node_m=100., secs=30., card=lambda i, d: (True, d) if d > 3. else (True, d + 150., NODE_B))
  assert first_brake_m([r for r in rows if r[1] < 3.]) is not None


def test_brake_and_disengage_end_it_without_rearm():
  rows = drive(brake_at=8.0)  # mid-braking: eased off (never harder again), then gone for good
  after = [r[3] for r in rows if r[0] * DT_MDL >= 8.0]
  assert after[0] is not None and after[0] < -0.5
  ease = int(C.A_MAX / C.JERK_OFF / DT_MDL) + 2
  assert all(c is None for c in after[ease:])
  assert all(b is None or (a is not None and b >= a) for a, b in itertools.pairwise(after))
  rows = drive(active=lambda t: not 6.0 <= t < 7.0)  # disengaged a moment mid-approach
  assert not [r for r in rows if r[0] * DT_MDL >= 6.0 and r[3] is not None and r[3] < -0.05]


LOST_I = int(8. / DT_MDL)


def test_released_smoothly_when_card_lost():
  def card(i, d):
    return (True, d) if i < LOST_I else None  # no fixes after 8 s (braking from ~7 s)
  rows = drive(card=card, follow=False, secs=15.)
  caps = [r[3] for r in rows]
  i_last = max(i for i, c in enumerate(caps) if c is not None)
  lost_at = LOST_I + int(C.LAPSE_NS / 1e9 / DT_MDL)  # braking: fixes may lapse LAPSE_NS
  assert i_last > lost_at  # eased off, not dropped
  assert i_last < lost_at + int(C.A_MAX / C.JERK_OFF / DT_MDL) + 3


def test_one_no_stop_fix_does_not_release():
  def card(i, d):
    return (True, -1.) if i == int(8. / DT_MDL) else (True, d)  # mid-braking
  a = drive(follow=False, secs=12.)
  b = drive(card=card, follow=False, secs=12.)
  assert [r[3] for r in a] == [r[3] for r in b]


def test_unmatched_fixes_never_arm():
  rows = drive(card=lambda i, d: (False, d))
  assert all(r[3] is None for r in rows)


def test_disabled_never_caps():
  assert all(r[3] is None for r in drive(enabled=False))


def test_released_after_node():
  rows = drive(secs=30., plan=0.)
  past = [r for r in rows if r[1] < -1.]
  assert past and past[-1][3] is None
  # a plan pulling away: free once the node is passed, not held to V_TARGET to PASSED_M
  rows = drive(secs=20., plan=0.5)
  assert all(r[3] is None or r[3] >= 0.5 for r in rows if -8. < r[1] < -3.)


def test_held_to_node_while_the_plan_accelerates():
  rows = drive(plan=0.5)
  assert all(r[2] <= C.V_TARGET + 1.2 * MPH for r in rows if 0. <= r[1] <= C.TARGET_M)


def test_no_cap_while_stopped():
  rows = drive(v0=0., secs=5.)
  assert all(r[3] is None or r[3] >= 0. for r in rows)


# ---------- through the whole host planner (LongitudinalPlanner.update)
def run_planner(vfs_on: bool, secs: float = 14., v0: float = 26 * MPH, node_y: float = 150.):
  from collections import defaultdict
  from opendbc.car.honda.interface import CarInterface
  from opendbc.car.honda.values import CAR
  from opendbc.car.structs import car
  from openpilot.cereal import custom, log
  from openpilot.common.constants import CV
  from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

  class PSM(dict):
    valid = alive = defaultdict(lambda: True)

    def __init__(self, msgs, mono):
      super().__init__(msgs)
      self.logMonoTime = mono

    def all_checks(self, service_list=None):
      return True

  CP = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.HONDA_CIVIC)
  CP.openpilotLongitudinalControl = True
  planner = LongitudinalPlanner(CP, CP_SP, init_v=v0)
  v, y, mono, rows = v0, 0., defaultdict(int), []
  fix = messaging.new_message('customReserved12').customReserved12
  for i in range(int(secs / DT_MDL)):
    planner.vision_force_stop.enabled = vfs_on  # params None: the toggle as set
    t_ns = int((100. + i * DT_MDL) * 1e9)
    mono['modelV2'] = t_ns
    if i % 2 == 0:
      msg = messaging.new_message('customReserved12')
      m = msg.customReserved12
      m.fixMonoTime, m.cardMatched, m.cardStopDistance = t_ns, True, node_y - y
      m.cardStopLatitude, m.cardStopLongitude = NODE_A
      fix = messaging.log_from_bytes(msg.to_bytes()).customReserved12
      mono['customReserved12'] = t_ns
    cs = car.CarState(vEgo=v, aEgo=0., standstill=v < .01, vCruise=float(v0 * CV.MS_TO_KPH), vCruiseCluster=float(v0 * CV.MS_TO_KPH))
    cs.cruiseState.enabled = True
    model = log.ModelDataV2()
    model.init('leadsV3', 3)
    model.action.desiredAcceleration = 0.
    sm = PSM({'radarState': log.RadarState(), 'modelV2': model, 'carState': cs,
              'controlsState': log.ControlsState(longControlState=LongCtrlState.pid),
              'selfdriveState': log.SelfdriveState(), 'vehicleParameters': log.VehicleParameters(),
              'carControl': car.CarControl(enabled=True, longActive=True), 'carStateSP': custom.CarStateSP(),
              'liveMapDataSP': custom.LiveMapDataSP(), 'gpsLocation': log.GpsLocationData(), 'gpsLocationExternal': log.GpsLocationData(),
              'customReserved11': messaging.new_message('customReserved11').customReserved11, 'customReserved12': fix}, mono)
    planner.update(sm)
    a = float(planner.a_target_published)
    cap = planner.card_stop_slow.out if planner.card_stop_slow is not None else None
    rows.append((i, node_y - y, v, cap, a))  # drive()'s layout, plus the published accel
    v = max(v + a * DT_MDL, 0.)
    y += v * DT_MDL
  return planner, rows


def test_planner_publishes_the_cap():
  planner, rows = run_planner(vfs_on=True)
  assert planner.card_stop_slow is not None  # ran, no error disabled it
  caps = [(a, c) for _, _, _, c, a in rows if c is not None]
  assert caps and all(a <= c + 1e-6 for a, c in caps)
  assert v_at(rows, C.TARGET_M) <= C.V_TARGET + 1.2 * MPH
  _, base = run_planner(vfs_on=False)
  assert all(r[3] is None for r in base)
  assert v_at(base, C.TARGET_M) > 24 * MPH  # without it the plan holds the set speed


def test_no_hold_pulling_away_from_a_stop():
  """stopped 25 m short of the node (as routes 0b, 2d, 30), then pulling away at 2 m/s^2 (past 18 mph before the node): never braked in the intersection"""
  cs = C.CardStopSlow()
  sm = SM()
  v, x, caps = 0., 0., []
  for i in range(int(12. / DT_MDL)):
    now = int((100. + i * DT_MDL) * 1e9)
    sm.logMonoTime['modelV2'] = now
    if i % 2 == 0:
      m = messaging.new_message('customReserved12').customReserved12
      m.fixMonoTime, m.cardMatched, m.cardStopDistance = now, True, 25. - x
      m.cardStopLatitude, m.cardStopLongitude = NODE_A
      sm['customReserved12'], sm.logMonoTime['customReserved12'] = m, now
    sm['carState'] = SimpleNamespace(vEgo=v)
    cap = cs.update(sm, 2.0, enabled=True, active=True, gas=False, brake=False)
    caps.append(cap)
    if i * DT_MDL >= 2.:
      v += 2.0 * DT_MDL
      x += v * DT_MDL
  assert v > C.V_TARGET + 2 * MPH
  assert all(c is None or c >= 2.0 for c in caps)


def brake_episodes(rows):
  """per run: how many times the cap started braking the car from released (the commanded min(plan, cap) not braking): a
  release then re-brake for the same sign counts 2; another source braking harder in between is not a release"""
  n, released = 0, True
  for r in rows:
    a = r[4] if r[3] is None else min(r[4], r[3])
    cap_brakes = r[3] is not None and r[3] < r[4] - 0.05 and r[3] < -0.05
    if cap_brakes and released:
      n += 1
    released = a >= -0.05
  return n


def test_review_lapse_at_1hz_does_not_rebrake():
  # Jetson 1 Hz GPS: two fixes without the sign mid-brake end it for good
  def card(i, d):
    return (True, -1.) if int(7. / DT_MDL) <= i < int(9. / DT_MDL) else (True, d)
  rows = drive(v0=28 * MPH, fix_every=20, card=card)
  assert brake_episodes(rows) == 1


def test_review_harder_source_then_no_rebrake():
  # another source brakes harder for 1 s mid-slowdown: the cap keeps braking lighter, never lets go and comes back
  rows = drive(v0=28 * MPH, plan=lambda t: -2.5 if 6. <= t < 7. else 0.)
  started = next(i for i, r in enumerate(rows) if r[3] is not None and r[3] < -0.3)
  assert all(r[3] is not None for r in rows[started:] if r[1] > 0.)
  assert brake_episodes(rows) == 1


def test_review_fix_stamped_after_the_frame_is_kept():
  rows = drive(fix_lead_ns=1_000_000)
  assert first_brake_m(rows) is not None


def test_fuzz_one_brake_per_sign():
  """invariant: per sign at most one braking episode, never harder than A_MAX, never a step; over random fix rates, dropped
  fixes, GPS jumps, distance noise, plan dips and short gas taps"""
  import random
  rnd = random.Random(7)
  for _ in range(int(os.environ.get('FUZZ_RUNS', '300'))):
    drops = {rnd.randrange(400) for _ in range(rnd.randrange(0, 40))}
    jumps = {rnd.randrange(400): rnd.uniform(-25, 25) for _ in range(rnd.randrange(0, 4))}
    noise = rnd.uniform(0, 4)
    dip = rnd.uniform(0, 20)
    def card(i, d, drops=drops, jumps=jumps, noise=noise):
      if i in drops:
        return rnd.choice([None, (True, -1.), (False, d), (True, rnd.uniform(3, 60), NODE_B)])
      return (True, max(0., d + jumps.get(i, 0.) + rnd.uniform(-noise, noise))) if d > -5 else (True, -1.)
    rows = drive(v0=rnd.uniform(15, 32.9) * MPH, node_m=rnd.uniform(90, 150), secs=20., fix_every=rnd.choice([2, 4, 20]),
                 card=card, plan=lambda t, dip=dip: -2.0 if dip <= t < dip + rnd.uniform(0, 1.5) else 0.)
    assert brake_episodes(rows) <= 1
    caps = [r[3] for r in rows if r[3] is not None]
    assert not caps or min(caps) >= -C.A_MAX - 1e-6


# ---------- the card as card_map.stop_ahead reports it: straight-line distance from a fix LAT_M beside the node's line, the
# node only while ahead, then straight to the next sign or -1 (re-review 2026-12-11)
LAT_M = 3.0


def real_card(signs, x):
  """signs: [(along m, node)]; x: the car's along position"""
  for along, node in signs:
    if 0. < along - x <= 150.:
      return (True, math.hypot(along - x, LAT_M), node)
  return (True, -1.)


def drive_real(signs, v0=26 * MPH, secs=30., fix_every=2, plan=0., stop_at=None, gas_at=None):
  """closed loop with the real card geometry; stop_at: (along m, hold s) the car is brought to a stop there (VFS / model)"""
  cs = C.CardStopSlow()
  sm = SM()
  v, x, rows, held = v0, 0., [], 0.
  for i in range(int(secs / DT_MDL)):
    now = int((100. + i * DT_MDL) * 1e9)
    t = i * DT_MDL
    sm.logMonoTime['modelV2'] = now
    if i % fix_every == 0:
      ans = real_card(signs, x)
      m = messaging.new_message('customReserved12').customReserved12
      m.fixMonoTime, m.cardMatched, m.cardStopDistance = now, ans[0], ans[1]
      if ans[1] >= 0.:
        m.cardStopLatitude, m.cardStopLongitude = ans[2]
      sm['customReserved12'], sm.logMonoTime['customReserved12'] = m, now
    sm['carState'] = SimpleNamespace(vEgo=v)
    gas = gas_at is not None and gas_at[0] <= t < gas_at[1]
    cap = cs.update(sm, plan, enabled=True, active=True, gas=gas, brake=False)
    rows.append((i, x, v, cap, plan))
    a = plan if cap is None else min(plan, cap)
    if stop_at is not None and stop_at[0] - 30. <= x and held < stop_at[1] and (x < stop_at[0] or v == 0.):
      a = min(a, -v * v / (2 * max(stop_at[0] - x, 0.5)))  # the stop itself
      if v < 0.3 or x >= stop_at[0] - 0.5:
        v, a, held = 0., 0., held + DT_MDL
    elif stop_at is not None and held >= stop_at[1] and x < stop_at[0] + 30.:
      a = max(a, 1.5) if cap is None or cap >= 1.5 else min(1.5, cap)  # pulling away
    v = max(0., v + a * DT_MDL)
    x += v * DT_MDL
  return rows


def v_at_x(rows, x):
  return min(rows, key=lambda r: abs(r[1] - x))[2]


def test_real_card_next_sign_is_its_own():
  # stop at sign A (VFS, 20 m short of its node), pull away; sign B 110 m later is slowed for: 18 mph by 40 m before it
  for fe in (2, 20):
    rows = drive_real([(150., NODE_A), (260., NODE_B)], stop_at=(130., 2.), fix_every=fe, secs=40.)
    assert v_at_x(rows, 220.) <= C.V_TARGET + 1.5 * MPH, fe


def test_real_card_no_hold_between_signs():
  # a sign the car does not stop at, then another 120 m on: no hold at 18 mph over the stretch between them (late start again)
  rows = drive_real([(150., NODE_A), (270., NODE_B)], v0=26 * MPH, plan=0.5, secs=30.)
  between = [r for r in rows if 160. <= r[1] <= 200.]
  assert max(r[2] for r in between) > C.V_TARGET + 2 * MPH
  assert v_at_x(rows, 230.) <= C.V_TARGET + 2.5 * MPH  # the plan accelerating: the ramp-in and the second fix lag a little


def test_real_card_gps_jump_back_after_node_no_rearm():
  # gas through sign A, then a fix 16 m back reports A ahead again: never braked after the node
  sm, cs = SM(), C.CardStopSlow()
  v, x = 30 * MPH, 0.
  caps = []
  for i in range(int(12. / DT_MDL)):
    now = int((100. + i * DT_MDL) * 1e9)
    sm.logMonoTime['modelV2'] = now
    if i % 2 == 0:
      xr = x - 16. if 150. < x < 160. else x
      ans = real_card([(150., NODE_A)], xr)
      m = messaging.new_message('customReserved12').customReserved12
      m.fixMonoTime, m.cardMatched, m.cardStopDistance = now, ans[0], ans[1]
      if ans[1] >= 0.:
        m.cardStopLatitude, m.cardStopLongitude = ans[2]
      sm['customReserved12'], sm.logMonoTime['customReserved12'] = m, now
    sm['carState'] = SimpleNamespace(vEgo=v)
    cap = cs.update(sm, 0., enabled=True, active=True, gas=x < 149., brake=False)
    caps.append((x, cap))
    x += v * DT_MDL
  assert all(c is None or c >= 0. for xx, c in caps if xx > 150.)


def test_queue_stop_far_out_does_not_end_it():
  # stopped in a queue 100 m before the node, then rolling on at 26 mph: still slowed for the sign
  rows = drive_real([(200., NODE_A)], stop_at=(100., 3.), secs=30.)
  assert min(r[2] for r in rows if 90. < r[1] < 101.) == 0.  # it did stop there
  assert v_at_x(rows, 160.) <= C.V_TARGET + 1.5 * MPH


def test_one_missing_fix_at_1hz_does_not_end_it():
  def card(i, d):
    return None if i == int(8. / DT_MDL) else (True, d)  # one 1 Hz fix lost mid-brake: a 2 s gap
  rows = drive(v0=28 * MPH, fix_every=20, card=card)
  assert brake_episodes(rows) == 1
  assert v_at(rows, C.TARGET_M) <= C.V_TARGET + 1.5 * MPH


def test_same_node_on_the_way_back_arms_again():
  # gas through all-way stop A (finished), 400 m on, then back toward the same node (the way home): slowed again
  def card(i, d):
    t = i * DT_MDL
    if t < 20.:
      return (True, d) if d > 3. else (True, -1.)
    return (True, max(0., d + 400.), NODE_A) if t < 21. else (True, max(0., 150. - (t - 21.) * 11.6), NODE_A)
  rows = drive(gas_at=(0.5, 1.0), node_m=150., secs=34., card=card, follow=False)
  assert first_brake_m([r for r in rows if r[0] * DT_MDL < 20.]) is None
  assert any(r[3] is not None and r[3] < -0.3 for r in rows if r[0] * DT_MDL > 21.)


def run_seq(fixes, v_of, secs, gas_of=lambda t: False, plan=0., fix_every=2):
  """open loop: fixes(t, x) -> (matched, d[, node]) or None each 0.1 s; v_of(t) the car's speed; returns [(t, x, cap)]"""
  sm, cs = SM(), C.CardStopSlow()
  x, out = 0., []
  for i in range(int(secs / DT_MDL)):
    t, now = i * DT_MDL, int((100. + i * DT_MDL) * 1e9)
    sm.logMonoTime['modelV2'] = now
    if i % fix_every == 0:
      ans = fixes(t, x)
      if ans is not None:
        m = messaging.new_message('customReserved12').customReserved12
        m.fixMonoTime, m.cardMatched, m.cardStopDistance = now, ans[0], ans[1]
        if ans[1] >= 0.:
          m.cardStopLatitude, m.cardStopLongitude = ans[2] if len(ans) > 2 else NODE_A
        sm['customReserved12'], sm.logMonoTime['customReserved12'] = m, now
    v = v_of(t)
    sm['carState'] = SimpleNamespace(vEgo=v)
    out.append((t, x, cs.update(sm, plan, enabled=True, active=True, gas=gas_of(t), brake=False)))
    x += v * DT_MDL
  return out


def test_long_lapse_mid_brake_then_back_no_rebrake():
  # braking, then 4 s with no answer (over LAPSE_NS), then the same sign again: ended for good
  def fixes(t, x):
    return None if 6.5 <= t < 10.5 else ((True, 150. - x) if x < 147. else (True, -1.))
  out = run_seq(fixes, lambda t: 28 * MPH, 13.)
  assert any(c is not None and c < -0.3 for t, x, c in out if t < 6.5)
  assert all(c is None or c >= -0.05 or t < 10.5 + C.A_MAX / C.JERK_OFF for t, x, c in out if t >= 10.5)


def test_jump_back_to_a_finished_sign_after_the_next_one_showed():
  # gas through A (finished); past it the card shows B; then one fix jumps back and shows A ahead: never braked for A again
  def fixes(t, x):
    if 152. <= x < 155.:
      return (True, 13., NODE_A)  # the jump back
    return (True, 150. - x, NODE_A) if x < 147. else (True, 290. - x, NODE_B)
  out = run_seq(fixes, lambda t: 30 * MPH, 14., gas_of=lambda t: t < 4.)
  assert out[-1][1] > 170.  # the jump was reached
  assert all(c is None or c >= -0.05 for t, x, c in out if 148. < x < 170.)


def test_jump_back_to_a_passed_sign_not_stopped_at():
  # A slowed for, then passed at 21 mph (no stop, no gas; the card already on B 3 m before A); a jump back shows A ahead:
  # no brake for A
  def fixes(t, x):
    if 158. <= x < 170.:  # a jump back lasting 1.2 s
      return (True, 13., NODE_A)
    return (True, 150. - x, NODE_A) if x < 147. else (True, 400. - x, NODE_B)
  v = lambda t: 21 * MPH if t > 3. else 30 * MPH  # noqa: E731
  out = run_seq(fixes, v, 19.)
  assert any(c is not None and c < -0.3 for t, x, c in out if x < 147.)  # it was slowing for A
  assert out[-1][1] > 175.
  # A's hold eases off from the switch at 147 m and never brakes harder again
  after = [c for t, x, c in out if 147. <= x < 175.]
  assert all(b is None or (a is not None and b >= a - 1e-9) for a, b in itertools.pairwise(after))


def test_stray_fix_naming_a_finished_sign_keeps_the_next_one():
  # A passed; B 150 m on; one fix jumps back and names A 10 m ahead: B still gets its whole slowdown (third review)
  def fixes(t, x):
    if 170. <= x < 172.:
      return (True, 10., NODE_A)
    return (True, 150. - x, NODE_A) if x < 147. else (True, 300. - x, NODE_B)
  out = run_seq(fixes, lambda t: 26 * MPH, 28., gas_of=lambda t: t < 1.)
  assert out[-1][1] > 300.
  assert min(c for t, x, c in out if 200. < x < 300. and c is not None) <= -1.4


def test_one_fix_jumping_into_the_hold_zone_does_not_brake():
  def fixes(t, x):
    return (True, 30.) if 3.0 <= t < 3.1 else ((True, 150. - x) if x < 147. else (True, -1.))
  out = run_seq(fixes, lambda t: 26 * MPH, 4.5)
  assert all(c is None for t, x, c in out if t < 4.5 and 150. - x > 80.)


def test_one_stray_fix_naming_a_new_sign_does_not_take_over():
  # braking for A; one fix names an unseen node B 10 m ahead (a cross-street match): A's slowdown goes on, one brake
  rows = drive(v0=28 * MPH, card=lambda i, d: (True, 10., NODE_B) if i == int(7.5 / DT_MDL) else (True, d))
  assert brake_episodes(rows) == 1
  # two in a row (0.1 s): still not a new sign (NEW_NS)
  stray = range(int(7.5 / DT_MDL), int(7.5 / DT_MDL) + 4)
  rows = drive(v0=28 * MPH, card=lambda i, d: (True, 10., NODE_B) if i in stray else (True, d))
  assert brake_episodes(rows) == 1
  assert v_at(rows, C.TARGET_M) <= C.V_TARGET + 1.5 * MPH


def test_hold_braking_then_a_confirmed_correction_outward_no_rebrake():
  # the card first puts the sign 30 m ahead (hold zone: brakes), then for good 80 m farther: it brakes on, never releases
  # and brakes again
  rows = drive(v0=26 * MPH, node_m=30., secs=14., card=lambda i, d: (True, d if i * DT_MDL < 1.5 else d + 80.))
  assert any(r[3] is not None and r[3] < -0.3 for r in rows if r[0] * DT_MDL < 1.5)
  assert brake_episodes(rows) == 1


def test_card_changing_its_mind_does_not_bring_a_sign_back():
  # the card names A, then B for 1.5 s (taken over: A finished), then A again: A is not slowed for a second time
  def fixes(t, x):
    return (True, 120., NODE_B) if 5. <= t < 6.5 else (True, 150. - x, NODE_A)
  out = run_seq(fixes, lambda t: 28 * MPH, 10.)
  assert all(c is None or c >= -0.05 for t, x, c in out if t > 6.)


def test_1hz_jump_then_missing_fix_then_agreeing_keeps_the_slowdown():
  # 1 Hz, braking from ~69 m (t 6.9): the fix at 8 s corrects the sign 20 m farther (stays), 9 s is missing, 10 s agrees:
  # the slowdown goes on (the jumped fix still counts for LAPSE_NS)
  def fixes(t, x):
    if 9. <= t < 9.5:
      return None
    return (True, 150. - x + (20. if t >= 7.5 else 0.))
  out = run_seq(fixes, lambda t: 26 * MPH, 12., fix_every=20)
  assert any(c is not None and c < -0.3 for t, x, c in out if t < 8.)
  assert all(c is not None and c < -0.05 for t, x, c in out if 7.5 < t < 11.5)


def test_new_sign_taken_over_with_unmatched_fixes_between():
  # 1 Hz after A: B, unmatched, B, unmatched ...: B is still taken over and slowed for
  def fixes(t, x):
    if x < 147.:
      return (True, 150. - x, NODE_A)
    return (True, 300. - x, NODE_B) if int(t) % 2 == 0 else (False, -1.)
  out = run_seq(fixes, lambda t: 26 * MPH, 28., fix_every=20, gas_of=lambda t: t < 1.)
  assert any(c is not None and c < -0.3 for t, x, c in out if 200. < x < 300.)


def test_sign_passed_unarmed_arms_on_a_later_pass():
  # A passed at 40 mph (not armed), 400 m driven, then A ahead again at 24 mph: slowed for
  def fixes(t, x):
    if x < 147.:
      return (True, 150. - x, NODE_A)
    if x < 550.:
      return (True, -1.)
    return (True, max(0., 700. - x), NODE_A)
  out = run_seq(fixes, lambda t: 40 * MPH if t < 30. else 24 * MPH, 45.)
  assert out[-1][1] > 680.
  assert any(c is not None and c < -0.3 for t, x, c in out if 550. < x < 700.)
