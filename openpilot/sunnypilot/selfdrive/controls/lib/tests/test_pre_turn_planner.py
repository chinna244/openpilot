"""The pre-turn slowdown through the whole host planner (LongitudinalPlanner.update): the cap reaches the published plan,
only lowers it, and is logged in longitudinalPlanSP.zoompilot."""
import itertools
from collections import defaultdict

from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from opendbc.car.structs import car
from openpilot.cereal import custom, log, messaging
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.sunnypilot.mapd.live_map_data import turn_map as TM

MPH = 0.44704
LAT0, LON0 = 42.97, -87.88


def ll(y):
  return LAT0 + y / 111195., LON0


class SM(dict):
  valid = alive = defaultdict(lambda: True)

  def __init__(self, msgs, mono):
    super().__init__(msgs)
    self.logMonoTime = mono

  def all_checks(self, service_list=None):
    return True


class CapturePM:
  def __init__(self):
    self.sent = {}

  def send(self, name, msg):
    self.sent[name] = msg


def run(blink: bool, secs: float = 20., v0: float = 30 * MPH, junction_y: float = 220., road: str = 'residential', engage_y: float = -1.):
  CP = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.HONDA_CIVIC)
  CP.openpilotLongitudinalControl = True
  planner = LongitudinalPlanner(CP, CP_SP, init_v=v0)
  v, y, mono, rows = v0, 0., defaultdict(int), []
  fix = messaging.new_message(TM.SERVICE).customReserved12
  for i in range(int(secs / DT_MDL)):
    t_ns = int((100. + i * DT_MDL) * 1e9)
    mono['modelV2'] = t_ns
    if i % 2 == 0:  # the 10 Hz map, one per GPS fix
      msg = messaging.new_message(TM.SERVICE)
      m = msg.customReserved12
      m.fixMonoTime = t_ns
      m.latitude, m.longitude = ll(y)
      m.bearingDeg, m.speed, m.horizontalAccuracy = 0., v, 3.
      d = junction_y - y
      js = [{'d': d, 'pos': ll(junction_y), 'branches': [{'angle': 90., 'hw': 'residential', 'enter': True, 'lanes': 0, 'oneway': False}]}]
      TM.fill(m, {'hw': road, 'oneway': False, 'lanes': 2}, False, js if d > -5 else [])
      fix = messaging.log_from_bytes(msg.to_bytes()).customReserved12
      mono[TM.SERVICE] = t_ns
    cs = car.CarState(vEgo=v, aEgo=0., standstill=v < .01, vCruise=float(v0 * CV.MS_TO_KPH), vCruiseCluster=float(v0 * CV.MS_TO_KPH),
                      rightBlinker=blink)
    engaged = y >= engage_y
    cs.cruiseState.enabled = engaged
    model = log.ModelDataV2()
    model.init('leadsV3', 3)  # modeld always fills three; upstream's MPC reads the first two
    model.action.desiredAcceleration = 0.
    sm = SM({'radarState': log.RadarState(), 'modelV2': model, 'carState': cs,
             'controlsState': log.ControlsState(longControlState=LongCtrlState.pid),
             'selfdriveState': log.SelfdriveState(), 'vehicleParameters': log.VehicleParameters(),
             'carControl': car.CarControl(enabled=engaged, longActive=engaged), 'carStateSP': custom.CarStateSP(), 'liveMapDataSP': custom.LiveMapDataSP(),
             'gpsLocation': log.GpsLocationData(), 'gpsLocationExternal': log.GpsLocationData(),
             'customReserved11': messaging.new_message('customReserved11').customReserved11, TM.SERVICE: fix}, mono)
    planner.update(sm)
    a = float(planner.a_target_published)
    rows.append((y, v, a, planner.pre_turn.cap if planner.pre_turn is not None else None))
    v = max(v + a * DT_MDL, 0.)
    y += v * DT_MDL
  return planner, rows


def speed_at(rows, y):
  return next(v for yy, v, _, _ in rows if yy >= y)


def test_cap_slows_the_plan_into_a_signalled_turn():
  planner, rows = run(blink=True)
  assert planner.pre_turn is not None and not planner.pre_turn_error_logged  # it ran, no error disabled it
  caps = [(a, c) for y, _, a, c in rows if c is not None and y < 220.]
  assert caps, "no cap before the junction"
  assert all(a <= c + 1e-6 for a, c in caps)  # the published plan never above the cap
  assert min(c for _, c in caps) >= -1.5 - 1e-6
  _, base = run(blink=False)
  assert speed_at(rows, 220.) < speed_at(base, 220.) - 4 * MPH
  assert speed_at(rows, 220.) < 20 * MPH


def test_without_blinker_the_plan_is_untouched():
  planner, rows = run(blink=False)
  assert all(c is None for *_, c in rows)
  assert planner.pre_turn is not None and not planner.pre_turn_error_logged


def test_cap_is_logged():
  planner, rows = run(blink=True, secs=14.)
  assert rows[-1][3] is not None  # braking at the end of the run
  pm = CapturePM()
  planner.publish_longitudinal_plan_sp(SM({'carState': car.CarState(), 'controlsState': log.ControlsState()}, defaultdict(int)), pm)
  zp = pm.sent['longitudinalPlanSP'].longitudinalPlanSP.zoompilot
  assert zp.preTurnActive and zp.preTurnState == 'armed'
  assert abs(zp.preTurnAccel - planner.pre_turn.cap) < 1e-4 and zp.preTurnAccel < 0.
  assert 0. < zp.preTurnDistance < 220.


def test_engaging_under_an_active_rule_ramps_in():
  """blinker held while driving manually toward the turn, then engaged 70 m before it: the cap starts from the plan (JERK_ON),
  no brake step on the first engaged frame"""
  _, rows = run(blink=True, engage_y=150.)
  i = next(k for k, r in enumerate(rows) if r[0] >= 150.)
  assert all(c is None for *_, c in rows[:i])  # nothing while not engaged
  steps = [rows[k][2] - rows[k - 1][2] for k in range(i, min(i + 40, len(rows)))]
  assert min(steps) >= -1.5 * DT_MDL - 1e-3, min(steps)  # JERK_ON 1.5 m/s^3
  assert any(c is not None for *_, c in rows[i:])  # and it does brake once engaged


def test_device_log_one_line_per_change(monkeypatch):
  """2026-12-18: a cloudlog 'pre_turn' line per state/braking change or rule event, never per frame"""
  from openpilot.selfdrive.controls.lib import longitudinal_planner as LP
  lines = []
  monkeypatch.setattr(LP.cloudlog, 'event', lambda name, **kw: lines.append(kw) if name == 'pre_turn' else None)
  planner, rows = run(blink=True)
  assert planner.pre_turn is not None and not planner.pre_turn_error_logged
  assert 0 < len(lines) < 20 < len(rows)  # 20 s at 20 Hz: a handful of lines
  assert any(kw['braking'] and kw['state'] == 'armed' and kw['side'] == 'R' for kw in lines)
  assert any('arm' in e for kw in lines for e in kw['events'])
  keys = [(kw['state'], kw['braking']) for kw in lines if not kw['events']]
  assert all(a != b for a, b in itertools.pairwise(keys))  # without an event a line is a change
  quiet = []
  monkeypatch.setattr(LP.cloudlog, 'event', lambda name, **kw: quiet.append(kw) if name == 'pre_turn' else None)
  run(blink=False)
  assert len(quiet) <= 1  # idle the whole drive: at most the first line


def test_device_log_error_disables_only_pre_turn(monkeypatch):
  from openpilot.selfdrive.controls.lib import longitudinal_planner as LP
  def boom(name, **kw):
    if name == 'pre_turn':
      raise RuntimeError('log failed')
  monkeypatch.setattr(LP.cloudlog, 'event', boom)
  planner, rows = run(blink=True, secs=3.)
  assert planner.pre_turn is None and planner.pre_turn_error_logged
  assert all(a == a for _, _, a, _ in rows)  # the planner kept publishing
