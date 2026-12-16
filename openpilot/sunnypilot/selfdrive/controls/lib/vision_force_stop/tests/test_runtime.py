import numpy as np
import pytest

from openpilot.cereal import messaging
from opendbc.car.structs import car
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.runtime import VisionForceStop, SERVICES

DT_NS = 50_000_000
DRIVE_ID = 1_000


class FakeParams:
  def __init__(self, enabled=True):
    self.values = {'VisionForceStop': enabled, 'SpeedLimitVision': True}

  def get_bool(self, key):
    return self.values[key]


class FakeSM:
  def __init__(self):
    self.msgs, self.logMonoTime = {}, {}
    self.valid, self.alive, self.seen = {}, {}, {}

  def put(self, name, msg, t):
    self.msgs[name] = getattr(msg, name)
    self.logMonoTime[name] = t
    self.valid[name] = self.alive[name] = self.seen[name] = True

  def __getitem__(self, name):
    return self.msgs[name]


def model_msg(horizon):
  msg = messaging.new_message('modelV2')
  md = msg.modelV2
  md.position.x = np.linspace(0., horizon, 33).tolist()
  md.position.y = [0.] * 33
  md.velocity.x = np.linspace(10., 0., 33).tolist()
  md.orientationRate.z = [0.] * 33
  md.orientationRate.t = ModelConstants.T_IDXS
  return msg


def car_params():
  CP = car.CarParams.new_message()
  CP.openpilotLongitudinalControl = True
  CP.carFingerprint = 'MAZDA_CX5_2022'
  return CP


def frame(sm, t, *, horizon, v_ego, stop_box, gas=False, standstill=False):
  sm.put('modelV2', model_msg(horizon), t)
  cs = messaging.new_message('carState')
  cs.carState.vEgo = v_ego
  cs.carState.canValid = True
  cs.carState.gasPressed = gas
  cs.carState.standstill = standstill
  sm.put('carState', cs, t)
  cc = messaging.new_message('carControl')
  cc.carControl.longActive = not gas  # the gas overrides longitudinal control
  sm.put('carControl', cc, t)
  sm.put('controlsState', messaging.new_message('controlsState'), t)
  ss = messaging.new_message('selfdriveState')
  ss.selfdriveState.enabled = True
  sm.put('selfdriveState', ss, t)
  sm.put('radarState', messaging.new_message('radarState'), t)
  if t % (4 * DT_NS) == 0:  # the reader's sample, every 0.2 s
    msg = messaging.new_message('customReserved11')
    out = msg.customReserved11
    if stop_box:
      out.stopValid = True
      out.stopObservedMonoTime = t
      out.stopFrameId = t // DT_NS
      out.stopImageWidth, out.stopImageHeight = 1344, 760
      out.stopConfidences = [0.8]
      out.stopBoxes = [900, 200, 940, 240]
    sm.put('customReserved11', msg, t)


def run(params, *, horizon=40., stop_box=True, seconds=2.0):
  vfs, sm, CP = VisionForceStop(params), FakeSM(), car_params()
  plans = []
  for i in range(int(seconds / 0.05)):
    t = DRIVE_ID + 2_000_000_000 + i * DT_NS - (DRIVE_ID + 2_000_000_000) % (4 * DT_NS)
    frame(sm, t, horizon=horizon, v_ego=10., stop_box=stop_box)
    plans.append(vfs.sample(sm, CP, now_ns=t, drive_id=DRIVE_ID, follow_seconds=1.45))
  return plans


def test_services_are_the_planner_inputs():
  assert set(SERVICES) <= {'modelV2', 'carState', 'carControl', 'controlsState', 'selfdriveState', 'radarState'}


def test_confirmed_stop_sign_forces_a_stop():
  plans = run(FakeParams())
  assert not plans[0].forcing
  assert plans[-1].forcing
  assert plans[-1].speed_ceiling_mps is not None and plans[-1].speed_ceiling_mps < 10.
  assert plans[-1].obstacle_m is not None and plans[-1].obstacle_m <= 27.


def test_toggle_off_never_plans():
  assert not any(p.forcing or p.speed_ceiling_mps is not None for p in run(FakeParams(enabled=False)))


def test_no_sign_no_stop():
  # the model alone slowing is StarPilot's light path, not ported: no stop without a camera STOP
  assert not any(p.forcing or p.speed_ceiling_mps is not None for p in run(FakeParams(), stop_box=False))


def test_sign_needs_the_model_to_agree():
  # a STOP read while the model's path runs past 50 m (a false STOP on a wheel or a barrel) does nothing
  assert not any(p.forcing for p in run(FakeParams(), horizon=80.))


def test_gas_away_from_a_sign_stop_does_not_rearm():
  vfs, sm, CP = VisionForceStop(FakeParams()), FakeSM(), car_params()
  t = DRIVE_ID + 2_000_000_000 - (DRIVE_ID + 2_000_000_000) % (4 * DT_NS)

  def step(**kw):
    nonlocal t
    t += DT_NS
    frame(sm, t, horizon=kw.pop('horizon', 40.), stop_box=kw.pop('stop_box', True), **kw)
    return vfs.sample(sm, CP, now_ns=t, drive_id=DRIVE_ID, follow_seconds=1.45)

  for _ in range(40):
    step(v_ego=8.)
  assert vfs.plan.forcing
  for _ in range(20):
    plan = step(v_ego=0., standstill=True)
  assert plan.manual_hold  # held at the sign
  for _ in range(10):
    step(v_ego=1., gas=True)  # the driver pulls away on the gas, the sign still in view
  plans = [step(v_ego=2.) for _ in range(60)]  # gas released, 3 s rolling past the sign
  assert not any(p.forcing or p.speed_ceiling_mps is not None for p in plans)


@pytest.mark.parametrize('button', ['accelCruise', 'resumeCruise'])
def test_plus_or_res_releases_a_stop_only_at_standstill(button):
  # routes 39/3a: + for "Press + for 30 mph" on the way to a STOP dropped the stop for 10 s and the car rolled the sign
  vfs, sm, CP = VisionForceStop(FakeParams()), FakeSM(), car_params()
  t = DRIVE_ID + 2_000_000_000 - (DRIVE_ID + 2_000_000_000) % (4 * DT_NS)

  def step(pressed=None, **kw):
    nonlocal t
    t += DT_NS
    frame(sm, t, horizon=40., stop_box=True, **kw)
    cs = messaging.new_message('carState', valid=True)
    cs.logMonoTime = t
    cs.carState.canValid = True
    if pressed is not None:
      cs.carState.buttonEvents = [car.CarState.ButtonEvent(type=button, pressed=pressed)]
    vfs.resume.observe(cs.as_reader(), now_ns=t, drive_id=DRIVE_ID)
    return vfs.sample(sm, CP, now_ns=t, drive_id=DRIVE_ID, follow_seconds=1.45)

  for _ in range(40):
    step(v_ego=8.)
  assert vfs.plan.forcing
  for v in (8., 4., .5):
    plans = [step(True, v_ego=v), step(False, v_ego=v)] + [step(v_ego=v) for _ in range(10)]
    assert all(p.forcing for p in plans)
  step(True, v_ego=.2)  # the last moving frame
  step(False, v_ego=0., standstill=True)
  for _ in range(20):
    plan = step(v_ego=0., standstill=True)
  assert plan.sign_hold  # a press while moving is not saved up for the hold
  plan = step(True, v_ego=0., standstill=True)
  assert not plan.forcing and plan.sign_resume_ns > 0


def run_delayed(params, *, pass_s=0.6, delay_s=0.6, seconds=4.0):
  """The reader as on the car driving (routes 4a-4c): a STOP pass every pass_s, each landing delay_s after its frame,
  republished every 0.2 s until the next one lands."""
  vfs, sm, CP = VisionForceStop(params), FakeSM(), car_params()
  t0 = DRIVE_ID + 2_000_000_000 - (DRIVE_ID + 2_000_000_000) % (4 * DT_NS)
  obs = [t0 + int(k * pass_s * 1e9) for k in range(int(seconds / pass_s) + 1)]
  plans = []
  for i in range(int(seconds / 0.05)):
    t = t0 + i * DT_NS
    frame(sm, t, horizon=40., v_ego=10., stop_box=False)
    landed = [o for o in obs if o + delay_s * 1e9 <= t]
    if landed and t % (4 * DT_NS) == 0:
      msg = messaging.new_message('customReserved11')
      out = msg.customReserved11
      out.stopValid, out.stopObservedMonoTime, out.stopFrameId = True, landed[-1], landed[-1] // DT_NS
      out.stopImageWidth, out.stopImageHeight = 1344, 760
      out.stopConfidences, out.stopBoxes = [0.8], [900, 200, 940, 240]
      sm.put('customReserved11', msg, t)
    plans.append(vfs.sample(sm, CP, now_ns=t, drive_id=DRIVE_ID, follow_seconds=1.45))
  return plans


def test_late_reader_samples_still_force_a_stop():
  # our reader's STOP samples land 0.3-0.9 s after their frame while driving: a sign 0.9 s old on arrival still counts
  assert any(p.forcing for p in run_delayed(FakeParams(), pass_s=0.5, delay_s=0.9))


def test_late_reader_samples_miss_at_starpilots_age(monkeypatch):
  # why the age is 1.2 s: at StarPilot's 0.75 s the same samples arrive already too old and no stop is forced
  import openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.runtime as rt
  monkeypatch.setattr(rt, 'CONTROL_STOP_MAX_AGE_NS', 750_000_000)
  assert not any(p.forcing for p in run_delayed(FakeParams(), pass_s=0.5, delay_s=0.9))


def test_control_age_stays_inside_the_confirmation_age():
  # a sign is only steered on while its confirmation still holds: older samples are dropped at STOP_MAX_AGE_NS
  from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.stop_confirm import CONTROL_STOP_MAX_AGE_NS, STOP_MAX_AGE_NS
  assert 750_000_000 < CONTROL_STOP_MAX_AGE_NS < STOP_MAX_AGE_NS


def test_confirmed_road_box_carries_forward_distance():
  # StarPilot 2a854471f: a confirmed box is ranged by its height (0.762 m sign) on the narrow road camera, plus 2 m
  from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.stop_confirm import StopBox, StopConfirmation, StopEvidence
  box = StopBox(.875, (1214, 400, 1294, 480))
  for stream, expected in (('road', 27.025), ('wideRoad', None)):
    owner = StopConfirmation()
    owner.observe(StopEvidence('reader', stream, DRIVE_ID + 100, 0, 1, 1928, 1208, (box,)), now_ns=DRIVE_ID + 100)
    assert owner.distance_m is None
    second = StopEvidence('reader', stream, DRIVE_ID + 700_000_100, 0, 15, 1928, 1208, (box,))
    assert owner.observe(second, now_ns=DRIVE_ID + 800_000_000) == second.observed_ns
    assert (owner.distance_m is None) if expected is None else abs(owner.distance_m - expected) < .01
    owner.observe(None, now_ns=DRIVE_ID + 900_000_000)
    assert owner.distance_m is None


def test_sign_stop_target_uses_the_box_range_not_the_27_m_seed():
  # the 40 px box at 1344x760 ranges ~23 m: the stop target starts there, not at the 27 m seed
  plans = [p for p in run(FakeParams()) if p.forcing]
  assert plans and all(p.tracked_distance_m < 23.5 for p in plans)


def test_reset_between_reader_samples_still_ranges_the_sign():
  # fork: a brake tap while the reader republishes its last pass resets the policy; that still-fresh confirmation is
  # ranged again instead of the sign being seeded at 27 m and averaged with the range for the rest of the approach
  vfs, sm, CP = VisionForceStop(FakeParams()), FakeSM(), car_params()
  start = DRIVE_ID + 2_000_000_000 - (DRIVE_ID + 2_000_000_000) % (4 * DT_NS)
  after = []
  for i in range(60):
    t = start + i * DT_NS
    frame(sm, t, horizon=40., v_ego=10., stop_box=True)
    if 20 < i < 40 and i % 4 == 0:  # a slow reader pass: the tick-20 sample is republished for 1 s
      msg = sm['customReserved11']
      msg.stopObservedMonoTime, msg.stopFrameId = start + 20 * DT_NS, (start + 20 * DT_NS) // DT_NS
    if i == 21:
      ss = messaging.new_message('selfdriveState')
      ss.selfdriveState.enabled = False
      sm.put('selfdriveState', ss, t)
    plan = vfs.sample(sm, CP, now_ns=t, drive_id=DRIVE_ID, follow_seconds=1.45)
    if i > 21 and plan.forcing:
      after.append(plan)
  assert after and all(p.tracked_distance_m < 23.5 for p in after)


def test_backlit_stop_hits_below_starpilots_bar_still_confirm():
  # route 68 t=58-59: the reader's boxes on a backlit STOP (observed times, confidences); at 0.7 the 0.66 reset the track
  from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.stop_confirm import StopBox, StopConfirmation, StopEvidence
  hits = ((0, .68, (1059, 221, 1103, 266)), (410, .80, (1119, 203, 1163, 253)), (750, .79, (1191, 186, 1236, 233)),
          (1090, .66, (1278, 157, 1332, 220)))
  owner, confirmed = StopConfirmation(), []
  for i, (ms, conf, box) in enumerate(hits):
    t = DRIVE_ID + 100 + ms * 1_000_000
    confirmed.append(owner.observe(StopEvidence('reader', 'road', t, 0, i + 1, 1928, 1208, (StopBox(conf, box),)), now_ns=t + 300_000_000))
  assert confirmed[:2] == [0, 0] and confirmed[2] and confirmed[3]


def test_one_stop_hit_confirms_when_the_model_plans_to_slow():
  # home junction at 18-26 mph: the sign is first seen 15-25 m out; waiting 0.5 s for a second hit cost 5-8 m
  from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.stop_confirm import StopBox, StopConfirmation, StopEvidence
  box = StopBox(.66, (1214, 400, 1294, 480))
  sample = StopEvidence('reader', 'road', DRIVE_ID + 100, 0, 1, 1928, 1208, (box,))
  assert StopConfirmation().observe(sample, now_ns=DRIVE_ID + 300_000_000) == 0
  owner = StopConfirmation()
  assert owner.observe(sample, now_ns=DRIVE_ID + 300_000_000, model_agrees=True) == sample.observed_ns
  assert owner.distance_m is not None and abs(owner.distance_m - 27.025) < .01
  assert owner.observe(sample, now_ns=DRIVE_ID + 350_000_000, model_agrees=True) == sample.observed_ns  # the same sample again
  weak = StopEvidence('reader', 'road', DRIVE_ID + 100, 0, 1, 1928, 1208, (StopBox(.59, box.bbox),))
  assert StopConfirmation().observe(weak, now_ns=DRIVE_ID + 300_000_000, model_agrees=True) == 0
  assert StopConfirmation().observe(sample, now_ns=DRIVE_ID + 1_600_000_000, model_agrees=True) == 0  # too old


def test_a_single_reader_hit_forces_only_with_the_model_slowing():
  # one reader pass with a box, republished until the next pass ~0.8 s later finds nothing
  def single(horizon):
    vfs, sm, CP = VisionForceStop(FakeParams()), FakeSM(), car_params()
    plans, observed = [], None
    for i in range(40):
      t = DRIVE_ID + 2_000_000_000 + i * DT_NS - (DRIVE_ID + 2_000_000_000) % (4 * DT_NS)
      frame(sm, t, horizon=horizon, v_ego=10., stop_box=False)
      if t % (4 * DT_NS) == 0 and i < 16:
        observed = observed or t
        msg = messaging.new_message('customReserved11')
        out = msg.customReserved11
        out.stopValid, out.stopObservedMonoTime, out.stopFrameId = True, observed, observed // DT_NS
        out.stopImageWidth, out.stopImageHeight = 1344, 760
        out.stopConfidences, out.stopBoxes = [0.66], [900, 200, 940, 240]
        sm.put('customReserved11', msg, t)
      plans.append(vfs.sample(sm, CP, now_ns=t, drive_id=DRIVE_ID, follow_seconds=1.45))
    return plans
  assert any(p.forcing for p in single(40.))
  assert not any(p.forcing for p in single(80.))


def test_a_rejected_sample_is_not_confirmed_by_the_model():
  # review: an out-of-order sample is dropped by the integrity checks; the model agreeing must not revive it
  from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.stop_confirm import StopBox, StopConfirmation, StopEvidence
  owner = StopConfirmation()
  owner.observe(StopEvidence('reader', 'road', DRIVE_ID + 2_000_000_000, 0, 20, 1928, 1208, ()), now_ns=DRIVE_ID + 2_100_000_000)
  late = StopEvidence('reader', 'road', DRIVE_ID + 1_900_000_000, 0, 19, 1928, 1208, (StopBox(.8, (1214, 400, 1294, 480)),))
  assert owner.observe(late, now_ns=DRIVE_ID + 2_150_000_000, model_agrees=True) == 0


def test_a_single_hit_at_a_crawl_needs_the_model_to_slow():
  # review: under ~11 mph the 10 s path is shorter than 50 m at any steady speed; that alone is not the model slowing
  def single(horizon, v):
    vfs, sm, CP = VisionForceStop(FakeParams()), FakeSM(), car_params()
    plans, observed = [], None
    for i in range(40):
      t = DRIVE_ID + 2_000_000_000 + i * DT_NS - (DRIVE_ID + 2_000_000_000) % (4 * DT_NS)
      frame(sm, t, horizon=horizon, v_ego=v, stop_box=False)
      if t % (4 * DT_NS) == 0 and i < 16:
        observed = observed or t
        msg = messaging.new_message('customReserved11')
        out = msg.customReserved11
        out.stopValid, out.stopObservedMonoTime, out.stopFrameId = True, observed, observed // DT_NS
        out.stopImageWidth, out.stopImageHeight = 1344, 760
        out.stopConfidences, out.stopBoxes = [0.66], [900, 200, 940, 240]
        sm.put('customReserved11', msg, t)
      plans.append(vfs.sample(sm, CP, now_ns=t, drive_id=DRIVE_ID, follow_seconds=1.45))
    return plans
  assert not any(p.forcing for p in single(30., 3.))  # holding 3 m/s: the path is 30 m
  assert any(p.forcing for p in single(15., 3.))  # slowing


# ---------- card map stop sign as the model's agreement (customReserved12.cardStopDistance)
def box_range():
  from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.stop_confirm import StopBox, StopEvidence, stop_distance
  return stop_distance(StopEvidence('reader', 'road', 1, 0, 1, 1344, 760, ()), StopBox(.8, (900, 200, 940, 240)))


def run_card(card_d, *, horizon=80., v_ego=10., fix_age_s=0.1, stop_box=True, seconds=2.0, single=False):
  """card_d: the card's node distance at each fix (None = no card stop: -1). The model's path runs past 50 m (no agreement).
  The confirmation state per frame goes to `confirmed`."""
  confirmed.clear()
  vfs, sm, CP = VisionForceStop(FakeParams()), FakeSM(), car_params()
  plans, observed = [], None
  for i in range(int(seconds / 0.05)):
    t = DRIVE_ID + 2_000_000_000 + i * DT_NS - (DRIVE_ID + 2_000_000_000) % (4 * DT_NS)
    frame(sm, t, horizon=horizon, v_ego=v_ego, stop_box=stop_box and not single)
    if single and t % (4 * DT_NS) == 0 and i < 16:
      observed = observed or t
      msg = messaging.new_message('customReserved11')
      out = msg.customReserved11
      out.stopValid, out.stopObservedMonoTime, out.stopFrameId = True, observed, observed // DT_NS
      out.stopImageWidth, out.stopImageHeight = 1344, 760
      out.stopConfidences, out.stopBoxes = [0.66], [900, 200, 940, 240]
      sm.put('customReserved11', msg, t)
    cm = messaging.new_message('customReserved12')
    cm.customReserved12.fixMonoTime = t - int(fix_age_s * 1e9)
    cm.customReserved12.cardStopDistance = -1. if card_d is None else card_d
    cm.customReserved12.cardMatched = True
    sm.put('customReserved12', cm, t)
    plans.append(vfs.sample(sm, CP, now_ns=t, drive_id=DRIVE_ID, follow_seconds=1.45))
    confirmed.append(vfs.vision_stop.confirmed_ns)
  return plans


confirmed: list[int] = []


def test_card_stop_sign_stands_in_for_the_model():
  r = box_range()
  assert not any(p.forcing for p in run_card(None))  # today: no model agreement, no stop
  assert any(p.forcing for p in run_card(r + 12.))   # the card's node 12 m past the camera's sign: agrees
  assert any(p.forcing for p in run_card(r + 37.))


def test_card_window_refuses_a_sign_too_near_or_past_the_node():
  r = box_range()
  assert not any(p.forcing for p in run_card(r + 40.))  # the camera's STOP is 40 m short of the card node: another junction
  assert not any(p.forcing for p in run_card(r - 3.))   # the camera's STOP past the card node


def test_card_value_needs_to_be_fresh_and_in_range():
  r = box_range()
  assert not any(p.forcing for p in run_card(r + 12., fix_age_s=1.7))
  assert not any(p.forcing for p in run_card(90.))  # beyond 80 m


def test_card_gives_no_agreement_at_a_crawl():
  r = box_range()
  assert not any(p.forcing for p in run_card(r + 12., v_ego=1.5))


def test_card_agreement_keeps_the_decel_check():
  # 17 m/s (38 mph) with the sign ~27 m out: more than 2.5 m/s2 needed, so no commit on the card's word
  r = box_range()
  assert not any(p.forcing for p in run_card(r + 12., v_ego=17.))


def test_card_single_hit_confirms_only_inside_the_window():
  r = box_range()
  assert any(p.forcing for p in run_card(r + 12., single=True))
  assert not any(p.forcing for p in run_card(r + 40., single=True))
  assert not any(p.forcing for p in run_card(None, single=True))


def test_card_without_a_camera_hit_does_nothing():
  assert not any(p.forcing or p.speed_ceiling_mps is not None for p in run_card(20., stop_box=False))


def test_card_single_hit_is_not_even_confirmed_outside_the_window_or_at_a_crawl():
  # a one-hit confirmation sets the camera sign for the queue line and the stop timer: it must not happen on the card's word
  r = box_range()
  run_card(r + 12., single=True)
  assert any(confirmed)
  run_card(r + 40., single=True)
  assert not any(confirmed)
  run_card(r + 12., single=True, v_ego=1.5)
  assert not any(confirmed)


def test_card_stop_distance_age_reckoning_and_range():
  from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.runtime import card_stop_m
  sm, now = FakeSM(), DRIVE_ID + 10_000_000_000

  def at(d, age_s, v=10., matched=True, last=None):
    cm = messaging.new_message('customReserved12')
    cm.customReserved12.fixMonoTime, cm.customReserved12.cardMatched = now - int(age_s * 1e9), matched
    if d is not None:
      cm.customReserved12.cardStopDistance = d
    sm.put('customReserved12', cm, now)
    return card_stop_m(sm, now, v, last)
  assert at(50., 1.0)[0] == pytest.approx(40.)   # reckoned 10 m/s * 1 s toward it
  assert at(50., 1.7)[0] is None                 # older than 1.6 s
  assert at(50., -0.1)[0] is None                # a fix from the future
  assert at(-1., 0.) == (None, None)
  assert at(None, 0.) == (None, None)            # unset: the schema default is -1, not 0
  assert at(85., 0.)[0] is None and at(4.5, 0.)[0] is None and at(80., 0.)[0] == 80. and at(5., 0.)[0] == 5.
  assert card_stop_m(FakeSM(), now, 10.) == (None, None)  # never received


def test_card_stop_kept_across_an_unconfident_fix():
  from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.runtime import card_stop_m
  sm, now = FakeSM(), DRIVE_ID + 10_000_000_000

  def msg(d, fix_ns, matched):
    cm = messaging.new_message('customReserved12')
    cm.customReserved12.fixMonoTime, cm.customReserved12.cardStopDistance, cm.customReserved12.cardMatched = fix_ns, d, matched
    sm.put('customReserved12', cm, fix_ns)
  msg(50., now, True)
  d, last = card_stop_m(sm, now, 10.)
  assert d == 50.
  msg(-1., now + 100_000_000, False)  # a poor fix: no card answer, not "no stop"
  d, last = card_stop_m(sm, now + 500_000_000, 10., last)
  assert d == pytest.approx(45.)
  d, last = card_stop_m(sm, now + 1_700_000_000, 10., last)
  assert d is None  # the kept value is too old now
  msg(50., now + 2_000_000_000, True)
  d, last = card_stop_m(sm, now + 2_000_000_000, 10., last)
  msg(-1., now + 2_100_000_000, True)  # confidently no stop ahead (turned off): dropped at once
  assert card_stop_m(sm, now + 2_100_000_000, 10., last) == (None, None)
