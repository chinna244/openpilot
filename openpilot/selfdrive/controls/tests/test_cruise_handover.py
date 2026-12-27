"""After a gas override or an engagement the cruise candidate starts no lower than its target asks (not after a brake).
Route 00000177 t=183: reset to a -0.55 measured accel, the cruise candidate sent -0.41 while the model asked +0.24."""
import numpy as np
import pytest

from openpilot.cereal import custom, log, messaging
import openpilot.selfdrive.controls.lib.longitudinal_planner as LP
from opendbc.car import structs
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner, A_CRUISE_MIN, GAS_COAST_ACCEL, \
  HILL_COAST_BAND, HILL_COAST_DRIFT, HILL_COAST_EXIT_JERK, HILL_COAST_SLA_MATCH, SLA_SOURCE
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import SCC_SOURCES, LongitudinalPlannerSP
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.limits import op_long_a_budget
from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.force_stop import StopPlan

V_EGO = 6.0  # m/s
FAST = V_EGO * 3.6 + 30.  # kph: a permissive cruise target


class MockSubMaster(dict):
  def __init__(self, services):
    super().__init__(services)
    self.valid, self.alive, self.updated = (dict.fromkeys(services, True) for _ in range(3))
    self.logMonoTime, self.recv_frame = dict.fromkeys(services, 0), dict.fromkeys(services, 1)

  def all_checks(self, service_list=None):
    return True


def build_sm(v_cruise_kph=FAST, a_ego=-0.6, gas=False, brake=False, enabled=True, override=False, model_a=0.2, lead=None,
             force_decel=False, v_ego=V_EGO):
  services = {s: getattr(messaging.new_message(s), s) for s in ("vehicleParameters", "carStateSP", "liveMapDataSP",
                                                                "gpsLocationExternal", "gpsLocation", "customReserved11")}
  cs = messaging.new_message('carState')
  cs.carState.vEgo, cs.carState.aEgo, cs.carState.vCruise, cs.carState.vCruiseCluster = v_ego, a_ego, v_cruise_kph, v_cruise_kph
  cs.carState.gasPressed, cs.carState.brakePressed = gas, brake
  services['carState'] = cs.carState.as_reader()
  ctl = messaging.new_message('controlsState')
  ctl.controlsState.longControlState = LongCtrlState.off if override or not enabled else LongCtrlState.pid
  ctl.controlsState.forceDecel = force_decel
  services['controlsState'] = ctl.controlsState.as_reader()
  sd = messaging.new_message('selfdriveState')
  sd.selfdriveState.enabled = enabled
  sd.selfdriveState.personality = log.LongitudinalPersonality.standard  # aggressive (the default) adds upstream's boost
  services['selfdriveState'] = sd.selfdriveState.as_reader()
  services['selfdriveStateSP'] = messaging.new_message('selfdriveStateSP').selfdriveStateSP.as_reader()
  cc = messaging.new_message('carControl')
  cc.carControl.enabled = enabled
  cc.carControl.orientationNED = [0., 0., 0.]  # flat: the coast accel is -0.3
  services['carControl'] = cc.carControl.as_reader()
  rs = messaging.new_message('radarState')
  if lead is not None:
    rs.radarState.leadOne.present, rs.radarState.leadOne.dRel, rs.radarState.leadOne.vLead = True, lead, 0.
    rs.radarState.leadOne.vRel, rs.radarState.leadOne.modelProb = -V_EGO, 1.
  services['radarState'] = rs.radarState.as_reader()
  md = messaging.new_message('modelV2')
  md.modelV2.init('leadsV3', 3)  # modeld always fills three; upstream's MPC reads the first two
  for model_lead in md.modelV2.leadsV3:
    model_lead.a = [0.] * 6
  md.modelV2.orientationRate.z = [0.01] * 33  # nonzero: a straight path divides by zero in SCC vision
  md.modelV2.velocity.x = [V_EGO] * 33
  md.modelV2.position.x = [V_EGO * i * 0.3 for i in range(33)]
  md.modelV2.position.t = [i * 0.3 for i in range(33)]  # the accel boost reads the plan's average speed off it
  md.modelV2.action.desiredAcceleration = model_a
  md.modelV2.meta.disengagePredictions.gasPressProbs = [0., 0.]  # the model expects no throttle: ACC caps at the coast
  services['modelV2'] = md.modelV2.as_reader()
  return MockSubMaster(services)


class ReferencePlanner(LongitudinalPlanner):
  """The planner with the handover correction never armed: the committed behaviour."""
  gas_override = property(lambda self: False, lambda self, v: None)
  gas_return = property(lambda self: False, lambda self, v: None)


def planner(cls=LongitudinalPlanner):
  CP = structs.CarParams()
  CP.steerRatio, CP.wheelbase, CP.longitudinalActuatorDelay, CP.openpilotLongitudinalControl = 15.0, 2.7, 0.2, True
  return cls(CP, custom.CarParamsSP.new_message().as_reader(), init_v=V_EGO)


def reference():
  return planner(ReferencePlanner)


def press(p, n=10, **kwargs):
  for _ in range(n):
    p.update(build_sm(override=True, **kwargs))


def sent(p):
  return p.a_target_published  # the plan the car gets


def test_gas_release_starts_no_lower_than_a_permissive_target():
  p = planner()
  press(p, gas=True, a_ego=-0.6)
  p.update(build_sm())
  assert sent(p) >= 0.  # no braking pulse: the cruise candidate climbs from 0 toward the model's +0.2


def test_the_plan_published_while_the_gas_is_held_is_not_braking():
  # the first control cycle after the release still uses this plan (route 00000177 t=183.37: -0.48 consumed)
  p = planner()
  press(p, gas=True, a_ego=-0.6)
  assert sent(p) >= 0.


def test_the_gas_is_latched_when_long_control_trails_the_pedal():
  # the pedal is up a cycle before longControlState leaves off (route 00000177: 2 of 16 releases)
  p = planner()
  press(p, gas=True, a_ego=-0.6)
  press(p, n=2, gas=False, a_ego=-0.6)
  assert sent(p) >= 0.
  p.update(build_sm())
  assert sent(p) >= 0.


@pytest.mark.parametrize("lead", [40., 60., 80.])
def test_the_mpc_restarts_from_the_plain_plan(lead):
  # only the published plan is lifted while the gas is held: the MPC seeds from what it would have
  p, ref = planner(), reference()
  for q in (p, ref):
    press(q, gas=True, a_ego=-0.6, lead=lead)
  np.testing.assert_allclose(p.output_a_target, ref.output_a_target)
  np.testing.assert_allclose(p.v_desired_filter.x, ref.v_desired_filter.x)
  for q in (p, ref):
    q.update(build_sm(lead=lead))
  np.testing.assert_allclose(p.mpc.a_solution, ref.mpc.a_solution)


def test_after_the_return_the_cruise_candidate_is_the_committed_one():
  # once the state is back at its target's ask the correction is over: braking for a target and climbing back after it
  # are exactly as committed
  p, ref = planner(), reference()
  for q in (p, ref):
    press(q, gas=True, a_ego=-0.6)
    q.update(build_sm(a_ego=-0.6))
  for i in range(60):
    kph = (V_EGO - 1.5) * 3.6 if i < 30 else FAST
    p.update(build_sm(v_cruise_kph=kph, a_ego=-0.6))
    ref.update(build_sm(v_cruise_kph=kph, a_ego=-0.6))
    if i >= 1:
      assert sent(p) == pytest.approx(sent(ref), abs=1e-6)


@pytest.mark.parametrize("a_ego", [-0.3, -1.0])
def test_a_target_that_turns_restrictive_at_release_still_brakes(a_ego):
  # permissive while the gas is held, 10 km/h under the speed at the release: the target asks the most braking it can,
  # A_CRUISE_MIN (upstream's gentle set-speed drop). The reference can brake harder only from the measured accel the
  # reset left in its state, the artefact this correction removes.
  p, ref = planner(), reference()
  for q in (p, ref):
    press(q, gas=True, a_ego=a_ego)
    q.update(build_sm(v_cruise_kph=V_EGO * 3.6 - 10., a_ego=a_ego))
  assert sent(p) <= max(sent(ref), A_CRUISE_MIN) + 1e-6
  assert sent(p) <= max(a_ego, A_CRUISE_MIN) + 0.1


def test_a_target_mildly_under_speed_brakes_as_it_asks():
  # 0.5 m/s over the target, measured -1.0: the cruise candidate starts at the target's -0.5, not at -1.0
  p = planner()
  press(p, gas=True, a_ego=-1.0, v_cruise_kph=(V_EGO - 0.5) * 3.6)
  p.update(build_sm(v_cruise_kph=(V_EGO - 0.5) * 3.6, a_ego=-1.0))
  assert -0.6 <= sent(p) <= -0.4


@pytest.mark.parametrize("offset", [1, 2, 3, 5, 8])
def test_a_target_that_turns_restrictive_after_release_brakes_at_least_as_it_asks(offset):
  # permissive at the release, restrictive `offset` cycles later (review: 0.0 sent where the committed -0.53 was)
  p, ref = planner(), reference()
  for q in (p, ref):
    press(q, gas=True, a_ego=-0.6)
    for _ in range(offset):
      q.update(build_sm(a_ego=-0.6))
  slow = (V_EGO - 1.0) * 3.6  # 1 m/s over the target: it asks -1.0
  for _ in range(20):
    p.update(build_sm(v_cruise_kph=slow, a_ego=-0.6))
    ref.update(build_sm(v_cruise_kph=slow, a_ego=-0.6))
    assert sent(p) <= max(sent(ref), -1.0) + 1e-6


def test_the_committed_braking_is_kept_one_cycle_after_release():
  # as committed: the reference brakes the same; since #39266 the cruise law eases into it over 1 s (-0.49 here)
  def run(p):
    press(p, gas=True, a_ego=-0.6)
    p.update(build_sm(a_ego=-0.6))
    p.update(build_sm(v_cruise_kph=(V_EGO - 1.0) * 3.6, a_ego=-0.6))
    return sent(p)
  assert run(planner()) == pytest.approx(run(reference()), abs=1e-6)
  assert run(planner()) <= -0.45


def test_repeated_short_gas_presses_each_hand_over_clean():
  p = planner()
  for _ in range(4):
    press(p, n=2, gas=True, a_ego=-0.6)
    p.update(build_sm(a_ego=-0.6))
    assert sent(p) >= 0.
    p.update(build_sm(a_ego=-0.6))


@pytest.mark.parametrize("kwargs", [
  {'gas': True, 'brake': True},      # gas and brake together
  {'brake': True},                   # brake release alone
])
def test_other_resets_keep_the_measured_seed(kwargs):
  p = planner()
  press(p, a_ego=-0.6, **kwargs)
  assert sent(p) == pytest.approx(p.output_a_target)
  p.update(build_sm(a_ego=-0.6))
  assert sent(p) < -0.4  # unchanged: the cruise candidate starts from the measured -0.6


def test_a_model_stop_still_wins():
  p = planner()
  press(p, gas=True, a_ego=-0.6)
  p.update(build_sm(model_a=-1.5))
  assert sent(p) <= -1.4


def test_a_close_lead_still_brakes():
  p = planner()
  press(p, gas=True, a_ego=-0.6, lead=8.)
  p.update(build_sm(lead=8.))
  assert sent(p) < -0.5


def test_a_release_while_accelerating_keeps_the_climb():
  # the correction only lifts: a positive measured accel climbs on from where it was, one jerk step per cycle
  p = planner()
  press(p, gas=True, a_ego=0.7)
  p.update(build_sm(a_ego=0.7, model_a=1.5))
  assert p.a_cruise > 0.7 + 0.1


class CapturePubMaster:
  def __init__(self):
    self.sent = {}

  def send(self, name, msg):
    self.sent[name] = msg.as_reader() if hasattr(msg, 'as_reader') else msg


@pytest.mark.parametrize("model_a, source", [(0.2, 'cruise'), (-0.2, 'e2e')])
def test_both_published_plans_carry_the_command_and_its_winner(model_a, source):
  # while the gas is held the internal winner is the measured -0.53 cruise state; the car gets the lifted plan, and both
  # messages and the source must say so (review: LP 0.0 / SP -0.53, and 'cruise' where the model won)
  p = planner()
  press(p, gas=True, a_ego=-0.6, model_a=model_a)
  sm = build_sm(override=True, gas=True, a_ego=-0.6, model_a=model_a)
  p.update(sm)
  pm = CapturePubMaster()
  p.publish(sm, pm)
  lp, lpsp = pm.sent['longitudinalPlan'].longitudinalPlan, pm.sent['longitudinalPlanSP'].longitudinalPlanSP
  assert p.output_a_target < -0.4  # the internal plan is untouched
  assert lp.aTarget == pytest.approx(lpsp.aTarget)
  assert lp.aTarget == pytest.approx(min(model_a, 0.), abs=0.01)  # the lifted cruise candidate is 0 here
  assert str(lp.longitudinalPlanSource) == source


def test_outside_the_correction_both_plans_match_the_internal_one():
  p = planner()
  for _ in range(5):
    p.update(build_sm(a_ego=-0.6))
  pm = CapturePubMaster()
  p.publish(build_sm(a_ego=-0.6), pm)
  lp, lpsp = pm.sent['longitudinalPlan'].longitudinalPlan, pm.sent['longitudinalPlanSP'].longitudinalPlanSP
  assert lp.aTarget == pytest.approx(p.output_a_target) == pytest.approx(lpsp.aTarget)
  assert lp.longitudinalPlanSource == p.mpc.source


def test_the_ask_takes_scc_budget_without_its_jerk_limit():
  # SCC brakes through the cruise candidate on its own budget: the handover's ask is that budget, not a jerk step
  for source in SCC_SOURCES:
    p = planner()
    p.source, p.output_v_target, p.v_ego, p.a_cruise_prev = source, V_EGO - 3., V_EGO, 0.
    budget = op_long_a_budget(source == custom.LongitudinalPlanSP.LongitudinalPlanSource.sccVision)
    assert p.update_cruise_accel(0., unlimited=True) == pytest.approx(-budget)
    assert p.update_cruise_accel(0.) > -0.1


@pytest.mark.parametrize("set_mph", [70, 57, 45, 35, 30, 20])
def test_a_ramp_is_braked_for_whatever_the_set_speed(set_mph, monkeypatch):
  # review: a set speed lowered on a ramp became the lowest target and the firm braking was let go (60 m radius, 57 mph)
  p = planner()
  p.scc.vision.update = lambda *a, **k: None
  monkeypatch.setattr(type(p.scc.vision), 'firm_decel', property(lambda self: 2.4))
  for _ in range(20):
    p.update(build_sm(a_ego=0., v_ego=25.5, v_cruise_kph=57 * 1.609))
  for _ in range(40):
    p.update(build_sm(a_ego=-2., v_ego=25.5, v_cruise_kph=set_mph * 1.609))
    assert p.output_a_target <= p.a_curve_cap <= -1.9 and p.a_target_published <= p.a_curve_cap


def test_the_curve_cap_starts_from_the_last_plan_not_the_mpc_seed(monkeypatch):
  # replay: vision's own target, the seed, was 0.5 under the plan and the braking began with a step
  p = planner()
  for _ in range(20):
    p.update(build_sm(a_ego=0., v_ego=25.5, v_cruise_kph=57 * 1.609))
  last = p.output_a_target
  update_targets = LongitudinalPlannerSP.update_targets
  monkeypatch.setattr(LongitudinalPlannerSP, 'update_targets', lambda self, *a: (update_targets(self, *a)[0], -1.2))
  monkeypatch.setattr(type(p.scc.vision), 'firm_decel', property(lambda self: 2.4))
  p.update(build_sm(a_ego=0., v_ego=25.5, v_cruise_kph=57 * 1.609))
  assert p.a_curve_cap == pytest.approx(min(last, 0.) - 0.1)


@pytest.mark.parametrize("kwargs", [{"gas": True, "override": True}, {"brake": True, "enabled": False}], ids=["gas", "brake"])
def test_the_driver_ends_the_curve_cap(kwargs, monkeypatch):
  p = planner()
  monkeypatch.setattr(type(p.scc.vision), 'firm_decel', property(lambda self: 2.4))
  for _ in range(20):
    p.update(build_sm(a_ego=0., v_ego=25.5))
  assert p.a_curve_cap is not None
  p.update(build_sm(a_ego=0., v_ego=25.5, **kwargs))
  assert p.a_curve_cap is None


def engage(p, **kwargs):
  press(p, enabled=False, **kwargs)


@pytest.mark.parametrize("a_ego", [-0.3, -0.6])
def test_engaging_while_slowing_under_a_high_set_speed_does_not_brake(a_ego):
  # routes 00000169-00000180: engaged slowing, set speed well above, -0.27 to -0.48 for 0.2-0.3 s
  p = planner()
  engage(p, a_ego=a_ego)
  for _ in range(5):
    p.update(build_sm(a_ego=a_ego))
    assert sent(p) >= 0.


def test_an_engagement_long_control_trails_still_hands_over():
  p = planner()
  engage(p, a_ego=-0.6)
  press(p, n=2, a_ego=-0.6)  # engaged, longControlState still off
  p.update(build_sm(a_ego=-0.6))
  assert sent(p) >= 0.


def test_a_brake_after_engaging_keeps_the_measured_seed():
  p = planner()
  engage(p, a_ego=-0.6)
  press(p, n=3, brake=True, a_ego=-0.6)  # engaged, then a brake override
  p.update(build_sm(a_ego=-0.6))
  assert sent(p) < -0.4


def test_engaging_while_disengaged_on_the_gas_hands_over_clean():
  p = planner()
  engage(p, gas=True, a_ego=-0.6)
  p.update(build_sm(a_ego=-0.6))
  assert sent(p) >= 0.


@pytest.mark.parametrize("over", [0.2, 0.4, 0.9])
def test_engaging_just_over_the_set_speed_lifts_off(over):
  # route 00000184 t=1125: SET at 32.7 mph set 32, gaining speed, the model at +0.53: -0.43 sent
  p = planner()
  kph = (V_EGO - over) * 3.6
  engage(p, a_ego=0.6, v_cruise_kph=kph)
  for _ in range(int(5.0 / p.dt) - 1):
    p.update(build_sm(a_ego=0.6, v_cruise_kph=kph, model_a=0.5))
    assert -0.15 - 1e-6 <= sent(p) <= 0.6 + 1e-6
  assert sent(p) == pytest.approx(-0.15, abs=1e-6)


def test_the_settle_ends_and_the_set_speed_is_held():
  # still over after the window: the set speed brakes as committed, from the lift-off, at the jerk limit
  p, ref = planner(), reference()
  kph = (V_EGO - 0.5) * 3.6
  for q in (p, ref):
    engage(q, a_ego=0.6, v_cruise_kph=kph)
  for _ in range(int(5.0 / p.dt) - 1):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5))
  assert sent(p) == pytest.approx(-0.15, abs=1e-6)
  for _ in range(40):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5))
  assert sent(p) <= -0.45


@pytest.mark.parametrize("over", [1.2, 2.0])
def test_engaging_well_over_the_set_speed_brakes_as_committed(over):
  # RES to a stored speed well under: the gentle set-speed drop as before
  p = planner()
  kph = (V_EGO - over) * 3.6
  engage(p, a_ego=0.0, v_cruise_kph=kph)
  for _ in range(20):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5))
  assert sent(p) <= -0.45


def test_the_settle_ends_once_back_at_the_set_speed():
  # under the set speed once, the window is over: a later climb over it brakes as committed
  p = planner()
  kph = (V_EGO - 0.5) * 3.6
  engage(p, a_ego=0.6, v_cruise_kph=kph)
  for _ in range(5):
    p.update(build_sm(a_ego=0.6, v_cruise_kph=kph, model_a=0.5))
  for _ in range(5):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=FAST, model_a=0.5))
  for _ in range(30):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5))
  # as committed: the reference brakes the same (since #39266 the cruise law eases in over 1 s, -0.24 here)
  q = reference()
  engage(q, a_ego=0.6, v_cruise_kph=kph)
  for _ in range(5):
    q.update(build_sm(a_ego=0.6, v_cruise_kph=kph, model_a=0.5))
  for _ in range(5):
    q.update(build_sm(a_ego=0.0, v_cruise_kph=FAST, model_a=0.5))
  for _ in range(30):
    q.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5))
  assert sent(p) == pytest.approx(sent(q), abs=1e-6)
  assert sent(p) < -0.2


def test_set_with_the_gas_held_settles_after_the_release():
  # the usual rolling SET (route 00000184 t=1125): engaged with the foot still on the gas, released 0.9 mph over
  p = planner()
  kph = (V_EGO - 0.5) * 3.6
  engage(p, a_ego=0.6, v_cruise_kph=kph)
  press(p, n=3, gas=True, a_ego=0.6, v_cruise_kph=kph)  # engaged, gas held
  for _ in range(40):
    p.update(build_sm(a_ego=0.6, v_cruise_kph=kph, model_a=0.5))
    assert sent(p) >= -0.15 - 1e-6


def test_a_lowered_set_speed_ends_the_settle():
  p = planner()
  kph = (V_EGO - 0.3) * 3.6
  engage(p, a_ego=0.0, v_cruise_kph=kph)
  for _ in range(5):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5))
  lower = (V_EGO - 0.8) * 3.6  # still inside the band
  for _ in range(20):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=lower, model_a=0.5))
  assert sent(p) <= -0.45


class NoSettlePlanner(LongitudinalPlanner):
  engage_settle_frames = property(lambda self: 0, lambda self, v: None)


@pytest.mark.parametrize("a_ego", [0.6, -0.6])
@pytest.mark.parametrize("over", [0.5, 0.9])
def test_the_settle_leaves_the_cruise_state_alone(a_ego, over):
  # only the candidate is lifted: the cruise state (e2e lead gap, accel boost and SCC's jerk all read it) is as without the
  # settle, through the window and after it
  p, ref = planner(), planner(NoSettlePlanner)
  kph = (V_EGO - over) * 3.6
  for q in (p, ref):
    engage(q, a_ego=a_ego, v_cruise_kph=kph)
  for _ in range(int(8.0 / p.dt)):
    for q in (p, ref):
      q.update(build_sm(a_ego=a_ego, v_cruise_kph=kph, model_a=0.5))
    assert p.a_cruise == pytest.approx(ref.a_cruise, abs=1e-9)


def test_after_the_window_the_candidate_eases_back_at_the_jerk_limit():
  p = planner()
  kph = (V_EGO - 0.5) * 3.6
  engage(p, a_ego=0.0, v_cruise_kph=kph)
  for _ in range(int(5.0 / p.dt) - 1):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5))
  last = sent(p)
  assert last == pytest.approx(-0.15, abs=1e-6)
  for _ in range(20):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5))
    assert last - 1.6 * p.dt - 1e-6 <= sent(p) <= last + 1e-6
    last = sent(p)
  assert sent(p) == pytest.approx(p.a_cruise, abs=1e-6)


def test_a_curve_or_speed_limit_target_after_engaging_brakes_as_it_asks(monkeypatch):
  # the settle is for the driver's set speed only: an SCC or SLA target is not lifted
  orig = LongitudinalPlannerSP.update_targets

  def as_scc(self, *args):
    out = orig(self, *args)
    self.source = SCC_SOURCES[1]
    return out
  monkeypatch.setattr(LongitudinalPlannerSP, 'update_targets', as_scc)
  p = planner()
  kph = (V_EGO - 0.5) * 3.6
  engage(p, a_ego=0.0, v_cruise_kph=kph)
  for _ in range(20):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5))
  assert sent(p) <= -0.45


@pytest.mark.parametrize("closer", [0.9, 0.5])
def test_coming_into_the_band_after_engaging_well_over_is_no_step(closer):
  # review: engaged 1.3 m/s over, the set speed raised to 0.9 over: the candidate stepped -0.5 -> -0.15 in one frame
  p, ref = planner(), planner(NoSettlePlanner)
  for q in (p, ref):
    engage(q, a_ego=0.0, v_cruise_kph=(V_EGO - 1.3) * 3.6)
  for kph, n in (((V_EGO - 1.3) * 3.6, 20), ((V_EGO - closer) * 3.6, 40)):
    for _ in range(n):
      for q in (p, ref):
        q.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5))
      assert sent(p) == pytest.approx(sent(ref), abs=1e-6)


def test_a_raised_set_speed_mid_settle_rises_without_a_dip():
  # route 00000184 t=1129.5: the set speed raised while the lift held -0.15; easing down to the state dipped to -0.26
  p = planner()
  kph = (V_EGO - 0.4) * 3.6
  engage(p, a_ego=0.0, v_cruise_kph=kph)
  for _ in range(30):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5))
  last = sent(p)
  assert last == pytest.approx(-0.15, abs=1e-6)
  for _ in range(30):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=FAST, model_a=0.5))
    assert last - 1e-6 <= sent(p) <= last + 1.6 * p.dt + 1e-6  # up only, at the jerk limit
    assert sent(p) <= max(0., p.a_cruise) + 1e-6  # never lifted past what the gas handover would
    last = sent(p)
  assert sent(p) >= 0.


def test_a_later_set_speed_drop_brakes_as_committed():
  # once the candidate is back at the state nothing is left over: braking later in the drive is as without the settle
  p, ref = planner(), planner(NoSettlePlanner)
  over, under, lowered = (V_EGO - 0.5) * 3.6, FAST, (V_EGO - 0.9) * 3.6
  for q in (p, ref):
    engage(q, a_ego=0.0, v_cruise_kph=over)
  for kph, n in ((over, 20), (under, 200), (lowered, 60)):
    for _ in range(n):
      for q in (p, ref):
        q.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5))
      if kph == lowered:
        assert sent(p) == pytest.approx(sent(ref), abs=1e-6)
  assert sent(p) <= -0.45


def test_a_curve_target_mid_window_brakes_from_the_cruise_state_at_once(monkeypatch):
  orig = LongitudinalPlannerSP.update_targets
  scc = {'on': False}

  def maybe_scc(self, *args):
    out = orig(self, *args)
    if scc['on']:
      self.source = SCC_SOURCES[0]
    return out
  monkeypatch.setattr(LongitudinalPlannerSP, 'update_targets', maybe_scc)
  p = planner()
  kph = (V_EGO - 0.5) * 3.6
  engage(p, a_ego=0.0, v_cruise_kph=kph)
  for _ in range(20):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5))
  assert sent(p) == pytest.approx(-0.15, abs=1e-6)
  scc['on'] = True
  p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5))
  assert sent(p) == pytest.approx(p.a_cruise, abs=1e-6)
  assert sent(p) <= -0.35
  # SCC's own budget, jerk-limited from the smoothed cruise state (#39266): full braking 0.1 s later
  p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5))
  assert sent(p) <= -0.45


def test_a_model_stop_and_a_close_lead_still_win_after_engaging():
  p = planner()
  engage(p, a_ego=-0.6)
  p.update(build_sm(model_a=-1.5))
  assert sent(p) <= -1.4
  q = planner()
  engage(q, a_ego=-0.6, lead=8.)
  q.update(build_sm(lead=8.))
  assert sent(q) < -0.5



def lift_over(p, over, **kwargs):
  """Gas held over the set speed by `over` m/s, then released; the set speed in kph for the frames that follow."""
  kph = (V_EGO - over) * 3.6
  press(p, gas=True, a_ego=0.1, v_cruise_kph=kph, **kwargs)
  return kph


@pytest.mark.parametrize("over", [1.5, 3.0, 6.0])
def test_lifting_off_over_the_set_speed_coasts_down(over):
  # route 0000018b t=2689: 84 mph, set 77, the model at +0.1: -0.50 from 0.8 s on
  p, ref = planner(), reference()
  for q in (p, ref):
    kph = lift_over(q, over)
  seen, prev = [], 0.
  for _ in range(int(3.0 / p.dt)):
    for q in (p, ref):
      q.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.1))
    seen.append(sent(p))
    assert sent(p) >= -0.3 - 1e-6
    assert prev - sent(p) <= 0.3 * p.dt + 1e-6  # in at 0.3 m/s^3
    prev = sent(p)
  assert sent(p) == pytest.approx(-0.3, abs=1e-6)
  assert sent(ref) == pytest.approx(A_CRUISE_MIN, abs=1e-6)  # what it did before


def test_a_release_just_over_the_set_speed_is_unchanged():
  p, ref = planner(), reference()
  for q in (p, ref):
    kph = lift_over(q, 0.4)
  for _ in range(20):
    for q in (p, ref):
      q.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.1))
    assert sent(p) == pytest.approx(sent(ref), abs=1e-6)


def test_a_set_speed_lowered_at_the_release_brakes_as_before():
  p, ref = planner(), reference()
  for q in (p, ref):
    lift_over(q, 0.)
  for _ in range(30):
    for q in (p, ref):
      q.update(build_sm(a_ego=0.0, v_cruise_kph=(V_EGO - 3.0) * 3.6, model_a=0.1))
  assert not p.gas_coast and sent(p) == pytest.approx(A_CRUISE_MIN, abs=1e-6)


def test_the_coast_leaves_the_cruise_state_alone():
  p = planner()
  kph = lift_over(p, 3.0)
  for _ in range(40):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.1))
  assert p.a_cruise == pytest.approx(A_CRUISE_MIN, abs=1e-6)
  assert sent(p) > p.a_cruise


def test_back_at_the_set_speed_the_coast_eases_out_without_a_step():
  p = planner()
  kph = lift_over(p, 3.0)
  for _ in range(40):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.1))
  at = V_EGO * 3.6  # the set speed reached
  prev = sent(p)
  for _ in range(40):
    p.update(build_sm(a_ego=-0.3, v_cruise_kph=at, model_a=0.1))
    assert abs(sent(p) - prev) <= np.interp(V_EGO, [0., 10.], [1.6, 1.2]) * p.dt + 1e-6  # the cruise jerk limit
    prev = sent(p)
  assert not p.gas_coast and sent(p) == pytest.approx(0., abs=1e-6)


def test_a_lowered_set_speed_ends_the_coast():
  p = planner()
  kph = lift_over(p, 2.0)
  for _ in range(10):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.1))
  for _ in range(40):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph - 10., model_a=0.1))
  assert not p.gas_coast and sent(p) <= A_CRUISE_MIN + 1e-6


def test_the_gas_again_ends_the_coast():
  p = planner()
  kph = lift_over(p, 3.0)
  for _ in range(10):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.1))
  press(p, n=2, gas=True, v_cruise_kph=kph)
  assert not p.gas_coast and p.a_settle is None


def test_a_close_lead_and_a_model_stop_still_win_while_coasting():
  p = planner()
  kph = lift_over(p, 3.0)
  for _ in range(5):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=-1.5))
  assert sent(p) <= -1.0
  q = planner()
  kph = lift_over(q, 3.0)
  for _ in range(20):
    q.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.1, lead=8.))
  assert sent(q) < -1.0


def test_a_curve_target_while_coasting_brakes_from_the_cruise_state_at_once(monkeypatch):
  orig = LongitudinalPlannerSP.update_targets
  scc = {'on': False}

  def maybe_scc(self, *args):
    out = orig(self, *args)
    if scc['on']:
      self.source = SCC_SOURCES[0]
    return out
  monkeypatch.setattr(LongitudinalPlannerSP, 'update_targets', maybe_scc)
  p = planner()
  kph = lift_over(p, 3.0)
  for _ in range(40):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.1))
  assert sent(p) == pytest.approx(-0.3, abs=1e-6)
  scc['on'] = True
  p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.1))
  assert not p.gas_coast and sent(p) == pytest.approx(p.a_cruise, abs=1e-6)
  assert sent(p) <= -0.45


@pytest.mark.parametrize("from_the_gas", [True, False])
def test_a_forced_decel_brakes_as_before_never_coasts(from_the_gas):
  # review: forceDecel already on while the gas was held opened a coast that held -0.3 for good
  p, ref = planner(), reference()
  for q in (p, ref):
    kph = lift_over(q, 3.0, force_decel=from_the_gas)
  if not from_the_gas:
    for _ in range(10):
      p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.1))
      ref.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.1))
  for i in range(40):
    for q in (p, ref):
      q.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.1, force_decel=True))
    # from the first forced frame on, the plan is the one before this change: no coast, no easing in
    assert not p.gas_coast and sent(p) == pytest.approx(sent(ref), abs=1e-6), i
  assert sent(p) <= A_CRUISE_MIN + 1e-6


def test_gas_held_through_set_just_over_settles_and_does_not_coast():
  p = planner()
  kph = (V_EGO - 0.8) * 3.6
  engage(p, gas=True, a_ego=0.1, v_cruise_kph=kph)
  p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.1))
  assert not p.gas_coast and p.engage_settle_frames > 0


@pytest.mark.parametrize("over", [1.5, 3.0])
def test_gas_held_through_res_well_over_coasts_down(over):
  # review 2026-11-03: released past the settle band it braked toward A_CRUISE_MIN like a plain RES
  p = planner()
  kph = (V_EGO - over) * 3.6
  engage(p, gas=True, a_ego=0.1, v_cruise_kph=kph)
  press(p, gas=True, a_ego=0.1, v_cruise_kph=kph)  # engaged, the gas still held
  for _ in range(int(3.0 / p.dt)):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.1))
    assert sent(p) >= GAS_COAST_ACCEL - 1e-6
  assert p.gas_coast


class NoHillPlanner(LongitudinalPlanner):
  """The planner with the hill coast never armed: the behaviour before it."""
  hill_coast = property(lambda self: False, lambda self, v: None)


def roll_over(p, over, n=60, start=-0.3, **kwargs):
  """Engaged under the set speed, then rolling up to `over` m/s over it with no gas; returns the set speed in kph."""
  kph = V_EGO * 3.6
  for _ in range(n):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + start, **kwargs))
  steps = 40
  for i in range(1, steps + 1):
    p.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + over * i / steps, **kwargs))
  return kph


@pytest.mark.parametrize("over", [0.5, 1.0, 1.7])
def test_rolling_over_the_set_speed_downhill_does_not_brake(over):
  # route 00000020 seg 12 t=9: 1.1 mph over on -2%, the cruise candidate braked -0.24..-0.33 back to the set speed
  p, ref = planner(), planner(NoHillPlanner)
  for q in (p, ref):
    kph = roll_over(q, over)
  assert p.hill_coast
  for _ in range(int(3.0 / p.dt)):
    for q in (p, ref):
      q.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + over))
    assert sent(p) >= HILL_COAST_DRIFT - 1e-6
  assert sent(ref) < -0.3  # what it did before


def test_past_the_band_it_brakes_back_to_the_band():
  p = planner()
  kph = roll_over(p, HILL_COAST_BAND + 0.4)
  for _ in range(int(3.0 / p.dt)):
    p.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + HILL_COAST_BAND + 0.4))
  assert p.hill_coast and sent(p) == pytest.approx(-0.4, abs=1e-3)


def test_the_hill_coast_eases_in_and_out_without_a_step():
  p = planner()
  kph = roll_over(p, HILL_COAST_BAND + 0.4)
  prev = sent(p)
  for _ in range(int(3.0 / p.dt)):
    p.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + HILL_COAST_BAND + 0.4))
    assert abs(sent(p) - prev) <= np.interp(V_EGO + HILL_COAST_BAND + 0.4, [0., 10.], [1.6, 1.2]) * p.dt + 1e-6
    prev = sent(p)
  for _ in range(int(3.0 / p.dt)):  # back at the set speed
    p.update(build_sm(a_ego=-0.3, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO - 0.05))
    assert abs(sent(p) - prev) <= np.interp(V_EGO - 0.05, [0., 10.], [1.6, 1.2]) * p.dt + 1e-6
    prev = sent(p)
  assert not p.hill_coast


def test_the_hill_coast_leaves_the_cruise_state_alone():
  p, ref = planner(), planner(NoHillPlanner)
  for q in (p, ref):
    kph = roll_over(q, 1.0)
  for _ in range(40):
    for q in (p, ref):
      q.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + 1.0))
  assert p.a_cruise == pytest.approx(ref.a_cruise, abs=1e-6)


def test_a_lowered_set_speed_brakes_as_before_never_hill_coasts():
  p, ref = planner(), planner(NoHillPlanner)
  for q in (p, ref):
    kph = roll_over(q, 1.0)
  for _ in range(60):
    for q in (p, ref):
      q.update(build_sm(a_ego=0.0, v_cruise_kph=kph - 8., model_a=0.5, v_ego=V_EGO + 1.0))
  assert not p.hill_coast and sent(p) <= A_CRUISE_MIN + 1e-6


def test_lowering_the_set_speed_under_the_car_never_starts_one():
  # over the set speed because it was lowered, not because the car rolled over it: brakes as before
  p, ref = planner(), planner(NoHillPlanner)
  for q in (p, ref):
    for _ in range(60):
      q.update(build_sm(a_ego=0.0, v_cruise_kph=V_EGO * 3.6 + 2., model_a=0.5))
    for _ in range(60):
      q.update(build_sm(a_ego=0.0, v_cruise_kph=V_EGO * 3.6 - 4., model_a=0.5))
      assert not p.hill_coast
  assert sent(p) == pytest.approx(sent(ref), abs=1e-6)


def test_a_close_lead_and_a_model_stop_still_win_while_hill_coasting():
  p = planner()
  kph = roll_over(p, 1.0)
  for _ in range(5):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=-1.5, v_ego=V_EGO + 1.0))
  assert sent(p) <= -1.0
  q = planner()
  kph = roll_over(q, 1.0)
  for _ in range(20):
    q.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5, lead=8., v_ego=V_EGO + 1.0))
  assert sent(q) < -1.0


def test_a_curve_target_while_hill_coasting_brakes_from_the_cruise_state_at_once(monkeypatch):
  orig = LongitudinalPlannerSP.update_targets
  scc = {'on': False}

  def maybe_scc(self, *args):
    out = orig(self, *args)
    if scc['on']:
      self.source = SCC_SOURCES[0]
    return out
  monkeypatch.setattr(LongitudinalPlannerSP, 'update_targets', maybe_scc)
  p = planner()
  kph = roll_over(p, 1.0)
  for _ in range(40):
    p.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + 1.0))
  scc['on'] = True
  prev = sent(p)
  for _ in range(20):  # review: it stepped -0.05 -> -0.5 in one frame; now down at HILL_COAST_EXIT_JERK
    p.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + 1.0))
    assert not p.hill_coast
    assert prev - sent(p) <= HILL_COAST_EXIT_JERK * p.dt + 1e-6
    prev = sent(p)
  assert p.a_hill_exit is None and sent(p) == pytest.approx(p.a_cruise, abs=1e-6)


def test_a_forced_decel_ends_the_hill_coast_at_once():
  p, ref = planner(), planner(NoHillPlanner)
  for q in (p, ref):
    kph = roll_over(q, 1.0)
  for _ in range(10):
    for q in (p, ref):
      q.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + 1.0))
  ref.a_cruise = p.a_cruise
  for _ in range(20):
    p.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + 1.0, force_decel=True))
    assert not p.hill_coast and p.a_settle is None and sent(p) == pytest.approx(p.a_cruise, abs=1e-6)


def test_the_gas_ends_the_hill_coast():
  p = planner()
  kph = roll_over(p, 1.0)
  press(p, n=2, gas=True, v_cruise_kph=kph, v_ego=V_EGO + 1.0)
  assert not p.hill_coast


def test_a_set_speed_lowered_as_the_car_passes_it_never_starts_one():
  p = planner()
  kph = V_EGO * 3.6 + 2.
  for _ in range(60):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO - 0.1))
  p.update(build_sm(a_ego=0.0, v_cruise_kph=V_EGO * 3.6 - 0.1, model_a=0.5, v_ego=V_EGO + 0.1))
  assert not p.hill_coast


def test_a_speed_jump_past_the_band_brakes_in_at_the_jerk_limit():
  p = planner()
  kph = roll_over(p, 1.0)
  prev = sent(p)
  for _ in range(40):
    p.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + HILL_COAST_BAND + 0.4))
    assert prev - sent(p) <= np.interp(V_EGO + HILL_COAST_BAND + 0.4, [0., 10.], [1.6, 1.2]) * p.dt + 1e-6
    prev = sent(p)


def test_on_a_flat_road_it_still_drifts_back_to_the_set_speed():
  # a car that keeps its speed with 0 asked (Mazda's accel is net of drag) is still pulled back
  p = planner()
  kph = roll_over(p, 0.5)
  for _ in range(int(2.0 / p.dt)):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + 0.5))
  assert sent(p) == pytest.approx(HILL_COAST_DRIFT, abs=1e-6)


def test_just_over_the_set_speed_is_unchanged():
  # within HILL_COAST_DRIFT of it the set speed asks less than the drift: exactly as before
  p, ref = planner(), planner(NoHillPlanner)
  for q in (p, ref):
    kph = roll_over(q, 0.03)
  for _ in range(40):
    for q in (p, ref):
      q.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + 0.03))
    assert sent(p) == pytest.approx(sent(ref), abs=1e-6)


def test_arming_while_an_ease_runs_starts_from_it_never_below():
  # review: a gas coast easing out, then rolling back over the set speed, armed from the raw state: -0.020 -> -0.148
  p, ref = planner(), planner(NoHillPlanner)
  kph = V_EGO * 3.6
  for q in (p, ref):
    for _ in range(20):
      q.update(build_sm(a_ego=0., v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO - 0.3))
    press(q, n=10, gas=True, a_ego=0.5, v_cruise_kph=kph, v_ego=V_EGO + 1.5, model_a=0.5)
  steps = [V_EGO + 1.5 - 0.05 * i for i in range(1, 30)] + [V_EGO - 0.05] * 6 + [V_EGO + 0.02 * i for i in range(1, 15)]
  armed, prev = False, None
  for v in steps:
    for q in (p, ref):
      q.update(build_sm(a_ego=0., v_cruise_kph=kph, model_a=0.5, v_ego=v))
    armed = armed or p.hill_coast
    assert sent(p) >= sent(ref) - 1e-6
    if prev is not None:
      assert prev - sent(p) <= 1.6 * p.dt + 1e-6
    prev = sent(p)
  assert armed


def test_never_toward_a_force_stop_ceiling(monkeypatch):
  # review: a held stop's ceiling 0.0 stays equal, so creeping off it armed a coast to 4 mph past the stop
  p, ref = planner(), planner(NoHillPlanner)
  for q in (p, ref):
    monkeypatch.setattr(q.vision_force_stop, 'sample', lambda *a, **k: StopPlan(model_ns=0, speed_ceiling_mps=0.0, forcing=True))
  for v in [0.0] * 30 + [0.05 * i for i in range(1, 30)]:
    for q in (p, ref):
      q.update(build_sm(a_ego=0.1, v_cruise_kph=50., model_a=0.5, v_ego=v))
    assert not p.hill_coast and sent(p) == pytest.approx(sent(ref), abs=1e-6)


def test_a_force_stop_ceiling_mid_coast_ends_it_at_once(monkeypatch):
  p = planner()
  kph = roll_over(p, 1.0)
  monkeypatch.setattr(p.vision_force_stop, 'sample', lambda *a, **k: StopPlan(model_ns=0, speed_ceiling_mps=V_EGO + 10., forcing=True))  # over the set speed
  p.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + 1.0))
  assert not p.hill_coast and p.a_settle is None and p.a_hill_exit is None


def test_a_gas_release_under_the_set_speed_does_not_start_one_while_handing_over():
  # review: released just under, carried over by momentum: brakes back as before while the handover runs
  p = planner()
  kph = V_EGO * 3.6
  for _ in range(20):
    p.update(build_sm(a_ego=0., v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO - 0.3))
  press(p, n=10, gas=True, a_ego=-0.6, v_cruise_kph=kph, v_ego=V_EGO - 0.05, model_a=0.5)
  for i in range(1, 12):
    p.update(build_sm(a_ego=-0.6, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO - 0.05 + 0.03 * i))
    assert p.gas_return and not p.hill_coast


@pytest.fixture
def sla(monkeypatch):
  """SLA owning the plan `under` m/s under the set speed (None: off)."""
  orig = LongitudinalPlannerSP.update_targets
  state = {'under': None}

  def with_sla(self, sm, v_ego, a_target, v_cruise):
    out = orig(self, sm, v_ego, a_target, v_cruise)
    if state['under'] is None:
      return out
    self.source = SLA_SOURCE
    return v_cruise - state['under'], out[1]
  monkeypatch.setattr(LongitudinalPlannerSP, 'update_targets', with_sla)
  return state


@pytest.mark.parametrize("under", [0.003, 0.006, HILL_COAST_SLA_MATCH - 0.01])  # a tie goes to cruise
def test_sla_asking_the_set_speed_hill_coasts_like_cruise(sla, under):
  # route 00000045 seg 3: SLA 30.00 mph (25 limit + 5) vs set 30.01 mph owned the plan; -0.19 held 30.0-30.5 downhill
  sla['under'] = under
  p = planner()
  kph = roll_over(p, 1.0)
  assert p.hill_coast
  for _ in range(int(3.0 / p.dt)):
    p.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + 1.0))
    assert p.hill_coast and sent(p) >= HILL_COAST_DRIFT - 1e-6


def test_sla_under_the_set_speed_brakes_as_before_never_hill_coasts(sla):
  sla['under'] = HILL_COAST_SLA_MATCH + 0.01  # a real lower limit
  p, ref = planner(), planner(NoHillPlanner)
  for q in (p, ref):
    kph = roll_over(q, 1.0)
  for _ in range(int(3.0 / p.dt)):
    for q in (p, ref):
      q.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + 1.0))
    assert not p.hill_coast and sent(p) == pytest.approx(sent(ref), abs=1e-6)


def test_a_lower_limit_mid_coast_ends_it_down_the_exit_ramp(sla):
  sla['under'] = 0.006
  p = planner()
  kph = roll_over(p, 1.0)
  for _ in range(40):
    p.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + 1.0))
  assert p.hill_coast
  sla['under'] = 3.0  # the limit drops 25 -> 20 under the car
  prev = sent(p)
  for _ in range(30):
    p.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + 1.0))
    assert not p.hill_coast
    assert prev - sent(p) <= HILL_COAST_EXIT_JERK * p.dt + 1e-6
    prev = sent(p)
  assert p.a_hill_exit is None and sent(p) == pytest.approx(p.a_cruise, abs=1e-6)


def test_sla_at_the_set_speed_eases_out_without_a_step(sla):
  sla['under'] = 0.006
  p = planner()
  kph = roll_over(p, HILL_COAST_BAND + 0.4)
  prev = sent(p)
  for _ in range(int(3.0 / p.dt)):
    p.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + HILL_COAST_BAND + 0.4))
    assert abs(sent(p) - prev) <= np.interp(V_EGO + HILL_COAST_BAND + 0.4, [0., 10.], [1.6, 1.2]) * p.dt + 1e-6
    prev = sent(p)
  for _ in range(int(3.0 / p.dt)):  # back at the set speed
    p.update(build_sm(a_ego=-0.3, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO - 0.05))
    assert abs(sent(p) - prev) <= np.interp(V_EGO - 0.05, [0., 10.], [1.6, 1.2]) * p.dt + 1e-6
    prev = sent(p)
  assert not p.hill_coast


def test_sla_at_the_set_speed_eases_out_of_a_drift_without_a_step(sla):
  sla['under'] = 0.006
  p = planner()
  kph = roll_over(p, 1.0)
  for _ in range(int(3.0 / p.dt)):
    p.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + 1.0))
  assert p.hill_coast
  prev = sent(p)
  for i in range(int(3.0 / p.dt)):  # rolls back under the set speed
    v = max(V_EGO + 1.0 - 0.1 * (i + 1), V_EGO - 0.3)
    p.update(build_sm(a_ego=-0.3, v_cruise_kph=kph, model_a=0.5, v_ego=v))
    assert abs(sent(p) - prev) <= np.interp(v, [0., 10.], [1.6, 1.2]) * p.dt + 1e-6
    prev = sent(p)
  assert not p.hill_coast


def test_a_hill_coast_armed_on_cruise_keeps_going_when_sla_at_the_set_speed_takes_over(sla):
  # route 00000045: SLA 30.00 mph under a 30.01 mph set speed reads as a lowered set speed unless measured from the set speed
  p = planner()
  kph = roll_over(p, 1.0)
  assert p.hill_coast
  sla['under'] = 0.006
  for _ in range(int(3.0 / p.dt)):
    p.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + 1.0))
    assert p.hill_coast and sent(p) >= HILL_COAST_DRIFT - 1e-6


@pytest.mark.parametrize("v", [6., 13.4, 25., 33.])
def test_sla_ramping_down_to_a_lower_limit_ends_the_coast_without_a_step(sla, v):
  # the SLA mirror lowers its plan target at 0.35 m/s^2 toward a lower limit
  sla['under'] = 0.006
  p = planner()
  kph = v * 3.6
  for _ in range(60):
    p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5, v_ego=v - 0.3))
  for i in range(1, 41):
    p.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=v + 1.0 * i / 40))
  for _ in range(40):
    p.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=v + 1.0))
  assert p.hill_coast
  prev = sent(p)
  for i in range(int(6.0 / p.dt)):
    sla['under'] = min(0.006 + 0.35 * p.dt * (i + 1), 2.2)
    p.update(build_sm(a_ego=0.2, v_cruise_kph=kph, model_a=0.5, v_ego=v + 1.0))
    assert prev - sent(p) <= HILL_COAST_EXIT_JERK * p.dt + 1e-6
    prev = sent(p)
  assert not p.hill_coast and p.a_settle is None and p.a_hill_exit is None and sent(p) == pytest.approx(p.a_cruise, abs=1e-6)


def _old_vs_new(sla, monkeypatch, drive):
  out = []
  for old in (False, True):
    with monkeypatch.context() as m:
      if old:
        m.setattr(LP, 'HILL_COAST_SLA_MATCH', -1.)  # never at the set speed: the planner before SLA hill coasting
      out.append(drive())
  return out


def test_sla_at_the_set_speed_leaves_the_engage_settle_as_before(sla, monkeypatch):
  # review: the settle branch kept the engage settle running under SLA at the set speed (-0.15 held where it braked)
  def drive():
    sla['under'] = None
    p, kph, out = planner(), V_EGO * 3.6, []
    for _ in range(10):
      p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, enabled=False, v_ego=V_EGO + 0.5))
    for i in range(60):
      sla['under'] = 0.006 if i >= 10 else None
      p.update(build_sm(a_ego=-0.4, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + 0.5))
      out.append(sent(p))
    return out
  new, old = _old_vs_new(sla, monkeypatch, drive)
  assert new == pytest.approx(old, abs=1e-9)


def test_sla_at_the_set_speed_leaves_the_gas_coast_as_before(sla, monkeypatch):
  def drive():
    sla['under'] = None
    p, kph, out = planner(), V_EGO * 3.6, []
    for _ in range(40):
      p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO))
    for _ in range(20):
      p.update(build_sm(a_ego=0.3, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + 2.0, gas=True, override=True))
    for i in range(60):
      sla['under'] = 0.006 if i >= 10 else None
      p.update(build_sm(a_ego=0.0, v_cruise_kph=kph, model_a=0.5, v_ego=V_EGO + 2.0))
      out.append(sent(p))
    return out
  new, old = _old_vs_new(sla, monkeypatch, drive)
  assert new == pytest.approx(old, abs=1e-9)
