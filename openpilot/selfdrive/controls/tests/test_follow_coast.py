"""Following a highway lead that is not braking, the lead candidate coasts at FOLLOW_COAST_ACCEL instead of braking while
coasting still keeps FOLLOW_COAST_T behind it (routes 19-21: 30 brake-light episodes at a 1.79 s gap, 3.9 mph closing)."""
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import messaging
from openpilot.selfdrive.controls.lib.longitudinal_planner import FOLLOW_COAST_ACCEL, FOLLOW_COAST_EXIT_JERK, FOLLOW_COAST_JERK, \
  FOLLOW_COAST_T, FOLLOW_COAST_MIN_V, LongitudinalPlanSource, LongitudinalPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.force_stop import StopPlan
from openpilot.selfdrive.controls.tests.test_cruise_handover import build_sm, planner

V = 27.  # m/s, 60 mph
J = FOLLOW_COAST_JERK * 0.05  # per planner cycle, into the hold
JX = FOLLOW_COAST_EXIT_JERK * 0.05  # out of it
NO_LEAD = NS(present=False, dRel=0., vLead=0., aLeadK=0.)


def lead(gap_s=1.8, closing=1.8, a=0., v=V, present=True):
  return NS(present=present, dRel=gap_s * v, vLead=v - closing, aLeadK=a)


def coast_planner(source=LongitudinalPlanSource.lead0):
  p = planner()
  p.mpc.source, p.fcw = source, False
  return p


def run(p, a_mpc, n=1, v=V, stop=False, lead2=NO_LEAD, **kw):
  out = None
  for _ in range(n):
    out = p.follow_coast(a_mpc, v, (lead(v=v, **kw), lead2), stop)
  return out


def test_a_coastable_follow_ramps_up_to_the_coast_and_holds_it():
  p = coast_planner()
  assert run(p, -0.7) == pytest.approx(-0.7)  # starts from the MPC's own ask
  assert run(p, -0.7) == pytest.approx(-0.7 + J)
  assert run(p, -0.7, n=20) == pytest.approx(FOLLOW_COAST_ACCEL)


def test_it_only_ever_raises_the_lead_candidate():
  p = coast_planner()
  assert run(p, -0.2) == -0.2 and p.a_follow_coast is None
  assert run(p, 0.5) == 0.5


@pytest.mark.parametrize("kw", [{"gap_s": 1.25}, {"gap_s": 1.5, "closing": 4.}, {"a": -0.6}])
def test_a_follow_coasting_cannot_cover_or_a_slowing_lead_brakes_as_before(kw):
  p = coast_planner()
  assert run(p, -0.7, n=10, **kw) == -0.7 and p.a_follow_coast is None


def test_the_coast_check_is_the_gap_left_after_matching_speed():
  # closing^2 / (2 * room) at exactly the coast: allowed; a little less room is not
  c, v_lead = 2., V - 2.
  d = c ** 2 / (2 * -FOLLOW_COAST_ACCEL) + FOLLOW_COAST_T * v_lead
  for dist, arms in ((d + 0.01, True), (d - 0.01, False)):
    p = coast_planner()
    p.follow_coast(-0.7, V, (NS(present=True, dRel=dist, vLead=v_lead, aLeadK=0.), NO_LEAD), False)
    assert (p.a_follow_coast is not None) == arms


def test_a_lead_pulling_away_inside_the_gap_floor_is_not_coasted():
  p = coast_planner()
  assert run(p, -0.7, n=10, gap_s=1.1, closing=-1.) == -0.7


def test_under_45_mph_it_is_unchanged():
  p = coast_planner()
  v = FOLLOW_COAST_MIN_V - 0.1
  assert run(p, -0.7, n=10, v=v) == -0.7


def test_a_force_stop_line_the_mpc_brakes_for_is_never_coasted():
  # review: the stop line sets the source to cruise only while closer than the lead now, so it is checked on its own
  p = coast_planner(LongitudinalPlanSource.cruise)
  assert run(p, -0.7, n=10) == -0.7


def test_the_second_lead_is_coasted_only_when_it_passes_the_same_check():
  far = NS(present=True, dRel=3. * V, vLead=V - 1., aLeadK=0.)
  p = coast_planner(LongitudinalPlanSource.lead1)
  assert run(p, -0.7, n=20, lead2=far) == pytest.approx(FOLLOW_COAST_ACCEL)
  for lead2 in (NS(present=True, dRel=1.5 * V, vLead=V - 4., aLeadK=0.), NS(present=True, dRel=3. * V, vLead=V - 1., aLeadK=-0.6)):
    p = coast_planner()
    assert run(p, -0.7, n=10, lead2=lead2) == -0.7 and p.a_follow_coast is None


def test_losing_the_coast_check_ramps_down_to_the_mpc():
  p = coast_planner()
  run(p, -0.7, n=20)
  out = [run(p, -0.7, closing=4.) for _ in range(12)]
  assert out[0] == pytest.approx(FOLLOW_COAST_ACCEL - JX)
  assert all(b == pytest.approx(a - JX) for a, b in zip(out, out[1:], strict=False) if b > -0.7)
  assert out[-1] == -0.7 and p.a_follow_coast is None


@pytest.mark.parametrize("hard", [{"a": -1.0}, {"gap_s": 0.99}, {"present": False}, {"stop": True}, {"a_mpc": -1.0}, {"fcw": True},
                                  {"lead2": NS(present=True, dRel=2.5 * V, vLead=V - 1., aLeadK=-1.0)}])
def test_hard_exits_hand_the_mpc_back_at_once(hard):
  p = coast_planner()
  run(p, -0.7, n=20)
  if hard.pop('fcw', False):
    p.fcw = True
  a_mpc = hard.pop('a_mpc', -0.9)
  assert run(p, a_mpc, **hard) == a_mpc and p.a_follow_coast is None


def test_the_mpc_rising_past_the_hold_ends_it():
  p = coast_planner()
  run(p, -0.7, n=20)
  assert run(p, -0.1) == -0.1 and p.a_follow_coast is None


def test_without_openpilot_long_it_never_runs():
  p = coast_planner()
  p.CP.openpilotLongitudinalControl = False
  assert run(p, -0.7, n=10) == -0.7


def highway_sm(rel_v=-1.8, gap_s=1.8, a_lead=0.):
  sm = build_sm(v_ego=V, v_cruise_kph=130., a_ego=0., model_a=0.5)
  rs = messaging.new_message('radarState')
  l1 = rs.radarState.leadOne
  l1.present, l1.dRel, l1.vLead, l1.vRel, l1.aLeadK, l1.aLeadTau, l1.modelProb = True, gap_s * V, V + rel_v, rel_v, a_lead, 1.5, 1.
  sm['radarState'] = rs.radarState.as_reader()
  return sm


class NoCoastPlanner(LongitudinalPlanner):
  def follow_coast(self, a_mpc, v_ego, leads, stop):
    return a_mpc


def highway_planner(cls=LongitudinalPlanner):
  p = planner(cls)
  p.v_desired_filter.x = V
  return p


def test_in_the_planner_a_following_brake_becomes_a_coast():
  p, ref = highway_planner(), highway_planner(NoCoastPlanner)
  sent, sent_ref = [], []
  for _ in range(100):
    p.update(highway_sm(rel_v=-2.5, gap_s=1.7))
    ref.update(highway_sm(rel_v=-2.5, gap_s=1.7))
    sent.append(p.a_target_published)
    sent_ref.append(ref.a_target_published)
  assert min(sent_ref) < -0.45  # the stock MPC brakes here
  assert min(sent) > FOLLOW_COAST_ACCEL - 0.06  # caught as it crosses the coast, then held there


def test_in_the_planner_a_braking_lead_brakes_as_before():
  p, ref = highway_planner(), highway_planner(NoCoastPlanner)
  for _ in range(60):
    p.update(highway_sm(a_lead=-2.0))
    ref.update(highway_sm(a_lead=-2.0))
  assert p.a_target_published == pytest.approx(ref.a_target_published)


def test_in_the_planner_a_force_stop_line_ends_the_hold_at_once(monkeypatch):
  p = highway_planner()
  for _ in range(60):
    p.update(highway_sm(rel_v=-2.5, gap_s=1.7))
  assert p.a_follow_coast is not None
  monkeypatch.setattr(p.vision_force_stop, 'sample', lambda sm, *a, **k: StopPlan(model_ns=sm.logMonoTime['modelV2'], obstacle_m=200.))
  p.update(highway_sm(rel_v=-2.5, gap_s=1.7))
  assert p.a_follow_coast is None


def test_in_the_planner_disengaging_ends_the_hold():
  p = highway_planner()
  for _ in range(60):
    p.update(highway_sm(rel_v=-2.5, gap_s=1.7))
  assert p.a_follow_coast is not None
  sm = highway_sm(rel_v=-2.5, gap_s=1.7)
  sm['selfdriveState'] = build_sm(enabled=False)['selfdriveState']
  sm['controlsState'] = build_sm(enabled=False)['controlsState']
  p.update(sm)
  assert p.a_follow_coast is None
