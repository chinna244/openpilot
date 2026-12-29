import numpy as np
import pytest

from openpilot.cereal import messaging
from openpilot.selfdrive.controls.tests import test_cruise_handover as H
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.vision_force_stop.force_stop import StopPlan

T_IDXS = np.asarray(ModelConstants.T_IDXS)


def low_speed_sm(v, vel, pos, gas=False, model_a=0., lead=None):
  sm = H.build_sm(v_cruise_kph=40., a_ego=-0.3, gas=gas, model_a=model_a, lead=lead)
  cs = messaging.new_message('carState')
  cs.carState.vEgo, cs.carState.aEgo, cs.carState.vCruise, cs.carState.vCruiseCluster = v, -0.3, 40., 40.
  cs.carState.gasPressed = gas
  sm['carState'] = cs.carState.as_reader()
  md = messaging.new_message('modelV2')
  md.modelV2.init('leadsV3', 3)  # modeld always fills three; upstream's MPC reads the first two
  for model_lead in md.modelV2.leadsV3:
    model_lead.a = [0.] * 6
  md.modelV2.orientationRate.z = [0.01] * 33
  md.modelV2.velocity.x, md.modelV2.position.x = [float(x) for x in vel], [float(x) for x in pos]
  md.modelV2.position.t = [float(t) for t in T_IDXS[:len(pos)]]  # the accel boost reads the plan's average speed off it
  md.modelV2.action.desiredAcceleration = model_a
  md.modelV2.meta.disengagePredictions.gasPressProbs = [0., 0.]
  sm['modelV2'] = md.modelV2.as_reader()
  return sm


@pytest.mark.parametrize('brand,v,expected', [('mazda', 0.64, False), ('mazda', 0.2, True), ('toyota', 0.64, True), ('hyundai', 0.64, True)])
def test_force_stop_asks_for_the_stopping_state_only_under_the_stopping_speed(monkeypatch, brand, v, expected):
  # route 59 t=227.8: ForceStop's stop at 0.64 m/s put Mazda in STOPPING and the -1.0 command barely slowed the car;
  # other brands keep ForceStop's stop at any speed
  p = H.planner()
  p.CP.brand = brand
  sm = low_speed_sm(v, np.full(len(T_IDXS), v), v * T_IDXS, model_a=0.1)
  monkeypatch.setattr(p.vision_force_stop, 'sample', lambda *args, **kwargs: StopPlan(model_ns=0, forcing=True, should_stop=True, speed_ceiling_mps=0.))
  for _ in range(60):
    p.update(sm)
  assert p.output_should_stop == expected
  assert p.output_a_target < 0.


def test_the_decel_a_sign_needs_is_asked_for_within_its_jerk_and_let_go(monkeypatch):
  p = H.planner()
  sm = low_speed_sm(6., np.full(len(T_IDXS), 6.), 6. * T_IDXS, model_a=0.1)
  stop = {'accel': None}
  monkeypatch.setattr(p.vision_force_stop, 'sample', lambda *args, **kwargs: StopPlan(model_ns=0, forcing=stop['accel'] is not None,
                                                                                      stop_accel=stop['accel']))
  for _ in range(40):
    p.update(sm)
  before = p.a_target_published
  assert before > -1.
  stop['accel'] = -2.5
  seen = []
  for _ in range(40):
    p.update(sm)
    seen.append(p.a_target_published)
  assert seen[-1] == pytest.approx(-2.5, abs=1e-3)
  assert min(np.diff([before] + seen)) >= -4. * p.dt - 1e-3
  stop['accel'] = -1.
  p.update(sm)
  assert p.a_force_stop == pytest.approx(-2.5 + 4. * p.dt)  # eased off, no step
  stop['accel'] = None
  p.update(sm)
  assert p.a_force_stop is None  # the forced stop is over: at once
