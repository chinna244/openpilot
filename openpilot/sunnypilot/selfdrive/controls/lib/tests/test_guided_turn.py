from types import SimpleNamespace as NS

import numpy as np
import pytest

from opendbc.car import structs
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls import controls_lateral_zp
from openpilot.sunnypilot.selfdrive.controls.controls_lateral_zp import ControlsLateralZP
from openpilot.sunnypilot.selfdrive.controls.lib.guided_turn import GuidedTurn, HOLD_WHEEL, LEAD_S, MAX_ADD_V, MAX_SPEED, RETURN_SPEED, SIGNAL_FADE, SIGNAL_HOLD

T = np.array(ModelConstants.T_IDXS)


def car(side=1., push=30., v=4., gas=False, left=None, right=None):
  return NS(vEgo=v, gasPressed=gas, steeringTorque=-push * side, leftBlinker=side < 0 if left is None else left,
            rightBlinker=side > 0 if right is None else right)


def model(curvature, v=4.):
  return NS(orientation=NS(z=list(curvature * v * T)), orientationRate=NS(z=[curvature * v] * len(T)))


def drive(g, wheel, request, CS, md, lat=True):
  out = request
  for w in wheel:
    out = g.update(CS, md, lat, float(w), request)
  return out


@pytest.mark.parametrize("side", [1., -1.])
class TestGuidedTurn:
  def test_target_keeps_up_with_a_turning_wheel(self, side):
    wheel = side * np.linspace(0., .04, 81)      # 0.05 1/m per s
    out = drive(GuidedTurn(), wheel, side * .01, car(side), model(side * .1))
    assert out * side == pytest.approx(min(.04 + LEAD_S * .05, .01 + MAX_ADD_V[1] + .5 / 2.5 * (MAX_ADD_V[0] - MAX_ADD_V[1])), abs=1e-4)

  def test_help_is_gone_when_the_wheel_comes_back(self, side):
    g, CS, md = GuidedTurn(), car(side), model(side * .1)
    drive(g, side * np.linspace(0., .05, 80), side * .03, CS, md)
    held = drive(g, [side * .05] * 20, side * .03, CS, md) * side
    assert held == pytest.approx(.05, abs=1e-4)      # a held wheel is held: no lead over it
    slow = RETURN_SPEED / 2      # coming back at half that speed: half the help
    g2 = GuidedTurn()
    out = drive(g2, side * (.06 - slow * .01 * np.arange(101)), side * .03, CS, md) * side
    assert out == pytest.approx(.03 + (.06 - slow - LEAD_S * slow - .03) / 2, abs=1e-4)
    back = np.linspace(.05, .04, 11)[1:]
    assert drive(g, side * back, side * .03, CS, md) == side * .03      # 0.1 1/m per s back: none left

  def test_no_help(self, side):
    wheel, md = side * np.linspace(0., .04, 80), model(side * .1)
    for CS in (car(side, push=0.), car(side, push=-30.), car(side, v=MAX_SPEED), car(side, left=False, right=False),
               car(side, left=True, right=True), car(side, left=side > 0, right=side < 0)):
      assert drive(GuidedTurn(), wheel, side * .01, CS, md) == side * .01
    assert drive(GuidedTurn(), wheel, side * .01, car(side), md, lat=False) == side * .01
    assert drive(GuidedTurn(), wheel, side * .01, car(side), model(0.)) == side * .01       # the path shows no turn
    assert drive(GuidedTurn(), wheel, side * .01, car(side), NS(orientation=NS(z=[]), orientationRate=NS(z=[]))) == side * .01

  def test_gas_changes_nothing(self, side):
    wheel, md = side * np.linspace(0., .04, 80), model(side * .1)
    assert drive(GuidedTurn(), wheel, side * .01, car(side, gas=True), md) == drive(GuidedTurn(), wheel, side * .01, car(side), md)

  def test_starts_over_after_a_break(self, side):
    g, md = GuidedTurn(), model(side * .1)
    drive(g, side * np.linspace(0., .02, 80), side * .01, car(side), md)
    drive(g, [side * .02] * (round(SIGNAL_FADE * 100) + 1), side * .01, car(side, left=False, right=False), md)      # the wheel is not far over
    first = g.update(car(side), md, True, side * .02, side * .01) * side
    assert .01 < first < .015

  def test_the_signal_cancels_itself_in_the_turn(self, side):
    g, md, off, both = GuidedTurn(), model(side * .1), car(side, left=False, right=False), car(side, left=True, right=True)
    n, fade = round(SIGNAL_HOLD * 100), round(SIGNAL_FADE * 100)
    def ends_softly(g, wheel, CS):
      out = np.array([drive(g, [side * wheel], side * .01, CS, md) for _ in range(fade + 1)]) * side
      assert out[-1] == .01 and np.abs(np.diff(out)).max() < .002 and g.share == g.turning == 0.
    def turned(far=.05):
      return drive(g, side * np.linspace(0., far, 80), side * .01, car(side), md)
    turned()
    assert drive(g, [side * .05] * n, side * .01, off, md) * side == pytest.approx(.05, abs=1e-3)
    ends_softly(g, .05, off)
    turned(HOLD_WHEEL - .001)
    ends_softly(g, HOLD_WHEEL - .001, off)      # the wheel is no longer far over
    turned()
    ends_softly(g, .05, both)      # hazard lights
    turned()
    assert drive(g, [side * .05], side * .01, car(-side, push=-30.), md) == side * .01 and g.share < .2      # the other signal: at once
    turned()
    assert drive(g, [side * .05], side * .01, car(side), NS(orientation=NS(z=[]), orientationRate=NS(z=[]))) == side * .01
    assert g.share == g.turning == 0.      # nothing is left over from before a bad model frame
    assert drive(GuidedTurn(), [side * .05] * 50, side * .01, off, md) == side * .01      # never without a signal first

  @pytest.mark.parametrize("v, most", [(1., .07), (2., .07), (4.5, .045), (8., .045)])
  def test_most_by_speed(self, side, v, most):
    out = drive(GuidedTurn(), [side * .15] * 120, side * .01, car(side, v=v), model(side * .2, v))
    assert out * side == pytest.approx(.01 + most, abs=1e-4)

  def test_path_and_wheel_have_to_turn_toward_the_signal(self, side):
    CS = car(side)
    assert drive(GuidedTurn(), [side * .004] * 80, side * -.02, CS, model(side * .1)) == side * -.02       # a lane change's wheel
    assert drive(GuidedTurn(), [side * .04] * 80, side * -.02, CS, model(side * .004)) == side * -.02

    # a lane change: wheel, path and request all away from the signal
    assert drive(GuidedTurn(), [side * -.03] * 80, side * -.06, CS, model(side * -.03)) == side * -.06

  def test_a_short_hesitation_is_not_a_step(self, side):
    g, CS, md = GuidedTurn(), car(side), model(side * .1)
    drive(g, side * np.linspace(.04, .06, 100), side * .02, CS, md)
    wheel = .06 + np.r_[-.0114 * .01 * np.arange(1, 16), -.0114 * .15 + .0114 * .01 * np.arange(1, 16), np.zeros(30)]
    out = np.array([g.update(CS, md, True, float(side * w), side * .02) for w in wheel]) * side
    assert np.abs(np.diff(out)).max() < .006

  def test_path_takes_off_the_yaw_rate_it_starts_from(self, side):
    md = NS(orientation=NS(z=list(side * .06 * 4. * T)), orientationRate=NS(z=[side * .08 * 4.] * len(T)))
    out = drive(GuidedTurn(), [side * .08] * 80, side * .02, car(side), md)
    assert out * side == pytest.approx(2 * .06 - .08, abs=1e-4)

  @pytest.mark.parametrize("push, part", [(5., 0.), (10., .5), (15., 1.)])
  def test_push(self, side, push, part):
    out = drive(GuidedTurn(), [side * .05] * 120, side * .03, car(side, push), model(side * .1))
    assert out * side == pytest.approx(.03 + part * .02, abs=1e-4)

  def test_not_finite(self, side):
    wheel, nan = side * np.linspace(0., .04, 80), float("nan")
    good = model(side * .1)
    bad = NS(z=[nan] * len(T))
    for md in (NS(orientation=bad, orientationRate=good.orientationRate), NS(orientation=good.orientation, orientationRate=bad)):
      assert drive(GuidedTurn(), wheel, side * .01, car(side), md) == side * .01
    g = GuidedTurn()
    drive(g, wheel, side * .01, car(side), good)
    assert g.update(car(side, push=nan), good, True, side * .04, side * .01) == side * .01
    assert g.update(car(side), good, True, nan, side * .01) == side * .01
    assert np.isfinite(drive(g, [side * .04] * 20, side * .01, car(side), good))


def test_hook():
  CP = structs.CarParams(brand="mazda", steerControlType=structs.CarParams.SteerControlType.angle)
  zp = ControlsLateralZP(CP)
  zp.lane_change_smoothing = NS(reset=lambda: None, update=lambda *a: 1.)
  md = model(.1)

  def frames(live):
    out = 0.
    with pytest.MonkeyPatch.context() as mp:
      mp.setattr(controls_lateral_zp, "maneuver_plan_live", lambda sm: live)
      mp.setattr(controls_lateral_zp, "clip_curvature_rate", lambda v, prev, new, jerk: new)
      for w in np.linspace(0., .04, 80):
        zp.curvature = float(w)
        sm = {"carState": car(), "modelV2": md}
        out = zp.lane_change_curvature(sm, True, 4., .01, .01)
    return out

  assert frames(False) > .035
  assert zp.guided_turn.share > 0.
  assert frames(True) == .01
  assert zp.guided_turn.share == 0.


@pytest.mark.parametrize("brand, steer, on", [("mazda", "angle", True), ("mazda", "torque", False), ("tesla", "angle", False)])
def test_only_the_mazda_angle_eps(brand, steer, on):
  CP = structs.CarParams(brand=brand, steerControlType=getattr(structs.CarParams.SteerControlType, steer))
  assert (ControlsLateralZP(CP).guided_turn is not None) == on


@pytest.mark.parametrize("push, end, turning", [(30., 1.5, True), (0., 1.5, False), (-30., 1.5, False), (30., .3, False), (30., 0., False)])
def test_only_a_turn_ends_the_lane_change_slowdown(push, end, turning):
  md = model(.1, 8.)
  md.orientation.z = [min(z, .5) for z in md.orientation.z[:-1]] + [end]      # end: where the drawn path points at last (a lane change: straight again)
  CP = structs.CarParams(brand="mazda", steerControlType=structs.CarParams.SteerControlType.angle)
  zp, jerks = ControlsLateralZP(CP), []
  zp.lane_change_smoothing = NS(reset=lambda: None, update=lambda *a: .15)
  with pytest.MonkeyPatch.context() as mp:
    mp.setattr(controls_lateral_zp, "maneuver_plan_live", lambda sm: False)
    mp.setattr(controls_lateral_zp, "clip_curvature_rate", lambda v, prev, new, jerk: jerks.append(jerk) or new)
    for w in np.linspace(0., .04, 160):
      zp.curvature = float(w)
      zp.lane_change_curvature({"carState": car(push=push, v=8.), "modelV2": md}, True, 8., .01, .01)
  assert jerks[0] == .15 and max(np.abs(np.diff(jerks))) <= .1
  assert (jerks[-1] > .99) == turning and (turning or set(jerks) == {.15})


def test_never_more_than_wheel_path_and_cap_never_less_than_the_request():
  rng = np.random.default_rng(0)
  g, w, helped = GuidedTurn(), 0., 0
  hist = []
  for k in range(60000):
    if k % 60 == 0:
      side, push, v, rate = rng.choice([-1., 1.]), rng.uniform(-40, 40), rng.uniform(0., 10.), rng.uniform(-.2, .2)
      request, path, gas, lat = rng.uniform(-.15, .15), rng.uniform(-.25, .25), rng.random() < .1, rng.random() < .9
    w = float(np.clip(w + rate * .01, -.2, .2))
    on = lat and v < MAX_SPEED
    hist = (hist + [w])[-11:]
    out = g.update(car(side, push, v, gas), model(path, max(v, 1.)), lat, w, request)
    add = (out - request) * side
    assert add >= 0.
    if add > 1e-12:
      helped += 1
      assert on and add <= max(MAX_ADD_V) + 1e-9
      assert out * side <= path * side + 1e-6
      assert out * side <= w * side + max(abs(w - h) for h in hist) + 1e-9
  assert helped > 2000
