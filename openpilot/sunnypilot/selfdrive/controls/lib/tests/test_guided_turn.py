from types import SimpleNamespace as NS

import numpy as np
import pytest

from opendbc.car import structs
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls import controls_lateral_zp
from openpilot.sunnypilot.selfdrive.controls.controls_lateral_zp import ControlsLateralZP
from openpilot.sunnypilot.selfdrive.controls.lib.guided_turn import (GuidedTurn, HOLD_WHEEL, LEAD_MAX, LEAD_PER_PUSH, LEAD_S, MAX_ADD_V, MAX_SPEED,
                                                                      PUSH_BP, RETURN_SPEED, SIGNAL_FADE, SIGNAL_HOLD, TURN_IN_SPEED)

T = np.array(ModelConstants.T_IDXS)


def car(side=1., push=30., v=4., gas=False, left=None, right=None):
  return NS(vEgo=v, gasPressed=gas, steeringTorque=-push * side, leftBlinker=side < 0 if left is None else left,
            rightBlinker=side > 0 if right is None else right)


def model(end=1.5):
  """end: rad the drawn path ends turned, right positive"""
  return NS(orientation=NS(z=list(end * T / T[-1])))


class SM(dict):
  def __init__(self, alive=True, **kwargs):
    super().__init__(**kwargs)
    self.alive = {"modelV2": alive}


def lead(push):
  return min(LEAD_MAX, LEAD_PER_PUSH * (push - PUSH_BP[0]))


def drive(g, wheel, request, CS, md, lat=True):
  out = request
  for w in wheel:
    out = g.update(CS, md, lat, float(w), request)
  return out


@pytest.mark.parametrize("side", [1., -1.])
class TestGuidedTurn:
  @pytest.mark.parametrize("push", [15., 20., 30., 60.])
  def test_a_held_wheel_gets_a_target_ahead_by_the_push(self, side, push):
    out = drive(GuidedTurn(), [side * .05] * 150, side * .01, car(side, push), model(side * 1.5))
    assert out * side == pytest.approx(.05 + lead(push), abs=1e-4)

  @pytest.mark.parametrize("push, part", [(5., 0.), (10., .5)])
  def test_a_light_push_gets_part_of_it(self, side, push, part):
    out = drive(GuidedTurn(), [side * .05] * 150, side * .03, car(side, push), model(side * 1.5))
    assert out * side == pytest.approx(.03 + part * (.02 + lead(push)), abs=1e-4)

  @pytest.mark.parametrize("speed, part", [(.25, .75), (.5, .5), (1., 0.)])
  def test_the_lead_goes_as_the_wheel_turns_in(self, side, speed, part):
    rate = speed * TURN_IN_SPEED
    wheel = .05 + rate * .01 * np.arange(-149, 1)
    out = drive(GuidedTurn(), side * wheel, side * .02, car(side, 20.), model(side * 1.5))
    assert out * side == pytest.approx(min(.02 + .14, .05 + LEAD_S * rate + part * lead(20.)), abs=2e-3 if speed < 1. else 1e-3)

  def test_help_is_gone_when_the_wheel_comes_back(self, side):
    g, CS, md = GuidedTurn(), car(side), model(side * 1.5)
    drive(g, [side * .06] * 100, side * .03, CS, md)
    slow = RETURN_SPEED / 2      # coming back at half that speed: half the help
    out = drive(GuidedTurn(), side * (.06 - slow * .01 * np.arange(101)), side * .03, CS, md) * side
    assert out == pytest.approx(.03 + (.06 - slow - LEAD_S * slow + LEAD_MAX - .03) / 2, abs=2e-3)
    seen = [drive(g, [w], side * .03, CS, md) * side for w in side * (.06 - .1 * .01 * np.arange(1, 25))]
    assert np.diff(seen).max() < 1e-9 and seen[-1] < .036      # 0.1 1/m per s back

  def test_no_help(self, side):
    wheel, md = side * np.linspace(0., .04, 80), model(side * 1.5)
    for CS in (car(side, push=0.), car(side, push=-30.), car(side, v=MAX_SPEED), car(side, left=False, right=False),
               car(side, left=True, right=True), car(side, left=side > 0, right=side < 0)):
      assert drive(GuidedTurn(), wheel, side * .01, CS, md) == side * .01
    assert drive(GuidedTurn(), wheel, side * .01, car(side), md, lat=False) == side * .01
    assert drive(GuidedTurn(), wheel, side * .01, car(side), NS(orientation=NS(z=[]))) == side * .01

  def test_wheel_and_path_have_to_turn_toward_the_signal(self, side):
    CS = car(side)
    for wheel, end, some in ((.004, 1.5, False), (.010, 1.5, True), (-.05, 1.5, False), (.05, 0., False), (.05, .3, False), (.05, -1.5, False)):
      out = drive(GuidedTurn(), [side * wheel] * 80, side * -.02, CS, model(side * end))      # end 0: around a parked car, or a lane change
      assert (out != side * -.02) == some, (wheel, end)

  def test_a_hand_against_the_turn_ends_it_faster(self, side):
    def left_after(push, frames):
      g, md = GuidedTurn(), model(side * 1.5)
      full = drive(g, [side * .05] * 100, side * .01, car(side), md) - side * .01
      return (drive(g, [side * .05] * frames, side * .01, car(side, push), md) - side * .01) / full
    assert left_after(-30., 10) < .06 < .2 < left_after(0., 10)

  def test_never_under_the_request(self, side):
    assert drive(GuidedTurn(), [side * .03] * 100, side * .09, car(side), model(side * 1.5)) == side * .09

  def test_gas_changes_nothing(self, side):
    wheel, md = side * np.linspace(0., .04, 80), model(side * 1.5)
    assert drive(GuidedTurn(), wheel, side * .01, car(side, gas=True), md) == drive(GuidedTurn(), wheel, side * .01, car(side), md)

  def test_starts_over_after_a_break(self, side):
    g, md = GuidedTurn(), model(side * 1.5)
    drive(g, [side * .02] * 80, side * .01, car(side), md)
    drive(g, [side * .02] * (round(SIGNAL_FADE * 100) + 1), side * .01, car(side, left=False, right=False), md)      # the wheel is not far over
    assert g.share == g.lead == g.turning == 0.
    assert .01 < g.update(car(side), md, True, side * .02, side * .01) * side < .015
    drive(g, [side * .05] * 80, side * .01, car(side), md)
    drive(g, [side * .05] * round((SIGNAL_HOLD + SIGNAL_FADE) * 100 - 5), side * .01, car(side, left=False, right=False), md)      # nearly faded
    drive(g, [side * .05], side * .01, car(side), md, lat=False)
    assert drive(g, [side * .05] * 20, side * .01, car(side), md) == drive(GuidedTurn(), [side * .05] * 20, side * .01, car(side), md)      # as a new one

  def test_the_signal_cancels_itself_in_the_turn(self, side):
    g, md, off, both = GuidedTurn(), model(side * 1.5), car(side, left=False, right=False), car(side, left=True, right=True)
    n, fade = round(SIGNAL_HOLD * 100), round(SIGNAL_FADE * 100)
    def ends_softly(wheel, CS):
      out, turning = np.array([(drive(g, [side * wheel], side * .01, CS, md) * side, g.turning) for _ in range(fade + 1)]).T
      assert np.abs(np.diff(turning)).max() < .05 and turning[fade // 2] == pytest.approx(.5, abs=.05)
      assert out[-1] == .01 and np.abs(np.diff(out)).max() < .002 and g.share == g.lead == g.turning == 0.
    def turned(far=.05):
      return drive(g, [side * far] * 100, side * .01, car(side), md)
    turned()
    assert drive(g, [side * .05] * n, side * .01, off, md) * side == pytest.approx(.05 + LEAD_MAX, abs=1e-3)
    ends_softly(.05, off)
    turned(HOLD_WHEEL - .001)
    ends_softly(HOLD_WHEEL - .001, off)      # the wheel is no longer far over
    turned()
    ends_softly(.05, both)      # hazard lights
    turned()
    assert drive(g, [side * .05], side * .01, car(-side, push=-30.), md) == side * .01 and g.share < .2      # the other signal: at once
    turned()
    assert drive(g, [side * .05], side * .01, car(side), NS(orientation=NS(z=[]))) == side * .01
    assert g.share == g.lead == g.turning == 0.      # nothing is left over from before a bad model frame
    assert drive(GuidedTurn(), [side * .05] * 50, side * .01, off, md) == side * .01      # never without a signal first

  @pytest.mark.parametrize("wheel, off", [(.022, 45), (.05, round((SIGNAL_HOLD + SIGNAL_FADE) * 100) - 5)])
  @pytest.mark.parametrize("hazard", [False, True])
  def test_the_signal_comes_back_in_the_fade(self, side, wheel, off, hazard):
    g, md, none = GuidedTurn(), model(side * 1.5), car(side, left=hazard, right=hazard)
    drive(g, [side * wheel] * 100, side * .01, car(side), md)
    out = [drive(g, [side * wheel], side * .01, none, md) for _ in range(45 if hazard else off)]
    out += [drive(g, [side * wheel], side * .01, car(side), md) for _ in range(80)]
    assert min(np.array(out) * side) < .02 and np.abs(np.diff(out)).max() < .002
    assert out[-1] * side == pytest.approx(wheel + LEAD_MAX, abs=1e-3)

  @pytest.mark.parametrize("v, most", [(1., .14), (2., .14), (4.5, .09), (8., .09)])
  def test_most_by_speed(self, side, v, most):
    out = drive(GuidedTurn(), [side * .2] * 120, side * .01, car(side, v=v), model(side * 1.5))
    assert out * side == pytest.approx(.01 + most, abs=1e-4)

  def test_a_short_hesitation_is_not_a_step(self, side):
    g, CS, md = GuidedTurn(), car(side), model(side * 1.5)
    drive(g, side * np.linspace(.04, .06, 100), side * .02, CS, md)
    wheel = .06 + np.r_[-.0114 * .01 * np.arange(1, 16), -.0114 * .15 + .0114 * .01 * np.arange(1, 16), np.zeros(30)]
    out = np.array([g.update(CS, md, True, float(side * w), side * .02) for w in wheel]) * side
    assert np.abs(np.diff(out)).max() < .008

  def test_a_let_go_wheel_is_not_a_step(self, side):
    g, md = GuidedTurn(), model(side * 1.5)
    out = [drive(g, [side * .06] * 100, side * .02, car(side), md)] + [drive(g, [side * .06], side * .02, car(side, push=0.), md) for _ in range(60)]
    assert np.abs(np.diff(out)).max() < .008 and out[-1] == pytest.approx(side * .02, abs=3e-4)

  def test_not_finite(self, side):
    wheel, nan, good = [side * .04] * 80, float("nan"), model(side * 1.5)
    assert drive(GuidedTurn(), wheel, side * .01, car(side), NS(orientation=NS(z=[nan] * len(T)))) == side * .01
    g = GuidedTurn()
    drive(g, wheel, side * .01, car(side), good)
    assert g.update(car(side, push=nan), good, True, side * .04, side * .01) == side * .01
    assert g.update(car(side), good, True, nan, side * .01) == side * .01
    assert np.isfinite(drive(g, [side * .04] * 20, side * .01, car(side), good))


def test_hook():
  CP = structs.CarParams(brand="mazda", steerControlType=structs.CarParams.SteerControlType.angle)
  zp = ControlsLateralZP(CP)
  zp.lane_change_smoothing = NS(reset=lambda: None, update=lambda *a: 1.)
  md = model()

  def frames(live, alive=True):
    out = 0.
    with pytest.MonkeyPatch.context() as mp:
      mp.setattr(controls_lateral_zp, "maneuver_plan_live", lambda sm: live)
      mp.setattr(controls_lateral_zp, "clip_curvature_rate", lambda v, prev, new, jerk: new)
      for w in np.linspace(0., .04, 80):
        zp.curvature = float(w)
        sm = SM(alive, carState=car(), modelV2=md)
        out = zp.lane_change_curvature(sm, True, 4., .01, .01)
    return out

  assert frames(False) > .035
  assert zp.guided_turn.share > 0.
  assert frames(True) == .01
  assert zp.guided_turn.share == 0.
  assert frames(False) > .035
  assert frames(False, alive=False) == .01      # a frozen model gives none
  assert zp.guided_turn.share == 0.


@pytest.mark.parametrize("brand, steer, on", [("mazda", "angle", True), ("mazda", "torque", False), ("tesla", "angle", False)])
def test_only_the_mazda_angle_eps(brand, steer, on):
  CP = structs.CarParams(brand=brand, steerControlType=getattr(structs.CarParams.SteerControlType, steer))
  assert (ControlsLateralZP(CP).guided_turn is not None) == on


@pytest.mark.parametrize("push, end, turning", [(30., 1.5, True), (0., 1.5, False), (-30., 1.5, False), (30., .3, False), (30., 0., False)])
def test_only_a_turn_ends_the_lane_change_slowdown(push, end, turning):
  md = model(end)      # a lane change: straight again
  CP = structs.CarParams(brand="mazda", steerControlType=structs.CarParams.SteerControlType.angle)
  zp, jerks = ControlsLateralZP(CP), []
  zp.lane_change_smoothing = NS(reset=lambda: None, update=lambda *a: .15)
  with pytest.MonkeyPatch.context() as mp:
    mp.setattr(controls_lateral_zp, "maneuver_plan_live", lambda sm: False)
    mp.setattr(controls_lateral_zp, "clip_curvature_rate", lambda v, prev, new, jerk: jerks.append(jerk) or new)
    for w in np.linspace(0., .04, 160):
      zp.curvature = float(w)
      zp.lane_change_curvature(SM(carState=car(push=push, v=8.), modelV2=md), True, 8., .01, .01)
  assert jerks[0] == .15 and max(np.abs(np.diff(jerks))) <= .1
  assert (jerks[-1] > .99) == turning and (turning or set(jerks) == {.15})


def test_never_past_the_wheel_by_more_than_the_push_gives_and_never_under_the_request():
  rng = np.random.default_rng(0)
  g, w, helped, hist = GuidedTurn(), 0., 0, []
  for k in range(60000):
    if k % 60 == 0:
      side, push, v, rate = rng.choice([-1., 1.]), rng.uniform(-60, 60), rng.uniform(0., 10.), rng.uniform(-.2, .2)
      request, end, gas, lat = rng.uniform(-.15, .15), rng.uniform(-2., 2.), rng.random() < .1, rng.random() < .9
    w = float(np.clip(w + rate * .01, -.2, .2))
    hist = (hist + [w])[-11:]
    out = g.update(car(side, push, v, gas), model(end), lat, w, request)
    add = (out - request) * side
    assert add >= 0. and 0. <= g.share <= 1. and 0. <= g.turning <= g.share and 0. <= g.lead <= LEAD_MAX
    if add > 1e-12:
      helped += 1
      assert lat and v < MAX_SPEED and add <= max(MAX_ADD_V) + 1e-9
      assert out * side <= w * side + max(abs(w - h) for h in hist) + LEAD_MAX + 1e-9
  assert helped > 2000
