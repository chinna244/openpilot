import pytest

from openpilot.cereal import messaging
from opendbc.car import structs
from opendbc.car.mazda.eps_model import UNITS_TO_COUNTS
from opendbc.car.mazda.values import CarControllerParams
from openpilot.sunnypilot.selfdrive.car.tests.fakes import FakeParams
from openpilot.sunnypilot.selfdrive.selfdrived.selfdrived_zp import AT_LIMIT_FRAMES, SelfdrivedZP

SteerControlType = structs.CarParams.SteerControlType


class Car:
  def __init__(self, control=SteerControlType.angle):
    self.zp = SelfdrivedZP(structs.CarParams(steerControlType=control), FakeParams())

  def run(self, share, limit=2208, v=6., request=90., wheel=60., lat=True, cause="none", saturated=False, frames=AT_LIMIT_FRAMES + 1):
    """share: the EPS's torque as a share of limit. Returns the last frame's answer."""
    CS = messaging.new_message('carState').carState
    CS.vEgo, CS.steeringAngleDeg = v, wheel
    sm = {s: getattr(messaging.new_message(s), s) for s in ('carStateSP', 'carControl', 'carOutput')}
    sm['carStateSP'].zoompilot.angleEps.appliedLimit = limit
    sm['carStateSP'].zoompilot.angleEps.cause = cause
    sm['carControl'].latActive = lat
    sm['carControl'].actuators.steeringAngleDeg = request
    sm['carOutput'].actuatorsOutput.torque = share * (limit or 2208) * UNITS_TO_COUNTS / CarControllerParams.STEER_MAX
    for _ in range(frames):
      ret = self.zp.steer_at_limit(CS, sm, saturated)
    return ret


@pytest.mark.parametrize("limit, v", [(2208, 4.), (1795, 10.), (961, 25.)])
@pytest.mark.parametrize("side", [-1, 1])
def test_the_limit_is_the_one_at_this_speed(limit, v, side):
  assert Car().run(side * 0.98, limit, v, request=side * 90., wheel=side * 60.)
  assert not Car().run(side * 0.96, limit, v, request=side * 90., wheel=side * 60., saturated=True)


def test_wheel_behind_while_torque_still_builds_is_silent():
  """Drive 9b at 303 s: 28 deg behind with half the torque, the car not turning yet."""
  assert not Car().run(0.53, wheel=21., request=49., saturated=True, frames=200)


def test_highway_limit_a_few_degrees_behind():
  """Drive 84 at 436 s."""
  assert Car().run(1., limit=961, v=24., request=13., wheel=10.)


def test_needs_the_time_in_a_row():
  car = Car()
  assert not car.run(1., frames=AT_LIMIT_FRAMES)
  assert not car.run(0.5, frames=1)
  assert not car.run(1., frames=AT_LIMIT_FRAMES)
  assert car.run(1., frames=1)


@pytest.mark.parametrize("off", [
  {"lat": False}, {"cause": "noTelemetry"}, {"v": 3.9}, {"wheel": 88.}, {"wheel": 120.}, {"request": -90., "wheel": -120.}])
def test_silent_when(off):
  assert not Car().run(1., saturated=True, **off)


@pytest.mark.parametrize("saturated", [False, True])
def test_unknown_limit_or_a_torque_car_keep_the_old_rule(saturated):
  assert Car().run(1., limit=0, saturated=saturated) == saturated
  assert Car(SteerControlType.torque).run(1., saturated=saturated) == saturated
