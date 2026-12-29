import random
import numpy as np

from openpilot.common.test import OpenpilotTestCase
from openpilot.common.parameterized import parameterized
from openpilot.cereal import messaging
from openpilot.selfdrive.locationd.paramsd import VehicleParamsLearner, retrieve_initial_vehicle_params, ROLL_MAX_DELTA
from openpilot.selfdrive.locationd.models.car_kf import CarKalman
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from opendbc.car.structs import car
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR

ROLL_TOLERANCE = np.radians(0.2)
PAUSED = [({"angle": 90.0},), ({"speed": 0.5},), ({"reverse": True},)]
UNUSABLE = [({"roll_std": 0.1},), ({"sensors_ok": False},), ({"posenet_ok": False},)]


def get_random_vehicle_parameters(CP):
  msg = messaging.new_message("vehicleParameters")
  msg.vehicleParameters.steerRatio = (random.random() + 0.5) * CP.steerRatio
  msg.vehicleParameters.stiffnessFactor = random.random()
  msg.vehicleParameters.angleOffsetAverageDeg = random.random()
  msg.vehicleParameters.debugFilterState.std = [random.random() for _ in range(CarKalman.P_initial.shape[0])]
  return msg


class RollScenario:
  def __init__(self):
    CP = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
    self.learner = VehicleParamsLearner(CP, CP.steerRatio, 1.0, 0.0)
    self.t = 0.0

  def drive(self, seconds, roll, angle=0.0, speed=10.0, reverse=False, roll_std=0.005, sensors_ok=True, posenet_ok=True):
    msgs = []
    for _ in range(round(seconds / DT_MDL)):
      self.t += DT_MDL
      cs = messaging.new_message("carState").carState
      cs.vEgo, cs.steeringAngleDeg = speed, angle
      cs.gearShifter = car.CarState.GearShifter.reverse if reverse else car.CarState.GearShifter.drive
      self.learner.handle_log(self.t, "carState", cs)

      dm = messaging.new_message("deviceMotion").deviceMotion
      dm.timestamp = int(self.t * 1e9)
      dm.orientationNED.x, dm.orientationNED.xStd, dm.orientationNED.valid = roll, roll_std, True
      dm.angularVelocityDevice.zStd, dm.angularVelocityDevice.valid = 0.01, True
      dm.sensorsOK, dm.posenetOK, dm.inputsOK = sensors_ok, posenet_ok, True
      self.learner.handle_log(self.t, "deviceMotion", dm)
      msgs.append(self.learner.get_msg(True).vehicleParameters)
    return msgs


class TestParamsd(OpenpilotTestCase):
  def test_read_saved_params(self):
    params = Params()

    CP = car.CarParams(carFingerprint="HONDA_CIVIC", steerRatio=15.38)

    msg = get_random_vehicle_parameters(CP)
    params.put("LiveParametersV2", msg.to_bytes(), block=True)
    params.put("CarParamsPrevRoute", CP.to_bytes(), block=True)

    sr, sf, offset, p_init = retrieve_initial_vehicle_params(params, CP, replay=True, debug=True)
    np.testing.assert_allclose(sr, msg.vehicleParameters.steerRatio)
    np.testing.assert_allclose(sf, msg.vehicleParameters.stiffnessFactor)
    np.testing.assert_allclose(offset, msg.vehicleParameters.angleOffsetAverageDeg)
    np.testing.assert_equal(p_init.shape, CarKalman.P_initial.shape)
    np.testing.assert_allclose(np.diagonal(p_init), msg.vehicleParameters.debugFilterState.std)

  @parameterized.expand(PAUSED)
  def test_roll_while_paused(self, paused):
    s = RollScenario()
    before = s.drive(10, 0.02)[-1]
    msgs = s.drive(5, 0.08, **paused)

    # the roll follows the road, the learned values don't move
    assert abs(msgs[-1].roll - 0.08) < ROLL_TOLERANCE
    assert max(abs(np.diff([before.roll] + [m.roll for m in msgs]))) < ROLL_MAX_DELTA + 1e-6
    for m in msgs:
      assert m.valid
      assert (m.steerRatio, m.stiffnessFactor, m.angleOffsetDeg, m.angleOffsetAverageDeg) == \
             (before.steerRatio, before.stiffnessFactor, before.angleOffsetDeg, before.angleOffsetAverageDeg)

    # no step when the filter resumes
    for m in s.drive(2, 0.08):
      assert abs(m.roll - 0.08) < ROLL_TOLERANCE

  @parameterized.expand(UNUSABLE)
  def test_unusable_roll_while_paused(self, unusable):
    s = RollScenario()
    s.drive(10, 0.02)
    s.drive(2, 0.08, angle=90.0)

    # the last good roll is kept
    for m in s.drive(5, 0.0, angle=90.0, **unusable) + s.drive(2, 0.08, angle=90.0):
      assert abs(m.roll - 0.08) < ROLL_TOLERANCE

  def test_roll_smoothing_while_paused(self):
    steps = []
    for angle in (0.0, 90.0):
      s = RollScenario()
      before = s.drive(10, 0.02)[-1]
      steps.append(s.drive(DT_MDL, 0.03, angle=angle)[-1].roll - before.roll)

    # a jump of the localizer's roll is smoothed as much as when the filter runs
    assert 0.001 < steps[1] < 0.005
    assert abs(steps[1] - steps[0]) < 0.001
