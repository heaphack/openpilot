import math
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.locationd.helpers import mount_roll_offset
from openpilot.selfdrive.locationd import paramsd
from openpilot.selfdrive.locationd.models.car_kf import CarKalman, ObservationKind
from openpilot.selfdrive.locationd.torqued import TorqueEstimator


class FakeParams:
  def __init__(self, value=None, error=None):
    self.value, self.error = value, error

  def get(self, key, return_default=False):
    assert key == "RollMountOffsetDeg" and return_default
    if self.error is not None:
      raise self.error
    return 0.0 if self.value is None else self.value


class FakeKalman:
  """records observations; the generated filter is built for the device"""
  initial_x = CarKalman.initial_x
  P_initial = CarKalman.P_initial

  def __init__(self, generated_dir):
    self.x = self.initial_x.copy()
    self.observed = []
    self.filter = SimpleNamespace(set_filter_time=lambda t: None, reset_rewind=lambda: None)

  def set_globals(self, **kwargs):
    pass

  def init_state(self, state, covs, filter_time=None):
    pass

  def predict_and_observe(self, t, kind, data, R=None):
    self.observed.append((kind, data))


def device_motion(roll, timestamp=50_000_000):
  motion = log.DeviceMotion.new_message(inputsOK=True, sensorsOK=True, posenetOK=True, timestamp=timestamp)
  motion.orientationNED.valid = motion.angularVelocityDevice.valid = True
  motion.orientationNED.x = roll
  motion.orientationNED.xStd = math.radians(0.4)
  motion.orientationNED.yStd = motion.orientationNED.zStd = math.radians(0.4)
  motion.angularVelocityDevice.xStd = motion.angularVelocityDevice.yStd = motion.angularVelocityDevice.zStd = 0.01
  return motion


class TestMountRollOffset(OpenpilotTestCase):
  def test_read(self):
    self.assertEqual(mount_roll_offset(FakeParams()), 0.)
    self.assertAlmostEqual(mount_roll_offset(FakeParams(1.02)), math.radians(1.02))
    self.assertAlmostEqual(mount_roll_offset(FakeParams(-5.0)), math.radians(-5.0))
    for value in (5.01, -7., math.nan, math.inf):
      with self.subTest(value=value):
        self.assertEqual(mount_roll_offset(FakeParams(value)), 0.)
    # a parameter library without the key: the processes still start
    self.assertEqual(mount_roll_offset(FakeParams(error=KeyError("RollMountOffsetDeg"))), 0.)

  def test_paramsd_observes_road_roll(self):
    offset, device_roll = math.radians(1.02), math.radians(3.)
    CP = car.CarParams(steerRatio=15., wheelbase=2.7, centerToFront=1.2, rotationalInertiaPerMass=1., tireStiffnessFrontPerMass=1.,
                       tireStiffnessRearPerMass=1.)
    with patch.object(paramsd, 'CarKalman', FakeKalman):
      for roll_offset, expected in ((0., device_roll), (offset, device_roll - offset)):
        with self.subTest(roll_offset=roll_offset):
          learner = paramsd.VehicleParamsLearner(CP, 15., 1., 0., roll_offset=roll_offset)
          learner.handle_log(0., 'carState', car.CarState(vEgo=20., gearShifter='drive'))
          for i in range(1, 200):  # past ROLL_MAX_DELTA's 1 deg/s ramp from 0
            learner.handle_log(i * DT_MDL, 'deviceMotion', device_motion(device_roll, i * 50_000_000))
          rolls = [data[0, 0] for kind, data in learner.kf.observed if kind == ObservationKind.ROAD_ROLL]
          self.assertAlmostEqual(rolls[-1], expected, places=6)

  def test_paramsd_default_is_no_offset(self):
    with patch.object(paramsd, 'CarKalman', FakeKalman):
      learner = paramsd.VehicleParamsLearner(car.CarParams(steerRatio=15.), 15., 1., 0.)
    self.assertEqual(learner.roll_offset, 0.)

  def test_torqued_lateral_accel_uses_road_roll(self):
    offset, device_roll = math.radians(1.02), math.radians(3.)
    for roll_offset in (0., offset):
      with self.subTest(roll_offset=roll_offset):
        est = TorqueEstimator(car.CarParams(), track_all_points=True, roll_offset=roll_offset)
        t = 0.
        for _ in range(est.hist_len):
          t += DT_MDL
          est.handle_log(t, 'carControl', car.CarControl(latActive=True))
          output = car.CarOutput()
          output.actuatorsOutput.torque = -0.5
          est.handle_log(t, 'carOutput', output)
          est.handle_log(t, 'carState', car.CarState(vEgo=20.))
        est.handle_log(t, 'deviceMotion', device_motion(device_roll, int(t * 1e9)))
        steer, lateral_accel = est.all_torque_points[-1]
        self.assertAlmostEqual(steer, 0.5)
        self.assertAlmostEqual(lateral_accel, -math.sin(device_roll - roll_offset) * ACCELERATION_DUE_TO_GRAVITY, places=5)
