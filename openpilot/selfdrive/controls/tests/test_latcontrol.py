import math
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np

from openpilot.common.test import OpenpilotTestCase
from openpilot.common.parameterized import parameterized

from openpilot.cereal import log
from opendbc.car.structs import car
from opendbc.car.car_helpers import interfaces
from opendbc.car.honda.values import CAR as HONDA
from opendbc.car.toyota.values import CAR as TOYOTA
from opendbc.car.nissan.values import CAR as NISSAN
from opendbc.car.gm.values import CAR as GM
from opendbc.car.volkswagen.values import CAR as VOLKSWAGEN
from opendbc.car.vehicle_model import VehicleModel
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.locationd.helpers import PoseCalibrator
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from openpilot.selfdrive.controls.lib.latcontrol_torque import KP_INTERP
from openpilot.selfdrive.controls.lib.latcontrol_steer import FEEDBACK_NM_PER_ACCEL, KP_SCALE, LEAN_PER_ACCEL, ROAD_ROLL_MAX
from openpilot.selfdrive.controls.lib.latcontrol_steer import DRIVER_STEER_HOLD, DRIVER_TORQUE_FRICTION, FRICTION_RATE_WIDTH, LatControlSteer, \
  SLOPE_GAIN, SLOPE_SCALE_MIN, STEER_LIMITED_LAG, TANH_SLEW_SHARE, TUNE_RAMP, TUNED_VERSION_BIT, YAW_CORRECTION_MAX, shipped_tune, \
  STICK_LOCKOUT, STICK_LOCKOUT_ERROR, STICK_LOCKOUT_VERSION_BIT, STICK_MOVED, STICK_PUSH, STICK_VERSION_BIT, STICK_WAIT, StictionAssist
from openpilot.selfdrive.controls.controlsd import Controls


def volt_tire_torque(x):
  """the Volt's tire curve as fit on the 4 Nm drives, written out: Nm for a camber-adjusted load x in m/s^2, left positive"""
  left = 1.798 * x / (1 + abs(x) / 4.134)
  right = 1.216 * x / (1 + abs(x) / 5.492)
  w = (1 + math.tanh(x / 0.20)) / 2
  return w * left + (1 - w) * right


class TestLatControl(OpenpilotTestCase):

  @parameterized.expand([(HONDA.HONDA_CIVIC, LatControlPID), (TOYOTA.TOYOTA_RAV4, LatControlTorque),
                         (NISSAN.NISSAN_LEAF, LatControlAngle), (GM.CHEVROLET_BOLT_EUV, LatControlTorque),
                         (VOLKSWAGEN.VOLKSWAGEN_ID4_MK2, LatControlCurvature),
                         (GM.CHEVROLET_VOLT, LatControlSteer)])
  def test_saturation(self, car_name, controller):
    CarInterface = interfaces[car_name]
    CP = CarInterface.get_non_essential_params(car_name)
    CI = CarInterface(CP)
    VM = VehicleModel(CP)

    controller = controller(CP.as_reader(), CI, DT_CTRL)

    CS = car.CarState.new_message()
    CS.vEgo = 30
    CS.steeringPressed = False

    params = log.VehicleParameters.new_message()

    # Saturate for curvature limited and controller limited
    for _ in range(1000):
      _, _, lac_log = controller.update(True, CS, VM, params, False, 0, True, 0.2)
    assert lac_log.saturated

    for _ in range(1000):
      _, _, lac_log = controller.update(True, CS, VM, params, False, 0, False, 0.2)
    assert not lac_log.saturated

    for _ in range(1000):
      _, _, lac_log = controller.update(True, CS, VM, params, False, 1, False, 0.2)
    assert lac_log.saturated

  def test_steer_roll_through_controlsd(self):
    interface = interfaces[GM.CHEVROLET_VOLT]
    cp = interface.get_non_essential_params(GM.CHEVROLET_VOLT)
    controller = LatControlSteer(cp.as_reader(), interface(cp), DT_CTRL)
    vm = VehicleModel(cp)
    cs = car.CarState(vEgo=4., gearShifter='drive', steeringAngleDeg=60.)
    params = log.VehicleParameters(roll=math.radians(3.))
    motion = log.DeviceMotion(inputsOK=True, sensorsOK=True, posenetOK=True, timestamp=50_000_000)
    motion.orientationNED.valid = True
    motion.orientationNED.x, motion.orientationNED.xStd = math.radians(-3.), math.radians(0.5)
    motion.angularVelocityDevice.valid = True
    motion.angularVelocityDevice.z = 0.5  # turning right (device frame, right positive)

    sm = MagicMock()
    sm.__getitem__.side_effect = {'deviceMotion': motion, 'carState': cs, 'vehicleParameters': params}.__getitem__
    sm.updated = {'extrinsicsCalibration': False, 'deviceMotion': True}
    sm.valid = {'deviceMotion': True}
    sm.frame = 1
    controls = SimpleNamespace(LaC=controller, sm=sm, pose_calibrator=PoseCalibrator(), calibrated_pose=None, roll_offset=0.)

    def steady_output():
      controller.reset()
      inactive = controller.update(False, cs, vm, params, False, 0., False, 0.2)[2]
      active = controller.update(True, cs, vm, params, False, 0., False, 0.2)[2]
      assert inactive.steeringRoll == active.steeringRoll
      return active

    sm.all_checks.return_value = False
    Controls.update(controls)
    sm.all_checks.assert_called_once_with(['deviceMotion', 'carState'])
    sm.updated['deviceMotion'] = False
    sm.all_checks.return_value = True
    Controls.update(controls)
    assert controller.road_roll is None
    assert steady_output().steeringRoll == params.roll

    sm.updated['deviceMotion'] = True
    Controls.update(controls)
    assert 0.0 < params.roll - controller.road_roll <= math.radians(1.)
    for _ in range(100):
      motion.timestamp += 50_000_000
      Controls.update(controls)
    state = steady_output()
    # 2 m/s^2 to the right leans the body left, lowering the roll: the camber is the roll with that lean taken out
    turning_accel = cs.vEgo * -motion.angularVelocityDevice.z
    camber = (motion.orientationNED.x - LEAN_PER_ACCEL * turning_accel) / (1 + LEAN_PER_ACCEL * ACCELERATION_DUE_TO_GRAVITY)
    self.assertAlmostEqual(state.steeringRoll, camber, places=6)

    # The yaw rate is the same sample's: a new one moves the camber on that sample's update.
    road_roll = controller.road_roll
    motion.angularVelocityDevice.z = -0.5
    motion.timestamp += 50_000_000
    Controls.update(controls)
    target = (motion.orientationNED.x - LEAN_PER_ACCEL * cs.vEgo * 0.5) / (1 + LEAN_PER_ACCEL * ACCELERATION_DUE_TO_GRAVITY)
    self.assertAlmostEqual(controller.road_roll - road_roll, 0.2 * (target - road_roll))
    motion.angularVelocityDevice.z = 0.5
    for _ in range(100):
      motion.timestamp += 50_000_000
      Controls.update(controls)
    state = steady_output()

    # Straight plan, steady wheel, below the yaw-correction and stiction speeds.
    m = controller.model
    roll = state.steeringRoll
    angle = math.degrees(vm.get_steer_from_curvature(0., cs.vEgo, roll))
    ff = (m.c + volt_tire_torque(ACCELERATION_DUE_TO_GRAVITY * math.sin(roll)) +
          m.Kc * math.tanh((angle - m.thc) / m.wc))
    curvature = vm.calc_curvature(math.radians(cs.steeringAngleDeg), cs.vEgo, roll)
    self.assertAlmostEqual(state.f, ff / m.steer_max_nm, places=6)
    self.assertAlmostEqual(state.actualLateralAccel, -curvature * cs.vEgo**2, places=6)

  def test_steer_roll_holds_and_recovers(self):
    interface = interfaces[GM.CHEVROLET_VOLT]
    cp = interface.get_non_essential_params(GM.CHEVROLET_VOLT)
    controller = LatControlSteer(cp.as_reader(), interface(cp), DT_CTRL)
    cs = car.CarState(vEgo=12., gearShifter='drive')
    motion = log.DeviceMotion(inputsOK=True, sensorsOK=True, posenetOK=True, timestamp=50_000_000)
    motion.orientationNED.valid = True
    motion.orientationNED.x, motion.orientationNED.xStd = 0., math.nan
    motion.angularVelocityDevice.valid = True
    controller.update_yaw_rate(0.)
    controller.update_road_roll(motion, cs, math.nan)
    assert controller.road_roll == 0.

    motion.orientationNED.x = math.radians(4.)
    controller.update_road_roll(motion, cs, 0.)  # duplicate sample
    motion.timestamp -= 1
    controller.update_road_roll(motion, cs, 0.)  # out of order
    assert controller.road_roll == 0.
    motion.timestamp += 5_000_000_000
    for obj, name, invalid in [(motion, 'inputsOK', False), (motion, 'sensorsOK', False), (motion, 'posenetOK', False),
                               (motion.orientationNED, 'valid', False), (motion.orientationNED, 'x', math.radians(11.)),
                               (motion.orientationNED, 'xStd', math.radians(2.)), (cs, 'vEgo', 1.), (cs, 'vEgo', math.inf),
                               (cs, 'vEgo', math.nan), (cs, 'gearShifter', 'reverse'), (motion.angularVelocityDevice, 'valid', False),
                               (controller, 'yaw_rate', None), (controller, 'yaw_rate', math.nan)]:
      with self.subTest(field=name):
        saved = getattr(obj, name)
        setattr(obj, name, invalid)
        controller.update_road_roll(motion, cs, 0.)
        assert controller.road_roll == 0.
        setattr(obj, name, saved)
    controller.update_road_roll(motion, cs, 0.)
    assert 0. < controller.road_roll <= math.radians(1.)

    # A 0.5° step in the camber at 20 Hz advances the 0.2 s filter by 0.1°. Driving straight, the device reads the camber
    # larger by the body's lean downhill.
    initial = controller.road_roll
    motion.orientationNED.x = (initial + math.radians(0.5)) * (1 + LEAN_PER_ACCEL * ACCELERATION_DUE_TO_GRAVITY)
    motion.timestamp += 50_000_000
    controller.update_road_roll(motion, cs, 0.)
    self.assertAlmostEqual(controller.road_roll - initial, math.radians(0.1))

  def test_steer_road_camber_from_device_roll(self):
    # The body leans away from what the tires push with: outward in a turn and downhill on a bank. A 12 m/s turn at
    # 0.25 rad/s is 3 m/s^2; 0.43 deg per m/s^2 of it is lean.
    interface = interfaces[GM.CHEVROLET_VOLT]
    cp = interface.get_non_essential_params(GM.CHEVROLET_VOLT)
    cs = car.CarState(vEgo=12., gearShifter='drive')
    sag = 1 + LEAN_PER_ACCEL * ACCELERATION_DUE_TO_GRAVITY
    for yaw_left, roll_deg, camber in (
      (0., 0., 0.),
      (0., 5. * sag, math.radians(5.)),  # straight on a 5° bank: the body sags downhill
      (-0.25, 7., (math.radians(7.) + LEAN_PER_ACCEL * 3.) / sag),  # right turn banked right side down (the cloverleaf)
      (0.25, 7., (math.radians(7.) - LEAN_PER_ACCEL * 3.) / sag),  # left turn on the same slope: off camber
      (-0.25, 9.8, ROAD_ROLL_MAX),  # the lean taken out puts it past the limit
      (0.25, -9.8, -ROAD_ROLL_MAX),
    ):
      with self.subTest(yaw_left=yaw_left, roll_deg=roll_deg):
        controller = LatControlSteer(cp.as_reader(), interface(cp), DT_CTRL)
        motion = log.DeviceMotion(inputsOK=True, sensorsOK=True, posenetOK=True, timestamp=0)
        motion.orientationNED.valid = motion.angularVelocityDevice.valid = True
        motion.orientationNED.x = math.radians(roll_deg)
        controller.update_yaw_rate(yaw_left)
        for _ in range(100):
          motion.timestamp += 50_000_000
          controller.update_road_roll(motion, cs, 0.)
        self.assertAlmostEqual(controller.road_roll, camber, places=7)  # orientationNED.x is a float32
    self.assertAlmostEqual(math.degrees((math.radians(7.) + LEAN_PER_ACCEL * 3.) / sag), 7.73, places=2)

  def test_steer_roll_takes_out_mount_offset(self):
    # RollMountOffsetDeg (the device's mount and the body's fixed lean) comes out of the device roll before the lean
    # model and the range check. controlsd passes the value it read at start.
    interface = interfaces[GM.CHEVROLET_VOLT]
    cp = interface.get_non_essential_params(GM.CHEVROLET_VOLT)
    cs = car.CarState(vEgo=12., gearShifter='drive')
    sag = 1 + LEAN_PER_ACCEL * ACCELERATION_DUE_TO_GRAVITY
    offset = math.radians(1.02)
    for roll_deg, roll_offset, camber in (
      (3., 0., math.radians(3.) / sag),
      (3., offset, (math.radians(3.) - offset) / sag),
      (-3., offset, (math.radians(-3.) - offset) / sag),
      (10.5, offset, (math.radians(10.5) - offset) / sag),  # within ROAD_ROLL_MAX once the offset is out
    ):
      with self.subTest(roll_deg=roll_deg, roll_offset=roll_offset):
        controller = LatControlSteer(cp.as_reader(), interface(cp), DT_CTRL)
        motion = log.DeviceMotion(inputsOK=True, sensorsOK=True, posenetOK=True, timestamp=0)
        motion.orientationNED.valid = motion.angularVelocityDevice.valid = True
        motion.orientationNED.x = math.radians(roll_deg)
        sm = MagicMock()
        sm.__getitem__.side_effect = {'deviceMotion': motion, 'carState': cs, 'vehicleParameters': log.VehicleParameters()}.__getitem__
        sm.updated = {'extrinsicsCalibration': False, 'deviceMotion': True}
        sm.valid = {'deviceMotion': True}
        sm.frame = 1
        sm.all_checks.return_value = True
        controls = SimpleNamespace(LaC=controller, sm=sm, pose_calibrator=PoseCalibrator(), calibrated_pose=None, roll_offset=roll_offset)
        for _ in range(100):
          motion.timestamp += 50_000_000
          Controls.update(controls)
        self.assertAlmostEqual(controller.road_roll, camber, places=7)

  def test_steer_camber_loads_tires_like_a_turn(self):
    # Gravity along a bank loads the tires as a turn does, through the same saturation: a straight run on a bank gets the
    # aligning torque of the matching turn on a level road, and a banked turn that of their total.
    CarInterface = interfaces[GM.CHEVROLET_VOLT]
    CP = CarInterface.get_non_essential_params(GM.CHEVROLET_VOLT)
    VM = VehicleModel(CP)

    def aligning(lat_accel, roll):
      controller = LatControlSteer(CP.as_reader(), CarInterface(CP), DT_CTRL)
      m = controller.model
      CS = car.CarState.new_message(vEgo=12.)
      CS.steeringAngleDeg = math.degrees(VM.get_steer_from_curvature(lat_accel / CS.vEgo ** 2, CS.vEgo, roll))
      params = log.VehicleParameters.new_message(roll=roll)
      for _ in range(300):
        _, _, lac_log = controller.update(True, CS, VM, params, False, -lat_accel / CS.vEgo ** 2, False, 0.2)
      return lac_log.f * m.steer_max_nm - m.c - controller.tanh_ff, m

    bank = math.radians(5.)
    straight_on_bank, m = aligning(0., bank)
    self.assertAlmostEqual(straight_on_bank, aligning(ACCELERATION_DUE_TO_GRAVITY * math.sin(bank), 0.)[0], places=4)
    # a 3 m/s^2 right turn banked 6.7° right side down: the bank takes 1.15 m/s^2 of it
    banked_turn, _ = aligning(-3., math.radians(6.7))
    tire_accel = -3. + ACCELERATION_DUE_TO_GRAVITY * math.sin(math.radians(6.7))
    self.assertAlmostEqual(banked_turn, volt_tire_torque(tire_accel), places=4)
    assert abs(m.k_la - 1.10 * (1 + LEAN_PER_ACCEL * ACCELERATION_DUE_TO_GRAVITY)) < 1e-12

  def test_steer_yaw_correction_without_gyro(self):
    CarInterface = interfaces[GM.CHEVROLET_VOLT]
    CP = CarInterface.get_non_essential_params(GM.CHEVROLET_VOLT)
    VM = VehicleModel(CP)
    controller = LatControlSteer(CP.as_reader(), CarInterface(CP), DT_CTRL)
    CS = car.CarState.new_message()
    CS.vEgo = 20
    params = log.VehicleParameters.new_message()

    # a gyro reading far from what the steering angle implies: the correction saturates at its bound
    controller.update_yaw_rate(0.2)
    for _ in range(1000):
      controller.update(True, CS, VM, params, False, 0, False, 0.2)
    held = controller.yaw_correction.x
    assert abs(abs(held) * CS.vEgo ** 2 - YAW_CORRECTION_MAX) < 1e-6

    # gyro invalid: the correction holds instead of integrating the stale reading
    controller.update_yaw_rate(None)
    for _ in range(1000):
      controller.update(True, CS, VM, params, False, 0, False, 0.2)
    assert controller.yaw_correction.x == held


  def test_steer_no_windup_when_saturated(self):
    # a tight corner the torque budget can't hold: the feedforward alone asks for more than steer_max_nm, while the car
    # follows the path almost as asked (a small error). The PID sees the feedforward, so its integrator holds rather
    # than winding up behind the clipped output, which would overshoot the corner exit
    CarInterface = interfaces[GM.CHEVROLET_VOLT]
    CP = CarInterface.get_non_essential_params(GM.CHEVROLET_VOLT)
    VM = VehicleModel(CP)
    controller = LatControlSteer(CP.as_reader(), CarInterface(CP), DT_CTRL)
    CS = car.CarState.new_message()
    CS.vEgo = 12
    # A right turn on adverse camber: the tires' saturated aligning torque, the offset and the centering together exceed
    # the 4 Nm budget.
    params = log.VehicleParameters.new_message(roll=-0.1)
    CS.steeringAngleDeg = math.degrees(VM.get_steer_from_curvature(-0.045, CS.vEgo, params.roll))  # asked for 0.05 (right)
    for _ in range(500):
      output, _, lac_log = controller.update(True, CS, VM, params, False, 0.05, False, 0.2)
    assert output == -controller.steer_max and lac_log.saturated
    assert abs(controller.pid.i) < 0.05

  def test_four_nm_preserves_unsaturated_physical_torque(self):
    CarInterface = interfaces[GM.CHEVROLET_VOLT]
    CP = CarInterface.get_non_essential_params(GM.CHEVROLET_VOLT)
    VM = VehicleModel(CP)
    new = LatControlSteer(CP.as_reader(), CarInterface(CP), DT_CTRL)
    old = LatControlSteer(CP.as_reader(), CarInterface(CP), DT_CTRL)
    old.model = replace(old.model, steer_max_nm=3.)
    old.pid.set_limits(3. / FEEDBACK_NM_PER_ACCEL, -3. / FEEDBACK_NM_PER_ACCEL)
    params = log.VehicleParameters.new_message()
    for speed in (1., 10., 30.):
      CS = car.CarState.new_message(vEgo=speed)
      for curvature in (-.0002, 0., .0002):
        for _ in range(100):
          before, _, _ = old.update(True, CS, VM, params, False, curvature, False, .1)
          after, _, _ = new.update(True, CS, VM, params, False, curvature, False, .1)
          assert abs(before) < .95
          assert abs(before * 3. - after * 4.) < 1e-9

  def test_steer_tanh_terms_slew_limited(self):
    # a step in the planned curvature at highway speed: the centering and friction terms follow at their share of the
    # EPS slew while active, and track at once while inactive so engaging doesn't start from a stale value
    CarInterface = interfaces[GM.CHEVROLET_VOLT]
    CP = CarInterface.get_non_essential_params(GM.CHEVROLET_VOLT)
    VM = VehicleModel(CP)
    controller = LatControlSteer(CP.as_reader(), CarInterface(CP), DT_CTRL)
    m = controller.model
    CS = car.CarState.new_message()
    CS.vEgo = 29
    params = log.VehicleParameters.new_message()
    max_step = TANH_SLEW_SHARE * float(np.interp(CS.vEgo, m.eps_slew_bp, m.eps_slew_v)) * DT_CTRL

    for _ in range(100):
      controller.update(True, CS, VM, params, False, 0, False, 0.2)
    prev, steps = controller.tanh_ff, []
    for _ in range(100):
      controller.update(True, CS, VM, params, False, -0.003, False, 0.2)
      steps.append(controller.tanh_ff - prev)
      prev = controller.tanh_ff
    assert max(abs(s) for s in steps) <= max_step + 1e-9
    assert sum(abs(s) > max_step - 1e-9 for s in steps) > 5  # the step asked for more: the limit bound

    controller.update(False, CS, VM, params, False, 0.003, False, 0.2)
    angle = math.degrees(VM.get_steer_from_curvature(-0.003, CS.vEgo, 0.))
    expected = m.Kc * math.tanh((angle - m.thc) / m.wc) + m.Fc * math.tanh(controller.rate_desired.x / FRICTION_RATE_WIDTH)
    assert abs(controller.tanh_ff - expected) < 1e-9

  def test_steer_aligning_torque_saturates(self):
    # the feedforward's aligning torque is the tire curve at the planned lateral accel, either way: more to the left than
    # to the right at the same load, and short of each side's own slope as the tires saturate
    CarInterface = interfaces[GM.CHEVROLET_VOLT]
    CP = CarInterface.get_non_essential_params(GM.CHEVROLET_VOLT)
    VM = VehicleModel(CP)
    aligning = {}
    for lat_accel in (-3.0, -1.0, -0.3, 0., 0.3, 1.0, 3.0):  # left positive
      controller = LatControlSteer(CP.as_reader(), CarInterface(CP), DT_CTRL)
      m = controller.model
      CS = car.CarState.new_message()
      CS.vEgo = 20
      curvature = -lat_accel / CS.vEgo ** 2
      CS.steeringAngleDeg = math.degrees(VM.get_steer_from_curvature(-curvature, CS.vEgo, 0.))
      params = log.VehicleParameters.new_message()
      for _ in range(300):
        _, _, lac_log = controller.update(True, CS, VM, params, False, curvature, False, 0.2)
      aligning[lat_accel] = lac_log.f * m.steer_max_nm - m.c - controller.tanh_ff
      self.assertAlmostEqual(aligning[lat_accel], volt_tire_torque(lat_accel), places=5)
    assert abs(aligning[0.]) < 1e-6
    for lat_accel in (0.3, 1.0, 3.0):
      assert aligning[lat_accel] > -aligning[-lat_accel] > 0.
    assert 0.55 < aligning[3.0] / (1.798 * 3.0) < 0.6 and 0.6 < aligning[-3.0] / (1.216 * -3.0) < 0.7

  def test_steer_tire_curve(self):
    # the tire curve fit on the 4 Nm drives (volt_tire_torque above): left and right rational curves blended over
    # 0.2 m/s^2 of load. Exactly zero at zero load, rising everywhere, and bounded by each side's k * a
    CarInterface = interfaces[GM.CHEVROLET_VOLT]
    CP = CarInterface.get_non_essential_params(GM.CHEVROLET_VOLT)
    controller = LatControlSteer(CP.as_reader(), CarInterface(CP), DT_CTRL)
    m = controller.model
    assert (m.tire_left, m.tire_right, m.tire_blend) == ((1.798, 4.134), (1.216, 5.492), 0.20)
    assert controller.tire_torque(0.) == (0., (1.798 + 1.216) / 2)
    # the curve at loads on the drives, to the mNm
    for load, torque in ((-3.0, -2.359), (-2.2, -1.910), (-1.0, -1.029), (-0.2, -0.248), (-0.1, -0.135), (0.1, 0.160),
                         (0.2, 0.330), (1.0, 1.448), (2.2, 2.582), (3.0, 3.126)):
      with self.subTest(load=load):
        self.assertAlmostEqual(controller.tire_torque(load)[0], torque, places=3)
    loads = np.linspace(-12., 12., 4801)
    torques = np.array([controller.tire_torque(x)[0] for x in loads])
    np.testing.assert_allclose(torques, [volt_tire_torque(x) for x in loads], rtol=0, atol=1e-12)
    assert np.all(np.diff(torques) > 0.)
    for load in (-1e3, -40., 40., 1e3, 1e9):
      torque, slope = controller.tire_torque(load)
      assert -1.216 * 5.492 < torque < 1.798 * 4.134 and torque * load > 0. and slope >= 0.

  def test_steer_tire_slope_is_the_curves(self):
    # the stiffness behind the feedback's slope scale and the driver model is the slope of that same curve, the blend's
    # share included: against a central difference of the torque, through the blend and out to saturation. (At zero load
    # the slope turns a corner, so the difference there is good to the step over the saturation scales.)
    CarInterface = interfaces[GM.CHEVROLET_VOLT]
    CP = CarInterface.get_non_essential_params(GM.CHEVROLET_VOLT)
    VM = VehicleModel(CP)
    controller = LatControlSteer(CP.as_reader(), CarInterface(CP), DT_CTRL)
    m = controller.model
    h = 1e-6
    slopes = {}
    for load in (*map(float, np.linspace(-0.8, 0.8, 33)), -6., -3., -1.5, -0.3, -0.2, 0., 0.15, 1.5, 3., 6.):
      slopes[load] = controller.tire_torque(load)[1]
      difference = (controller.tire_torque(load + h)[0] - controller.tire_torque(load - h)[0]) / (2 * h)
      self.assertAlmostEqual(slopes[load], difference, places=6)
      assert slopes[load] > 0.
    # the blend's share is 0.12 Nm per m/s^2 of it at 0.15 m/s^2
    w = (1 + math.tanh(0.15 / 0.20)) / 2
    sides_only = w * 1.798 / (1 + 0.15 / 4.134) ** 2 + (1 - w) * 1.216 / (1 + 0.15 / 5.492) ** 2
    assert controller.tire_torque(0.15)[1] - sides_only > 0.12
    # each side's own slope away from the blend
    self.assertAlmostEqual(slopes[3.], 1.798 / (1 + 3. / 4.134) ** 2, places=9)
    self.assertAlmostEqual(slopes[-3.], 1.216 / (1 + 3. / 5.492) ** 2, places=9)

    # column_stiffness adds the centering's slope to it, the same at every tire load
    for v, angle in ((4., 40.), (12., -60.), (30., 2.)):
      centering = controller.column_stiffness(VM, v, angle, 0.) - slopes[0.]
      deg_per_accel = math.degrees(VM.get_steer_from_curvature(1. / v ** 2, v, 0.))
      self.assertAlmostEqual(centering, m.Kc / m.wc / math.cosh((angle - m.thc) / m.wc) ** 2 * deg_per_accel, places=9)
      for load in (-3., -0.2, 0.15, 3.):
        self.assertAlmostEqual(controller.column_stiffness(VM, v, angle, load), slopes[load] + centering, places=9)
    # the slope scale is against zero load straight ahead: full to the left of it, where the slope is steeper, and the
    # column's ratio to the right
    controller._apply_tune({**controller.tune_shipped, 'slope_gain': 1.0})
    assert controller.slope_scale(VM, 30., m.thc, 0.15) == 1.0
    ratio = controller.column_stiffness(VM, 30., m.thc, -0.3) / controller.column_stiffness(VM, 30., m.thc, 0.)
    assert 0.7 < ratio < 0.9 and abs(controller.slope_scale(VM, 30., m.thc, -0.3) - ratio) < 1e-12

  def test_steer_tire_curve_k_la_knob(self):
    # LateralTune's k_la keeps its shipped value, range and blend, and scales the tire curve and its slope by k_la over the
    # shipped value: the shipped controller is the curve as fit
    CarInterface = interfaces[GM.CHEVROLET_VOLT]
    CP = CarInterface.get_non_essential_params(GM.CHEVROLET_VOLT)
    VM = VehicleModel(CP)
    controller = LatControlSteer(CP.as_reader(), CarInterface(CP), DT_CTRL)
    shipped = controller.tune_shipped['k_la']
    assert shipped == controller.base_model.k_la == 1.10 * (1 + LEAN_PER_ACCEL * ACCELERATION_DUE_TO_GRAVITY)
    assert controller.set_tune({'k_la': 1.3}) == {'k_la': 1.3}

    CS = car.CarState.new_message(vEgo=20.)
    lat_accel = -2.2  # a right turn
    CS.steeringAngleDeg = math.degrees(VM.get_steer_from_curvature(lat_accel / CS.vEgo ** 2, CS.vEgo, 0.))
    params = log.VehicleParameters.new_message()
    def aligning(frames):
      for _ in range(frames):
        _, _, lac_log = controller.update(True, CS, VM, params, False, -lat_accel / CS.vEgo ** 2, False, 0.2)
      return lac_log.f * controller.model.steer_max_nm - controller.model.c - controller.tanh_ff

    half = round(TUNE_RAMP / 2 / DT_CTRL)
    self.assertAlmostEqual(aligning(half), (1 + 1.3 / shipped) / 2 * volt_tire_torque(lat_accel), places=5)
    self.assertAlmostEqual(aligning(half), 1.3 / shipped * volt_tire_torque(lat_accel), places=5)
    assert controller.tuned and controller.model.k_la == 1.3
    for load in (-2.2, -0.1, 0., 0.15, 2.2):
      torque, slope = controller.tire_torque(load)
      self.assertAlmostEqual(torque, 1.3 / shipped * volt_tire_torque(load), places=12)
      difference = (controller.tire_torque(load + 1e-6)[0] - controller.tire_torque(load - 1e-6)[0]) / 2e-6
      self.assertAlmostEqual(slope, difference, places=6)
    self.assertAlmostEqual(controller.column_stiffness(VM, 20., 200., 0.), 1.3 / shipped * (1.798 + 1.216) / 2, places=9)

    assert controller.set_tune({'k_la': 9.}) == {'k_la': 1.5} and controller.set_tune({'k_la': 0.1}) == {'k_la': 0.7}
    assert controller.set_tune({}) == {}
    self.assertAlmostEqual(aligning(2 * half), volt_tire_torque(lat_accel), places=5)
    assert not controller.tuned and controller.model == controller.base_model
    assert controller.tire_torque(lat_accel)[0] == volt_tire_torque(lat_accel)

  def test_steer_limited_threshold(self):
    # carOutput trails the command: a command moving at the EPS slew isn't limited by the car until carOutput falls
    # further behind than the lag explains
    CarInterface = interfaces[GM.CHEVROLET_VOLT]
    CP = CarInterface.get_non_essential_params(GM.CHEVROLET_VOLT)
    controller = LatControlSteer(CP.as_reader(), CarInterface(CP), DT_CTRL)
    m = controller.model
    for v in (5., 20., 30., 45.):
      slew = float(np.interp(v, m.eps_slew_bp, m.eps_slew_v)) / m.steer_max_nm  # per s, in the command's units
      threshold = controller.steer_limited_threshold(v)
      assert slew * STEER_LIMITED_LAG < threshold < slew * 3 * STEER_LIMITED_LAG + 0.01
    assert controller.steer_limited_threshold(45.) < controller.steer_limited_threshold(5.) < 0.1

  def _tight_right_turn(self, steer_more):
    # 9 mph, planned right curvature 0.1 (openpilot convention, right positive); the wheel is turned steer_more of the
    # plan's angle, the driver holding it right
    CarInterface = interfaces[GM.CHEVROLET_VOLT]
    CP = CarInterface.get_non_essential_params(GM.CHEVROLET_VOLT)
    VM = VehicleModel(CP)
    controller = LatControlSteer(CP.as_reader(), CarInterface(CP), DT_CTRL)
    CS = car.CarState.new_message()
    CS.vEgo = 4.0
    CS.steeringAngleDeg = math.degrees(VM.get_steer_from_curvature(-0.1 * steer_more, CS.vEgo, 0.))
    CS.steeringTorque = -2.0
    return controller, CS, VM, log.VehicleParameters.new_message()

  def test_steer_feedback_doesnt_fight_the_driver(self):
    # the driver turns in tighter than the plan (route 0000004a): the feedback would steer left against them, at the
    # steep low speed gain. Pressed, it gets the highway gain
    controller, CS, VM, params = self._tight_right_turn(1.3)
    for _ in range(100):
      unpressed, _, lac_log = controller.update(True, CS, VM, params, False, 0.1, False, 0.2)
    assert lac_log.p > 1.0  # left, against the turn
    p_unpressed, error = lac_log.p, abs(lac_log.error)
    CS.steeringPressed = True
    for _ in range(10):
      pressed, _, lac_log = controller.update(True, CS, VM, params, False, 0.1, False, 0.2)
    assert abs(lac_log.p - KP_SCALE * KP_INTERP[-1] * error) < 1e-3 and lac_log.p < 0.1 * p_unpressed
    assert pressed < unpressed and pressed < 0.  # the feedforward still turns right

    # it still holds off while the pressed flag drops for a moment mid-turn, and comes back after DRIVER_STEER_HOLD
    CS.steeringPressed = False
    for _ in range(round(0.5 * DRIVER_STEER_HOLD / DT_CTRL)):
      _, _, lac_log = controller.update(True, CS, VM, params, False, 0.1, False, 0.2)
    assert lac_log.p < 0.1 * p_unpressed
    for _ in range(round(0.6 * DRIVER_STEER_HOLD / DT_CTRL)):
      _, _, lac_log = controller.update(True, CS, VM, params, False, 0.1, False, 0.2)
    assert lac_log.p > 1.0

  def test_steer_feedback_helps_the_driver(self):
    # the driver steering right while the car turns less than the plan: feedback that agrees with them stays
    controller, CS, VM, params = self._tight_right_turn(0.7)
    CS.steeringPressed = True
    for _ in range(100):
      _, _, lac_log = controller.update(True, CS, VM, params, False, 0.1, False, 0.2)
    assert lac_log.p < -1.0
    assert controller.pid.i == 0.0  # the integrator stays frozen while the driver steers

  def test_steer_driver_hand_at_highway_speed_unchanged(self):
    # at highway speed the gain is the highway gain already: a hand on the wheel changes nothing
    CarInterface = interfaces[GM.CHEVROLET_VOLT]
    CP = CarInterface.get_non_essential_params(GM.CHEVROLET_VOLT)
    VM = VehicleModel(CP)
    outputs = []
    for pressed in (False, True):
      controller = LatControlSteer(CP.as_reader(), CarInterface(CP), DT_CTRL)
      CS = car.CarState.new_message()
      CS.vEgo, CS.steeringTorque, CS.steeringPressed = 30., 1.2, pressed
      CS.steeringAngleDeg = math.degrees(VM.get_steer_from_curvature(0.001, CS.vEgo, 0.))  # a little left of the plan
      params = log.VehicleParameters.new_message()
      for _ in range(50):
        output, _, lac_log = controller.update(True, CS, VM, params, False, 0., False, 0.2)
      outputs.append((output, lac_log.p))
    assert abs(outputs[0][1] - outputs[1][1]) < 1e-9 and outputs[0][1] < 0.

  def _driver_holds_wheel(self, v, driver_torque, driver_model):
    # straight plan, the driver holding the wheel left with driver_torque, and the wheel where the column model says
    # that torque puts it (past the friction, against the column's stiffness)
    CarInterface = interfaces[GM.CHEVROLET_VOLT]
    CP = CarInterface.get_non_essential_params(GM.CHEVROLET_VOLT)
    VM = VehicleModel(CP)
    controller = LatControlSteer(CP.as_reader(), CarInterface(CP), DT_CTRL, driver_model=driver_model)
    past_friction = max(driver_torque - DRIVER_TORQUE_FRICTION, 0.)
    lat_accel = 0.
    for _ in range(20):
      angle = math.degrees(VM.get_steer_from_curvature(lat_accel / v ** 2, v, 0.))
      lat_accel = past_friction / controller.column_stiffness(VM, v, angle, lat_accel)
    CS = car.CarState.new_message()
    CS.vEgo, CS.steeringTorque, CS.steeringAngleDeg = v, driver_torque, angle
    params = log.VehicleParameters.new_message()
    for _ in range(300):
      output, _, lac_log = controller.update(True, CS, VM, params, False, 0., False, 0.2)
    return output, lac_log, lat_accel

  def test_steer_driver_model_doesnt_fight_the_driver(self):
    # where the wheel is the driver's doing, the driver model leaves the feedback nothing to correct; without it the
    # feedback pushes back (the driver's 0.8 Nm isn't steeringPressed)
    for v in (4., 15., 30.):
      _, with_model, lat_accel = self._driver_holds_wheel(v, 0.8, True)
      _, without, _ = self._driver_holds_wheel(v, 0.8, False)
      assert lat_accel > 0.1
      assert abs(with_model.p) < 0.02 and abs(with_model.error) < 0.01
      assert without.p < -0.05  # right, against the driver
      assert with_model.version == 2 | STICK_VERSION_BIT | STICK_LOCKOUT_VERSION_BIT and without.version == STICK_VERSION_BIT | STICK_LOCKOUT_VERSION_BIT

  def test_steer_driver_model_resting_hand(self):
    # a hand resting inside the column friction moves nothing: the feedback corrects as before
    outputs = [self._driver_holds_wheel(20., 0.15, driver_model)[0] for driver_model in (True, False)]
    assert abs(outputs[0] - outputs[1]) < 1e-9

  def _steer_off_center(self, controller=None):
    # 30 m/s on a straight plan, the car 0.3 m/s^2 left of it: the feedback and the offset both work
    CarInterface = interfaces[GM.CHEVROLET_VOLT]
    CP = CarInterface.get_non_essential_params(GM.CHEVROLET_VOLT)
    VM = VehicleModel(CP)
    controller = controller or LatControlSteer(CP.as_reader(), CarInterface(CP), DT_CTRL)
    CS = car.CarState.new_message()
    CS.vEgo = 30.
    CS.steeringAngleDeg = math.degrees(VM.get_steer_from_curvature(0.3 / CS.vEgo ** 2, CS.vEgo, 0.))
    params = log.VehicleParameters.new_message()
    def run(frames):
      outputs = []
      for _ in range(frames):
        output, _, lac_log = controller.update(True, CS, VM, params, False, 0., False, 0.2)
        outputs.append(output)
      return outputs, lac_log
    return controller, run

  def test_steer_tune_blends_in_and_out(self):
    # LateralTune: overrides held to their ranges, anything else ignored, blended in over TUNE_RAMP without a torque
    # step, and a reset blends back to exactly the shipped controller
    controller, run = self._steer_off_center()
    shipped = shipped_tune(controller.base_model)
    _, lac_log = run(200)
    assert lac_log.version == STICK_VERSION_BIT | STICK_LOCKOUT_VERSION_BIT
    applied = controller.set_tune({'kp_scale': 5., 'c': -1.2, 'bogus': 1., 'ki': 'x', 'Fc': float('nan'), 'k_la': True})
    assert applied == {'kp_scale': 2.0, 'c': -1.0}

    half = round(TUNE_RAMP / 2 / DT_CTRL)
    first, _ = run(half)
    assert abs(controller.pid.k_p - 1.5 * KP_SCALE * KP_INTERP[-1]) < 1e-6 and abs(controller.model.c - (shipped['c'] - 1.0) / 2) < 1e-6
    second, lac_log = run(half)
    assert abs(controller.pid.k_p - 2.0 * KP_SCALE * KP_INTERP[-1]) < 1e-9 and controller.model.c == -1.0 and controller.model.Fc == shipped['Fc']
    assert lac_log.version == TUNED_VERSION_BIT | STICK_VERSION_BIT | STICK_LOCKOUT_VERSION_BIT
    steps = np.abs(np.diff(first + second))
    # both push right (the car is left of the plan): the torque moved a lot, a little at a time
    assert first[0] - second[-1] > 0.15 and max(steps) < 0.003

    assert controller.set_tune({}) == {}
    _, lac_log = run(2 * half)
    assert controller.tune_values() == shipped and controller.model == controller.base_model and \
      lac_log.version == STICK_VERSION_BIT | STICK_LOCKOUT_VERSION_BIT

  def test_steer_tune_shipped_unchanged(self):
    # no overrides: the same torque as a controller that never saw LateralTune
    outputs = []
    for tune in (None, {}):
      controller, run = self._steer_off_center()
      if tune is not None:
        controller.set_tune(tune)
      outputs.append(run(500)[0])
    assert outputs[0] == outputs[1]

  def test_controlsd_lateral_tune(self):
    # controlsd hands each new LateralTune to the controller once, and a param it can't use leaves the last tune in place
    controller, _ = self._steer_off_center()
    stub = SimpleNamespace(LaC=controller, lateral_tune=None, params=SimpleNamespace(get=lambda key: {'kp_scale': 1.5}))
    Controls.update_lateral_tune(stub)
    assert controller.tune_to['kp_scale'] == 1.5 and stub.lateral_tune == {'kp_scale': 1.5}
    controller.tune_frames = controller.tune_ramp_frames  # blended in: the same tune again doesn't restart the blend
    Controls.update_lateral_tune(stub)
    assert controller.tune_frames == controller.tune_ramp_frames

    def broken(key):
      raise ValueError("bad JSON")
    stub.params.get = broken
    Controls.update_lateral_tune(stub)
    assert controller.tune_to['kp_scale'] == 1.5

  def test_steer_slope_scale(self):
    # with slope_gain the feedback follows the column's slope against straight ahead: SLOPE_GAIN by default, 0 turns it
    # off, unchanged on a straight, weaker in a curve where the centering tanh is flat, to the power slope_gain, never
    # below SLOPE_SCALE_MIN
    CarInterface = interfaces[GM.CHEVROLET_VOLT]
    CP = CarInterface.get_non_essential_params(GM.CHEVROLET_VOLT)
    VM = VehicleModel(CP)
    c = LatControlSteer(CP.as_reader(), CarInterface(CP), DT_CTRL)
    assert c.slope_gain == SLOPE_GAIN > 0 and c.slope_scale(VM, 10., 30., 1.5) < 1.0
    c._apply_tune({**c.tune_shipped, 'slope_gain': 0.0})
    assert c.slope_scale(VM, 10., 30., 1.5) == 1.0
    c._apply_tune({**c.tune_shipped, 'slope_gain': 1.0})
    assert abs(c.slope_scale(VM, 10., 0., 0.) - 1.0) < 0.02
    ratio = c.column_stiffness(VM, 10., 30., 1.5) / c.column_stiffness(VM, 10., c.model.thc, 0.)
    assert ratio < 0.5 and abs(c.slope_scale(VM, 10., 30., 1.5) - ratio) < 1e-9
    assert c.slope_scale(VM, 3., 300., 2.5) == SLOPE_SCALE_MIN
    c._apply_tune({**c.tune_shipped, 'slope_gain': 0.7})
    assert abs(c.slope_scale(VM, 10., 30., 1.5) - ratio ** 0.7) < 1e-9

  def test_steer_slope_scale_scales_the_feedback(self):
    # in a steady curve with the car off the plan, P with slope_gain is P without it times the slope scale
    CarInterface = interfaces[GM.CHEVROLET_VOLT]
    CP = CarInterface.get_non_essential_params(GM.CHEVROLET_VOLT)
    VM = VehicleModel(CP)
    p = {}
    for gain in (0.0, 0.7):
      c = LatControlSteer(CP.as_reader(), CarInterface(CP), DT_CTRL)
      c._apply_tune({**c.tune_shipped, 'slope_gain': gain})
      CS = car.CarState.new_message()
      CS.vEgo = 10.
      CS.steeringAngleDeg = math.degrees(VM.get_steer_from_curvature(0.012, CS.vEgo, 0.))  # left, 1.2 m/s^2
      params = log.VehicleParameters.new_message()
      for _ in range(50):
        _, _, lac_log = c.update(True, CS, VM, params, False, -0.015, False, 0.2)  # the plan asks for 1.5 m/s^2
      p[gain] = (lac_log.p, c.slope_scale(VM, CS.vEgo, CS.steeringAngleDeg, -lac_log.actualLateralAccel))
    assert p[0.7][1] < 0.9 and abs(p[0.7][0] - p[0.0][0] * p[0.7][1]) < 1e-6

  def _steer_stuck(self, tune, frames, offset=0.3, pressed=False, moving=False):
    # 30 m/s on a straight plan, the car offset m/s^2 left of it, the wheel stuck where it is (or turning a step every other
    # frame): the stiction assist's torque, frame by frame, the outputs, and the last log
    controller, run = self._steer_off_center()
    CS = car.CarState.new_message()
    CS.vEgo = 30.
    VM = VehicleModel(interfaces[GM.CHEVROLET_VOLT].get_non_essential_params(GM.CHEVROLET_VOLT))
    CS.steeringAngleDeg = math.degrees(VM.get_steer_from_curvature(offset / CS.vEgo ** 2, CS.vEgo, 0.))
    CS.steeringPressed = pressed
    CS.steeringTorque = 1.5 if pressed else 0.
    params = log.VehicleParameters.new_message()
    if tune:
      controller.set_tune(tune)
      controller.tune_from, controller.tune_frames = controller.tune_to, controller.tune_ramp_frames
      controller._apply_tune(controller.tune_to)
    pushes, outputs = [], []
    for k in range(frames):
      if moving:
        CS.steeringAngleDeg += 0.0625 * (k % 2)
      output, _, lac_log = controller.update(True, CS, VM, params, False, 0., False, 0.2)
      pushes.append(controller.stiction.out)
      outputs.append(output)
    return controller, CS, np.array(pushes), np.array(outputs), lac_log

  def test_steer_stiction_assist_on_by_default(self):
    # shipped: the push is on at STICK_PUSH. LateralTune stick_push=0 turns it off (pulses asked for, but no push to pulse)
    controller, _, pushes, _, lac_log = self._steer_stuck(None, 300)
    assert controller.tune_shipped['stick_push'] == STICK_PUSH > 0. and pushes[-1] == -STICK_PUSH
    assert lac_log.version & STICK_VERSION_BIT
    _, _, pushes, _, lac_log = self._steer_stuck({'stick_push': 0., 'stick_hz': 3.}, 300)
    assert not np.any(pushes) and lac_log.version & (STICK_VERSION_BIT | STICK_LOCKOUT_VERSION_BIT) == 0

  def test_steer_stiction_assist_pushes_a_stuck_wheel(self):
    # the car is left of the plan (the feedback asks right): once the wheel has been still for STICK_WAIT the assist pushes
    # right at the EPS slew up to stick_push, and the output carries exactly that on top of the controller's without it
    controller, CS, pushes, outputs, lac_log = self._steer_stuck({'stick_push': 0.2}, 200)
    _, _, _, shipped, _ = self._steer_stuck({'stick_push': 0.}, 200)
    m = controller.model
    slew = float(np.interp(CS.vEgo, m.eps_slew_bp, m.eps_slew_v)) * DT_CTRL
    wait = round(STICK_WAIT / DT_CTRL)
    assert not np.any(pushes[:wait - 1]) and pushes[-1] == -0.2 and np.max(np.abs(np.diff(pushes))) <= slew + 1e-9
    assert abs((outputs[-1] - shipped[-1]) * m.steer_max_nm + 0.2) < 1e-6
    assert lac_log.version & STICK_VERSION_BIT

    # the wheel moves two steps: the push lets go, and comes back if it sticks again with the error still there
    params = log.VehicleParameters.new_message()
    VM = VehicleModel(interfaces[GM.CHEVROLET_VOLT].get_non_essential_params(GM.CHEVROLET_VOLT))
    CS.steeringAngleDeg -= STICK_MOVED
    after = []
    for _ in range(wait + 20):
      controller.update(True, CS, VM, params, False, 0., False, 0.2)
      after.append(controller.stiction.out)
    assert -0.2 < after[0] and all(b >= a for a, b in zip(after[:wait - 1], after[1:wait], strict=True)) and after[wait - 2] > -0.1
    assert after[-1] == -0.2

  def test_steer_stiction_assist_pwm(self):
    # stick_hz: pulses while the wheel stays stuck, each held for a share of its period that grows with the error
    duty = {}
    for offset in (0.1, 0.18):
      _, _, pushes, _, _ = self._steer_stuck({'stick_push': 0.2, 'stick_hz': 2.}, 500, offset=offset)
      held = pushes[100:]
      rising = np.sum((held[1:] < -0.19) & (held[:-1] >= -0.19))
      assert 7 <= rising <= 9 and held.min() >= -0.2 - 1e-9 and held.max() > -0.01
      duty[offset] = np.mean(held < -0.1)
    assert 0.3 < duty[0.1] < duty[0.18] < 0.95

  def test_steer_stiction_assist_waits_for_a_stuck_wheel(self):
    # no push while the driver steers, or while the wheel is turning anyway
    for kw in ({'pressed': True}, {'moving': True}):
      _, _, pushes, _, _ = self._steer_stuck({'stick_push': 0.4, 'stick_hz': 3.}, 300, **kw)
      assert not np.any(pushes), kw

  def _assist_reversal(self, lockout, reversal_error, gap):
    # a push to the left frees the wheel; gap s after it started, the error asks for the right with reversal_error.
    # Returns how long after that the assist starts its push to the right (None: not within 3 s)
    a, dt, slew = StictionAssist(DT_CTRL), DT_CTRL, 6.
    angle, t, started = 0., 0., None
    for k in range(round((gap + 3.) / dt)):
      t = k * dt
      if 0.4 <= t < 0.45:
        angle += STICK_MOVED   # the first push frees the wheel
      error = 0.1 if t < gap else -reversal_error
      a.update(True, 0.2, 0., error, angle, slew, lockout)
      if t >= gap and a.dir < 0. and started is None:
        started = t - gap
    return started

  def test_steer_stiction_lockout_on_by_default(self):
    # shipped: the lockout on at STICK_LOCKOUT; stick_lockout=0 turns it off, and then a reversal right after a push gets its
    # push once the wheel has been still STICK_WAIT
    controller, _, _, _, lac_log = self._steer_stuck(None, 100)
    assert controller.tune_shipped['stick_lockout'] == STICK_LOCKOUT > 0. and lac_log.version & STICK_LOCKOUT_VERSION_BIT
    controller, _, _, _, lac_log = self._steer_stuck({'stick_lockout': 0.}, 100)
    assert controller.stick_lockout == 0. and lac_log.version & STICK_LOCKOUT_VERSION_BIT == 0
    assert self._assist_reversal(0., 0.06, 0.6) < STICK_WAIT + 0.05

  def test_steer_stiction_lockout(self):
    # with stick_lockout, a small reversal within the window waits for it to end; a large one doesn't; the same direction
    # again isn't held up; LateralTune sets it and the version bit shows it
    started = self._assist_reversal(1.5, 0.06, 0.6)   # the first push started after STICK_WAIT, so the window ends 1.15 s in
    assert started is not None and abs(started - (STICK_WAIT + 1.5 - 0.6)) < 0.05
    assert self._assist_reversal(1.5, STICK_LOCKOUT_ERROR + 0.02, 0.6) < STICK_WAIT + 0.05
    a = StictionAssist(DT_CTRL)
    a.last_dir, a.since_push = 1., 0.2
    assert not a.locked_out(0.06, 1.5) and a.locked_out(-0.06, 1.5) and not a.locked_out(-0.06, 0.)
    controller, _, _, _, lac_log = self._steer_stuck({'stick_lockout': 1.5}, 100)
    assert controller.stick_lockout == 1.5 and lac_log.version & STICK_LOCKOUT_VERSION_BIT
    assert controller.set_tune({'stick_lockout': 9.})['stick_lockout'] == 3.0
