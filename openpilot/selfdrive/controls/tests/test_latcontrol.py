import dataclasses
import math
from types import SimpleNamespace
from unittest import mock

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
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from openpilot.selfdrive.controls.lib.latcontrol_torque import KP_INTERP
from openpilot.selfdrive.controls.lib import latcontrol_steer
from openpilot.selfdrive.controls.lib.latcontrol_steer import KP_SCALE
from openpilot.selfdrive.controls.lib.latcontrol_steer import DRIVER_STEER_HOLD, DRIVER_TORQUE_FRICTION, FRICTION_RATE_WIDTH, LatControlSteer, \
  SLOPE_GAIN, SLOPE_SCALE_MIN, STEER_LIMITED_LAG, TANH_SLEW_SHARE, TUNE_RAMP, TUNED_VERSION_BIT, YAW_CORRECTION_MAX, shipped_tune, \
  STICK_LOCKOUT, STICK_LOCKOUT_ERROR, STICK_LOCKOUT_VERSION_BIT, STICK_MOVED, STICK_PUSH, STICK_VERSION_BIT, STICK_WAIT, StictionAssist, \
  FF_HAND, HAND_MAX, HAND_OFFSET, FF_FRIC_RACK, FF_FRIC_RIGHT, FF_REFIT, FORM_MODELS, FORM_REFITS, FormFeedforward, \
  FormLearner, LEARN_PRIOR
from openpilot.selfdrive.controls.controlsd import Controls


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
    CS.steeringAngleDeg = math.degrees(VM.get_steer_from_curvature(0.045, CS.vEgo, 0.))  # asked for 0.05 (left)
    params = log.VehicleParameters.new_message()
    for _ in range(500):
      output, _, lac_log = controller.update(True, CS, VM, params, False, -0.05, False, 0.2)
    assert output == controller.steer_max and lac_log.saturated
    assert abs(controller.pid.i) < 0.05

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

  @mock.patch.object(latcontrol_steer, 'FF_FORM', 0.)  # the column model's own feedforward
  def test_steer_aligning_torque_saturates(self):
    # the feedforward's aligning torque is near linear in gentle curves and falls short of linear as the tires saturate
    CarInterface = interfaces[GM.CHEVROLET_VOLT]
    CP = CarInterface.get_non_essential_params(GM.CHEVROLET_VOLT)
    VM = VehicleModel(CP)
    aligning = {}
    for lat_accel in (0.3, 3.0):
      controller = LatControlSteer(CP.as_reader(), CarInterface(CP), DT_CTRL)
      m = controller.model
      CS = car.CarState.new_message()
      CS.vEgo = 20
      curvature = -lat_accel / CS.vEgo ** 2  # left
      CS.steeringAngleDeg = math.degrees(VM.get_steer_from_curvature(-curvature, CS.vEgo, 0.))
      params = log.VehicleParameters.new_message()
      for _ in range(300):
        _, _, lac_log = controller.update(True, CS, VM, params, False, curvature, False, 0.2)
      aligning[lat_accel] = lac_log.f * m.steer_max_nm - m.c - controller.tanh_ff
    assert abs(aligning[0.3] / (m.k_la * 0.3) - 1) < 0.01
    assert 0.7 < aligning[3.0] / (m.k_la * 3.0) < 0.8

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
    assert controller.steer_limited_threshold(45.) < controller.steer_limited_threshold(5.) < 0.12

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

  @mock.patch.object(latcontrol_steer, 'FF_FORM', 0.)  # the column model's own feedforward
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

  def test_steer_form_learner_recovers_terms(self):
    # samples made by the model with known (dc, dka, dfr) plus the fit's noise: the learner finds them, within its bounds
    m = FORM_MODELS[GM.CHEVROLET_VOLT]
    learner = FormLearner(m, DT_CTRL)
    rng = np.random.default_rng(0)
    truth = np.array([0.12, 0.08, -0.25])
    for _ in range(6000):
      v, roll, a = rng.uniform(8., 32.), rng.normal(0., 0.02), rng.normal(0., 1.2)
      angle, z, rate = math.degrees(a / v ** 2 * 2.69 * 16.9) + rng.normal(0., 2.), rng.uniform(-1., 1.), rng.normal(0., 5.)
      torque = learner.predict(v, roll, angle, z, rate, a, truth)[0] + rng.normal(0., 0.27)
      learner.learn(v, roll, angle, z, rate, torque, a)
    assert np.all(np.abs(learner.e - truth) < 0.04), learner.e
    assert np.all(np.abs(learner.e) <= 3. * np.asarray(LEARN_PRIOR) + 1e-9)

  def test_steer_form_low_speed_term(self):
    # the low-speed offset is in the feedforward and the learner alike: most of c_lo at a crawl, nothing at speed
    m = FORM_MODELS[GM.CHEVROLET_VOLT]
    assert m.c_lo > 0.
    m0 = dataclasses.replace(m, c_lo=0.)
    for v, lo, hi in ((0.5, 0.15, m.c_lo + 1e-9), (6., 0.03, 0.15), (20., -1e-4, 1e-4)):
      learned = FormLearner(m, DT_CTRL).predict(v, 0., 0., 0., 0., 0., np.zeros(3))[0] - \
        FormLearner(m0, DT_CTRL).predict(v, 0., 0., 0., 0., 0., np.zeros(3))[0]
      ff = FormFeedforward(m, DT_CTRL).update(True, v, 0., 0., 0., 0., 1.) - FormFeedforward(m0, DT_CTRL).update(True, v, 0., 0., 0., 0., 1.)
      assert lo < learned < hi and abs(ff - learned) < 1e-9, (v, learned, ff)

  def test_steer_ff_fric_rack(self):
    # the friction on the rack side (on by default): the same as on the column side at low torque, and smaller by the assist
    # curve's slope in a curve, whichever way the wheel turns
    assert FF_FRIC_RACK == 1.
    m = FORM_MODELS[GM.CHEVROLET_VOLT]
    for v in (6., 15., 30.):
      q = m.assist.at(v)
      for torque in (-2.4, -1.7, -0.2, 0., 0.2, 1.7, 2.4):
        rack = torque + m.assist._f(torque, q)[0] / 1024.
        for fric in (-0.02, 0.02):
          col, s0 = m.rack_friction(rack, fric, v, q)
          expected = s0 / (1. + m.assist._f(torque, q)[1] / 1024.)
          assert abs((col - torque) / fric - expected) < 0.01, (v, torque, fric)
          assert expected > 0.999 if abs(torque) < 0.5 else expected < 0.85

    def ff(share, lateral_accel, rate):
      f = FormFeedforward(m, DT_CTRL)
      out = [f.update(True, 30., lateral_accel, 0., angle, rate, 1., fric_rack=share) for angle in np.linspace(0., rate, 101)]
      return out[-1], f.fric
    for side in (-1., 1.):
      (off, fric), (half, _), (on, _) = (ff(share, side * 1.8, side * 5.) for share in (0., 0.5, 1.))
      assert fric * side > 0.3 and 0.03 < (off - on) * side < 0.5 * abs(fric)  # less torque into the curve
      assert abs(half - (off + on) / 2.) < 1e-6

  def test_steer_ff_fric_rack_learner(self):
    # the learner has the friction where the feedforward does: its slopes are its prediction's, and it finds the same terms
    m = FORM_MODELS[GM.CHEVROLET_VOLT]
    # a left curve, a right one, and a light right load where the right-side friction is halfway in
    e = np.array([0.05, 0.04, -0.1])
    for share, right in ((0., 1.), (0.5, 1.), (1., 1.), (0., 0.7), (0.5, 0.7), (1., 0.7)):
      learner = FormLearner(m, DT_CTRL)
      learner.fric_rack, learner.fric_right = share, right
      for args in ((28., 0.05, 6., 0.9, 4., 1.8), (28., -0.05, -6., -0.9, -4., -1.8), (28., -0.02, 0., -0.9, -4., 0.)):
        slope = learner.predict(*args, e)[1]
        for k in range(3):
          d = 1e-3 * np.eye(3)[k]
          numeric = (learner.predict(*args, e + d)[0] - learner.predict(*args, e - d)[0]) / 2e-3
          assert abs(numeric - slope[k]) < 2e-3, (share, right, args, k, numeric, slope[k])
    assert learner.fric_rack == 1. and learner.fric_right == 0.7
    rng = np.random.default_rng(0)
    truth = np.array([0.12, 0.08, -0.25])
    for _ in range(6000):
      v, roll, a = rng.uniform(8., 32.), rng.normal(0., 0.02), rng.normal(0., 1.2)
      angle, z, rate = math.degrees(a / v ** 2 * 2.69 * 16.9) + rng.normal(0., 2.), rng.uniform(-1., 1.), rng.normal(0., 5.)
      torque = learner.predict(v, roll, angle, z, rate, a, truth)[0] + rng.normal(0., 0.27)
      learner.learn(v, roll, angle, z, rate, torque, a)
    assert np.all(np.abs(learner.e - truth) < 0.04), learner.e

  def test_steer_ff_fric_right(self):
    # less friction once the load is well to the right (on by default), whichever way the wheel turns; the same straight
    # ahead and to the left, and never a torque that falls as the load grows
    assert FF_FRIC_RIGHT == 0.7
    m = FORM_MODELS[GM.CHEVROLET_VOLT]
    for rack, lo, hi in ((-6., 0.7, 0.701), (-1.6, 0.7, 0.71), (-0.8, 0.849, 0.851), (-0.2, 0.98, 1.), (0., 0.99, 1.), (6., 0.9999, 1.)):
      assert lo - 1e-9 <= m.right_friction(rack, FF_FRIC_RIGHT)[0] <= hi, rack
      assert m.right_friction(rack, 1.) == (1., 0.)

    def ff(right, lateral_accel, rate, share):
      f = FormFeedforward(m, DT_CTRL)
      out = [f.update(True, 30., lateral_accel, 0., angle, rate, 1., fric_rack=share, fric_right=right) for angle in np.linspace(0., rate, 101)]
      return out[-1], f.fric
    for share in (0., 1.):
      for rate in (-5., 5.):
        (off, fric), (on, _) = (ff(right, -1.8, rate, share) for right in (1., 0.7))
        assert abs(fric) > 0.3 and 0.1 < (off - on) / fric < 0.301, (share, rate)  # 30% of it, less by the assist's slope on the rack side
        (off, _), (on, _) = (ff(right, 1.8, rate, share) for right in (1., 0.7))
        assert abs(off - on) < 1e-3, (share, rate)
    q = m.assist.at(30.)
    for fric in (-0.5, 0.5):
      torque = [m.rack_friction(rack, m.right_friction(rack, 0.5)[0] * fric, 30., q)[0] for rack in np.linspace(-8., 8., 801)]
      assert np.all(np.diff(torque) > 0.)

  def test_steer_ff_fric_rack_tune(self):
    # on by default in the feedforward and the learner; LateralTune turns it off in both, marks the log, and a reset brings
    # it back
    controller, run = self._steer_off_center()
    blend = round(TUNE_RAMP / DT_CTRL)
    assert controller.ff_fric_rack == 1. and controller.learner.fric_rack == 1.
    assert controller.set_tune({'ff_fric_rack': -1.}) == {'ff_fric_rack': 0.}
    run(blend // 2)
    assert abs(controller.ff_fric_rack - 0.5) < 1e-6
    _, lac_log = run(blend)
    assert controller.ff_fric_rack == 0. and controller.learner.fric_rack == 0. and lac_log.version & TUNED_VERSION_BIT
    controller.set_tune({})
    _, lac_log = run(blend)
    assert controller.ff_fric_rack == 1. and controller.learner.fric_rack == 1. and not lac_log.version & TUNED_VERSION_BIT

  def test_steer_ff_fric_right_tune(self):
    # on by default in the feedforward and the learner; LateralTune turns it off in both and leaves the other knob alone
    controller, run = self._steer_off_center()
    blend = round(TUNE_RAMP / DT_CTRL)
    assert controller.ff_fric_right == 0.7 and controller.learner.fric_right == 0.7
    assert controller.set_tune({'ff_fric_right': 1.5}) == {'ff_fric_right': 1.}
    run(blend // 2)
    assert abs(controller.ff_fric_right - 0.85) < 1e-6
    _, lac_log = run(blend)
    assert controller.ff_fric_right == 1. and controller.learner.fric_right == 1. and lac_log.version & TUNED_VERSION_BIT
    assert controller.ff_fric_rack == 1. and controller.learner.fric_rack == 1.
    controller.set_tune({})
    _, lac_log = run(blend)
    assert controller.ff_fric_right == 0.7 and controller.learner.fric_right == 0.7 and not lac_log.version & TUNED_VERSION_BIT

  def _steer_weave(self, controller, frames=1500):
    # 25 m/s through a weaving plan with the car following it, so that every part of the feedforward and the learners move
    VM = VehicleModel(interfaces[GM.CHEVROLET_VOLT].get_non_essential_params(GM.CHEVROLET_VOLT))
    CS = car.CarState.new_message(vEgo=25.)
    params = log.VehicleParameters.new_message()
    outputs = []
    for k in range(frames):
      curvature = 1.5 / 25. ** 2 * math.sin(2. * math.pi * k * DT_CTRL / 6.)  # left positive
      CS.steeringAngleDeg = math.degrees(VM.get_steer_from_curvature(curvature, 25., 0.))
      CS.steeringTorqueEps = float(outputs[-1]) * 3. if outputs else 0.
      controller.update_yaw_rate(curvature * 25.)
      output, _, lac_log = controller.update(True, CS, VM, params, False, -curvature, False, 0.2)
      outputs.append(output)
    return outputs, lac_log

  def _volt_steer(self, tune=None):
    CP = interfaces[GM.CHEVROLET_VOLT].get_non_essential_params(GM.CHEVROLET_VOLT)
    controller = LatControlSteer(CP.as_reader(), interfaces[GM.CHEVROLET_VOLT](CP), DT_CTRL)
    if tune is not None:
      controller.set_tune(tune)
      controller.tune_frames = controller.tune_ramp_frames - 1  # in force from the first frame
    return controller

  def test_steer_ff_refit_on_by_default(self):
    # as shipped the refit drives, unmarked in the log; off, the torque is that of a controller without it, to the last bit
    assert FF_REFIT == 1.
    outputs, lac_log = self._steer_weave(self._volt_steer())
    assert not lac_log.version & TUNED_VERSION_BIT
    assert self._steer_weave(self._volt_steer({'ff_refit': 1.}))[0] == outputs
    with mock.patch.dict(latcontrol_steer.FORM_REFITS, clear=True):
      without = self._volt_steer()
    assert without.refit is None and without.refit_learner is None
    off, lac_log = self._steer_weave(self._volt_steer({'ff_refit': 0.}))
    assert self._steer_weave(without)[0] == off != outputs and lac_log.version & TUNED_VERSION_BIT

  def test_steer_ff_refit_tune(self):
    # blends from FORM_REFITS' feedforward to FORM_MODELS' and back; the friction knobs are the other's, the memory both's
    controller, run = self._steer_off_center()
    blend = round(TUNE_RAMP / DT_CTRL)
    assert controller.set_tune({'ff_refit': -1., 'ff_fric_rack': 0.5, 'ff_fric_right': 0.8, 'learn_memory': 60.})['ff_refit'] == 0.
    run(blend // 2)
    assert abs(controller.ff_refit - 0.5) < 1e-6
    run(blend)
    assert controller.ff_refit == 0.
    assert (controller.learner.fric_rack, controller.learner.fric_right) == (0.5, 0.8)
    assert (controller.refit_learner.fric_rack, controller.refit_learner.fric_right) == (0., controller.refit.m.fric_right)
    assert controller.learner.memory == controller.refit_learner.memory == 60.
    controller.set_tune({})
    run(blend)
    assert controller.tune_values() == shipped_tune(controller.base_model)
    # all the way in, the feedforward is the refit's alone
    controller = self._volt_steer({'ff_refit': 1.})
    with mock.patch.object(controller.refit, 'update', return_value=0.321):
      run = self._steer_off_center(controller)[1]
      _, lac_log = run(1)
    assert abs(lac_log.f * controller.model.steer_max_nm - 0.321) < 1e-6
    # and nothing the friction knobs do reaches it
    outputs = [self._steer_weave(self._volt_steer({'ff_refit': 1., **tune}))[0] for tune in ({}, {'ff_fric_rack': 0., 'ff_fric_right': 1.})]
    np.testing.assert_allclose(outputs[0], outputs[1], atol=1e-12)
    # a car without a refit ignores the knob
    with mock.patch.dict(latcontrol_steer.FORM_REFITS, clear=True):
      controller = self._volt_steer({'ff_refit': 1.})
    self._steer_weave(controller, 10)
    assert controller.ff_refit == 0.

  def test_steer_ff_refit_both_learn(self):
    # each learner sees what the other does all along, whichever feedforward drives: warm when an A/B block switches to it
    for tune in ({}, {'ff_refit': 0.}):
      controller = self._volt_steer(tune)
      self._steer_weave(controller)
      assert controller.refit_learner.samples == controller.learner.samples > 100
      for learner in (controller.learner, controller.refit_learner):
        assert np.any(np.abs(learner.e) > 1e-3)

  def test_steer_ff_refit_learns_the_lka_torque(self):
    # fitted to the LKA torque with the handwheel's reaction in it, so what the torsion bar reads hands off isn't added again;
    # neither learns from a driver's 0.5 Nm
    VM = VehicleModel(interfaces[GM.CHEVROLET_VOLT].get_non_essential_params(GM.CHEVROLET_VOLT))
    params = log.VehicleParameters.new_message()
    for driver, learns in ((-0.2, True), (0.6, False)):
      controller = self._volt_steer()
      CS = car.CarState.new_message(vEgo=25., steeringTorque=driver, steeringTorqueEps=0.7)
      with mock.patch.object(controller.learner, 'update') as default, mock.patch.object(controller.refit_learner, 'update') as refit:
        controller.update(True, CS, VM, params, False, 0., False, 0.2)
      (learn, *_, torque, _), (refit_learn, *_, refit_torque, _) = default.call_args.args, refit.call_args.args
      assert learn == refit_learn == learns
      assert abs(torque - (0.7 + driver)) < 1e-6 and abs(refit_torque - 0.7) < 1e-6

  def test_steer_refit_model(self):
    # its curve inverts at its own scale, steeper than today's; the learner's slopes are its prediction's, it finds the terms,
    # and its dc has as much room as the other's in this fit's rack Nm
    m, base = FORM_REFITS[GM.CHEVROLET_VOLT], FORM_MODELS[GM.CHEVROLET_VOLT]
    assert m.assist.gain == 1. / 64. and base.assist.gain == 1. / 1024.
    for v in (0., 5., 12., 25., 40.):
      q = m.assist.at(v)
      for torque in (-4., -1.5, -0.3, 0., 0.3, 1.5, 4.):
        f, df = m.assist._f(torque, q)
        assert abs(m.assist.invert(torque + f / 64., v) - torque) < 1e-5, (v, torque)
        assert df / 64. > base.assist._f(torque, base.assist.at(v))[1] / 1024.
    learner = FormLearner(m, DT_CTRL)
    np.testing.assert_allclose(learner.bound, FormLearner(base, DT_CTRL).bound * (m.rack_scale, 1., 1.))
    assert abs(m.rack_scale - m.k_r / base.k_r) < 1e-3
    # less friction to the right, coming in at the same load as the default's
    learner.fric_right = m.fric_right
    assert m.right_friction(-8., m.fric_right)[0] < 0.791 and m.right_friction(0., m.fric_right)[0] > 0.99
    for rack in (-3., -0.8, 0., 2.):
      assert abs(m.right_friction(rack * m.rack_scale, 0.7)[0] - base.right_friction(rack, 0.7)[0]) < 1e-9
    e = np.array([0.1, 0.04, -0.1])
    for args in ((28., 0.05, 6., 0.9, 4., 1.8), (28., -0.05, -6., -0.9, -4., -1.8), (28., -0.02, 0., -0.9, -4., 0.)):
      slope = learner.predict(*args, e)[1]
      for k in range(3):
        d = 1e-3 * np.eye(3)[k]
        numeric = (learner.predict(*args, e + d)[0] - learner.predict(*args, e - d)[0]) / 2e-3
        assert abs(numeric - slope[k]) < 2e-3, (args, k, numeric, slope[k])
    rng = np.random.default_rng(0)
    truth = np.array([0.24, 0.08, -0.25])
    for _ in range(6000):
      v, roll, a = rng.uniform(8., 32.), rng.normal(0., 0.02), rng.normal(0., 1.2)
      angle, z, rate = math.degrees(a / v ** 2 * 2.69 * 16.9) + rng.normal(0., 2.), rng.uniform(-1., 1.), rng.normal(0., 5.)
      torque = learner.predict(v, roll, angle, z, rate, a, truth)[0] + rng.normal(0., 0.27)
      learner.learn(v, roll, angle, z, rate, torque, a)
    assert np.all(np.abs(learner.e - truth) < (0.08, 0.04, 0.04)), learner.e

  def test_steer_ff_hand(self):
    # the LKA gives back what the steeper assist adds to a resting hand, so that together they turn the rack by what each does
    # alone; never more than the hand, nothing in the deadband, nothing for a driver who steers, and off by default
    assert FF_HAND == 0. and self._volt_steer().set_tune({'ff_hand': 2.}) == {'ff_hand': 1.}
    VM = VehicleModel(interfaces[GM.CHEVROLET_VOLT].get_non_essential_params(GM.CHEVROLET_VOLT))
    params = log.VehicleParameters.new_message()

    def settle(tune, driver, pressed=False, frames=300):
      controller = self._volt_steer(tune)
      CS = car.CarState.new_message(vEgo=25., steeringTorque=driver, steeringPressed=pressed)
      for _ in range(frames):
        controller.update(True, CS, VM, params, False, -1.2 / 25. ** 2, False, 0.2)
      return controller
    c = settle({'ff_hand': 1.}, 0.4)
    q = c.assist.at(25.)
    assert abs(c.hand - (0.3 - HAND_OFFSET)) < 1e-6
    # the same hand counts the same to either side: the band is centered on what the sensor reads with nobody holding the wheel
    for hand, counts in ((0.05, 0.), (0.09, 0.), (0.2, 0.1), (0.45, 0.35), (0.8, HAND_MAX)):
      left, right = (settle({'ff_hand': 1.}, HAND_OFFSET + side * hand, frames=2).hand for side in (1., -1.))
      assert abs(left - counts) < 1e-6 and abs(right + counts) < 1e-6, (hand, left, right)
    for torque in (-2., -0.7, 0., 0.7, 2., 3.8):
      for hand in (-0.5, -0.2, 0.2, 0.5):
        c.hand = hand
        fix = c.hand_correction(25., torque)
        rack = c.assist.rack(torque + fix + hand, q)
        assert abs(rack - c.assist.rack(torque, q) - c.assist.rack(hand, q)) < 1e-4
        assert -abs(hand) - 1e-6 < fix * math.copysign(1., hand) < 0.02, (torque, hand, fix)
    for driver, pressed, on in ((0.4, False, True), (-0.4, False, True), (0.09, False, False), (1.5, True, False)):
      c = settle({'ff_hand': 1.}, driver, pressed)
      assert (abs(c.hand_ff) > 0.02) == on and abs(c.hand_ff) < abs(driver)
      assert settle({}, driver, pressed).hand_ff == 0.
      half = settle({'ff_hand': 0.5}, driver, pressed)
      assert abs(half.hand_ff - 0.5 * c.hand_ff) < 0.15 * abs(c.hand_ff) + 1e-9
    # it comes and goes no faster than the feedforward's other terms, and a reset clears it
    c = settle({'ff_hand': 1.}, 0.4, frames=1)
    assert 0. < abs(c.hand_ff) <= c.tanh_slew_share * 10. * DT_CTRL + 1e-9
    c.reset()
    assert c.hand_ff == 0.

  def test_steer_max_from_car(self):
    # the output's full scale is the car controller's STEER_MAX: a 4 Nm Volt gets the same torque out of 3/4 the output,
    # and the torque budget grows with it
    CarInterface = interfaces[GM.CHEVROLET_VOLT]
    CP = CarInterface.get_non_essential_params(GM.CHEVROLET_VOLT)
    CI3 = CarInterface(CP)
    CI3.CC.params.STEER_MAX = 300
    outputs = {}
    for nm, CI in ((3., CI3), (4., CarInterface(CP)), (3., None)):  # None: no car controller (the sims), the model's own
      controller, run = self._steer_off_center(LatControlSteer(CP.as_reader(), CI, DT_CTRL))
      assert controller.model.steer_max_nm == nm and controller.pid.pos_limit == nm / latcontrol_steer.FEEDBACK_NM_PER_ACCEL
      outputs[(nm, CI is None)] = run(300)[0][-1]
    assert abs(outputs[(3., False)]) > 0.05
    assert abs(outputs[(4., False)] * 4. - outputs[(3., False)] * 3.) < 1e-9 and outputs[(3., True)] == outputs[(3., False)]

  def test_steer_assist_scale(self):
    # past FEEDBACK_TUNED_NM the feedback is divided by the assist curve's extra slope there; at or below it nothing changes
    CarInterface = interfaces[GM.CHEVROLET_VOLT]
    CP = CarInterface.get_non_essential_params(GM.CHEVROLET_VOLT)
    VM = VehicleModel(CP)
    def car_3nm():
      CI = CarInterface(CP)
      CI.CC.params.STEER_MAX = 300
      return CI
    A = latcontrol_steer.VOLT_ASSIST_SOURCE0  # the map the car runs
    def slope(T, v):
      return 1. + A._f(T, A.at(v))[1] / 64.
    c = LatControlSteer(CP.as_reader(), CarInterface(CP), DT_CTRL)
    for v in (5., 15., 25., 33.):
      c.assist_torque = 4.
      assert 0.68 < c.assist_scale(v) < 0.8 and abs(c.assist_scale(v) - slope(3., v) / slope(4., v)) < 1e-12
      c.assist_torque = latcontrol_steer.FEEDBACK_TUNED_NM
      assert c.assist_scale(v) == 1.
    c.set_tune({'ff_refit': 0.})  # the feedforward's map doesn't change the car's
    c._apply_tune(c.tune_to)
    for v in (1., 2., 4., 8., 15., 25., 33.):  # never more feedback than at 3 Nm, and less the harder the EPS works
      scales = []
      for c.assist_torque in np.arange(3., 4.01, 0.1):
        scales.append(c.assist_scale(v))
      assert scales[0] == 1. and np.all(np.diff(scales) <= 1e-12) and abs(scales[-1] - slope(3., v) / slope(4., v)) < 1e-12

    # a tight corner at 12 m/s: the feedforward alone asks for more than 3 Nm
    CS = car.CarState.new_message(vEgo=12.)
    CS.steeringAngleDeg = math.degrees(VM.get_steer_from_curvature(0.045, CS.vEgo, 0.))  # asked for 0.05 (left)
    params = log.VehicleParameters.new_message()
    def corner(controller, frames, curvature=-0.05):
      scales, outputs = [], []
      for _ in range(frames):
        scales.append(controller.assist_scale(CS.vEgo))
        outputs.append(controller.update(True, CS, VM, params, False, curvature, False, 0.2)[0])
      return scales, outputs
    # a 3 Nm car never commands past FEEDBACK_TUNED_NM: its feedback is untouched, frame by frame
    c3, c3_off = (LatControlSteer(CP.as_reader(), car_3nm(), DT_CTRL) for _ in range(2))
    c3_off.assist = None
    scales, outputs = corner(c3, 300)
    assert set(scales) == {1.} and c3.assist_torque <= 3. + 1e-9 and outputs == corner(c3_off, 300)[1]
    # a 4 Nm car goes past it, and its feedback is scaled by the slope ratio at the torque it commands
    c4 = LatControlSteer(CP.as_reader(), CarInterface(CP), DT_CTRL)
    scales, outputs = corner(c4, 300)
    assert c4.assist_torque > 3.2 and abs(c4.assist_torque - abs(outputs[-1]) * 4.) < 1e-6
    assert scales[0] == 1. and scales[-1] < 0.95 and abs(c4.assist_scale(12.) - slope(3., 12.) / slope(c4.assist_torque, 12.)) < 1e-12
    # the torque it reads the slope at follows a fall over ASSIST_RELEASE_TAU, then a reset clears it
    held = c4.assist_torque
    _, outputs = corner(c4, round(latcontrol_steer.ASSIST_RELEASE_TAU / DT_CTRL), curvature=0.)
    assert abs(outputs[-1]) * 4. < c4.assist_torque < held
    c4.reset()
    assert c4.assist_torque == 0. and c4.assist_scale(12.) == 1.

  def test_steer_form_learner_on_by_default(self):
    # the learner runs while engaged with nobody steering; its terms reach the torque through ff_learn and ff_form (both on):
    # the refit's own learner while the refit drives, the other's with ff_refit 0
    for refit, name in ((1., 'refit_learner'), (0., 'learner')):
      outputs = []
      for tune in ({'ff_form': 0.}, {'ff_learn': 0.}, {}):
        controller, run = self._steer_off_center()
        controller.update_yaw_rate(0.3 / 30.)
        controller.set_tune({**tune, 'ff_refit': refit})
        controller.tune_frames = controller.tune_ramp_frames - 1
        run(1)
        getattr(controller, name).e = np.array([0.3, 0.2, 0.])  # as if learned
        outputs.append(run(1)[0][0])
      assert outputs[0] != outputs[1] and outputs[1] != outputs[2], name
    controller, run = self._steer_off_center()
    assert controller.ff_learn == 1. and controller.ff_form == 1.
    run(100)
    assert controller.learner.samples == 0  # no yaw rate yet
    controller.update_yaw_rate(0.3 / 30.)
    CS = car.CarState.new_message(vEgo=30., steerFaultTemporary=True)
    VM = VehicleModel(interfaces[GM.CHEVROLET_VOLT].get_non_essential_params(GM.CHEVROLET_VOLT))
    for _ in range(100):  # the EPS dropped LKA: nothing learned
      controller.update(True, CS, VM, log.VehicleParameters.new_message(), False, 0., False, 0.2)
    assert controller.learner.samples == 0
    run(100)
    assert controller.learner.samples > 0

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
      CI = CarInterface(CP)
      CI.CC.params.STEER_MAX = 300  # without assist_scale, which starts past 3 Nm
      c = LatControlSteer(CP.as_reader(), CI, DT_CTRL)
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

