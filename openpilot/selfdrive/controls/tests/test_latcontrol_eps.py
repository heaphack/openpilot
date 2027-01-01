import itertools
import math
import random
import numpy as np
from types import SimpleNamespace
from unittest.mock import Mock

from openpilot.common.test import OpenpilotTestCase
from openpilot.common.parameterized import parameterized

from openpilot.cereal import log
from opendbc.car import structs
from opendbc.car.structs import car
from opendbc.car.car_helpers import interfaces
from opendbc.car.gm.values import CAR as GM
from opendbc.car.vehicle_model import VehicleModel
from openpilot.common.params import UnknownKeyName
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.controlsd import Controls
from openpilot.selfdrive.controls.lib.latcontrol_eps import LatControlEps, EPS_MODELS, EPS_UNITS, VERSION, DRIVER_STEER_HOLD, STEER_LIMITED_FRAMES, \
                                                            KP_SPEEDS, KP_EPS, KP_SCALE, KP_SCALE_SPEEDS, FEEDBACK_NM_PER_ACCEL, ERROR_FRICTION_NM, \
                                                            MechanicalFriction, side_force_centering_torque, angle_centering_torque, \
                                                            unknown_centering_torque, mechanical_centering_torque, tire_scrub_torque
from opendbc.car.lateral import FRICTION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque, INTERP_SPEEDS, KP_INTERP
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.lib.volt_eps import Steady


class Subscriptions(dict):
  valid = {'driverAssistance': False}
  logMonoTime = {'longitudinalPlan': 0, 'modelV2': 0}

def make(controller=LatControlEps, tune=None):
  CarInterface = interfaces[GM.CHEVROLET_VOLT]
  CP = CarInterface.get_non_essential_params(GM.CHEVROLET_VOLT)
  # upstream's Volt has a PID tune, a branch with the 4 Nm patch a torque one. LatControlEps reads neither
  if tune == 'torque' and CP.lateralTuning.which() != 'torque':
    CarInterface.configure_torque_tune(GM.CHEVROLET_VOLT, CP.lateralTuning)
  elif tune == 'pid' and CP.lateralTuning.which() != 'pid':
    CP.lateralTuning.init('pid')
  CI = CarInterface(CP)
  lac = controller(CP.as_reader(), CI, DT_CTRL)
  lac.test_CP = CP
  return lac, VehicleModel(CP), CI


def state(v=25., angle=0., torque=0., pressed=False):
  CS = car.CarState.new_message()
  CS.vEgo = v
  CS.steeringAngleDeg = angle
  CS.steeringTorque = torque
  CS.steeringPressed = pressed
  return CS


def settle(lac, VM, CS, curvature, frames=300, roll=0., active=True):
  """hold one request with the wheel where the request wants it, so the error is 0 and the output is the feedforward's.
  Engages once the request has been there for longer than the delay, as the integrator keeps what it sums before that"""
  params = log.VehicleParameters.new_message()
  params.roll = roll
  CS.steeringAngleDeg = math.degrees(VM.get_steer_from_curvature(-curvature, CS.vEgo, roll))
  for i in range(2 * frames):
    out = lac.update(active and i >= frames, CS, VM, params, False, curvature, False, 0.2)
  return out


class TestSteadyMap(OpenpilotTestCase):
  @parameterized.expand([(3.,), (4.,)])
  def test_addition_never_falls_with_the_command(self, cap):
    eps = Steady(lka_cap_nm=cap)
    for kmh in (0., 8., 20., 47., 80., 120., 190.):
      for driver in (-3., -0.5, 0., 0.12, 1., 3.):
        a = [eps.addition(c / 100., kmh, driver) for c in range(-eps.cap_code, eps.cap_code + 1)]
        assert all(y >= x for x, y in itertools.pairwise(a))
        assert eps.addition(0., kmh, driver) == 0.
        assert eps.limits(kmh, driver) == (a[0], a[-1])

  def test_no_driver_torque_slope(self):
    # with nothing on the torsion bar the first Nm of command adds 1 Nm directly and the low slope of the assist curve
    eps = Steady(lka_cap_nm=4.)
    for kmh in (30., 60., 100.):
      assert 1.6 < eps.addition(0.2, kmh) / 0.2 < 1.8
      assert eps.addition(4., kmh) > 12.
      assert eps.addition(4., kmh) < eps.addition(4., kmh - 10.)  # less assist the faster the car goes

  def test_inverse_is_the_nearest_command(self):
    rnd = random.Random(0)
    for cap in (3., 4.):
      eps = Steady(lka_cap_nm=cap)
      for _ in range(2000):
        kmh, driver = rnd.uniform(0., 190.), rnd.choice((0., rnd.uniform(-0.3, 0.3), rnd.uniform(-3., 3.)))
        lowest, highest = eps.limits(kmh, driver)
        want = rnd.uniform(1.2 * lowest, 1.2 * highest)
        lka, reached = eps.command_for_torque(want, kmh, driver)
        assert abs(round(lka * 100) - lka * 100) < 1e-9 and abs(lka) <= cap
        if not lowest <= want <= highest:
          assert not reached and eps.addition(lka, kmh, driver) == (lowest if want < lowest else highest)
          continue
        assert reached
        code = round(lka * 100)
        miss = abs(eps.addition(lka, kmh, driver) - want)
        for other in (code - 1, code + 1):
          if abs(other) <= eps.cap_code:
            assert miss <= abs(eps.addition(other / 100., kmh, driver) - want) + 1e-9

  def test_the_smallest_command_where_the_map_is_flat(self):
    eps = Steady(lka_cap_nm=4.)
    # the driver alone takes the assist to its limit, so a command the same way adds nothing: the answer is none, not the cap
    for driver in (5., -5.):
      assert eps.limits(2., driver)[driver > 0.] == 0.
      assert eps.command_for_torque(0., 2., driver) == (0., True)
      assert eps.command_for_torque(math.copysign(3., driver), 2., driver) == (0., False)
    # the highest addition is there before the cap, and the answer is the first command that gives it
    highest = eps.limits(2., 1.)[1]
    lka, reached = eps.command_for_torque(highest, 2., 1.)
    assert reached and 0. < lka < 4. and eps.addition(lka, 2., 1.) == highest and eps.addition(lka - 0.01, 2., 1.) < highest
    for driver in (-5., -1., 0., 1., 5.):
      for kmh in (0., 2., 30., 120.):
        assert eps.command_for_torque(0., kmh, driver) == (0., True)

  def test_not_a_number_is_no_command(self):
    eps = Steady(lka_cap_nm=4.)
    for want in (float('nan'), float('inf'), -float('inf')):
      assert eps.command_for_torque(want, 60.) == (0., False)

  def test_a_hand_on_the_wheel_takes_less_command(self):
    eps = Steady(lka_cap_nm=4.)
    alone, _ = eps.command_for_torque(3., 60., 0.)
    with_hand, _ = eps.command_for_torque(3., 60., 1.)
    against_hand, _ = eps.command_for_torque(3., 60., -1.)
    assert with_hand < alone < against_hand

  def test_return_to_center_pushes_back(self):
    eps = Steady(lka_cap_nm=4.)
    assert eps.return_to_center(20., 40.) < -1. and eps.return_to_center(20., -40.) > 1.
    assert eps.return_to_center(20., 0.) == 0.
    assert abs(eps.return_to_center(20., 40., 2.)) < 1e-9  # the EPS lets go once the driver holds the wheel
    # the command's own share doesn't depend on it
    assert eps.addition(1., 20., 0., 40.) == eps.addition(1., 20., 0., 0.)

  def test_pull_compensation_comes_in_with_speed(self):
    eps = Steady(lka_cap_nm=4., pull_nm=0.6)
    for kmh, share in ((0., 0.), (10., 0.), (20., 1 / 3), (25., 0.5), (40., 1.), (120., 1.)):
      assert abs(eps.pull_compensation(kmh) - 0.6 * share) < 1e-9
    assert Steady(lka_cap_nm=4., pull_nm=-0.6).pull_compensation(40.) == -0.6
    # a unit that has learned none, one with the feature off, and the unit's own limit
    assert Steady(lka_cap_nm=4.).pull_compensation(100.) == 0.
    assert Steady(lka_cap_nm=4., pull_nm=0.6, output_mode=0).pull_compensation(100.) == 0.
    assert Steady(lka_cap_nm=4., pull_nm=5.).pull_compensation(100.) == 3.
    # it is there with the command at zero too: nothing of it in what the command adds
    plain = Steady(lka_cap_nm=4.)
    for lka in (-2., 0., 0.5, 3.):
      assert eps.addition(lka, 60., 0.2) == plain.addition(lka, 60., 0.2) and eps.pinion(lka, 60., 0.2) == plain.pinion(lka, 60., 0.2)

  def test_request_rate(self):
    eps = Steady(lka_cap_nm=4.)
    assert abs(eps.request_rate(30.) - 9.89) < 0.01 and abs(eps.request_rate(180.) - 2.93) < 0.01


class TestLatControlEps(OpenpilotTestCase):
  def test_full_scale_from_the_car_controller(self):
    lac, _, CI = make()
    assert lac.steer_max_nm == CI.CC.params.STEER_MAX / 100.
    assert lac.eps.cap_code == CI.CC.params.STEER_MAX

  def test_output_is_a_whole_command(self):
    lac, VM, _ = make()
    for curvature in (-0.004, -0.001, 0., 0.0007, 0.003):
      torque, _, lac_log = settle(lac, VM, state(), curvature)
      counts = torque * lac.steer_max_nm * 100
      assert abs(counts - round(counts)) < 1e-6
      assert lac_log.version == VERSION and lac_log.active

  def test_left_request_gives_left_torque(self):
    lac, VM, _ = make()
    outs = [settle(lac, VM, state(), c)[0] for c in (0.003, 0.0015, 0., -0.0015, -0.003)]  # right to left
    assert all(b > a for a, b in itertools.pairwise(outs))
    assert outs[0] < 0. < outs[-1]

  def test_straight_level_road_holds_the_pull(self):
    # with nothing asked on a level road the command adds the steering's own pull, less what the EPS's pull compensation
    # gives at that speed: none of it at 10 km/h, all of it from 40 km/h
    m, unit = EPS_MODELS[GM.CHEVROLET_VOLT], EPS_UNITS[GM.CHEVROLET_VOLT]
    assert m.unknown_steering_pull_torque < 0. < unit.pull_compensation_nm
    for kmh, share in ((20., 1 / 3), (25., 0.5), (40., 1.), (90., 1.)):
      lac, VM, _ = make()
      assert lac.eps.pull_compensation(kmh) == share * unit.pull_compensation_nm
      torque, _, _ = settle(lac, VM, state(v=kmh / 3.6), 0.)
      assert abs(lac.eps.addition(torque * lac.steer_max_nm, kmh) - (m.unknown_steering_pull_torque - share * unit.pull_compensation_nm)) < 0.03

  def test_the_parts_of_the_load_model(self):
    m = EPS_MODELS[GM.CHEVROLET_VOLT]
    # each pushes back to straight: to the left for a left turn, as much to the right for a right one
    for part, args in ((side_force_centering_torque, (1.5, 0.)), (angle_centering_torque, (30.,)), (unknown_centering_torque, (30.,))):
      assert part(m, *args) > 0.3 and part(m, *[-a for a in args]) == -part(m, *args)
    assert abs(side_force_centering_torque(m, 1., 0.) - m.side_force_gain) < 1e-12
    # the road's roll counts as the lateral acceleration it is
    assert abs(side_force_centering_torque(m, 0., 0.03) - side_force_centering_torque(m, 9.81 * math.sin(0.03), 0.)) < 1e-3
    # the angle's part goes with the road wheel's angle, the unknown one is all there within a few degrees
    assert abs(angle_centering_torque(m, 90.) - m.angle_gain * math.sin(math.radians(90. / m.steer_ratio))) < 1e-12
    assert 0.75 * m.unknown_centering < unknown_centering_torque(m, m.unknown_centering_width) < unknown_centering_torque(m, 300.) <= m.unknown_centering
    assert mechanical_centering_torque(m, 1.5, 0.02, 30.) == \
           side_force_centering_torque(m, 1.5, 0.02) + angle_centering_torque(m, 30.) + unknown_centering_torque(m, 30.)
    # tire scrub: the same wheel rate takes half as much at twice the speed, and no more beyond its limit
    assert abs(tire_scrub_torque(m, 10., 10.) - m.tire_scrub) < 1e-12 and abs(tire_scrub_torque(m, 10., 20.) - m.tire_scrub / 2.) < 1e-12
    assert tire_scrub_torque(m, -10., 10.) == -tire_scrub_torque(m, 10., 10.)
    assert tire_scrub_torque(m, 500., 10.) == tire_scrub_torque(m, 500., 0.) == m.tire_scrub * m.tire_scrub_limit

  def test_friction_keeps_the_way_the_wheel_last_moved(self):
    m = EPS_MODELS[GM.CHEVROLET_VOLT]
    friction = MechanicalFriction(m)
    assert friction.update(5.) == 0.  # nothing known of how it got there
    for i in range(1, 301):
      torque = friction.update(5. + 0.01 * i)  # 3 deg to the left
    assert 0.99 * m.friction < torque <= m.friction
    assert friction.update(8.) == torque  # held: it stays
    # back by the turnover: most of the way around. Back by a few of them: all of it the other way
    for i in range(1, 51):
      back = friction.update(8. - 0.01 * i)
    assert -0.5 * m.friction < back < 0.
    for i in range(51, 301):
      back = friction.update(8. - 0.01 * i)
    assert -m.friction <= back < -0.99 * m.friction
    friction.reset()
    assert friction.update(0.) == 0.

  def test_feedforward_matches_the_load_model(self):
    lac, VM, _ = make()
    m = EPS_MODELS[GM.CHEVROLET_VOLT]
    v, curvature = 22., -0.003  # left, 1.45 m/s^2
    CS = state(v=v)
    torque, _, _ = settle(lac, VM, CS, curvature)
    angle = CS.steeringAngleDeg
    assert angle > 2.
    # the plan never moved, so no friction and no tire scrub
    load = m.side_force_gain * 0.003 * v ** 2 + m.angle_gain * math.sin(math.radians(angle / m.steer_ratio)) + \
           m.unknown_centering * math.tanh(angle / m.unknown_centering_width) + m.unknown_steering_pull_torque
    addition = load - lac.eps.return_to_center(v * 3.6, angle) - lac.eps.pull_compensation(v * 3.6)
    assert abs(lac.eps.addition(torque * lac.steer_max_nm, v * 3.6) - addition) < 0.05

  def test_friction_and_tire_scrub_follow_the_planned_motion(self):
    # the plan turns in at a steady rate and the wheel follows it by the delay, so there is no error and the PID's
    # feedforward is the load model's. Then the same back out
    m = EPS_MODELS[GM.CHEVROLET_VOLT]
    params = log.VehicleParameters.new_message()
    delay, frames = 0.2, 400
    for v in (8., 16.):
      lac, VM, _ = make()
      CS = state(v=v)
      step = -2e-5 * (8. / v) ** 2  # to the left, 0.13 m/s^2 per second
      plan = [0.] * 21
      for way in (1., -1.):
        for _ in range(frames):
          plan.append(plan[-1] + way * step)
          CS.steeringAngleDeg = math.degrees(VM.get_steer_from_curvature(-plan[-21], v, 0.))  # the setpoint's frame
          _, _, lac_log = lac.update(True, CS, VM, params, False, plan[-1], False, delay)
        assert abs(lac_log.error) < 1e-6
        angle, before = (math.degrees(VM.get_steer_from_curvature(-c, v, 0.)) for c in (plan[-1], plan[-2]))
        rate = (angle - before) / DT_CTRL
        assert way * rate > 1. and (angle > 5. if way > 0. else abs(angle) < 1.)
        load = mechanical_centering_torque(m, -plan[-1] * v ** 2, 0., angle) + m.unknown_steering_pull_torque
        load += way * m.friction + tire_scrub_torque(m, rate, v)
        assert abs(tire_scrub_torque(m, rate, v)) > 0.03
        feedforward = load - lac.eps.return_to_center(v * 3.6, angle) - lac.eps.pull_compensation(v * 3.6)
        assert abs(-FEEDBACK_NM_PER_ACCEL * lac_log.f - feedforward) < 0.03

  def test_road_roll_counts_in_full(self):
    m = EPS_MODELS[GM.CHEVROLET_VOLT]
    lac, VM, _ = make()
    flat, _, _ = settle(lac, VM, state(), 0.)
    lac, VM, _ = make()  # a new one: the plan's angle would have moved, and friction keeps that
    CS = state()
    banked, _, _ = settle(lac, VM, CS, 0., roll=0.03)

    def add(torque):
      return lac.eps.addition(torque * lac.steer_max_nm, 25. * 3.6)

    # on a banked road the vehicle model holds a steering angle, so the two angle terms come with the roll's own
    angle = CS.steeringAngleDeg
    expected = mechanical_centering_torque(m, 0., 0.03, angle) - lac.eps.return_to_center(25. * 3.6, angle)
    assert abs(angle) > 0.1 and abs(side_force_centering_torque(m, 0., 0.03) - m.side_force_gain * 9.81 * 0.03) < 1e-3
    assert abs((add(banked) - add(flat)) - expected) < 0.05

  def test_the_feedback_is_the_one_that_was_driven(self):
    # the PID's output becomes torque at version 33's gain, whatever the load model's is now
    m = EPS_MODELS[GM.CHEVROLET_VOLT]
    assert FEEDBACK_NM_PER_ACCEL == 3.917 and ERROR_FRICTION_NM == 0.679 and m.side_force_gain < 3.5
    params = log.VehicleParameters.new_message()
    kmh = 90.
    lac, VM, _ = make()
    _, _, on_the_plan = lac.update(True, state(), VM, params, False, 0., False, 0.2)
    for angle in (0.2, 1., 4.):  # the wheel to the left of a straight plan
      lac, VM, _ = make()
      torque, _, lac_log = lac.update(True, state(angle=angle), VM, params, False, 0., False, 0.2)
      assert lac_log.error > 0.
      # the friction term's answer to the error, all of it from FRICTION_THRESHOLD on
      friction = min(lac_log.error / FRICTION_THRESHOLD, 1.) * ERROR_FRICTION_NM / FEEDBACK_NM_PER_ACCEL
      assert abs((lac_log.f - on_the_plan.f) - friction) < 1e-6
      # and the whole of it, at the pinion
      asked = -FEEDBACK_NM_PER_ACCEL * (lac_log.p + lac_log.i + lac_log.f)
      lowest, highest = lac.eps.limits(kmh)
      assert lowest < asked < highest
      assert abs(lac.eps.addition(torque * lac.steer_max_nm, kmh) - asked) < 0.02

  def test_inactive(self):
    lac, VM, _ = make()
    torque, _, lac_log = settle(lac, VM, state(), -0.003, active=False)
    assert torque == 0. and not lac_log.active

  def test_saturation(self):
    lac, VM, _ = make()
    CS = state(v=30.)
    params = log.VehicleParameters.new_message()
    for _ in range(1000):
      _, _, lac_log = lac.update(True, CS, VM, params, False, 0, True, 0.2)
    assert lac_log.saturated
    for _ in range(1000):
      _, _, lac_log = lac.update(True, CS, VM, params, False, 0, False, 0.2)
    assert not lac_log.saturated
    for _ in range(1000):
      torque, _, lac_log = lac.update(True, CS, VM, params, False, 1, False, 0.2)
    assert lac_log.saturated and abs(torque) == 1.

  def test_integrator_stays_within_what_the_command_can_add(self):
    lac, VM, _ = make()
    CS = state(v=30.)
    params = log.VehicleParameters.new_message()
    for _ in range(3000):
      lac.update(True, CS, VM, params, False, 1, False, 0.2)
    lowest, highest = lac.eps.limits(30. * 3.6)
    assert lac.pid.neg_limit - 1e-6 <= lac.pid.control <= lac.pid.pos_limit + 1e-6
    assert abs(lac.pid.i) < (highest - lowest) / 3.

  def test_steer_limited(self):
    # carOutput answers one of the last requests, not this frame's. A torque that is none of them was changed by the car
    lac, VM, _ = make()
    params = log.VehicleParameters.new_message()
    CS = state(v=20.)
    requests = []
    for i in range(12):
      CS.steeringAngleDeg = 1. * i  # the command moves every frame, by more than the tolerance
      requests.append(lac.update(True, CS, VM, params, False, 0., False, 0.2)[0])
    assert all(abs(b - a) > 0.015 for a, b in itertools.pairwise(requests)) and abs(requests[-1]) < 1.
    for request in requests[-STEER_LIMITED_FRAMES:]:
      assert not lac.steer_limited(request)
      assert not lac.steer_limited(request + 0.002)  # the car rounds to whole counts
    assert lac.steer_limited(requests[-STEER_LIMITED_FRAMES - 1])
    assert lac.steer_limited(min(requests) - 0.05) and lac.steer_limited(0.)  # past the newest, and long ago
    # nothing asked, nothing put out
    for _ in range(STEER_LIMITED_FRAMES):
      lac.update(False, CS, VM, params, False, 0., False, 0.2)
    assert not lac.steer_limited(0.)

  @parameterized.expand([('roll',), ('angleOffsetDeg',), ('steeringAngleDeg',), ('steeringTorque',), ('vEgo',), ('curvature',), ('delay',),
                         ('steer ratio',)])
  def test_an_input_that_is_not_a_number(self, which):
    lac, VM, _ = make()
    good, _, _ = settle(lac, VM, state(), -0.002)
    assert good > 0.05
    params = log.VehicleParameters.new_message()
    CS = state()
    CS.steeringAngleDeg = math.degrees(VM.get_steer_from_curvature(0.002, CS.vEgo, 0.))
    curvature, delay, ratio = -0.002, 0.2, VM.sR
    nan = float('nan')
    if which in ('roll', 'angleOffsetDeg'):
      setattr(params, which, nan)
    elif which in ('steeringAngleDeg', 'steeringTorque', 'vEgo'):
      setattr(CS, which, nan)
    elif which == 'curvature':
      curvature = nan
    elif which == 'delay':
      delay = nan
    else:
      VM.sR = nan
    torque, _, lac_log = lac.update(True, CS, VM, params, False, curvature, False, delay)
    assert torque == 0. and not lac_log.active
    # and nothing of it stays: the next frames are those of a controller that never saw it
    VM.sR = ratio
    params = log.VehicleParameters.new_message()
    CS = state()
    CS.steeringAngleDeg = math.degrees(VM.get_steer_from_curvature(0.002, CS.vEgo, 0.))
    for _ in range(150):
      torque, _, lac_log = lac.update(True, CS, VM, params, False, -0.002, False, 0.2)
      assert math.isfinite(torque) and lac_log.active
    assert abs(torque - good) < 0.02 and math.isfinite(lac.pid.i)

  def test_nothing_asked_with_the_driver_holding_hard(self):
    # 5 Nm on the wheel at walking pace takes the assist to its limit on that side: the command can add nothing there
    for driver in (-5., 5.):
      lac, VM, _ = make()
      params = log.VehicleParameters.new_message()
      CS = state(v=2. / 3.6, torque=driver, pressed=True)
      for _ in range(300):
        torque, _, _ = lac.update(True, CS, VM, params, False, 0., False, 0.2)
        assert abs(torque) * lac.steer_max_nm < 1.5

  def test_feedback_against_a_steering_driver_is_the_highway_s(self):
    v = 5.
    highway = KP_EPS[-1] / float(np.interp(v, KP_SPEEDS, KP_EPS))
    assert highway < 0.2
    params = log.VehicleParameters.new_message()

    def p_term(driver, pressed, frames=1, lac=None):
      # the wheel 20 deg left of a straight plan: the feedback wants right
      lac = lac or make()[0]
      VM = make()[1]
      for _ in range(frames):
        _, _, lac_log = lac.update(True, state(v=v, angle=20., torque=driver, pressed=pressed), VM, params, False, 0., False, 0.2)
      return lac_log.p, lac

    alone, _ = p_term(0., False)
    assert alone > 0.5
    against, lac = p_term(1.5, True)  # the driver holds it left
    assert abs(against - highway * alone) < 1e-6
    assert abs(p_term(-1.5, True)[0] - alone) < 1e-6  # the driver steers right too: untouched
    # for DRIVER_STEER_HOLD after they let go, and the integrator holds that long
    frames = int(DRIVER_STEER_HOLD / DT_CTRL)
    held, _ = p_term(0., False, frames - 1, lac)
    assert abs(held - highway * alone) < 1e-6 and lac.pid.i == 0.
    after, _ = p_term(0., False, 2, lac)
    assert abs(after - alone) < 1e-6 and lac.pid.i != 0.

  def test_the_torsion_bar_counts_both_ways(self):
    # the EPS adds the torsion bar's torque to the command before its assist curve whichever way it points, so the same
    # load takes less command with the bar's torque that way and more with it against
    kmh = 36.

    def command(bar):
      lac, VM, _ = make()
      CS = state(v=kmh / 3.6, torque=bar)
      torque, _, _ = settle(lac, VM, CS, -0.02)  # left, 2 m/s^2
      return torque * lac.steer_max_nm, lac, CS.steeringAngleDeg

    alone, lac, angle = command(0.)
    assert 0.5 < alone < lac.steer_max_nm - 0.5
    load = lac.eps.addition(alone, kmh) + lac.eps.return_to_center(kmh, angle)
    for bar in (0.9, 0.3, -0.3, -0.9):
      lka, lac, _ = command(bar)
      assert (lka < alone) == (bar > 0.) and abs(lka - alone) > 0.1
      # at the pinion it comes to the same: the command's share with that torque on the bar, and what the EPS's own
      # return-to-center still gives with it
      assert abs(lac.eps.addition(lka, kmh, bar) + lac.eps.return_to_center(kmh, angle, bar) - load) < 0.06
      # and the PID's limits are what the capped command can add with that torque on the bar
      lowest, highest = lac.eps.limits(kmh, bar)
      assert abs(lac.pid.neg_limit + highest / FEEDBACK_NM_PER_ACCEL) < 1e-3 and abs(lac.pid.pos_limit + lowest / FEEDBACK_NM_PER_ACCEL) < 1e-3
    free = lac.eps.limits(kmh)[1]
    assert lac.eps.limits(kmh, -0.3)[1] < free - 1. and lac.eps.limits(kmh, 0.3)[1] > free + 1.

  def test_feedback_is_latcontrol_torque_s_scaled_below_highway_speed(self):
    eps, VM, _ = make()
    torque, _, _ = make(LatControlTorque, tune='torque')
    assert eps.pid._k_i == torque.pid._k_i
    assert KP_SCALE_SPEEDS == [12., 20.] and KP_SCALE == [0.4, 1.0]
    assert eps.pid._k_p == [KP_SPEEDS, KP_EPS] and torque.pid._k_p == [INTERP_SPEEDS, KP_INTERP]
    # the same error gives the same proportional term from 20 m/s up and KP_SCALE[0] of it up to 12 m/s
    params = log.VehicleParameters.new_message()
    for v, scale in ((1., 0.4), (3., 0.4), (5., 0.4), (10., 0.4), (12., 0.4), (15., 0.625), (20., 1.), (30., 1.), (40., 1.)):
      CS = state(v=v, angle=3.)
      _, _, a = eps.update(True, CS, VM, params, False, 0., False, 0.2)
      _, _, b = torque.update(True, CS, VM, params, False, 0., False, 0.2)
      assert abs(a.error - b.error) < 1e-9 and abs(a.p - scale * b.p) < 1e-6 * max(1., abs(b.p))  # the log's are 32 bit
    # and nowhere more than LatControlTorque's
    for v in np.arange(0., 45., 0.25):
      assert np.interp(v, KP_SPEEDS, KP_EPS) <= np.interp(v, INTERP_SPEEDS, KP_INTERP) + 1e-12

  @parameterized.expand([('pid',), ('torque',)])
  def test_controlsd_publishes_its_log_whatever_the_tune(self, tune):
    # controlsd files the log by the car's tune; this controller's is a torqueState on a car with a PID tune too
    lac, VM, _ = make(tune=tune)
    controls = Controls.__new__(Controls)  # no processes or sockets; publish() and the message schemas are real
    controls.CP = lac.test_CP
    controls.LaC = lac
    controls.LoC = LongControl(controls.CP)
    controls.curvature = controls.desired_curvature = 0.
    controls.calibrated_pose = None
    controls.steer_limited_by_safety = False
    controls.pm = Mock()
    CS = state(v=20.)
    controls.sm = Subscriptions({
      'carState': CS,
      'carOutput': SimpleNamespace(actuatorsOutput=structs.CarControl.Actuators()),
      'longitudinalPlan': SimpleNamespace(shouldStop=False, hasLead=False),
      'selfdriveState': log.SelfdriveState(state='enabled', enabled=True, active=True),
      'driverMonitoringState': SimpleNamespace(noResponseForceDecel=False),
    })
    assert controls.CP.lateralTuning.which() == tune
    torque, _, lac_log = lac.update(True, CS, VM, log.VehicleParameters.new_message(), False, -0.002, False, 0.2)
    CC = structs.CarControl()
    CC.enabled = CC.latActive = True
    CC.actuators.torque = float(torque)
    controls.publish(CC, lac_log)
    sent = {call.args[0]: call.args[1] for call in controls.pm.send.call_args_list}
    lateral = sent['controlsState'].controlsState.lateralControlState
    assert lateral.which() == 'torqueState' and lateral.torqueState.version == VERSION
    # limited or not is the controller's own test: carOutput against its last requests
    assert not controls.steer_limited_by_safety  # still 0, as the request was a frame ago
    for _ in range(STEER_LIMITED_FRAMES):
      lac.update(True, CS, VM, log.VehicleParameters.new_message(), False, -0.002, False, 0.2)
    controls.publish(CC, lac_log)
    assert controls.steer_limited_by_safety
    controls.sm['carOutput'].actuatorsOutput.torque = float(torque)
    controls.publish(CC, lac_log)
    assert not controls.steer_limited_by_safety

  def test_baseline_param_where_the_library_does_not_have_it(self):
    # a tree with this patch and a parameter library built before it: controlsd still starts, on LatControlEps
    controls = Controls.__new__(Controls)
    controls.params = Mock()
    controls.params.get_bool.side_effect = UnknownKeyName("LateralTorqueBaseline")
    assert controls.lateral_torque_baseline() is False
    controls.params.get_bool.side_effect = None
    controls.params.get_bool.return_value = True
    assert controls.lateral_torque_baseline() is True
