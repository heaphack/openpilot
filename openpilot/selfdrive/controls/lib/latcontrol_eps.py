import math
import numpy as np
from collections import deque
from dataclasses import dataclass

from openpilot.cereal import log
from opendbc.car.lateral import FRICTION_THRESHOLD
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.pid import PIDController
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.latcontrol_torque import INTERP_SPEEDS, KP_INTERP, KI, LP_FILTER_CUTOFF_HZ, JERK_LOOKAHEAD_SECONDS, \
                                                               LAT_ACCEL_REQUEST_BUFFER_SECONDS
from openpilot.selfdrive.controls.lib.volt_eps import Steady

# LatControlTorque for a car whose power steering (EPS) is known from its firmware.
#
# LatControlTorque asks for a lateral acceleration and takes the torque to be proportional to it. On the Volt the EPS sits
# in between: it adds the LKA command to the torsion bar's torque and sends the sum through its assist curve, so what the
# command adds at the pinion grows faster than the command, less so the faster the car goes, and more with a hand on the
# wheel. Upstream covers that with one fitted curve for all speeds (opendbc's NON_LINEAR_TORQUE_PARAMS).
#
# Here the torque the steering takes at the pinion comes from a model of the car (LoadModel: each part named for what
# causes it, six constants fitted on drives). What the EPS gives on its own comes off it, and the EPS's map, inverted,
# gives the LKA command that adds the rest (volt_eps.Steady, from the firmware). All in Nm at the pinion, left positive:
#
#   load     = mechanical_centering_torque + mechanical_friction + tire_scrub_torque + unknown_steering_pull_torque
#              where mechanical_centering_torque = side_force_centering_torque + angle_centering_torque
#                                                  + unknown_centering_torque
#   addition = load - eps.return_to_center - eps.pull_compensation + feedback         what the LKA command has to add
#   command  = eps.command_for_torque(addition, speed, torsion bar, steering angle)
#
# The load model reads the plan and nothing else: the planned lateral acceleration and the steering angle that goes with
# it. Fed the measured angle its angle terms would be feedback that cancels the steering's own centering.
#
# The addition is the command's own share. The assist the EPS gives the driver's torque is left alone: it is there with
# the command at zero too.
#
# Feedback is LatControlTorque's: the delay-aligned PID on lateral acceleration with its integral gain, its proportional
# gain from 20 m/s up (KP_SCALE of it below), and the answer of its friction term to the error (ERROR_FRICTION_NM).
# FEEDBACK_NM_PER_ACCEL turns what it asks for into Nm at the pinion. The loop gain is not LatControlTorque's at any
# speed: the same error moves the command by FEEDBACK_NM_PER_ACCEL / the map's slope, which is 0.7 to 0.9 times what the
# Volt's LatControlTorque tune does with it on a straight and 0.5 to 0.9 times in a 1.5 m/s^2 curve, least at low speed,
# and KP_SCALE comes on top of that.
#
# The torsion bar. Its torque moves the command along the assist curve: with it the same command adds more, against it
# less. The low-passed torque goes into the map as it reads, both ways. Hands off it is not zero: in a turn it reads 0.2
# to 0.4 Nm against the command, and at 2 to 4 Nm of command that takes 1.4 to 3.2 Nm off what the command adds at the
# pinion (first drive, 2026-12-31, where only torque with the command was counted and the feedback made up the rest).
# The same goes for a hand: against the command it now raises it, up to the cap.
#
# The driver. While they steer (steeringPressed, and DRIVER_STEER_HOLD after), feedback against them is no stiffer than
# at highway speed and the integrator holds, as in hewers' LatControlSteer: the gain is 1.75 times the highway's at
# 10 m/s and 125 times at 1 m/s, and the wheel turning in ahead of the plan reads as a large error the other way.
#
# Not in it: the EPS's filters, its damping and its rate limit. The map is the settled one. After a step in the command
# the unit takes 0.1 to 0.5 s to get there, longest for large steps where its rate limit holds, and its lead filter
# overshoots on the way: the first peak of a small step is 2 to 4 times its settled size (0.6 Nm of command at 72 km/h:
# 2.9 Nm at the pinion before 1.1).
#
# LateralTorqueBaseline (param) puts these cars back on the controller of their car params' tune, same build, for A/B drives.

DRIVER_TORQUE_TAU = 0.3  # s. The torsion bar is on the bus at 10 Hz: unfiltered, each new value would step the command
DRIVER_STEER_HOLD = 1.0  # s the driver counts as steering after steeringPressed drops (it drops below 1 Nm mid-turn)
STEER_LIMITED_FRAMES = 5  # carOutput answers one of this many last requests: the Volt sends every other frame and card
                          # runs a frame behind, 3 frames at most on six drives
STEER_LIMITED_TOLERANCE = 1e-2  # of full scale, as controlsd's own
# The proportional gain is LatControlTorque's x KP_SCALE. At LatControlTorque's gain the feedback is a spring of 0.4 to
# 0.6 Nm at the pinion per degree of wheel from 2 to 10 m/s, and on the first drive (2026-12-31) the wheel swung at 2 Hz
# for 10 s from 41 km/h down: the loop gain was 1 at -180 degrees, 54 of them from the car controller's rate limit.
# Not tuned on the car: on the same recorded swing, open loop, the request goes from 0.96 to 0.47 Nm rms
KP_SCALE_SPEEDS, KP_SCALE = [12., 20.], [0.4, 1.0]  # m/s
KP_SPEEDS = sorted(set(INTERP_SPEEDS) | set(KP_SCALE_SPEEDS))
KP_EPS = [float(np.interp(x, INTERP_SPEEDS, KP_INTERP) * np.interp(x, KP_SCALE_SPEEDS, KP_SCALE)) for x in KP_SPEEDS]
# Nm at the pinion per m/s^2 the PID asks for. It was the load model's gain up to version 33 (3.917). That gain is lower
# now, and this stays so that the feedback is the one that was driven
FEEDBACK_NM_PER_ACCEL = 3.917
# Nm. LatControlTorque's friction term answers the tracking error as well as the planned jerk: all of it from
# FRICTION_THRESHOLD of error. The plan's half is the load model's now (mechanical_friction and tire_scrub_torque read
# the planned wheel motion). The error's half stays as feedback, at version 33's size
ERROR_FRICTION_NM = 0.679
# s. The planned steering angle is smoothed before mechanical_friction and tire_scrub_torque read its motion. The plan
# reverses by fractions of a degree all the time, and as it comes each reversal would swing the friction's whole size:
# the feedforward then moves at 29 Nm/s rms on five drives, open loop, against 8 with this (version 33: 8)
PLAN_ANGLE_TAU = 0.2
PLAN_RATE_TAU = 0.1    # s, on the smoothed angle's rate
TIRE_SCRUB_MIN_SPEED = 2.  # m/s: below it the wheel rate is taken over this speed
VERSION = 34  # torqueState.version, to tell this controller's drives from LatControlTorque's. 32: first drive. 33: its fixes


@dataclass(frozen=True)
class LoadModel:
  """What the steering takes at the pinion [Nm, left positive], in parts named for what causes them (the functions
  below). Steering angles are the steering wheel's from straight ahead [deg], lateral acceleration is left positive"""
  side_force_gain: float               # Nm per m/s^2
  angle_gain: float                    # Nm, x the sine of the road wheel angle
  steer_ratio: float                   # steering wheel angle per road wheel angle, as angle_gain was fitted with
  unknown_centering: float             # Nm
  unknown_centering_width: float       # deg
  friction: float                      # Nm
  friction_turnover: float             # deg the wheel moves back before the friction has turned around
  tire_scrub: float                    # Nm per deg of steering wheel per m traveled
  tire_scrub_limit: float              # deg per m: beyond it the scrub is held
  unknown_steering_pull_torque: float  # Nm. What the steering takes to run straight on a road that reads level. This car
                                       # pulls left there; why is not established (alignment and tires set against road
                                       # crown would do it). The device's roll mount error is in it, 0.53 Nm per degree


@dataclass(frozen=True)
class EpsUnit:
  """One car's EPS, beside what volt_eps has from its firmware"""
  pull_compensation_nm: float      # its pull compensation at full weight [Nm at the pinion, left positive]
  steer_max_nm: float              # Nm of LKA command at full scale without a car controller to ask (see car_steer_max_nm)
  lka_counts_per_nm: float = 100.  # the LKA command's CAN counts per Nm (GM)


# Fitted 2027-01-01 on six drives of one Volt with a 4 Nm EPS (2026-12-08 to 14, 42 min engaged and hands off, gold-volt
# drove): what the delivered LKA torque added through the firmware map, with the EPS's own return-to-center and pull
# compensation, against the car's own motion: its lateral acceleration 0.3 s later, the road's roll, the steering angle,
# which way the wheel last moved and its rate over the speed. Plain least squares for the six constants below that are
# not named next. Not fitted: steer_ratio, unknown_centering_width (version 33's scan), friction_turnover,
# tire_scrub_limit, and the road's roll, which counts in full as physics has it (left free it comes to 0.99 of that).
# With each drive left out in turn: side_force_gain 3.04 to 3.10, angle_gain 23.5 to 26.4, unknown_centering 0.86 to
# 0.91, friction 0.75 to 0.80, tire_scrub 0.37 to 0.39, unknown_steering_pull_torque -1.22 to -1.18, and 0.70 Nm rms at
# the pinion is left on the drive left out.
# Checked on five later drives that had no part in the fit (2026-12-31: three of version 33, one of version 32, one of
# hewers' controller), open loop: what the feedforward leaves to the feedback over 2 s and longer is 0.57 Nm rms at the
# pinion, against 0.83 for version 33's feedforward and 0.70 for hewers'. Refitted without angle_centering_torque or
# without unknown_centering_torque it is 0.10 more, without tire_scrub_torque 0.09 more, without mechanical_friction
# 0.03 more (tire scrub takes most of its place). PLAN_ANGLE_TAU is the one number chosen on those five.
# Where it is weakest: above 58 km/h with the wheel moving it asks 0.4 to 0.6 Nm too much along the motion (version 33
# and hewers' as much above 72 km/h). Nothing below 4 m/s was fitted, and little beyond 150 deg of steering.
# One car, one device mount, the roads of one area: unknown_steering_pull_torque above all is this car's as it was then.
# A friction that also grows with the wheel's rate fitted to 0.07 Nm once tire scrub was in, a damping in the rate alone to nothing.
EPS_MODELS = {
  "CHEVROLET_VOLT": LoadModel(side_force_gain=3.078, angle_gain=24.29, steer_ratio=16.8, unknown_centering=0.884, unknown_centering_width=4.0,
                              friction=0.773, friction_turnover=0.5, tire_scrub=0.380, tire_scrub_limit=6.0, unknown_steering_pull_torque=-1.205),
}
# The pull compensation is 0.60 Nm on this car as read from the EPS on 2026-12-29 (stored value -154), and to the left
# going by the drives: left free in the fit, what comes in from 10 to 40 km/h is 0.70 Nm that way.
# The EPS relearns it in hand driving above 40 km/h, so it is this car's as it was then
EPS_UNITS = {
  "CHEVROLET_VOLT": EpsUnit(pull_compensation_nm=0.60, steer_max_nm=3.0),
}


def side_force_centering_torque(m, lateral_accel, roll):
  """The tires' side force, which acts behind the steering axis (caster, and the tire's own trail) and so turns the
  wheels back to straight. It is there for the lateral acceleration and for holding the car on a road that rolls:
  g x sin(roll) of it, as much as that lateral acceleration would take"""
  return m.side_force_gain * (lateral_accel + ACCELERATION_DUE_TO_GRAVITY * math.sin(roll))


def angle_centering_torque(m, angle):
  """What turning the front wheels away from straight takes whatever the speed: the car's weight on its tilted
  steering axes, and the tires' twist in a tight turn. The drives don't tell the two apart"""
  return m.angle_gain * math.sin(math.radians(angle / m.steer_ratio))


def unknown_centering_torque(m, angle):
  """A centering torque within a few degrees of straight, all of it there by unknown_centering_width or so. It is in the
  drives at every speed. It isn't the tires' side force, the road's roll, friction or a dead zone, and nothing in the
  EPS firmware makes it"""
  return m.unknown_centering * math.tanh(angle / m.unknown_centering_width)


def mechanical_centering_torque(m, lateral_accel, roll, angle):
  """all that pushes the steering back to straight from the car's side (the EPS's own return-to-center is not in it)"""
  return side_force_centering_torque(m, lateral_accel, roll) + angle_centering_torque(m, angle) + unknown_centering_torque(m, angle)


def tire_scrub_torque(m, angle_rate, v):
  """The tires resist being twisted as they roll: by the angle the wheel is turned per meter traveled [deg/s, m/s],
  so the same wheel rate takes less the faster the car goes"""
  return m.tire_scrub * float(np.clip(angle_rate / max(v, TIRE_SCRUB_MIN_SPEED), -m.tire_scrub_limit, m.tire_scrub_limit))


class MechanicalFriction:
  """Friction in the rack, the column and the joints: against the wheel's motion and the same size at any rate. It
  keeps the way the wheel last moved, so it is there while the wheel is held in a turn as well, and after a reversal
  it turns around over friction_turnover of wheel (Dahl's friction model)"""

  def __init__(self, m):
    self.m = m
    self.reset()

  def reset(self):
    self.angle = None
    self.direction = 0.  # -1 to 1: which way the wheel last moved, and how far past the turnover

  def update(self, angle):
    if self.angle is not None and angle != self.angle:
      step = angle - self.angle
      self.direction += step / self.m.friction_turnover * (1. - self.direction * math.copysign(1., step))
      self.direction = min(max(self.direction, -1.), 1.)
    self.angle = angle
    return self.m.friction * self.direction


class PlannedWheelMotion:
  """the planned steering angle smoothed (PLAN_ANGLE_TAU), and its rate [deg, deg/s]"""

  def __init__(self, dt):
    self.dt = dt
    self.reset()

  def reset(self):
    self.angle = FirstOrderFilter(0., PLAN_ANGLE_TAU, self.dt, initialized=False)
    self.rate = FirstOrderFilter(0., PLAN_RATE_TAU, self.dt)
    self.last = None

  def update(self, angle):
    smoothed = self.angle.update(angle)
    rate = self.rate.update(0. if self.last is None else (smoothed - self.last) / self.dt)
    self.last = smoothed
    return smoothed, rate


def car_steer_max_nm(unit, CI):
  """Nm of LKA command at full scale: the car controller's STEER_MAX in CAN counts, 3 Nm on a stock Volt and 4 Nm where
  the EPS and opendbc allow it. The EPS's own cap is taken to be the same"""
  steer_max = getattr(getattr(getattr(CI, 'CC', None), 'params', None), 'STEER_MAX', None)
  return steer_max / unit.lka_counts_per_nm if steer_max else unit.steer_max_nm


class LatControlEps(LatControl):
  def __init__(self, CP, CI, dt):
    super().__init__(CP, CI, dt)
    self.model = EPS_MODELS[CP.carFingerprint]
    self.unit = EPS_UNITS[CP.carFingerprint]
    self.steer_max_nm = car_steer_max_nm(self.unit, CI)
    self.eps = Steady(lka_cap_nm=self.steer_max_nm, pull_nm=self.unit.pull_compensation_nm)
    self.pid = PIDController([KP_SPEEDS, KP_EPS], KI, rate=1 / self.dt)
    self.driver_torque = FirstOrderFilter(0.0, DRIVER_TORQUE_TAU, self.dt)
    self.driver_steer_time = DRIVER_STEER_HOLD  # since the driver last pressed the wheel
    self.driver_steer_dir = 0.
    self.requests = deque([0.] * STEER_LIMITED_FRAMES, maxlen=STEER_LIMITED_FRAMES)
    self.inputs_valid = True
    self.lat_accel_request_buffer_len = int(LAT_ACCEL_REQUEST_BUFFER_SECONDS / self.dt)
    self.lat_accel_request_buffer = deque([0.] * self.lat_accel_request_buffer_len, maxlen=self.lat_accel_request_buffer_len)
    self.lookahead_frames = int(JERK_LOOKAHEAD_SECONDS / self.dt)
    self.jerk_filter = FirstOrderFilter(0.0, 1 / (2 * np.pi * LP_FILTER_CUTOFF_HZ), self.dt)
    # These two follow the plan whether or not the controller is active, so they aren't part of reset(). Not active,
    # the plan is the measured curvature (controlsd), and they are then the wheel's own motion at the moment of engaging
    self.planned_motion = PlannedWheelMotion(self.dt)
    self.mechanical_friction = MechanicalFriction(self.model)

  def reset(self):
    super().reset()
    self.pid.reset()

  def steer_limited(self, applied):
    """whether the car changed the command: the torque it last put out (carOutput, of full scale) is none of the last
    requests. controlsd's own test takes this frame's request, which carOutput trails by up to three frames here, and so
    reads a moving command as a limited one (40 % of engaged frames on six drives, against 1 %)"""
    return all(abs(applied - request) > STEER_LIMITED_TOLERANCE for request in self.requests)

  def update(self, active, CS, VM, params, steer_limited_by_safety, desired_curvature, curvature_limited, lat_delay):
    m = self.model
    pid_log = log.ControlsState.LateralTorqueState.new_message()
    pid_log.version = VERSION
    v = CS.vEgo
    kmh = v * 3.6

    # Nothing that isn't a number goes any further: it would stay in the filters, the request buffer and the integrator,
    # and the map's search would turn it into a command
    valid = all(math.isfinite(x) for x in (v, CS.steeringAngleDeg, CS.steeringTorque, params.roll, params.angleOffsetDeg,
                                           desired_curvature, lat_delay))
    if valid:
      # as LatControlTorque, in openpilot's curvature convention (right positive)
      measured_curvature = -VM.calc_curvature(math.radians(CS.steeringAngleDeg - params.angleOffsetDeg), v, params.roll)
      # the steering angle that goes with the plan, from straight ahead, left positive
      planned_angle = math.degrees(VM.get_steer_from_curvature(-desired_curvature, v, params.roll))
      valid = math.isfinite(measured_curvature) and math.isfinite(planned_angle)
    if not valid:
      if self.inputs_valid:
        cloudlog.error("LatControlEps: an input is not a number, no steering torque until all are")
      self.inputs_valid = False
      self.reset()
      self.planned_motion.reset()
      self.mechanical_friction.reset()
      self.requests.append(0.)
      pid_log.active = False
      return 0.0, 0.0, pid_log
    self.inputs_valid = True

    measurement = measured_curvature * v ** 2
    future_desired_lateral_accel = desired_curvature * v ** 2
    self.lat_accel_request_buffer.append(future_desired_lateral_accel)

    delay_frames = int(np.clip(lat_delay / self.dt + 1, 1, self.lat_accel_request_buffer_len))
    expected_lateral_accel = self.lat_accel_request_buffer[-delay_frames]
    setpoint = expected_lateral_accel
    error = setpoint - measurement

    # for the log, as LatControlTorque's
    lookahead_idx = int(np.clip(-delay_frames + self.lookahead_frames, -self.lat_accel_request_buffer_len + 1, -2))
    raw_lateral_jerk = (self.lat_accel_request_buffer[lookahead_idx + 1] - self.lat_accel_request_buffer[lookahead_idx - 1]) / (2 * self.dt)
    desired_lateral_jerk = self.jerk_filter.update(raw_lateral_jerk)

    # the driver: which way they steer, for DRIVER_STEER_HOLD after a press
    driver_torque = self.driver_torque.update(CS.steeringTorque)
    if CS.steeringPressed:
      self.driver_steer_time, self.driver_steer_dir = 0., math.copysign(1., CS.steeringTorque)
    else:
      self.driver_steer_time = min(self.driver_steer_time + self.dt, DRIVER_STEER_HOLD)
    driver_steering = self.driver_steer_time < DRIVER_STEER_HOLD
    # the error is right positive and the driver's torque left positive: with the same sign the feedback is against them
    feedback_error = error
    if driver_steering and error * self.driver_steer_dir > 0.:
      feedback_error *= KP_EPS[-1] / float(np.interp(v, KP_SPEEDS, KP_EPS))

    # the load model: what the steering takes for the plan [Nm at the pinion, left positive]
    smoothed_angle, planned_angle_rate = self.planned_motion.update(planned_angle)
    load = (mechanical_centering_torque(m, -future_desired_lateral_accel, params.roll, planned_angle)
            + self.mechanical_friction.update(smoothed_angle)
            + tire_scrub_torque(m, planned_angle_rate, v)
            + m.unknown_steering_pull_torque)
    # what the EPS gives on its own at the planned angle, which is its sensor's: the offset goes back on
    eps_return_to_center = self.eps.return_to_center(kmh, planned_angle + params.angleOffsetDeg, driver_torque)
    eps_pull_compensation = self.eps.pull_compensation(kmh)
    feedforward = load - eps_return_to_center - eps_pull_compensation

    # into the PID's units (m/s^2, right positive), so that its limits and anti-windup count all of it
    ff = -feedforward / FEEDBACK_NM_PER_ACCEL
    error_friction = ERROR_FRICTION_NM / FEEDBACK_NM_PER_ACCEL
    ff += float(np.interp(feedback_error, [-FRICTION_THRESHOLD, FRICTION_THRESHOLD], [-error_friction, error_friction]))

    # what the capped command can add here, as the lateral accel the PID may ask for, with the torsion bar as it reads:
    # against the command it can add less than the map says for a free wheel
    lowest, highest = self.eps.limits(kmh, driver_torque, CS.steeringAngleDeg)
    self.pid.set_limits(-lowest / FEEDBACK_NM_PER_ACCEL, -highest / FEEDBACK_NM_PER_ACCEL)

    if not active:
      output_torque = 0.0
      pid_log.active = False
    else:
      pid_log.error = float(error)
      freeze_integrator = steer_limited_by_safety or driver_steering or v < 5
      output_lataccel = self.pid.update(feedback_error, speed=v, feedforward=ff, freeze_integrator=freeze_integrator)
      addition = -FEEDBACK_NM_PER_ACCEL * output_lataccel
      lka_torque, reached = self.eps.command_for_torque(addition, kmh, driver_torque, CS.steeringAngleDeg)
      output_torque = -lka_torque / self.steer_max_nm

      pid_log.active = True
      pid_log.p = float(self.pid.p)
      pid_log.i = float(self.pid.i)
      pid_log.d = float(self.pid.d)
      pid_log.f = float(self.pid.f)
      pid_log.output = float(-output_torque)
      pid_log.actualLateralAccel = float(measurement)
      pid_log.desiredLateralAccel = float(setpoint)
      pid_log.desiredLateralJerk = float(desired_lateral_jerk)
      # at the end of what the command can add, whichever command gives it: with the torsion bar's torque that way it
      # can be less than the cap
      at_limit = not reached or not lowest + 1e-6 < addition < highest - 1e-6
      pid_log.saturated = bool(self._check_saturation(at_limit, CS, steer_limited_by_safety, curvature_limited))

    # left is positive in the output
    self.requests.append(-output_torque)
    return -output_torque, 0.0, pid_log
