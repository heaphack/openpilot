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
                                                               JERK_GAIN, LAT_ACCEL_REQUEST_BUFFER_SECONDS
from openpilot.selfdrive.controls.lib.volt_eps import Steady

# LatControlTorque for a car whose power steering (EPS) is known from its firmware.
#
# LatControlTorque asks for a lateral acceleration and takes the torque to be proportional to it. On the Volt the EPS sits
# in between: it adds the LKA command to the torsion bar's torque and sends the sum through its assist curve, so what the
# command adds at the pinion grows faster than the command, less so the faster the car goes, and more with a hand on the
# wheel. Upstream covers that with one fitted curve for all speeds (opendbc's NON_LINEAR_TORQUE_PARAMS).
#
# Here the lateral acceleration the PID asks for becomes a torque at the pinion (LoadModel, four numbers fitted on drives
# and one read from the EPS), and its own map, inverted, gives the LKA command that adds that torque (volt_eps.Steady,
# from the firmware):
#
#   load     = k * lateral accel                              Nm at the pinion that the tires and the column take
#   addition = load - the EPS's own return-to-centre          what the LKA command has to add
#   command  = Steady.command(addition, speed, driver torque)
#
# The addition is the command's own share. The assist the EPS gives the driver's torque is left alone: it is there with
# the command at zero too.
#
# From LatControlTorque, as they are: the delay-aligned PID on lateral acceleration with its integral gain, its
# proportional gain from 20 m/s up, and the shape of the friction and jerk terms. Different: the proportional gain below
# 20 m/s (KP_SCALE), the size of the friction, the share of the road's roll, an offset, a centring term, the EPS's
# return-to-centre and pull compensation, limits that follow the map, how the driver is handled and how a limited command
# is told. The loop gain is not LatControlTorque's at any speed: the same error moves the command by k / the map's slope,
# which is 0.7 to 0.9 times what the Volt's LatControlTorque tune does with it on a straight and 0.5 to 0.9 times in a
# 1.5 m/s^2 curve, least at low speed, and KP_SCALE comes on top of that.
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
PULL_SPEEDS = [10., 40.]  # km/h. The EPS's pull compensation comes in between these (its firmware's table)
VERSION = 33  # torqueState.version, to tell this controller's drives from LatControlTorque's. 32 was the first drive's


@dataclass(frozen=True)
class LoadModel:
  """What the steering takes at the pinion, left positive, beyond what the EPS gives with the LKA command at zero:

    load = k * (lateral accel + roll_share * g * roll) + offset + pull * (0 to 1 over PULL_SPEEDS)
           + friction * (the way it moves) + centre * tanh((steering angle - angle offset) / centre_width)      [Nm]
  """
  k: float             # Nm per m/s^2
  friction: float      # Nm
  offset: float        # Nm. Has the device's roll mount bias and road crown in it
  pull: float          # Nm. What the EPS's pull compensation takes off the load once it is fully in, at PULL_SPEEDS[1]
  centre: float        # Nm
  centre_width: float  # deg
  roll_share: float    # of the lateral accel's gain
  steer_max_nm: float  # Nm of LKA command at full scale without a car controller to ask (see car_steer_max_nm)
  lka_counts_per_nm: float = 100.  # the LKA command's CAN counts per Nm (GM)


# Fitted 2026-12-31 on six drives of one Volt with a 4 Nm EPS (2026-12-08 to 14, 42 min engaged and hands off, gold-volt
# drove): the delivered LKA torque through the firmware map, against the car's own motion 0.3 s later, each sample weighted
# by 1 / the map's slope so that the error reads in Nm of command. k, friction, offset and centre are fitted; centre_width
# and roll_share are the best of a scan. The planned lateral acceleration stands in for the measured one where the fit
# correlates it with the torque (an instrumental variable): plain least squares splits the curves' torque between k and
# the centre term, gives k 3.19, and comes out 0.1 to 0.2 Nm of command short in curves. This doesn't (within 0.06 Nm).
# Other ways of weighting the samples give 3.9 to 4.3, and then too much in curves.
# With each drive left out in turn k is 3.82 to 4.11 and the command is predicted to 0.30 Nm rms (gold-volt's model on the
# same samples 0.29, hewers' 0.28 without its learner, 0.25 with it); without the centre term 0.32. Tables over speed for
# k and friction (up to 16 numbers) gave 0.29, so there are none. Below 10 m/s it is about 0.1 Nm short, and nothing below
# 4 m/s was fitted. One car, one device mount, one week: the offset above all is this car's as it was then.
# The fit had one offset, -1.755. pull is the part of it that is the EPS's pull compensation: 0.60 Nm to the left on this
# car as read from the EPS on 2026-12-29, which its firmware brings in from 10 to 40 km/h. The size is not settled. With
# all of it in the offset the delivered torque on the six drives' straights is 0.48 Nm at the pinion from the model at 4
# to 6 m/s and 0.36 at 6 to 8, against 0.44 and 0.30 from this alone. But the feedforward's command there, against the
# one gold-volt sent, goes from 0.10 and 0.06 Nm too far right to 0.11 and 0.07 too far left; half of it would centre
# that. The EPS relearns the value in hand driving above 40 km/h, so it is this car's as it was then too.
EPS_MODELS = {
  "CHEVROLET_VOLT": LoadModel(k=3.917, friction=0.679, offset=-1.155, pull=-0.60, centre=0.392, centre_width=4.0, roll_share=0.85, steer_max_nm=3.0),
}


def car_steer_max_nm(model, CI):
  """Nm of LKA command at full scale: the car controller's STEER_MAX in CAN counts, 3 Nm on a stock Volt and 4 Nm where
  the EPS and opendbc allow it. The EPS's own cap is taken to be the same"""
  steer_max = getattr(getattr(getattr(CI, 'CC', None), 'params', None), 'STEER_MAX', None)
  return steer_max / model.lka_counts_per_nm if steer_max else model.steer_max_nm


class LatControlEps(LatControl):
  def __init__(self, CP, CI, dt):
    super().__init__(CP, CI, dt)
    self.model = EPS_MODELS[CP.carFingerprint]
    self.steer_max_nm = car_steer_max_nm(self.model, CI)
    self.eps = Steady(lka_cap_nm=self.steer_max_nm)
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
      # the two terms that go with the steering angle take the planned one: fed the measured angle they would be feedback
      # that cancels the steering's own centring
      angle_desired = math.degrees(VM.get_steer_from_curvature(-desired_curvature, v, params.roll)) + params.angleOffsetDeg
      valid = math.isfinite(measured_curvature) and math.isfinite(angle_desired)
    if not valid:
      if self.inputs_valid:
        cloudlog.error("LatControlEps: an input is not a number, no steering torque until all are")
      self.inputs_valid = False
      self.reset()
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

    # the load model. Its lateral accel and friction terms are LatControlTorque's, in its units (m/s^2, right positive);
    # the terms in Nm (left positive) go in over k, so the PID's limits and anti-windup count all of it
    k = m.k
    centre = m.centre * math.tanh((angle_desired - params.angleOffsetDeg) / m.centre_width)
    eps_return = self.eps.return_to_centre(kmh, angle_desired, driver_torque)
    ff = future_desired_lateral_accel - m.roll_share * params.roll * ACCELERATION_DUE_TO_GRAVITY
    offset = m.offset + m.pull * float(np.interp(kmh, PULL_SPEEDS, [0., 1.]))
    ff -= (offset + centre - eps_return) / k
    friction = m.friction / k
    ff += float(np.interp(feedback_error + JERK_GAIN * desired_lateral_jerk, [-FRICTION_THRESHOLD, FRICTION_THRESHOLD], [-friction, friction]))

    # what the capped command can add here, as the lateral accel the PID may ask for, with the torsion bar as it reads:
    # against the command it can add less than the map says for a free wheel
    lowest, highest = self.eps.limits(kmh, driver_torque, CS.steeringAngleDeg)
    self.pid.set_limits(-lowest / k, -highest / k)

    if not active:
      output_torque = 0.0
      pid_log.active = False
    else:
      pid_log.error = float(error)
      freeze_integrator = steer_limited_by_safety or driver_steering or v < 5
      output_lataccel = self.pid.update(feedback_error, speed=v, feedforward=ff, freeze_integrator=freeze_integrator)
      addition = -k * output_lataccel
      lka_torque, reached = self.eps.command(addition, kmh, driver_torque, CS.steeringAngleDeg)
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
