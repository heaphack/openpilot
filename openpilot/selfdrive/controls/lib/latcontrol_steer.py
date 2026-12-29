import bisect
import math
import numpy as np
from collections import deque
from dataclasses import dataclass, replace

from openpilot.cereal import log
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.pid import PIDController
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.latcontrol_torque import INTERP_SPEEDS, KP_INTERP

# This controller commands the torque the steering column needs, from a model of the column identified from drives:
#
#   LKA torque = k_la * a_s * tanh(lateral accel / a_s)              tire aligning torque, saturating with grip
#              + k_roll * g * roll + c                               road roll, offset
#              + Kc * tanh((angle - thc) / wc)                       rack centering (geometry + EPS active return)
#              + b * steering rate + Fc * tanh(steering rate / w)    damping and friction
#
# The feedforward applies that model to the planned path, so the wheel gets the torque to turn in, overcome friction
# and hold against the centering torque without waiting for an error. Feedback is LatControlTorque's: a delay-aligned
# PID on lateral acceleration, converted to torque at FEEDBACK_NM_PER_ACCEL. The measured curvature comes from the
# steering angle through the vehicle model, corrected by the yaw rate for what the vehicle model gets wrong (its gain
# changes with speed and tires), compared after the angle -> yaw lag so corner entries don't look like under-steer.
#
# The centering and friction terms are steepest where the planned angle or rate crosses zero, and on a quick lane
# shift at highway speed they swing faster than the EPS slews. They get a share of the EPS slew, leaving the rest to
# the lateral accel term and the feedback. Slow changes, like holding against stiction in a curve, are not limited.
#
# While the driver steers, the feedback pushes against them no stiffer than its highway gain. The angle-based
# measurement follows the wheel at once, so a driver turning in ahead of the plan reads as over-steer, and at low speed
# the gain is steep (~20 per m/s^2 at 9 mph against 0.8 on the highway): in a tight right turn (route 0000004a) it swung
# the request between full left and full right every ~0.5 s, and the car controller's driver torque limit cut each half
# that opposed the driver, so the assist dropped in and out. At highway speed nothing changes, so a hand resting on the
# wheel (steeringPressed is only 1 Nm) still gets corrected as before. Feedback that agrees with the driver is untouched.
#
# With LateralDriverModel set, the driver's torque is part of the plant instead. It adds to ours 1:1 at the column (the
# column model, fit to our torque alone, predicts the driver's torque in manual driving). Past the column friction it
# moves the wheel until the column's stiffness takes it up, so the expected lateral accel moves by that much, lagged
# like the wheel, and the feedback only corrects what the driver's torque doesn't explain, at any speed. A resting
# hand, inside the friction, is corrected as before; a firmer one moves the car and openpilot doesn't push back (the
# plan still steers back to the lane). On routes 0c-4b the driver's torque this way explained 53-64% of the error the
# feedback saw while they steered.
#
# With SLOPE_GAIN above 0, the feedback goes through the column model's local slope, the way LatControlTorque sends its
# whole output through the car's torque_from_lateral_accel: what one m/s^2 of correction costs in torque depends on where
# the column is on its curve. Straight ahead the centering torque is steep, and steeper the slower the car goes (one m/s^2
# takes more steering angle); the P schedule is tuned there. In a curve, past ~10 deg of wheel, the centering tanh is flat
# and only the tires' aligning slope is left, so the same correction needs a fraction of the torque, and the same P is that
# much stronger. Relative to straight ahead at the same speed, so on a straight nothing changes, and to the power
# SLOPE_GAIN: the drives (curve_gain.py, routes 07-8c) show the car answering torque 1.8-2.2x more at 8-20 deg than
# straight, where the model's slope ratio is 2.5-3.4x, about its 0.7th power.

# Feedback gains, from the 2026-10-24 road trip. Measured on the drives (column torque -> the angle-based lateral accel the
# feedback sees, feedforward torque as the instrument), the loop with upstream's lateral accel P schedule has a gain of only
# 0.25-0.35 at 0.1 Hz on the highway (0.7-1.0 in town), and phase reaches -180 deg only at 3-4 Hz. A sweep on one drive (P x0.8
# to x1.4, base every round, 49 min) left the 10-30 s lane ping-pong unchanged at every P; x1.25 tracked best (lat accel error
# 0.087 vs 0.096) with the least busy torque (0.3-1.5 Hz 0.125 vs 0.136 Nm), and x1.4 got busier
KP_SCALE = 1.25  # x LatControlTorque's KP_INTERP, at every speed
# The integrator is for slow biases (crown, wind, alignment), which the drives show are small (0.014 Nm rms below 0.01 Hz at
# highway speed). Its own loop crosses over at KI x 0.91 m/s^2/Nm / 2 pi: ~46 s at 0.15, inside the slow edge of the 10-30 s
# ping-pong band, which argues for ~0.08 (~85 s). The road trip doesn't back that: over its 250 clean highway minutes (route
# fixed effects, road adjusted) 0.08 tracked 5.5 +- 3.6% worse with no lane swing gain, and on route 8a, against the same road
# driven that morning, 0.08 with P x1.25 had more error and swing than the shipped half. 0.3 made the ping-pong worse (route 76).
# Kept at 0.15 until a base-every-round A/B shows otherwise
KI = 0.15
FEEDBACK_NM_PER_ACCEL = 1.0  # the aligning stiffness the feedback gains were tuned with (k_la before the tire saturation)
YAW_LAG = 0.12          # s, steering angle -> deviceMotion yaw (tire relaxation, yaw dynamics, sensor)
YAW_CORRECTION_TAU = 1.0
YAW_MIN_SPEED = 5.0
YAW_CORRECTION_MAX = 0.5  # m/s^2, ~5x what the drives needed: bounds a biased or failing gyro
RATE_FILTER_TAU = 0.2
FRICTION_RATE_WIDTH = 3.0  # deg/s
TANH_SLEW_SHARE = 0.5  # of the EPS slew, for the centering and friction terms
DRIVER_STEER_HOLD = 1.0  # s the driver counts as steering after steeringPressed drops (it drops below 1 Nm mid-turn)
STEER_LIMITED_LAG = 0.03  # s carOutput can trail carControl: the Volt sends every other frame, card runs a frame behind
DRIVER_TORQUE_FRICTION = 0.2  # Nm of the driver's torque the column friction takes before the wheel moves
DRIVER_RESPONSE_TAU = 0.2  # s, driver torque -> wheel and lateral accel
SLOPE_GAIN = 0.7  # power of the column slope ratio the feedback follows (0: off; 0.7 matches the drives; LateralTune slope_gain)
SLOPE_SCALE_MIN = 0.1  # the least the feedback is scaled to in a curve
# The EPS boosts the column torque through its assist curve, whose slope (rack per column Nm) steepens with torque: at 4 Nm it
# is 1.3-1.5x what it is at 3 Nm at speed (tools/volt_lateral/boost/README.md 2.4). The feedback was tuned on a 3 Nm
# car, so past FEEDBACK_TUNED_NM (a car whose EPS allows more) it is divided by the curve's extra slope at the torque it
# commands, which holds its loop gain to the highest it was tuned at. At or below FEEDBACK_TUNED_NM nothing changes
FEEDBACK_TUNED_NM = 3.0  # Nm
ASSIST_RELEASE_TAU = 0.2  # s: the torque the slope is read at follows a rise at once and a fall over this

# Stiction assist, on at STICK_PUSH (LateralTune stick_push=0 turns it off for an A/B drive): see
# tools/volt_lateral/friction/README.md. The column's friction holds the wheel until the torque has moved well past its load:
# reversing it takes 0.4-0.6 Nm of torque change and continuing 0.1 Nm. The feedback climbs through that band at the pace of
# its own error, so small corrections wait. Once the wheel has been still for STICK_WAIT while the feedback asks for more than
# STICK_ERROR, the assist pushes stick_push in the error's direction at the EPS slew: held until the wheel moves two steps
# (then let go over STICK_RELEASE), or with stick_hz > 0 as pulses at that rate, each held for a share of its period that
# grows with the error (PWM). On by default from 2026-11-28. On the road (routes 12c-142, 525 km, against 110-129 on the same
# roads): where it fires, the wheel freed the right way within 1 s 77% of the time against 61%, 0.43 s sooner, and highway
# tracking error fell 26%, almost all of it below 0.5 Hz. It costs a command 14% busier above 2 Hz and twice the pushes that
# turn around within 1.5 s (23% against 12% of triggers); no measurable change in wheel motion above 2 Hz, no steering faults
STICK_PUSH = 0.2  # Nm (0: off)
STICK_HZ = 0.0  # pulses per second (0: one push, held until the wheel moves)
STICK_WAIT = 0.25  # s still before a push
STICK_ERROR = 0.05  # m/s^2 of lateral accel error (as the feedback sees it) a push needs
STICK_MOVED = 2 * 0.0625  # deg the wheel moves before it counts as moving: two steps of the Volt's angle sensor
STICK_RELEASE = 0.3  # s, the push lets go over this once the wheel moves or the error turns around
STICK_PWM_ERROR_FULL = 0.2  # m/s^2 of error at which a pulse fills its period
STICK_MIN_SPEED = 5.0  # m/s
STICK_VERSION_BIT = 8  # set in torqueState.version while the stiction assist is on
# Chatter lockout (LateralTune stick_lockout=0 turns it off for an A/B drive). On the road 24% of pushes were followed within
# 1.5 s by one the other way, almost all of them on errors barely past STICK_ERROR (91% under 0.08 m/s^2): the wheel frees, the
# car moves, the error crosses zero and the assist pushes back. For stick_lockout s after a push starts, a push the other way
# needs more than STICK_LOCKOUT_ERROR; a reversal the plan really asks for still gets one, and the feedback carries the rest.
# Replayed over the trip, 1.5 s leaves 3% turnarounds instead of 24%. In simulation it takes 9% off the wheel's motion above
# 2 Hz with the plan tracked as before, and lets the car wander up to 15% more under a fast stand-in lane-centering loop. On
# by default from 2026-12-01, ahead of an A/B on the road
STICK_LOCKOUT = 1.5  # s (0: off)
STICK_LOCKOUT_ERROR = 0.10  # m/s^2
STICK_LOCKOUT_VERSION_BIT = 16  # set in torqueState.version while the lockout and the push are both on

# Live tuning on a tuning drive (the LateralTune param, set with tools/lateral_tune.py): these knobs, held to these
# ranges, blend in over TUNE_RAMP from the values in use, so a change never steps the torque. k_la sets k_roll with it
# (road roll loads the tires like lateral accel). The EPS limits, the torque ceiling and the panda's checks stay as they are
TUNE_RAMP = 2.0  # s
TUNE_LIMITS = {
  'kp_scale': (0.5, 2.0),  # x the feedback's proportional gain at every speed
  'ki': (0.0, 0.5),
  'k_la': (0.7, 1.5),
  'c': (-1.0, -0.3),
  'Kc': (0.3, 0.9),
  'thc': (-1.5, 0.5),
  'Fc': (0.0, 0.7),
  'friction_rate_width': (1.0, 10.0),
  'tanh_slew_share': (0.2, 1.0),
  'slope_gain': (0.0, 1.0),  # see SLOPE_GAIN
  'stick_push': (0.0, 0.4),  # see STICK_PUSH
  'stick_hz': (0.0, 4.0),  # see STICK_HZ
  'stick_lockout': (0.0, 3.0),  # see STICK_LOCKOUT
  'ff_form': (0.0, 1.0),  # see FF_FORM
  'ff_learn': (0.0, 1.0),  # see FF_LEARN
  'learn_memory': (30.0, 1800.0),  # see LEARN_MEMORY
  'ff_fric_rack': (0.0, 1.0),  # see FF_FRIC_RACK
  'ff_fric_right': (0.5, 1.0),  # see FF_FRIC_RIGHT
  'ff_refit': (0.0, 1.0),  # see FF_REFIT
  'ff_hand': (0.0, 1.0),  # see FF_HAND
}
TUNED_VERSION_BIT = 4  # set in torqueState.version while LateralTune differs from the shipped values


@dataclass(frozen=True)
class ColumnModel:
  k_la: float     # Nm per m/s^2
  a_s: float      # m/s^2, scale of the aligning torque saturation
  k_roll: float   # Nm per m/s^2 of g * roll
  c: float        # Nm
  Kc: float       # Nm
  wc: float       # deg
  thc: float      # deg
  b: float        # Nm per deg/s
  Fc: float       # Nm
  steer_max_nm: float  # Nm at full scale; LatControlSteer takes the car's instead when its car controller says (car_steer_max_nm)
  eps_slew_bp: tuple[float, ...]  # m/s
  eps_slew_v: tuple[float, ...]   # Nm/s the EPS lets its LKA input change by
  lka_counts_per_nm: float = 100.  # the LKA command's CAN counts per Nm (GM: STEER_MAX 300 = 3 Nm)


def car_steer_max_nm(model, CI):
  """the torque the car's LKA command reaches at full scale [Nm]: its car controller's STEER_MAX, in CAN counts, over the
  model's counts per Nm. 3 Nm on a stock Volt, 4 Nm on one whose EPS and opendbc allow it (STEER_MAX 400); the model's
  own without a car controller (the sims)"""
  steer_max = getattr(getattr(getattr(CI, 'CC', None), 'params', None), 'STEER_MAX', None)
  return steer_max / model.lka_counts_per_nm if steer_max else model.steer_max_nm


# identified from Volt drives: the torque the engaged, hands-off controller applied, against the feedforward's own inputs
# (planned lateral accel, planned steering angle and rate), on routes 0c-66 (2026-10), checked route by route. Road roll
# loads the tires like lateral accel, so k_roll = k_la; damping didn't show beyond the friction term, so b = 0. c also
# absorbs the roll bias of how the device is mounted, and thc moves with the alignment. The aligning torque falls below
# linear from ~1.5 m/s^2 (0.3 Nm short at 2-2.5, 1 Nm at 3-4), the same with the driver's torque doing the steering in
# manual driving, so it is the tires, not the controller; a_s fits both. The EPS slew is from its firmware, at its
# 125 Hz tick
# 2026-12-10: k_la 1.10 -> 1.20 (the command fit on held-out drives, 11-21..12-09) and Fc 0.364 -> 0.50 (half the
# column's sliding friction is 0.4-0.7 Nm). In the closed-loop friction sim, on three plants, together: 0.1-1 Hz tracking
# error -7..-12%, error in curves (plan >= 1 m/s^2) -25..-38%, command rate and wheel motion above 2 Hz +11-13%. k_roll
# stays 1.10 as simulated
STEER_MODELS = {
  "CHEVROLET_VOLT": ColumnModel(k_la=1.20, a_s=3.0, k_roll=1.10, c=-0.644, Kc=0.605, wc=5.0, thc=-0.5, b=0.0, Fc=0.50,
                                 steer_max_nm=3.0, eps_slew_bp=(16.68, 50.03), eps_slew_v=(10.0, 3.0)),
}


def shipped_tune(model):
  """the TUNE_LIMITS knobs as shipped, for a car's column model"""
  return {'kp_scale': 1.0, 'ki': KI, 'k_la': model.k_la, 'c': model.c, 'Kc': model.Kc, 'thc': model.thc, 'Fc': model.Fc,
          'friction_rate_width': FRICTION_RATE_WIDTH, 'tanh_slew_share': TANH_SLEW_SHARE, 'slope_gain': SLOPE_GAIN,
          'stick_push': STICK_PUSH, 'stick_hz': STICK_HZ, 'stick_lockout': STICK_LOCKOUT, 'ff_form': FF_FORM, 'ff_learn': FF_LEARN,
          'learn_memory': LEARN_MEMORY, 'ff_fric_rack': FF_FRIC_RACK, 'ff_fric_right': FF_FRIC_RIGHT,
          'ff_refit': FF_REFIT, 'ff_hand': FF_HAND}


# The archive feedforward (tools/volt_lateral/boost: forms.py, hier.py; README.md section 6), from 2021-2026 drives of the
# same Volt on three comma devices. The EPS adds the LKA torque to the driver's at the torsion bar and boosts the sum with
# its assist curve, so the load is balanced on the rack side and the curve inverted (rack torque = T + F(T, v) / 1024, the
# firmware's live map, nothing fitted on the EPS side):
#
#   rack load = k_a a_s tanh(a / a_s) + k_r g roll + c + c_lo exp(-(v / v_lo)^2) + Kc tanh((angle - thc) / wc)
#               + K2 tanh(angle / w2)
#   T_ff      = F^-1(rack load, v) + Fz z + Fc tanh(rate / w)
#
# with the plan's lateral accel, steering angle and rate, and z the Dahl state of the plan's steering angle: the direction
# of its last dahl_sigma degrees of motion, held while it is still (a wheel that stopped keeps the friction of the way it
# last moved, so a steady curve holds the torque it turned in with). The fit used the car's own motion for z and rate; run
# on the plan, the closed-loop sim prefers it on every plant, with the lateral accel term k_cl times the fit's (FormModel).
# c includes the comma four's mount bias (paramsd's roll): two comma fours on two Volts read the same (~2.3 deg on highway
# straights, README.md 6.10); a comma three needs its own (README.md 6.3)
# On by default since 2026-12-12 (closed-loop sim, the drives since 10-10, with the learner: highway -18..-25%, town -21..-29%
# plan tracking error vs the FF before it; README.md 6.6). LateralTune ff_form 0 brings back the FF before it.
FF_FORM = 1.0  # share of the archive feedforward in the output (LateralTune ff_form; 0: the column model's alone)

# What changes from drive to drive (tires, pressures, load, a device's mount: hier.py over the archive), the archive
# feedforward learns as it goes: dc (rack Nm, added to c), dka (k_a x (1 + dka)) and dfr (friction x (1 + dfr)). The same
# measured-input model the fit used: the torque the column carried (EPS + driver) against the yaw rate's lateral accel
# LEARN_LEAD later, the measured angle, its Dahl state and rate; engaged, nobody steering, 10 Hz. A recursive least squares
# that forgets over LEARN_MEMORY of such driving, held to the archive's drive-to-drive spread by its prior (on a long
# straight what it knew of dka fades and the prior takes it back to the fit), from zero at each start (one that kept its
# state across drives did no better on the same car and alignment). Replayed on the archive, each sample scored before the
# learner saw it: torque error -13% (2021-2026, three devices), -6% (the comma four since 10-09); closed loop: README.md 6.6
FF_LEARN = 1.0  # share of the learned terms in the archive feedforward (LateralTune ff_learn; 0: the fit's alone)
LEARN_LEAD = 0.3  # s
LEARN_MEMORY = 120.  # s (LateralTune learn_memory): shorter predicted better on every era (60 s: -15%, 300 s: -12%)
LEARN_PRIOR = (0.15, 0.10, 0.30)  # sd of dc [Nm], dka, dfr
LEARN_NOISE = 0.27  # Nm, a sample's (the fit's held-out rms)
LEARN_CLIP = 0.6  # Nm: a residual beyond counts as this much (bumps, nudges)
LEARN_MIN_SPEED = 4.  # m/s

# Where the archive feedforward's friction acts: 0 adds it to the column torque at its full size whatever the torque (as
# fitted), 1 puts it on the rack side, inside the assist curve's inversion, so it shrinks as the assist gets steeper (the
# same up to ~0.7 Nm, on the highway -17% at 1.7 Nm and -42% at 3 Nm). For right curves, which need ~1.7 Nm against ~1.1
# in left ones here: they turned in 0.04 m/s^2 tighter than left ones (routes 184-197). In the sim it takes 0.012 off
# right entries and 0.008 off left ones with the learner on (0.021 and 0.008 with it off), but it predicts the drives'
# torque no better and the archive slightly prefers 0. On by default from 2026-12-22, ahead of an A/B on the road
# (LateralTune ff_fric_rack=0 turns it off; tools/volt_lateral/boost/README.md 6.11)
FF_FRIC_RACK = 1.0  # share of the friction on the rack side (LateralTune ff_fric_rack)

# The archive feedforward's friction while the wheel is loaded to the right, over its size otherwise. At the same column
# torque (0.8-1.5 Nm) this car's measures 16-26% lower to the right on three of the last two trips' four legs, the same on
# both sides on the fourth, and the same below ~0.7 Nm; so it comes in over the rack load, half in at FRIC_RIGHT_LOAD.
# 1 = the same on both sides. In the sim, with the learner's terms as it learns them with this on, right entries turn in
# 0.019 m/s^2 less and left ones 0.006 more, which closes over half of what FF_FRIC_RACK leaves between them, but the
# overall tracking error goes up 2-4%. On by default from 2026-12-23, ahead of any A/B on the road, and measured on this
# car only (LateralTune ff_fric_right=1 turns it off; tools/volt_lateral/boost/README.md 6.12)
FF_FRIC_RIGHT = 0.7  # x the friction (LateralTune ff_fric_right)
FRIC_RIGHT_LOAD, FRIC_RIGHT_WIDTH = -0.8, 0.4  # Nm (rack), left positive

# ff_refit: the archive feedforward's share from FORM_REFITS instead of FORM_MODELS: the same form on the assist map the
# firmware trace says this car runs (source 0), at the output scale of the firmware's mixer (1/64 Nm a count, not 1/1024),
# fitted to the LKA torque alone while nobody holds the wheel, so what the handwheel holds back is in it, with curves
# weighted up. It learns its own terms beside the other all drive, from the same torque, so either one is warm when LateralTune
# switches. Its friction stays as fitted, its own part to the right included, whatever ff_fric_rack and ff_fric_right say. In the
# sim it tracks the plan 9-24% better than FORM_MODELS, with 16-28% more command above 2 Hz. On by default since 2026-12-28,
# ahead of any drive with it. Fitted on a 3 Nm car; on a 4 Nm one's drives, which it never saw, its torque error is 12% below
# FORM_MODELS', 34% above 3 Nm (LateralTune ff_refit=0 turns it off; tools/volt_lateral/boost/README.md 6.13, 6.15)
FF_REFIT = 1.0  # share (LateralTune ff_refit)

# ff_hand: the EPS's assist acts on LKA + driver torque, and gets steeper with it, so the more the LKA works the more a hand
# resting on the wheel weighs. This takes that extra off the LKA: LKA and hand together then turn the rack by what each does
# alone. It is felt as the LKA pushing back at 5-25% of a light hand at 0.5 Nm of LKA, 30-45% at 1 and 55-70% at 2. The driver
# torque comes at 10 Hz with the handwheel's own reaction in it, so its first HAND_DEADBAND is ignored, either way from
# HAND_OFFSET: what it reads with nobody holding the wheel, engaged (+0.02 with the LKA to the left, +0.07 to the right, the
# middle +0.04 with sd 0.012 over the drives, so it is not learned: that would follow a resting hand). It is this car's: the
# 4 Nm Volt's reads +0.10. Past HAND_MAX more it
# counts as that, and a driver who steers (steeringPressed, and DRIVER_STEER_HOLD after) isn't pushed back at all.
# Off by default, the user's call: a hand on the wheel should not be pushed back. In the sim it is stable with an arm on the
# wheel; 0.5 is the value to try (tools/volt_lateral/boost/README.md 6.14)
FF_HAND = 0.0  # share (LateralTune ff_hand)
HAND_DEADBAND, HAND_MAX = 0.1, 0.5  # Nm
HAND_OFFSET = 0.04  # Nm, left positive


def _huber(z, w):
  """the assist's knee: 0 below z = 0, z^2 / 2w up to w, then z - w/2"""
  return 0. if z <= 0. else (z * z / (2. * w) if z < w else z - w / 2.)


@dataclass(frozen=True)
class AssistCurve:
  """the EPS's assist: F(T, v) [counts, gain Nm each] = (s0 x + (s1 - s0) H(x - k1, w1) + (s2 - s1) H(x - k2, w2)) / 1024, x = 256 |T|,
  H(z, w) = z^2 / 2w below w, z - w/2 above, the output clamped at 16320; each parameter a schedule over speed"""
  knots: tuple[float, ...]  # m/s
  s0: tuple[float, ...]
  k1: tuple[float, ...]
  w1: tuple[float, ...]
  s1: tuple[float, ...]
  k2: tuple[float, ...]
  w2: tuple[float, ...]
  s2: tuple[float, ...]
  gain: float = 1. / 1024.  # rack Nm per count of F

  def at(self, v):
    # np.interp's arithmetic for all seven schedules, without numpy's per-call cost on a scalar (controlsd runs it at 100 Hz)
    xp = self.knots
    params = (self.s0, self.k1, self.w1, self.s1, self.k2, self.w2, self.s2)
    if v <= xp[0]:
      return tuple(float(fp[0]) for fp in params)
    if v >= xp[-1]:
      return tuple(float(fp[-1]) for fp in params)
    j = bisect.bisect_right(xp, v) - 1
    dx = v - xp[j]
    return tuple(float((fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]) * dx + fp[j]) for fp in params)

  @staticmethod
  def _f(T, q):
    s0, k1, w1, s1, k2, w2, s2 = q
    x = abs(T) * 256.
    f = (s0 * x + (s1 - s0) * _huber(x - k1, w1) + (s2 - s1) * _huber(x - k2, w2)) / 1024.
    if f >= 16320.:
      return math.copysign(16320., T), 0.
    return math.copysign(f, T), (s0 + (s1 - s0) * min(max((x - k1) / w1, 0.), 1.) + (s2 - s1) * min(max((x - k2) / w2, 0.), 1.)) / 4.

  def rack(self, T, q):
    """the torque at the rack, as column torque: the column's and the assist's"""
    return T + self._f(T, q)[0] * self.gain

  def invert(self, R, v, q=None):
    """T [Nm] with T + gain F(T, v) = R (monotonic): safeguarded Newton. q: at(v), if already known"""
    q = self.at(v) if q is None else q
    lo, hi = min(R, 0.) - 1e-9, max(R, 0.) + 1e-9
    T = R / (1. + self._f(0., q)[1] * self.gain)
    for _ in range(30):
      f, df = self._f(T, q)
      r = T + f * self.gain - R
      if abs(r) < 1e-6:
        break
      lo, hi = (lo, T) if r > 0. else (T, hi)
      Tn = T - r / (1. + df * self.gain)
      T = Tn if lo < Tn < hi else (lo + hi) / 2.
    return T


# the map today's feedforward is fitted on (map_flash_0_source1, read from the firmware; heaphack/volt_re: keep out of public
# repos). Tracing the selection since (2026-12-28) says the car runs source 0: VOLT_ASSIST_SOURCE0
VOLT_ASSIST = AssistCurve(
  knots=(0.0, 1.6667, 4.4444, 7.2222, 10.0, 12.7778, 15.5556, 19.4444, 25.0, 30.5556, 36.1111, 52.7778),
  s0=(212., 212., 126., 126., 126., 126., 126., 126., 126., 126., 126., 126.),
  k1=(94., 94., 200., 202., 208., 210., 210., 210., 210., 210., 210., 210.),
  w1=(192., 192., 294., 294., 294., 294., 294., 294., 294., 294., 294., 294.),
  s1=(948., 948., 1318., 1318., 1318., 1318., 1318., 1318., 1280., 1254., 1228., 1140.),
  k2=(308., 308., 514., 518., 522., 524., 524., 524., 524., 524., 524., 524.),
  w2=(282., 282., 524., 524., 512., 512., 512., 512., 512., 512., 512., 512.),
  s2=(12084., 12084., 8346., 7628., 7066., 6758., 6554., 6196., 5684., 5120., 4812., 4608.))

# map_flash_0_source0, the map the stored source index and CAN 0x232 select on this car, at the scale the firmware's mixer adds
# LKA at: 64 counts a Nm (same source: keep out of public repos)
VOLT_ASSIST_SOURCE0 = AssistCurve(
  knots=(0.0, 1.1111, 4.4444, 7.2222, 10.0, 12.7778, 15.5556, 19.4444, 25.0, 30.5556, 36.1111, 52.7778),
  s0=(230., 206., 180., 180., 180., 180., 180., 180., 180., 180., 180., 180.),
  k1=(102., 76., 76., 76., 76., 78., 78., 78., 78., 78., 78., 78.),
  w1=(268., 346., 346., 346., 346., 346., 346., 358., 372., 372., 372., 372.),
  s1=(1076., 1050., 922., 820., 768., 742., 730., 718., 692., 692., 692., 692.),
  k2=(384., 436., 436., 436., 436., 436., 436., 448., 460., 460., 460., 460.),
  w2=(358., 410., 462., 614., 718., 846., 974., 1050., 1126., 1178., 1178., 1178.),
  s2=(9472., 6144., 5120., 4352., 3840., 3456., 3148., 2868., 2688., 2560., 2560., 2560.),
  gain=1. / 64.)


@dataclass(frozen=True)
class FormModel:
  assist: AssistCurve
  k_a: float     # Nm (rack) per m/s^2
  a_s: float     # m/s^2
  k_r: float     # Nm (rack) per m/s^2 of g * roll
  c: float       # Nm (rack), this device's mount bias included
  Kc: float      # Nm (rack)
  thc: float     # deg
  wc: float      # deg
  K2: float      # Nm (rack)
  w2: float      # deg
  Fz: float      # Nm (column), the Dahl state's
  dahl_sigma: float  # deg
  Fc: float      # Nm (column)
  w: float       # deg/s
  k_cl: float = 1.0  # the feedforward's lateral accel term over the fit's (README.md 6.5): the fit regresses torque on the
                     # car's own motion, which moves for other reasons too and dilutes k_a (~7%, the plan as instrument),
                     # and the loop wants more again; the learner keeps the fit's
  c_lo: float = 0.0  # Nm (rack): the low-speed offset, c_lo exp(-(v / v_lo)^2) (README.md 6.10)
  v_lo: float = 6.0  # m/s
  hands_off: bool = False  # fitted to the LKA torque with nobody holding the wheel (not to LKA + driver torque); learned so too
  fric_right: float = 1.0  # FORM_REFITS: its own FF_FRIC_RIGHT, fitted with the rest
  rack_scale: float = 1.0  # this fit's rack Nm over FORM_MODELS', for the constants in rack Nm (LEARN_PRIOR's dc, FRIC_RIGHT_*)

  def low_speed(self, v):
    """the rack-side offset the load gains as the car slows: none past ~2 v_lo"""
    return self.c_lo * math.exp(-(v / self.v_lo) ** 2) if self.c_lo else 0.

  def rack_friction(self, rack, fric, v, q):
    """(T, s0): the column torque [Nm] that carries the rack load and fric acting on the rack side (FF_FRIC_RACK), and the
    assist's slope at no torque, which scales fric so that it is its column size there. q: assist.at(v)"""
    s0 = 1. + self.assist._f(0., q)[1] * self.assist.gain
    return self.assist.invert(rack + s0 * fric, v, q), s0

  def right_friction(self, rack, right):
    """what the friction is scaled by at this rack load (FF_FRIC_RIGHT: right once it is well to the right, 1 straight and to
    the left), and that scale's slope over the load"""
    width = FRIC_RIGHT_WIDTH * self.rack_scale
    h = math.tanh((rack - FRIC_RIGHT_LOAD * self.rack_scale) / width)
    return 1. - (1. - right) * (1. - h) / 2., (1. - right) * (1. - h * h) / (2. * width)


# fitted 2026-12-18 (README.md 6.10): one fit for every Volt, two cars weighted equally: this one (comma four since
# 2026-10-10, 1,332 engaged min) and a second Volt with a 4 Nm EPS (198 min, engages from 0), each car's own (dc, dka, dfr)
# centered on it and left to FormLearner (this car's: -0.01 Nm, -3%, -11%). Held out, the common fit alone is +1.0..1.4% on
# each car against the car's own fit; with the learner, +0.4..0.5%. The low-speed term was fitted on this car's manual
# driving and checked on both cars' engaged driving below 8 m/s (-5..-27%). k_cl from the closed-loop sim (README.md 6.5)
FORM_MODELS = {
  "CHEVROLET_VOLT": FormModel(VOLT_ASSIST, k_a=1.243, a_s=3.43, k_r=1.214, c=-0.609, Kc=0.407, thc=-0.670, wc=3.96,
                              K2=0.401, w2=29.9, Fz=0.257, dahl_sigma=0.5, Fc=0.115, w=0.2, k_cl=1.10, c_lo=0.265, v_lo=6.15),
}

# ff_refit's (see FF_REFIT), fitted 2026-12-28 on this car alone: routes 181-1a8, 669 engaged min with under 0.5 Nm of driver
# torque, curves weighted up. Held out by route, the LKA torque's error against FORM_MODELS' is -1% overall, -7% where the
# plan asks for 1-2 m/s^2 and -13% above (6 min), and most of what the default gives short in curves (0.06 Nm) is gone. The
# curve is steep enough here that the load needs no tire saturation. Fitted together with a second Volt (4 Nm, 17 drives), all
# of it can be shared but the torsion bar's resting reading and the friction (theirs +20%), which FormLearner finds within the
# drive; the shared fit's constants predict no better and steer 1-5% worse on this car in the sim, so these stay (README.md
# 6.15). k_cl from the closed-loop sim: at 1.10 hard curves in town get worse, and 1.20 turns in 0.02 m/s^2 tighter than the
# default, which on the car has no such error to take out
FORM_REFITS = {
  "CHEVROLET_VOLT": FormModel(VOLT_ASSIST_SOURCE0, k_a=2.598, a_s=200., k_r=2.330, c=-1.392, Kc=0.3467, thc=-2.258, wc=0.955,
                              K2=4.072, w2=43.75, Fz=0.2604, dahl_sigma=0.5, Fc=0.1645, w=0.2, k_cl=1.15, c_lo=0.8089, v_lo=6.15,
                              hands_off=True, fric_right=0.79, rack_scale=1.919),
}


class FormFeedforward:
  """FormModel on the plan, with the shipped slew on its centering and friction parts"""
  def __init__(self, model, dt):
    self.m, self.dt = model, dt
    self.every = max(round(0.1 / dt), 1)  # the Dahl state steps at 10 Hz, as fitted
    self.reset()

  def reset(self):
    self.z, self.z_angle, self.k = 0., None, 0
    self.center = self.fric = None

  def update(self, active, v, lateral_accel, roll, angle, rate, max_step, learned=(0., 0., 0.), fric_rack=0.,
             fric_right=1.):
    """learned: FormLearner's (dc, dka, dfr), scaled by FF_LEARN. fric_rack, fric_right: see FF_FRIC_RACK, FF_FRIC_RIGHT"""
    m = self.m
    dc, dka, dfr = learned
    if self.k % self.every == 0:
      if self.z_angle is not None:
        dx = angle - self.z_angle
        if dx > 0.:
          self.z = 1. + (self.z - 1.) * math.exp(-dx / m.dahl_sigma)
        elif dx < 0.:
          self.z = -1. + (self.z + 1.) * math.exp(dx / m.dahl_sigma)
      self.z_angle = angle
    self.k += 1
    center = m.Kc * math.tanh((angle - m.thc) / m.wc) + m.K2 * math.tanh(angle / m.w2)
    fric = (1. + dfr) * (m.Fz * self.z + m.Fc * math.tanh(rate / m.w))
    if self.center is None or not active:
      self.center, self.fric = center, fric
    else:
      self.center += min(max(center - self.center, -max_step), max_step)
      self.fric += min(max(fric - self.fric, -max_step), max_step)
    rack = ((1. + dka) * m.k_cl * m.k_a * m.a_s * math.tanh(lateral_accel / m.a_s) + m.k_r * ACCELERATION_DUE_TO_GRAVITY * roll +
            m.c + m.low_speed(v) + dc + self.center)
    q = m.assist.at(v)
    fric = m.right_friction(rack, fric_right)[0] * self.fric
    torque = m.assist.invert(rack, v, q) + fric
    if fric_rack > 0.:
      torque += fric_rack * (m.rack_friction(rack, fric, v, q)[0] - torque)
    return torque


class FormLearner:
  """the drive's own (dc, dka, dfr) for a FormModel (see FF_LEARN)"""
  def __init__(self, model, dt):
    self.m = model
    self.every = max(round(0.1 / dt), 1)  # 10 Hz, as fitted
    self.lead = max(round(LEARN_LEAD / (self.every * dt)), 1)
    self.step, self.memory = self.every * dt, LEARN_MEMORY
    prior = np.asarray(LEARN_PRIOR) * (model.rack_scale, 1., 1.)
    self.prior = np.diag((LEARN_NOISE / prior) ** 2)
    self.bound = 3. * prior
    self.A, self.b, self.e = np.zeros((3, 3)), np.zeros(3), np.zeros(3)
    self.z, self.z_angle, self.k, self.samples = 0., None, 0, 0
    # where the friction acts and its size to the right: the fit's own, until LatControlSteer sets its feedforward's
    self.fric_rack, self.fric_right = 0., 1.
    self.hist = deque(maxlen=self.lead + 1)

  def predict(self, v, roll, angle, z, rate, a, e):
    """the column torque [Nm] the model puts on these measurements, and its slope in (dc, dka, dfr)"""
    m = self.m
    sat = m.k_a * m.a_s * math.tanh(a / m.a_s)
    rack = ((1. + e[1]) * sat + m.k_r * ACCELERATION_DUE_TO_GRAVITY * roll + m.c + m.low_speed(v) + e[0] +
            m.Kc * math.tanh((angle - m.thc) / m.wc) + m.K2 * math.tanh(angle / m.w2))
    q = m.assist.at(v)
    col = m.assist.invert(rack, v, q)
    g = 1. / (1. + m.assist._f(col, q)[1] * m.assist.gain)  # d column / d rack
    fric = m.Fz * z + m.Fc * math.tanh(rate / m.w)
    side, dside = m.right_friction(rack, self.fric_right)
    dfric = (1. + e[2]) * fric * dside  # the friction's own slope over the rack load
    g += dfric
    pred, slope = col + (1. + e[2]) * side * fric, np.array([g, g * sat, side * fric])
    if self.fric_rack > 0.:
      col, s0 = m.rack_friction(rack, (1. + e[2]) * side * fric, v, q)
      g = 1. / (1. + m.assist._f(col, q)[1] * m.assist.gain)
      pred += self.fric_rack * (col - pred)
      slope += self.fric_rack * (g * np.array([1. + s0 * dfric, (1. + s0 * dfric) * sat, s0 * side * fric]) - slope)
    return pred, slope

  def update(self, learn, v, roll, angle, rate, torque, yaw_rate):
    """every frame. learn: engaged, nobody steering. torque: the column's [Nm, left positive] (EPS + driver). yaw_rate:
    [rad/s, left positive] or None"""
    self.k += 1
    if (self.k - 1) % self.every:
      return
    if self.z_angle is not None:
      dx = angle - self.z_angle
      if dx > 0.:
        self.z = 1. + (self.z - 1.) * math.exp(-dx / self.m.dahl_sigma)
      elif dx < 0.:
        self.z = -1. + (self.z + 1.) * math.exp(dx / self.m.dahl_sigma)
    self.z_angle = angle
    ok = learn and v >= LEARN_MIN_SPEED and yaw_rate is not None and all(math.isfinite(x) for x in (v, roll, angle, rate, torque, yaw_rate))
    self.hist.append((v, roll, angle, self.z, rate, torque) if ok else None)
    if not ok or len(self.hist) <= self.lead or self.hist[0] is None:
      return
    self.learn(*self.hist[0], v * yaw_rate)

  def learn(self, v, roll, angle, z, rate, torque, a):
    """one sample: the measurements, the column torque then, and the lateral accel LEARN_LEAD later"""
    pred, J = self.predict(v, roll, angle, z, rate, a, self.e)
    r = min(max(torque - pred, -LEARN_CLIP), LEARN_CLIP)
    forget = 1. - self.step / self.memory
    self.A = forget * self.A + np.outer(J, J)
    self.b = forget * self.b + J * (r + J @ self.e)  # linearized at the current terms
    self.e = np.clip(np.linalg.solve(self.A + self.prior, self.b), -self.bound, self.bound)
    self.samples += 1


class StictionAssist:
  """the torque [Nm, left positive] that pushes a stuck wheel the way the feedback asks (see STICK_PUSH)"""
  def __init__(self, dt):
    self.dt = dt
    self.reset()

  def reset(self):
    self.anchor, self.still, self.dir, self.phase, self.out = None, 0., 0., 0., 0.
    self.last_dir, self.since_push = 0., math.inf

  def locked_out(self, error, lockout):
    """a push against the last one, too soon and on too little error (see STICK_LOCKOUT)"""
    return self.last_dir * error < 0. and self.since_push < lockout and abs(error) <= STICK_LOCKOUT_ERROR

  def update(self, enabled, push, hz, error, angle, slew, lockout=0.):
    """enabled: engaged and nobody steering. error: the feedback's lateral accel error, left positive. slew: the EPS's [Nm/s].
    lockout: STICK_LOCKOUT's window [s]"""
    self.since_push += self.dt
    if self.anchor is None or abs(angle - self.anchor) >= STICK_MOVED - 1e-6:
      self.anchor, self.still, self.dir = angle, 0., 0.
    else:
      self.still += self.dt
    if not enabled or push <= 0.:
      self.dir = 0.
    elif self.dir == 0. and self.still >= STICK_WAIT and abs(error) > STICK_ERROR and not self.locked_out(error, lockout):
      self.dir, self.phase = math.copysign(1., error), 0.
      self.last_dir, self.since_push = self.dir, 0.
    elif self.dir * error < 0.:
      self.dir = 0.  # the error turned around before the wheel moved

    goal, pulsing = self.dir * push, self.dir != 0. and hz > 0.
    if pulsing:
      ramp = push / slew
      period = max(1. / hz, 2 * ramp)
      if self.phase % period >= ramp + min(abs(error) / STICK_PWM_ERROR_FULL, 1.) * (period - 2 * ramp):
        goal = 0.
      self.phase += self.dt
    if goal != 0. or pulsing:
      step = slew * self.dt
    else:
      step = max(abs(self.out), 1e-3) * self.dt / STICK_RELEASE
    self.out += float(np.clip(goal - self.out, -step, step))
    return self.out


class LatControlSteer(LatControl):
  def __init__(self, CP, CI, dt, driver_model=False):
    super().__init__(CP, CI, dt)
    # the output's full scale is the car's: everything here is in Nm, so a 4 Nm car gets the same torque out of 3/4 the output
    m = STEER_MODELS[CP.carFingerprint]
    self.base_model = replace(m, steer_max_nm=car_steer_max_nm(m, CI))
    self.model = self.base_model
    self.driver_model = driver_model
    self.driver_torque = FirstOrderFilter(0.0, DRIVER_RESPONSE_TAU, dt)
    self.pid = PIDController([INTERP_SPEEDS, [k * KP_SCALE for k in KP_INTERP]], KI, rate=1 / dt)
    max_lat_accel = self.model.steer_max_nm / FEEDBACK_NM_PER_ACCEL
    self.pid.set_limits(max_lat_accel, -max_lat_accel)
    self.lat_accel_request_buffer = deque([0.] * int(1.0 / dt), maxlen=int(1.0 / dt))
    # desired curvature changes at the model's rate: differencing over a whole model period sees each step once,
    # where a per-frame difference spikes on every update and kicks the friction feedforward
    self.angle_desired_hist = deque(maxlen=round(DT_MDL / dt) + 1)
    self.rate_desired = FirstOrderFilter(0.0, RATE_FILTER_TAU, dt)
    self.tanh_ff = 0.0
    self.curvature_history = deque([0.] * int(YAW_LAG / dt + 1), maxlen=int(YAW_LAG / dt + 1))
    self.yaw_correction = FirstOrderFilter(0.0, YAW_CORRECTION_TAU, dt)
    self.yaw_rate = None
    self.driver_steer_time = DRIVER_STEER_HOLD  # since the driver last pressed the wheel
    self.driver_steer_dir = 0.
    self.kp_scale, self.ki = 1.0, KI
    self.friction_rate_width, self.tanh_slew_share = FRICTION_RATE_WIDTH, TANH_SLEW_SHARE
    self.slope_gain = SLOPE_GAIN
    self.stick_push, self.stick_hz, self.stick_lockout = STICK_PUSH, STICK_HZ, STICK_LOCKOUT
    self.stiction = StictionAssist(dt)
    form = FORM_MODELS.get(CP.carFingerprint)
    self.form = FormFeedforward(form, dt) if form is not None else None
    self.learner = FormLearner(form, dt) if form is not None else None  # runs all drive, through disengagements
    if self.learner is not None:
      # as the feedforward has them, or dfr would answer for the difference
      self.learner.fric_rack, self.learner.fric_right = FF_FRIC_RACK, FF_FRIC_RIGHT
    # ff_refit's, beside them all drive so that either one's terms are learned by the time LateralTune switches to it
    refit = FORM_REFITS.get(CP.carFingerprint)
    self.refit = FormFeedforward(refit, dt) if refit is not None else None
    self.refit_learner = FormLearner(refit, dt) if refit is not None else None
    if self.refit_learner is not None:
      self.refit_learner.fric_right = refit.fric_right
    # the EPS's assist curve, for assist_scale and hand_correction: the one the drives and the firmware trace say the car runs,
    # whichever one the feedforward is on
    self.assist = refit.assist if refit is not None else form.assist if form is not None else None
    self.assist_torque = 0.  # Nm, the commanded LKA torque's size, quick up and slow down (ASSIST_RELEASE_TAU)
    self.assist_alpha = dt / (ASSIST_RELEASE_TAU + dt)
    self.ff_form, self.ff_learn = FF_FORM, FF_LEARN
    self.ff_fric_rack, self.ff_fric_right = FF_FRIC_RACK, FF_FRIC_RIGHT
    self.ff_refit, self.ff_hand = FF_REFIT, FF_HAND
    self.hand = self.hand_ff = 0.
    self.tune_shipped = shipped_tune(self.base_model)
    self.tune_from = self.tune_to = self.tune_shipped
    self.tune_frames = self.tune_ramp_frames = max(round(TUNE_RAMP / dt), 1)  # into the blend, and its length

  def reset(self):
    super().reset()
    self.pid.reset()
    self.angle_desired_hist.clear()
    self.stiction.reset()
    self.assist_torque = 0.
    self.hand_ff = 0.
    for form in (self.form, self.refit):
      if form is not None:
        form.reset()

  def update_yaw_rate(self, yaw_rate):
    """yaw rate [rad/s], left positive, or None while the sensor is invalid (the correction then holds)"""
    self.yaw_rate = yaw_rate

  def update_torque_parameters(self, latAccelFactor, latAccelOffset, friction):
    pass

  def tune_values(self):
    """the TUNE_LIMITS knobs as in use now, mid-blend included"""
    m = self.model
    return {'kp_scale': self.kp_scale, 'ki': self.ki, 'k_la': m.k_la, 'c': m.c, 'Kc': m.Kc, 'thc': m.thc, 'Fc': m.Fc,
            'friction_rate_width': self.friction_rate_width, 'tanh_slew_share': self.tanh_slew_share, 'slope_gain': self.slope_gain,
            'stick_push': self.stick_push, 'stick_hz': self.stick_hz, 'stick_lockout': self.stick_lockout,
            'ff_form': self.ff_form, 'ff_learn': self.ff_learn,
            'learn_memory': self.learner.memory if self.learner is not None else LEARN_MEMORY, 'ff_fric_rack': self.ff_fric_rack,
            'ff_fric_right': self.ff_fric_right, 'ff_refit': self.ff_refit, 'ff_hand': self.ff_hand}

  @property
  def tuned(self):
    return self.tune_to != self.tune_shipped or self.tune_values() != self.tune_shipped

  def set_tune(self, tune):
    """LateralTune: {knob: value} overrides of the TUNE_LIMITS knobs, the rest as shipped. Values are held to their
    ranges, anything else is ignored, and the result blends in over TUNE_RAMP. Returns the overrides that apply"""
    target = dict(self.tune_shipped)
    for k, v in tune.items():
      if k in TUNE_LIMITS and isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v):
        target[k] = float(np.clip(v, *TUNE_LIMITS[k]))
    self.tune_from, self.tune_to, self.tune_frames = self.tune_values(), target, 0
    return {k: v for k, v in target.items() if v != self.tune_shipped[k]}

  def _apply_tune(self, values):
    m = self.base_model
    self.model = replace(m, k_la=values['k_la'], k_roll=m.k_roll * (values['k_la'] / m.k_la), c=values['c'], Kc=values['Kc'],
                         thc=values['thc'], Fc=values['Fc'])
    self.kp_scale, self.ki = values['kp_scale'], values['ki']
    # the integrator keeps what it has summed, so a new KI changes how fast it moves, not where it is
    self.pid._k_p = (INTERP_SPEEDS, [k * KP_SCALE * self.kp_scale for k in KP_INTERP])
    self.pid._k_i = ([0.], [self.ki])
    self.friction_rate_width, self.tanh_slew_share = values['friction_rate_width'], values['tanh_slew_share']
    self.slope_gain = values['slope_gain']
    self.stick_push, self.stick_hz, self.stick_lockout = values['stick_push'], values['stick_hz'], values['stick_lockout']
    self.ff_form = values['ff_form'] if self.form is not None else 0.
    self.ff_learn = values['ff_learn'] if self.form is not None else 0.
    self.ff_fric_rack, self.ff_fric_right = values['ff_fric_rack'], values['ff_fric_right']
    self.ff_refit = values['ff_refit'] if self.refit is not None else 0.
    self.ff_hand = values['ff_hand'] if self.assist is not None else 0.
    if self.learner is not None:
      self.learner.memory = values['learn_memory']
      self.learner.fric_rack, self.learner.fric_right = self.ff_fric_rack, self.ff_fric_right
    if self.refit_learner is not None:
      self.refit_learner.memory = values['learn_memory']

  def steer_limited_threshold(self, v):
    """how far carOutput's torque may be from this frame's command before the car limited it: what the command can move,
    at the EPS slew, in the time carOutput trails it. At upstream's 0.01 the lag alone held the integrator 61% of engaged
    time, where the car really limited the command 2%"""
    m = self.model
    return float(np.interp(v, m.eps_slew_bp, m.eps_slew_v)) * STEER_LIMITED_LAG / m.steer_max_nm + 0.01

  def column_stiffness(self, VM, v, angle, lateral_accel):
    """Nm of column torque per m/s^2 of lateral accel here: the tires' aligning torque, and the rack centering over the
    steering angle that lateral accel takes at this speed"""
    m = self.model
    u = max(v, 1.)
    deg_per_accel = math.degrees(VM.get_steer_from_curvature(1. / u ** 2, u, 0.))
    return m.k_la / math.cosh(lateral_accel / m.a_s) ** 2 + m.Kc / m.wc / math.cosh((angle - m.thc) / m.wc) ** 2 * deg_per_accel

  def slope_scale(self, VM, v, angle, lateral_accel):
    """what the feedback is scaled by here: the column's slope against straight ahead at this speed, to the power slope_gain"""
    if self.slope_gain <= 0.:
      return 1.
    ratio = self.column_stiffness(VM, v, angle, lateral_accel) / self.column_stiffness(VM, v, self.model.thc, 0.)
    return max(min(ratio, 1.) ** self.slope_gain, SLOPE_SCALE_MIN)

  def assist_scale(self, v):
    """what the feedback is scaled by for the EPS assist curve past FEEDBACK_TUNED_NM: its slope there over its slope at
    the torque being commanded; 1 at or below it (always, on a car whose ceiling is FEEDBACK_TUNED_NM)"""
    T = self.assist_torque
    if self.assist is None or T <= FEEDBACK_TUNED_NM:
      return 1.
    q = self.assist.at(v)
    gain = self.assist.gain
    return (1. + self.assist._f(FEEDBACK_TUNED_NM, q)[1] * gain) / (1. + self.assist._f(T, q)[1] * gain)

  def measured_curvature(self, CS, VM, params):
    """left positive: angle-based curvature, corrected by the yaw rate"""
    curvature = VM.calc_curvature(math.radians(CS.steeringAngleDeg - params.angleOffsetDeg), CS.vEgo, params.roll)
    self.curvature_history.append(curvature)
    if self.yaw_rate is not None and CS.vEgo > YAW_MIN_SPEED:
      self.yaw_correction.update(self.yaw_rate / CS.vEgo - self.curvature_history[0])
      max_correction = YAW_CORRECTION_MAX / CS.vEgo ** 2
      self.yaw_correction.x = float(np.clip(self.yaw_correction.x, -max_correction, max_correction))
    return curvature + self.yaw_correction.x

  def feedforward(self, active, VM, params, v, desired_curvature_left, desired_lateral_accel, lat_delay):
    """the column model applied to the plan [Nm, left positive]"""
    m = self.model
    angle_desired = math.degrees(VM.get_steer_from_curvature(desired_curvature_left, v, params.roll)) + params.angleOffsetDeg
    self.angle_desired_hist.append(angle_desired)
    h = self.angle_desired_hist
    rate = (h[-1] - h[0]) / ((len(h) - 1) * self.dt) if len(h) > 1 else 0.0
    rate_desired = self.rate_desired.update(rate)

    tanh_ff = m.Kc * math.tanh((angle_desired - m.thc) / m.wc) + m.Fc * math.tanh(rate_desired / self.friction_rate_width)
    max_step = self.tanh_slew_share * float(np.interp(v, m.eps_slew_bp, m.eps_slew_v)) * self.dt
    if active:
      self.tanh_ff += float(np.clip(tanh_ff - self.tanh_ff, -max_step, max_step))
    else:
      self.tanh_ff = tanh_ff
    ff = (m.k_la * m.a_s * math.tanh(desired_lateral_accel / m.a_s) + m.k_roll * ACCELERATION_DUE_TO_GRAVITY * params.roll + m.c +
          m.b * rate_desired + self.tanh_ff)
    if self.form is not None:  # kept current while off, so LateralTune can blend it in at any time
      ff_form = self.form.update(active, v, desired_lateral_accel, params.roll, angle_desired, rate_desired, max_step,
                                 tuple(self.ff_learn * self.learner.e), self.ff_fric_rack, self.ff_fric_right)
      if self.refit is not None:
        refit = self.refit.update(active, v, desired_lateral_accel, params.roll, angle_desired, rate_desired, max_step,
                                  tuple(self.ff_learn * self.refit_learner.e), 0., self.refit.m.fric_right)  # as fitted
        ff_form += self.ff_refit * (refit - ff_form)
      ff += self.ff_form * (ff_form - ff)
    hand_ff = self.ff_hand * self.hand_correction(v, ff) if active and self.ff_hand > 0. else 0.
    self.hand_ff += min(max(hand_ff - self.hand_ff, -max_step), max_step)
    return ff + self.hand_ff

  def hand_correction(self, v, torque):
    """what to add to this LKA torque so that it and the driver's hand turn the rack by what each does alone (see FF_HAND)"""
    if self.hand == 0. or self.assist is None:
      return 0.
    a = self.assist
    q = a.at(v)
    return a.invert(a.rack(torque, q) + a.rack(self.hand, q), v, q) - self.hand - torque

  def update(self, active, CS, VM, params, steer_limited_by_safety, desired_curvature, curvature_limited, lat_delay):
    if self.tune_frames < self.tune_ramp_frames:
      self.tune_frames += 1
      w = self.tune_frames / self.tune_ramp_frames
      self._apply_tune({k: a + w * (self.tune_to[k] - a) for k, a in self.tune_from.items()} if w < 1. else self.tune_to)
    m = self.model
    pid_log = log.ControlsState.LateralTorqueState.new_message()
    v = CS.vEgo
    desired_curvature_left = -desired_curvature
    desired_lateral_accel = desired_curvature_left * v ** 2
    self.lat_accel_request_buffer.append(desired_lateral_accel)
    delay_frames = int(np.clip(lat_delay / self.dt + 1, 1, len(self.lat_accel_request_buffer)))
    expected_lateral_accel = self.lat_accel_request_buffer[-delay_frames]
    measured_lateral_accel = self.measured_curvature(CS, VM, params) * v ** 2
    if self.driver_model:
      # the driver's torque past the column friction, as the wheel and the car follow it (left positive like ours)
      self.driver_torque.update(math.copysign(max(abs(CS.steeringTorque) - DRIVER_TORQUE_FRICTION, 0.), CS.steeringTorque))
      expected_lateral_accel += self.driver_torque.x / self.column_stiffness(VM, v, CS.steeringAngleDeg, measured_lateral_accel)
    error = expected_lateral_accel - measured_lateral_accel

    # the driver's hand on the wheel, while they aren't steering: what the torsion bar reads past the handwheel's own reaction
    if CS.steeringPressed or self.driver_steer_time < DRIVER_STEER_HOLD:
      self.hand = 0.
    else:
      hand = CS.steeringTorque - HAND_OFFSET
      self.hand = math.copysign(min(max(abs(hand) - HAND_DEADBAND, 0.), HAND_MAX), hand)
    ff = self.feedforward(active, VM, params, v, desired_curvature_left, desired_lateral_accel, lat_delay)

    # the direction the driver steers (their torque, left positive like ours), for DRIVER_STEER_HOLD after a press
    if CS.steeringPressed:
      self.driver_steer_time, self.driver_steer_dir = 0., float(np.sign(CS.steeringTorque))
    else:
      self.driver_steer_time = min(self.driver_steer_time + self.dt, DRIVER_STEER_HOLD)
    driver_steering = self.driver_steer_time < DRIVER_STEER_HOLD
    if self.learner is not None:
      # not while the EPS has dropped LKA: it then delivers nothing while the car still moves
      learn = active and not driver_steering and abs(CS.steeringTorque) < 0.5 and not CS.steerFaultTemporary and \
        not CS.steerFaultPermanent
      for learner in (self.learner, self.refit_learner):
        if learner is not None:
          # hands off, the torsion bar reads what the handwheel holds back: a hands_off model has that in its own terms
          torque = CS.steeringTorqueEps + (0. if learner.m.hands_off else CS.steeringTorque)
          learner.update(learn, v, params.roll, CS.steeringAngleDeg, CS.steeringRateDeg, torque, self.yaw_rate)
    if not self.driver_model and driver_steering and error * self.driver_steer_dir < 0.:
      error *= KP_INTERP[-1] / float(np.interp(v, INTERP_SPEEDS, KP_INTERP))
    error *= self.slope_scale(VM, v, CS.steeringAngleDeg, measured_lateral_accel) * self.assist_scale(v)
    # a stuck wheel gets a push the way the feedback asks (LateralTune stick_push=0 turns it off), in the feedforward so the
    # PID's anti-windup counts it
    ff += self.stiction.update(active and not driver_steering and v >= STICK_MIN_SPEED, self.stick_push, self.stick_hz, error,
                               CS.steeringAngleDeg, float(np.interp(v, m.eps_slew_bp, m.eps_slew_v)), self.stick_lockout)

    if not active:
      output_torque = 0.0
      pid_log.active = False
    else:
      freeze_integrator = steer_limited_by_safety or driver_steering or v < 5
      # the physics feedforward goes through the PID, in its lateral accel units, so the PID's anti-windup holds the
      # integrator while feedforward and feedback together saturate the torque budget
      control = self.pid.update(error, speed=v, feedforward=ff / FEEDBACK_NM_PER_ACCEL, freeze_integrator=freeze_integrator)
      output_torque = float(np.clip(FEEDBACK_NM_PER_ACCEL * control / m.steer_max_nm, -self.steer_max, self.steer_max))

      pid_log.active = True
      # which way the driver was handled, and whether LateralTune was on, for A/B drives
      pid_log.version = (2 if self.driver_model else 0) | (TUNED_VERSION_BIT if self.tuned else 0) | \
                        (STICK_VERSION_BIT if self.stick_push > 0. else 0) | \
                        (STICK_LOCKOUT_VERSION_BIT if self.stick_lockout > 0. and self.stick_push > 0. else 0)
      pid_log.p = float(self.pid.p)
      pid_log.i = float(self.pid.i)
      pid_log.d = float(self.pid.d)
      pid_log.f = float(ff / m.steer_max_nm)
      pid_log.output = output_torque
      # logged in openpilot's curvature convention (right positive), like LatControlTorque
      pid_log.error = float(-error)
      pid_log.actualLateralAccel = float(-measured_lateral_accel)
      pid_log.desiredLateralAccel = float(-expected_lateral_accel)
      pid_log.saturated = bool(self._check_saturation(self.steer_max - abs(output_torque) < 1e-3, CS, steer_limited_by_safety, curvature_limited))

    # the torque the assist curve's slope is read at next frame (assist_scale): up at once, down over ASSIST_RELEASE_TAU
    torque = abs(output_torque) * m.steer_max_nm
    self.assist_torque = max(torque, self.assist_torque + (torque - self.assist_torque) * self.assist_alpha)
    return output_torque, 0.0, pid_log
