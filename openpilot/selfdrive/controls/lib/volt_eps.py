"""The 2017 Volt's power steering (EPS), settled: the torque its motor adds at the pinion for an LKA command, and the inverse.

Generated from the model of the EPS firmware (PSCM/model/reduced: export_openpilot.py, inverse.py, tables.py). Don't edit by
hand. The tables are the firmware's own calibration (source 0, dataset 0, block 5 variant 4): keep this file out of public repositories.

Units: LKA command and driver torque in Nm with the signs of the bus signals (carControl's torque x the car's full scale,
carState.steeringTorque), speed in km/h, steering angle in deg (carState.steeringAngleDeg), torque at the pinion in Nm in the
sign of the command.

    eps = Steady(lka_cap_nm=4.0)                      # 3.0 on a stock unit
    eps.addition(lka_nm, kmh, driver_nm)              # what the command adds at the pinion, settled
    eps.command_for_torque(addition_nm, kmh, driver_nm)  # the inverse: (lka_nm to 0.01 Nm, whether the unit can reach it)
    eps.return_to_center(kmh, angle_deg, driver_nm)   # the unit's own return torque, there with the command at zero too
    eps.pull_compensation(kmh)                        # its pull compensation, likewise (Steady(pull_nm=...), the unit's own)
    eps.limits(kmh, driver_nm), eps.request_rate(kmh)
"""
import math

TABLES = {'provenance': 'source 0, dataset 0, block 5 variant 4',
 'lka_cap': 3072,
 'sum_cap': 3072,
 'slew_gain': -503,
 'slew_offset': 113246,
 'slew_upper': 83886,
 'slew_lower': 25166,
 'speed_knots': [0, 4, 16, 26, 36, 46, 56, 70, 90, 110, 130, 190],
 'low': [230, 206, 180, 180, 180, 180, 180, 180, 180, 180, 180, 180],
 'mid': [1076, 1050, 922, 820, 768, 742, 730, 718, 692, 692, 692, 692],
 'high': [9472, 6144, 5120, 4352, 3840, 3456, 3148, 2868, 2688, 2560, 2560, 2560],
 'start1': [102, 76, 76, 76, 76, 78, 78, 78, 78, 78, 78, 78],
 'width1': [268, 346, 346, 346, 346, 346, 346, 358, 372, 372, 372, 372],
 'start2': [384, 436, 436, 436, 436, 436, 436, 448, 460, 460, 460, 460],
 'width2': [358, 410, 462, 614, 718, 846, 974, 1050, 1126, 1178, 1178, 1178],
 'shaper_input_gain': 1000,
 'rtc_row_knots': [0, 2, 10, 15, 25, 30, 35, 45, 60],
 'rtc_angle_knots': [0, 32, 80, 240, 640, 1120, 1920, 4000, 5760],
 'rtc_torque_knots': [0, 4, 8, 12, 16, 24],
 'rtc_angle_grid': [[0, 0, 0, 0, 0, 0, 0, 0, 0],
                    [0, 1, 6, 29, 42, 42, 42, 42, 42],
                    [0, 1, 5, 22, 32, 32, 32, 32, 32],
                    [0, 1, 5, 19, 32, 32, 32, 32, 32],
                    [0, 1, 5, 19, 30, 30, 30, 30, 30],
                    [0, 1, 6, 17, 23, 23, 23, 23, 23],
                    [0, 1, 5, 14, 14, 14, 14, 14, 14],
                    [0, 0, 0, 0, 0, 0, 0, 0, 0],
                    [0, 0, 0, 0, 0, 0, 0, 0, 0]],
 'rtc_torque_grid': [[128, 90, 59, 39, 23, 0],
                     [128, 90, 59, 39, 23, 0],
                     [128, 90, 59, 39, 23, 0],
                     [128, 90, 59, 39, 23, 0],
                     [128, 90, 59, 39, 23, 0],
                     [128, 90, 59, 39, 23, 0],
                     [128, 90, 59, 39, 23, 0],
                     [128, 90, 59, 39, 23, 0],
                     [128, 90, 59, 39, 23, 0]],
 'rtc_scale_neg': 1024,
 'rtc_scale_pos': 1024,
 'rtc_limit': 256,
 'amplitude_limit': 5468}

def _locate(knots, x):
  """interval index and fraction of x in knots, held at the ends"""
  if x <= knots[0]:
    return 0, 0.0
  n = len(knots) - 1
  if x >= knots[n]:
    return n - 1, 1.0
  i = 0
  while x > knots[i + 1]:
    i += 1
  return i, (x - knots[i]) / float(knots[i + 1] - knots[i])


def _clip(x, lo, hi):
  return lo if x < lo else hi if x > hi else x


def _div(a, b):
  """whole-number division cut toward zero, as the firmware's signed divide"""
  q = abs(a) // abs(b)
  return q if (a < 0) == (b < 0) else -q


def _knee(z, w):
  """the assist curve's transition: 0 below z = 0, z^2 / 2w up to w, then z - w/2"""
  return 0.0 if z <= 0.0 else (z * z / (2.0 * w) if z < w else z - w / 2.0)


SAME = 1e-9   # Nm at the pinion: additions this close are the same level (a clamp's flat stretch)
PULL_KMH = (10.0, 40.0)   # pull compensation's weight: 0 up to the first speed, 1 from the second (source 0)
PULL_LIMIT_NM = 3.0       # and its limit


class Steady:
  """The settled EPS for one unit.  lka_cap_nm: 3.0 stock, 4.0 patched; None = as in the tables.
  A cap that is not a whole 0.01 Nm is taken as the last whole command under it.
  output_mode 1 = return-to-center on (it only matters at the amplitude clamp, see addition()).
  pull_nm: the unit's own pull compensation at full weight, Nm at the pinion in the sign of the command
  (see pull_compensation()); 0 on a unit that has learned none."""

  def __init__(self, lka_cap_nm=None, output_mode=1, tables=TABLES, pull_nm=0.0):
    self.t = t = tables
    cap = t['lka_cap'] if lka_cap_nm is None else int(round(lka_cap_nm * 1024))
    self.cap = min(cap, t['sum_cap'] if lka_cap_nm is None else cap)      # request cap and command-sum cap, words
    self.cap_code = self.cap * 100 // 1024                                # largest command the unit follows, 0.01 Nm
    self.output_mode = output_mode
    self.pull_nm = _clip(float(pull_nm), -PULL_LIMIT_NM, PULL_LIMIT_NM)
    self.amp = float(t['amplitude_limit'])
    self._kmh = None

  # ------------------------------------------------------------------ speed schedules
  def _schedule(self, kmh):
    t = self.t
    i, f = _locate(t['speed_knots'], kmh)

    def lin(name):
      return t[name][i] + f * (t[name][i + 1] - t[name][i])

    self.low, self.mid, self.high = lin('low'), lin('mid'), lin('high')
    self.start1, self.width1, self.start2, self.width2 = lin('start1'), lin('width1'), lin('start2'), lin('width2')
    r, h = _locate(t['rtc_row_knots'], kmh)
    self.rtc_angle_row = [a + h * (b - a) for a, b in zip(t['rtc_angle_grid'][r], t['rtc_angle_grid'][r + 1], strict=True)]
    self.rtc_torque_row = [a + h * (b - a) for a, b in zip(t['rtc_torque_grid'][r], t['rtc_torque_grid'][r + 1], strict=True)]
    self._kmh = kmh

  # ------------------------------------------------------------------ the pieces, firmware words and signs
  def _curve(self, lp):
    """assist curve on the low-passed word (predictor.py tick, task2_filter_shaper.c); odd in lp"""
    x = abs(lp) * self.t['shaper_input_gain'] / 1000.0 / 4.0
    shaped = (self.low * x + (self.mid - self.low) * _knee(x - self.start1, self.width1) +
         (self.high - self.mid) * _knee(x - self.start2, self.width2)) / 1024.0
    return math.copysign(min(shaped, 16320.0), lp)

  def _return_to_center(self, angle_deg, tb):
    """offset3 with its ramp weight settled (predictor.py _return_to_centre)"""
    if self.output_mode != 1:
      return 0.0
    t = self.t
    direction = -angle_deg * 16.0
    k, f = _locate(t['rtc_angle_knots'], abs(direction))
    g0 = self.rtc_angle_row[k] + f * (self.rtc_angle_row[k + 1] - self.rtc_angle_row[k])
    k, f = _locate(t['rtc_torque_knots'], min(float(int(abs(tb) / 64.0)), 255.0))
    g1 = self.rtc_torque_row[k] + f * (self.rtc_torque_row[k + 1] - self.rtc_torque_row[k])
    raw = g0 * g1 * (t['rtc_scale_neg'] if direction < 0 else t['rtc_scale_pos']) / 1024.0 / 32.0
    if direction >= 0:
      raw = -raw
    return _clip(raw, -t['rtc_limit'], t['rtc_limit'])

  def _final(self, code, tb, o3):
    """the settled final word (1/64 Nm, firmware sign) for a command code (0.01 Nm, CAN sign)"""
    code = _clip(code, -self.cap_code, self.cap_code)
    s = -float(int(code * 1024 / 100.0))                 # the frame's word, cut toward zero as the firmware does
    s = _clip(s, -self.cap, self.cap)
    shaped = self._curve(_clip(s + tb, -10240.0, 10240.0))
    upper = min(self.amp - o3 if o3 < 0 else self.amp, 16320.0)
    lower = max(-self.amp - o3 if o3 >= 0 else -self.amp, -16320.0)
    u = _clip(_clip(shaped, lower, upper), -16320.0, 16320.0)
    mixed = _clip(_clip(u + o3, -16320.0, 16320.0) + s / 16.0, -16320.0, 16320.0)
    return _clip(mixed, -self.amp, self.amp)

  def _inputs(self, kmh, tbar_nm, angle_deg):
    if kmh != self._kmh:
      self._schedule(kmh)
    tb = -tbar_nm * 1024.0
    return tb, self._return_to_center(angle_deg, tb)

  # ------------------------------------------------------------------ Nm, CAN signs
  def pinion(self, lka_nm, kmh, tbar_nm=0.0, angle_deg=0.0):
    """settled torque the motor is commanded to add at the pinion [Nm]: everything but pull compensation, return-to-center included"""
    tb, o3 = self._inputs(kmh, tbar_nm, angle_deg)
    return -self._final(int(round(lka_nm * 100.0)), tb, o3) / 64.0

  def return_to_center(self, kmh, angle_deg, tbar_nm=0.0):
    """settled return-to-center torque at the pinion [Nm, sign of the command]: it pushes toward angle 0"""
    return -self._inputs(kmh, tbar_nm, angle_deg)[1] / 64.0

  def pull_compensation(self, kmh):
    """the unit's pull compensation at the pinion [Nm, sign of the command]: pull_nm weighted by speed and by
    nothing else.  Like return-to-center it is there with the command at zero too, and off unless output mode
    is 1.  The unit learns the value in hand driving above 40 km/h and keeps it (stored value / 256 Nm), so it
    is the unit's and not calibration.  Its learning, its slew and its place among the clamps are not modeled,
    and no bench recording has it (the bench unit's is 0): it is not in pinion()."""
    if self.output_mode != 1:
      return 0.0
    return self.pull_nm * _clip((kmh - PULL_KMH[0]) / (PULL_KMH[1] - PULL_KMH[0]), 0.0, 1.0)

  def addition(self, lka_nm, kmh, tbar_nm=0.0, angle_deg=0.0):
    """what the LKA command adds at the pinion [Nm]: settled torque with it minus settled torque without"""
    tb, o3 = self._inputs(kmh, tbar_nm, angle_deg)
    return (self._final(0, tb, o3) - self._final(int(round(lka_nm * 100.0)), tb, o3)) / 64.0

  def limits(self, kmh, tbar_nm=0.0, angle_deg=0.0):
    """(lowest, highest) addition the unit can give here [Nm]: the addition at -cap and at +cap"""
    tb, o3 = self._inputs(kmh, tbar_nm, angle_deg)
    zero = self._final(0, tb, o3)
    return (zero - self._final(-self.cap_code, tb, o3)) / 64.0, (zero - self._final(self.cap_code, tb, o3)) / 64.0

  def request_rate(self, kmh):
    """how fast the unit lets its LKA request move [Nm/s]: its step per 8 ms call (predictor.py _schedule)"""
    t = self.t
    scaled = _div(int(round(kmh * 32.0)) * t['slew_gain'], 32)
    return (int(_clip(scaled + t['slew_offset'], t['slew_lower'], t['slew_upper'])) // 1024) / 1024.0 / 0.008

  def slope(self, lka_nm, kmh, tbar_nm=0.0, angle_deg=0.0):
    """Nm at the pinion per Nm of command around lka_nm, over one command step either side"""
    tb, o3 = self._inputs(kmh, tbar_nm, angle_deg)
    c = _clip(int(round(lka_nm * 100.0)), -self.cap_code + 1, self.cap_code - 1)
    return (self._final(c - 1, tb, o3) - self._final(c + 1, tb, o3)) / 64.0 / 0.02

  def command_for_torque(self, addition_nm, kmh, tbar_nm=0.0, angle_deg=0.0):
    """The inverse.  Returns (lka_nm, reached): the 0.01 Nm command whose addition is nearest to
    addition_nm.  Where several commands give that same addition (the unit's clamps make it flat,
    with enough driver torque for every command of one sign) it is the smallest of them, so a
    command that can add nothing is 0 and not the cap.  reached is False when the wanted addition
    is beyond what the capped command gives here, and for a wanted addition that is not a number
    (the command is then 0).  The addition never falls as the command rises, so the searches are
    bisections over the command codes."""
    if not math.isfinite(addition_nm):
      return 0.0, False
    tb, o3 = self._inputs(kmh, tbar_nm, angle_deg)
    zero = self._final(0, tb, o3)
    cap = self.cap_code

    def add(code):
      return (zero - self._final(code, tb, o3)) / 64.0

    def first(level):
      """the lowest code whose addition is at least level; cap + 1 if there is none"""
      if add(-cap) >= level:
        return -cap
      if add(cap) < level:
        return cap + 1
      lo, hi = -cap, cap                               # add(lo) < level <= add(hi)
      while hi - lo > 1:
        mid = (lo + hi) // 2
        if add(mid) < level:
          lo = mid
        else:
          hi = mid
      return hi

    def smallest(code):
      """the code nearest 0 with the same addition as code"""
      if code == 0:
        return 0
      level = add(code)
      if abs(add(code - (1 if code > 0 else -1)) - level) > SAME:
        return code
      # a flat stretch: its ends, and 0 if it lies between them
      return _clip(0, first(level - SAME), first(level + SAME) - 1)

    low, high = add(-cap), add(cap)
    reached = low - SAME <= addition_nm <= high + SAME
    up = first(addition_nm)                              # add(up - 1) < wanted <= add(up)
    best = None
    for code in (up - 1, up):
      if -cap <= code <= cap:
        miss, code = abs(add(code) - addition_nm), smallest(code)
        if best is None or miss < best[0] - SAME or (miss <= best[0] + SAME and abs(code) < abs(best[1])):
          best = (miss, code)
    return best[1] / 100.0, reached
