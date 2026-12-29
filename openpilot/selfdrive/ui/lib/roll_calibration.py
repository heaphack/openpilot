"""Roll calibration: the part of the device's roll that isn't the road's, from the mount and the body's fixed lean.

Park, average deviceMotion's roll for a few seconds, then park on the same spot facing the other way and average again.
Turning around flips the slope of the ground across the car and keeps the fixed part, so

  offset = (roll_a + roll_b) / 2,   the spot's slope = (roll_a - roll_b) / 2  (right side low facing the first way)

Order of operations: paramsd, torqued and calibrationd keep what they learn in memory, save it about once a minute and
read RollMountOffsetDeg when they start, so a removed param only stays removed if openpilot restarts.
  1. start: reset calibration (it clears RollMountOffsetDeg too) and restart openpilot
  2. capture both headings in the onroad session that follows; locationd's accelerometer bias estimate stays the same
  3. save: write RollMountOffsetDeg, clear what paramsd and torqued learned since step 1 with no offset, restart again
"""
import math
from enum import Enum

from openpilot.selfdrive.locationd.helpers import MOUNT_ROLL_OFFSET_MAX_DEG

CAPTURE_TIME = 3.0  # s of deviceMotion (20 Hz) per heading
SETTLE_TIME = 5.0  # s stopped with valid deviceMotion before a capture: locationd's roll swings ~2 deg as it starts
MIN_SAMPLES = 45  # of the ~60 in CAPTURE_TIME
MAX_SPREAD = math.radians(0.1)  # peak to peak in a capture; stopped, it moves ~0.01 deg in 3 s (route 0000011b)
SAMPLE_TIMEOUT = 0.5  # s without a usable deviceMotion before a capture can't start
ROLL_MAX = math.radians(10.)  # paramsd's ROLL_MIN/MAX
ROLL_STD_MAX = math.radians(1.5)  # paramsd's ROLL_STD_MAX
RESTART_HOLD_TIME = 60.  # s the page stays open through the restart that starting asked for


class Phase(Enum):
  IDLE = 0
  RESTARTING = 1  # reset, waiting for openpilot to come back
  FIRST = 2  # parked facing the first way
  SECOND = 3  # parked on the same spot facing the other way
  REVIEW = 4
  SAVED = 5


def offset_from_headings(roll_a: float, roll_b: float) -> tuple[float, float]:
  """device roll [rad] parked facing one way, then the other on the same spot -> (fixed offset, slope facing the first way)"""
  return (roll_a + roll_b) / 2., (roll_a - roll_b) / 2.


def sample_usable(motion) -> bool:
  orientation = motion.orientationNED
  std = math.radians(1.) if math.isnan(orientation.xStd) else orientation.xStd
  return bool(orientation.valid and motion.sensorsOK and motion.inputsOK and motion.posenetOK and
              math.isfinite(orientation.x) and abs(orientation.x) < ROLL_MAX and 0. <= std < ROLL_STD_MAX)


class RollCalibration:
  """Steps the calibration from what the UI sees each frame. It lives as long as the UI does: driving to turn around
  closes the page, and reopening it carries on"""

  def __init__(self):
    self._clear()

  def _clear(self) -> None:
    self.phase = Phase.IDLE
    self.message = ""  # why the last capture failed, or why the first heading has to be done again
    self.offset: float | None = None  # rad
    self.slope: float | None = None  # rad
    self._reset_time: float | None = None
    self._restart_hold_until: float | None = None
    self._session: float | None = None  # ui_state.started_time of the first heading's capture
    self._saved_time: float | None = None
    self._roll_a: float | None = None
    self._steady_since: float | None = None
    self._last_sample: float | None = None
    self._capture_start: float | None = None
    self._samples: list[float] = []

  @property
  def capturing(self) -> bool:
    return self._capture_start is not None

  def start(self, now: float, started: bool) -> None:
    """call after resetting calibration"""
    self._clear()
    self._reset_time = now
    self.phase = Phase.RESTARTING if started else Phase.FIRST
    if started:
      self._restart_hold_until = now + RESTART_HOLD_TIME

  def take_restart_hold(self, now: float) -> bool:
    """once, for the onroad transition after start: keep the page open instead of returning to the driving view"""
    hold = self._restart_hold_until is not None and now < self._restart_hold_until
    self._restart_hold_until = None
    return hold

  def pause(self) -> None:
    """the page closed: nothing updates until it opens again"""
    if self.capturing:
      self._fail("the page closed")
    self._steady_since = self._last_sample = None

  def start_over(self) -> None:
    """back to the first heading, keeping the reset"""
    if self.phase in (Phase.SECOND, Phase.REVIEW):
      self._to_first("")

  def update(self, now: float, started: bool, started_time: float, standstill: bool, motion=None, motion_valid: bool = False) -> None:
    """each UI frame while the page is open. motion: a deviceMotion received this frame, else None"""
    if self.phase == Phase.RESTARTING:
      if not (started and self._reset_time is not None and started_time > self._reset_time):
        return
      self.phase = Phase.FIRST
    elif self.phase == Phase.SAVED:
      if started and self._saved_time is not None and started_time > self._saved_time:
        self.phase = Phase.IDLE
      return

    if self.phase not in (Phase.FIRST, Phase.SECOND):
      return
    if self.phase == Phase.SECOND and not (started and started_time == self._session):
      self._to_first("openpilot restarted: measure 1 again")
      return

    usable = motion is not None and motion_valid and sample_usable(motion)
    if usable:
      if self._last_sample is None or now - self._last_sample > SAMPLE_TIMEOUT:
        # first reading, or the page was closed: settle from here
        self._steady_since = None
        if self.capturing:
          self._fail("the readings stopped")
      self._last_sample = now
    if not (started and standstill) or (motion is not None and not usable):
      self._steady_since = None
      if self.capturing:
        self._fail("the car turned off" if not started else "the car moved" if not standstill else "the sensors dropped out")
      return
    if usable and self._steady_since is None:
      self._steady_since = now

    if self.capturing:
      if usable:
        self._samples.append(motion.orientationNED.x)
      if now - self._capture_start >= CAPTURE_TIME:
        self._finish_capture(started_time)

  def settle_remaining(self, now: float) -> float:
    """s until a capture can start; inf while not stopped with valid readings"""
    if self._steady_since is None or self._last_sample is None or now - self._last_sample > SAMPLE_TIMEOUT:
      return math.inf
    return max(SETTLE_TIME - (now - self._steady_since), 0.)

  def can_capture(self, now: float) -> bool:
    return self.phase in (Phase.FIRST, Phase.SECOND) and not self.capturing and self.settle_remaining(now) == 0.

  def capture(self, now: float) -> None:
    if self.can_capture(now):
      self.message = ""
      self._samples = []
      self._capture_start = now

  def capture_progress(self, now: float) -> float:
    return min((now - self._capture_start) / CAPTURE_TIME, 1.) if self._capture_start is not None else 0.

  @property
  def offset_in_range(self) -> bool:
    return self.offset is not None and abs(math.degrees(self.offset)) <= MOUNT_ROLL_OFFSET_MAX_DEG

  def save(self, params, now: float) -> bool:
    if not (self.phase == Phase.REVIEW and self.offset_in_range):
      return False
    params.put("RollMountOffsetDeg", round(math.degrees(self.offset), 3), block=True)
    # learned with no offset since the reset that started this
    params.remove("LiveParametersV2")
    params.remove("LiveTorqueParameters")
    params.put_bool("OnroadCycleRequested", True, block=True)
    self.phase = Phase.SAVED
    self._saved_time = now
    return True

  def _to_first(self, message: str) -> None:
    self.phase = Phase.FIRST
    self.message = message
    self.offset = self.slope = None
    self._roll_a = self._session = None
    self._capture_start = None
    self._steady_since = None

  def _fail(self, message: str) -> None:
    self.message = message
    self._capture_start = None
    self._samples = []

  def _finish_capture(self, started_time: float) -> None:
    samples = self._samples
    if len(samples) < MIN_SAMPLES:
      self._fail(f"only {len(samples)} readings came in")
      return
    spread = max(samples) - min(samples)
    if spread > MAX_SPREAD:
      self._fail(f"roll moved {math.degrees(spread):.2f}°: keep still")
      return

    roll = sum(samples) / len(samples)
    self._capture_start = None
    self._samples = []
    self._steady_since = None  # a fresh settle before the next capture
    if self.phase == Phase.FIRST:
      self._roll_a = roll
      self._session = started_time
      self.phase = Phase.SECOND
    else:
      assert self._roll_a is not None
      self.offset, self.slope = offset_from_headings(self._roll_a, roll)
      self.phase = Phase.REVIEW


roll_calibration = RollCalibration()
