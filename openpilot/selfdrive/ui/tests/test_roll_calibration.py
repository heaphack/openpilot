import math

from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.lib.roll_calibration import CAPTURE_TIME, MAX_SPREAD, RESTART_HOLD_TIME, SETTLE_TIME, Phase, RollCalibration, \
  offset_from_headings

FRAME = 1 / 60  # UI
MOTION_PERIOD = 0.05  # deviceMotion, 20 Hz


class FakeParams:
  def __init__(self):
    self.values = {"LiveParametersV2": b"lp", "LiveTorqueParameters": b"ltp", "CalibrationParams": b"cal", "LiveDelay": b"lag"}

  def put(self, key, value, block=False):
    self.values[key] = value

  def put_bool(self, key, value, block=False):
    self.values[key] = value

  def remove(self, key):
    self.values.pop(key, None)


def motion(roll):
  msg = log.DeviceMotion.new_message(inputsOK=True, sensorsOK=True, posenetOK=True)
  msg.orientationNED.valid = True
  msg.orientationNED.x, msg.orientationNED.xStd = roll, math.radians(0.4)
  return msg


class Car:
  """the UI's view: started, its onroad session, standstill and 20 Hz deviceMotion"""
  def __init__(self, rc: RollCalibration):
    self.rc = rc
    self.now = 1000.
    self.started, self.started_time, self.standstill = True, 900., True
    self.roll = 0.
    self.valid = True
    self._next_motion = self.now

  def run(self, seconds):
    self._next_motion = max(self._next_motion, self.now)
    end = self.now + seconds
    while self.now < end:
      self.now += FRAME
      msg = None
      if self.now >= self._next_motion:
        self._next_motion += MOTION_PERIOD
        msg = motion(self.roll(self.now) if callable(self.roll) else self.roll)
      self.rc.update(self.now, self.started, self.started_time, self.standstill, msg, self.valid)

  def restart(self):
    self.started = False
    self.run(1.)
    self.started, self.started_time = True, self.now
    self._next_motion = self.now

  def settle_and_capture(self):
    self.run(SETTLE_TIME + 0.1)
    assert self.rc.can_capture(self.now)
    self.rc.capture(self.now)
    self.run(CAPTURE_TIME + 0.1)


class TestRollCalibration(OpenpilotTestCase):
  def setup_method(self):
    self.rc = RollCalibration()
    self.car = Car(self.rc)
    self.params = FakeParams()

  def start(self):
    self.rc.start(self.car.now, self.car.started)
    assert self.rc.phase == Phase.RESTARTING
    self.car.run(1.)
    assert self.rc.phase == Phase.RESTARTING  # until openpilot comes back
    self.car.restart()
    self.car.run(FRAME)
    assert self.rc.phase == Phase.FIRST

  def test_math(self):
    # a spot sloping 0.53° right side low facing the first way, and 1.02° fixed: route 0000011b's reciprocal pass
    offset, slope = offset_from_headings(math.radians(1.02 + 0.53), math.radians(1.02 - 0.53))
    self.assertAlmostEqual(math.degrees(offset), 1.02)
    self.assertAlmostEqual(math.degrees(slope), 0.53)

  def test_full_procedure(self):
    self.start()
    self.car.roll = math.radians(1.55)
    self.car.settle_and_capture()
    assert self.rc.phase == Phase.SECOND, self.rc.message

    self.car.standstill = False  # turning around, the page is closed and not updating
    self.car.run(FRAME)
    self.rc.pause()
    self.car.now += 120.
    self.car.standstill = True
    self.car.roll = math.radians(0.49)
    self.car.run(1.)
    assert not self.rc.can_capture(self.car.now)  # settling again
    self.car.settle_and_capture()
    assert self.rc.phase == Phase.REVIEW, self.rc.message
    self.assertAlmostEqual(math.degrees(self.rc.offset), 1.02, places=5)  # float32 roll
    self.assertAlmostEqual(math.degrees(self.rc.slope), 0.53, places=5)

    assert self.rc.save(self.params, self.car.now)
    assert self.params.values["RollMountOffsetDeg"] == 1.02
    assert "LiveParametersV2" not in self.params.values and "LiveTorqueParameters" not in self.params.values
    assert self.params.values["CalibrationParams"] == b"cal" and self.params.values["LiveDelay"] == b"lag"  # not roll dependent
    assert self.params.values["OnroadCycleRequested"] is True
    assert self.rc.phase == Phase.SAVED
    self.car.restart()
    self.car.run(FRAME)
    assert self.rc.phase == Phase.IDLE

  def test_restart_hold(self):
    self.rc.start(self.car.now, True)
    assert self.rc.take_restart_hold(self.car.now + 3.)
    assert not self.rc.take_restart_hold(self.car.now + 3.)  # once
    self.rc.start(self.car.now, True)
    assert not self.rc.take_restart_hold(self.car.now + RESTART_HOLD_TIME + 1.)
    self.rc.start(self.car.now, False)  # offroad: nothing to restart through
    assert self.rc.phase == Phase.FIRST
    assert not self.rc.take_restart_hold(self.car.now)

  def test_settle_before_capture(self):
    self.start()
    self.car.run(SETTLE_TIME - 0.5)
    assert not self.rc.can_capture(self.car.now)
    assert 0. < self.rc.settle_remaining(self.car.now) <= 0.5
    self.car.run(0.6)
    assert self.rc.can_capture(self.car.now)
    # the readings stop: not ready
    self.car.now += 1.
    assert math.isinf(self.rc.settle_remaining(self.car.now))
    assert not self.rc.can_capture(self.car.now)

  def test_capture_rejections(self):
    self.start()
    cases = [
      ("the car moved", lambda: setattr(self.car, 'standstill', False)),
      ("the sensors dropped out", lambda: setattr(self.car, 'valid', False)),
      ("the car turned off", lambda: setattr(self.car, 'started', False)),
    ]
    for message, fault in cases:
      with self.subTest(message=message):
        self.car.started, self.car.standstill, self.car.valid = True, True, True
        self.car.run(SETTLE_TIME + 0.1)
        self.rc.capture(self.car.now)
        self.car.run(1.)
        fault()
        self.car.run(FRAME * 4)
        assert not self.rc.capturing
        assert self.rc.phase == Phase.FIRST
        assert self.rc.message == message

    # someone moving in the car
    self.car.started, self.car.standstill, self.car.valid = True, True, True
    self.car.roll = lambda t: MAX_SPREAD * math.sin(t * 5.)
    self.car.settle_and_capture()
    assert self.rc.phase == Phase.FIRST
    assert self.rc.message.startswith("roll moved")

  def test_reopened_page_settles_again(self):
    # even if the page never saw the car move (closed and reopened, or the readings paused), it settles again
    self.start()
    self.car.run(SETTLE_TIME + 0.1)
    assert self.rc.can_capture(self.car.now)
    self.car.now += 60.
    self.car.run(1.)
    assert not self.rc.can_capture(self.car.now)
    self.car.run(SETTLE_TIME)
    assert self.rc.can_capture(self.car.now)

    # a capture interrupted by the page closing
    self.rc.capture(self.car.now)
    self.car.run(1.)
    self.rc.pause()
    assert not self.rc.capturing and self.rc.message == "the page closed"
    assert not self.rc.can_capture(self.car.now)

    # or by a gap in the readings
    self.car.run(SETTLE_TIME + 0.1)
    self.rc.capture(self.car.now)
    self.car.run(1.)
    self.car.now += 1.
    self.car.run(FRAME * 4)
    assert not self.rc.capturing and self.rc.message == "the readings stopped"

  def test_restart_between_headings(self):
    self.start()
    self.car.settle_and_capture()
    assert self.rc.phase == Phase.SECOND
    self.car.restart()  # car turned off and on: locationd starts over
    self.car.run(FRAME)
    assert self.rc.phase == Phase.FIRST
    assert self.rc.message == "openpilot restarted: measure 1 again"

  def test_offset_out_of_range(self):
    self.start()
    self.car.roll = math.radians(6.)
    self.car.settle_and_capture()
    self.car.settle_and_capture()
    assert self.rc.phase == Phase.REVIEW
    assert not self.rc.offset_in_range
    assert not self.rc.save(self.params, self.car.now)
    assert "RollMountOffsetDeg" not in self.params.values
    self.rc.start_over()
    assert self.rc.phase == Phase.FIRST and self.rc.offset is None
