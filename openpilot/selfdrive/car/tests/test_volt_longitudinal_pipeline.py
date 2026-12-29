"""controlsd's real longitudinal control and cruise flags through the Volt's sender and Panda."""
import math
from types import SimpleNamespace
from unittest.mock import Mock
import unittest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.gm.carcontroller import CarController
from opendbc.car.gm.interface import CarInterface
from opendbc.car.gm.tests.test_volt_longitudinal import make_control, make_state
from opendbc.car.gm.values import CAR, DBC, LongOwner
from opendbc.safety.tests.libsafety.libsafety_py import libsafety, make_CANPacket
from openpilot.cereal import log
from openpilot.selfdrive.controls.controlsd import Controls
from openpilot.selfdrive.controls.lib.latcontrol_steer import LatControlSteer
from openpilot.selfdrive.controls.lib.longcontrol import LongControl


class Subscriptions(dict):
  valid = {'driverAssistance': False}
  logMonoTime = {'longitudinalPlan': 0, 'modelV2': 0}


class TestVoltLongitudinalPipeline(unittest.TestCase):
  def setUp(self):
    self.cp = CarInterface.get_params(CAR.CHEVROLET_VOLT, gen_empty_fingerprint(), [], False, False, False)
    self.controller = CarController(DBC[CAR.CHEVROLET_VOLT], self.cp)
    self.state = make_state(speed=10.)
    self.state.out.canValid = True
    self.state.out.gearShifter = 'drive'
    self.state.out.cruiseState.available = True
    self.control = make_control()
    self.control.latActive = True
    self.seq = 0

    # Bypass process/socket initialization; publish() and message schemas remain real.
    self.controls = Controls.__new__(Controls)
    self.controls.CP = self.cp
    self.controls.LaC = LatControlSteer(self.cp, CarInterface(self.cp), .01)
    self.controls.LoC = LongControl(self.cp)
    self.controls.curvature = self.controls.desired_curvature = 0.
    self.controls.calibrated_pose = None
    self.controls.pm = Mock()
    self.controls.sm = Subscriptions({
      'carState': self.state.out,
      'carOutput': SimpleNamespace(actuatorsOutput=structs.CarControl.Actuators()),
      'longitudinalPlan': SimpleNamespace(shouldStop=False, hasLead=False),
      'selfdriveState': log.SelfdriveState(state='enabled', enabled=True, active=True),
      'driverMonitoringState': SimpleNamespace(noResponseForceDecel=False),
    })

    config = self.cp.safetyConfigs[0]
    libsafety.set_safety_hooks(config.safetyModel.raw, config.safetyParam)
    libsafety.init_tests()
    libsafety.set_controls_allowed(True)

  def step(self, accel=None, should_stop=False):
    """One 25 Hz longitudinal command. With an acceleration, long control's own state machine decides the request"""
    if accel is not None:
      self.controls.sm['longitudinalPlan'].shouldStop = should_stop
      self.control.actuators.accel = float(self.controls.LoC.update(self.control.longActive, self.state.out, accel, should_stop, (-4., 2.)))
      self.control.actuators.longControlState = self.controls.LoC.long_control_state
    self.seq += 1
    now_nanos = 1_000_000_000 + 40_000_000 * self.seq
    libsafety.set_timer(self.seq * 40_000)
    self.controls.publish(self.control, log.ControlsState.LateralTorqueState())
    self.controller.frame = self.seq * 4
    _, messages = self.controller.update(self.control.as_reader(), self.state, now_nanos)
    for address, data, bus in messages:
      self.assertTrue(libsafety.safety_tx_hook(make_CANPacket(address, bus, data)), hex(address))
    return {m[0]: m[1] for m in messages}

  def stop_and_hold(self):
    self.state.out.vEgo = 0.
    self.state.out.standstill = self.state.cruise_standstill = True
    self.state.out.cruiseState.enabled = True
    self.controls.LoC.last_output_accel = -2.
    messages = self.step(-2., should_stop=True)
    self.assertTrue(messages[0x2CB][0] & 1)
    self.assertTrue(messages[0x2CB][1] & 0x20)  # ACCFullStopActive
    self.assertEqual(messages[0x315][0] >> 4, 0xD)

  def assert_released(self, messages):
    self.assertEqual(messages[0x2CB][1:4], bytes.fromhex('42abe0'))  # inactive torque, stop bit clear
    self.assertEqual(messages[0x315][:2], bytes.fromhex('1000'))

  def test_cruise_feedback_keeps_commands_active(self):
    self.assertFalse(self.cp.pcmCruise)
    # controlsd asks to cancel stock cruise whenever the ECM's cruise is on. That's not for openpilot's own commands
    for cruise_enabled in (False, True, True, False, True):
      self.state.out.cruiseState.enabled = cruise_enabled
      messages = self.step()
      self.assertEqual(self.control.cruiseControl.cancel, cruise_enabled)
      self.assertTrue(messages[0x2CB][0] & 1)
      self.assertTrue(messages[0x180][0] & 8)
      self.assertTrue(messages[0x370][2] & 0x80)

  def test_gas_override_keeps_steering_then_resumes(self):
    self.assertTrue(self.step(1.)[0x2CB][0] & 1)
    self.control.longActive = False  # controlsd, while the driver presses gas
    libsafety.set_gas_pressed_prev(True)
    for _ in range(6):
      messages = self.step(1.)
      self.assertTrue(messages[0x180][0] & 8)
      self.assertTrue(messages[0x2CB][0] & 1)
      self.assertTrue(messages[0x370][2] & 0x80)
      self.assert_released(messages)
    self.control.longActive = True
    libsafety.set_gas_pressed_prev(False)
    self.assertTrue(self.step(1.)[0x2CB][0] & 1)
    self.assertGreater(self.controller.axle_torque_cmd, -650.)

  def test_auto_resume_from_a_stop(self):
    for pitch, target, owner, brake_mode in ((0., 1., LongOwner.POWERTRAIN, 1), (-math.atan(.10), .5, LongOwner.BRAKE, 0xA)):
      with self.subTest(owner=owner):
        self.setUp()
        self.assertTrue(self.cp.autoResumeSng)
        self.control.orientationNED = [0., pitch, 0.]
        self.controller.pitch_filter.x = pitch
        self.stop_and_hold()
        # Brief plan flicker below launch intent must not release the stop hold.
        messages = self.step(.1)
        self.assertTrue(messages[0x2CB][0] & 1)
        self.assertEqual(messages[0x315][0] >> 4, 0xD)
        for _ in range(6):
          messages = self.step(target)
          self.assertFalse(messages[0x2CB][0] & 1)
          self.assertFalse(messages[0x2CB][1] & 0x20)
          self.assertEqual(messages[0x315][0] >> 4, brake_mode)
          self.assertEqual(self.controller.long_owner, owner)
          self.assertFalse(self.control.cruiseControl.resume)  # no resume button
        # The ECM ends its standstill before the wheels necessarily move.
        self.state.cruise_standstill = False
        messages = self.step(target)
        self.assertTrue(messages[0x2CB][0] & 1)
        self.assertFalse(messages[0x2CB][1] & 0x20)
        self.assertEqual(messages[0x315][0] >> 4, brake_mode)

  def test_gas_and_disengaging_interrupt_auto_resume(self):
    for gas in (True, False):
      with self.subTest(gas=gas):
        self.setUp()
        self.stop_and_hold()
        self.assertFalse(self.step(1.)[0x2CB][0] & 1)
        self.control.longActive = False
        if gas:
          libsafety.set_gas_pressed_prev(True)
        else:
          self.control.enabled = self.control.latActive = False
          libsafety.set_controls_allowed(False)
        messages = {}
        for _ in range(3):  # inactive steering is sent every 100 ms
          messages |= self.step(1.)
        self.assert_released(messages)
        self.assertEqual({bool(messages[a][i] & bit) for a, i, bit in ((0x180, 0, 8), (0x2CB, 0, 1), (0x370, 2, 0x80))}, {gas})
