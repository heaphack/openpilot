#!/usr/bin/env python3
import math
import unittest
from collections.abc import Callable

import numpy as np

from opendbc.car.gm.interface import CarInterface
from opendbc.car.gm.values import CAR, CarControllerParams, GMSafetyFlags
from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py


class Buttons:
  UNPRESS = 1
  RES_ACCEL = 2
  DECEL_SET = 3
  CANCEL = 6


class GmLongitudinalBase(common.CarSafetyTest, common.LongitudinalGasBrakeSafetyTest):

  RELAY_MALFUNCTION_ADDRS = {0: (0x180, 0x2CB), 2: (0x184,)}  # ASCMLKASteeringCmd, ACCPowertrainCmd, PSCMStatus

  MAX_POSSIBLE_BRAKE = 2 ** 11  # Magnitude of the most negative signed 12-bit request.
  MAX_BRAKE = 400

  MAX_POSSIBLE_GAS = 4000  # reasonably excessive limits, not signal max
  MIN_POSSIBLE_GAS = -4000

  PCM_CRUISE = False  # openpilot can control the PCM state if longitudinal

  BRAKE_BUS: int
  packer_chassis: CANPackerSafety
  _button_msg: Callable[..., libsafety_py.CANPacket]

  def _send_brake_msg(self, brake):
    values = {"FrictionBrakeCmd": -brake * 0.01}  # counts -> m/s^2
    return self.packer_chassis.make_can_msg_safety("EBCMFrictionBrakeCmd", self.BRAKE_BUS, values)

  def _send_gas_msg(self, gas):
    values = {"AxleTorqueCmd": gas}
    return self.packer.make_can_msg_safety("ACCPowertrainCmd", 0, values)

  def test_gas_apply(self):
    # apply bit is only allowed with controls allowed
    values = {"GasRegenCmd": self.INACTIVE_GAS, "GasRegenCmdActive": 1}
    self.assertFalse(self._tx(self.packer.make_can_msg_safety("ASCMGasRegenCmd", 0, values)))

  # override these tests from CarSafetyTest, GM longitudinal uses button enable
  def test_disable_control_allowed_from_cruise(self):
    pass

  def test_enable_control_allowed_from_cruise(self):
    pass

  def test_cruise_engaged_prev(self):
    pass

  def test_set_resume_buttons(self):
    """
      SET and RESUME enter controls allowed on their falling and rising edges, respectively.
    """
    for btn_prev in range(8):
      for btn_cur in range(8):
        with self.subTest(btn_prev=btn_prev, btn_cur=btn_cur):
          self._rx(self._button_msg(btn_prev))
          self.safety.set_controls_allowed(0)
          for _ in range(10):
            self._rx(self._button_msg(btn_cur))

          should_enable = btn_cur != Buttons.DECEL_SET and btn_prev == Buttons.DECEL_SET
          should_enable = should_enable or (btn_cur == Buttons.RES_ACCEL and btn_prev != Buttons.RES_ACCEL)
          should_enable = should_enable and btn_cur != Buttons.CANCEL
          self.assertEqual(should_enable, self.safety.get_controls_allowed())

  def test_cancel_button(self):
    self.safety.set_controls_allowed(1)
    self._rx(self._button_msg(Buttons.CANCEL))
    self.assertFalse(self.safety.get_controls_allowed())


class TestGmSafetyBase(common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest):
  DBC = "gm_global_a_powertrain_generated"
  SAFETY_MODEL = CarParams.SafetyModel.gm

  STANDSTILL_THRESHOLD = 10 * 0.0311
  # Ensures ASCM is off on ASCM cars, and relay is not malfunctioning for camera-ACC cars
  RELAY_MALFUNCTION_ADDRS = {0: (0x180,), 2: (0x184,)}  # ASCMLKASteeringCmd, PSCMStatus
  BUTTONS_BUS = 0  # rx or tx
  BRAKE_BUS = 0  # tx only

  MAX_RATE_UP = 10
  MAX_RATE_DOWN = 15
  MAX_TORQUE_LOOKUP = [0], [300]
  MAX_RT_DELTA = 128
  DRIVER_TORQUE_ALLOWANCE = 65
  DRIVER_TORQUE_FACTOR = 4

  PCM_CRUISE = True  # openpilot is tied to the PCM state if not longitudinal

  EXTRA_SAFETY_PARAM = 0

  def setUp(self):
    super().setUp()
    self.packer_chassis = CANPackerSafety("gm_global_a_chassis")

  def _pcm_status_msg(self, enable):
    if self.PCM_CRUISE:
      values = {"CruiseState": enable}
      return self.packer.make_can_msg_safety("AcceleratorPedal2", 0, values)
    else:
      raise NotImplementedError

  def _speed_msg(self, speed):
    values = {"%sWheelSpd" % s: speed for s in ("RL", "RR")}
    return self.packer.make_can_msg_safety("EBCMWheelSpdRear", 0, values)

  def _user_brake_msg(self, brake):
    # GM safety has a brake threshold of 8
    values = {"BrakePedalPos": 8 if brake else 0}
    return self.packer.make_can_msg_safety("ECMAcceleratorPos", 0, values)

  def _user_gas_msg(self, gas):
    values = {"AcceleratorPedal2": 1 if gas else 0}
    if self.PCM_CRUISE:
      # Fill CruiseState with expected value if the safety mode reads cruise state from gas msg
      values["CruiseState"] = self.safety.get_controls_allowed()
    return self.packer.make_can_msg_safety("AcceleratorPedal2", 0, values)

  def _torque_driver_msg(self, torque):
    # Safety tests assume driver torque is an int, use DBC factor
    values = {"LKADriverAppldTrq": torque * 0.01}
    return self.packer.make_can_msg_safety("PSCMStatus", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKASteeringCmd": torque, "LKASteeringCmdActive": steer_req}
    return self.packer.make_can_msg_safety("ASCMLKASteeringCmd", 0, values)

  def _button_msg(self, buttons):
    values = {"ACCButtons": buttons}
    return self.packer.make_can_msg_safety("ASCMSteeringButton", self.BUTTONS_BUS, values)


class TestGmEVSafetyBase(TestGmSafetyBase):
  EXTRA_SAFETY_PARAM = GMSafetyFlags.EV

  # existence of _user_regen_msg adds regen tests
  def _user_regen_msg(self, regen):
    values = {"RegenPaddle": 2 if regen else 0}
    return self.packer.make_can_msg_safety("EBCMRegenPaddle", 0, values)

  def test_regen_braking_bits(self):
    self._test_signal_bits(self._user_regen_msg, self.safety.get_regen_braking_prev, 0)


class TestGmAscmSafety(GmLongitudinalBase, TestGmSafetyBase):
  TX_MSGS = [[0x180, 0], [0x409, 0], [0x40A, 0], [0x2CB, 0], [0x370, 0], [0x24B, 0], [0x6F2, 0], [0x6F2, 2],  # pt bus
             [0xA1, 1], [0x306, 1], [0x308, 1], [0x310, 1],  # obs bus
             [0x315, 2],  # ch bus
             [0x2CD, 0], [0x365, 0], [0x510, 0], [0x320, 2], [0x321, 2], [0x325, 2]]  # ASCM, while it restarts
  FWD_BLACKLISTED_ADDRS: dict[int, list[int]] = {}
  RELAY_MALFUNCTION_ADDRS = {0: (0x180, 0x2CB)}  # ASCMLKASteeringCmd, ACCPowertrainCmd
  FWD_BUS_LOOKUP: dict[int, int] = {}
  BRAKE_BUS = 2

  MAX_GAS = 1018
  MIN_GAS = -650  # maximum regen
  INACTIVE_GAS = -650

  @property
  def SAFETY_PARAM(self):
    return self.EXTRA_SAFETY_PARAM

  def test_disable_ascm_lka_acc(self):
    def make(*msgs):
      return [common.make_msg(bus, addr, dat=bytes.fromhex(dat)) for addr, bus, dat in msgs]

    restart = 0x03AE030200000000
    msgs = make((0x24B, 0, "021a400000000000"), (0x6F2, 0, "ff00000000000000"), (0x6F2, 2, "ff00000000000000"),
                (0x320, 2, "20000000ffff"), (0x321, 2, "1000efff01"), (0x325, 2, "000040000001ffff"),
                (0x2CD, 0, "402c03d3fc"), (0x365, 0, "80423000"), (0x510, 0, "00000000"))
    # AEB's first stage, braking and release, only the first stage's bit, and a torque reduction
    aeb = make(*((0x320, 2, dat) for dat in ("0d0080008000", "29009ed4612b", "4900ac1853e6", "600090006ffd", "040000000000")),
               *((0x321, 2, dat) for dat in ("2ed4d12c00", "6c1893e800", "4c18b3e800", "2000e00000")),
               *((0x325, 2, dat) for dat in ("000044000001ffff", "000040010000ffff", "000040038003ffff", "00004000c2c3ffff")),
               (0x2CD, 0, "80aabe5540"))

    def allowed():
      self.assertFalse(any(self._tx(msg) for msg in aeb))
      return {self._tx(msg) for msg in msgs}

    def tx_restart(dat=restart):
      return self._tx(common.make_msg(0, 0x24B, dat=dat.to_bytes(8, "big")))

    # not connected
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
    self.assertEqual(allowed(), {False})
    for _ in range(2):
      self.safety.safety_tick()
    self.assertFalse(tx_restart())
    self._rx(common.make_msg(0, 0x180, 4))
    self.assertTrue(self.safety.get_relay_malfunction())

    # only for 1 s after panda switches to this mode and after each restart, without the relay check
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM | GMSafetyFlags.DISABLE_ASCM_LKA_ACC)
    for _ in range(3):
      for _ in range(2):
        self.assertEqual(allowed(), {True})
        self._rx(common.make_msg(0, 0x180, 4))
        self.assertFalse(self.safety.get_relay_malfunction())
        self.safety.safety_tick()
      self.assertEqual(allowed(), {False})
      self.assertFalse(any(tx_restart(restart ^ 1 << i) for i in range(32, 64)))
      self.assertEqual(allowed(), {False})
      self.assertTrue(tx_restart())

    # also while the car is off
    for car_on in (True, False, True):
      for _ in range(3):
        self.safety.safety_tick()
        self._rx(common.make_msg(0, 0x1F1, dat=bytes([0xA2 if car_on else 0xA0] + [0] * 7)))
      self.assertEqual(allowed(), {not car_on})
      if not car_on:
        self._rx(common.make_msg(0, 0x180, 4))
        self.assertFalse(self.safety.get_relay_malfunction())

    # its LKA and ACC weren't disabled
    self._rx(common.make_msg(0, 0x180, 4))
    self.assertTrue(self.safety.get_relay_malfunction())
    self.assertFalse(tx_restart())

class TestGmAscmEVSafety(TestGmAscmSafety, TestGmEVSafetyBase):
  pass


class TestGmCameraSafetyBase(TestGmSafetyBase):
  def _user_brake_msg(self, brake):
    values = {"BrakePressed": brake}
    return self.packer.make_can_msg_safety("ECMEngineStatus", 0, values)


class TestGmCameraSafety(TestGmCameraSafetyBase):
  TX_MSGS = [[0x180, 0],  # pt bus
             [0x184, 2]]  # camera bus
  FWD_BLACKLISTED_ADDRS = {2: [0x180], 0: [0x184]}  # block LKAS message and PSCMStatus
  BUTTONS_BUS = 2  # tx only

  @property
  def SAFETY_PARAM(self):
    return GMSafetyFlags.HW_CAM | self.EXTRA_SAFETY_PARAM

  def test_rx_buttons_do_not_enable(self):
    self._rx(self.packer.make_can_msg_safety("ASCMSteeringButton", 0, {"ACCButtons": Buttons.RES_ACCEL}))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_buttons(self):
    # Only CANCEL button is allowed while cruise is enabled
    self.safety.set_controls_allowed(0)
    for btn in range(8):
      self.assertFalse(self._tx(self._button_msg(btn)))

    self.safety.set_controls_allowed(1)
    for btn in range(8):
      self.assertFalse(self._tx(self._button_msg(btn)))

    for enabled in (True, False):
      self._rx(self._pcm_status_msg(enabled))
      self.assertEqual(enabled, self._tx(self._button_msg(Buttons.CANCEL)))


class TestGmCameraEVSafety(TestGmCameraSafety, TestGmEVSafetyBase):
  pass


class TestGmCameraLongitudinalSafety(GmLongitudinalBase, TestGmCameraSafetyBase):
  TX_MSGS = [[0x180, 0], [0x315, 0], [0x2CB, 0], [0x370, 0],  # pt bus
             [0x184, 2]]  # camera bus
  FWD_BLACKLISTED_ADDRS = {2: [0x180, 0x2CB, 0x370, 0x315], 0: [0x184]}  # block LKAS, ACC messages and PSCMStatus
  RELAY_MALFUNCTION_ADDRS = {0: (0x180, 0x2CB, 0x370, 0x315), 2: (0x184,)}
  BUTTONS_BUS = 0  # rx only

  MAX_GAS = 1346
  MIN_GAS = -540  # maximum regen
  INACTIVE_GAS = -500

  @property
  def SAFETY_PARAM(self):
    return GMSafetyFlags.HW_CAM | GMSafetyFlags.HW_CAM_LONG | self.EXTRA_SAFETY_PARAM


class TestGmCameraLongitudinalEVSafety(TestGmCameraLongitudinalSafety, TestGmEVSafetyBase):
  pass


class TestGmIgnition(common.CanIgnitionSafetyTest):
  DBC = "gm_global_a_powertrain_generated"
  IGNITION_VALUES = range(4)
  IGNITION_ON_VALUES = {2, 3}  # SystemPowerMode 2=Run, 3=Crank Request

  def _ignition_msg(self, value, counter=None, bus=0):
    return self.packer.make_can_msg_safety("BCMGeneralPlatformStatus", bus, {"SystemPowerMode": value})

  def test_ascm_ignition_only_in_gm_mode(self):
    for param in (0, GMSafetyFlags.DISABLE_ASCM_LKA_ACC):
      self.safety.set_safety_hooks(CarParams.SafetyModel.gm, GMSafetyFlags.DISABLE_ASCM_LKA_ACC)
      self.safety.set_safety_hooks(CarParams.SafetyModel.noOutput, param)
      self.safety.set_timer(100_000)  # within 0.85 s of timer wrap
      self._rx(self._ignition_msg(self._off))
      self.assertFalse(self._send(self._off, 0))

  def test_waits_for_ascm_restart(self):
    # on for 0.8 s after the car is turned off
    for mode, param, waits in ((CarParams.SafetyModel.gm, GMSafetyFlags.DISABLE_ASCM_LKA_ACC, True), (CarParams.SafetyModel.noOutput, 0, False),
                               (CarParams.SafetyModel.gm, 0, False)):
      for on_again in (None, 400, 1200):
        self.safety.set_safety_hooks(mode, param)
        self.safety.init_tests()
        for ms in range(-500, 5000, 50):
          self.safety.set_timer((ms + 1000) * 1000)
          car_on = ms < 0 or (on_again is not None and on_again <= ms)
          self._rx(self._ignition_msg(self._on if car_on else self._off))  # panda runs it first
          ignition = self._send(self._on if car_on else self._off, 0)
          self.assertEqual(ignition, car_on or (waits and ms < 800), (mode, param, on_again, ms))
          if ms == 1000:
            self.safety.set_safety_hooks(CarParams.SafetyModel.noOutput, 0)  # as pandad then does


class TestGmVoltSafety(TestGmAscmEVSafety):
  EXTRA_SAFETY_PARAM = GMSafetyFlags.EV | GMSafetyFlags.VOLT_4NM
  MAX_TORQUE_LOOKUP = [0], [400]
  # 8 Nm/s as 16 counts per 50 Hz command; other GM configurations keep 10 / 15 / 128
  MAX_RATE_UP = 16
  MAX_RATE_DOWN = 16
  MAX_RT_DELTA = 240

  def test_volt_limit_resets_with_safety_parameter(self):
    for extra, limit in ((GMSafetyFlags.VOLT_4NM, 400), (0, 300), (GMSafetyFlags.VOLT_4NM, 400)):
      self.safety.set_safety_hooks(CarParams.SafetyModel.gm, GMSafetyFlags.EV | extra)
      self.safety.init_tests()
      for sign in (-1, 1):
        for torque, allowed in ((limit, True), (limit + 1, False)):
          self.safety.set_controls_allowed(True)
          self._set_prev_torque(sign * limit)
          self.assertEqual(self._tx(self._torque_cmd_msg(sign * torque)), allowed)

  def _sender_through_panda(self, request, driver, v_ego, frames=500, override_step=True):
    """The Volt's command limiter into Panda, at 100 Hz frames. request and driver give counts for a frame.
    Returns the commands Panda rejected as (frame, command, previous command, driver torque)."""
    params = CarControllerParams(CarInterface.get_non_essential_params(CAR.CHEVROLET_VOLT))
    self.safety.set_controls_allowed(True)
    self._set_prev_torque(0)
    last, rejected = 0, []
    for frame in range(frames):
      self.safety.set_timer(frame * 10_000)
      driver_torque = int(driver(frame))
      self._rx(self._torque_driver_msg(driver_torque))
      if frame % params.STEER_STEP == 0:
        delta_up = math.ceil(np.interp(v_ego, params.STEER_DELTA_UP_BP, params.STEER_DELTA_UP_V))
        delta_down = math.ceil(np.interp(v_ego, params.STEER_DELTA_DOWN_BP, params.STEER_DELTA_DOWN_V))
        command = apply_driver_steer_torque_limits(int(request(frame)), last, driver_torque * 0.01, params, delta_up=delta_up, delta_down=delta_down,
                                                   delta_down_override=params.STEER_DELTA_DOWN_OVERRIDE if override_step else None)
        if not self._tx(self._torque_cmd_msg(command, steer_req=1)):
          rejected.append((frame, command, last, driver_torque))
        last = command
    return rejected

  @staticmethod
  def _driver_ramp(nm_per_s, sign=1):
    # driver torque against a command of the given sign, from frame 100, to 3 Nm
    return lambda frame: -sign * min(300, max(0, frame - 100) * nm_per_s)

  def test_sender_full_swings_are_accepted(self):
    # the scheduled rise and fall, 8 Nm/s at low speed to 2.4 Nm/s, stay within max_rate_up and max_rt_delta
    for v_ego in (5., 16.68, 25., 35., 50.03):
      with self.subTest(v_ego=v_ego):
        rejected = self._sender_through_panda(lambda frame: 400 if (frame // 150) % 2 == 0 else -400, lambda frame: 0, v_ego, frames=900)
        self.assertEqual(rejected, [])

  def test_sender_fall_under_driver_override_is_accepted(self):
    # while the driver overrides, Panda requires the command to fall by at least max_rate_down per message
    for v_ego in (10., 20.1, 29.06, 35., 50.03):
      for nm_per_s in (2., 5., 10., 20.):
        for sign in (-1, 1):
          for hold in (150, 350):
            with self.subTest(v_ego=v_ego, nm_per_s=nm_per_s, sign=sign, hold=hold):
              rejected = self._sender_through_panda(lambda frame, torque=sign * hold: torque, self._driver_ramp(nm_per_s, sign), v_ego)
              self.assertEqual(rejected, [])

  def test_scheduled_fall_alone_is_rejected_under_driver_override(self):
    # why STEER_DELTA_DOWN_OVERRIDE exists: above 16.68 m/s the schedule's own fall is smaller than max_rate_down
    self.assertEqual(self._sender_through_panda(lambda frame: 150, self._driver_ramp(5.), 10., override_step=False), [])
    self.assertNotEqual(self._sender_through_panda(lambda frame: 150, self._driver_ramp(5.), 29.06, override_step=False), [])


if __name__ == "__main__":
  unittest.main()
