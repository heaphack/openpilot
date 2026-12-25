#!/usr/bin/env python3
import unittest
from collections.abc import Callable

from opendbc.car.gm.values import GMSafetyFlags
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

  RELAY_MALFUNCTION_ADDRS = {0: (0x180, 0x2CB), 2: (0x184,)}  # ASCMLKASteeringCmd, ASCMGasRegenCmd, PSCMStatus

  MAX_POSSIBLE_BRAKE = 2 ** 12
  MAX_BRAKE = 400

  MAX_POSSIBLE_GAS = 4000  # reasonably excessive limits, not signal max
  MIN_POSSIBLE_GAS = -4000

  PCM_CRUISE = False  # openpilot can control the PCM state if longitudinal

  BRAKE_BUS: int
  packer_chassis: CANPackerSafety
  _button_msg: Callable[..., libsafety_py.CANPacket]

  def _send_brake_msg(self, brake):
    values = {"FrictionBrakeCmd": -brake}
    return self.packer_chassis.make_can_msg_safety("EBCMFrictionBrakeCmd", self.BRAKE_BUS, values)

  def _send_gas_msg(self, gas):
    values = {"GasRegenCmd": gas}
    return self.packer.make_can_msg_safety("ASCMGasRegenCmd", 0, values)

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
             [0x2CD, 0], [0x365, 0], [0x510, 0], [0x320, 2], [0x321, 2], [0x325, 2]]  # ASCM handoff
  FWD_BLACKLISTED_ADDRS: dict[int, list[int]] = {}
  RELAY_MALFUNCTION_ADDRS = {0: (0x180, 0x2CB)}  # ASCMLKASteeringCmd, ASCMGasRegenCmd
  FWD_BUS_LOOKUP: dict[int, int] = {}
  BRAKE_BUS = 2

  MAX_GAS = 1018
  MIN_GAS = -650  # maximum regen
  INACTIVE_GAS = -650

  @property
  def SAFETY_PARAM(self):
    return self.EXTRA_SAFETY_PARAM

  def test_ascm_handoff(self):
    restart, read, xcp = b"\x03\xae\x03\x02\x00\x00\x00\x00", b"\x02\x1a\x40\x00\x00\x00\x00\x00", b"\xff" + bytes(7)
    idle = [self._torque_cmd_msg(0, steer_req=0), self._send_brake_msg(0), self._send_gas_msg(self.INACTIVE_GAS)]

    def allowed():
      return (self._tx(common.make_msg(0, 0x24B, dat=read)), self._tx(common.make_msg(0, 0x6F2, dat=xcp)),
              self._tx(common.make_msg(2, 0x6F2, dat=xcp)), all(self._tx(msg) for msg in idle), any(self._tx(msg) for msg in idle))

    # not connected
    self.assertFalse(self._tx(common.make_msg(0, 0x24B, dat=restart)))
    self.assertEqual(allowed(), (False, False, False, True, True))

    # nothing beside its messages, until it's restarted
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM | GMSafetyFlags.ASCM_CONNECTED)
    self.assertEqual(allowed(), (True, False, False, False, False))
    self.assertTrue(self._tx(common.make_msg(0, 0x24B, dat=restart)))
    self.assertEqual(allowed(), (True, True, True, True, True))

    # only the restart after the first seconds
    for _ in range(3):
      self.safety.safety_tick()
    self.assertEqual(allowed(), (False, False, False, True, True))
    self.assertTrue(self._tx(common.make_msg(0, 0x24B, dat=restart)))
    self.assertEqual(allowed(), (False, False, False, True, True))
    for i in range(64):
      dat = (int.from_bytes(restart, "big") ^ 1 << i).to_bytes(8, "big")
      self.assertFalse(self._tx(common.make_msg(0, 0x24B, dat=dat)))

    # it was already restarted if panda's safety mode is set again during a drive
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM | GMSafetyFlags.ASCM_CONNECTED)
    for sending in (False, True):
      for _ in range(3):
        self.assertEqual(allowed()[3:], (False, False))
        self.safety.safety_tick()
        if sending:
          self._rx(common.make_msg(0, 0x180, 4))
      self.assertEqual(allowed()[3:], (not sending, not sending))
      self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM | GMSafetyFlags.ASCM_CONNECTED)

  def test_ascm_handoff_msgs(self):
    # inactive as recorded, and active
    msgs = {
      (0x320, 2): (("000000000000", "20000000ffff", "40000000fffe", "60000000fffd"), ("2d0080007fff", "29009ed4612b", "2000ace0531f")),
      (0x321, 2): (("1000f00000", "1000efff01", "1000effe02", "1000effd03"), ("9f9c606400", "a000600000")),
      (0x325, 2): (("0000000000000000", "000040000001ffff", "000080000001fffe", "0000c0000001fffd"), ("0100000000000000", "0000200000000000")),
      (0x2CD, 0): (("002c03d3fd", "402c03d3fc", "802e00d1fe", "c02a3bd5c2"), ("00aabe5542",)),
      (0x365, 0): (("80423000",), ()),
      (0x510, 0): (("00000000", "00011314"), ()),
    }

    def tx(active):
      return {self._tx(common.make_msg(bus, addr, dat=bytes.fromhex(dat))) for (addr, bus), dats in msgs.items() for dat in dats[active]}

    restart = common.make_msg(0, 0x24B, dat=b"\x03\xae\x03\x02\x00\x00\x00\x00")
    for connected in (False, True):
      self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM | GMSafetyFlags.ASCM_CONNECTED * connected)
      self.safety.set_timer(int(1e6))
      self.assertEqual(tx(False) | tx(True), {False})
      self.assertEqual(self._tx(restart), connected)
      self.assertEqual((tx(False), tx(True)), ({connected}, {False}))

    # no AEBCmd beside the ASCM's, which come every 40 ms
    aeb_cmd = common.make_msg(2, 0x320, dat=bytes(6))
    for ms in range(1000, 1600):
      self.safety.set_timer(ms * 1000)
      if ms % 40 == 0 and ms < 1500:
        self._rx(aeb_cmd)
      self.assertEqual(self._tx(aeb_cmd), ms > 1480 + 50)

    # only in the first seconds
    for _ in range(3):
      self.assertEqual(tx(False), {True})
      self.safety.safety_tick()
    self.assertEqual(tx(False) | tx(True), {False})

  def test_ascm_connected_rx(self):
    # controls are only allowed while the ASCM sends AEBCmd
    for connected in (False, True):
      self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM | GMSafetyFlags.ASCM_CONNECTED * connected)
      rx_checks = [m for _, m, _ in self._rx_check_builders()]
      self.assertEqual((0x320, 2) in {(m.addr, m.bus) for m in rx_checks}, connected)
      for sending in (True, False):
        self.safety.set_timer(int(1e6) if sending else int(3e6))
        for m in rx_checks:
          if sending or m.addr != 0x320:
            self._rx(common.make_msg(m.bus, m.addr, m.len))
        self.safety.set_controls_allowed(True)
        self.safety.safety_tick()
        self.assertEqual(self.safety.get_controls_allowed(), sending or not connected)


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

  def test_waits_for_ascm_restart(self):
    reply = common.make_msg(0, 0x64B, dat=b"\x02\xee\x03\xaa\xaa\xaa\xaa\xaa")
    self.safety.set_safety_hooks(CarParams.SafetyModel.gm, GMSafetyFlags.ASCM_CONNECTED)
    self.safety.init_tests()

    # a reply while the car is on changes nothing
    self.assertTrue(self._send(self._on, 0))
    self.assertTrue(self._ignition(reply, read=False))

    # stays on until the reply, but the timeout keeps running
    for _ in range(10):
      self.assertTrue(self._send(self._off, 0, read=False))
    self.assertTrue(self._ignition(common.make_msg(0, 0x64B, dat=b"\x03\x7f\xae\x78\xaa\xaa\xaa\xaa"), read=False))
    self.assertFalse(self._ignition(reply, read=False))
    self.assertFalse(self._send(self._off, 0))

    # turned back on while waiting
    self.assertTrue(self._send(self._on, 0))
    self.assertTrue(self._send(self._off, 0, read=False))
    self.assertTrue(self._send(self._on, 0))
    self.assertTrue(self._ignition(reply, read=False))

    # only in GM's safety mode
    self.safety.set_safety_hooks(CarParams.SafetyModel.noOutput, GMSafetyFlags.ASCM_CONNECTED)
    self.assertFalse(self._send(self._off, 0))


if __name__ == "__main__":
  unittest.main()
