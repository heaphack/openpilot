import unittest
from itertools import pairwise

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.gm import disable_ascm_lka_acc as ascm, gmcan
from opendbc.car.gm.interface import CarInterface
from opendbc.car.gm.radar_interface import RADAR_HEADER_MSG
from opendbc.car.gm.values import CAR, CanBus, GMFlags, GMSafetyFlags
from opendbc.testing import parameterized

# The bit of each message in the bytes of the enabled ones
MSGS = {
  (0, 0x180): (0x40009B2E, 0x08), (0, 0x2CB): (0x40009B2E, 0x04), (0, 0x370): (0x40009B2D, 0x40),
  (0, 0x409): (0x40009B2C, 0x08), (0, 0x40A): (0x40009B2C, 0x04), (2, 0x315): (0x4000689C, 0x10),
  (0, 0x2CD): (0x40009B2E, 0x02), (0, 0x365): (0x40009B2D, 0x80), (0, 0x510): (0x40009B2C, 0x02),
  (2, 0x320): (0x4000689C, 0x08), (2, 0x321): (0x4000689C, 0x04), (2, 0x325): (0x4000689C, 0x02),
}
LENGTHS = {0x180: 4, 0x2CB: 8, 0x370: 6, 0x409: 7, 0x40A: 7, 0x315: 5, 0x2CD: 5, 0x365: 4, 0x510: 4, 0x320: 6, 0x321: 5, 0x325: 8}
STOPPED_MSGS = {(0, 0x180), (0, 0x2CB), (0, 0x370), (0, 0x409), (0, 0x40A), (2, 0x315)}
# The byte of the allowed messages for each byte of the enabled ones, and its stock value
ALLOWED = {0x40009B2C: (0x40009B38, 0x0F), 0x40009B2D: (0x40009B39, 0xC0), 0x40009B2E: (0x40009B3A, 0x0E), 0x4000689C: (0x400068A0, 0x1F)}
MSGS_TO_RADAR = {(1, 0xA1), (1, 0x306), (1, 0x308), (1, 0x310)}
CAR_FW = [structs.CarParams.CarFw(address=ascm.ASCM_ADDR, fwVersion=version) for version in ascm.ASCM_FW]
UNKNOWN_FW = [CAR_FW[0], structs.CarParams.CarFw(address=ascm.ASCM_ADDR, fwVersion=b'\x05\x0f\x1d\x35')]


def get_interface(car_fw=CAR_FW, candidate=CAR.CHEVROLET_VOLT):
  fingerprint = gen_empty_fingerprint()
  fingerprint[CanBus.OBSTACLE][RADAR_HEADER_MSG] = 8
  return CarInterface(CarInterface.get_params(candidate, fingerprint, car_fw, alpha_long=False, is_release=False, docs=False))


class FakeAscm:
  """Answers as measured on a real one. Also the clock: time passes in can_recv and sleep"""
  def __init__(self, period=0.01):
    self.period = period
    self.now = 99.
    self.rx: list[CanData] = []  # to be received by openpilot
    self.sent: list[CanData] = []
    self.bus: list[tuple[float, CanData, bool]] = []  # everything on the car's buses, and if it's from openpilot
    self.ignition = True
    self.cruise_state = 0
    self.settings = bytes.fromhex("80423000")
    self.stored = {0x400093E8: 0, 0x400093EC: 0xDC, 0x400093ED: 0xBA}
    self.xcp_at = 0.45  # when the second processor's opens
    self.back_at = 0.595  # when it sends again, 0.595 to 0.626 in the car
    self.fail = None  # address of a write to reject, or "window" or "second processor" to not open XCP
    self.restarts = -1
    self.start()
    self.sleep(1.)

  def start(self):
    self.last_msgs = {msg for msg in MSGS if self.restarts >= 0 and self.sends(msg)}
    self.started = self.now
    self.restarts += 1
    self.replied = self.restarts == 0
    self.xcp_open = {0: self.fail != "window", 2: False}
    self.passed_on = 0  # XCP setting the second processor got from the first
    self.mta = {}
    self.mem = {**self.stored, **dict(ALLOWED.values()), **dict.fromkeys(ALLOWED, 0), 0x40002818: 1}
    self.seen = set()

  def enable_allowed(self):
    self.mem.update({enabled: self.mem[allowed] for enabled, (allowed, _) in ALLOWED.items()})

  def monotonic(self):
    return self.now

  time = monotonic

  def sleep(self, seconds):
    end = self.now + seconds
    while self.now < end:
      self.step()

  def step(self):
    self.now += 0.001
    uptime = self.now - self.started
    if uptime > 0.015 and not self.replied:
      if self.fail != "reply":
        self.rx.append(CanData(0x64B, b"\x02\xee\x03\xaa\xaa\xaa\xaa\xaa", 0))
      self.replied = True
    if uptime > 0.332 and self.mem[0x40002818]:
      self.mem.update({0x40002818: 0, 0x400093E8: self.stored[0x400093E8]})
      self.xcp_open[0] = False
    if self.xcp_at < uptime < self.xcp_at + 0.12 and self.mem[0x400093E8] != self.passed_on:
      self.passed_on = self.mem[0x400093E8]
      self.xcp_open[2] = self.passed_on == 0xA5 and self.fail != "second processor"
    if self.back_at - 0.01 < uptime < self.back_at - 0.008 or 8. < uptime < 8.002:
      self.enable_allowed()
    if uptime > 0.1:
      self.seen |= {msg for msg in MSGS if self.sends(msg)}

    ms = round(self.now * 1000)
    if ms % 20 == 0 and (uptime > self.back_at + 0.1 or uptime < 0.02):
      self.send(0x306, bytes(8), CanBus.OBSTACLE)
    counter = ms // 40 % 4
    dats = {0x180: [ms // 100 % 4 << 4], 0x2CB: [counter << 6], 0x2CD: [counter << 6], 0x315: [0, 0, 0, 0, counter],
            0x320: [counter << 5], 0x321: [0x10, 0, 0, 0, counter], 0x325: [0, 0, counter << 6], 0x365: self.settings}
    for bus, addr in MSGS:
      period, offset = (100, 0) if addr in (0x180, 0x409, 0x40A, 0x510) else (40, 10 * (bus == CanBus.CHASSIS))
      if ms % period == offset and self.sends((bus, addr)):
        self.send(addr, bytes(dats.get(addr, [])).ljust(LENGTHS[addr], b"\x00"), bus)

  def send(self, addr, dat, bus):
    self.rx.append(CanData(addr, dat, bus))
    self.bus.append((self.now, CanData(addr, dat, bus), False))

  def sends(self, msg):
    addr, bit = MSGS[msg]
    uptime = self.now - self.started
    if uptime < (0.02 if msg[0] == CanBus.CHASSIS else 0.01):  # it still sends after its reply
      return msg in self.last_msgs
    return uptime > self.back_at and bool(self.mem[addr] & bit)

  @property
  def stock(self):
    return all(self.sends(msg) for msg in MSGS)

  def can_recv(self, wait_for_one=False):
    if wait_for_one:
      self.sleep(self.period - 1e-6)
      self.rx.append(CanData(0x1C4, bytes([0, self.cruise_state << 5] + [0] * 6), 0))
      self.rx.append(CanData(0x1F1, bytes.fromhex("a20a00000800007a" if self.ignition else "a00a00000800007a"), 0))
    msgs, self.rx = self.rx, []
    return [msgs]

  def can_send(self, msgs):
    for addr, dat, bus in msgs:
      self.sent.append(CanData(addr, dat, bus))
      self.bus.append((self.now, CanData(addr, dat, bus), True))
      self.rx.append(CanData(addr, dat, bus + 128))
      if addr not in (0x24B, 0x6F2):
        continue
      self.step()
      answer = self.diag(dat) if addr == 0x24B else self.xcp(bus, dat)
      if answer is not None:
        self.rx.append(CanData(addr + (0x400 if addr == 0x24B else 1), bytes(answer).ljust(8, b"\xaa"), bus))

  def diag(self, dat):
    if self.now - self.started < 0.7:
      return None
    if dat[:3] == b"\x02\x1a\x40":
      return [3, 0x5A, 0x40, self.stored[0x400093E8]]
    if dat == bytes.fromhex("0723400093ec0002"):
      return bytes.fromhex("0763400093ec") + bytes([self.stored[0x400093EC], self.stored[0x400093ED]])
    assert dat[:4] == b"\x03\xae\x03\x02", dat.hex()
    self.start()
    return None

  def xcp(self, bus, dat):
    if self.now - self.started < 0.184 or not self.xcp_open[bus]:
      return None
    if dat[0] == 0xFF:
      return bytes.fromhex("ff05c10800080101")
    if dat[0] == 0xF6:
      self.mta[bus] = int.from_bytes(dat[4:8], "big")
    elif dat[0] == 0xF4:
      addr = int.from_bytes(dat[4:8], "big")
      return [0xFF] + [self.mem[addr + i] for i in range(dat[1])]
    else:
      assert dat[0] == 0xF0
      if self.fail == self.mta[bus]:
        self.fail = None
        return [0xFE, 0x24]
      self.mem.update({self.mta[bus] + i: b for i, b in enumerate(dat[2:2 + dat[1]])})
    return [0xFF]

  def monotonic_ns(self):
    return int(self.now * 1e9)

  def run(self):
    """If openpilot takes over"""
    return not self.drive(get_interface(), 4.).carNotReady

  def drive(self, CI, seconds, active=False):
    CC = structs.CarControl(enabled=active, latActive=active, longActive=active).as_reader()
    end = self.now + seconds
    while self.now < end:
      CS = CI.update([(self.monotonic_ns(), msgs) for msgs in self.can_recv(wait_for_one=True)])
      self.can_send(CI.apply(CC, self.monotonic_ns())[1])
    return CS


class TestDisableAscmLkaAcc(unittest.TestCase):
  @parameterized("period", [0.01, 0.015, 0.02])
  def test_disable(self, period):
    car = FakeAscm(period)
    assert car.run()
    car.sleep(0.1)
    for _ in range(2):
      assert {msg for msg in MSGS if not car.sends(msg)} == STOPPED_MSGS
      assert all(car.xcp_open.values())
      car.sleep(10.)
    assert car.restarts == 1
    assert car.seen == set(MSGS) - STOPPED_MSGS

  @parameterized("xcp_at", [0.5 + 0.005 * i for i in range(30)])
  def test_late(self, xcp_at):
    # openpilot gives up if it could already be sending 0x315
    car = FakeAscm()
    car.xcp_at = xcp_at
    disabled = car.run()
    assert disabled or xcp_at > 0.52
    assert not disabled or xcp_at < 0.58
    car.sleep(0.1)
    for _ in range(2):
      assert {msg for msg in MSGS if not car.sends(msg)} == (STOPPED_MSGS if disabled else set())
      car.sleep(10.)
    assert disabled or car.stock

  @parameterized("cruise_state", [1, 4])
  def test_stock_acc_active(self, cruise_state):
    car = FakeAscm()
    car.cruise_state = cruise_state
    assert not car.run()
    assert car.restarts == 0

  @parameterized("cruise_state", [1, 4])
  def test_stock_acc_with_brake_fault(self, cruise_state):
    car, CI = FakeAscm(), get_interface()
    car.drive(CI, 0.1)
    car.cruise_state = cruise_state
    car.rx.append(CanData(0x232, bytes.fromhex("0000000000400000"), CanBus.POWERTRAIN))  # FrictionBrakeUnavailable
    state = car.drive(CI, 1.)
    assert state.accFaulted and state.cruiseState.enabled
    assert car.restarts == 0

  def test_already_disabled(self):
    # openpilot restarted, and ACC is faulted because nothing sent the ASCM's messages in the meantime
    car = FakeAscm()
    assert car.run()
    car.sleep(10.)
    car.cruise_state = 3
    assert car.run()
    car.sleep(0.1)
    assert {msg for msg in MSGS if not car.sends(msg)} == STOPPED_MSGS
    assert car.restarts == 1

  @parameterized("addr", [0x400093E8, 0x400093EC])
  def test_stored_values(self, addr):
    # XCP during a start would now reach the boot loader
    car = FakeAscm()
    car.stored[addr] = 0xA5
    assert not car.run()
    assert car.restarts == 0 and not any(msg.address == 0x6F2 for msg in car.sent)

  @parameterized("fail", ["window", "second processor", 0x40002818, 0x400093E8, 0x40009B38, 0x400068A0])
  def test_failed(self, fail):
    car = FakeAscm()
    car.fail = fail
    assert not car.run()
    car.sleep(1.)
    assert car.restarts == 2 and car.stock


class TestAscmConnected(unittest.TestCase):
  @parameterized("car_fw, supported", [(CAR_FW, True), (UNKNOWN_FW, False), ([], False)])
  def test_software(self, car_fw, supported):
    CP = get_interface(car_fw).CP
    assert bool(CP.flags & GMFlags.DISABLE_ASCM_LKA_ACC) == supported
    assert bool(CP.safetyConfigs[0].safetyParam & GMSafetyFlags.DISABLE_ASCM_LKA_ACC) == supported
    assert not get_interface(car_fw, CAR.GMC_ACADIA).CP.flags & GMFlags.DISABLE_ASCM_LKA_ACC

  def test_ready_only_during_normal_control(self):
    car, CI = FakeAscm(), get_interface()
    for _ in range(200):
      state = car.drive(CI, car.period, active=True)
      if not state.carNotReady:
        break
    assert not state.carNotReady
    assert any(msg.address == 0x2CB and msg.dat[0] & 1 for msg in car.sent)

    car.ignition = False
    assert car.drive(CI, 2 * car.period).carNotReady

  @parameterized("connected", [True, False])
  def test_can_valid(self, connected):
    # openpilot's CAN checks don't expect any of the ASCM's messages. They stop or pause, or it's unplugged
    car, CI = FakeAscm(), get_interface(CAR_FW if connected else [])
    assert not car.drive(CI, 4.).carNotReady
    expected = {(parser.bus, addr) for parser in CI.can_parsers.values() for addr, state in parser.message_states.items() if not state.ignore_alive}
    assert expected and not expected & set(MSGS)

  @parameterized("connected", [True, False])
  def test_connected(self, connected):
    CI = get_interface(CAR_FW if connected else [])
    assert bool(CI.CP.flags & GMFlags.DISABLE_ASCM_LKA_ACC) == connected

    car = FakeAscm()
    assert car.drive(CI, 0.1).carNotReady == connected
    assert not car.drive(CI, 2.4).carNotReady
    assert car.restarts == connected

    # a connected one feeds the radar
    car.sent.clear()
    car.drive(CI, 5.)
    assert {(msg.src, msg.address) for msg in car.sent} == STOPPED_MSGS | (set() if connected else MSGS_TO_RADAR)

  def check_gaps(self, car, start):
    # no gap is too long for another ECU
    max_gaps = {0x180: 0.2, 0x2CB: 0.13, 0x306: 0.11, 0x315: 0.13, 0x370: 0.13, 0x409: 1.2, 0x40A: 1.2, 0x510: 0.14}
    for bus, addr in [*MSGS, (1, 0x306)]:
      times = [t for t, msg, _ in car.bus if (msg.src, msg.address) == (bus, addr) and t > start]
      gaps = [b - a for a, b in pairwise([*times, car.now])]
      assert max(gaps) < max_gaps.get(addr, 0.09), (hex(addr), max(gaps))
      assert addr != 0x180 or min(gaps[:-1]) > 0.015

  def check_fill_in(self, car, stopped_msgs):
    self.check_gaps(car, car.started - 0.5)

    # the ASCM still sends for 20 ms after its reply
    assert not any(ours and (msg.src, msg.address) in MSGS and car.started < t < car.started + 0.035 for t, msg, ours in car.bus)

    counters = {0x180: lambda dat: dat[0] >> 4, 0x2CB: lambda dat: dat[0] >> 6, 0x306: lambda dat: dat[0] >> 6, 0x315: lambda dat: dat[4],
                0x2CD: lambda dat: dat[0] >> 6, 0x320: lambda dat: dat[0] >> 5, 0x321: lambda dat: dat[4], 0x325: lambda dat: dat[2] >> 6}
    for bus, addr in [*MSGS, (1, 0x306)]:
      msgs = [(t, msg, ours) for t, msg, ours in car.bus if (msg.src, msg.address) == (bus, addr) and t > car.started - 0.5]
      if addr in counters:
        sent = [counters[addr](msg.dat) % 4 for t, msg, ours in msgs if ours and t > car.started]
        assert all((b - a) % 4 == 1 for a, b in pairwise(sent)), (hex(addr), sent)
        assert sent[-1] == 0 or (bus, addr) in stopped_msgs, hex(addr)  # the ASCM starts with 1
      if addr == 0x180:
        assert min(t for t, _, ours in msgs if ours and t > car.started) > car.started + 0.05
      if (bus, addr) not in stopped_msgs:
        # the radar faults if openpilot's messages are mixed with the ASCM's, others would see the counters jump
        ascm_back = min(t for t, _, ours in msgs if not ours and t > car.started + 0.1)
        assert all(t < ascm_back for t, _, ours in msgs if ours), hex(addr)

  def test_keeps_settings(self):
    car, CI = FakeAscm(), get_interface()
    car.settings = bytes.fromhex("80222000")  # forward collision alert only, go notifier off
    assert not car.drive(CI, 4.).carNotReady
    sent = [msg.dat for msg in car.sent if msg.address == 0x365]
    assert len(sent) == 14 and set(sent) == {car.settings}

  def test_inactive_msgs(self):
    # recorded from a 2017 Volt's ASCM right after a restart at 30 m/s
    CC = get_interface().CC
    settings = {"ForwardCollisionSettingAvailable": 1, "ForwardCollisionSetting": 3, "GoNotifierSettingAvailable": 1, "GoNotifierSetting": 2}
    msgs = [*gmcan.create_ascm_status(CC.packer_pt, CanBus.POWERTRAIN, settings),
            gmcan.create_aeb_torque_reduction_request(CC.packer_pt, CanBus.POWERTRAIN, 0, 1, False),
            *gmcan.create_inactive_aeb_commands(CC.packer_ch, CanBus.CHASSIS, 1)]
    assert [(bus, addr, dat.hex()) for addr, dat, bus in msgs] == [
      (0, 0x365, "80423000"), (0, 0x510, "00000000"), (0, 0x2CD, "402c03d3fc"),
      (2, 0x320, "20000000ffff"), (2, 0x321, "1000efff01"), (2, 0x325, "000040000001ffff")]

  def test_aeb_torque_reduction_request(self):
    packer = get_interface().CC.packer_pt
    recorded = gmcan.create_aeb_torque_reduction_request(packer, CanBus.POWERTRAIN, 190, 1, False)
    assert recorded == (0x2CD, bytes.fromhex("402c62d39d"), 0)
    active = gmcan.create_aeb_torque_reduction_request(packer, CanBus.POWERTRAIN, -650, 2, True)
    assert active == (0x2CD, bytes.fromhex("80aabe5540"), 0)

  @parameterized("delay", [0.007 * i for i in range(30)])
  def test_fill_in(self, delay):
    CI = get_interface()
    car = FakeAscm()
    car.sleep(delay)
    car.drive(CI, 2.)

    sent = {(msg.src, msg.address) for msg in car.sent}
    assert sent == set(MSGS) | MSGS_TO_RADAR | {(0, 0x24B), (0, 0x6F2), (2, 0x6F2)}
    assert {msg.dat[1:3].hex() for msg in car.sent if msg.address == 0x2CD} == {"2c03"}  # inactive, 0 Nm

    self.check_fill_in(car, STOPPED_MSGS)

  @parameterized("delay", [0.007 * i for i in range(30)])
  def test_ignition_off(self, delay):
    CI = get_interface()
    car = FakeAscm()
    car.drive(CI, 1.5)
    assert not car.drive(CI, 5. + delay, active=True).carNotReady
    assert not car.stock

    # it's stock again without a restart, even if the car is soon turned back on
    car.ignition = False
    off = car.now
    car.drive(CI, 0.5, active=True)
    car.ignition = True
    car.drive(CI, 5., active=True)
    assert car.restarts == 1 and car.stock
    self.check_gaps(car, off - 0.5)
    for msg_id in STOPPED_MSGS:
      ascm_back = min(t for t, msg, ours in car.bus if not ours and (msg.src, msg.address) == msg_id and t > off)
      assert not any(ours and (msg.src, msg.address) == msg_id and t > off + 0.02 for t, msg, ours in car.bus)
      assert ascm_back < off + (1.1 if msg_id[1] in (0x409, 0x40A) else 0.2)

  @parameterized("delay", [0.007 * i for i in range(30)])
  def test_car_soon_on_again(self, delay):
    car = FakeAscm()
    CI = get_interface()
    car.drive(CI, 2.)
    car.ignition = False
    car.drive(CI, 0.85)
    car.sleep(5. + delay)
    assert car.stock

    # not restarted, so the settings the driver has changed aren't lost
    car.ignition = True
    car.sent.clear()
    on = car.now
    assert not car.drive(get_interface(), 5.).carNotReady
    assert car.restarts == 1
    assert {msg for msg in MSGS if not car.sends(msg)} == STOPPED_MSGS
    assert {(msg.src, msg.address) for msg in car.sent} == STOPPED_MSGS | {(0, 0x24B), (0, 0x6F2), (2, 0x6F2)}
    self.check_gaps(car, on - 0.5)
    for msg_id in STOPPED_MSGS:
      times = {ours: [t for t, msg, o in car.bus if o == ours and (msg.src, msg.address) == msg_id and t > on] for ours in (True, False)}
      assert min(times[True]) > max(times[False])
    steer_counters = [msg.dat[0] >> 4 for t, msg, _ in car.bus if (msg.src, msg.address) == (0, 0x180) and t > on]
    assert all((b - a) % 4 == 1 for a, b in pairwise(steer_counters)), steer_counters

  @parameterized("fail", [0, 2, 0x40009B38, 0x40009B2C, 0x400068A0, 0x4000689C])
  def test_car_soon_on_again_failed(self, fail):
    # XCP is no longer open on a bus, or rejects a write
    car = FakeAscm()
    CI = get_interface()
    car.drive(CI, 2.)
    car.ignition = False
    car.drive(CI, 0.85)
    car.sleep(5.)
    car.ignition = True
    if fail in car.xcp_open:
      car.xcp_open[fail] = False
    else:
      car.fail = fail
    on = car.now
    assert not car.drive(get_interface(), 5.).carNotReady
    assert car.restarts == 2
    assert {msg for msg in MSGS if not car.sends(msg)} == STOPPED_MSGS
    self.check_gaps(car, on - 0.5)

  @parameterized("fail", [0, 2, 0x40009B38, 0x40009B2C, 0x400068A0, 0x4000689C])
  def test_ignition_off_failed(self, fail):
    # XCP is no longer open on a bus, or rejects a write
    CI = get_interface()
    car = FakeAscm()
    car.drive(CI, 5.)
    closed = fail in car.xcp_open
    if closed:
      car.xcp_open[fail] = False
    else:
      car.fail = fail
    car.ignition = False
    off = car.now
    car.drive(CI, 5.)
    assert car.restarts == 2 and car.stock
    if closed:
      self.check_fill_in(car, set())
    assert not any(ours and t > off + 0.8 for t, msg, ours in car.bus)  # before panda stops allowing it

  @parameterized("off_at", [0.05 * i for i in range(1, 36)])
  def test_ignition_off_while_disabling(self, off_at):
    CI = get_interface()
    car = FakeAscm()
    car.drive(CI, off_at)
    car.ignition = False
    off = car.now
    car.drive(CI, 2.)
    assert car.stock
    # before panda stops allowing it
    assert not any(ours and msg.address == ascm.ASCM_ADDR for t, msg, ours in car.bus if t > off + 0.8)

  def test_ignition_off_not_connected(self):
    CI = get_interface([])
    car = FakeAscm()
    car.drive(CI, 1.)
    car.ignition = False
    car.drive(CI, 1.)
    assert not any(msg.address == ascm.ASCM_ADDR for msg in car.sent)

  @parameterized("acc_on", [0.02 * i for i in range(1, 26)])
  def test_stock_acc_turned_on(self, acc_on):
    CI = get_interface()
    car = FakeAscm()
    car.drive(CI, acc_on)
    car.cruise_state = 1
    assert car.drive(CI, 3.5).carNotReady
    assert car.restarts == 0 and {msg.address for msg in car.sent} == {ascm.ASCM_ADDR}

  def test_no_reply(self):
    CI = get_interface()
    car = FakeAscm()
    car.fail = "reply"
    assert car.drive(CI, 3.5).carNotReady
    assert car.stock and {msg.address for msg in car.sent} == {ascm.ASCM_ADDR, 0x6F2}

  @parameterized("fail", ["window", 0x40002818, 0x40009B38])
  def test_nothing_beside_after_failure(self, fail):
    # nothing is sent beside the stock ASCM, the EPS faults if two 0x180 are too close
    CI = get_interface()
    car = FakeAscm()
    car.fail = fail
    assert car.drive(CI, 3.5).carNotReady
    assert car.restarts == 2 and car.stock
    assert not any(ours and t > car.started + 0.7 for t, _, ours in car.bus)
    times = {ours: [t for t, msg, o in car.bus if msg.address == 0x180 and o == ours] for ours in (True, False)}
    assert min(abs(a - b) for a in times[True] for b in times[False]) > 0.015
