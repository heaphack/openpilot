import unittest
from itertools import pairwise
from unittest.mock import patch

from opendbc.car import Bus, gen_empty_fingerprint, isotp_parallel_query, structs, xcp
from opendbc.car.can_definitions import CanData
from opendbc.car.gm import disable_ascm_lka_acc as ascm, interface
from opendbc.car.gm.interface import CarInterface
from opendbc.car.gm.radar_interface import RADAR_HEADER_MSG
from opendbc.car.gm.values import CAR, CanBus, GMFlags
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


class FakeAscm:
  """Answers as measured on a real one. Also the clock: time passes in can_recv and sleep"""
  def __init__(self, period=0.01):
    self.period = period
    self.now = 70.
    self.rx: list[CanData] = []  # to be received by openpilot
    self.sent: list[CanData] = []
    self.bus: list[tuple[float, CanData]] = []  # everything on the car's buses
    self.cruise_state = 0
    self.aeb = lambda t: False
    self.stored = {0x400093E8: 0, 0x400093EC: 0xDC, 0x400093ED: 0xBA}
    self.xcp_at = 0.5  # when the second processor's opens
    self.fail = None  # address of a write to reject, or "window" or "second processor" to not open XCP
    self.restarts = -1
    self.start()
    self.sleep(30.)

  def start(self):
    self.last_msgs = {msg for msg in MSGS if self.restarts >= 0 and self.sends(msg)}
    self.started = self.now
    self.restarts += 1
    self.xcp_open = {0: self.fail != "window", 2: False}
    self.mta = 0
    self.mem = {**self.stored, **dict(ALLOWED.values()), **dict.fromkeys(ALLOWED, 0), 0x40002818: 1, 0x4000953C: 1, 0x400063C4: 0}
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
    if uptime > 0.332 and self.mem[0x40002818]:
      self.mem.update({0x40002818: 0, 0x400093E8: self.stored[0x400093E8]})
      self.xcp_open[0] = False
    if self.xcp_at < uptime < self.xcp_at + 0.01 and self.mem[0x400093E8] == 0xA5 and self.fail != "second processor":
      self.xcp_open[2] = True
    if 0.63 < uptime < 0.632 or 8. < uptime < 8.002:
      self.enable_allowed()
    if uptime > 0.1:
      self.seen |= {msg for msg in MSGS if self.sends(msg)}

    ms = round(self.now * 1000)
    if ms % 20 == 0 and (uptime > 0.72 or uptime < 0.02):
      self.send(0x306, bytes(8), CanBus.OBSTACLE)
    counter = ms // 40 % 4
    dats = {0x180: [ms // 100 % 4 << 4], 0x2CB: [counter << 6], 0x2CD: [counter << 6], 0x315: [0, 0, 0, 0, counter],
            0x320: [counter << 5 | 8 * self.aeb(self.now - 100.)], 0x321: [0x10, 0, 0, 0, counter], 0x325: [0, 0, counter << 6]}
    for bus, addr in MSGS:
      period, offset = (100, 0) if addr in (0x180, 0x409, 0x40A, 0x510) else (40, 10 * (bus == CanBus.CHASSIS))
      if ms % period == offset and self.sends((bus, addr)):
        self.send(addr, bytes(dats.get(addr, [])).ljust(LENGTHS[addr], b"\x00"), bus)

  def send(self, addr, dat, bus):
    self.rx.append(CanData(addr, dat, bus))
    self.bus.append((self.now, CanData(addr, dat, bus)))

  def sends(self, msg):
    addr, bit = MSGS[msg]
    uptime = self.now - self.started
    if uptime < (0.02 if msg[0] == CanBus.CHASSIS else 0.01):  # it still sends after its reply
      return msg in self.last_msgs
    return uptime > 0.64 and bool(self.mem[addr] & bit)

  @property
  def stock(self):
    return all(self.sends(msg) for msg in MSGS) and not any(self.xcp_open.values())

  def can_recv(self, wait_for_one=False):
    if wait_for_one:
      self.sleep(self.period - 1e-6)
      self.rx.append(CanData(0x1C4, bytes([0, self.cruise_state << 5] + [0] * 6), 0))
    msgs, self.rx = self.rx, []
    return [msgs]

  def can_send(self, msgs):
    for addr, dat, bus in msgs:
      self.sent.append(CanData(addr, dat, bus))
      self.bus.append((self.now, CanData(addr, dat, bus)))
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
    return [2, 0xEE, 3]

  def xcp(self, bus, dat):
    if self.now - self.started < 0.184 or not self.xcp_open[bus]:
      return None
    if dat[0] == 0xFF:
      return bytes.fromhex("ff05c10800080101")
    if dat[0] == 0xF6:
      self.mta = int.from_bytes(dat[4:8], "big")
    elif dat[0] == 0xF4:
      addr = int.from_bytes(dat[4:8], "big")
      return [0xFF] + [self.mem[addr + i] for i in range(dat[1])]
    else:
      assert dat[0] == 0xF0
      if self.fail == self.mta:
        self.fail = None
        return [0xFE, 0x24]
      self.mem.update({self.mta + i: b for i, b in enumerate(dat[2:2 + dat[1]])})
      if self.mta in (0x4000953C, 0x400063C4):
        self.xcp_open[bus] = False
        return None
    return [0xFF]

  def monotonic_ns(self):
    return int(self.now * 1e9)

  def run(self, f):
    with patch.object(ascm, "time", self), patch.object(xcp, "time", self), patch.object(isotp_parallel_query, "time", self), \
         patch.object(interface, "time", self):
      return f(self.can_recv, self.can_send)


class TestDisableAscmLkaAcc(unittest.TestCase):
  @parameterized("period", [0.001, 0.005, 0.01, 0.015, 0.02])
  def test_disable(self, period):
    car = FakeAscm(period)
    assert car.run(ascm.disable_ascm_lka_acc)
    car.sleep(0.1)
    for _ in range(2):
      assert {msg for msg in MSGS if not car.sends(msg)} == STOPPED_MSGS
      assert not any(car.xcp_open.values()) and car.mem[0x400093E8] == 0
      car.sleep(10.)
    assert car.restarts == 1
    assert car.seen == set(MSGS) - STOPPED_MSGS

  @parameterized("xcp_at", [0.55 + 0.005 * i for i in range(30)])
  def test_late(self, xcp_at):
    # it starts sending 0x315 before, or while, that's stopped
    car = FakeAscm()
    car.xcp_at = xcp_at
    assert car.run(ascm.disable_ascm_lka_acc)
    car.sleep(0.1)
    for _ in range(2):
      assert {msg for msg in MSGS if not car.sends(msg)} == STOPPED_MSGS
      car.sleep(10.)

  @parameterized("cruise_state, aeb", [(1, lambda t: False), (4, lambda t: False), (0, lambda t: True), (0, lambda t: t > 0.28)])
  def test_stock_active(self, cruise_state, aeb):
    car = FakeAscm()
    car.cruise_state, car.aeb = cruise_state, aeb
    assert not car.run(ascm.disable_ascm_lka_acc)
    assert {msg.address for msg in car.sent} == {0x409}

  def test_already_disabled(self):
    # openpilot restarted, and ACC is faulted because nothing sent the ASCM's messages in the meantime
    car = FakeAscm()
    assert car.run(ascm.disable_ascm_lka_acc)
    car.sleep(10.)
    car.cruise_state = 3
    assert car.run(ascm.disable_ascm_lka_acc)
    car.sleep(0.1)
    assert {msg for msg in MSGS if not car.sends(msg)} == STOPPED_MSGS

  @parameterized("addr", [0x400093E8, 0x400093EC])
  def test_stored_values(self, addr):
    # XCP during a start would now reach the boot loader
    car = FakeAscm()
    car.stored[addr] = 0xA5
    assert not car.run(ascm.disable_ascm_lka_acc)
    assert car.restarts == 0 and not any(msg.address == 0x6F2 for msg in car.sent)

  @parameterized("fail", ["window", "second processor", 0x40002818, 0x400093E8, 0x40009B38, 0x400068A0, 0x4000953C])
  def test_failed(self, fail):
    car = FakeAscm()
    car.fail = fail
    assert not car.run(ascm.disable_ascm_lka_acc)
    car.sleep(1.)
    assert car.restarts == 2 and car.stock

  def test_failed_while_stock_active(self):
    car = FakeAscm()
    car.fail = "window"
    car.aeb = lambda t: t > 1.5
    assert not car.run(ascm.disable_ascm_lka_acc)
    assert car.restarts == 1


class TestAscmConnected(unittest.TestCase):
  def get_interface(self, connected=True, car_fw=CAR_FW):
    fingerprint = gen_empty_fingerprint()
    fingerprint[CanBus.OBSTACLE][RADAR_HEADER_MSG] = 8
    if connected:
      fingerprint[CanBus.CHASSIS][0x320] = 6
    return CarInterface(CarInterface.get_params(CAR.CHEVROLET_VOLT, fingerprint, car_fw, alpha_long=False, is_release=False, docs=False))

  @parameterized("car_fw, dashcam", [(CAR_FW, False), (UNKNOWN_FW, True), ([], True)])
  def test_software(self, car_fw, dashcam):
    assert self.get_interface(car_fw=car_fw).CP.dashcamOnly == dashcam
    assert not self.get_interface(connected=False, car_fw=car_fw).CP.dashcamOnly

  @parameterized("connected", [True, False])
  def test_connected(self, connected):
    CI = self.get_interface(connected)
    assert bool(CI.CP.flags & GMFlags.ASCM_CONNECTED) == connected

    car = FakeAscm()
    car.run(CI.handoff)
    assert car.restarts == connected and bool(car.sent) == connected

    # a connected one feeds the radar
    sent = set()
    for i in range(100):
      now_nanos = car.monotonic_ns() + i * int(1e7)
      CI.update([(now_nanos, [])])
      _, can_sends = CI.apply(structs.CarControl().as_reader(), now_nanos)
      sent |= {(bus, addr) for addr, _, bus in can_sends}
    assert sent == STOPPED_MSGS | (set() if connected else MSGS_TO_RADAR)

  @parameterized("delay", [0.007 * i for i in range(30)])
  def test_handoff(self, delay):
    CI = self.get_interface()
    car = FakeAscm()
    car.sleep(delay)
    car.run(CI.handoff)

    sent = {(msg.src, msg.address) for msg in car.sent}
    assert sent == set(MSGS) | MSGS_TO_RADAR | {(0, 0x24B), (0, 0x6F2), (2, 0x6F2)}

    # no other ECU misses a message, and the counters go on
    counters = {0x180: lambda dat: dat[0] >> 4, 0x2CB: lambda dat: dat[0] >> 6, 0x315: lambda dat: dat[4],
                0x2CD: lambda dat: dat[0] >> 6, 0x320: lambda dat: dat[0] >> 5, 0x321: lambda dat: dat[4], 0x325: lambda dat: dat[2] >> 6}
    max_gaps = {0x180: 0.16, 0x306: 0.11, 0x409: 0.14, 0x40A: 0.14, 0x510: 0.14}
    for bus, addr in [*MSGS, (1, 0x306)]:
      msgs = [(t, msg) for t, msg in car.bus if msg.address == addr and t > 100.]
      gaps = [b - a for (a, _), (b, _) in pairwise([*msgs, (car.now, None)])]
      assert max(gaps) < max_gaps.get(addr, 0.08), (hex(addr), max(gaps))
      if addr in counters:
        # the ASCM's own counters start again
        jumps = [t for (_, a), (t, b) in pairwise(msgs) if (counters[addr](b.dat) - counters[addr](a.dat)) % 4 != 1]
        assert len(jumps) <= ((bus, addr) not in STOPPED_MSGS) and all(t > car.started + 0.6 for t in jumps), (hex(addr), jumps)
      if addr == 0x180:
        assert min(gaps[:-1]) > 0.015

    # the radar faults if openpilot's messages are mixed with the ASCM's
    ascm_back = min(t for t, msg in car.bus if msg.address == 0x306 and not any(msg.dat) and t > car.started + 0.1)
    assert all(t < ascm_back for t, msg in car.bus if (msg.src, msg.address) in MSGS_TO_RADAR and any(msg.dat))

  def test_stock_aeb(self):
    CI = self.get_interface()
    # recorded: inactive, active before it brakes, braking, pause between braking phases
    msgs = (("000000000000", False), ("2d0080007fff", False), ("29009ed4612b", True), ("2000ace0531f", False))
    for i, (dat, stock_aeb) in enumerate(msgs * 20):
      CS = CI.update([(i * int(4e7), [CanData(0x320, bytes.fromhex(dat), CanBus.CHASSIS)])])
      assert CS.stockAeb == stock_aeb
      assert not CI.can_parsers[Bus.cam].bus_timeout

    # openpilot must not go on if the ASCM is gone
    assert CI.update([((i + 13) * int(4e7), [])]).canTimeout

  @parameterized("connected", [True, False])
  def test_restart_at_ignition_off(self, connected):
    CI = self.get_interface(connected)
    car = FakeAscm()
    if connected:
      car.run(CI.handoff)
      car.sleep(1.)
      assert not car.stock

    # recorded: run, then off
    for i, dat in enumerate([None] * 10 + ["a20a00000800007a"] * 10 + ["a00a00000800007a"] * 10):
      CI.update([(i * int(1e8), [CanData(0x1F1, bytes.fromhex(dat), CanBus.POWERTRAIN)] if dat else [])])
      _, can_sends = CI.apply(structs.CarControl().as_reader(), i * int(1e8))
      restarts = [CanData(*msg) for msg in can_sends if msg[0] == ascm.ASCM_ADDR]
      assert len(restarts) == (connected and i == 20)
      car.can_send(restarts)
    car.sleep(1.)
    assert car.stock
