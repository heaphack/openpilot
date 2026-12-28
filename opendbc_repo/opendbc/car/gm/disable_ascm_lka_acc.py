"""
Disables LKA and ACC in GM's stock driver assistance module (ASCM), so it can stay connected and keep doing AEB.
The brake module (EBCM) takes both the ASCM's AEB and openpilot's ACC commands, and uses the stronger one.

The ASCM has a transmit bit for each message in its RAM, which can be written over XCP, a memory access protocol. XCP is
normally closed, but open for 150 ms during a restart. So openpilot restarts the ASCM and fills in for it until it's back.
It leaves XCP open, to set the bits again when the car is turned off, and to clear them without a restart if the car is soon turned on again.
Only RAM is changed: any restart makes the ASCM stock again.
"""
from collections.abc import Generator
from itertools import zip_longest

from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.carlog import carlog
from opendbc.car.gm import gmcan
from opendbc.car.gm.values import AccState, CanBus
from opendbc.car.xcp import COMMAND_CODE

ASCM_ADDR = 0x24b
# Firmware of the ASCM's two processors; all hardcoded RAM addresses below are specific to these versions
ASCM_FW = {b'\x05\x0f\x1d\x15', b'\x05\x0f\x1d\x34'}

XCP_SETTING_UNREAD = 0x40002818  # cleared once the ASCM has read its stored XCP setting, which is off and closes XCP
XCP_SETTING = 0x400093E8  # its RAM copy of that setting. 0xa5 is on, which also opens the second processor's XCP

# For each processor: addresses of its allowed and its enabled messages, and the bits of its LKA and ACC messages
LKA_ACC_BITS = {
  CanBus.POWERTRAIN: (0x40009B38, 0x40009B2C, b'\x0c\x40\x0c'),  # 0x409, 0x40A, 0x370, 0x180, 0x2CB
  CanBus.CHASSIS: (0x400068A0, 0x4000689C, b'\x10'),  # 0x315
}

CanSendsPerLoop = Generator[list[CanData], None, None]


def disable_ascm_lka_acc(controller, CS) -> Generator[list[CanData] | None, None, None]:
  """One control loop per step. None is for openpilot's normal messages. If it fails or the car is turned off, it makes the ASCM stock again"""
  try:
    # Only with these stored settings. With others, XCP during a restart would hold the ASCM in its boot loader until its power is cut
    yield from request(CS, ASCM_ADDR, b'\x02\x1a\x40', CanBus.POWERTRAIN, b'\x03\x5a\x40\x00', tries=3)
    yield from request(CS, ASCM_ADDR, b'\x07\x23\x40\x00\x93\xec\x00\x02', CanBus.POWERTRAIN, b'\x07\x63\x40\x00\x93\xec\xdc\xba', tries=3)

    # Not while stock ACC is active. It's faulted if openpilot was restarted while driving. panda also switches to GM's safety mode in this time
    for _ in range(50):
      yield []
      if not ignition(CS) or CS.can_parsers[Bus.pt].vl["AcceleratorPedal2"]["CruiseState"] not in (AccState.OFF, AccState.FAULTED):
        carlog.error("ASCM not restarted: car is off or stock ACC is active")
        return

    try:
      # Only restart the ASCM if XCP isn't still open from the last drive: a restart loses the settings the driver has changed,
      # the ASCM saves them when it shuts down, minutes after the car is turned off
      try:
        yield from write_lka_acc_bits(CS, False)
        controller.frame = 8  # sends 0x180 in 20 ms, the EPS faults if it's too close to the ASCM's last one
      except TimeoutError:
        yield from disable_during_restart(controller, CS)
      while ignition(CS):
        yield None
      yield from write_lka_acc_bits(CS, True)
    except TimeoutError:
      carlog.exception("ASCM's LKA and ACC not disabled or enabled again, restarting it")
      yield from restart(CS, tries=5)  # ASCM ignores restart requests for ~0.7 s after a restart
      yield from fill_in(controller, CS)
  except TimeoutError:
    carlog.exception("ASCM not restarted")


def disable_during_restart(controller, CS) -> CanSendsPerLoop:
  yield from restart(CS)
  fill_in_msgs = fill_in(controller, CS)
  try:
    for xcp_msgs in clear_lka_acc_bits(CS):
      yield xcp_msgs + next(fill_in_msgs, [])
  except TimeoutError:
    yield from fill_in_msgs
    raise
  yield from fill_in_msgs


def ignition(CS) -> bool:
  POWER_MODE_RUN, POWER_MODE_CRANK = 2, 3
  return CS.can_parsers[Bus.pt].vl["BCMGeneralPlatformStatus"]["SystemPowerMode"] in (POWER_MODE_RUN, POWER_MODE_CRANK)


def fill_in(controller, CS) -> CanSendsPerLoop:
  """While the ASCM is restarting, send placeholder messages (inactive ACC/LKA/AEB) to keep other ECUs from faulting"""
  yield from ([], [])  # ASCM keeps sending for up to 21 ms after its restart reply

  # Start the rolling counters so they end on 0, the ASCM's start again with 1
  controller.frame, controller.lka_steering_cmd_counter = 12, 3

  for i in range(64):
    can_sends = []
    if i < 56:  # ASCM messages on buses 0 and 2 are back 0.58 s after its reply at the earliest
      if i % 4 == 0:
        can_sends += inactive_acc_and_aeb(controller, CS)
      if i % 10 == 2:  # the EPS faults if 0x180 is too close to the ASCM's last one
        can_sends.append(gmcan.create_steering_control(controller.packer_pt, CanBus.POWERTRAIN, 0, controller.lka_steering_cmd_counter % 4, False))
        can_sends += gmcan.create_adas_keepalive(CanBus.POWERTRAIN)
      controller.frame += 1
    # ASCM messages to the radar are back after 0.7 s, starting with counter 1 (0xA1: 3). The radar faults if openpilot's come later or counters jump
    if i % 2 == 0:
      can_sends.append(gmcan.create_adas_steering_status(CanBus.OBSTACLE, (i // 2 + 1) % 4))
      can_sends.append(gmcan.create_adas_accelerometer_speed_status(CanBus.OBSTACLE, abs(CS.out.vEgo), (i // 2 + 1) % 4))
    if i % 10 == 0:
      can_sends.append(gmcan.create_adas_time_status(CanBus.OBSTACLE, int(i * DT_CTRL * 60), i // 10 % 4))
      can_sends.append(gmcan.create_adas_headlights_status(controller.packer_obj, CanBus.OBSTACLE))
    yield can_sends


def inactive_acc_and_aeb(controller, CS) -> list[CanData]:
  idx = controller.frame // 4 % 4
  return [
    gmcan.create_gas_regen_command(controller.packer_pt, CanBus.POWERTRAIN, controller.params.INACTIVE_REGEN, idx, False, False),
    gmcan.create_friction_brake_command(controller.packer_ch, CanBus.CHASSIS, 0, idx, False, False, False, controller.CP),
    gmcan.create_acc_dashboard_command(controller.packer_pt, CanBus.POWERTRAIN, False, 0, structs.CarControl.HUDControl(), False),
    *gmcan.create_ascm_status(controller.packer_pt, CanBus.POWERTRAIN, CS.can_parsers[Bus.pt].vl["ASCM_365"]),
    gmcan.create_aeb_torque_reduction_request(controller.packer_pt, CanBus.POWERTRAIN, 0, idx, False),
    *gmcan.create_inactive_aeb_commands(controller.packer_ch, CanBus.CHASSIS, idx),
  ]


def clear_lka_acc_bits(CS) -> CanSendsPerLoop:
  yield from xcp(CS, CanBus.POWERTRAIN, [COMMAND_CODE.CONNECT], tries=13)  # opens 0.18 s after the restart
  yield from write(CS, CanBus.POWERTRAIN, XCP_SETTING_UNREAD, b'\x00')  # prevent ASCM from loading NVM (off) and closing XCP
  yield from write(CS, CanBus.POWERTRAIN, XCP_SETTING, b'\xa5')

  # The first processor goes first: without its gas message, stock ACC can't engage if the second one fails
  yield from clear_bits(CS, CanBus.POWERTRAIN)
  yield from xcp(CS, CanBus.CHASSIS, [COMMAND_CODE.CONNECT], tries=13)
  yield from clear_bits(CS, CanBus.CHASSIS)


def clear_bits(CS, bus: int) -> CanSendsPerLoop:
  allowed, enabled, bits = LKA_ACC_BITS[bus]
  yield from read(CS, bus, allowed, len(bits))
  dat = read_data(CS, bus, len(bits))
  yield from write(CS, bus, allowed, bytes(d & ~b for d, b in zip(dat, bits, strict=True)))

  # The ASCM copies the allowed bits to its enabled bits when it starts sending, 0.6 s after the restart. Give up if it already has
  yield from read(CS, bus, enabled, len(bits))
  if any(read_data(CS, bus, len(bits))):
    raise TimeoutError("ASCM is already sending")


def write_lka_acc_bits(CS, enable: bool) -> CanSendsPerLoop:
  """While the ASCM is running"""
  # Both processors at once, so other ECUs don't miss the messages
  for can_sends in zip_longest(*(write_bits(CS, bus, enable) for bus in LKA_ACC_BITS), fillvalue=[]):
    yield sum(can_sends, [])


def write_bits(CS, bus: int, enable: bool) -> CanSendsPerLoop:
  allowed, enabled, bits = LKA_ACC_BITS[bus]
  yield from read(CS, bus, allowed, len(bits))
  dat = read_data(CS, bus, len(bits))
  for addr in (allowed, enabled):
    yield from write(CS, bus, addr, bytes(d | b if enable else d & ~b for d, b in zip(dat, bits, strict=True)))


def read(CS, bus: int, addr: int, size: int) -> CanSendsPerLoop:
  return xcp(CS, bus, [COMMAND_CODE.SHORT_UPLOAD, size, 0, 0, *addr.to_bytes(4, 'big')])


def read_data(CS, bus: int, size: int) -> bytes:
  """Only in the loop read() ends in, its reply is still in that loop's packets"""
  return find_reply(CS, 0x6F2, bus, b'\xff')[1:size + 1]


def write(CS, bus: int, addr: int, dat: bytes) -> CanSendsPerLoop:
  yield from xcp(CS, bus, [COMMAND_CODE.SET_MTA, 0, 0, 0, *addr.to_bytes(4, 'big')])
  yield from xcp(CS, bus, [COMMAND_CODE.DOWNLOAD, len(dat), *dat])


def xcp(CS, bus: int, dat: list[int], tries: int = 1) -> CanSendsPerLoop:
  return request(CS, 0x6F2, bytes(dat), bus, b'\xff', tries)


def restart(CS, tries: int = 1) -> CanSendsPerLoop:
  return request(CS, ASCM_ADDR, b'\x03\xae\x03\x02', CanBus.POWERTRAIN, b'\x02\xee\x03', tries)


def request(CS, addr: int, dat: bytes, bus: int, start: bytes, tries: int = 1) -> CanSendsPerLoop:
  """Ends in the loop the reply comes in, so the caller can still read it"""
  msg = CanData(addr, dat.ljust(8, b'\x00'), bus)
  for _ in range(tries):
    for can_sends in ([msg], [], [], []):
      yield can_sends
      if find_reply(CS, addr, bus, start):
        return
  raise TimeoutError(f"no valid reply to {dat.hex()}")


def find_reply(CS, addr: int, bus: int, start: bytes) -> bytes:
  rx_addr = 0x64B if addr == ASCM_ADDR else 0x6F3
  msgs = (msg for _, msgs in CS.can_packets for msg in msgs)
  return next((dat for a, dat, src in msgs if (a, src) == (rx_addr, bus) and dat.startswith(start)), b'')
