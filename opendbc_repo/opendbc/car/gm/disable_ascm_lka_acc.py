"""
Stops the messages openpilot replaces in a stock ASCM, so the ASCM can stay connected and keep doing AEB.

It has a transmit enable bit for each message in RAM, which can be written over XCP. XCP is normally shut, but the ASCM
answers it for 150 ms after a start, so it is restarted first. openpilot already sends its own messages during that.
Nothing is stored: any restart makes it stock again.
"""
import contextlib
import time

from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.carlog import carlog
from opendbc.car.gm.values import GM_RX_OFFSET, AccState, CanBus
from opendbc.car.isotp_parallel_query import IsoTpParallelQuery
from opendbc.car.xcp import CommandTimeoutError, XcpClient

ASCM_ADDR = 0x24b
# The software of its two processors. All addresses below belong to these versions
ASCM_FW = {b'\x05\x0f\x1d\x15', b'\x05\x0f\x1d\x34'}

XCP_SETTING_UNREAD = 0x40002818  # cleared when it reads the stored XCP setting, which is off and shuts XCP
XCP_SETTING = 0x400093E8  # its copy of that setting. 0xa5 is on, which opens the second processor's XCP too


class PandaAdapter:
  """What XcpClient uses of a panda"""
  def __init__(self, can_recv: CanRecvCallable, can_send: CanSendCallable):
    self._can_recv, self._can_send = can_recv, can_send

  def can_clear(self, bus: int) -> None:
    self._can_recv()

  def can_recv(self) -> list[tuple[int, bytes, int]]:
    return [(msg.address, msg.dat, msg.src) for packet in self._can_recv(wait_for_one=True) for msg in packet]

  def can_send(self, addr: int, dat: bytes, bus: int) -> None:
    self._can_send([CanData(addr, dat, bus)])


def wait_for_panda(can_recv: CanRecvCallable, can_send: CanSendCallable) -> bool:
  """Until it lets openpilot's messages out. This one is the same as the ASCM's"""
  for _ in range(50):
    can_send([CanData(0x409, bytes(7), CanBus.POWERTRAIN)])
    if any((msg.address, msg.src) == (0x409, 128) for packet in can_recv(wait_for_one=True) for msg in packet):
      return True
  return False


def stock_active(can_recv: CanRecvCallable, seconds: float) -> bool:
  """Watches for stock ACC or AEB. AEBCmd goes inactive for 0.3 s between the braking phases of one event"""
  end = time.monotonic() + seconds
  while time.monotonic() < end:
    for addr, dat, bus in (msg for packet in can_recv(wait_for_one=True) for msg in packet):
      if (bus, addr) == (CanBus.CHASSIS, 0x320) and dat[0] & 0x08:  # AEBCmdActive
        return True
      if (bus, addr) == (CanBus.POWERTRAIN, 0x1C4) and dat[1] >> 5 not in (AccState.OFF, AccState.FAULTED):  # CruiseState
        return True
  return False


def connect(xcp: XcpClient) -> None:
  """Repeats it for 0.5 s, the ASCM doesn't answer right after a restart"""
  end = time.monotonic() + 0.5
  while True:
    try:
      xcp.connect()
      return
    except CommandTimeoutError:
      if time.monotonic() > end:
        raise


def write(xcp: XcpClient, addr: int, dat: bytes) -> None:
  xcp.set_mta(addr)
  xcp.download(dat)


def clear_bits(xcp: XcpClient, addr: int, bits: bytes) -> None:
  dat = xcp.short_upload(len(bits), 0, addr)
  if any(d & b for d, b in zip(dat, bits, strict=True)):
    write(xcp, addr, bytes(d & ~b for d, b in zip(dat, bits, strict=True)))


def disable_ascm_lka_acc(can_recv: CanRecvCallable, can_send: CanSendCallable) -> bool:
  def query(request: bytes, response: bytes) -> bytes | None:
    q = IsoTpParallelQuery(can_send, can_recv, CanBus.POWERTRAIN, [ASCM_ADDR], [request], [response], response_offset=GM_RX_OFFSET)
    return next(iter(q.get_data(0.3).values()), None)

  def restart() -> None:
    query(b'\xae\x03\x02', b'\xee\x03')

  panda = PandaAdapter(can_recv, can_send)
  mpu1 = XcpClient(panda, 0x6F2, 0x6F3, CanBus.POWERTRAIN, timeout=0.05)
  mpu2 = XcpClient(panda, 0x6F2, 0x6F3, CanBus.CHASSIS, timeout=0.05)

  if not wait_for_panda(can_recv, can_send):
    carlog.error("ascm LKA and ACC not disabled: blocked by panda")
    return False

  if stock_active(can_recv, 0.5):
    carlog.error("ascm LKA and ACC not disabled: stock ACC or AEB is active")
    return False

  # With any other stored values, XCP during the start would hold the ASCM in its boot loader until its power is cut
  if query(b'\x1a\x40', b'\x5a\x40') != b'\x00' or query(b'\x23\x40\x00\x93\xec\x00\x02', b'\x63\x40\x00\x93\xec') != b'\xdc\xba':
    carlog.error("ascm LKA and ACC not disabled: unexpected stored values")
    return False

  try:
    restart()
    connect(mpu1)
    write(mpu1, XCP_SETTING_UNREAD, b'\x00')  # skips the stored setting, so XCP stays open
    write(mpu1, XCP_SETTING, b'\xa5')

    # Stop each processor's messages before the first one, 0.6 s after the restart: the ones it may send, then the ones
    # it's sending in case it has started. Without any of those they must not be written, it could be about to start.
    # In this order, stock ACC can't engage without its brake message if this gets no further than the first processor
    clear_bits(mpu1, 0x40009B38, b'\x0c\x40\x0c')  # 0x180, 0x2CB, 0x370, 0x409, 0x40A
    clear_bits(mpu1, 0x40009B2C, b'\x0c\x40\x0c')
    connect(mpu2)
    clear_bits(mpu2, 0x400068A0, b'\x10')  # 0x315
    clear_bits(mpu2, 0x4000689C, b'\x10')

    # Shut XCP again
    write(mpu1, XCP_SETTING, b'\x00')
    for xcp, open_addr in ((mpu1, 0x4000953C), (mpu2, 0x400063C4)):
      with contextlib.suppress(CommandTimeoutError):
        xcp.set_mta(open_addr)
        xcp.timeout = 0.005  # it's shut before it can answer
        xcp.download(b'\x00')

    # openpilot fills in until it's back
    end = time.monotonic() + 1.
    while time.monotonic() < end and not any((addr, bus) == (0x306, CanBus.OBSTACLE) for addr, _, bus in panda.can_recv()):
      pass

    carlog.warning("ascm LKA and ACC disabled")
    return True
  except Exception:
    carlog.exception("ascm LKA and ACC not disabled, making it stock again")
    if not stock_active(can_recv, 1.):  # also gives it time to start
      restart()
    return False
