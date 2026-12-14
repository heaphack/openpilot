import unittest

from opendbc.can import CANPacker
from opendbc.car.gm import gmcan
from opendbc.car.gm.ascm import AscmSupervisor
from opendbc.car.gm.tests.test_ascm import feed, report
from opendbc.car.gm.tests.test_volt_longitudinal import make_control, make_controller, make_state
from opendbc.car.gm.values import CAR

PACKER = CANPacker('gm_global_a_powertrain_generated')


def steering(idx=0, active=False, torque=0):
  return gmcan.create_steering_command(PACKER, 0, torque, idx, active)[1]


def stalled(payload=bytes(4), bus=0, requested=True, when=1.07, index=0):
  supervisor = AscmSupervisor()
  supervisor.set_steering_idle(requested)
  feed(supervisor, 0, 1.)
  feed(supervisor, 1, 1.04)
  if payload is not None:
    supervisor.receive(0x180, payload, bus, when)
  feed(supervisor, 2, 1.08)
  for seq in range(3, 8):
    now = 1. + seq * .04
    counts = [seq] * 3
    if index < 3:
      counts[index] = 2
    supervisor.receive(0x37D, report(1, seq, counts=counts), 1, now)
    supervisor.receive(0x37C, report(2, seq, counts=[2 if index == 3 else seq]), 2, now)
  return supervisor


class TestIdleWatchdog(unittest.TestCase):
  def test_inactive_steering_timeout_at_poll_and_arrival(self):
    for idx in range(4):
      with self.subTest(counter=idx):
        s = stalled(steering(idx))
        self.assertTrue(s.permitted(1.349))
        self.assertFalse(s.permitted(1.351))
        self.assertEqual(s.reason, 'ASCM output stalled')
        for now, allowed in [(1.349, True), (1.351, False)]:
          s = stalled(steering(idx))
          feed(s, 8, now)
          self.assertEqual(s.permitted(now), allowed)
          self.assertEqual(s.epoch, int(not allowed))

  def test_ordinary_deadline_without_confirmed_idle(self):
    for kwargs in [dict(requested=False), dict(payload=steering(active=True)), dict(payload=steering(torque=1)),
                   dict(payload=None), dict(payload=b'bad'), dict(payload=bytes.fromhex('10000ffe')),
                   dict(bus=1), dict(bus=129), dict(bus=193), dict(when=.9), dict(when=1.09)]:
      with self.subTest(kwargs=kwargs):
        s = stalled(**kwargs)
        self.assertTrue(s.permitted(1.299))
        self.assertFalse(s.permitted(1.301))
        s = stalled(**kwargs)
        feed(s, 8, 1.301)
        self.assertFalse(s.permitted(1.301))

  def test_no_retroactive_extension_or_progress_from_pt(self):
    s = stalled(payload=None)
    s.receive(0x180, steering(), 0, 1.298)
    self.assertFalse(s.permitted(1.301))
    s = stalled()
    for t in [1.29, 1.33, 1.35]:
      s.receive(0x180, steering(), 0, t)
    self.assertFalse(s.permitted(1.351))
    for payload in (steering(active=True), b'bad'):
      s = stalled()
      s.receive(0x180, payload, 0, 1.298)
      self.assertFalse(s.permitted(1.301))

  def test_no_reuse_after_invalidation_or_new_progress(self):
    s = stalled()
    s.invalidate('test reset')
    self.assertFalse(s.idle_completed)
    self.assertFalse(s.idle_requested)
    s = stalled()
    feed(s, 8, 1.31)
    self.assertTrue(s.permitted(1.31))
    self.assertFalse(s.idle_completed)

  def test_unchanged_longitudinal_and_status_watchdogs(self):
    for index in (1, 2, 3):
      self.assertFalse(stalled(index=index).permitted(1.28))
    s = stalled()
    self.assertTrue(s.permitted(1.31))
    self.assertFalse(s.permitted(1.441))
    self.assertEqual(s.reason, 'Missing or stale c11 status')

  def test_active_request_restores_strict_gate_before_steering(self):
    ctl = make_controller(flags=CAR.CHEVROLET_VOLT.config.flags)
    state, control = make_state(), make_control()
    state.ascm = stalled()
    state.out.ascmReady = state.ascm.permitted(1.31)
    self.assertTrue(state.out.ascmReady)
    ctl.frame = 30
    control.latActive = True
    _, messages = ctl.update(control.as_reader(), state, 1_310_000_000)
    self.assertFalse(ctl.c11_engaged)
    self.assertEqual(state.ascm.reason, 'ASCM output stalled')
    self.assertFalse(next(data[0] & 8 for addr, data, _ in messages if addr == 0x180))

  def test_c11_idle_cadence_remains_100_ms(self):
    ctl = make_controller(flags=CAR.CHEVROLET_VOLT.config.flags)
    state, control = make_state(), make_control()
    state.ascm = AscmSupervisor()
    control.enabled = control.latActive = control.longActive = False
    frames = []
    for frame in range(101):
      _, messages = ctl.update(control.as_reader(), state, 1_000_000_000 + frame * 10_000_000)
      frames.extend(frame for addr, _, _ in messages if addr == 0x180)
    self.assertEqual(frames, list(range(10, 101, 10)))
