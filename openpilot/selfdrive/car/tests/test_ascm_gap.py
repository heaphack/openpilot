import unittest

from opendbc.car import structs
from opendbc.car.gm.ascm import AscmSupervisor, command_gaps
from opendbc.car.gm.tests.test_ascm import report
from opendbc.car.gm.values import CAR, GMFlags
from openpilot.cereal import log
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import ET, EVENTS
from openpilot.selfdrive.selfdrived.state import State, StateMachine

Event = log.OnroadEvent.EventName


class TestAscmCommandGap(unittest.TestCase):
  def setUp(self):
    self.cp = structs.CarParams(brand='gm', carFingerprint=CAR.CHEVROLET_VOLT, flags=int(GMFlags.ASCM_C11),
                                openpilotLongitudinalControl=True)
    self.cs = structs.CarState(canValid=True, ascmReady=True, gearShifter='drive', vEgo=20.)
    self.cs.cruiseState.available = True
    self.machine = StateMachine()
    self.machine.state = State.enabled

  def events(self):
    return CarEvents(self.cp).update(self.cs, self.cs, structs.CarControl(enabled=True))

  def test_gap_keeps_permission_and_displays_a_warning(self):
    for left, right, detail in [(0x10, 0xf0, 'Steering'), (1, 0xf0, 'Gas/regen'), (0, 0xf1, 'Brake'),
                                (0x11, 0xf1, 'Command signals')]:
      with self.subTest(left=left, right=right):
        supervisor = AscmSupervisor()
        for seq in range(6):
          m1, m2 = bytearray(report(1, seq)), bytearray(report(2, seq))
          if seq in (3, 4):
            m1[3], m2[3] = left, right
          now = 1. + .04 * seq
          supervisor.receive(0x37D, m1, 1, now)
          supervisor.receive(0x37C, m2, 2, now)
          if seq < 2:
            continue
          self.cs.ascmReady = supervisor.permitted(now)
          self.assertTrue(self.cs.ascmReady)
          self.cs.ascmMpu1, self.cs.ascmMpu2 = (s.report.raw for s in supervisor.streams)
          events = self.events()
          self.assertEqual(self.machine.update(events), (True, True))
          self.assertEqual(Event.ascmCommandGap in events.names, seq in (3, 4))
          if seq == 3:
            self.assertEqual(set(EVENTS[Event.ascmCommandGap]), {ET.WARNING})
            self.assertTrue(any(e.name == 'ascmCommandGap' and e.warning for e in events.to_msg()))
            alerts = events.create_alerts(self.machine.current_alert_types, [self.cp, self.cs, None, True, 0, None])
            manager = AlertManager()
            manager.add_many(100, alerts)
            manager.process_alerts(101, set())
            self.assertEqual(manager.current_alert.alert_text_1, 'ASCM command gap')
            self.assertIn(detail, manager.current_alert.alert_text_2)
            manager.process_alerts(301, set())
            self.assertEqual(manager.current_alert.alert_text_1, '')

  def test_hard_fault_takes_priority(self):
    self.cs.ascmMpu1 = bytes.fromhex('2e2211101c2f2f02')
    self.cs.ascmMpu2 = bytes.fromhex('2e1df1f12f000002')
    self.assertIn(Event.ascmCommandGap, self.events().names)
    self.cs.ascmReady = False
    self.assertNotIn(Event.ascmCommandGap, self.events().names)
    self.cs.ascmMpu2 = bytes.fromhex('221ef2f130000002')
    self.assertFalse(command_gaps(self.cs.ascmMpu1, self.cs.ascmMpu2))
    events = self.events()
    self.assertIn(Event.ascmUnavailable, events.names)
    self.assertEqual(self.machine.update(events), (False, False))

  def test_only_on_valid_live_c11_pair(self):
    self.cs.ascmMpu1 = report(1, 5)
    for raw in ('', '2e22f1f1', '2e22f1f100000002', '2e22f2f100000001', '2e22f1f100010001', '2222f1f100000001'):
      self.cs.ascmMpu2 = bytes.fromhex(raw)
      self.assertNotIn(Event.ascmCommandGap, self.events().names)
    self.cs.ascmMpu2 = bytes.fromhex('2e22f1f100000001')
    self.cs.canValid = False
    self.assertNotIn(Event.ascmCommandGap, self.events().names)
    self.cs.canValid = True
    self.cp.flags = 0
    self.assertNotIn(Event.ascmCommandGap, self.events().names)
