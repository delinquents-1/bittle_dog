"""Eight-channel safety/scheduling tests using simulated firmware replies."""
import unittest

from multi_controller import MultiServoController
from serial_link import DemoLink


class MultiTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.sent = []
        self.board = DemoLink(lambda: self.now)

        def send(command):
            self.sent.append(command)
            self.board.send(command)

        self.c = MultiServoController(send, lambda: self.now)
        self.c.connect()
        self.drain()
        self.now = 4
        self.c.tick()
        self.drain()
        self.drain()
        self.assertTrue(self.c.ready)

    def drain(self):
        for line in self.board.read_lines():
            self.c.handle_line(line)

    def advance(self, duration=.06):
        self.now += duration
        self.c.tick()
        self.drain()

    def arm(self, n):
        self.assertTrue(self.c.arm(n))
        self.drain()
        self.assertTrue(self.c.joints[n].enabled)

    def test_all_eight_hold_and_fair_small_step_adjustment(self):
        for n in range(1, 9):
            self.arm(n)
            self.c.set_target(n, 1510 if n % 2 else 1490)
        self.assertEqual(self.c.mask, 255)
        before = len(self.sent)
        for _ in range(18):
            self.advance()
        for n in range(1, 9):
            self.assertEqual(self.c.joints[n].confirmed, 1510 if n % 2 else 1490)
            self.assertEqual(self.board.joints[n][0], self.c.joints[n].confirmed)
        channels = [int(command.split()[2]) for command in self.sent[before:] if command.startswith('jpulse')]
        self.assertEqual(channels[:8], list(range(1, 9)))
        self.assertEqual(self.c.mask, 255)

    def test_stopping_one_channel_preserves_seven_and_latest_targets(self):
        for n in range(1, 9):
            self.arm(n)
        self.c.set_target(8, 1550)
        self.c.stop_joint(3)
        self.drain()
        self.assertEqual(self.c.mask, 255 ^ 4)
        for _ in range(11):
            self.advance()
        self.assertEqual(self.c.joints[8].confirmed, 1550)
        self.assertNotIn(3, self.board.joints)
        self.assertEqual(len(self.board.joints), 7)

    def test_stop_preempts_same_pending_arm_or_pulse_and_ignores_late_ack(self):
        self.c.arm(1)
        old_lines = self.board.read_lines()
        self.c.stop_joint(1)
        self.drain()
        for line in old_lines:
            self.c.handle_line(line)
        self.assertFalse(self.c.joints[1].enabled)
        self.assertFalse(self.c.pending)
        self.arm(2)
        self.c.set_target(2, 1530)
        self.now += .1
        self.c.tick()
        pulse_reply = self.board.read_lines()
        self.c.stop()
        self.drain()
        for line in pulse_reply:
            self.c.handle_line(line)
        self.assertEqual(self.c.mask, 0)
        self.assertTrue(self.c.ready)

    def test_stop_preempts_unrelated_pending_arm_pulse_and_keep(self):
        self.arm(1)
        self.c.arm(2)
        self.c.stop_joint(1)
        self.drain()
        self.assertEqual(self.c.mask, 2)
        self.assertTrue(self.c.ready)
        self.arm(1)
        self.c.set_target(2, 1510)
        self.now += .1
        self.c.tick()
        self.c.stop_joint(1)
        self.drain()
        self.assertEqual(self.c.mask, 2)
        self.arm(1)
        self.now += 3.1
        self.c.tick()
        self.assertTrue(self.sent[-1].startswith('jkeep'))
        self.c.stop_joint(1)
        self.drain()
        self.assertEqual(self.c.mask, 2)
        self.assertTrue(self.c.ready)

    def test_wait_for_ack_latest_target_and_global_rate(self):
        self.arm(1)
        self.c.set_target(1, 1700)
        self.now += .051
        self.c.tick()
        count = len(self.sent)
        self.c.set_target(1, 1400)
        self.now += .1
        self.c.tick()
        self.assertEqual(len(self.sent), count)
        self.drain()
        self.c.tick()
        self.assertEqual(int(self.sent[-1].split()[-1]), 1500)
        self.drain()
        count = len(self.sent)
        self.now += .049
        self.c.tick()
        self.assertEqual(len(self.sent), count)

    def test_per_joint_range_can_edit_stopped_channel_while_other_holds(self):
        self.arm(1)
        self.c.set_range(2, 700, 2300)
        self.arm(2)
        self.c.set_target(2, 2500)
        self.assertEqual(self.c.joints[2].target, 2300)
        self.assertEqual(self.c.joints[1].target, 1500)
        with self.assertRaises(ValueError):
            self.c.set_range(2, 800, 2200)
        for bounds in [(499, 2300), (700, 2501), (1500, 2300), (700, 1500)]:
            with self.assertRaises(ValueError):
                self.c.set_range(3, *bounds)

    def test_keep_due_even_while_sliders_are_moving(self):
        self.arm(1)
        self.c.set_target(1, 2500)
        for _ in range(120):
            self.advance()
        self.assertGreaterEqual(sum(command.startswith('jkeep') for command in self.sent), 2)
        self.assertTrue(self.c.joints[1].enabled)

    def test_per_joint_120_second_limit_does_not_stop_later_channel(self):
        self.arm(1)
        self.now += 10
        self.arm(2)
        self.now = self.c.joints[1].started + 120
        self.c.tick()
        # Test local scheduling independently of the fake board's idle expiry.
        seq = next(seq for seq, r in self.c.pending.items() if r.kind == 'stop')
        self.c.handle_line(f'JACK,{seq},stop,1,0,2')
        self.assertFalse(self.c.joints[1].enabled)
        self.assertTrue(self.c.joints[2].enabled)

    def test_old_firmware_never_arms_and_reports_upgrade(self):
        self.c.capable = False
        self.c.stop()
        self.c.handle_line('PWM disabled; test')
        self.c.handle_line('ERR unknown command; use help')
        self.assertFalse(self.c.ready)
        self.assertFalse(self.c.arm(1))
        self.assertIn('v8', self.c.notice)

    def test_bad_ack_and_unexpected_state_stop_all(self):
        self.c.arm(1)
        seq = self.c.sequence
        self.c.handle_line(f'JACK,{seq},arm,2,1500,2')
        self.assertEqual(self.sent[-1], 'stop')
        self.drain()
        self.arm(1)
        self.c.handle_line('JSTATE,1,1510,0,0,0,0,0,0,0')
        self.assertEqual(self.sent[-1], 'stop')
        self.assertEqual(self.c.mask, 0)

    def test_timeout_stop_ack_failure_disconnect_and_reboot(self):
        self.c.arm(1)
        self.board.read_lines()
        self.now += 2.1
        self.c.tick()
        self.assertEqual(self.sent[-1], 'stop')
        self.now += 2.1
        self.c.tick()
        self.assertFalse(self.c.connected)
        self.c.connect()
        self.c.handle_line('Bittle bring-up v8; PWM OFF')
        self.assertEqual(self.c.mask, 0)
        self.assertFalse(self.c.ready)

    def test_board_logs_and_web_conflict(self):
        self.arm(1)
        for line in ['BAT,voltage=7.50', 'WEB HTTP listening=1', 'OLED transfer failed; display disabled']:
            self.c.handle_line(line)
        self.assertTrue(self.c.joints[1].enabled)
        self.c.handle_line('POSE holding: target pulses submitted')
        self.assertEqual(self.sent[-1], 'stop')

    def test_two_simultaneous_per_joint_stops(self):
        self.arm(1)
        self.arm(2)
        self.arm(3)
        self.c.stop_joint(1)
        self.c.stop_joint(2)
        self.drain()
        self.assertEqual(self.c.mask, 4)
        self.assertFalse(self.c.pending)

    def test_arm_ack_latency_counts_towards_absolute_limit(self):
        sent_at = self.now
        self.c.arm(1)
        self.now += 1.5
        self.drain()
        self.assertEqual(self.c.joints[1].started, sent_at)

    def test_mismatched_keep_ack_kind_is_a_fault_not_a_crash(self):
        self.arm(1)
        self.now += 3.1
        self.c.tick()
        seq = self.c.sequence
        self.c.handle_line(f'JACK,{seq},arm,1,1500,1')
        self.assertEqual(self.sent[-1], 'stop')
        self.assertEqual(self.c.mask, 0)


if __name__ == '__main__':
    unittest.main()
