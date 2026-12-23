"""No hardware required: python -m unittest discover -s desktop -p 'test_*.py' -v"""
import unittest

from controller import ACK_TIMEOUT, MAX_SESSION, PINS, ServoController
from serial_link import DemoLink
from servo_debugger import load_joints


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


class ControllerTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.sent = []
        self.c = ServoController(self.sent.append, self.clock)
        self.c.connect()
        self.assertFalse(self.c.arm())
        self.clock.now = 3
        self.c.tick()
        self.assertEqual(self.sent, ["stop"])
        self.assertFalse(self.c.ready)
        self.c.handle_line("PWM disabled; use physical power switch to cut servo power")
        self.assertEqual(self.sent[-1], "limits")
        self.c.handle_line("LIMITS,min_us=500,max_us=2500,step_us=20,arm_min_us=1400,arm_max_us=1600")
        self.assertTrue(self.c.ready)

    def arm(self, connector=1):
        if connector != self.c.selected:
            self.c.select(connector)
            self.c.handle_line("PWM disabled; stopped")
        self.assertTrue(self.c.arm())
        self.assertIsNone(self.c.active)
        self.c.handle_line(f"Armed H{connector} GPIO{PINS[connector]} at 1500 us; remaining_ms=30000")
        self.assertEqual(self.c.active, connector)

    def test_slider_ramps_latest_target_and_waits_for_ack(self):
        self.arm()
        self.c.set_target(1600)
        self.clock.now += 0.06
        self.c.tick()
        self.assertEqual(self.sent[-1], "pulse 1505")
        self.assertEqual(self.c.confirmed, 1500)
        sent = len(self.sent)
        self.clock.now += 0.4
        self.c.tick()
        self.assertEqual(len(self.sent), sent)
        self.c.set_target(1400)  # Drag back while a command is in flight.
        self.c.handle_line("Pulse 1505 us; remaining_ms=30000")
        self.c.tick()
        self.assertEqual(self.sent[-1], "pulse 1500")
        self.assertEqual(self.c.confirmed, 1505)

    def test_limits_and_mapping(self):
        rows = load_joints()
        self.assertEqual([rows[n]["joint"] for n in range(1,9)],
                         ["RL_hip", "RR_knee", "FR_hip", "RR_hip", "RL_knee", "FR_knee", "FL_hip", "FL_knee"])
        self.arm(7)
        self.c.set_target(9999)
        self.assertEqual(self.c.target, 2500)
        self.c.set_target(-100)
        self.assertEqual(self.c.target, 500)

    def test_switch_connector_stops_and_never_auto_arms(self):
        self.arm()
        self.c.set_target(1600)
        self.clock.now += 0.1
        self.c.tick()
        self.c.select(2)
        self.assertEqual(self.sent[-1], "stop")
        self.assertIsNone(self.c.active)
        self.c.handle_line("Pulse 1505 us; remaining_ms=30000")
        self.assertIsNone(self.c.active)
        self.assertFalse(self.c.arm())
        self.c.handle_line("PWM disabled; stopped")
        self.clock.now += 1
        self.c.tick()
        self.assertEqual(self.sent[-1], "stop")
        self.assertTrue(self.c.ready)

    def test_unconfirmed_pulse_then_unconfirmed_stop(self):
        self.arm()
        self.c.set_target(1510)
        self.clock.now += 0.1
        self.c.tick()
        self.clock.now += ACK_TIMEOUT + 0.01
        self.c.tick()
        self.assertEqual(self.sent[-1], "stop")
        self.assertIsNone(self.c.active)
        self.clock.now += ACK_TIMEOUT + 0.01
        self.c.tick()
        self.assertFalse(self.c.connected)
        self.assertIn("物理断开", self.c.error)

    def test_error_bad_reply_and_reset_cancel_motion(self):
        self.arm()
        self.c.handle_line("ERR no servo armed")
        self.assertEqual(self.sent[-1], "stop")
        self.c.handle_line("PWM disabled; stopped")
        self.arm()
        self.c.set_target(1510)
        self.clock.now += 0.1
        self.c.tick()
        self.c.handle_line("Pulse 1590 us; remaining_ms=30000")
        self.assertIsNone(self.c.active)
        self.c.handle_line("PWM disabled; stopped")
        self.arm()
        self.c.handle_line("Bittle bring-up v3; PWM OFF")
        self.assertIsNone(self.c.active)
        self.assertFalse(self.c.ready)
        self.c.handle_line("Armed H1 GPIO13 at 1500 us")  # Stale reply before stop barrier.
        self.assertIsNone(self.c.active)
        self.clock.now += 1.1
        self.c.tick()
        self.assertEqual(self.sent[-1], "stop")
        self.c.handle_line("PWM disabled; stopped")
        self.c.handle_line("LIMITS,min_us=500,max_us=2500,step_us=20")
        self.assertTrue(self.c.ready)

    def test_custom_joint_limits_and_no_edit_during_motion(self):
        self.c.set_range(1200, 1800)
        self.arm()
        self.c.set_target(2000)
        self.assertEqual(self.c.target, 1800)
        self.c.set_target(1000)
        self.assertEqual(self.c.target, 1200)
        with self.assertRaises(ValueError):
            self.c.set_range(1100, 1900)
        self.c.stop()
        self.c.handle_line("PWM disabled; stopped")
        for lower, upper in [(499,2500), (500,2501), (1500,1800), (1200,1500), (1600,1400)]:
            with self.assertRaises(ValueError):
                self.c.set_range(lower, upper)
        self.c.select(2)
        self.c.handle_line("PWM disabled; stopped")
        self.assertEqual((self.c.range_min, self.c.range_max), (500,2500))
        self.c.select(1)
        self.c.handle_line("PWM disabled; stopped")
        self.assertEqual((self.c.range_min, self.c.range_max), (1200,1800))

    def test_old_firmware_remains_in_narrow_range(self):
        self.c.disconnect()
        self.c.connect()
        self.clock.now += 3.1
        self.c.tick()
        self.c.handle_line("PWM disabled; stopped")
        self.c.handle_line("ERR unknown command; use help")
        self.assertTrue(self.c.ready)
        self.assertEqual((self.c.range_min, self.c.range_max), (1400,1600))
        self.assertIn("v5", self.c.range_notice)
        self.arm()
        self.c.set_target(2000)
        self.assertEqual(self.c.target,1600)

    def test_capability_timeout_and_invalid_limits(self):
        self.c.disconnect()
        self.c.connect()
        self.clock.now += 3.1
        self.c.tick()
        self.c.handle_line("PWM disabled; stopped")
        self.clock.now += ACK_TIMEOUT + 0.1
        self.c.tick()
        self.assertTrue(self.c.ready)
        self.assertEqual(self.c.device_min,1400)
        self.c.disconnect()
        self.c.connect()
        self.clock.now += 3.1
        self.c.tick()
        self.c.handle_line("PWM disabled; stopped")
        self.c.handle_line("LIMITS,min_us=1600,max_us=2000,step_us=20")
        self.assertFalse(self.c.connected)

    def test_keep_and_absolute_session_limit(self):
        self.arm()
        self.clock.now += 3.1
        self.c.tick()
        self.assertEqual(self.sent[-1], "keep")
        self.c.handle_line("PWM timeout refreshed; remaining_ms=30000")
        self.c.auto_keep = False
        before = len(self.sent)
        self.clock.now += 4
        self.c.tick()
        self.assertEqual(len(self.sent), before)
        self.clock.now = self.c.session_started + MAX_SESSION
        self.c.tick()
        self.assertEqual(self.sent[-1], "stop")
        self.assertIsNone(self.c.active)

    def test_oled_battery_notifications_do_not_change_servo_state(self):
        self.arm()
        sent_before=len(self.sent)
        for line in ["OLED ready 0x3C; SSD1306 128x64",
                     "BAT,voltage=6.900,adc_mv=2300.0,raw=2850,gain=1.000000,state=CHARGE SOON",
                     "OLED transfer failed; display disabled, use oled-init to retry"]:
            self.c.handle_line(line)
        self.assertEqual(self.c.active,1)
        self.assertEqual(len(self.sent),sent_before)

    def test_firmware_timeout_and_unexpected_active_servo(self):
        self.arm()
        self.c.handle_line("PWM timeout: disabled H1; idle_ms=30000")
        self.assertIsNone(self.c.active)
        self.c.handle_line("PWM disabled; stopped")
        self.c.handle_line("ALIVE,1234,H2,remaining_ms=1000")
        self.assertEqual(self.sent[-1], "stop")
        self.assertFalse(self.c.ready)

    def test_wrong_arm_reply_and_delayed_ack_after_stop(self):
        self.c.arm()
        self.c.handle_line("Armed H2 GPIO23 at 1500 us; remaining_ms=30000")
        self.assertIsNone(self.c.active)
        self.assertEqual(self.sent[-1], "stop")
        self.c.handle_line("PWM disabled; stopped")
        self.c.arm()
        self.c.stop()
        self.c.handle_line("Armed H1 GPIO13 at 1500 us; remaining_ms=30000")
        self.assertIsNone(self.c.active)
        self.assertFalse(self.c.ready)

    def test_demo_entire_control_sequence(self):
        clock = Clock()
        board = DemoLink(clock)
        c = ServoController(board.send, clock)
        c.connect()
        for _ in range(100):
            for line in board.read_lines():
                c.handle_line(line)
            c.tick()
            clock.now += 0.05
        self.assertTrue(c.ready)
        c.select(8)
        for line in board.read_lines():
            c.handle_line(line)
        self.assertTrue(c.arm())
        for line in board.read_lines():
            c.handle_line(line)
        c.set_target(2500)
        for _ in range(240):
            c.tick()
            for line in board.read_lines():
                c.handle_line(line)
            clock.now += 0.06
        self.assertEqual(c.confirmed, 2500)
        c.set_target(500)
        for _ in range(440):
            c.tick()
            for line in board.read_lines():
                c.handle_line(line)
            clock.now += 0.06
        self.assertEqual(c.confirmed, 500)
        self.assertEqual(board.active, 8)
        c.stop()
        for line in board.read_lines():
            c.handle_line(line)
        self.assertTrue(c.ready)
        self.assertEqual(board.active, 0)

    def test_v4_device_still_limits_to_its_reported_range(self):
        self.c.disconnect()
        self.c.connect()
        self.clock.now += 3.1
        self.c.tick()
        self.c.handle_line("PWM disabled; stopped")
        self.c.handle_line("LIMITS,min_us=1000,max_us=2000,step_us=20,arm_min_us=1400,arm_max_us=1600")
        self.assertTrue(self.c.ready)
        self.assertEqual((self.c.range_min, self.c.range_max), (1000,2000))
        self.assertIn("v5", self.c.range_notice)
        self.arm()
        self.c.set_target(2500)
        self.assertEqual(self.c.target, 2000)
        self.c.set_target(500)
        self.assertEqual(self.c.target, 1000)


if __name__ == "__main__":
    unittest.main()
