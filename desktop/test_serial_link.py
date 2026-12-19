import unittest

from serial_link import SerialLink


class FakeSerial:
    def __init__(self):
        self.data = bytearray()
        self.written = []
        self.partial_write = False

    @property
    def in_waiting(self):
        return len(self.data)

    def read(self, size):
        data = bytes(self.data[:size])
        del self.data[:size]
        return data

    def write(self, data):
        self.written.append(data)
        return len(data) - 1 if self.partial_write else len(data)


class SerialLinkTests(unittest.TestCase):
    def setUp(self):
        self.link = SerialLink.__new__(SerialLink)
        self.link.serial = FakeSerial()
        self.link.buffer = bytearray()

    def test_fragmented_responses_and_line_endings(self):
        self.link.serial.data.extend(b"Pulse 15")
        self.assertEqual(self.link.read_lines(), [])
        self.link.serial.data.extend(b"05 us\r\nALIVE,4,H1\n")
        self.assertEqual(self.link.read_lines(), ["Pulse 1505 us", "ALIVE,4,H1"])

    def test_rx_batch_is_bounded_without_dropping_replies(self):
        self.link.serial.data.extend(b"ACK\n" * 250)
        self.assertEqual(len(self.link.read_lines()), 200)
        self.assertEqual(len(self.link.read_lines()), 50)

    def test_partial_write_and_overlong_input_fail(self):
        self.link.send("stop")
        self.assertEqual(self.link.serial.written, [b"stop\n"])
        self.link.serial.partial_write = True
        with self.assertRaises(OSError):
            self.link.send("pulse 1510")
        self.link.buffer.extend(b"x" * 65537)
        with self.assertRaises(OSError):
            self.link.read_lines()


if __name__ == "__main__":
    unittest.main()
