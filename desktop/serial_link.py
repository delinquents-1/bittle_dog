"""Bounded nonblocking serial I/O and an offline UI demonstration device."""
import time


class SerialLink:
    def __init__(self, port):
        import serial
        self.serial = serial.Serial(port=None, baudrate=115200, timeout=0, write_timeout=0.1)
        self.serial.dtr = False
        self.serial.rts = False
        self.serial.port = port
        try:
            self.serial.open()
        except Exception:
            self.serial.close()
            raise
        self.buffer = bytearray()

    def send(self, command):
        data = (command + "\n").encode("ascii")
        if self.serial.write(data) != len(data):
            raise OSError("串口写入不完整")

    def read_lines(self):
        self.buffer.extend(self.serial.read(min(self.serial.in_waiting, 8192)))
        if len(self.buffer) > 65536:
            raise OSError("串口接收缓冲溢出")
        lines = []
        for _ in range(200):
            end = self.buffer.find(b"\n")
            if end < 0:
                break
            lines.append(bytes(self.buffer[:end]).decode("utf-8", errors="replace").strip())
            del self.buffer[:end + 1]
        return lines

    def close(self):
        self.serial.close()


class DemoLink:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lines = ["Bittle bring-up v8; DEMO ONLY"]
        self.active = 0
        self.pulse = 1500
        self.last_command = self.last_heartbeat = clock()
        self.joints = {}
        self.multi_negotiated = False

    def send(self, command):
        from controller import PINS
        parts = command.split()
        self.lines.append(f"RX,0,{command}")
        if command == "stop":
            self.active = 0
            self.joints.clear()
            self.lines.append("PWM disabled; demo")
        elif command == "multi-limits":
            self.multi_negotiated = True
            self.lines.append("MULTI_LIMITS,version=1,channels=8,min_us=500,max_us=2500,step_us=20,arm_min_us=1400,arm_max_us=1600,timeout_ms=30000,session_ms=120000")
        elif parts[0] in ("jarm", "jpulse", "jstop", "jkeep"):
            self._joint_command(parts)
        elif command == "limits":
            self.lines.append("LIMITS,min_us=500,max_us=2500,step_us=20,arm_min_us=1400,arm_max_us=1600")
        elif parts[0] == "arm":
            if self.active or self.joints:
                self.lines.append("ERR already armed")
            else:
                self.active = int(parts[1])
                self.pulse = int(parts[2])
                self.lines.append(f"Armed H{self.active} GPIO{PINS[self.active]} at {self.pulse} us; demo")
                self.last_command = self.clock()
        elif parts[0] == "pulse" and self.active:
            value = int(parts[1])
            if not 500 <= value <= 2500 or abs(value-self.pulse) > 20:
                self.lines.append("ERR invalid pulse")
            else:
                self.pulse = value
                self.lines.append(f"Pulse {value} us; demo")
                self.last_command = self.clock()
        elif command == "keep" and self.active:
            self.last_command = self.clock()
            self.lines.append("PWM timeout refreshed; demo")
        else:
            self.lines.append("ERR no servo armed")

    def read_lines(self):
        now = self.clock()
        self._expire_joints()
        if self.active and now-self.last_command >= 30:
            self.active = 0
            self.lines.append("PWM timeout: disabled (demo)")
        if now-self.last_heartbeat >= 2:
            self.last_heartbeat = now
            self.lines.append(f"ALIVE,{int(now*1000)},H{self.active},demo")
            if self.multi_negotiated:
                mask = sum(1 << (n-1) for n in self.joints)
                pulses = ",".join(str(self.joints[n][0] if n in self.joints else 0) for n in range(1, 9))
                self.lines.append(f"JSTATE,{mask},{pulses}")
        lines, self.lines = self.lines, []
        return lines

    def close(self):
        self.active = 0
        self.joints.clear()

    def _expire_joints(self):
        now = self.clock()
        for n, (_, started, renewed) in list(self.joints.items()):
            if now-renewed >= 30 or now-started >= 120:
                del self.joints[n]
                self.lines.append(f"JTIMEOUT,H{n}; PWM disabled")

    def _joint_command(self, parts):
        self._expire_joints()
        kind = {"jarm": "arm", "jpulse": "pulse", "jstop": "stop", "jkeep": "keep"}[parts[0]]
        try:
            if self.active or len(parts) != (4 if kind in ("arm", "pulse") else 3):
                raise ValueError()
            seq, n = int(parts[1]), int(parts[2])
            pulse, now = 0, self.clock()
            if kind == "keep":
                mask = sum(1 << (i-1) for i in self.joints)
                if not mask or n != mask:
                    raise ValueError()
                for row in self.joints.values():
                    row[2] = now
                n = 0
            else:
                if not 1 <= n <= 8:
                    raise ValueError()
                if kind == "arm":
                    pulse = int(parts[3])
                    if n in self.joints or not 1400 <= pulse <= 1600:
                        raise ValueError()
                    self.joints[n] = [pulse, now, now]
                elif kind == "pulse":
                    pulse = int(parts[3])
                    if n not in self.joints or not 500 <= pulse <= 2500 or abs(pulse-self.joints[n][0]) > 20:
                        raise ValueError()
                    self.joints[n][0], self.joints[n][2] = pulse, now
                else:
                    self.joints.pop(n, None)
            mask = sum(1 << (i-1) for i in self.joints)
            self.lines.append(f"JACK,{seq},{kind},{n},{pulse},{mask}")
        except (ValueError, IndexError):
            self.lines.append("ERR independent-joint command rejected; lease NOT renewed")
