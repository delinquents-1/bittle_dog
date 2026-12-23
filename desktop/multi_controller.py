"""Acknowledged eight-channel control; no serial, GUI, or hardware dependencies."""
from dataclasses import dataclass
import math
import re
import time

from controller import ACK_TIMEOUT, KEEP_INTERVAL, MAX_SESSION, MIN_US, MAX_US, PINS, STEP_INTERVAL, STEP_US


@dataclass
class Joint:
    enabled: bool = False
    stopping: bool = False
    confirmed: int | None = None
    target: int = 1500
    lower: int = MIN_US
    upper: int = MAX_US
    started: float = 0.0


@dataclass
class Request:
    kind: str
    started: float
    connector: int = 0
    value: int = 0


class MultiServoController:
    def __init__(self, send, clock=time.monotonic):
        self.send, self.clock = send, clock
        self.connected = self.ready = False
        self.joints = {n: Joint() for n in PINS}
        self.pending = {}
        self.auto_keep = True
        self.error = ""
        self.notice = "连接后检查八路协议；需要 v8 固件。"
        self.settle_until = 0.0
        self.last_write = self.last_keep = 0.0
        self.sequence = 0
        self.round_robin = 0
        self.capable = False

    @property
    def mask(self):
        return sum(1 << (n-1) for n, j in self.joints.items() if j.enabled)

    @property
    def active(self):
        return bool(self.mask) or any(r.kind == "arm" for r in self.pending.values())

    def _clear_motion(self):
        for j in self.joints.values():
            j.enabled = j.stopping = False
            j.confirmed = None
            j.target = 1500

    def connect(self):
        self.connected = True
        self.ready = self.capable = False
        self.error = ""
        self.pending.clear()
        self.joints = {n: Joint() for n in PINS}
        self.settle_until = self.clock() + 3
        self.notice = "等待主控启动，先关闭全部输出，再查询八路协议。"

    def disconnect(self, reason=""):
        self.connected = self.ready = self.capable = False
        self.pending.clear()
        self._clear_motion()
        self.error = reason
        self.settle_until = 0

    def _request(self, kind, connector=0, value=0):
        self.sequence = self.sequence % 2147483646 + 1
        seq = self.sequence
        request = Request(kind, self.clock(), connector, value)
        self.pending[seq] = request
        self.last_write = self.clock()
        commands = {"arm": f"jarm {seq} {connector} {value}",
                    "pulse": f"jpulse {seq} {connector} {value}",
                    "stop": f"jstop {seq} {connector}", "keep": f"jkeep {seq} {value}"}
        self.send(commands[kind])

    def stop(self, reason=""):
        self._clear_motion()
        self.pending.clear()
        self.ready = False
        self.settle_until = 0
        if reason:
            self.error = reason
        if self.connected:
            self.pending[0] = Request("all-stop", self.clock())
            self.send("stop")  # Always preempts; late JACKs cannot undo this barrier.

    def stop_joint(self, n, reason=""):
        j = self.joints[n]
        if not self.connected or not self.ready or j.stopping:
            return False
        if not j.enabled and not any(r.kind == "arm" and r.connector == n for r in self.pending.values()):
            return False
        self.pending = {seq: r for seq, r in self.pending.items() if r.connector != n}
        j.enabled = False
        j.confirmed = None
        j.target = 1500
        j.stopping = True
        if reason:
            self.error = reason
        self._request("stop", n)
        return True

    def arm(self, n):
        j = self.joints[n]
        if not self.connected or not self.ready or self.pending or j.enabled or j.stopping:
            return False
        self.error = ""
        j.target = 1500
        self._request("arm", n, 1500)
        return True

    def set_range(self, n, lower, upper):
        j = self.joints[n]
        if not self.ready or self.pending or j.enabled or j.stopping:
            raise ValueError("先停止该关节并等待命令确认，再修改范围。")
        if not MIN_US <= lower < 1500 < upper <= MAX_US:
            raise ValueError("上下限须在 500～2500 μs 内，且两侧包含 1500 μs。")
        j.lower, j.upper = lower, upper
        j.target = 1500

    def set_target(self, n, value):
        j = self.joints[n]
        if not self.ready or not j.enabled or j.stopping or not math.isfinite(value):
            return False
        j.target = max(j.lower, min(j.upper, round(value)))
        return True

    def _fault(self, message):
        if 0 in self.pending:
            self.error = message
        else:
            self.stop(message)

    def _unsupported(self):
        self.pending.clear()
        self.capable = self.ready = False
        self.notice = "当前固件不支持八路独立调试，请先上传 v8 固件；输出保持关闭。"
        self.error = self.notice

    def handle_line(self, line):
        if not self.connected:
            return
        if line.startswith("Bittle bring-up"):
            self._clear_motion()
            self.pending.clear()
            self.ready = self.capable = False
            self.settle_until = self.clock() + 1
            self.error = "主控已重启，已取消八路目标，等待停止确认。"
            return
        if self.settle_until:
            return
        if line.startswith("ERR"):
            if -1 in self.pending:
                self._unsupported()
            else:
                self._fault("设备拒绝命令：" + line)
            return
        if line.startswith("PWM disabled;"):
            if 0 in self.pending:
                self.pending.clear()
                if self.capable:
                    self.ready = True
                else:
                    self.pending[-1] = Request("capabilities", self.clock())
                    self.send("multi-limits")
            elif self.active:
                self._fault("设备已关闭输出，请手动重新启用。")
            return
        if line.startswith("MULTI_LIMITS,") and -1 in self.pending:
            try:
                fields = dict(part.split("=", 1) for part in line.split(",")[1:])
                required = dict(version=1, channels=8, min_us=500, max_us=2500,
                                step_us=20, arm_min_us=1400, arm_max_us=1600, timeout_ms=30000, session_ms=120000)
                if any(int(fields[key]) != value for key, value in required.items()):
                    raise ValueError()
            except (ValueError, KeyError):
                self._unsupported()
                return
            self.pending.clear()
            self.ready = self.capable = True
            self.error = ""
            self.notice = "v8 八路独立控制 · 500～2500 μs · 逐路首次启用 1500 μs"
            return
        ack = re.fullmatch(r"JACK,(\d+),(arm|pulse|stop|keep),(\d+),(\d+),(\d+)", line)
        if ack:
            seq, kind, n, pulse, mask = ack.groups()
            seq, n, pulse, mask = map(int, (seq, n, pulse, mask))
            r = self.pending.get(seq)
            if r is None:
                return  # Canceled requests and old sessions cannot re-enable channels.
            expected_mask = self.mask
            if r.kind == "arm":
                expected_mask |= 1 << (r.connector-1)
            if r.kind == "stop":
                expected_mask &= ~(1 << (r.connector-1))
            expected_n = 0 if r.kind == "keep" else r.connector
            expected_pulse = r.value if r.kind in ("arm", "pulse") else 0
            # A per-joint stop can preempt an unrelated in-flight command. Its
            # acknowledgement mask includes that joint until the stop is processed.
            stopping_mask = sum(1 << (i-1) for i, j in self.joints.items() if j.stopping and i != n)
            if kind != r.kind or n != expected_n or pulse != expected_pulse or mask > 255 or \
                    (mask & ~stopping_mask) != expected_mask:
                self._fault("八路命令确认与接口、脉宽或启用状态不一致，已停止全部输出。")
                return
            self.pending.pop(seq)
            if kind in ("arm", "pulse"):
                j = self.joints[n]
                j.enabled = True
                j.confirmed = pulse
                if kind == "arm":
                    j.started = r.started  # Include acknowledgement latency in the 120 s limit.
                    self.last_keep = self.clock()
            elif kind == "stop":
                self.joints[n].stopping = False
            elif kind == "keep":
                self.last_keep = self.clock()
            return
        timeout = re.match(r"JTIMEOUT,H([1-8]);", line)
        if timeout and self.ready:
            self.stop_joint(int(timeout.group(1)), "固件已停止一个超时关节；其余关节继续保持。")
            return
        if line.startswith(("Sweep started", "SWEEP,", "Sweep complete:", "POSE holding:", "Armed H")) and self.ready:
            self._fault("检测到其他控制模式，已停止全部输出。")
            return
        if self.ready and not self.pending:
            state = re.fullmatch(r"JSTATE,(\d+),([\d,]+)", line)
            if state:
                try:
                    mask = int(state.group(1))
                    pulses = list(map(int, state.group(2).split(",")))
                    valid = len(pulses) == 8 and mask == self.mask and all(
                        pulse == (self.joints[i].confirmed if self.joints[i].enabled else 0)
                        for i, pulse in enumerate(pulses, 1))
                except (ValueError, KeyError):
                    valid = False
                if not valid:
                    self._fault("八路设备状态与界面不一致，已停止全部输出。")
            legacy = re.match(r"ALIVE,\d+,H([1-8])(?:,|$)", line)
            if legacy:
                self._fault("检测到串口旧模式输出，已停止。")

    def tick(self):
        if not self.connected:
            return
        now = self.clock()
        if self.settle_until:
            if now >= self.settle_until:
                self.stop()
            return
        for n, j in self.joints.items():
            if j.enabled and now-j.started >= MAX_SESSION:
                self.stop_joint(n, f"H{n} 本次启用已满 120 秒，已单独停止。")
        if self.pending:
            oldest = min(self.pending.values(), key=lambda r: r.started)
            if now-oldest.started >= ACK_TIMEOUT:
                if -1 in self.pending:
                    self._unsupported()
                elif 0 in self.pending:
                    self.disconnect("全部停止未确认，请物理断开舵机电源。")
                else:
                    self.stop("命令 2 秒未确认，已停止全部输出。")
            return
        if not self.ready or not self.mask or now-self.last_write < STEP_INTERVAL:
            return
        if self.auto_keep and now-self.last_keep >= KEEP_INTERVAL:
            self._request("keep", value=self.mask)
            return
        for offset in range(8):
            n = (self.round_robin+offset) % 8 + 1
            j = self.joints[n]
            if j.enabled and j.confirmed is not None and j.target != j.confirmed:
                pulse = j.confirmed + max(-STEP_US, min(STEP_US, j.target-j.confirmed))
                self.round_robin = n % 8
                self._request("pulse", n, pulse)
                return
