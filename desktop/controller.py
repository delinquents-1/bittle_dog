"""Acknowledged, single-servo controller for firmware/bittle_bringup.

No serial/Tk dependency. A pulse reply confirms the submitted command, not
physical position. Stop is always sent even when another reply is pending.
"""
from dataclasses import dataclass
import re
import time

MIN_US, MAX_US = 500, 2500
LEGACY_MIN_US, LEGACY_MAX_US = 1400, 1600
STEP_US, STEP_INTERVAL = 5, 0.05
ACK_TIMEOUT, KEEP_INTERVAL, MAX_SESSION = 2.0, 3.0, 120.0
PINS = {1: 13, 2: 23, 3: 14, 4: 25, 5: 18, 6: 26, 7: 19, 8: 27}


@dataclass
class Pending:
    kind: str
    started: float
    value: int | None = None


class ServoController:
    def __init__(self, send, clock=time.monotonic):
        self.send = send
        self.clock = clock
        self.connected = False
        self.ready = False
        self.selected = 1
        self.active = None
        self.confirmed = None
        self.target = 1500
        self.pending = None
        self.auto_keep = True
        self.error = ""
        self.last_write = 0.0
        self.session_started = 0.0
        self.settle_until = 0.0
        self._reset_limits()

    def _reset_limits(self):
        self.limits_checked = False
        self.device_min = self.range_min = LEGACY_MIN_US
        self.device_max = self.range_max = LEGACY_MAX_US
        self.joint_ranges = {}
        self.range_notice = "连接后查询固件范围；旧版固件只支持 1400～1600 μs。"

    def _finish_limits(self, lower=None, upper=None):
        if lower is None:
            self.device_min, self.device_max = LEGACY_MIN_US, LEGACY_MAX_US
            self.range_notice = "旧版固件：仅 1400～1600 μs；重新烧录 v5 后可用 500～2500 μs。"
        else:
            self.device_min, self.device_max = lower, upper
            self.range_notice = f"设备支持 {lower}～{upper} μs；可在此范围内设置各关节上下限。"
            if lower > MIN_US or upper < MAX_US:
                self.range_notice += " 如需 500～2500 μs，请重新烧录 v5。"
        self.range_min, self.range_max = self.device_min, self.device_max
        self.limits_checked = True
        self.pending = None
        self.ready = True

    def connect(self):
        self.connected = True
        self.ready = False
        self.active = self.confirmed = self.pending = None
        self.target = 1500
        self.error = ""
        self._reset_limits()
        self.settle_until = self.clock() + 3.0

    def disconnect(self, reason=""):
        self.connected = self.ready = False
        self.active = self.confirmed = self.pending = None
        self.target = 1500
        self.error = reason
        self._reset_limits()

    def _request(self, kind, command, value=None):
        self.pending = Pending(kind, self.clock(), value)
        self.last_write = self.clock()
        self.send(command)

    def stop(self, reason=""):
        # Cancel the target immediately. Delayed pulse/arm replies cannot re-arm.
        self.active = self.confirmed = None
        self.target = 1500
        self.ready = False
        self.pending = None
        if reason:
            self.error = reason
        if self.connected:
            self.settle_until = 0
            self._request("stop", "stop")

    def select(self, connector):
        if connector not in PINS:
            raise ValueError("Connector must be H1..H8")
        if connector == self.selected:
            return
        if self.connected:
            self.stop()
        self.selected = connector
        self.target = 1500
        self.range_min, self.range_max = self.joint_ranges.get(connector, (self.device_min, self.device_max))

    def set_range(self, lower, upper):
        if self.active is not None or self.pending or not self.ready:
            raise ValueError("请先停止输出，等待设备确认后再修改范围")
        if not (self.device_min <= lower < 1500 < upper <= self.device_max):
            raise ValueError(f"范围必须位于 {self.device_min}～{self.device_max} μs 内，且包含中位 1500 μs")
        self.range_min, self.range_max = lower, upper
        self.joint_ranges[self.selected] = (lower, upper)
        self.target = 1500

    def arm(self):
        if not self.connected or not self.ready or self.pending or self.active is not None:
            return False
        self.error = ""
        self.target = 1500
        self._request("arm", f"arm {self.selected} 1500", self.selected)
        return True

    def set_target(self, value):
        if self.active != self.selected or self.pending and self.pending.kind not in ("pulse", "keep"):
            return False
        self.target = max(self.range_min, min(self.range_max, round(value)))
        return True

    def _fault(self, message):
        if self.pending and self.pending.kind == "stop":
            self.error = message
        else:
            self.stop(message)

    def handle_line(self, line):
        if not self.connected:
            return
        if line.startswith("Bittle bring-up"):
            was_active = self.active is not None or self.pending and self.pending.kind == "arm"
            self.ready = False
            self.active = self.confirmed = self.pending = None
            self.target = 1500
            self._reset_limits()
            self.settle_until = self.clock() + 1.0
            if was_active:
                self.error = "主控已重启，已取消控制；检查供电后手动重新启用。"
            return
        if self.settle_until > 0:
            return
        if line.startswith("ERR"):
            if self.pending and self.pending.kind == "limits":
                if line == "ERR unknown command; use help":
                    self._finish_limits()
                    return
            self._fault("设备拒绝命令：" + line)
            return
        if line.startswith(("PWM timeout:", "Sweep complete:", "Sweep started", "SWEEP,")):
            self._fault("设备已超时或正在自动扫动，已停止；请重新启用。")
            return
        pending = self.pending
        limits = re.match(r"LIMITS,min_us=(\d+),max_us=(\d+),step_us=(\d+)(?:,.*)?$", line)
        if limits and pending and pending.kind == "limits":
            lower, upper, step = map(int, limits.groups())
            lower, upper = max(MIN_US, lower), min(MAX_US, upper)
            if not lower < 1500 < upper or step < STEP_US:
                self.disconnect("固件报告的脉宽范围或步进不兼容，请核对固件。")
                return
            self._finish_limits(lower, upper)
            return
        if line.startswith("PWM disabled;"):
            if pending and pending.kind == "stop":
                self.pending = None
                if self.limits_checked:
                    self.ready = True
                else:
                    self._request("limits", "limits")
            elif self.active is not None:
                self._fault("设备输出已关闭，请重新启用。")
            return
        armed = re.match(r"Armed H(\d+) GPIO(\d+) at (\d+) us(?:;.*)?$", line)
        if armed and pending and pending.kind == "arm":
            connector, pin, pulse = map(int, armed.groups())
            if connector != pending.value or pin != PINS[connector] or pulse != 1500:
                self._fault("启用回复与所选关节不一致，已停止。")
                return
            self.active = connector
            self.confirmed = self.target = pulse
            self.session_started = self.clock()
            self.pending = None
            return
        pulse_reply = re.match(r"Pulse (\d+) us(?:;.*)?$", line)
        if pulse_reply and pending and pending.kind == "pulse":
            pulse = int(pulse_reply.group(1))
            if pulse != pending.value:
                self._fault("脉宽回复与发送值不一致，已停止。")
                return
            self.confirmed = pulse
            self.pending = None
            return
        if line.startswith("PWM timeout refreshed") and pending and pending.kind == "keep":
            self.pending = None
            return
        if self.ready and not self.pending:
            heartbeat = re.match(r"ALIVE,\d+,H(\d+)(?:,.*)?$", line)
            status = re.search(r"active_H=(\d+)", line)
            report = heartbeat or status
            if report:
                reported = int(report.group(1))
                if reported != (self.active or 0):
                    self._fault("设备关节状态与界面不一致，已停止。")

    def tick(self):
        if not self.connected:
            return
        now = self.clock()
        if self.settle_until:
            if now >= self.settle_until:
                self.settle_until = 0
                self._request("stop", "stop")
            return
        if self.active is not None and now - self.session_started >= MAX_SESSION:
            self.stop("本次手动调试已到 120 秒，已停止；需要继续时重新启用。")
            return
        if self.pending:
            if now - self.pending.started >= ACK_TIMEOUT:
                if self.pending.kind == "limits":
                    self._finish_limits()  # No output is armed during negotiation.
                elif self.pending.kind == "stop":
                    self.disconnect("停止指令未获确认：请物理断开舵机电源，检查串口。")
                else:
                    self.stop("命令 2 秒内未确认，已发送停止；检查设备回复。")
            return
        if self.active is None or self.confirmed is None:
            return
        if now - self.last_write < STEP_INTERVAL:
            return
        if self.target != self.confirmed:
            difference = max(-STEP_US, min(STEP_US, self.target - self.confirmed))
            pulse = self.confirmed + difference
            self._request("pulse", f"pulse {pulse}", pulse)
        elif self.auto_keep and now - self.last_write >= KEEP_INTERVAL:
            self._request("keep", "keep")
