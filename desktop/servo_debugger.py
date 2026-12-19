"""Bittle single-servo serial debugger. python desktop/servo_debugger.py [--demo]"""
import argparse
import csv
from datetime import datetime, timedelta, timezone
import math
from pathlib import Path
import time
import tkinter as tk
from tkinter import filedialog, messagebox, scrolledtext, ttk

from controller import MAX_SESSION, PINS, ServoController
from serial_link import DemoLink, SerialLink
from pose_io import read_pose_points

HERE = Path(__file__).resolve().parent
JOINT_LABELS = {
    "FL_hip": "左前髋", "FL_knee": "左前膝", "FR_hip": "右前髋", "FR_knee": "右前膝",
    "RL_hip": "左后髋", "RL_knee": "左后膝", "RR_hip": "右后髋", "RR_knee": "右后膝",
}


def load_joints():
    path = HERE.parent / "firmware" / "servo_calibration.csv"
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    joints = {int(row["connector"][1:]): row for row in rows}
    if len(rows) != 8 or set(joints) != set(PINS):
        raise ValueError("servo_calibration.csv 必须包含 H1～H8，且每个接口仅出现一次")
    for connector, row in joints.items():
        if int(row["gpio"]) != PINS[connector] or row["joint"] not in JOINT_LABELS:
            raise ValueError(f"H{connector} 的关节名称或 GPIO 与固件不一致")
    return joints


class ServoApp:
    def __init__(self, root, demo=False):
        self.root = root
        self.demo = demo
        self.link = None
        self.joints = load_joints()
        self.controller = ServoController(self._send)
        self.records = []
        self.pose_points = {}
        self.pose_text = tk.StringVar(value="未导入姿态参考")
        self.updating = False
        self.last_data = 0.0
        self.last_error = ""
        self.closed = False
        self.port = tk.StringVar()
        self.selection = tk.StringVar()
        self.target = tk.DoubleVar(value=1500)
        self.target_text = tk.StringVar(value="1500 μs")
        self.confirmed_text = tk.StringVar(value="—")
        self.state_text = tk.StringVar(value="未连接")
        self.message = tk.StringVar(value="先连接串口，确认停止后，再手动启用一个关节。")
        self.keep = tk.BooleanVar(value=True)
        self.stop_on_blur = tk.BooleanVar(value=True)
        self.mechanical_check = tk.BooleanVar(value=False)
        self.measured_angle = tk.StringVar()
        self.note = tk.StringVar()
        self.record_count = tk.StringVar(value="已记录 0 个点")
        self.log_enabled = tk.BooleanVar(value=True)
        self.lower_limit = tk.StringVar(value=str(self.controller.range_min))
        self.upper_limit = tk.StringVar(value=str(self.controller.range_max))
        self.range_notice = tk.StringVar(value=self.controller.range_notice)
        self.displayed_range = None
        root.title("Bittle 舵机调试工具" + (" · 演示模式（不连接硬件）" if demo else ""))
        root.geometry("1000x880")
        root.minsize(900, 800)
        self._build()
        self._refresh_ports()
        root.protocol("WM_DELETE_WINDOW", self._close)
        root.bind("<Escape>", lambda _: self._safe(self.controller.stop))
        self._after_id = root.after(40, self._poll)

    def _build(self):
        style = ttk.Style(self.root)
        style.theme_use("clam")
        style.configure("Title.TLabel", font=("Microsoft YaHei UI", 19, "bold"))
        style.configure("Readout.TLabel", font=("Consolas", 23, "bold"), foreground="#1766b2")
        style.configure("Stop.TButton", font=("Microsoft YaHei UI", 12, "bold"), foreground="#a31515")
        outer = ttk.Frame(self.root, padding=20)
        outer.pack(fill="both", expand=True)
        ttk.Label(outer, text="Bittle · 单舵机调试", style="Title.TLabel").pack(anchor="w")
        ttk.Label(outer, text="选择关节 → 手动启用 → 拖动滑块；ESC 随时发送停止").pack(anchor="w", pady=(4, 12))
        connection = ttk.LabelFrame(outer, text="串口连接", padding=12)
        connection.pack(fill="x")
        self.port_box = ttk.Combobox(connection, textvariable=self.port, width=23, state="readonly")
        self.port_box.pack(side="left")
        self.refresh_button = ttk.Button(connection, text="刷新", command=self._refresh_ports)
        self.refresh_button.pack(side="left", padx=6)
        self.connect_button = ttk.Button(connection, text="连接", command=self._connect)
        self.connect_button.pack(side="left")
        self.disconnect_button = ttk.Button(connection, text="断开", command=self._disconnect, state="disabled")
        self.disconnect_button.pack(side="left", padx=6)
        ttk.Label(connection, text="115200 baud").pack(side="left", padx=8)
        ttk.Label(connection, textvariable=self.state_text).pack(side="right")

        control = ttk.LabelFrame(outer, text="关节与目标脉宽", padding=14)
        control.pack(fill="x", pady=12)
        top = ttk.Frame(control)
        top.pack(fill="x")
        self.labels = [f"H{n} · {JOINT_LABELS[self.joints[n]['joint']]} · GPIO {PINS[n]}" for n in range(1,9)]
        self.selection.set(self.labels[0])
        self.joint_box = ttk.Combobox(top, textvariable=self.selection, values=self.labels, state="readonly", width=30)
        self.joint_box.pack(side="left")
        self.joint_box.bind("<<ComboboxSelected>>", self._select)
        self.arm_button = ttk.Button(top, text="启用所选关节（1500 μs）", command=self._arm, state="disabled")
        self.arm_button.pack(side="left", padx=12)
        self.stop_button = ttk.Button(top, text="停止输出 · ESC", style="Stop.TButton",
                                      command=lambda: self._safe(self.controller.stop), state="disabled")
        self.stop_button.pack(side="right")
        ttk.Checkbutton(control, text="已支撑机身，并确认所选关节在中位附近有活动余量", variable=self.mechanical_check).pack(anchor="w", pady=(12, 4))
        limits_row = ttk.Frame(control)
        limits_row.pack(fill="x", pady=(6, 2))
        ttk.Label(limits_row, text="下限 μs：").pack(side="left")
        self.lower_entry = ttk.Entry(limits_row, textvariable=self.lower_limit, width=7, state="disabled")
        self.lower_entry.pack(side="left")
        ttk.Label(limits_row, text="上限 μs：").pack(side="left", padx=(12, 0))
        self.upper_entry = ttk.Entry(limits_row, textvariable=self.upper_limit, width=7, state="disabled")
        self.upper_entry.pack(side="left")
        self.range_button = ttk.Button(limits_row, text="应用所选关节范围", command=self._apply_range, state="disabled")
        self.range_button.pack(side="left", padx=12)
        ttk.Label(control, textvariable=self.range_notice, foreground="#596579", wraplength=880).pack(anchor="w")
        pose_row = ttk.Frame(control)
        pose_row.pack(fill="x", pady=(8, 0))
        ttk.Button(pose_row, text="导入姿态 CSV", command=self._import_pose).pack(side="left")
        self.pose_button = ttk.Button(pose_row, text="应用所选关节姿态", command=self._apply_pose, state="disabled")
        self.pose_button.pack(side="left", padx=10)
        ttk.Label(pose_row, textvariable=self.pose_text).pack(side="left")
        readings = ttk.Frame(control)
        readings.pack(fill="x", pady=8)
        for title, variable in (("滑块目标", self.target_text), ("设备确认的指令脉宽", self.confirmed_text)):
            frame = ttk.Frame(readings)
            frame.pack(side="left", expand=True)
            ttk.Label(frame, text=title).pack()
            ttk.Label(frame, textvariable=variable, style="Readout.TLabel").pack()
        self.slider = ttk.Scale(control, from_=self.controller.range_min, to=self.controller.range_max,
                                variable=self.target, command=self._slide, state="disabled")
        self.slider.pack(fill="x", pady=4)
        ticks = ttk.Frame(control)
        ticks.pack(fill="x")
        self.lower_label = ttk.Label(ticks, text=f"{self.controller.range_min} μs")
        self.lower_label.pack(side="left")
        ttk.Label(ticks, text="1500 μs 为参考中位，未换算实际角度").pack(side="left", expand=True)
        self.upper_label = ttk.Label(ticks, text=f"{self.controller.range_max} μs")
        self.upper_label.pack(side="right")
        actions = ttk.Frame(control)
        actions.pack(fill="x", pady=(12, 4))
        self.motion_buttons = []
        for label, change in (("−10 μs", -10), ("−1 μs", -1), ("回到 1500 μs", None), ("+1 μs", 1), ("+10 μs", 10)):
            button = ttk.Button(actions, text=label, command=lambda delta=change: self._nudge(delta), state="disabled")
            button.pack(side="left", padx=(0, 7))
            self.motion_buttons.append(button)
        options = ttk.Frame(control)
        options.pack(fill="x", pady=(8, 0))
        ttk.Checkbutton(options, text="自动续期（每次启用最多 120 秒）", variable=self.keep).pack(side="left")
        ttk.Checkbutton(options, text="窗口失去焦点即停止", variable=self.stop_on_blur).pack(side="left", padx=15)
        ttk.Label(control, text="每步最多 5 μs，发送间隔至少 50 ms，收到设备确认后再发下一步。\n"
                  "此处显示指令值，SG90S 没有实际角度反馈。停止 PWM 不等于切断电源。",
                  foreground="#596579").pack(anchor="w", pady=(10, 0))

        ttk.Label(outer, textvariable=self.message, foreground="#a24616", wraplength=870).pack(fill="x", pady=(0, 10))
        calibration = ttk.LabelFrame(outer, text="校准点记录（可选）", padding=10)
        calibration.pack(fill="x")
        ttk.Label(calibration, text="实测关节角 °：").pack(side="left")
        ttk.Entry(calibration, textvariable=self.measured_angle, width=9).pack(side="left")
        ttk.Label(calibration, text="备注：").pack(side="left", padx=(8,0))
        ttk.Entry(calibration, textvariable=self.note, width=20).pack(side="left")
        self.record_button = ttk.Button(calibration, text="记录当前点", command=self._record, state="disabled")
        self.record_button.pack(side="left", padx=8)
        ttk.Button(calibration, text="导出 CSV", command=self._export).pack(side="left")
        ttk.Label(calibration, textvariable=self.record_count).pack(side="right")
        logbar = ttk.Frame(outer)
        logbar.pack(fill="x", pady=(10, 4))
        ttk.Label(logbar, text="串口日志").pack(side="left")
        ttk.Checkbutton(logbar, text="显示原始串口回复", variable=self.log_enabled).pack(side="left", padx=10)
        ttk.Button(logbar, text="清空", command=lambda: self.log.delete("1.0", "end")).pack(side="right")
        self.log = scrolledtext.ScrolledText(outer, height=7, font=("Consolas", 9), wrap="word")
        self.log.pack(fill="both", expand=True)

    def _log(self, text):
        stamp = datetime.now(timezone(timedelta(hours=8))).strftime("%H:%M:%S")
        self.log.insert("end", f"[{stamp}] {text}\n")
        if int(self.log.index("end-1c").split(".")[0]) > 800:
            self.log.delete("1.0", "150.0")
        self.log.see("end")

    def _refresh_ports(self):
        if self.demo:
            ports = ["DEMO（无硬件）"]
        else:
            try:
                from serial.tools import list_ports
                ports = [port.device for port in list_ports.comports()]
            except ImportError:
                ports = []
                self.message.set("缺少 pyserial：请执行 python -m pip install -r desktop/requirements.txt")
        self.port_box.configure(values=ports)
        if ports and self.port.get() not in ports:
            self.port.set(ports[0])
        elif not ports:
            self.port.set("")

    def _send(self, command):
        if self.link is None:
            raise OSError("串口未连接")
        self.link.send(command)
        self._log("→ " + command)

    def _connect(self):
        if self.link:
            return
        if not self.port.get():
            messagebox.showinfo("选择串口", "请先插入设备并刷新串口。", parent=self.root)
            return
        try:
            self.link = DemoLink() if self.demo else SerialLink(self.port.get())
            self.controller.connect()
            self.last_data = time.monotonic()
            self.last_error = ""
            self.mechanical_check.set(False)
            self.message.set("等待主控启动并确认停止，连接后不会自动启用舵机。")
            self._log("已连接 " + self.port.get() + ("；演示模式，无硬件输出" if self.demo else ""))
        except Exception as exc:
            self._lost(str(exc))

    def _disconnect(self):
        if self.link:
            try:
                self.link.send("stop")
            except Exception:
                pass
            try:
                self.link.close()
            except Exception:
                pass
        self.link = None
        self.controller.disconnect()
        self.message.set("已断开；已尽力发送停止，但断连时不能保证设备收到，请检查实物。")
        self._sync()

    def _lost(self, reason):
        self._disconnect()
        self.controller.disconnect("串口异常：" + reason)
        self.message.set(self.controller.error + "。请检查舵机输出，必要时物理断电。")
        self._log(self.message.get())

    def _safe(self, operation):
        try:
            operation()
        except Exception as exc:
            self._lost(str(exc))
        self._sync()

    def _select(self, _=None):
        index = self.labels.index(self.selection.get()) + 1
        self._safe(lambda: self.controller.select(index))
        self.mechanical_check.set(False)
        self.message.set("关节已切换；先确认活动余量，再点击启用。")

    def _arm(self):
        if not self.mechanical_check.get():
            messagebox.showinfo("确认机械位置", "先支撑机身，确认所选关节在 1500 μs 附近有活动余量，再勾选确认项。", parent=self.root)
            return
        self._safe(self.controller.arm)

    def _apply_range(self):
        try:
            lower, upper = int(self.lower_limit.get()), int(self.upper_limit.get())
            self.controller.set_range(lower, upper)
        except ValueError as exc:
            self.message.set("范围未修改：" + str(exc))
            return
        self.mechanical_check.set(False)
        self.message.set(f"H{self.controller.selected} 范围已设为 {lower}～{upper} μs；首次扩大范围先断开连杆验证。")
        self._sync()

    def _slide(self, value):
        if not self.updating:
            self.controller.set_target(float(value))
            self.target_text.set(f"{self.controller.target} μs")

    def _nudge(self, delta):
        self.controller.set_target(1500 if delta is None else self.controller.target + delta)
        self._sync()

    def _import_pose(self):
        self._safe(self.controller.stop)
        path = filedialog.askopenfilename(parent=self.root, title="导入八关节姿态参考（每个关节一个实机记录）",
                                          initialdir=str(HERE.parent), initialfile="servo_calibration_points.csv",
                                          filetypes=[("CSV 文件", "*.csv")])
        if not path:
            return
        try:
            points = read_pose_points(path, self.joints)
        except (ValueError, OSError, csv.Error) as exc:
            self.message.set("导入失败，保留原有参考：" + str(exc))
            return
        self.pose_points = points
        self.message.set("已导入八个姿态点，不会自动运动；启用一个关节后点击应用。")
        self._sync()

    def _apply_pose(self):
        c = self.controller
        point = self.pose_points.get(c.selected)
        if not point or c.active != c.selected:
            return
        pulse = point["pulse_us"]
        if not c.range_min <= pulse <= c.range_max:
            self.message.set(f"参考 {pulse} μs 超出当前范围 {c.range_min}～{c.range_max} μs；未发送或裁剪目标。"
                             "请停止后核对固件与关节限幅。")
            return
        if c.set_target(pulse):
            self.message.set(f"H{c.selected} 将平滑移到记录的 {pulse} μs；只应用当前关节。")
        self._sync()

    def _record(self):
        c = self.controller
        if c.active is None or c.pending or c.confirmed != c.target:
            return
        try:
            angle = float(self.measured_angle.get()) if self.measured_angle.get().strip() else ""
            if angle != "" and not math.isfinite(angle):
                raise ValueError()
        except ValueError:
            self.message.set("实测角度应为有限数值，也可以留空；不会根据脉宽自动猜测角度。")
            return
        row = self.joints[c.active]
        self.records.append(dict(time=datetime.now(timezone(timedelta(hours=8))).isoformat(timespec="seconds"),
                                 mode="demo" if self.demo else "hardware", connector=f"H{c.active}",
                                 joint=row["joint"], gpio=PINS[c.active], commanded_pulse_us=c.confirmed,
                                 measured_angle_deg=angle, note=self.note.get()))
        self.record_count.set(f"已记录 {len(self.records)} 个点")
        self.message.set("已记录指令脉宽；请自行确认实物已停稳，实测角度可以后补。")

    def _export(self):
        if not self.records:
            self.message.set("还没有校准点：启用关节、调节滑块、待指令确认后点击记录。")
            return
        self._safe(self.controller.stop)
        path = filedialog.asksaveasfilename(parent=self.root, title="导出校准点",
                                           defaultextension=".csv", filetypes=[("CSV 文件", "*.csv")],
                                           initialfile="servo_calibration_points.csv")
        if path:
            try:
                with Path(path).open("w", encoding="utf-8-sig", newline="") as stream:
                    writer = csv.DictWriter(stream, fieldnames=list(self.records[0]))
                    writer.writeheader()
                    writer.writerows(self.records)
                self.message.set("已导出 " + path)
            except OSError as exc:
                self.message.set("导出失败：" + str(exc))

    def _sync(self):
        c = self.controller
        connected = self.link is not None and c.connected
        self.connect_button.configure(state="disabled" if connected else "normal")
        self.disconnect_button.configure(state="normal" if connected else "disabled")
        self.port_box.configure(state="disabled" if connected else "readonly")
        self.refresh_button.configure(state="disabled" if connected else "normal")
        self.stop_button.configure(state="normal" if connected else "disabled")
        self.arm_button.configure(state="normal" if c.ready and c.active is None and not c.pending else "disabled")
        range_editable = c.ready and c.active is None and not c.pending
        for widget in [self.lower_entry, self.upper_entry, self.range_button]:
            widget.configure(state="normal" if range_editable else "disabled")
        signature = (c.selected, c.range_min, c.range_max, c.range_notice)
        if self.displayed_range != signature:
            self.displayed_range = signature
            self.lower_limit.set(str(c.range_min))
            self.upper_limit.set(str(c.range_max))
            self.range_notice.set(c.range_notice)
            self.lower_label.configure(text=f"{c.range_min} μs")
            self.upper_label.configure(text=f"{c.range_max} μs")
            self.updating = True
            self.slider.configure(from_=c.range_min, to=c.range_max)
            self.target.set(c.target)
            self.updating = False
        moving_allowed = c.active == c.selected
        self.pose_button.configure(state="normal" if moving_allowed and c.selected in self.pose_points else "disabled")
        point = self.pose_points.get(c.selected)
        self.pose_text.set(f"H{c.selected} 参考：{point['pulse_us']} μs（非实际角度）" if point else "未导入姿态参考")
        for widget in [self.slider, *self.motion_buttons]:
            widget.configure(state="normal" if moving_allowed else "disabled")
        settled = moving_allowed and c.pending is None and c.confirmed == c.target
        self.record_button.configure(state="normal" if settled else "disabled")
        self.updating = True
        if round(self.target.get()) != c.target:
            self.target.set(c.target)
        self.updating = False
        self.target_text.set(f"{c.target} μs")
        self.confirmed_text.set(f"{c.confirmed} μs" if c.confirmed is not None else "—")
        if not connected:
            state = "未连接"
        elif c.active:
            remaining = max(0, int(MAX_SESSION - (time.monotonic()-c.session_started)))
            state = f"H{c.active} 已启用 · 会话剩余 {remaining}s"
        elif c.pending:
            state = "等待设备确认"
        elif c.ready:
            state = "已连接 · 输出关闭"
        else:
            state = "等待设备启动"
        self.state_text.set(state)
        if c.error and c.error != self.last_error:
            self.last_error = c.error
            self.message.set(c.error)
            self._log(c.error)
        elif not c.error:
            self.last_error = ""

    def _poll(self):
        if self.closed:
            return
        try:
            c = self.controller
            if self.link:
                for line in self.link.read_lines():
                    self.last_data = time.monotonic()
                    if self.log_enabled.get():
                        self._log("← " + line)
                    c.handle_line(line)
                if c.active is not None and self.stop_on_blur.get() and self.root.focus_displayof() is None:
                    c.stop("窗口失去焦点，已停止输出；返回后需手动重新启用。")
                c.auto_keep = self.keep.get()
                c.tick()
                if not c.connected:
                    self._lost(c.error or "设备未响应")
                elif time.monotonic()-self.last_data > 8:
                    self._lost("超过 8 秒没有收到设备数据")
            self._sync()
        except Exception as exc:
            self._lost(str(exc))
        self._after_id = self.root.after(40, self._poll)

    def _close(self):
        self.closed = True
        self.root.after_cancel(self._after_id)
        self._disconnect()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demo", action="store_true", help="Simulated device, no serial port or hardware required")
    parser.add_argument("--check-ui", action="store_true", help="Create hidden widgets, validate layout, then close")
    args = parser.parse_args()
    root = tk.Tk()
    if args.check_ui:
        root.withdraw()
    app = ServoApp(root, demo=args.demo or args.check_ui)
    if args.check_ui:
        root.update_idletasks()
        assert len(app.labels) == 8
        assert app.controller.active is None
        # Exercise callbacks and layout with a fake clock/device, never a COM port.
        fake_time = [0.0]
        app.controller.clock = lambda: fake_time[0]
        app._connect()
        assert isinstance(app.link, DemoLink)
        app.link.clock = app.controller.clock
        app.link.last_command = app.link.last_heartbeat = 0
        for line in app.link.read_lines():
            app.controller.handle_line(line)
        fake_time[0] = 4
        app.controller.tick()
        for _ in range(2):
            for line in app.link.read_lines():
                app.controller.handle_line(line)
        assert app.controller.ready
        app._sync()
        assert (app.controller.range_min, app.controller.range_max) == (500, 2500)
        app.lower_limit.set("700")
        app.upper_limit.set("2300")
        app._apply_range()
        assert float(app.slider.cget("from")) == 700
        assert float(app.slider.cget("to")) == 2300
        app.mechanical_check.set(True)
        app._arm()
        for line in app.link.read_lines():
            app.controller.handle_line(line)
        assert app.controller.active == 1
        app._slide("1520")
        for _ in range(5):
            fake_time[0] += 0.1
            app.controller.tick()
            for line in app.link.read_lines():
                app.controller.handle_line(line)
        app._sync()
        assert app.controller.confirmed == 1520
        app.pose_points = {1: {"pulse_us": 2400}}
        app._apply_pose()
        assert app.controller.target == 1520  # Never silently clip an out-of-range saved pose.
        app.pose_points[1]["pulse_us"] = 1520
        app._apply_pose()
        assert app.controller.target == 1520
        app.measured_angle.set("12.5")
        app._record()
        assert len(app.records) == 1 and app.records[0]["mode"] == "demo"
        app.selection.set(app.labels[6])
        app._select()
        assert app.controller.selected == 7 and app.controller.active is None
        app._close()
        print("GUI initialization, range negotiation/editing, demo slider, calibration and connector switch passed; no hardware connected.")
    else:
        root.mainloop()


if __name__ == "__main__":
    main()
