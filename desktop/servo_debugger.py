"""Bittle eight-channel debugger. python desktop/servo_debugger.py [--demo]"""
import argparse
import csv
from datetime import datetime, timedelta, timezone
import math
from pathlib import Path
import time
import tkinter as tk
from tkinter import filedialog, messagebox, scrolledtext, ttk

from controller import MAX_SESSION, PINS
from multi_controller import MultiServoController
from serial_link import DemoLink, SerialLink
from pose_io import read_pose_points

HERE = Path(__file__).resolve().parent
JOINT_LABELS = {
    "FL_hip": "左前髋", "FL_knee": "左前膝", "FR_hip": "右前髋", "FR_knee": "右前膝",
    "RL_hip": "左后髋", "RL_knee": "左后膝", "RR_hip": "右后髋", "RR_knee": "右后膝",
}


def load_joints():
    with (HERE.parent / "firmware/servo_calibration.csv").open(encoding="utf-8-sig", newline="") as stream:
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
        self.root, self.demo = root, demo
        self.link = None
        self.joints = load_joints()
        self.controller = MultiServoController(self._send)
        self.records, self.pose_points, self.cards = [], {}, {}
        self.updating = self.closed = False
        self.last_data, self.last_error = 0.0, ""
        self.port = tk.StringVar()
        self.state_text = tk.StringVar(value="未连接")
        self.message = tk.StringVar(value="八路各自启停；调节其他关节时，已启用关节继续保持。")
        self.range_notice = tk.StringVar()
        self.pose_text = tk.StringVar(value="未导入姿态参考")
        self.keep, self.stop_on_blur = tk.BooleanVar(value=True), tk.BooleanVar(value=True)
        self.mechanical_check = tk.BooleanVar(value=False)
        self.measured_angle, self.note = tk.StringVar(), tk.StringVar()
        self.record_count = tk.StringVar(value="已记录 0 个点")
        self.log_enabled = tk.BooleanVar(value=True)
        root.title("Bittle 八路舵机调试" + (" · 演示模式（无硬件）" if demo else ""))
        root.geometry("1180x970")
        root.minsize(1000, 720)
        self._build()
        self._refresh_ports()
        self._sync()
        root.protocol("WM_DELETE_WINDOW", self._close)
        root.bind("<Escape>", lambda _: self._safe(self.controller.stop))
        self._after_id = root.after(40, self._poll)

    def _build(self):
        style = ttk.Style(self.root)
        style.theme_use("clam")
        style.configure("Title.TLabel", font=("Microsoft YaHei UI", 18, "bold"))
        style.configure("Stop.TButton", foreground="#a31515")
        outer = ttk.Frame(self.root, padding=16)
        outer.pack(fill="both", expand=True)
        title = ttk.Frame(outer)
        title.pack(fill="x")
        ttk.Label(title, text="Bittle · 八路独立调试", style="Title.TLabel").pack(side="left")
        self.stop_button = ttk.Button(title, text="全部停止 · ESC", style="Stop.TButton", command=lambda: self._safe(self.controller.stop))
        self.stop_button.pack(side="right")
        conn = ttk.Frame(outer)
        conn.pack(fill="x", pady=(12, 8))
        self.port_box = ttk.Combobox(conn, textvariable=self.port, width=22, state="readonly")
        self.port_box.pack(side="left")
        self.refresh_button = ttk.Button(conn, text="刷新", command=self._refresh_ports)
        self.refresh_button.pack(side="left", padx=6)
        self.connect_button = ttk.Button(conn, text="连接", command=self._connect)
        self.connect_button.pack(side="left")
        self.disconnect_button = ttk.Button(conn, text="断开", command=self._disconnect)
        self.disconnect_button.pack(side="left", padx=6)
        ttk.Label(conn, text="115200 baud").pack(side="left")
        ttk.Label(conn, textvariable=self.state_text).pack(side="right")
        options = ttk.Frame(outer)
        options.pack(fill="x", pady=4)
        ttk.Checkbutton(options, text="已支撑机身，确认要启用的关节在 1500 μs 附近有余量", variable=self.mechanical_check).pack(side="left")
        ttk.Checkbutton(options, text="自动续期", variable=self.keep).pack(side="left", padx=10)
        ttk.Checkbutton(options, text="失焦全部停止", variable=self.stop_on_blur).pack(side="left")
        ttk.Label(outer, textvariable=self.range_notice, foreground="#526477").pack(anchor="w", pady=4)
        pose = ttk.Frame(outer)
        pose.pack(fill="x", pady=(0, 8))
        ttk.Button(pose, text="导入姿态 CSV", command=self._import_pose).pack(side="left")
        ttk.Label(pose, textvariable=self.pose_text).pack(side="left", padx=10)

        scroll = ttk.Frame(outer)
        scroll.pack(fill="both", expand=True)
        canvas = tk.Canvas(scroll, highlightthickness=0)
        bar = ttk.Scrollbar(scroll, orient="vertical", command=canvas.yview)
        canvas.configure(yscrollcommand=bar.set)
        bar.pack(side="right", fill="y")
        canvas.pack(side="left", fill="both", expand=True)
        cards = ttk.Frame(canvas)
        window = canvas.create_window((0, 0), window=cards, anchor="nw")
        cards.bind("<Configure>", lambda _: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda event: canvas.itemconfigure(window, width=event.width))
        self.root.bind("<MouseWheel>", lambda event: canvas.yview_scroll(-int(event.delta / 120), "units"))
        for col in range(2):
            cards.columnconfigure(col, weight=1)
        for n in range(1, 9):
            self._card(cards, n)
        ttk.Label(outer, textvariable=self.message, foreground="#a24616", wraplength=1100).pack(fill="x", pady=8)
        calibration = ttk.Frame(outer)
        calibration.pack(fill="x")
        ttk.Label(calibration, text="记录选项 · 实测角度 °（可空）：").pack(side="left")
        ttk.Entry(calibration, textvariable=self.measured_angle, width=8).pack(side="left")
        ttk.Label(calibration, text="备注：").pack(side="left", padx=(10, 0))
        ttk.Entry(calibration, textvariable=self.note, width=22).pack(side="left")
        ttk.Button(calibration, text="导出记录 CSV", command=self._export).pack(side="left", padx=8)
        ttk.Label(calibration, textvariable=self.record_count).pack(side="right")
        ttk.Label(outer, text="每步 ≤5 μs，串口发送间隔 ≥50 ms，等待确认后轮流调整；每路启用最多 120 秒。"
                  "指令脉宽不是实际角度，停止 PWM 不切断电源。", foreground="#526477").pack(anchor="w", pady=6)
        logbar = ttk.Frame(outer)
        logbar.pack(fill="x")
        ttk.Checkbutton(logbar, text="显示原始串口日志", variable=self.log_enabled).pack(side="left")
        ttk.Button(logbar, text="清空", command=lambda: self.log.delete("1.0", "end")).pack(side="right")
        self.log = scrolledtext.ScrolledText(outer, height=5, font=("Consolas", 9), wrap="word")
        self.log.pack(fill="x", pady=(4, 0))

    def _card(self, parent, n):
        c = dict(target=tk.DoubleVar(value=1500), readout=tk.StringVar(), state=tk.StringVar(value="关闭"),
                 lower=tk.StringVar(value="500"), upper=tk.StringVar(value="2500"), pose=tk.StringVar(value="无参考"))
        self.cards[n] = c
        box = ttk.LabelFrame(parent, text=f"H{n} · {JOINT_LABELS[self.joints[n]['joint']]} · GPIO {PINS[n]}", padding=10)
        box.grid(row=(n-1)//2, column=(n-1)%2, sticky="nsew", padx=4, pady=4)
        top = ttk.Frame(box)
        top.pack(fill="x")
        ttk.Label(top, textvariable=c['state']).pack(side="left")
        c['stop'] = ttk.Button(top, text="停止本路", command=lambda: self._safe(lambda: self.controller.stop_joint(n)))
        c['stop'].pack(side="right")
        c['arm'] = ttk.Button(top, text="启用 1500 μs", command=lambda: self._arm(n))
        c['arm'].pack(side="right", padx=6)
        ttk.Label(box, textvariable=c['readout'], font=("Consolas", 11)).pack(anchor="w", pady=(8, 0))
        c['slider'] = ttk.Scale(box, from_=500, to=2500, variable=c['target'], command=lambda value: self._slide(n, value))
        c['slider'].pack(fill="x", pady=4)
        actions = ttk.Frame(box)
        actions.pack(fill="x")
        c['motion'] = []
        for text, delta in (("−10", -10), ("−1", -1), ("1500", None), ("+1", 1), ("+10", 10)):
            button = ttk.Button(actions, text=text, width=5, command=lambda d=delta: self._nudge(n, d))
            button.pack(side="left", padx=(0, 4))
            c['motion'].append(button)
        c['pose_button'] = ttk.Button(actions, text="应用参考", command=lambda: self._apply_pose(n))
        c['pose_button'].pack(side="left", padx=4)
        c['record'] = ttk.Button(actions, text="记录", command=lambda: self._record(n))
        c['record'].pack(side="right")
        limits = ttk.Frame(box)
        limits.pack(fill="x", pady=(6, 0))
        ttk.Label(limits, text="范围 μs").pack(side="left")
        c['low_entry'] = ttk.Entry(limits, textvariable=c['lower'], width=6)
        c['low_entry'].pack(side="left", padx=4)
        ttk.Label(limits, text="～").pack(side="left")
        c['high_entry'] = ttk.Entry(limits, textvariable=c['upper'], width=6)
        c['high_entry'].pack(side="left", padx=4)
        c['range_button'] = ttk.Button(limits, text="设定", width=5, command=lambda: self._apply_range(n))
        c['range_button'].pack(side="left")
        ttk.Label(limits, textvariable=c['pose']).pack(side="right")
        c['range_signature'] = None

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
                self.message.set("缺少 pyserial，请安装 desktop/requirements.txt。")
        self.port_box.configure(values=ports)
        if self.port.get() not in ports:
            self.port.set(ports[0] if ports else "")

    def _send(self, command):
        if self.link is None:
            raise OSError("串口未连接")
        self.link.send(command)
        self._log("→ " + command)

    def _connect(self):
        if self.link:
            return
        if not self.port.get():
            messagebox.showinfo("选择串口", "请先选择设备 COM。", parent=self.root)
            return
        try:
            self.link = DemoLink() if self.demo else SerialLink(self.port.get())
            self.controller.connect()
            self.last_data = time.monotonic()
            self.mechanical_check.set(False)
            self.message.set("等待停止确认和八路协议检查，连接后不自动启用任何关节。")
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
        self.mechanical_check.set(False)
        self.message.set("已断开，已尽力发送全部停止；请确认实物状态。")
        self._sync()

    def _lost(self, reason):
        self._disconnect()
        self.controller.disconnect("串口异常：" + reason)
        self.message.set(self.controller.error + "，必要时物理断电。")
        self._log(self.message.get())

    def _safe(self, operation):
        try:
            operation()
        except Exception as exc:
            self._lost(str(exc))
        self._sync()

    def _arm(self, n):
        if not self.mechanical_check.get():
            self.message.set("请先支撑机身，确认待启用关节在 1500 μs 附近有余量，再勾选确认项。")
            return
        self._safe(lambda: self.controller.arm(n))

    def _slide(self, n, value):
        if not self.updating:
            self.controller.set_target(n, float(value))

    def _nudge(self, n, delta):
        j = self.controller.joints[n]
        self.controller.set_target(n, 1500 if delta is None else j.target + delta)
        self._sync()

    def _apply_range(self, n):
        card = self.cards[n]
        try:
            self.controller.set_range(n, int(card['lower'].get()), int(card['upper'].get()))
            self.message.set(f"H{n} 的范围已更新，其他关节继续保持。")
        except ValueError as exc:
            self.message.set("范围未修改：" + str(exc))
        self._sync()

    def _import_pose(self):
        self._safe(self.controller.stop)
        path = filedialog.askopenfilename(parent=self.root, title="导入八关节姿态参考", initialdir=str(HERE.parent),
                                          initialfile="servo_calibration_points.csv", filetypes=[("CSV 文件", "*.csv")])
        if not path:
            return
        try:
            self.pose_points = read_pose_points(path, self.joints)
            self.pose_text.set(Path(path).name + " · 八路参考，不自动运动")
            self.message.set("姿态参考已导入，各路启用后可单独点击应用参考。")
        except (ValueError, OSError, csv.Error) as exc:
            self.message.set("导入失败，保留原有参考：" + str(exc))
        self._sync()

    def _apply_pose(self, n):
        j = self.controller.joints[n]
        point = self.pose_points.get(n)
        if not point or not j.enabled:
            return
        pulse = point['pulse_us']
        if not j.lower <= pulse <= j.upper:
            self.message.set(f"H{n} 参考 {pulse} μs 超出本路范围，未发送或裁剪目标。")
        elif self.controller.set_target(n, pulse):
            self.message.set(f"H{n} 正按小步移到参考 {pulse} μs，其余关节继续保持。")
        self._sync()

    def _record(self, n):
        j = self.controller.joints[n]
        if not j.enabled or self.controller.pending or j.confirmed != j.target:
            return
        try:
            angle = float(self.measured_angle.get()) if self.measured_angle.get().strip() else ""
            if angle != "" and not math.isfinite(angle):
                raise ValueError()
        except ValueError:
            self.message.set("实测角度应为有限数值，也可以留空。")
            return
        row = self.joints[n]
        self.records.append(dict(time=datetime.now(timezone(timedelta(hours=8))).isoformat(timespec="seconds"),
            mode="demo" if self.demo else "hardware", connector=f"H{n}", joint=row['joint'], gpio=PINS[n],
            commanded_pulse_us=j.confirmed, measured_angle_deg=angle, note=self.note.get()))
        self.record_count.set(f"已记录 {len(self.records)} 个点")
        self.message.set(f"已记录 H{n} 指令脉宽；实物是否停稳需观察。")

    def _export(self):
        if not self.records:
            self.message.set("还没有记录，请调好关节后点击对应卡片的记录按钮。")
            return
        self._safe(self.controller.stop)
        path = filedialog.asksaveasfilename(parent=self.root, title="导出校准点", defaultextension=".csv",
            filetypes=[("CSV 文件", "*.csv")], initialfile="servo_calibration_points.csv")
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
        for widget in (self.connect_button, self.refresh_button):
            widget.configure(state="disabled" if connected else "normal")
        self.port_box.configure(state="disabled" if connected else "readonly")
        for widget in (self.disconnect_button, self.stop_button):
            widget.configure(state="normal" if connected else "disabled")
        self.range_notice.set(c.notice)
        for n, card in self.cards.items():
            j = c.joints[n]
            arm_pending = any(r.kind == 'arm' and r.connector == n for r in c.pending.values())
            card['arm'].configure(state="normal" if c.ready and not c.pending and not j.enabled and not j.stopping else "disabled")
            card['stop'].configure(state="normal" if c.ready and not j.stopping and (j.enabled or arm_pending) else "disabled")
            move = c.ready and j.enabled and not j.stopping
            for widget in [card['slider'], *card['motion']]:
                widget.configure(state="normal" if move else "disabled")
            card['pose_button'].configure(state="normal" if move and n in self.pose_points else "disabled")
            editable = c.ready and not c.pending and not j.enabled and not j.stopping
            for key in ('low_entry', 'high_entry', 'range_button'):
                card[key].configure(state="normal" if editable else "disabled")
            if card['range_signature'] != (j.lower, j.upper):
                card['range_signature'] = (j.lower, j.upper)
                card['lower'].set(str(j.lower))
                card['upper'].set(str(j.upper))
                card['slider'].configure(from_=j.lower, to=j.upper)
            self.updating = True
            card['target'].set(j.target)
            self.updating = False
            card['readout'].set(f"目标 {j.target} μs    确认 {str(j.confirmed)+' μs' if j.confirmed is not None else '—'}")
            remaining = max(0, int(MAX_SESSION-(c.clock()-j.started)))
            card['state'].set('停止确认中' if j.stopping else f'已启用 · 剩余 {remaining}s' if j.enabled else '启用确认中' if arm_pending else '关闭')
            point = self.pose_points.get(n)
            card['pose'].set(f"参考 {point['pulse_us']} μs" if point else "无参考")
            settled = move and not c.pending and j.confirmed == j.target
            card['record'].configure(state="normal" if settled else "disabled")
        self.state_text.set("未连接" if not connected else f"已启用 {c.mask.bit_count()}/8 路" if c.mask else
                            "等待确认" if c.pending else "就绪 · 输出关闭" if c.ready else "八路控制未就绪")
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
                if c.active and self.stop_on_blur.get() and self.root.focus_displayof() is None:
                    c.stop("窗口失焦，已停止全部输出，请手动重新启用。")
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


def check_ui(app):
    fake_time = [0.0]
    c = app.controller
    c.clock = lambda: fake_time[0]
    app._connect()
    assert isinstance(app.link, DemoLink)
    app.link.clock = c.clock
    app.link.last_command = app.link.last_heartbeat = 0

    def drain():
        for line in app.link.read_lines():
            c.handle_line(line)

    drain()
    fake_time[0] = 4
    c.tick()
    drain()
    drain()
    assert c.ready and len(app.cards) == 8 and not c.mask
    app.mechanical_check.set(True)
    for n in range(1, 9):
        app._arm(n)
        drain()
    assert c.mask == 255
    app._slide(1, '1520')
    app._slide(8, '1480')
    for _ in range(18):
        fake_time[0] += .06
        c.tick()
        drain()
    assert c.joints[1].confirmed == 1520 and c.joints[8].confirmed == 1480
    app.pose_points = {1: {'pulse_us': 1520}}
    app._apply_pose(1)
    app.measured_angle.set('12.5')
    app._record(1)
    assert len(app.records) == 1 and app.records[0]['mode'] == 'demo'
    app._safe(lambda: c.stop_joint(1))
    drain()
    assert c.mask == 254 and c.joints[8].enabled
    app.cards[1]['lower'].set('700')
    app.cards[1]['upper'].set('2300')
    app._apply_range(1)
    assert float(app.cards[1]['slider'].cget('from')) == 700
    app.pose_points[8] = {'pulse_us': 2600}
    app._apply_pose(8)
    assert c.joints[8].target == 1480
    app._safe(c.stop)
    drain()
    assert c.ready and not c.mask
    app._sync()
    app.root.update_idletasks()
    app._close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--demo', action='store_true')
    parser.add_argument('--check-ui', action='store_true', help='Hidden eight-card UI check; no hardware access')
    args = parser.parse_args()
    root = tk.Tk()
    if args.check_ui:
        root.withdraw()
    app = ServoApp(root, demo=args.demo or args.check_ui)
    if args.check_ui:
        check_ui(app)
        print('Eight-card UI, eight simultaneous channels, independent sliders/stop/range/pose/record and all-stop passed; no hardware connected.')
    else:
        root.mainloop()


if __name__ == '__main__':
    main()
