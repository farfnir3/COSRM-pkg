import argparse
import json
import queue
import time
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
from .model import RateMeter, validate_count, validate_targets
from .transport import RosTransport


class ArmGui:
    def __init__(self, root, demo=False, ros_args=None):
        self.root, self.demo = root, demo
        self.events = queue.Queue()
        self.worker = None
        self.count = 9
        self.control = {}
        self.control_time = self.feedback_time = self.stats_time = 0.0
        self.positions, self.torques = [], []
        self.stats = []
        self.services = (False, False)
        self.feedback_rate = RateMeter()
        self.command_pending = False
        self.control_wait = True
        self.request_sequence = -1
        self.last_message = "等待后台节点与下位机确认配置"
        self.root.title("机械臂控制台" + (" — 演示，不连接硬件" if demo else ""))
        self.root.geometry("1020x790")
        self.root.minsize(840, 660)
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure("TFrame", background="#f3f5f8")
        style.configure("TLabel", background="#f3f5f8", font=("Arial", 11))
        style.configure("Title.TLabel", font=("Arial", 21, "bold"), foreground="#17243b")
        style.configure("Value.TLabel", font=("Arial", 19, "bold"), foreground="#174a80")
        style.configure("TButton", font=("Arial", 11), padding=(12, 8))
        self.main = ttk.Frame(root, padding=20)
        self.main.pack(fill="both", expand=True)
        ttk.Label(self.main, text="机械臂控制台", style="Title.TLabel").pack(anchor="w")
        self.status = ttk.Label(self.main, text="等待连接", foreground="#ad6200")
        self.status.pack(anchor="w", pady=(8, 12))
        config = ttk.Frame(self.main)
        config.pack(fill="x")
        ttk.Label(config, text="电机数量").pack(side="left")
        self.count_var = tk.StringVar(value="9")
        ttk.Spinbox(config, from_=1, to=31, width=5, textvariable=self.count_var).pack(side="left", padx=8)
        self.apply_button = ttk.Button(config, text="应用数量", command=self.apply_count)
        self.apply_button.pack(side="left")
        ttk.Label(config, text="ID：1～N  ·  数量变更需处于锁定状态").pack(side="left", padx=12)
        metrics = ttk.Frame(self.main)
        metrics.pack(fill="x", pady=15)
        self.metric_labels = []
        for title in ("指令下发 / Hz", "完整反馈 / Hz", "GUI 接收 / Hz", "最近反馈 / ms"):
            box = ttk.Frame(metrics, padding=8)
            box.pack(side="left", fill="x", expand=True)
            ttk.Label(box, text=title).pack(anchor="w")
            value = ttk.Label(box, text="—", style="Value.TLabel")
            value.pack(anchor="w", pady=5)
            self.metric_labels.append(value)
        self.bytes_label = ttk.Label(self.main, text="串口流量与错误计数：等待数据")
        self.bytes_label.pack(anchor="w", pady=(0, 8))
        panel = ttk.Frame(self.main)
        panel.pack(fill="both", expand=True)
        self.canvas = tk.Canvas(panel, background="#ffffff", highlightthickness=0)
        scrollbar = ttk.Scrollbar(panel, orient="vertical", command=self.canvas.yview)
        self.canvas.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side="right", fill="y"); self.canvas.pack(side="left", fill="both", expand=True)
        self.rows = ttk.Frame(self.canvas, padding=10)
        self.rows_window = self.canvas.create_window((0, 0), window=self.rows, anchor="nw")
        self.rows.bind("<Configure>", lambda _: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        self.canvas.bind("<Configure>", lambda e: self.canvas.itemconfigure(self.rows_window, width=e.width))
        self.build_rows(9)
        commands = ttk.Frame(self.main)
        commands.pack(fill="x", pady=12)
        self.copy_button = ttk.Button(commands, text="读取当前值 → 填入目标", command=self.copy_current)
        self.copy_button.pack(side="left")
        self.send_button = ttk.Button(commands, text="发送全部目标", command=self.send_targets)
        self.send_button.pack(side="left", padx=8)
        ttk.Button(commands, text="导出当前编码值", command=self.export_current).pack(side="left")
        safety = ttk.Frame(self.main)
        safety.pack(fill="x", pady=(2, 10))
        tk.Button(safety, text="软件急停  [Esc]", command=lambda: self.control_action(1),
                  background="#c62828", foreground="white", activebackground="#a51d1d",
                  activeforeground="white", font=("Arial", 16, "bold"), relief="flat", padx=24, pady=12).pack(side="left", fill="x", expand=True)
        ttk.Button(safety, text="下力矩", command=self.release).pack(side="left", padx=12)
        self.reset_button = ttk.Button(safety, text="解除锁定", command=self.reset)
        self.reset_button.pack(side="left")
        self.message = ttk.Label(self.main, text=self.last_message, wraplength=950)
        self.message.pack(anchor="w", pady=6)
        ttk.Label(self.main, text="软件急停使用电机制动模式，依赖通信，不能替代硬件急停。下力矩后机械臂可能失去支撑。",
                  foreground="#80551d", wraplength=950).pack(anchor="w")
        ttk.Label(self.main, text="修改输入框不会运动；只有点击“发送全部目标”才发送。解除锁定不会自动重发旧目标。",
                  foreground="#546476", wraplength=950).pack(anchor="w", pady=(4, 0))
        root.bind("<Escape>", lambda _: self.control_action(1))
        root.protocol("WM_DELETE_WINDOW", self.close)
        if demo:
            self.control = {"count": 9, "firmware_count": 9, "state": 3, "result": 0, "pending": False,
                            "configured": True, "online": True, "motion_allowed": False, "sequence": 1}
            self.control_wait = False
            self.services = (True, True)
        else:
            self.worker = RosTransport(self.events, ros_args)
            self.worker.start()
        self.tick()

    def build_rows(self, count):
        for widget in self.rows.winfo_children(): widget.destroy()
        self.count = count
        self.target_vars, self.position_labels, self.torque_labels, self.entries = [], [], [], []
        for column, text in enumerate(("电机 ID", "当前编码值", "目标编码值  0～10000", "当前力矩原始值")):
            ttk.Label(self.rows, text=text, font=("Arial", 11, "bold")).grid(row=0, column=column, padx=12, pady=10, sticky="w")
            self.rows.columnconfigure(column, weight=1)
        for i in range(count):
            ttk.Label(self.rows, text=f"M{i+1}").grid(row=i+1, column=0, padx=12, pady=5, sticky="w")
            position = ttk.Label(self.rows, text="—")
            position.grid(row=i+1, column=1, padx=12, sticky="w")
            target = tk.StringVar()
            entry = ttk.Entry(self.rows, textvariable=target, width=16)
            entry.grid(row=i+1, column=2, padx=12, pady=5, sticky="ew")
            torque = ttk.Label(self.rows, text="—")
            torque.grid(row=i+1, column=3, padx=12, sticky="w")
            self.target_vars.append(target); self.entries.append(entry)
            self.position_labels.append(position); self.torque_labels.append(torque)
        self.positions, self.torques = [], []
        self.feedback_time = 0.0
        self.feedback_rate = RateMeter()

    def fresh(self):
        return len(self.positions) == self.count and time.monotonic()-self.feedback_time < 1.0

    def log(self, text):
        self.last_message = text
        self.message.configure(text=text)

    def apply_count(self):
        try: count = validate_count(self.count_var.get())
        except ValueError as error: self.log(str(error)); return
        if self.control.get("state") == 0:
            self.log("请先急停或下力矩，再修改数量"); return
        self.control_action(0, count)

    def control_action(self, action, count=None):
        count = self.count if count is None else count
        self.control_wait = True
        self.request_sequence = self.control.get("sequence", -1)
        if self.demo:
            self.control.update(count=count, firmware_count=count, state={0:3,1:1,2:2,3:0}[action],
                                motion_allowed=action==3, configured=True, sequence=self.request_sequence+1)
            if count != self.count: self.build_rows(count)
            self.control_wait = False
            self.log("演示操作：未向任何硬件发送指令")
        else:
            self.worker.send("control", (action, count))
            self.log("正在请求下位机确认…" if action not in (1,2) else "已禁止界面发送运动目标，正在发送停止请求…")
        self.command_pending = False

    def release(self):
        if messagebox.askyesno("下力矩", "停止模式将取消位置保持，机械臂可能下落。确认已支撑机械臂并发送？", parent=self.root):
            self.control_action(2)

    def reset(self):
        if messagebox.askyesno("解除运动锁定", "确认外部轨迹源已停止？解除锁定不会自动运动，随后可重新发送目标。", parent=self.root):
            self.control_action(3)

    def copy_current(self):
        if not self.fresh(): self.log("没有新鲜、完整的反馈，不能读取到目标框"); return
        for variable, value in zip(self.target_vars, self.positions): variable.set(str(value))
        self.log("当前编码值已填入；尚未发送运动指令")

    def send_targets(self):
        if self.control_wait or not self.control.get("motion_allowed") or not self.fresh():
            self.log("需要连接正常、反馈新鲜并解除锁定后才能发送"); return
        if self.command_pending: return
        try: values = validate_targets([x.get() for x in self.target_vars], self.count)
        except ValueError as error: self.log(str(error)); return
        if self.demo:
            self.positions = values; self.log("演示目标已更新；未连接硬件")
        else:
            self.command_pending = True
            self.worker.send("angles", values)
            self.log("正在发送位置指令…")

    def export_current(self):
        if not self.fresh(): self.log("反馈超时，不能导出为当前值"); return
        snapshot = {"motor_count": self.count, "motor_ids": list(range(1,self.count+1)),
                    "position": self.positions[:], "torque_raw": self.torques[:], "captured_at": time.strftime("%Y-%m-%d %H:%M:%S")}
        path = filedialog.asksaveasfilename(parent=self.root, defaultextension=".json", initialfile="motor_snapshot.json",
                                          filetypes=[("JSON", "*.json")])
        if path:
            try:
                with open(path, "w", encoding="utf-8") as stream: json.dump(snapshot, stream, ensure_ascii=False, indent=2)
                self.log("已导出读取时刻的编码值快照")
            except OSError as error: self.log(f"导出失败：{error}")

    def tick(self):
        now = time.monotonic()
        if self.demo:
            self.control_time = self.stats_time = self.feedback_time = now
            if not self.positions: self.positions = [3500+i*10 for i in range(self.count)]; self.torques = [0]*self.count
            self.stats = [0.0, 50.0, 0.0, 6000.0, 0.0]
            self.feedback_rate.add(now)
        for _ in range(500):
            try: kind, value, stamp = self.events.get_nowait()
            except queue.Empty: break
            if kind == "control":
                self.control, self.control_time = value, stamp
                if value.get("configured") and value.get("count") != self.count:
                    self.build_rows(value["count"]); self.count_var.set(str(self.count))
                if value.get("sequence") != self.request_sequence and not value.get("pending"):
                    self.control_wait = False
            elif kind == "feedback":
                if len(value[0]) == len(value[1]) == self.count:
                    self.positions, self.torques = value
                    self.feedback_time = stamp; self.feedback_rate.add(stamp)
            elif kind == "stats": self.stats, self.stats_time = value, stamp
            elif kind == "services": self.services = value
            elif kind == "result":
                request_kind, ok, text = value
                if request_kind == "angles": self.command_pending = False
                self.log(text)
            elif kind == "fatal":
                self.services = (False, False); self.log("ROS 连接失败："+value)
        alive = now-self.control_time < 1.0 and self.control.get("online", False)
        fresh = self.fresh()
        allowed = alive and fresh and self.control.get("motion_allowed", False) and not self.control_wait
        states = {0:"可发送目标", 1:"软件急停锁定（制动指令已处理）", 2:"下力矩锁定（停止指令已处理）", 3:"运动锁定"}
        label = states.get(self.control.get("state"), "等待配置") if alive else "连接未知 / 下位机状态超时"
        if alive and not self.control.get("configured"):
            label = "数量尚未确认，请在锁定状态下应用数量"
        elif alive and self.control.get("state") == 0 and not self.control.get("motion_allowed"):
            label = "后台已禁止运动，请检查反馈后重新解锁"
        if self.control.get("pending") or self.control_wait: label += " · 等待确认"
        if alive and not fresh: label += " · 完整反馈超时"
        if self.control.get("result", 0): label += " · 下位机报告控制错误"
        if self.demo: label = "演示模式，无硬件连接 · " + label
        self.status.configure(text=label, foreground="#20734a" if allowed else "#b05a14")
        self.send_button.configure(state="normal" if allowed and self.services[0] and not self.command_pending else "disabled")
        self.copy_button.configure(state="normal" if fresh else "disabled")
        self.apply_button.configure(state="normal" if self.services[1] and self.control.get("state") != 0 and not self.control.get("pending") else "disabled")
        self.reset_button.configure(state="normal" if alive and self.control.get("configured") and not self.control.get("pending") and self.services[1] else "disabled")
        if len(self.positions) == self.count:
            for i in range(self.count):
                self.position_labels[i].configure(text=str(self.positions[i]), foreground="#17243b" if fresh else "#9a9a9a")
                self.torque_labels[i].configure(text=str(self.torques[i]), foreground="#17243b" if fresh else "#9a9a9a")
        metrics_fresh = now-self.stats_time < 2.0 and alive and len(self.stats) >= 5
        self.metric_labels[0].configure(text=f"{self.stats[0]:.1f}" if metrics_fresh else "—")
        self.metric_labels[1].configure(text=f"{self.stats[1]:.1f}" if metrics_fresh else "—")
        self.metric_labels[2].configure(text=f"{self.feedback_rate.rate(now):.1f}" if alive else "—")
        self.metric_labels[3].configure(text=f"{(now-self.feedback_time)*1000:.0f}" if self.feedback_time else "—")
        self.bytes_label.configure(text=(f"串口 TX {self.stats[2]:.0f} B/s  ·  RX {self.stats[3]:.0f} B/s  ·  累计读写错误 {self.stats[4]:.0f}" if metrics_fresh else "串口流量与错误计数：无新鲜统计"))
        self.root.after(50, self.tick)

    def close(self):
        if not self.demo and not messagebox.askyesno("退出控制台", "关闭窗口不会自动下力矩或停止其他控制源。确认已处理机械臂状态并退出？", parent=self.root): return
        if self.worker: self.worker.stop_event.set()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description="Mechanical arm GUI")
    parser.add_argument("--demo", action="store_true", help="Preview without ROS or hardware")
    args, ros_args = parser.parse_known_args()
    root = tk.Tk()
    ArmGui(root, demo=args.demo, ros_args=ros_args)
    root.mainloop()

if __name__ == "__main__": main()
