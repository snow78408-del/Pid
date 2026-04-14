from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
import math
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import cv2
import numpy as np

try:
    from serial.tools import list_ports
except Exception:
    list_ports = None

from .data_logger import ControlDataLogger, LogRow
from .pid_logic import DualLoopFlowController, FlowLimitConfig, MetricSnapshot, TargetConfig
from .pump_adapters import MockPumpAdapter, PumpFlowState, PumpInitConfig, create_pump_adapter
from .vision_engine import DropletVisionEngine, VisionMetrics


@dataclass
class RuntimeState:
    initialized: bool = False
    pid_enabled: bool = False
    source_type: str = "local"


class IntegratedPIDApp(tk.Tk):
    def __init__(self, project_dir: Path) -> None:
        super().__init__()
        self.project_dir = Path(project_dir)
        self.output_dir = self.project_dir / "outputs"
        self.title("设定参数")
        self.geometry("1200x820")
        self.minsize(1080, 720)
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        # Use ASCII window id for OpenCV backend stability, and set Chinese
        # display title explicitly to avoid mojibake on some systems.
        self.cv_window_id = "droplet_detection_window"
        self.cv_window_title = "液滴识别窗口"
        # Match legacy layout feeling (around 860x680 visual area) and keep
        # window from becoming oversized on smaller screens.
        self.cv_window_size = (980, 720)

        self.state = RuntimeState()
        self.stop_event = threading.Event()
        self.worker_thread: threading.Thread | None = None

        self.vision_engine: DropletVisionEngine | None = None
        self.controller: DualLoopFlowController | None = None
        self.pump_adapter = MockPumpAdapter()
        self.logger: ControlDataLogger | None = None
        self.current_flow = PumpFlowState(0.0, 0.0, 0.0, 0.0)
        self.last_metrics = VisionMetrics(0, 0, 0.0, 0.0, 0.0, 0)
        self.capture = None

        self._build_vars()
        self._build_ui()
        self._show_page("target")
        self._refresh_port_list()
        self._on_source_change()

    def _build_vars(self) -> None:
        self.target_diameter_var = tk.DoubleVar(value=50.0)
        self.target_single_rate_var = tk.DoubleVar(value=65.0)
        self.pixel_to_um_var = tk.DoubleVar(value=1.0)

        self.source_var = tk.StringVar(value="local")
        self.video_path_var = tk.StringVar(value="")
        self.camera_index_var = tk.IntVar(value=0)

        self.adapter_var = tk.StringVar(value="ts")
        self.port_var = tk.StringVar(value="")
        self.addr_var = tk.IntVar(value=1)
        self.baud_var = tk.IntVar(value=1200)
        self.timeout_var = tk.DoubleVar(value=1.0)
        self.transport_var = tk.StringVar(value="serial")
        self.parity_var = tk.StringVar(value="E")

        self.status_var = tk.StringVar(value="Waiting")
        self.metric_text_var = tk.StringVar(value="Total=0 | SingleRate=0.00% | AvgDiameter=0.00um")
        self.flow_text_var = tk.StringVar(value="Q1=0.00  Q2=0.00  Q3=0.00  Q4=0.00")
        self.pump_monitor_var = tk.StringVar(value="Pump monitor: not connected")

    def _build_ui(self) -> None:
        self.root_frame = ttk.Frame(self, padding=12)
        self.root_frame.pack(fill=tk.BOTH, expand=True)

        header = ttk.Frame(self.root_frame)
        header.pack(fill=tk.X)
        ttk.Label(header, text="微流控液滴识别 + PID 反馈控制", font=("Microsoft YaHei UI", 14, "bold")).pack(side=tk.LEFT)
        ttk.Label(header, textvariable=self.status_var, foreground="#2b7a0b").pack(side=tk.RIGHT)

        self.page_target = ttk.Frame(self.root_frame)
        self.page_source = ttk.Frame(self.root_frame)
        self.page_runtime = ttk.Frame(self.root_frame)

        self._build_target_page(self.page_target)
        self._build_source_page(self.page_source)
        self._build_runtime_page(self.page_runtime)

    def _build_target_page(self, parent: ttk.Frame) -> None:
        box = ttk.LabelFrame(parent, text="目标参数", padding=16)
        box.pack(fill=tk.BOTH, expand=True, pady=20)

        ttk.Label(box, text="目标液滴平均直径 (um)").grid(row=0, column=0, sticky="e", pady=8, padx=8)
        ttk.Entry(box, textvariable=self.target_diameter_var, width=16).grid(row=0, column=1, sticky="w", pady=8)

        ttk.Label(box, text="目标单胞率 (%)").grid(row=1, column=0, sticky="e", pady=8, padx=8)
        ttk.Entry(box, textvariable=self.target_single_rate_var, width=16).grid(row=1, column=1, sticky="w", pady=8)

        ttk.Label(box, text="像素转微米系数 (um/px)").grid(row=2, column=0, sticky="e", pady=8, padx=8)
        ttk.Entry(box, textvariable=self.pixel_to_um_var, width=16).grid(row=2, column=1, sticky="w", pady=8)

        ttk.Button(box, text="下一步：选择视频来源", command=self._to_source_page).grid(row=3, column=0, columnspan=2, pady=18)

    def _build_source_page(self, parent: ttk.Frame) -> None:
        box = ttk.LabelFrame(parent, text="视频来源与泵设置", padding=16)
        box.pack(fill=tk.BOTH, expand=True, pady=20)

        ttk.Radiobutton(box, text="本地视频", variable=self.source_var, value="local", command=self._on_source_change).grid(row=0, column=0, sticky="w")
        ttk.Radiobutton(box, text="实时摄像头", variable=self.source_var, value="realtime", command=self._on_source_change).grid(row=0, column=1, sticky="w")

        ttk.Label(box, text="本地视频路径").grid(row=1, column=0, sticky="e", pady=6, padx=8)
        ttk.Entry(box, textvariable=self.video_path_var, width=56).grid(row=1, column=1, sticky="w", pady=6)
        ttk.Button(box, text="浏览", command=self._browse_video).grid(row=1, column=2, padx=8, pady=6)

        ttk.Label(box, text="Camera Index").grid(row=2, column=0, sticky="e", pady=6, padx=8)
        self.camera_spin = ttk.Spinbox(box, from_=0, to=10, textvariable=self.camera_index_var, width=10)
        self.camera_spin.grid(row=2, column=1, sticky="w", pady=6)

        sep = ttk.Separator(box, orient=tk.HORIZONTAL)
        sep.grid(row=3, column=0, columnspan=3, sticky="ew", pady=10)

        ttk.Label(box, text="Pump Adapter").grid(row=4, column=0, sticky="e", pady=6, padx=8)
        ttk.Combobox(box, textvariable=self.adapter_var, values=["ts", "mock"], state="readonly", width=12).grid(row=4, column=1, sticky="w", pady=6)

        ttk.Label(box, text="Transport").grid(row=5, column=0, sticky="e", pady=6, padx=8)
        ttk.Combobox(box, textvariable=self.transport_var, values=["serial"], state="readonly", width=12).grid(row=5, column=1, sticky="w", pady=6)

        ttk.Label(box, text="串口端口").grid(row=6, column=0, sticky="e", pady=6, padx=8)
        self.port_combo = ttk.Combobox(box, textvariable=self.port_var, width=16)
        self.port_combo.grid(row=6, column=1, sticky="w", pady=6)
        ttk.Button(box, text="刷新串口", command=self._refresh_port_list).grid(row=6, column=2, padx=8, pady=6, sticky="w")

        ttk.Label(box, text="地址").grid(row=7, column=0, sticky="e", pady=6, padx=8)
        ttk.Spinbox(box, from_=1, to=31, textvariable=self.addr_var, width=10).grid(row=7, column=1, sticky="w", pady=6)

        ttk.Label(box, text="Baudrate").grid(row=8, column=0, sticky="e", pady=6, padx=8)
        ttk.Combobox(box, textvariable=self.baud_var, values=[1200, 9600, 19200, 115200], width=12, state="readonly").grid(row=8, column=1, sticky="w", pady=6)

        ttk.Label(box, text="Parity").grid(row=9, column=0, sticky="e", pady=6, padx=8)
        ttk.Combobox(box, textvariable=self.parity_var, values=["E", "N", "O"], state="readonly", width=12).grid(row=9, column=1, sticky="w", pady=6)

        ttk.Label(box, text="超时 (s)").grid(row=10, column=0, sticky="e", pady=6, padx=8)
        ttk.Entry(box, textvariable=self.timeout_var, width=12).grid(row=10, column=1, sticky="w", pady=6)

        actions = ttk.Frame(box)
        actions.grid(row=11, column=0, columnspan=3, pady=16, sticky="ew")
        ttk.Button(actions, text="上一步", command=lambda: self._show_page("target")).pack(side=tk.LEFT, padx=4)
        ttk.Button(actions, text="开始识别", command=self._start_pipeline).pack(side=tk.LEFT, padx=10)

    def _build_runtime_page(self, parent: ttk.Frame) -> None:
        box = ttk.LabelFrame(parent, text="液滴识别窗口", padding=16)
        box.pack(fill=tk.BOTH, expand=True, pady=20)

        ttk.Label(box, textvariable=self.metric_text_var, font=("Consolas", 11)).pack(anchor="w", pady=6)
        ttk.Label(box, textvariable=self.flow_text_var, font=("Consolas", 11)).pack(anchor="w", pady=6)
        ttk.Label(box, textvariable=self.pump_monitor_var, font=("Consolas", 10)).pack(anchor="w", pady=6)
        ttk.Label(box, text="按 q（或关闭识别窗口）可停止。", foreground="#555").pack(anchor="w", pady=6)

        btns = ttk.Frame(box)
        btns.pack(anchor="w", pady=10)
        self.btn_init = ttk.Button(btns, text="初始化", command=self._open_init_dialog)
        self.btn_init.pack(side=tk.LEFT, padx=(0, 8))
        self.btn_toggle_pid = ttk.Button(btns, text="暂停 PID", command=self._toggle_pid)
        self.btn_toggle_pid.pack(side=tk.LEFT, padx=(0, 8))
        ttk.Button(btns, text="停止", command=self._stop_pipeline).pack(side=tk.LEFT)

    def _show_page(self, name: str) -> None:
        for page in (self.page_target, self.page_source, self.page_runtime):
            page.pack_forget()
        if name == "target":
            self.title("设定参数")
            self.page_target.pack(fill=tk.BOTH, expand=True)
        elif name == "source":
            self.title("视频来源选择")
            self.page_source.pack(fill=tk.BOTH, expand=True)
        else:
            self.title("液滴识别窗口")
            self.page_runtime.pack(fill=tk.BOTH, expand=True)

    def _to_source_page(self) -> None:
        if self.target_diameter_var.get() <= 0:
            messagebox.showerror("参数错误", "目标液滴直径必须 > 0")
            return
        if not (0 <= self.target_single_rate_var.get() <= 100):
            messagebox.showerror("参数错误", "目标单胞率必须在 [0, 100]")
            return
        if self.pixel_to_um_var.get() <= 0:
            messagebox.showerror("参数错误", "像素转微米系数必须 > 0")
            return
        self._show_page("source")

    def _on_source_change(self) -> None:
        is_local = self.source_var.get() == "local"
        self.camera_spin.configure(state="disabled" if is_local else "normal")
        self.port_combo.configure(state="disabled" if is_local else "normal")

    def _refresh_port_list(self) -> None:
        if list_ports is None:
            return
        ports = [p.device for p in list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    def _browse_video(self) -> None:
        path = filedialog.askopenfilename(
            title="选择视频",
            filetypes=[("Video", "*.mp4 *.avi *.mov *.mkv"), ("All files", "*.*")],
        )
        if path:
            self.video_path_var.set(path)

    @staticmethod
    def _is_valid_frame(frame: np.ndarray | None) -> bool:
        return frame is not None and getattr(frame, "size", 0) > 0

    def _open_camera_capture(self, preferred_index: int) -> tuple[cv2.VideoCapture | None, str]:
        """
        Robust camera open on Windows:
        1) try preferred index with DSHOW/MSMF/default
        2) fallback to nearby indices 0/1/2
        """
        candidates: list[tuple[int, int | None, str]] = []
        idxs = [int(preferred_index)]
        for alt in (0, 1, 2):
            if alt not in idxs:
                idxs.append(alt)

        for idx in idxs:
            if hasattr(cv2, "CAP_DSHOW"):
                candidates.append((idx, int(cv2.CAP_DSHOW), "DSHOW"))
            if hasattr(cv2, "CAP_MSMF"):
                candidates.append((idx, int(cv2.CAP_MSMF), "MSMF"))
            candidates.append((idx, None, "DEFAULT"))

        tried: list[str] = []
        for idx, backend, backend_name in candidates:
            cap = None
            try:
                if backend is None:
                    cap = cv2.VideoCapture(idx)
                else:
                    cap = cv2.VideoCapture(idx, backend)
                if not cap or not cap.isOpened():
                    tried.append(f"{backend_name}@{idx}:open_fail")
                    if cap is not None:
                        cap.release()
                    continue

                # Quick read probe to avoid false-open state.
                ok, frame = cap.read()
                if ok and self._is_valid_frame(frame):
                    return cap, f"{backend_name}@{idx}"

                tried.append(f"{backend_name}@{idx}:read_fail")
                cap.release()
            except Exception as e:
                tried.append(f"{backend_name}@{idx}:{e}")
                try:
                    if cap is not None:
                        cap.release()
                except Exception:
                    pass

        return None, "; ".join(tried[:8])

    def _start_pipeline(self) -> None:
        self.stop_event.clear()
        self.controller = None
        self.state = RuntimeState(initialized=False, pid_enabled=False, source_type=self.source_var.get())
        self.current_flow = PumpFlowState(0.0, 0.0, 0.0, 0.0)
        self.last_metrics = VisionMetrics(0, 0, 0.0, 0.0, 0.0, 0)
        self.logger = ControlDataLogger(self.output_dir)
        self.pump_monitor_var.set("泵监测: 未初始化")

        try:
            self.vision_engine = DropletVisionEngine(project_dir=self.project_dir)
        except Exception as e:
            messagebox.showerror("启动失败", f"视觉模块加载失败:\n{e}")
            return

        if self.state.source_type == "local":
            video_path = self.video_path_var.get().strip()
            if not video_path:
                messagebox.showerror("启动失败", "请选择本地视频文件")
                return
            self.capture = cv2.VideoCapture(video_path)
            self.pump_adapter = MockPumpAdapter()
            self.btn_init.configure(state="disabled")
            self.btn_toggle_pid.configure(state="disabled")
            self.status_var.set("Local video mode (PID disabled)")
        else:
            preferred_idx = int(self.camera_index_var.get())
            self.capture, cam_detail = self._open_camera_capture(preferred_idx)
            self.btn_init.configure(state="normal")
            self.btn_toggle_pid.configure(state="disabled")
            if self.capture is not None:
                self.status_var.set(f"实时模式，等待初始化（摄像头: {cam_detail}）")
            else:
                self.status_var.set("实时模式：摄像头打开失败")
            if self.adapter_var.get().strip().lower() == "ts" and not self.port_var.get().strip():
                messagebox.showerror("启动失败", "实时模式下使用 TS 泵时必须选择串口端口")
                return
            self.pump_adapter = create_pump_adapter(
                adapter_name=self.adapter_var.get(),
                project_dir=self.project_dir,
                port=self.port_var.get().strip(),
                addr=int(self.addr_var.get()),
                baudrate=int(self.baud_var.get()),
                timeout=float(self.timeout_var.get()),
                transport_name=self.transport_var.get().strip(),
                parity=self.parity_var.get().strip(),
            )

        if not self.capture or not self.capture.isOpened():
            if self.state.source_type == "realtime":
                messagebox.showerror(
                    "摄像头打开失败",
                    "无法打开摄像头。\n"
                    "请先关闭其它占用摄像头的软件（微信/QQ/浏览器/相机），"
                    "并尝试切换摄像头索引 0/1/2。",
                )
            else:
                messagebox.showerror("Startup failed", "Cannot open video source")
            return

        self._show_page("runtime")
        self.worker_thread = threading.Thread(target=self._pipeline_loop, daemon=True)
        self.worker_thread.start()

    @staticmethod
    def _format_snapshot(snapshot: dict[str, object]) -> str:
        lines: list[str] = []
        lines.append(
            f"状态: {'OK' if (snapshot.get('ok') or snapshot.get('ready_for_init')) else 'FAIL'} | "
            f"{snapshot.get('detail', '')}"
        )

        run_state = snapshot.get("run_state") if isinstance(snapshot, dict) else None
        if isinstance(run_state, dict):
            lines.append(
                "RSE: sys=0x{0:02X}, q=0x{1:02X}".format(
                    int(run_state.get("sys_runstate", 0)) & 0xFF,
                    int(run_state.get("q_runstate", 0)) & 0xFF,
                )
            )
        else:
            lines.append("RSE: N/A")

        system_state = snapshot.get("system_state") if isinstance(snapshot, dict) else None
        if isinstance(system_state, dict):
            lines.append(
                "RSS: enable=0x{0:02X}, copy=0x{1:02X}".format(
                    int(system_state.get("enable_mask", 0)) & 0xFF,
                    int(system_state.get("copy_mask", 0)) & 0xFF,
                )
            )
        else:
            lines.append("RSS: N/A")

        channels = snapshot.get("channels") if isinstance(snapshot, dict) else None
        channel_errors = snapshot.get("channel_errors") if isinstance(snapshot, dict) else None
        if not isinstance(channels, dict):
            channels = {}
        if not isinstance(channel_errors, dict):
            channel_errors = {}

        for ch in (1, 2, 3, 4):
            info = channels.get(ch)
            if isinstance(info, dict):
                lines.append(
                    "CH{0}: flow={1:.2f} ul/min, total={2:.1f} ul, t={3:.2f} min".format(
                        ch,
                        float(info.get("flow_ul_min", 0.0)),
                        float(info.get("total_volume_ul", 0.0)),
                        float(info.get("infuse_min", 0.0)),
                    )
                )
            else:
                err = channel_errors.get(ch, "N/A")
                lines.append(f"CH{ch}: {err}")

        return "\n".join(lines)

    @staticmethod
    def _snapshot_summary(snapshot: dict[str, object]) -> str:
        if not isinstance(snapshot, dict):
            return "泵监测: 数据格式错误"
        if not snapshot.get("ok") and not snapshot.get("ready_for_init"):
            return f"泵监测: FAIL | {snapshot.get('detail', '')}"

        run_state = snapshot.get("run_state") if isinstance(snapshot.get("run_state"), dict) else {}
        channels = snapshot.get("channels") if isinstance(snapshot.get("channels"), dict) else {}

        def _flow(ch: int) -> float:
            info = channels.get(ch)
            if isinstance(info, dict):
                return float(info.get("flow_ul_min", 0.0))
            return 0.0

        return (
            f"泵监测: sys=0x{int(run_state.get('sys_runstate', 0)) & 0xFF:02X} "
            f"Q1={_flow(1):.2f} Q2={_flow(2):.2f} Q3={_flow(3):.2f} Q4={_flow(4):.2f}"
        )

    def _open_init_dialog(self) -> None:
        if self.state.source_type != "realtime":
            return

        dlg = tk.Toplevel(self)
        dlg.title("初始化参数设置")
        dlg.geometry("640x560")
        dlg.transient(self)
        dlg.grab_set()

        ratio_var = tk.StringVar(value="0.1")
        q12_var = tk.DoubleVar(value=20.0)
        q3_var = tk.DoubleVar(value=50.0)
        q4_var = tk.DoubleVar(value=0.0)
        vol_var = tk.DoubleVar(value=1000.0)

        frm = ttk.Frame(dlg, padding=12)
        frm.pack(fill=tk.BOTH, expand=True)

        ttk.Label(frm, text="Q2:Q1 比例 (支持 0.1 / 1:0 / 0:1)").grid(row=0, column=0, sticky="e", pady=6, padx=6)
        ttk.Entry(frm, textvariable=ratio_var, width=14).grid(row=0, column=1, sticky="w")
        ttk.Label(frm, text="Q1+Q2 (ul/min)").grid(row=1, column=0, sticky="e", pady=6, padx=6)
        ttk.Entry(frm, textvariable=q12_var, width=14).grid(row=1, column=1, sticky="w")
        ttk.Label(frm, text="Q3 (ul/min)").grid(row=2, column=0, sticky="e", pady=6, padx=6)
        ttk.Entry(frm, textvariable=q3_var, width=14).grid(row=2, column=1, sticky="w")
        ttk.Label(frm, text="Q4 (ul/min)").grid(row=3, column=0, sticky="e", pady=6, padx=6)
        ttk.Entry(frm, textvariable=q4_var, width=14).grid(row=3, column=1, sticky="w")
        ttk.Label(frm, text="每通道灌注总量 (ul)").grid(row=4, column=0, sticky="e", pady=6, padx=6)
        ttk.Entry(frm, textvariable=vol_var, width=14).grid(row=4, column=1, sticky="w")

        ttk.Separator(frm, orient=tk.HORIZONTAL).grid(row=5, column=0, columnspan=4, sticky="ew", pady=10)

        ttk.Label(frm, text="硬件查询与回读（初始化前必须成功）", font=("Microsoft YaHei UI", 10, "bold")).grid(
            row=6, column=0, columnspan=4, sticky="w", pady=(0, 6)
        )

        snapshot_text = tk.Text(frm, width=78, height=14, wrap="word")
        snapshot_text.grid(row=7, column=0, columnspan=4, sticky="nsew", pady=4)
        snapshot_text.insert("1.0", "尚未查询泵状态")
        snapshot_text.configure(state="disabled")

        frm.rowconfigure(7, weight=1)
        frm.columnconfigure(3, weight=1)

        snapshot_state = {"ok": False, "ready": False}
        init_state = {"busy": False}

        def _set_snapshot_text(text: str) -> None:
            snapshot_text.configure(state="normal")
            snapshot_text.delete("1.0", tk.END)
            snapshot_text.insert("1.0", text)
            snapshot_text.configure(state="disabled")

        def _query_snapshot(show_error: bool = True) -> bool:
            self.status_var.set("正在查询泵硬件状态并回读...")
            try:
                snapshot = self.pump_adapter.read_snapshot()
                snapshot_state["ok"] = bool(snapshot.get("ok"))
                snapshot_state["ready"] = bool(snapshot.get("ready_for_init", snapshot.get("ok")))
                _set_snapshot_text(self._format_snapshot(snapshot))
                self.pump_monitor_var.set(self._snapshot_summary(snapshot))
                if snapshot_state["ready"]:
                    self.status_var.set("Pump query succeeded")
                    return True
                self.status_var.set("Pump query failed")
                if show_error:
                    messagebox.showerror("查询失败", str(snapshot.get("detail", "未知错误")))
                return False
            except Exception as e:
                snapshot_state["ok"] = False
                snapshot_state["ready"] = False
                self.status_var.set("Pump query exception")
                if show_error:
                    messagebox.showerror("查询失败", str(e))
                return False

        def on_confirm() -> None:
            if init_state["busy"]:
                return
            ratio_text = ratio_var.get().strip()
            try:
                if ":" in ratio_text:
                    left, right = ratio_text.split(":", 1)
                    q2_part = float(left.strip())
                    q1_part = float(right.strip())
                    if q2_part < 0 or q1_part < 0:
                        raise ValueError("比例各项必须 >= 0")
                    if q2_part == 0 and q1_part == 0:
                        raise ValueError("比例不能同时为 0")
                    if q1_part == 0:
                        ratio_val = float("inf")
                    elif q2_part == 0:
                        ratio_val = 0.0
                    else:
                        ratio_val = q2_part / q1_part
                else:
                    ratio_val = float(ratio_text)
                    if ratio_val < 0:
                        raise ValueError("比例必须 >= 0")
            except Exception as e:
                messagebox.showerror("初始化失败", f"Q2:Q1 比例格式错误: {e}")
                return

            cfg = PumpInitConfig(
                q12_total_ul_min=float(q12_var.get()),
                q2_q1_ratio=float(ratio_val),
                q3_ul_min=float(q3_var.get()),
                q4_ul_min=float(q4_var.get()),
                total_volume_ul=float(vol_var.get()),
            )
            if (
                cfg.q12_total_ul_min <= 0
                or cfg.q3_ul_min <= 0
                or cfg.total_volume_ul <= 0
                or cfg.q2_q1_ratio < 0
                or (not math.isfinite(cfg.q2_q1_ratio) and cfg.q2_q1_ratio != float("inf"))
            ):
                messagebox.showerror("初始化失败", "初始化参数不合法（Q2:Q1 需 >=0，支持 1:0 / 0:1）")
                return

            if not snapshot_state["ready"]:
                ok = _query_snapshot(show_error=False)
                if not ok:
                    messagebox.showerror("初始化失败", "请先成功查询泵状态并完成回读")
                    return

            init_state["busy"] = True
            query_btn.configure(state="disabled")
            btn_confirm.configure(state="disabled")
            self.btn_toggle_pid.configure(state="disabled")
            self.status_var.set("初始化进行中，请稍候...")
            target_diameter = float(self.target_diameter_var.get())
            target_single_rate = float(self.target_single_rate_var.get())

            def worker() -> None:
                try:
                    self.after(0, lambda: self.status_var.set("初始化进行中：硬件握手校验"))
                    ok, detail = self.pump_adapter.probe_hardware()
                    if not ok:
                        raise RuntimeError(f"泵硬件检测失败，PID 不会启动。\n详情: {detail}")

                    self.after(0, lambda: self.status_var.set("初始化进行中：下发参数并同步启动多通道灌注"))
                    self.current_flow = self.pump_adapter.initialize(cfg)
                    post_snapshot = self.pump_adapter.read_snapshot()
                    controller = DualLoopFlowController(
                        target=TargetConfig(
                            target_diameter_um=target_diameter,
                            target_single_rate=target_single_rate,
                        ),
                        init_cfg=cfg,
                        limit_cfg=FlowLimitConfig(ratio_step=0.1),
                    )

                    def on_success() -> None:
                        init_state["busy"] = False
                        _set_snapshot_text(self._format_snapshot(post_snapshot))
                        self.pump_monitor_var.set(self._snapshot_summary(post_snapshot))
                        self.controller = controller
                        self.state.initialized = True
                        self.state.pid_enabled = True
                        self.btn_toggle_pid.configure(state="normal", text="暂停 PID")
                        self.status_var.set("初始化完成，PID 运行中")
                        try:
                            cv2.resizeWindow(self.cv_window_id, self.cv_window_size[0], self.cv_window_size[1])
                        except Exception:
                            pass
                        dlg.destroy()

                    self.after(0, on_success)
                except Exception as e:
                    def on_fail(err: str = str(e)) -> None:
                        init_state["busy"] = False
                        self.state.initialized = False
                        self.state.pid_enabled = False
                        self.btn_toggle_pid.configure(state="disabled")
                        query_btn.configure(state="normal")
                        btn_confirm.configure(state="normal")
                        self.status_var.set("初始化失败")
                        messagebox.showerror("初始化失败", err)

                    self.after(0, on_fail)

            threading.Thread(target=worker, daemon=True).start()

        query_btn = ttk.Button(frm, text="查询泵状态与回读", command=_query_snapshot)
        query_btn.grid(row=8, column=0, pady=12, sticky="w")

        btn_confirm = ttk.Button(frm, text="确认并启动 PID", command=on_confirm)
        btn_confirm.grid(row=8, column=1, pady=12, sticky="w")

        # Auto query once when opening dialog.
        self.after(50, _query_snapshot)

    def _toggle_pid(self) -> None:
        if self.state.source_type != "realtime":
            return
        self.state.pid_enabled = not self.state.pid_enabled
        if self.state.pid_enabled:
            self.btn_toggle_pid.configure(text="暂停 PID")
            self.status_var.set("PID running")
        else:
            self.btn_toggle_pid.configure(text="恢复 PID")
            self.status_var.set("PID paused")

    def _stop_pipeline(self) -> None:
        self.stop_event.set()
        self.status_var.set("正在停止...")

    def _draw_flow_overlay(self, frame: np.ndarray) -> np.ndarray:
        out = frame.copy()
        lines = [
            f"Q1:{self.current_flow.q1_ul_min:.2f}  Q2:{self.current_flow.q2_ul_min:.2f}",
            f"Q3:{self.current_flow.q3_ul_min:.2f}  Q4:{self.current_flow.q4_ul_min:.2f}",
        ]

        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 0.42
        thickness = 1
        line_h = 18
        pad_x = 8
        pad_y = 6
        margin = 8

        text_w = 0
        for line in lines:
            (w, _), _ = cv2.getTextSize(line, font, font_scale, thickness)
            text_w = max(text_w, w)

        panel_w = text_w + pad_x * 2
        panel_h = line_h * len(lines) + pad_y * 2
        x2 = out.shape[1] - margin
        x1 = max(0, x2 - panel_w)

        # Keep at top-right but below the vision metrics panel.
        y1 = 104 if out.shape[0] > 220 else margin
        y2 = min(out.shape[0] - margin, y1 + panel_h)
        if y2 - y1 < panel_h:
            y1 = max(margin, y2 - panel_h)

        overlay = out.copy()
        cv2.rectangle(overlay, (x1, y1), (x2, y2), (20, 20, 20), -1)
        cv2.addWeighted(overlay, 0.35, out, 0.65, 0, out)

        y_text = y1 + pad_y + 16
        for line in lines:
            cv2.putText(out, line, (x1 + pad_x, y_text), font, font_scale, (0, 255, 255), thickness)
            y_text += line_h
        return out

    def _fit_cv_window_size(self, frame: np.ndarray) -> tuple[int, int]:
        h, w = frame.shape[:2]
        if w <= 0 or h <= 0:
            return self.cv_window_size
        max_w, max_h = self.cv_window_size
        scale = min(max_w / float(w), max_h / float(h))
        if scale <= 0:
            return self.cv_window_size
        fit_w = max(640, int(round(w * min(scale, 1.0))))
        fit_h = max(480, int(round(h * min(scale, 1.0))))
        return fit_w, fit_h

    def _update_runtime_text(self, metrics: VisionMetrics) -> None:
        self.metric_text_var.set(
            "Total={:d} | Active={:d} | Single={:d} | SingleRate={:.2f}% | AvgDiameter={:.2f}um".format(
                metrics.total_droplets,
                metrics.active_droplets,
                metrics.single_count,
                metrics.single_rate,
                metrics.avg_diameter_um,
            )
        )
        self.flow_text_var.set(
            "Q1={:.2f}  Q2={:.2f}  Q3={:.2f}  Q4={:.2f}".format(
                self.current_flow.q1_ul_min,
                self.current_flow.q2_ul_min,
                self.current_flow.q3_ul_min,
                self.current_flow.q4_ul_min,
            )
        )

    def _pipeline_loop(self) -> None:
        assert self.capture is not None
        assert self.vision_engine is not None
        assert self.logger is not None

        t0 = time.monotonic()
        last_control = t0
        last_log = t0
        last_monitor = t0
        control_period_s = 0.5
        monitor_period_s = 1.0
        window_name = self.cv_window_id
        cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
        try:
            cv2.resizeWindow(window_name, self.cv_window_size[0], self.cv_window_size[1])
        except Exception:
            pass
        try:
            cv2.setWindowTitle(window_name, self.cv_window_title)
        except Exception:
            pass
        window_fitted = False
        processed_frames = 0
        end_reason = "stopped"

        # Warm up camera/file source: first reads may fail transiently.
        first_frame = None
        for _ in range(20):
            if self.stop_event.is_set():
                break
            ok0, frame0 = self.capture.read()
            if ok0:
                first_frame = frame0
                break
            time.sleep(0.05)

        if first_frame is None:
            end_reason = "no_frame_from_source"
            self.stop_event.set()
        else:
            # Put first frame back into flow by processing it first.
            self.last_metrics = VisionMetrics(0, 0, 0.0, 0.0, 0.0, 0)
            frame = first_frame

        while not self.stop_event.is_set():
            if processed_frames > 0:
                ok, frame = self.capture.read()
                if not ok:
                    end_reason = "stream_end_or_read_fail"
                    break

            res = self.vision_engine.process_frame(frame, pixel_to_um=float(self.pixel_to_um_var.get()))
            self.last_metrics = res.metrics
            processed_frames += 1
            now = time.monotonic()

            if not window_fitted:
                try:
                    fit_w, fit_h = self._fit_cv_window_size(res.annotated_frame)
                    cv2.resizeWindow(window_name, fit_w, fit_h)
                except Exception:
                    pass
                window_fitted = True

            if (
                self.state.source_type == "realtime"
                and self.state.initialized
                and self.state.pid_enabled
                and self.controller is not None
                and now - last_control >= control_period_s
            ):
                snap = MetricSnapshot(
                    total_droplets=res.metrics.total_droplets,
                    single_count=res.metrics.single_count,
                    single_rate=res.metrics.single_rate,
                    avg_diameter_um=res.metrics.avg_diameter_um,
                )
                new_flow = self.controller.step(snap, dt=now - last_control)
                try:
                    if new_flow.has_zero_or_negative():
                        self.pump_adapter.stop_all()
                        self.state.pid_enabled = False
                        self.state.initialized = False
                        self.after(0, lambda: self.status_var.set("Detected <=0 flow, system stopped"))
                    else:
                        self.pump_adapter.apply_flow(new_flow)
                        self.current_flow = new_flow
                except Exception as e:
                    self.state.pid_enabled = False
                    self.after(0, lambda err=str(e): self.status_var.set(f"PID 下发失败: {err}"))
                last_control = now

            # Real-time pump monitor polling.
            if (
                self.state.source_type == "realtime"
                and self.state.initialized
                and now - last_monitor >= monitor_period_s
            ):
                try:
                    snapshot = self.pump_adapter.read_snapshot()
                    self.after(0, lambda s=snapshot: self.pump_monitor_var.set(self._snapshot_summary(s)))
                except Exception as e:
                    self.after(0, lambda err=str(e): self.pump_monitor_var.set(f"泵监测异常: {err}"))
                last_monitor = now

            if now - last_log >= control_period_s:
                self.logger.append(
                    LogRow(
                        ts=datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                        elapsed_s=now - t0,
                        source_type=self.state.source_type,
                        initialized=int(self.state.initialized),
                        pid_enabled=int(self.state.pid_enabled),
                        target_diameter_um=float(self.target_diameter_var.get()),
                        target_single_rate=float(self.target_single_rate_var.get()),
                        total_droplets=res.metrics.total_droplets,
                        active_droplets=res.metrics.active_droplets,
                        single_count=res.metrics.single_count,
                        single_rate=res.metrics.single_rate,
                        avg_diameter_um=res.metrics.avg_diameter_um,
                        q1_ul_min=self.current_flow.q1_ul_min,
                        q2_ul_min=self.current_flow.q2_ul_min,
                        q3_ul_min=self.current_flow.q3_ul_min,
                        q4_ul_min=self.current_flow.q4_ul_min,
                    )
                )
                last_log = now

            annotated = self._draw_flow_overlay(res.annotated_frame)
            # Keep internal edge-frame processing hidden from users.
            cv2.imshow(window_name, annotated)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if cv2.getWindowProperty(window_name, cv2.WND_PROP_VISIBLE) < 1:
                break

            self.after(0, lambda m=res.metrics: self._update_runtime_text(m))

        self.stop_event.set()
        try:
            self.pump_adapter.stop_all()
        except Exception:
            pass
        try:
            self.pump_adapter.close()
        except Exception:
            pass
        try:
            self.capture.release()
        except Exception:
            pass
        cv2.destroyAllWindows()

        outputs = self.logger.save()
        self.after(0, lambda: self._on_pipeline_end(outputs, processed_frames, end_reason))

    def _on_pipeline_end(self, outputs: dict, processed_frames: int = 0, end_reason: str = "stopped") -> None:
        self.status_var.set("Finished")
        if int(processed_frames) <= 0:
            self.status_var.set("识别未开始：未读取到视频帧")
            messagebox.showerror(
                "识别未开始",
                "未读取到视频帧，请检查视频源/摄像头是否可用。\n"
                f"原因: {end_reason}",
            )
            self._show_page("source")
            return

        tips = []
        if outputs.get("csv"):
            tips.append(f"CSV: {outputs['csv']}")
        if outputs.get("xlsx"):
            tips.append(f"Excel: {outputs['xlsx']}")
        if outputs.get("plot"):
            tips.append(f"Plot: {outputs['plot']}")
        if not tips:
            tips = ["运行时间较短，未达到写盘间隔（0.5s）"]
        messagebox.showinfo("完成", "\n".join(tips))
        self._show_page("source")

    def _on_close(self) -> None:
        self.stop_event.set()
        try:
            self.pump_adapter.stop_all()
            self.pump_adapter.close()
        except Exception:
            pass
        try:
            if self.capture:
                self.capture.release()
        except Exception:
            pass
        cv2.destroyAllWindows()
        self.destroy()

