"""Qt main window: owns all mutable state and runs all heavy work on the GUI timer."""

from __future__ import annotations

import json
import math
import os
import time
from collections import defaultdict
from datetime import datetime
from typing import Dict, List, Optional

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QCloseEvent, QFont, QImage, QPixmap
from PySide6.QtWidgets import (
    QAbstractItemView, QCheckBox, QComboBox, QDockWidget, QDoubleSpinBox,
    QFileDialog, QFormLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit,
    QMainWindow, QMessageBox, QProgressBar, QPushButton, QScrollArea,
    QSplitter, QStatusBar, QTabWidget, QTableWidget, QTableWidgetItem,
    QTextEdit, QToolBar, QVBoxLayout, QWidget,
)

from .bev_widget import BevWidget
from .core import (
    DEFAULT_SURFACE_CORRECTION_M, UNKNOWN, MapTracker, TopicStats, TruthCone,
    build_report, color_name, load_truth_set, match_cones_with_diagnostics,
    report_to_markdown, report_to_text, save_truth_set,
)

TOPIC_LABELS = {
    "detection": "原始检测", "map": "建图", "path": "规划",
    "image_annotated": "YOLO识别画面", "image_raw": "ZED原图",
}

RED = "color:#ff6b6b;font-weight:bold;"
GREEN = "color:#7ee787;"
MUTED = "color:#9fb0c4;"
MUTED_STYLE = "color:#9fb0c4;"


class MainWindow(QMainWindow):
    def __init__(self, bridge, params: Dict[str, object]) -> None:
        super().__init__()
        self.bridge = bridge
        self.params = params
        self.setWindowTitle("支架台架可视化上位机 — 检测 / 建图 / 规划 静态验证")
        self.resize(1380, 860)

        self.stats = {k: TopicStats(k) for k in TOPIC_LABELS}
        self.raw_cones: List[dict] = []
        self.mapped: List[dict] = []
        self.path: Optional[dict] = None
        self.tracker = MapTracker(window_sec=10.0, match_radius=0.35)
        self.image_frames: Dict[str, Optional[dict]] = {
            "image_annotated": None, "image_raw": None}
        self.image_source = "image_annotated"
        self.image_dirty = False

        self.truth_name = "bench_scenario"
        self.truth: List[TruthCone] = []
        self.report: Optional[dict] = None
        self.error_vectors: List[dict] = []

        self.capture_active = False
        self.capture_start = 0.0
        self.capture_end = 0.0
        self.capture_samples: List[dict] = []
        self.capture_raw_samples: List[dict] = []
        self.capture_path_samples: List[dict] = []
        self.capture_seconds = 10.0
        self.surface_correction_m = float(
            self.params.get("surface_correction_m", DEFAULT_SURFACE_CORRECTION_M))

        self.record_file = None
        self.record_path = ""
        self.recording = False
        self.replay_data: Optional[List[dict]] = None
        self.replay_index = 0
        self.replay_start = 0.0

        self._clear_pending = False
        self.selected_cone: Optional[dict] = None
        self.last_ui_refresh = 0.0

        self._build_ui()
        self.bev.truthClicked.connect(self.add_truth_at)
        self.bev.coneSelected.connect(self._show_cone_details)

        self.timer = QTimer(self)
        self.timer.setInterval(33)  # ~30 Hz
        self.timer.timeout.connect(self._tick)
        self.timer.start()

        self._set_status("等待话题…（主链未启动时界面保持可用）")
        self._refresh_truth_table()
        self._update_status_labels(time.monotonic())
        self._update_canvas()

    # ------------------------------------------------------------------ UI
    def _build_ui(self) -> None:
        toolbar = QToolBar("操作", self)
        self.addToolBar(toolbar)
        self.clear_btn = QPushButton("清空并重新建图")
        self.clear_btn.setToolTip("调用 cone_mapper/clear_map（二次确认）")
        self.capture_btn = QPushButton("采集 10 s")
        self.record_btn = QPushButton("开始记录")
        self.replay_btn = QPushButton("打开回放")
        self.reset_view_btn = QPushButton("复位视图")
        for btn in (self.clear_btn, self.capture_btn, self.record_btn,
                    self.replay_btn, self.reset_view_btn):
            toolbar.addWidget(btn)
        self.clear_btn.clicked.connect(self._clear_map)
        self.capture_btn.clicked.connect(self._start_capture)
        self.record_btn.clicked.connect(self._toggle_record)
        self.replay_btn.clicked.connect(self._toggle_replay)
        self.replay_btn.setCheckable(True)
        self.reset_view_btn.clicked.connect(lambda: self.bev.clear_transform())

        self.bev = BevWidget(self)
        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_status_tab(), "状态")
        self.tabs.addTab(self._build_truth_tab(), "真值")
        self.tabs.addTab(self._build_report_tab(), "报告")
        self.tabs.addTab(self._build_record_tab(), "记录/回放")
        self.tabs.setMinimumWidth(420)

        splitter = QSplitter()
        splitter.addWidget(self.bev)
        splitter.addWidget(self.tabs)
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 2)
        self.setCentralWidget(splitter)
        self._build_image_dock()

        self.status = QStatusBar()
        self.setStatusBar(self.status)
        self.status.showMessage("等待话题…")

    def _build_image_dock(self) -> None:
        dock = QDockWidget("ZED / YOLO 实际画面", self)
        content = QWidget()
        layout = QVBoxLayout(content)

        row = QHBoxLayout()
        self.chk_image = QCheckBox("显示画面")
        self.chk_image.setChecked(True)
        self.image_source_combo = QComboBox()
        self.image_source_combo.addItem("YOLO 识别画面", "image_annotated")
        self.image_source_combo.addItem("ZED 原图", "image_raw")
        self.image_info_label = QLabel("等待图像话题…")
        self.image_info_label.setStyleSheet(MUTED_STYLE)
        row.addWidget(self.chk_image)
        row.addWidget(QLabel("来源:"))
        row.addWidget(self.image_source_combo)
        row.addStretch(1)
        row.addWidget(self.image_info_label)
        layout.addLayout(row)

        self.image_label = QLabel("等待图像…")
        self.image_label.setAlignment(Qt.AlignCenter)
        self.image_label.setMinimumHeight(220)
        self.image_label.setStyleSheet("background:#0b1018;color:#9fb0c4;")
        layout.addWidget(self.image_label)

        dock.setWidget(content)
        dock.setMinimumHeight(270)
        self.addDockWidget(Qt.DockWidgetArea.BottomDockWidgetArea, dock)
        self.image_dock = dock

        self.chk_image.toggled.connect(dock.setVisible)
        dock.visibilityChanged.connect(self.chk_image.setChecked)
        self.image_source_combo.currentIndexChanged.connect(
            self._on_image_source_changed)

    def _on_image_source_changed(self) -> None:
        self.image_source = self.image_source_combo.currentData() or "image_annotated"
        self.image_dirty = True

    def _build_status_tab(self) -> QWidget:
        widget = QWidget()
        layout = QVBoxLayout(widget)

        box = QGroupBox("话题状态（>2 s 无新消息标红）")
        form = QFormLayout(box)
        self.detection_label = QLabel("等待话题")
        self.map_label = QLabel("等待话题")
        self.path_label = QLabel("等待话题")
        self.path_status_label = QLabel("无路径")
        self.image_annotated_label = QLabel("等待话题")
        self.image_raw_label = QLabel("等待话题")
        for label in (self.detection_label, self.map_label,
                      self.path_label, self.path_status_label,
                      self.image_annotated_label, self.image_raw_label):
            label.setStyleSheet("color:#ff8f8f;")
            label.setWordWrap(True)
        form.addRow("原始检测:", self.detection_label)
        form.addRow("建图:", self.map_label)
        form.addRow("规划:", self.path_label)
        form.addRow("中线:", self.path_status_label)
        form.addRow("YOLO识别图:", self.image_annotated_label)
        form.addRow("ZED原图:", self.image_raw_label)
        layout.addWidget(box)

        box = QGroupBox("图层")
        layer_layout = QVBoxLayout(box)
        self.chk_raw = QCheckBox("原始检测（空心点）")
        self.chk_map = QCheckBox("建图结果（实心点）")
        self.chk_truth = QCheckBox("真值点（十字）")
        self.chk_path = QCheckBox("中线路径")
        self.chk_fov = QCheckBox("相机视场角扇形")
        self.chk_errors = QCheckBox("误差矢量")
        for chk in (self.chk_raw, self.chk_map, self.chk_truth,
                    self.chk_path, self.chk_fov, self.chk_errors):
            chk.setChecked(True)
            layer_layout.addWidget(chk)
        layout.addWidget(box)

        box = QGroupBox("显示参数（仅显示，不改主链）")
        form = QFormLayout(box)
        self.frame_label = QLabel("-")
        self.cam_z_label = QLabel("-")
        self.cam_pitch_label = QLabel("-")
        self.fov_spin = QDoubleSpinBox()
        self.fov_spin.setRange(10.0, 179.0)
        self.fov_spin.setDecimals(1)
        self.fov_spin.setValue(float(self.params.get("fov_deg", 110.0)))
        self.fov_spin.setSuffix(" °")
        self.sigma_spin = QDoubleSpinBox()
        self.sigma_spin.setRange(0.01, 2.0)
        self.sigma_spin.setDecimals(3)
        self.sigma_spin.setValue(0.15)
        self.sigma_spin.setSuffix(" m")
        form.addRow("消息 frame:", self.frame_label)
        form.addRow("cam_z:", self.cam_z_label)
        form.addRow("cam_pitch:", self.cam_pitch_label)
        form.addRow("显示 FOV:", self.fov_spin)
        form.addRow("σ 警示阈值:", self.sigma_spin)
        cam_z = float(self.params.get("cam_z", 0.85))
        cam_pitch = float(self.params.get("cam_pitch", -0.174533))
        self.cam_z_label.setText(f"{cam_z:.3f} m")
        self.cam_pitch_label.setText(
            f"{cam_pitch:.3f} rad ({math.degrees(cam_pitch):.1f}°)")
        layout.addWidget(box)

        box = QGroupBox("锥桶详情（点击实心点）")
        self.detail_label = QLabel("尚未选择锥桶")
        self.detail_label.setWordWrap(True)
        self.detail_label.setStyleSheet(MUTED_STYLE)
        layout_box = QVBoxLayout(box)
        layout_box.addWidget(self.detail_label)
        layout.addWidget(box)

        tip = QLabel(
            "滚轮缩放，拖拽平移；按住 Shift 拖拽或右键拖拽也可平移。\n"
            "命中锥桶后悬停显示简要信息，单击显示完整详情。\n"
            "坐标系：实际锥桶消息 frame 为 track；bench 原点 = 相机地面投影点。")
        tip.setWordWrap(True)
        tip.setStyleSheet(MUTED_STYLE)
        layout.addWidget(tip)
        layout.addStretch(1)
        return widget

    def _build_truth_tab(self) -> QWidget:
        widget = QWidget()
        layout = QVBoxLayout(widget)
        box = QGroupBox("真值集（与测试场景绑定）")
        form = QFormLayout(box)
        self.truth_name_edit = QLineEdit("bench_scenario")
        form.addRow("名称:", self.truth_name_edit)
        btn_layout = QHBoxLayout()
        self.btn_load_truth = QPushButton("加载 JSON")
        self.btn_save_truth = QPushButton("保存 JSON")
        btn_layout.addWidget(self.btn_load_truth)
        btn_layout.addWidget(self.btn_save_truth)
        form.addRow(btn_layout)
        layout.addWidget(box)

        box = QGroupBox("添加真值锥桶")
        form = QFormLayout(box)
        self.truth_x = QDoubleSpinBox()
        self.truth_y = QDoubleSpinBox()
        for spin in (self.truth_x, self.truth_y):
            spin.setRange(-100.0, 100.0)
            spin.setDecimals(3)
            spin.setSuffix(" m")
        self.truth_color = QComboBox()
        for value in (0, 4, 2, 3, 1):
            self.truth_color.addItem(color_name(value), value)
        self.truth_note = QLineEdit()
        form.addRow("x:", self.truth_x)
        form.addRow("y:", self.truth_y)
        form.addRow("类别:", self.truth_color)
        form.addRow("备注:", self.truth_note)
        button_row = QHBoxLayout()
        self.btn_add_truth = QPushButton("按坐标添加")
        self.btn_click_truth = QPushButton("在图上点击添加")
        self.btn_click_truth.setCheckable(True)
        self.btn_delete_truth = QPushButton("删除选中")
        button_row.addWidget(self.btn_add_truth)
        button_row.addWidget(self.btn_click_truth)
        button_row.addWidget(self.btn_delete_truth)
        form.addRow(button_row)
        layout.addWidget(box)

        self.truth_table = QTableWidget(0, 4)
        self.truth_table.setHorizontalHeaderLabels(["ID", "x (m)", "y (m)", "类别"])
        self.truth_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.truth_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.truth_table.horizontalHeader().setStretchLastSection(True)
        layout.addWidget(self.truth_table)
        layout.addStretch(1)

        self.btn_load_truth.clicked.connect(self._load_truth)
        self.btn_save_truth.clicked.connect(self._save_truth)
        self.btn_add_truth.clicked.connect(self._add_truth_form)
        self.btn_click_truth.toggled.connect(self._toggle_truth_click_mode)
        self.btn_delete_truth.clicked.connect(self._delete_truth)
        return widget

    def _build_report_tab(self) -> QWidget:
        widget = QWidget()
        layout = QVBoxLayout(widget)
        box = QGroupBox("静置采集（10 s）")
        vbox = QVBoxLayout(box)
        self.capture_progress = QProgressBar()
        self.capture_progress.setRange(0, 100)
        self.capture_progress.setValue(0)
        vbox.addWidget(self.capture_progress)
        self.capture_hint = QLabel(
            "录入真值后点工具栏“采集 10 s”；生成误差、分组统计、中线轨迹量化与误差矢量。")
        self.capture_hint.setWordWrap(True)
        self.capture_hint.setStyleSheet(MUTED_STYLE)
        vbox.addWidget(self.capture_hint)

        correction_row = QHBoxLayout()
        self.surface_spin = QDoubleSpinBox()
        self.surface_spin.setRange(0.0, 1.0)
        self.surface_spin.setDecimals(3)
        self.surface_spin.setSuffix(" m")
        self.surface_spin.setValue(self.surface_correction_m)
        self.surface_spin.setToolTip(
            "深度测到锥桶前表面，真值量中心；默认半桶宽 0.10 m，需按现场锥桶实测。")
        correction_row.addWidget(QLabel("表面—中心修正:"))
        correction_row.addWidget(self.surface_spin)
        # Depth z^2 compensation (bench-measured ZED Mini bias, dz~k*z^2).
        self.depth_comp_spin = QDoubleSpinBox()
        self.depth_comp_spin.setRange(0.0, 0.200)
        self.depth_comp_spin.setDecimals(3)
        self.depth_comp_spin.setSingleStep(0.005)
        self.depth_comp_spin.setValue(0.0)
        self.depth_comp_spin.setToolTip(
            "深度 z² 补偿 k（dz≈k·z²）。0=关闭。台架 2/3/4 m 卷尺标定值约 0.055，"
            "补回 ZED 深度系统性偏大；报告里同时保留未补偿误差供对照。")
        correction_row.addWidget(QLabel("深度z²补偿 k:"))
        correction_row.addWidget(self.depth_comp_spin)
        correction_row.addStretch(1)
        vbox.addLayout(correction_row)

        # Capture-time settings stamping.  User-entered / launch-passed values
        # only; empty fields stay 未记录 and are never guessed.
        settings_box = QGroupBox("采集设置打标（留空 = 未记录，不推测）")
        settings_form = QFormLayout(settings_box)
        self.setting_edits = {}
        for key, label in (
            ("depth_mode", "深度档位"),
            ("sampling_method", "取数方法"),
            ("imgsz", "YOLO imgsz"),
            ("cone_real_height", "锥高参数 (m)"),
            ("depth_size_fallback", "框高反推兜底"),
        ):
            edit = QLineEdit()
            edit.setPlaceholderText("未记录")
            self.setting_edits[key] = edit
            settings_form.addRow(label + ":", edit)
        self.cam_z = float(self.params.get("cam_z", 0.85))
        self.cam_pitch = float(self.params.get("cam_pitch", -0.174533))
        settings_form.addRow("相机高度 cam_z:", QLabel(f"{self.cam_z:.3f} m"))
        settings_form.addRow(
            "相机俯角 cam_pitch:",
            QLabel(f"{self.cam_pitch:.3f} rad ({math.degrees(self.cam_pitch):.1f}°)"))
        vbox.addWidget(settings_box)
        layout.addWidget(box)

        box = QGroupBox("报告预览")
        vbox = QVBoxLayout(box)
        self.report_text = QTextEdit()
        self.report_text.setReadOnly(True)
        self.report_text.setFont(QFont("Monospace", 9))
        self.report_text.setPlainText("尚未生成报告")
        vbox.addWidget(self.report_text)
        button_row = QHBoxLayout()
        self.btn_export_md = QPushButton("导出 Markdown")
        self.btn_export_json = QPushButton("导出 JSON")
        button_row.addWidget(self.btn_export_md)
        button_row.addWidget(self.btn_export_json)
        vbox.addLayout(button_row)
        layout.addWidget(box)
        self.btn_export_md.clicked.connect(lambda: self._export_report("md"))
        self.btn_export_json.clicked.connect(lambda: self._export_report("json"))
        return widget

    def _build_record_tab(self) -> QWidget:
        widget = QWidget()
        layout = QVBoxLayout(widget)
        box = QGroupBox("记录（JSONL：话题名 + 本地时间戳 + 内容）")
        vbox = QVBoxLayout(box)
        self.record_label = QLabel("未记录")
        self.record_label.setWordWrap(True)
        self.record_label.setStyleSheet(MUTED_STYLE)
        vbox.addWidget(self.record_label)
        layout.addWidget(box)
        box = QGroupBox("回放（进程内按原节拍重放，报告流程相同）")
        vbox = QVBoxLayout(box)
        self.replay_label = QLabel("未加载记录")
        self.replay_label.setWordWrap(True)
        self.replay_label.setStyleSheet(MUTED_STYLE)
        vbox.addWidget(self.replay_label)
        vbox.addStretch(1)
        layout.addWidget(box)
        layout.addStretch(1)
        return widget

    # -------------------------------------------------------------- status
    def _set_status(self, text: str, warning: bool = False) -> None:
        self.status.showMessage(text, 0 if warning else 4000)
        if warning:
            self.status.setStyleSheet("QStatusBar{color:#ff9c9c;}")
        else:
            self.status.setStyleSheet("QStatusBar{color:#dce6f2;}")

    def _tick(self) -> None:
        now = time.monotonic()
        replaying = self.replay_data is not None

        while True:
            try:
                sample = self.bridge.queue.get_nowait()
            except Exception:
                break
            if replaying:
                continue
            if self.recording:
                self._write_record(sample)
            self._handle_sample(sample, now)

        if not replaying:
            # Image queues keep only the newest frame; drop older frames here.
            for kind, image_queue in self.bridge.image_queues.items():
                latest = None
                while True:
                    try:
                        latest = image_queue.get_nowait()
                    except Exception:
                        break
                if latest is not None:
                    self._handle_sample(latest, now)

        if replaying:
            elapsed = now - self.replay_start
            base = self.replay_data[0]["t"] if self.replay_data else 0.0
            while self.replay_index < len(self.replay_data):
                row = self.replay_data[self.replay_index]
                if row["t"] - base > elapsed:
                    break
                sample = dict(row)
                sample["t"] = time.time()
                sample["mono"] = now
                self._handle_sample(sample, now)
                self.replay_index += 1
            if self.replay_index >= len(self.replay_data):
                self._stop_replay(finished=True)

        for stats in self.stats.values():
            stats.prune(now)

        if self.capture_active and now >= self.capture_end:
            self._finalize_capture()

        self._poll_clear_result()
        self._update_canvas()
        if self.image_dirty and self.image_dock.isVisible():
            self._render_image(now)
        if now - self.last_ui_refresh > 0.1:
            self.last_ui_refresh = now
            self._update_status_labels(now)
            self._update_capture_progress(now)
            self.clear_btn.setEnabled(self.bridge.service_ready and not self._clear_pending)

    def _handle_sample(self, sample: dict, now: float) -> None:
        topic = sample["topic"]
        stats = self.stats[topic]
        stats.push(now, sample.get("frame"))
        if topic in ("image_annotated", "image_raw"):
            self.image_frames[topic] = sample
            if topic == self.image_source:
                self.image_dirty = True
            return
        if topic == "detection":
            self.raw_cones = sample["cones"]
            self.frame_label.setText(sample.get("frame") or "-")
            if self.capture_active:
                self.capture_raw_samples.append({
                    "t": now,
                    "cones": [dict(c) for c in self.raw_cones],
                })
        elif topic == "map":
            self.mapped = self.tracker.update(sample["cones"], now)
            if self.capture_active:
                self.capture_samples.append({
                    "t": now,
                    "cones": [dict(c) for c in self.mapped],
                })
        elif topic == "path":
            self.path = sample
            if self.capture_active:
                self.capture_path_samples.append({
                    "t": now,
                    "valid": bool(sample.get("valid")),
                    "new_path": bool(sample.get("new_path")),
                    "points": [tuple(p) for p in sample.get("points", [])],
                    "length": float(sample.get("length", 0.0)),
                })

    def _update_status_labels(self, now: float) -> None:
        for topic, label in (("detection", self.detection_label),
                             ("map", self.map_label),
                             ("path", self.path_label),
                             ("image_annotated", self.image_annotated_label),
                             ("image_raw", self.image_raw_label)):
            stats = self.stats[topic]
            age = stats.age(now)
            if age is None or age > 2.0:
                value = "无数据" if age is None else f"无数据 {age:.1f}s"
                label.setText(value)
                label.setStyleSheet("color:#ff7b7b;font-weight:600;")
            else:
                label.setText("%.1f Hz | 最新 %.1f s | 累计 %d | frame=%s" %
                              (stats.fps, age, stats.total, stats.frame))
                label.setStyleSheet("color:#dce6f2;")

        if self.path is None:
            self.path_status_label.setText("无路径")
            self.path_status_label.setStyleSheet("color:#ff8f8f;")
        elif (now - self.stats["path"].last_receive) > 2.0:
            self.path_status_label.setText("无数据 %.1fs（路径状态未知）" %
                                           (now - self.stats["path"].last_receive))
            self.path_status_label.setStyleSheet("color:#ff7b7b;")
        elif not self.path.get("points"):
            self.path_status_label.setText("无路径（new_path=%s, 点数=%d）" %
                                           (self.path.get("new_path"), len(self.path.get("points", []))))
            self.path_status_label.setStyleSheet("color:#ff8f8f;")
        else:
            self.path_status_label.setText(
                "有效 | %d 点 | %.2f m | new_path=%s" %
                (len(self.path["points"]), self.path.get("length", 0.0),
                 self.path.get("new_path")))
            self.path_status_label.setStyleSheet("color:#7ee787;")

    def _update_capture_progress(self, now: float) -> None:
        if self.capture_active:
            remaining = max(0.0, self.capture_end - now)
            self.capture_progress.setValue(int((1.0 - remaining / 10.0) * 100))
            self.capture_hint.setText(f"采集中，剩余 {remaining:.1f} s …")
        elif self.capture_progress.value() != 100 or self.report:
            self.capture_progress.setValue(100 if self.report else 0)

    def _render_image(self, now: float) -> None:
        self.image_dirty = False
        frame = self.image_frames.get(self.image_source)
        if not frame:
            self.image_label.setPixmap(QPixmap())
            self.image_label.setText(
                "等待 %s …" % TOPIC_LABELS.get(self.image_source, "图像"))
            self.image_info_label.setText("无数据")
            self.image_info_label.setStyleSheet("color:#ff7b7b;")
            return

        encoding = frame["encoding"].lower()
        formats = {
            "rgb8": QImage.Format_RGB888,
            "bgr8": QImage.Format_BGR888,
            "mono8": QImage.Format_Grayscale8,
            "rgba8": QImage.Format_RGBA8888,
            "bgra8": QImage.Format_ARGB32,
        }
        image_format = formats.get(encoding)
        if image_format is None:
            self.image_label.setPixmap(QPixmap())
            self.image_label.setText("不支持的图像编码: " + frame["encoding"])
            self.image_info_label.setText("编码不支持")
            self.image_info_label.setStyleSheet("color:#ff7b7b;")
            return

        qimg = QImage(bytes(frame["data"]), int(frame["width"]), int(frame["height"]),
                      max(1, int(frame["step"])), image_format)
        if qimg.isNull():
            self.image_label.setPixmap(QPixmap())
            self.image_label.setText("图像帧无效")
            return
        pixmap = QPixmap.fromImage(qimg.copy())
        pixmap = pixmap.scaled(max(1, self.image_label.width() - 8),
                               max(1, self.image_label.height() - 8),
                               Qt.KeepAspectRatio, Qt.SmoothTransformation)
        self.image_label.setPixmap(pixmap)

        stats = self.stats[self.image_source]
        age = stats.age(now)
        if age is None or age > 2.0:
            age_text = "无数据" if age is None else f"无数据 {age:.1f}s"
            self.image_info_label.setStyleSheet("color:#ff7b7b;font-weight:600;")
        else:
            age_text = f"{age:.1f}s前"
            self.image_info_label.setStyleSheet("color:#dce6f2;")
        self.image_info_label.setText(
            "%dx%d %s | %.1f Hz | %s" %
            (frame["width"], frame["height"], frame["encoding"], stats.fps, age_text))

    def _update_canvas(self) -> None:
        options = {
            "show_raw": self.chk_raw.isChecked(),
            "show_map": self.chk_map.isChecked(),
            "show_truth": self.chk_truth.isChecked(),
            "show_path": self.chk_path.isChecked(),
            "show_fov": self.chk_fov.isChecked(),
            "show_errors": self.chk_errors.isChecked(),
            "sigma_threshold": self.sigma_spin.value(),
        }
        self.bev.set_view({
            "raw": self.raw_cones,
            "mapped": self.mapped,
            "truth": self.truth,
            "path": self.path,
            "error_vectors": self.error_vectors,
            "options": options,
            "fov_deg": self.fov_spin.value(),
        })

    # ------------------------------------------------------------- truth
    def _add_truth_form(self) -> None:
        self.add_truth_at(self.truth_x.value(), self.truth_y.value(),
                          int(self.truth_color.currentData()),
                          self.truth_note.text().strip())

    def add_truth_at(self, x: float, y: float, color: int = 1, note: str = "") -> None:
        tid = f"T{len(self.truth) + 1}"
        while any(t.tid == tid for t in self.truth):
            tid = "T" + str(int(tid[1:]) + 1)
        self.truth.append(TruthCone(tid, float(x), float(y), int(color), note))
        self._refresh_truth_table()
        self._set_status(f"已添加真值 {tid}: ({x:.3f}, {y:.3f}) m")

    def _toggle_truth_click_mode(self, enabled: bool) -> None:
        self.bev.set_truth_mode(enabled)
        self.btn_click_truth.setText("图上点击添加中…" if enabled else "在图上点击添加")
        if enabled:
            self._set_status("已在图上添加真值模式：单击画面录入；再次点击按钮退出")

    def _refresh_truth_table(self) -> None:
        self.truth_table.setRowCount(len(self.truth))
        for row, t in enumerate(self.truth):
            for col, value in enumerate((t.tid, f"{t.x:.3f}", f"{t.y:.3f}", color_name(t.color))):
                item = QTableWidgetItem(value)
                item.setFlags(item.flags() & ~Qt.ItemIsEditable)
                self.truth_table.setItem(row, col, item)

    def _delete_truth(self) -> None:
        row = self.truth_table.currentRow()
        if row < 0 or row >= len(self.truth):
            self._set_status("请先选中一行真值", warning=True)
            return
        removed = self.truth.pop(row)
        self._refresh_truth_table()
        self._set_status(f"已删除真值 {removed.tid}")

    def _load_truth(self) -> None:
        path, _ = QFileDialog.getOpenFileName(self, "加载真值集", "", "JSON (*.json)")
        if not path:
            return
        try:
            name, cones = load_truth_set(path)
            self.truth_name_edit.setText(name or "bench_scenario")
            self.truth = cones
            self._refresh_truth_table()
            self._set_status(f"已加载 {len(cones)} 个真值点：{path}")
        except Exception as exc:
            QMessageBox.warning(self, "加载失败", str(exc))

    def _save_truth(self) -> None:
        path, _ = QFileDialog.getSaveFileName(
            self, "保存真值集", self.truth_name_edit.text() + ".json", "JSON (*.json)")
        if not path:
            return
        try:
            save_truth_set(path, self.truth_name_edit.text(), self.truth)
            self._set_status(f"真值集已保存：{path}")
        except Exception as exc:
            QMessageBox.warning(self, "保存失败", str(exc))

    # ------------------------------------------------------------ capture
    def _start_capture(self) -> None:
        if self.capture_active:
            self._set_status("采集正在进行中", warning=True)
            return
        if not self.truth:
            QMessageBox.information(self, "无法采集", "请先录入至少一个真值锥桶")
            return
        self.capture_active = True
        self.capture_start = time.monotonic()
        self.capture_end = self.capture_start + 10.0
        self.capture_samples = []
        self.capture_raw_samples = []
        self.capture_path_samples = []
        self.surface_correction_m = float(self.surface_spin.value())
        self.report = None
        self.error_vectors = []
        self.report_text.setPlainText(
            "采集中…（同时记录原始检测、建图、中线每帧）")
        self.capture_progress.setValue(0)
        self.capture_btn.setText("采集中 (10 s)")
        self.capture_btn.setEnabled(False)
        self._set_status("开始静置采集 10 s")

    def _finalize_capture(self) -> None:
        self.capture_active = False
        self.capture_btn.setText("开始采集 (10 s)")
        self.capture_btn.setEnabled(True)

        # Average the established map cones by local ID.
        averaged: Dict[int, dict] = {}
        last_sigma: Dict[int, float] = {}
        for sample in self.capture_samples:
            for cone in sample["cones"]:
                cid = cone["id"]
                entry = averaged.setdefault(cid, {"xs": [], "ys": [], "meta": cone})
                entry["xs"].append(cone["x"])
                entry["ys"].append(cone["y"])
                entry["meta"] = cone
                last_sigma[cid] = cone.get("sigma", 0.0)
        measured = []
        for cid, entry in averaged.items():
            meta = dict(entry["meta"])
            meta["x"] = sum(entry["xs"]) / len(entry["xs"])
            meta["y"] = sum(entry["ys"]) / len(entry["ys"])
            meta["sigma"] = last_sigma.get(cid, 0.0)
            measured.append(meta)

        # Average raw detections independently so detector bias and map
        # smoothing can be separated in the report.
        raw_tracker = MapTracker(window_sec=10.0, match_radius=0.35)
        for sample in self.capture_raw_samples:
            raw_tracker.update(sample["cones"], sample["t"])
        raw_measured = [dict(c) for c in raw_tracker.current]

        pairs, fn, fp, color_errors = match_cones_with_diagnostics(
            self.truth, measured)
        raw_pairs, _, _, _ = match_cones_with_diagnostics(
            self.truth, raw_measured)
        capture_settings = {
            key: (edit.text().strip() or None)
            for key, edit in self.setting_edits.items()
        }
        capture_settings["cam_z"] = f"{self.cam_z:.3f} m"
        capture_settings["cam_pitch"] = (
            f"{self.cam_pitch:.3f} rad ({math.degrees(self.cam_pitch):.1f}°)")
        self.report = build_report(
            self.truth_name_edit.text(), pairs, fn, fp, last_sigma,
            sample_seconds=10.0,
            surface_correction_m=self.surface_correction_m,
            path_samples=self.capture_path_samples,
            raw_pairs=raw_pairs,
            color_mismatches=color_errors,
            settings=capture_settings,
            depth_comp_k=float(self.depth_comp_spin.value()),
        )
        self.error_vectors = [
            {"truth_x": p["truth"]["x"], "truth_y": p["truth"]["y"],
             "meas_x": p["measured"]["x"], "meas_y": p["measured"]["y"]}
            for p in pairs
        ]
        self.report_text.setPlainText(report_to_markdown(self.report))
        path = self.report["path"]
        self._set_status(
            "报告已生成：匹配 %d，漏检 %d，误检 %d，颜色错误 %d；中线 %d/%d 帧有效" %
            (len(pairs), len(fn), len(fp), len(color_errors),
             path["valid_frames"], path["frames"]))

    # --------------------------------------------------------------- clear
    def _clear_map(self) -> None:
        if not self.bridge.service_ready:
            QMessageBox.warning(self, "服务不可用",
                                "未发现 cone_mapper/clear_map 服务：建图节点可能未启动。")
            return
        answer = QMessageBox.question(
            self, "二次确认",
            "确认清空建图节点地图并清除本地抖动/采集/报告显示？\n真值集会保留。",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if answer != QMessageBox.Yes:
            return
        if not self.bridge.request_clear():
            QMessageBox.information(self, "请稍候", "上一次清空请求仍在进行中")
            return
        self._clear_pending = True
        self.clear_btn.setEnabled(False)
        self._set_status("已发送清空请求，等待服务返回…")

    def _poll_clear_result(self) -> None:
        result = self.bridge.take_clear_result()
        if result is None or not self._clear_pending:
            return
        self._clear_pending = False
        success, message = result
        if success:
            self.tracker.reset()
            self.raw_cones = []
            self.mapped = []
            self.path = None
            self.capture_active = False
            self.capture_samples = []
            self.capture_raw_samples = []
            self.capture_path_samples = []
            self.capture_btn.setText("开始采集 (10 s)")
            self.capture_btn.setEnabled(True)
            self.report = None
            self.error_vectors = []
            self.report_text.setPlainText("已清空，重新建图中…")
            self.capture_progress.setValue(0)
            self._set_status("已清空，重新建图中（" + message + "）")
        else:
            QMessageBox.warning(self, "清空失败", message)
            self._set_status("清空失败：" + message, warning=True)

    # --------------------------------------------------------- record/replay
    def _write_record(self, sample: dict) -> None:
        if not self.record_file:
            return
        self.record_file.write(json.dumps(sample, ensure_ascii=False) + "\n")
        self.record_file.flush()

    def _toggle_record(self) -> None:
        if self.replay_data is not None:
            self._set_status("回放中不能开始记录", warning=True)
            return
        if self.recording:
            self._stop_record()
            return
        path, _ = QFileDialog.getSaveFileName(
            self, "记录到 JSONL", "bench_record.jsonl", "JSONL (*.jsonl)")
        if not path:
            return
        try:
            self.record_file = open(path, "w", encoding="utf-8")
            self.record_path = path
            self.recording = True
            self.record_btn.setText("停止记录")
            self.record_label.setText(f"正在记录：{path}")
            self._set_status(f"开始记录：{path}")
        except Exception as exc:
            QMessageBox.warning(self, "记录失败", str(exc))

    def _stop_record(self) -> None:
        self.recording = False
        if self.record_file:
            try:
                self.record_file.close()
            except Exception:
                pass
            self.record_file = None
        self.record_btn.setText("开始记录")
        self.record_label.setText(f"已记录：{self.record_path}")
        self._set_status("记录已停止")

    def _toggle_replay(self) -> None:
        if self.replay_data is not None:
            self._stop_replay()
            return
        if self.recording:
            self._stop_record()
        path, _ = QFileDialog.getOpenFileName(
            self, "回放 JSONL", "", "JSONL (*.jsonl)")
        if not path:
            self.replay_btn.setChecked(False)
            return
        try:
            rows = []
            with open(path, "r", encoding="utf-8") as fh:
                for line in fh:
                    line = line.strip()
                    if not line:
                        continue
                    row = json.loads(line)
                    if row.get("topic") in ("detection", "map", "path"):
                        rows.append(row)
            rows.sort(key=lambda r: r["t"])
            if not rows:
                raise ValueError("文件中没有可用消息")
            self.replay_data = rows
            self.replay_index = 0
            self.replay_start = time.monotonic()
            self.replay_btn.setChecked(True)
            self.replay_btn.setText("停止回放")
            self.replay_label.setText(f"正在回放 {len(rows)} 条：{path}")
            self.tracker.reset()
            self.raw_cones = []
            self.mapped = []
            self.path = None
            self.capture_samples = []
            self.capture_raw_samples = []
            self.capture_path_samples = []
            self.report = None
            self.error_vectors = []
            self._set_status(f"开始回放：{path}")
        except Exception as exc:
            self.replay_btn.setChecked(False)
            QMessageBox.warning(self, "回放失败", str(exc))

    def _stop_replay(self, finished: bool = False) -> None:
        self.replay_data = None
        self.replay_index = 0
        self.replay_btn.setChecked(False)
        self.replay_btn.setText("回放记录")
        self.replay_label.setText("回放结束" if finished else "已停止回放")
        self._set_status("回放结束" if finished else "回放已停止")

    def _show_cone_details(self, cone: dict) -> None:
        self.selected_cone = cone
        self.detail_label.setText(
            "ID: %s\n(x, y) = (%.3f, %.3f) m\n距相机: %.3f m\n类别: %s\n"
            "抖动 σ: %.3f m（%d 个窗口样本）" %
            (cone["name"], cone["x"], cone["y"], cone["distance"],
             color_name(cone["color"]), cone.get("sigma", 0.0),
             cone.get("observations", 0)))

    def _export_report(self, kind: str) -> None:
        if not self.report:
            self._set_status("请先采集生成报告", warning=True)
            return
        if kind == "md":
            path, _ = QFileDialog.getSaveFileName(
                self, "导出 Markdown 报告", "bench_report.md", "Markdown (*.md)")
            if not path:
                return
            try:
                with open(path, "w", encoding="utf-8") as fh:
                    fh.write(report_to_markdown(self.report))
                self._set_status(f"报告已导出：{path}")
            except Exception as exc:
                QMessageBox.warning(self, "导出失败", str(exc))
        else:
            path, _ = QFileDialog.getSaveFileName(
                self, "导出 JSON 报告", "bench_report.json", "JSON (*.json)")
            if not path:
                return
            try:
                with open(path, "w", encoding="utf-8") as fh:
                    json.dump(self.report, fh, ensure_ascii=False, indent=2)
                self._set_status(f"报告已导出：{path}")
            except Exception as exc:
                QMessageBox.warning(self, "导出失败", str(exc))

    def closeEvent(self, event) -> None:
        self._stop_record()
        self.bridge.stop()
        super().closeEvent(event)
