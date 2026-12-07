from __future__ import annotations

import copy
import json
import math
import os
from datetime import datetime
from pathlib import Path

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QColor, QFont
from PySide6.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDialog, QDialogButtonBox,
    QDoubleSpinBox, QFileDialog, QFrame, QGridLayout, QGroupBox,
    QHBoxLayout, QHeaderView, QLabel, QLineEdit, QMainWindow, QMessageBox,
    QPlainTextEdit, QProgressBar, QPushButton, QScrollArea, QSpinBox,
    QSlider, QTabWidget, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)
from serial.tools import list_ports

from .config import AxisConfig, BusConfig, RobotConfig, ROOT
from .controller import Controller


STYLE = """
QWidget { background:#0e1522; color:#e6edf7; font-family:'Microsoft YaHei UI','Segoe UI'; font-size:13px; }
QMainWindow, QDialog { background:#0e1522; }
QLabel { background:transparent; }
QLabel#title { font-size:24px; font-weight:700; color:#f6f8fc; }
QLabel#subtitle { color:#91a1bb; font-size:12px; }
QLabel#eyebrow { color:#6edcc7; font-size:11px; font-weight:700; }
QLabel#badge { color:#8ce4d3; background:#173b3c; padding:7px 12px; border-radius:12px; font-weight:600; }
QLabel#actual { font-size:29px; font-weight:700; color:#f3f7ff; }
QLabel#axisName { font-size:18px; font-weight:700; }
QLabel#muted { color:#91a1bb; font-size:12px; }
QLabel#state { color:#a5b8d2; }
QFrame#panel, QGroupBox { background:#151f30; border:1px solid #26334a; border-radius:12px; }
QFrame#axisCard { background:#151f30; border:1px solid #29374e; border-radius:12px; }
QFrame#panel QLabel, QFrame#axisCard QLabel { background:transparent; border:none; }
QGroupBox { margin-top:13px; padding:16px 10px 10px; font-weight:600; }
QGroupBox::title { subcontrol-origin:margin; left:12px; padding:0 5px; }
QPushButton { background:#26364e; border:1px solid #394a64; border-radius:7px; padding:8px 13px; font-weight:600; }
QPushButton:hover { background:#344b69; border-color:#6a84a8; }
QPushButton:pressed { background:#1c2b40; }
QPushButton:disabled { background:#1c2738; border-color:#2b3546; color:#5f6e83; }
QPushButton#primary { background:#28ba9d; border-color:#28ba9d; color:#071e20; }
QPushButton#primary:hover { background:#56d6bc; }
QPushButton#primary:disabled { background:#22514f; border-color:#285652; color:#799592; }
QPushButton#stop { background:#a62e42; border:1px solid #e26a7e; color:#fff; font-size:17px; padding:13px 18px; }
QPushButton#stop:hover { background:#c53b53; }
QPushButton#jog { font-size:18px; min-width:26px; padding:3px 8px; }
QLineEdit, QComboBox, QDoubleSpinBox, QSpinBox { background:#101a2a; border:1px solid #3a4b64; border-radius:6px; padding:6px; selection-background-color:#267e75; }
QLineEdit:disabled, QComboBox:disabled, QDoubleSpinBox:disabled { color:#65748b; border-color:#29364b; }
QComboBox QAbstractItemView { background:#1b2940; color:#e6edf7; selection-background-color:#2c605e; }
QDoubleSpinBox, QSpinBox { min-height:20px; }
QTabWidget::pane { border:0; top:8px; }
QTabBar::tab { color:#9bacbf; padding:10px 22px; margin-right:5px; border-bottom:3px solid transparent; }
QTabBar::tab:selected { color:#79e0cc; border-bottom:3px solid #37c4a8; }
QTabBar::tab:hover { color:#e6edf7; }
QProgressBar { border:0; background:#0b1320; border-radius:3px; min-height:5px; max-height:5px; }
QProgressBar::chunk { background:#3bc7ad; border-radius:3px; }
QPlainTextEdit, QTableWidget { background:#101a2a; border:1px solid #2a3b53; border-radius:7px; gridline-color:#293950; }
QPlainTextEdit { font-family:'Cascadia Mono','Consolas'; font-size:12px; padding:8px; }
QHeaderView::section { background:#1d2b40; color:#aebed3; padding:9px; border:0; border-bottom:1px solid #354760; }
QTableWidget::item { padding:6px; }
QTableWidget::item:selected { background:#20574f; }
QScrollArea { border:0; background:transparent; }
QScrollBar:vertical { background:#101827; width:9px; margin:0; }
QScrollBar::handle:vertical { background:#3b4d65; min-height:30px; border-radius:4px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height:0; }
QToolTip { background:#293b52; color:#fff; padding:6px; border:1px solid #5e7797; }
QStatusBar { color:#9bacbf; background:#111b2a; }
"""


def label(text: str, role: str = "muted") -> QLabel:
    result = QLabel(text)
    result.setObjectName(role)
    return result


def button(text: str, callback, role: str = "", tip: str = "") -> QPushButton:
    result = QPushButton(text)
    if role:
        result.setObjectName(role)
    result.clicked.connect(callback)
    result.setToolTip(tip or text)
    result.setCursor(Qt.CursorShape.PointingHandCursor)
    return result


def number(low: float, high: float, value: float, suffix: str = "", decimals: int = 2) -> QDoubleSpinBox:
    result = QDoubleSpinBox()
    result.setRange(low, high)
    result.setDecimals(decimals)
    result.setValue(value)
    result.setSuffix(suffix)
    result.setKeyboardTracking(False)
    result.setSingleStep(0.5)
    return result


class AxisCard(QFrame):
    def __init__(self, axis: AxisConfig, index: int, window: "MainWindow"):
        super().__init__()
        self.axis, self.index, self.window = axis, index, window
        self.setObjectName("axisCard")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 12, 16, 12)
        layout.setSpacing(7)
        heading = QHBoxLayout()
        heading.addWidget(label(axis.name, "axisName"))
        heading.addWidget(label(f"{axis.ratio:g}:1  ·  串口 {axis.bus}  ·  地址 {axis.address}"))
        heading.addStretch()
        self.state = label("● 未连接", "state")
        heading.addWidget(self.state)
        layout.addLayout(heading)
        readout = QHBoxLayout()
        self.actual = label("— °", "actual")
        readout.addWidget(self.actual)
        readout.addStretch()
        self.detail = label("电机 —°  ·  — V")
        readout.addWidget(self.detail)
        layout.addLayout(readout)
        self.position = QProgressBar()
        self.position.setRange(0, 1000)
        self.position.setValue(500)
        self.position.setTextVisible(False)
        self.position.setToolTip(f"关节位置与软限位：{axis.min_deg:g}° 至 {axis.max_deg:g}°")
        layout.addWidget(self.position)
        controls = QHBoxLayout()
        controls.setSpacing(7)
        controls.addWidget(label("目标"))
        self.target = number(axis.min_deg, axis.max_deg, 0, " °")
        self.target.setMinimumWidth(95)
        self.target.setToolTip("减速器输出端的目标关节角度；点击运行后才发送")
        controls.addWidget(self.target, 2)
        controls.addWidget(label("速度"))
        max_speed = min(axis.max_speed_deg_s, axis.max_motor_rpm * 6 / axis.ratio)
        self.speed = number(0.01, max_speed, min(2, max_speed), " °/s")
        self.speed.setMinimumWidth(95)
        self.speed.setToolTip("关节侧速度，自动按减速比换算为电机转速")
        controls.addWidget(self.speed, 2)
        self.minus = button("−", lambda: window.jog_axis(index, -1), "jog", "按一次按步长负向移动；不连续运动")
        self.plus = button("+", lambda: window.jog_axis(index, 1), "jog", "按一次按步长正向移动；不连续运动")
        self.run = button("运行", lambda: window.move_axis(index), tip="将本关节移动到输入的目标角度")
        controls.addWidget(self.minus)
        controls.addWidget(self.plus)
        controls.addWidget(self.run)
        layout.addLayout(controls)
        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setRange(math.ceil(axis.min_deg * 100), math.floor(axis.max_deg * 100))
        self.slider.setValue(round(self.target.value() * 100))
        self.slider.setEnabled(False)
        self.slider.setToolTip("拖动实时发送关节目标，精度 0.01°，使用上方速度")
        layout.addWidget(self.slider)
        self.pending_slider = None
        self.slider_timer = QTimer(self)
        self.slider_timer.setInterval(150)
        self.slider_timer.timeout.connect(self.send_slider)
        self.slider_timer.start()
        self.slider.valueChanged.connect(self.slider_changed)
        self.target.valueChanged.connect(self.sync_slider)
        self.footer = label(f"限位 {axis.min_deg:g}° … {axis.max_deg:g}°  ·  最大 {max_speed:g}°/s")
        layout.addWidget(self.footer)

    def sync_slider(self, value):
        self.slider.blockSignals(True)
        self.slider.setValue(round(value * 100))
        self.slider.blockSignals(False)

    def slider_changed(self, value):
        self.target.setValue(value / 100)
        if self.slider.isEnabled():
            self.pending_slider = value / 100

    def send_slider(self):
        if self.pending_slider is None:
            return
        target, self.pending_slider = self.pending_slider, None
        if self.slider.isEnabled():
            self.window.call(self.window.controller.move_slider, self.index, target, self.speed.value())

    def update_axis(self, data: dict, motion_allowed: bool, connected: bool):
        value = data.get("joint_deg", 0)
        online = bool(data.get("online", False))
        self.actual.setText(f"{value:+.2f} °" if connected and online else "— °")
        self.position.setValue(int(1000 * (value-self.axis.min_deg)/(self.axis.max_deg-self.axis.min_deg)))
        voltage = data.get("voltage")
        voltage_text = f"{voltage:.1f} V" if voltage is not None else "— V"
        self.detail.setText(f"电机 {data.get('motor_deg', 0):+.1f}°  ·  {voltage_text}" if connected and online else "电机 —°  ·  — V")
        max_speed = min(self.axis.max_speed_deg_s, self.axis.max_motor_rpm * 6 / self.axis.ratio)
        self.footer.setText(f"限位 {self.axis.min_deg:g}° … {self.axis.max_deg:g}°  ·  最大 {max_speed:g}°/s"
                            + (f"  ·  当前 {data.get('speed_deg_s', 0):.2f}°/s" if connected else ""))
        fault = data.get("fault", "")
        if not connected:
            text, color = "● 未连接", "#8194af"
        elif not online:
            text, color = "● 未连接 · 已跳过", "#ffbb72"
        elif fault:
            text, color = f"● {fault}", "#ff8393"
        elif not data.get("enabled", False):
            text, color = "● 未使能", "#b7a4de"
        elif data.get("reached", True):
            text, color = "● 已使能 · 到位", "#73d9be"
        else:
            text, color = "● 运动中", "#77baff"
        self.state.setText(text)
        self.state.setStyleSheet(f"color:{color};")
        self.state.setToolTip(text)
        can_move = motion_allowed and data.get("enabled", False) and online and not fault
        snapshot = self.window.snapshot
        other_moving = any(not a.get("reached", True) for i, a in enumerate(snapshot.get("axes", [])) if i != self.index)
        slider_allowed = (connected and snapshot.get("referenced") and snapshot.get("setup_confirmed")
                          and not snapshot.get("latched") and online and data.get("enabled")
                          and not fault and not other_moving)
        self.slider.setEnabled(bool(slider_allowed))
        if not slider_allowed:
            self.pending_slider = None
        for widget in (self.minus, self.plus, self.run):
            widget.setEnabled(bool(can_move))


class ConfigDialog(QDialog):
    """Offline-only configuration editor; the controller validates before applying."""

    AXIS_COLUMNS = ["关节", "地址", "串口组", "减速比", "方向 ±1", "最小角 °", "最大角 °", "最大速度 °/s", "加速度 °/s²", "电机上限 RPM", "零偏电机角 °"]

    def __init__(self, config: RobotConfig, parent=None):
        super().__init__(parent)
        self.setWindowTitle("机械臂参数 · 断开连接后编辑")
        self.resize(1180, 710)
        self.result_config: RobotConfig | None = None
        self.original = copy.deepcopy(config)
        layout = QVBoxLayout(self)
        note = label("关节角度均指减速器输出端。实机首次运行前，请按实际机构核对方向、软限位与速度。")
        note.setWordWrap(True)
        layout.addWidget(note)
        bus_header = QHBoxLayout()
        bus_header.addWidget(label("USB–TTL / UART 单串口 · 六轴共用", "axisName"))
        bus_header.addStretch()
        layout.addLayout(bus_header)
        self.buses = QTableWidget(0, 4)
        self.buses.verticalHeader().setDefaultSectionSize(42)
        self.buses.setHorizontalHeaderLabels(["组名", "COM 端口", "波特率", "协议校验"])
        self.buses.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.buses.setMaximumHeight(190)
        layout.addWidget(self.buses)
        layout.addWidget(label("六轴机械参数", "axisName"))
        self.axes = QTableWidget(6, len(self.AXIS_COLUMNS))
        self.axes.setHorizontalHeaderLabels(self.AXIS_COLUMNS)
        self.axes.verticalHeader().setVisible(False)
        self.axes.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
        self.axes.setMinimumHeight(270)
        layout.addWidget(self.axes, 1)
        layout.addWidget(label("六轴共用同一 COM 口，地址分别为 1–6；波特率与校验方式必须一致。"))
        actions = QHBoxLayout()
        actions.addWidget(button("导入 JSON…", self.import_config))
        actions.addWidget(button("导出 JSON…", self.export_config))
        actions.addStretch()
        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Save | QDialogButtonBox.StandardButton.Cancel)
        buttons.button(QDialogButtonBox.StandardButton.Save).setText("保存并应用")
        buttons.button(QDialogButtonBox.StandardButton.Cancel).setText("取消")
        buttons.accepted.connect(self.accept_config)
        buttons.rejected.connect(self.reject)
        actions.addWidget(buttons)
        layout.addLayout(actions)
        self.populate(config)

    def populate(self, config: RobotConfig):
        self.buses.setRowCount(0)
        for bus in config.buses:
            self.add_bus(bus)
        for row, axis in enumerate(config.axes):
            values = [axis.name, axis.address, axis.bus, axis.ratio, axis.direction,
                      axis.min_deg, axis.max_deg, axis.max_speed_deg_s,
                      axis.max_accel_deg_s2, axis.max_motor_rpm, axis.zero_motor_deg]
            for col, value in enumerate(values):
                item = QTableWidgetItem(str(value))
                if col == 2:
                    item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsEditable)
                item.setToolTip(self.AXIS_COLUMNS[col])
                self.axes.setItem(row, col, item)

    def add_bus(self, bus=None):
        if not isinstance(bus, BusConfig):
            existing = [self.buses.item(i, 0).text() for i in range(self.buses.rowCount())]
            name = next((chr(x) for x in range(65, 91) if chr(x) not in existing), f"组{len(existing)+1}")
            bus = BusConfig(name)
        row = self.buses.rowCount()
        self.buses.insertRow(row)
        for col, value in enumerate([bus.name, bus.port]):
            item = QTableWidgetItem(value)
            if col == 0:
                item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsEditable)
            self.buses.setItem(row, col, item)
        baud = QComboBox()
        baud.addItems([str(v) for v in (9600,19200,25000,38400,57600,115200,256000,512000,921600)])
        baud.setCurrentText(str(bus.baudrate))
        baud.setToolTip("串口波特率，必须与本组所有驱动器一致")
        self.buses.setCellWidget(row, 2, baud)
        checksum = QComboBox()
        for text, value in [("固定 0x6B", "fixed"), ("XOR 异或", "xor"), ("CRC8", "crc8")]:
            checksum.addItem(text, value)
        checksum.setCurrentIndex(checksum.findData(bus.checksum))
        checksum.setToolTip("驱动协议的校验方式")
        self.buses.setCellWidget(row, 3, checksum)

    def remove_bus(self):
        row = self.buses.currentRow()
        if row >= 0:
            self.buses.removeRow(row)

    def collect(self) -> RobotConfig:
        def cell(table, row, col):
            item = table.item(row, col)
            return item.text().strip() if item else ""
        buses = [BusConfig(cell(self.buses, row, 0), cell(self.buses, row, 1),
                           int(self.buses.cellWidget(row, 2).currentText()),
                           self.buses.cellWidget(row, 3).currentData())
                 for row in range(self.buses.rowCount())]
        axes = []
        for row in range(6):
            vals = [cell(self.axes, row, col) for col in range(11)]
            axes.append(AxisConfig(name=vals[0], address=int(vals[1]), bus=vals[2],
                ratio=float(vals[3]), direction=int(vals[4]), min_deg=float(vals[5]),
                max_deg=float(vals[6]), max_speed_deg_s=float(vals[7]),
                max_accel_deg_s2=float(vals[8]), max_motor_rpm=float(vals[9]),
                zero_motor_deg=float(vals[10])))
        config = RobotConfig(buses, axes)
        config.validate()
        return config

    def accept_config(self):
        try:
            self.result_config = self.collect()
            self.accept()
        except (ValueError, TypeError) as exc:
            QMessageBox.warning(self, "参数无效", str(exc))

    def import_config(self):
        path, _ = QFileDialog.getOpenFileName(self, "导入机械臂配置", str(ROOT / "config"), "JSON 配置 (*.json)")
        if path:
            try:
                self.populate(RobotConfig.load(path))
            except Exception as exc:
                QMessageBox.warning(self, "导入失败", str(exc))

    def export_config(self):
        try:
            config = self.collect()
        except Exception as exc:
            QMessageBox.warning(self, "参数无效", str(exc))
            return
        path, _ = QFileDialog.getSaveFileName(self, "导出机械臂配置", str(ROOT / "config" / "robot-export.json"), "JSON 配置 (*.json)")
        if path:
            try:
                config.save(path)
            except Exception as exc:
                QMessageBox.warning(self, "导出失败", str(exc))


class MainWindow(QMainWindow):
    def __init__(self, config: RobotConfig):
        super().__init__()
        self.setWindowTitle("六轴机械臂 · UART 控制台")
        self.resize(1440, 1000)
        self.setMinimumSize(1120, 830)
        self.controller = Controller(config)
        self.snapshot: dict = {"connected": False, "axes": []}
        self.poses: list[dict] = []
        self.pose_path = ROOT / "config" / "poses.json"
        self.cards: list[AxisCard] = []
        self.port_selectors: dict[str, QComboBox] = {}
        self.controller.snapshot_changed.connect(self.update_snapshot)
        self.controller.log_message.connect(self.add_log)
        central = QWidget()
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)
        layout.setContentsMargins(24, 20, 24, 12)
        layout.setSpacing(15)
        heading = QHBoxLayout()
        title = QVBoxLayout()
        title.setSpacing(3)
        title.addWidget(label("ROBOT CONTROL / 06 AXES", "eyebrow"))
        title.addWidget(label("六轴机械臂控制台", "title"))
        title.addWidget(label("关节空间控制  ·  USB–TTL / UART  ·  输出端角度", "subtitle"))
        heading.addLayout(title)
        heading.addStretch()
        self.mode_badge = label("离线准备", "badge")
        heading.addWidget(self.mode_badge)
        self.stop_button = button("■  软件停止 / 锁定", lambda: self.call(self.controller.stop), "stop", "立即请求六轴停止，保留使能力矩，并锁定新的运动命令。不能替代硬件急停。")
        self.stop_button.setMinimumWidth(210)
        heading.addWidget(self.stop_button)
        layout.addLayout(heading)
        self.connection_panel = QFrame()
        self.connection_panel.setObjectName("panel")
        connection_layout = QVBoxLayout(self.connection_panel)
        connection_layout.setContentsMargins(15, 12, 15, 12)
        connection_top = QHBoxLayout()
        connection_top.addWidget(label("连接方式"))
        self.mode = QComboBox()
        self.mode.addItems(["离线仿真", "真实串口"])
        self.mode.setToolTip("默认使用离线仿真，不访问实际串口")
        self.mode.currentIndexChanged.connect(self.update_connection_fields)
        connection_top.addWidget(self.mode)
        self.ports_layout = QHBoxLayout()
        connection_top.addLayout(self.ports_layout, 1)
        self.refresh_button = button("刷新串口", self.refresh_ports, tip="重新枚举 Windows 上的串口设备")
        connection_top.addWidget(self.refresh_button)
        self.config_button = button("参数配置", self.edit_config, tip="编辑串口、地址、减速比、方向与软限位；仅断开时可用")
        connection_top.addWidget(self.config_button)
        self.connect_button = button("连接仿真", self.toggle_connection, "primary")
        self.connect_button.setMinimumWidth(110)
        connection_top.addWidget(self.connect_button)
        connection_layout.addLayout(connection_top)
        self.connection_note = label("仿真已就绪。连接后使能，即可验证目标运动、点动与示教流程。")
        self.connection_note.setWordWrap(True)
        connection_layout.addWidget(self.connection_note)
        layout.addWidget(self.connection_panel)
        self.tabs = QTabWidget()
        layout.addWidget(self.tabs, 1)
        self.control_page = QWidget()
        control_layout = QVBoxLayout(self.control_page)
        control_layout.setContentsMargins(0, 8, 0, 0)
        toolbar = QHBoxLayout()
        self.enable_button = button("六轴使能", lambda: self.call(self.controller.enable_all, True), tip="开启六个驱动器的使能，保持关节力矩")
        self.disable_button = button("六轴失能", self.disable_all, tip="关闭六轴力矩。重力负载机构可能自由下落，请先支撑机械臂。")
        self.setup_button = button("确认机构参数", self.confirm_setup, tip="实机每次连接后确认方向、软限位和速度设置")
        self.zero_button = button("当前位姿设为零点", self.set_zero, tip="将目前六轴位置设为软件坐标零点；不会让机械臂运动")
        self.reset_button = button("解除停止锁定", lambda: self.call(self.controller.reset_stop), tip="只解除软件锁定，不会恢复或自动执行任何运动")
        for btn in (self.enable_button, self.disable_button, self.setup_button, self.zero_button, self.reset_button):
            toolbar.addWidget(btn)
        toolbar.addStretch()
        toolbar.addWidget(label("点动步长"))
        self.jog_step = number(0.01, 10, 1, " °")
        self.jog_step.setMaximumWidth(105)
        self.jog_step.setToolTip("每次点击 + 或 −，移动一次指定角度")
        toolbar.addWidget(self.jog_step)
        control_layout.addLayout(toolbar)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        self.cards_widget = QWidget()
        self.cards_grid = QGridLayout(self.cards_widget)
        self.cards_grid.setContentsMargins(0, 7, 0, 7)
        self.cards_grid.setSpacing(12)
        scroll.setWidget(self.cards_widget)
        control_layout.addWidget(scroll, 1)
        move_panel = QFrame()
        move_panel.setObjectName("panel")
        move_layout = QHBoxLayout(move_panel)
        move_layout.setContentsMargins(15, 11, 15, 11)
        move_layout.addWidget(label("六轴目标", "axisName"))
        move_layout.addWidget(label("按各关节限速校验  ·  依次下发"))
        move_layout.addStretch()
        self.copy_button = button("当前位置 → 目标", self.copy_current, tip="仅将当前角度填入六个目标框")
        move_layout.addWidget(self.copy_button)
        move_layout.addWidget(label("统一速度"))
        self.all_speed = number(0.01, 5, 1, " °/s")
        self.all_speed.setMaximumWidth(115)
        self.all_speed.setToolTip("用于全轴和示教运行；不能超过任意关节的限速")
        move_layout.addWidget(self.all_speed)
        self.run_all = button("▶  运行六轴目标", self.move_all, "primary", "读取六个目标角度，以统一关节速度运行")
        move_layout.addWidget(self.run_all)
        control_layout.addWidget(move_panel)
        self.tabs.addTab(self.control_page, "关节控制")
        self.build_pose_tab()
        self.build_log_tab()
        self.statusBar().showMessage("未连接 · 默认离线仿真")
        self.rebuild_config()
        self.load_poses()
        self.update_snapshot(self.snapshot)
        self.add_log("控制台已启动；默认离线仿真。关节角度按各轴减速比换算。")

    def build_pose_tab(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 12, 0, 0)
        note = label("示教点保存六个关节角度。填入目标只更新输入框；执行选中点才发送运动命令。")
        note.setWordWrap(True)
        layout.addWidget(note)
        tools = QHBoxLayout()
        self.pose_name = QLineEdit()
        self.pose_name.setPlaceholderText("示教点名称，例如：待机位")
        self.pose_name.setMaxLength(80)
        self.pose_name.setToolTip("新示教点名称；名称必须唯一")
        tools.addWidget(self.pose_name, 1)
        self.record_button = button("＋  记录当前位姿", self.record_pose, "primary")
        tools.addWidget(self.record_button)
        tools.addWidget(button("导入示教文件…", self.import_poses))
        tools.addWidget(button("导出示教文件…", self.export_poses))
        layout.addLayout(tools)
        self.pose_table = QTableWidget(0, 8)
        self.pose_table.setHorizontalHeaderLabels(["示教点", "J1 / °", "J2 / °", "J3 / °", "J4 / °", "J5 / °", "J6 / °", "记录时间"])
        self.pose_table.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self.pose_table.setSelectionMode(QTableWidget.SelectionMode.SingleSelection)
        self.pose_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.pose_table.verticalHeader().setVisible(False)
        self.pose_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.pose_table.itemDoubleClicked.connect(lambda _: self.load_pose_targets())
        self.pose_table.setToolTip("双击示教点仅填入目标，不执行运动")
        layout.addWidget(self.pose_table, 1)
        actions = QHBoxLayout()
        actions.addWidget(button("删除选中点", self.delete_pose))
        actions.addStretch()
        actions.addWidget(button("填入关节目标", self.load_pose_targets))
        self.pose_run = button("▶  执行选中点", self.run_pose, "primary")
        actions.addWidget(self.pose_run)
        layout.addLayout(actions)
        layout.addWidget(label("示教记录保存在 config/poses.json；真实机构调整零点后，应重新核对已保存的示教角度。"))
        self.tabs.addTab(page, "示教点")

    def build_log_tab(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 12, 0, 0)
        tools = QHBoxLayout()
        tools.addWidget(label("连接、指令、状态及通信错误记录"))
        tools.addStretch()
        self.auto_scroll = QCheckBox("自动滚动")
        self.auto_scroll.setChecked(True)
        tools.addWidget(self.auto_scroll)
        tools.addWidget(button("清空显示", lambda: self.log.clear()))
        tools.addWidget(button("导出日志…", self.export_log))
        layout.addLayout(tools)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(3000)
        self.log.setPlaceholderText("通信日志将在这里显示…")
        layout.addWidget(self.log, 1)
        self.tabs.addTab(page, "通信日志")

    def rebuild_config(self):
        while self.cards_grid.count():
            item = self.cards_grid.takeAt(0)
            if item.widget():
                item.widget().deleteLater()
        self.cards = []
        for index, axis in enumerate(self.controller.config.axes):
            card = AxisCard(axis, index, self)
            self.cards.append(card)
            self.cards_grid.addWidget(card, index // 2, index % 2)
        while self.ports_layout.count():
            item = self.ports_layout.takeAt(0)
            if item.widget():
                item.widget().deleteLater()
        self.port_selectors = {}
        for bus in self.controller.config.buses:
            name_label = label(f"{bus.name}")
            name_label.setFixedWidth(max(18, len(bus.name) * 12))
            self.ports_layout.addWidget(name_label)
            combo = QComboBox()
            combo.setEditable(True)
            combo.setMinimumWidth(100)
            combo.setMaximumWidth(180)
            combo.setToolTip(f"串口组 {bus.name}：{bus.baudrate} 波特；可手动输入 COM 端口")
            combo.addItem(bus.port)
            self.ports_layout.addWidget(combo)
            self.port_selectors[bus.name] = combo
        self.ports_layout.addStretch()
        self.refresh_ports()
        max_speed = min(min(a.max_speed_deg_s, a.max_motor_rpm*6/a.ratio) for a in self.controller.config.axes)
        self.all_speed.setMaximum(max_speed)
        self.update_connection_fields()

    def refresh_ports(self):
        try:
            ports = sorted(p.device for p in list_ports.comports())
            for combo in self.port_selectors.values():
                selected = combo.currentText()
                combo.clear()
                combo.addItem("")
                combo.addItems(ports)
                combo.setCurrentText(selected)
        except Exception as exc:
            self.add_log(f"枚举串口失败：{exc}")

    def update_connection_fields(self):
        connected = self.snapshot.get("connected", False)
        busy = self.snapshot.get("busy", False)
        simulation = self.mode.currentIndex() == 0
        for combo in self.port_selectors.values():
            combo.setEnabled(not simulation and not connected and not busy)
        self.refresh_button.setEnabled(not connected and not busy)
        if not connected:
            self.connect_button.setText("连接仿真" if simulation else "连接串口")
            self.connection_note.setText("仿真已就绪。连接后使能，即可验证目标运动、点动与示教流程。" if simulation else
                "一个 USB–TTL 串口连接六轴，驱动地址为 1–6；连接后须确认机构参数并建立软件零点。")

    def call(self, function, *args) -> bool:
        try:
            function(*args)
            return True
        except Exception as exc:
            self.add_log(f"操作失败：{exc}")
            QMessageBox.warning(self, "操作未完成", str(exc))
            return False

    def toggle_connection(self):
        if self.snapshot.get("connected", False):
            self.call(self.controller.disconnect_controller)
            return
        config = copy.deepcopy(self.controller.config)
        for bus in config.buses:
            bus.port = self.port_selectors[bus.name].currentText().strip()
        try:
            config.validate()
            if self.mode.currentIndex() != 0 and any(not b.port for b in config.buses):
                raise ValueError("请为每个串口组选择 COM 端口。")
            self.controller.set_config(config)
            config.save()
            self.controller.connect_controller(self.mode.currentIndex() == 0)
        except Exception as exc:
            self.add_log(f"连接失败：{exc}")
            QMessageBox.warning(self, "连接失败", str(exc))

    def edit_config(self):
        if self.snapshot.get("connected", False):
            return
        dialog = ConfigDialog(self.controller.config, self)
        if dialog.exec() == QDialog.DialogCode.Accepted and dialog.result_config:
            try:
                self.controller.set_config(dialog.result_config)
                dialog.result_config.save()
                self.rebuild_config()
                self.update_snapshot(self.snapshot)
                self.add_log("机械臂参数已保存并应用。")
            except Exception as exc:
                QMessageBox.warning(self, "保存失败", str(exc))

    def confirm_setup(self):
        result = QMessageBox.question(self, "确认实机机构参数",
            "请确认本次连接的驱动器地址、减速比、运动正方向、软限位和速度与实际机械臂一致。\n\n确认后仍需建立当前位姿的软件零点。",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel, QMessageBox.StandardButton.Cancel)
        if result == QMessageBox.StandardButton.Yes:
            self.call(self.controller.confirm_setup)

    def set_zero(self):
        if not self.snapshot.get("simulation", True):
            result = QMessageBox.question(self, "建立软件零点",
            "将当前在线轴的实际位姿定义为 0°，未连接的轴将跳过。\n\n请先将机构放在已知、可安全运动的零位。此操作不会自动寻找原点，也不会移动机械臂。",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel, QMessageBox.StandardButton.Cancel)
            if result != QMessageBox.StandardButton.Yes:
                return
        self.call(self.controller.set_zero)

    def disable_all(self):
        if not self.snapshot.get("simulation", True):
            result = QMessageBox.question(self, "释放六轴力矩",
                "失能将释放电机保持力矩。请确认机械臂已支撑，重力负载不会下落。",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel, QMessageBox.StandardButton.Cancel)
            if result != QMessageBox.StandardButton.Yes:
                return
        self.call(self.controller.enable_all, False)

    def move_axis(self, index: int):
        card = self.cards[index]
        self.call(self.controller.move_joint, index, card.target.value(), card.speed.value())

    def jog_axis(self, index: int, direction: int):
        self.call(self.controller.jog, index, direction*self.jog_step.value(), self.cards[index].speed.value())

    def move_all(self):
        self.call(self.controller.move_all, [card.target.value() for card in self.cards], self.all_speed.value())

    def copy_current(self):
        for card, axis in zip(self.cards, self.snapshot.get("axes", [])):
            card.target.setValue(axis.get("joint_deg", 0))

    def update_snapshot(self, snapshot: dict):
        self.snapshot = snapshot
        connected = bool(snapshot.get("connected", False))
        busy = bool(snapshot.get("busy", False))
        latched = bool(snapshot.get("latched", False))
        referenced = bool(snapshot.get("referenced", False))
        setup = bool(snapshot.get("setup_confirmed", False))
        simulation = bool(snapshot.get("simulation", self.mode.currentIndex() == 0))
        axes = snapshot.get("axes", [])
        online_axes = [a for a in axes if a.get("online")]
        all_ready = bool(online_axes) and all(a.get("enabled") and not a.get("fault") for a in online_axes)
        motion = connected and not latched and referenced and setup and not busy and all_ready
        for index, card in enumerate(self.cards):
            card.update_axis(axes[index] if index < len(axes) else {}, motion, connected)
        self.mode.setEnabled(not connected and not busy)
        self.config_button.setEnabled(not connected and not busy)
        self.connect_button.setEnabled(connected or not busy)
        self.connect_button.setText("断开连接" if connected else ("连接仿真" if self.mode.currentIndex() == 0 else "连接串口"))
        self.enable_button.setEnabled(connected and not busy and not latched)
        self.disable_button.setEnabled(connected and not busy)
        self.setup_button.setEnabled(connected and not busy and not simulation and not setup)
        self.zero_button.setEnabled(connected and not busy and not latched and (simulation or setup))
        self.reset_button.setEnabled(connected and latched and not busy)
        self.copy_button.setEnabled(connected and len(axes) == 6)
        self.run_all.setEnabled(bool(motion and all_ready))
        self.pose_run.setEnabled(bool(motion and all_ready))
        self.record_button.setEnabled(connected and referenced and not busy and bool(online_axes))
        self.enable_button.setText("在线轴使能")
        self.disable_button.setText("在线轴失能")
        self.run_all.setText("运行在线轴目标")
        self.stop_button.setText("■  已停止锁定" if latched else "■  软件停止 / 锁定")
        self.mode_badge.setText("停止锁定" if latched else "仿真已连接" if connected and simulation else "实机已连接" if connected else "离线准备")
        self.mode_badge.setStyleSheet("background:#4e2536; color:#ffa8b7;" if latched else "")
        self.update_connection_fields()
        if connected:
            if latched:
                text = "软件停止已锁定。解除锁定后，需要重新点击运行；不会自动恢复运动。"
            elif not setup:
                text = "实机已连接：请核对机构参数，然后点击「确认机构参数」。"
            elif not referenced:
                text = "机构参数已确认：请将当前已知位姿设为软件零点。"
            else:
                text = "软件坐标已建立 · " + ("仿真模式" if simulation else "真实串口模式") + " · " + ("正在处理命令" if busy else "可进行关节控制")
            missing = "、".join(a.get("name",f"J{i+1}") for i,a in enumerate(axes) if not a.get("online"))
            text += f" · 在线 {len(online_axes)}/6" + (f" · 未连接：{missing}（已跳过）" if missing else "")
            self.connection_note.setText(text)
        message = snapshot.get("message", "")
        self.statusBar().showMessage(message or ("已连接" if connected else "未连接 · 默认离线仿真"))

    def add_log(self, message: str):
        stamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        if not hasattr(self, "log"):
            return
        scroll = self.log.verticalScrollBar()
        old_value = scroll.value()
        self.log.appendPlainText(f"{stamp}  {message}")
        scroll.setValue(scroll.maximum() if self.auto_scroll.isChecked() else old_value)

    @staticmethod
    def validate_poses(data) -> list[dict]:
        items = data.get("poses") if isinstance(data, dict) else data
        if not isinstance(items, list):
            raise ValueError("示教文件应包含 poses 数组。")
        result = []
        names = set()
        for pose in items:
            if not isinstance(pose, dict) or not isinstance(pose.get("name"), str) or not pose["name"].strip():
                raise ValueError("每个示教点必须有名称。")
            name = pose["name"].strip()
            values = pose.get("joint_deg")
            if not isinstance(values, list) or len(values) != 6:
                raise ValueError(f"示教点「{name}」必须包含 6 个关节角度。")
            values = [float(value) for value in values]
            if not all(math.isfinite(value) for value in values):
                raise ValueError("示教角度必须是有限数值。")
            if name in names:
                raise ValueError(f"示教点名称重复：{name}")
            names.add(name)
            indices = pose.get("axis_indices",list(range(6)))
            if not isinstance(indices,list) or not indices or any(type(i) is not int or not 0 <= i < 6 for i in indices) or len(set(indices)) != len(indices):
                raise ValueError("示教点的关节列表无效")
            result.append({"name": name, "joint_deg": values, "created": str(pose.get("created", "")), "axis_indices":indices})
        return result

    def load_poses(self):
        if self.pose_path.exists():
            try:
                self.poses = self.validate_poses(json.loads(self.pose_path.read_text(encoding="utf-8")))
            except Exception as exc:
                self.add_log(f"示教文件读取失败，原文件保留：{exc}")
                self.pose_path = self.pose_path.with_name("poses-recovered.json")
        self.refresh_pose_table()

    def save_poses(self, path=None):
        target = Path(path) if path else self.pose_path
        target.parent.mkdir(parents=True, exist_ok=True)
        temp = target.with_suffix(".tmp")
        temp.write_text(json.dumps({"schema": 1, "poses": self.poses}, ensure_ascii=False, indent=2), encoding="utf-8")
        os.replace(temp, target)

    def refresh_pose_table(self):
        self.pose_table.setRowCount(len(self.poses))
        for row, pose in enumerate(self.poses):
            indices = pose.get("axis_indices",range(6))
            texts = [pose["name"], *[f"{a:.2f}" if i in indices else "—" for i,a in enumerate(pose["joint_deg"])], pose.get("created", "")]
            for col, text in enumerate(texts):
                self.pose_table.setItem(row, col, QTableWidgetItem(text))

    def record_pose(self):
        axes = self.snapshot.get("axes", [])
        if len(axes) != 6 or not self.snapshot.get("referenced"):
            return
        name = self.pose_name.text().strip() or f"示教点 {len(self.poses)+1:02d}"
        if any(pose["name"] == name for pose in self.poses):
            QMessageBox.warning(self, "名称重复", "请为新示教点输入不同名称。")
            return
        self.poses.append({"name": name, "joint_deg": [a["joint_deg"] for a in axes], "created": datetime.now().strftime("%Y-%m-%d %H:%M:%S"), "axis_indices":[i for i,a in enumerate(axes) if a.get("online")]})
        if self.call(self.save_poses):
            self.refresh_pose_table()
            self.pose_name.clear()
            self.add_log(f"已记录示教点：{name}")

    def selected_pose(self):
        row = self.pose_table.currentRow()
        if not 0 <= row < len(self.poses):
            QMessageBox.information(self, "选择示教点", "请先选中一个示教点。")
            return None
        return self.poses[row]

    def load_pose_targets(self):
        pose = self.selected_pose()
        if pose:
            try:
                for i in pose.get("axis_indices",range(6)):
                    self.controller.config.axes[i].validate_target(pose["joint_deg"][i], self.all_speed.value())
            except Exception as exc:
                QMessageBox.warning(self, "示教点超出当前设置", str(exc))
                return
            for card, value in zip(self.cards, pose["joint_deg"]):
                card.target.setValue(value)
            self.tabs.setCurrentIndex(0)
            self.add_log(f"已填入示教目标「{pose['name']}」；尚未运行。")

    def run_pose(self):
        pose = self.selected_pose()
        if pose:
            self.call(self.controller.move_targets, {i:pose["joint_deg"][i] for i in pose.get("axis_indices",range(6))}, self.all_speed.value())

    def delete_pose(self):
        row = self.pose_table.currentRow()
        if 0 <= row < len(self.poses):
            removed = self.poses.pop(row)
            if self.call(self.save_poses):
                self.refresh_pose_table()
                self.add_log(f"已删除示教点：{removed['name']}")

    def import_poses(self):
        path, _ = QFileDialog.getOpenFileName(self, "导入示教点", str(ROOT / "config"), "示教 JSON (*.json)")
        if not path:
            return
        try:
            incoming = self.validate_poses(json.loads(Path(path).read_text(encoding="utf-8")))
            existing = {pose["name"] for pose in self.poses}
            for pose in incoming:
                original, count = pose["name"], 2
                while pose["name"] in existing:
                    pose["name"] = f"{original} ({count})"
                    count += 1
                existing.add(pose["name"])
            self.poses.extend(incoming)
            self.save_poses()
            self.refresh_pose_table()
            self.add_log(f"已导入 {len(incoming)} 个示教点；相同名称自动添加序号。")
        except Exception as exc:
            QMessageBox.warning(self, "导入失败", str(exc))

    def export_poses(self):
        path, _ = QFileDialog.getSaveFileName(self, "导出示教点", str(ROOT / "config" / "poses-export.json"), "示教 JSON (*.json)")
        if path:
            self.call(self.save_poses, path)

    def export_log(self):
        path, _ = QFileDialog.getSaveFileName(self, "导出通信日志", str(ROOT / "work" / "uart-log.txt"), "文本日志 (*.txt)")
        if path:
            self.call(lambda: Path(path).write_text(self.log.toPlainText(), encoding="utf-8"))

    def closeEvent(self, event):
        self.controller.shutdown()
        event.accept()
