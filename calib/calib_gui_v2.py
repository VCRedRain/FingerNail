"""
指甲標定台控制 GUI（第二版：標定台控制 + 三維力傳感器）
Auto Sensor Calibration Platform — Stage Control GUI v2

功能
  - 連線到標定台主控板（STM32，USB 虛擬序列埠）
  - STOP ALL（按鈕或 Esc 鍵，任何時候都有效）
  - 回原點（ORIGIN_ALL）、設目前位置為零點（HOME_ALL）、回到 0（GOTOHOME ALL）
  - X / Y / Z 點動（可選步距）
  - Z 軸「按住慢速移動、放開停止」（向上 / 向下）
  - 移動到指定座標（MOVE_TO_MULTI）
  - 即時位置顯示（步數，設定好每 mm 步數後同時顯示 mm）
  - 軟限位：超出範圍的 MOVE_TO 會被拒絕；慢速移動超出範圍會自動停止
  - CLI：可輸入任何韌體指令，↑ / ↓ 叫出歷史指令
  - 設定自動存成同資料夾的 calib_gui_settings.json

第二版新增：三維力傳感器（3DFS，Modbus RTU）
  - 即時讀取 Fx / Fy / Fz，大字數值 + 即時曲線
  - 歸零（以最近 1 秒平均為零點）、各軸正負號反轉
  - 力上限保護：任一軸 |F| 超過上限 → STOP ALL，並讓 Z 往反方向退回設定步數
  - 力資料中斷保護：力傳感器已連線但超過 0.5 秒沒有新資料時，若 Z 正在 VEL 移動就停下
  - 記錄：力值 + 標定台位置存成 CSV（data/<啟動時間>/force_rec_NN.csv）

座標方向（依韌體與實機）：Z 向上為正、向下為負。

用法：
    python calib_gui_v2.py
需要套件：
    pip install PySide6 pyserial pymodbus pyqtgraph

之後的版本會再加入 TCS34725 的讀值與「標定」快照記錄。
"""

import csv
import inspect
import json
import logging
import os
import sys
import threading
import time
from collections import deque
from datetime import datetime

import serial
import serial.tools.list_ports
from PySide6.QtCore import QObject, Qt, QTimer, Signal
from PySide6.QtGui import QFont, QKeySequence, QShortcut
from PySide6.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFrame, QGridLayout,
    QGroupBox, QHBoxLayout, QLabel, QLineEdit, QMainWindow, QMessageBox,
    QPlainTextEdit, QPushButton, QScrollArea, QSpinBox, QTabWidget, QVBoxLayout, QWidget,
)
import numpy as np
import pyqtgraph as pg   # 要在 PySide6 之後 import，才會使用 PySide6

try:
    from pymodbus.client import ModbusSerialClient
except ImportError:      # 沒裝 pymodbus 時，標定台功能仍可使用
    ModbusSerialClient = None
logging.getLogger("pymodbus").setLevel(logging.CRITICAL)

APP_DIR = os.path.dirname(os.path.abspath(__file__))
SETTINGS_PATH = os.path.join(APP_DIR, "calib_gui_settings.json")
AXES = ("X", "Y", "Z")
POS_KEYS = {"X": "px", "Y": "py", "Z": "pz"}
STAGE_BAUD = 115200            # USB CDC 會忽略鮑率，填慣例值即可
TELEMETRY_TIMEOUT_S = 1.0      # 超過這麼久沒收到狀態行就顯示紅燈
MOVE_TO_SPEED_SPS = 5000       # 韌體 MOVE_TO 的固定速度（步/秒）
LIMIT_LOOKAHEAD_S = 0.03       # 慢速移動接近軟限位時，提早這麼多秒的移動量就停
FORCE_TIMEOUT_S = 0.5          # 力傳感器超過這麼久沒資料 → 視為中斷
FORCE_BUFFER_S = 120           # 力資料在記憶體保留的秒數（畫圖、歸零用）
ZERO_AVG_S = 1.0               # 歸零時取最近幾秒平均
DATA_DIR = os.path.join(APP_DIR, "data")

DEFAULT_SETTINGS = {
    "stage_port": "",
    "steps_per_mm": {"X": 0.0, "Y": 0.0, "Z": 0.0},   # 0 = 尚未量測
    "soft_limit_enabled": True,
    # 每軸 [最小, 最大]（步），None = 該方向不限制
    "limits": {"X": [None, None], "Y": [None, None], "Z": [None, None]},
    "origin_speed": 4000,
    "z_slow_speed": 200,
    "jog_step": 1000,
    "show_telemetry": False,
    # ---- 三維力傳感器（3DFS）----
    "force_port": "",
    "force_baud": 19200,
    "force_slave": 1,
    "force_address": 2,        # 協議地址（0-based）；MATLAB 的 3 = 這裡的 2
    "force_divisor": 1000.0,   # 讀值 = int16 暫存器值 / 這個數
    "force_unit": "N",         # 單位尚待確認，只影響顯示
    "force_poll_ms": 10,       # 每次讀取之間的間隔
    "force_invert": {"X": False, "Y": False, "Z": False},
    "force_limit_enabled": True,
    "force_limit": 5.0,        # 任一軸 |F| 超過就停
    "force_retreat_steps": 200,
    "plot_window_s": 30,
}

JOG_STEPS = [1, 10, 100, 1000, 5000, 10000, 50000]


# ============================================================
# 設定檔
# ============================================================
def load_settings():
    s = json.loads(json.dumps(DEFAULT_SETTINGS))
    try:
        with open(SETTINGS_PATH, encoding="utf-8") as f:
            saved = json.load(f)
        for k, v in saved.items():
            if k in s:
                if isinstance(s[k], dict) and isinstance(v, dict):
                    s[k].update(v)
                else:
                    s[k] = v
    except (OSError, ValueError):
        pass
    return s


def save_settings(s):
    try:
        with open(SETTINGS_PATH, "w", encoding="utf-8") as f:
            json.dump(s, f, ensure_ascii=False, indent=2)
    except OSError as e:
        print(f"無法儲存設定：{e}")


# ============================================================
# 標定台裝置：序列埠讀寫（背景執行緒讀取，主執行緒送指令）
# 之後的 3DFS、TCS34725 也會用同樣的模式各自一個類別
# ============================================================
class StageDevice(QObject):
    telemetry = Signal(dict)         # 解析後的狀態行（含電腦時間 t_pc）
    response = Signal(str)           # OK / ERR / JSON 等回應
    connection_changed = Signal(bool)
    error = Signal(str)

    def __init__(self):
        super().__init__()
        self.ser = None
        self._thread = None
        self._stop = threading.Event()
        self._lock = threading.Lock()

    @property
    def connected(self):
        return self.ser is not None and self.ser.is_open

    def open(self, port):
        if self.connected:
            return True
        try:
            self.ser = serial.Serial(port, STAGE_BAUD, timeout=0.05, write_timeout=0.5)
        except (serial.SerialException, OSError) as e:
            self.ser = None
            self.error.emit(f"無法開啟 {port}：{e}")
            return False
        self._stop.clear()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        self.connection_changed.emit(True)
        return True

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self.ser is not None:
            try:
                self.ser.close()
            except (serial.SerialException, OSError):
                pass
            self.ser = None
        self.connection_changed.emit(False)

    def write_line(self, cmd):
        if not self.connected:
            self.error.emit("標定台尚未連線")
            return False
        try:
            with self._lock:
                self.ser.write((cmd + "\n").encode("ascii", errors="ignore"))
            return True
        except (serial.SerialException, OSError) as e:
            self.error.emit(f"送出失敗：{e}")
            return False

    def _reader(self):
        buf = b""
        while not self._stop.is_set():
            try:
                data = self.ser.read(self.ser.in_waiting or 1)
            except (serial.SerialException, OSError, TypeError, AttributeError) as e:
                if not self._stop.is_set():
                    self.error.emit(f"序列埠中斷：{e}")
                    self.connection_changed.emit(False)
                return
            if not data:
                continue
            buf += data
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                self._handle(raw.decode("utf-8", errors="ignore").strip())
            if len(buf) > 4096:          # 防止沒有換行的垃圾資料塞爆
                buf = b""

    def _handle(self, line):
        if not line:
            return
        if line.startswith("T "):
            obj = parse_status_json(line[2:])
            if obj is not None:
                obj["t_pc"] = time.time()
                self.telemetry.emit(obj)
        else:
            self.response.emit(line)


def parse_status_json(payload):
    # 韌體的已知 bug：  ,"ls":"servo":{...}  → 修正成  ,"servo":{...}
    payload = payload.replace('"ls":"servo":', '"servo":')
    try:
        obj = json.loads(payload)
    except ValueError:
        return None
    if not all(k in obj for k in ("px", "py", "pz")):
        return None
    return obj


# ============================================================
# 三維力傳感器（3DFS）：Modbus RTU，背景執行緒輪詢
# 讀法與 Read_3DFS.py 相同：保持暫存器、3 個（X, Y, Z）、int16 / divisor
# ============================================================
def _read_holding(client, address, count, unit):
    # pymodbus 不同版本的從站參數名不同：device_id (>=3.10) / slave (3.x) / unit (2.x)
    params = inspect.signature(client.read_holding_registers).parameters
    for key in ("device_id", "slave", "unit"):
        if key in params:
            return client.read_holding_registers(address, count=count, **{key: unit})
    return client.read_holding_registers(address, count=count, unit=unit)


def _to_int16(v):
    return v - 0x10000 if v >= 0x8000 else v


class ForceDevice(QObject):
    sample = Signal(float, float, float, float)   # t_pc, x, y, z（換算後、未歸零）
    connection_changed = Signal(bool)
    error = Signal(str)
    status = Signal(str)

    def __init__(self):
        super().__init__()
        self.client = None
        self._thread = None
        self._stop = threading.Event()
        self.address = 2
        self.slave = 1
        self.divisor = 1000.0
        self.poll_s = 0.01

    @property
    def connected(self):
        return self.client is not None

    def open(self, port, baud, slave, address, divisor, poll_ms):
        if self.connected:
            return True
        if ModbusSerialClient is None:
            self.error.emit("沒有安裝 pymodbus，請先執行：pip install pymodbus")
            return False
        self.slave, self.address = int(slave), int(address)
        self.divisor, self.poll_s = float(divisor), max(0, poll_ms) / 1000.0
        client = ModbusSerialClient(port=port, baudrate=int(baud), bytesize=8,
                                    stopbits=1, parity="N", timeout=0.3)
        try:
            ok = client.connect()
        except Exception as e:          # noqa: BLE001  pymodbus 各版本例外不一
            ok, msg = False, str(e)
        else:
            msg = "無法開啟序列埠"
        if not ok:
            try:
                client.close()
            except Exception:           # noqa: BLE001
                pass
            self.error.emit(f"力傳感器 {port}：{msg}")
            return False
        self.client = client
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        self.connection_changed.emit(True)
        return True

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None
        if self.client is not None:
            try:
                self.client.close()
            except Exception:           # noqa: BLE001
                pass
            self.client = None
        self.connection_changed.emit(False)

    def _run(self):
        fails = 0
        while not self._stop.is_set():
            try:
                rr = _read_holding(self.client, self.address, 3, self.slave)
                if rr.isError():
                    raise IOError(str(rr))
                regs = rr.registers
                d = self.divisor or 1.0
                self.sample.emit(time.time(), _to_int16(regs[0]) / d,
                                 _to_int16(regs[1]) / d, _to_int16(regs[2]) / d)
                if fails >= 5:
                    self.status.emit("力傳感器恢復正常")
                fails = 0
            except Exception as e:      # noqa: BLE001
                fails += 1
                if fails == 5:
                    self.error.emit(f"力傳感器連續 5 次讀取失敗（請檢查 COM 埠、鮑率、從站地址）：{e}")
                time.sleep(0.1)
            if self.poll_s:
                time.sleep(self.poll_s)


# ============================================================
# 小元件
# ============================================================
class StatusLight(QLabel):
    COLORS = {"off": "#9e9e9e", "ok": "#2e7d32", "stale": "#c62828", "busy": "#ef6c00"}

    def __init__(self):
        super().__init__()
        self.setFixedSize(16, 16)
        self.set_state("off")

    def set_state(self, state):
        self.setStyleSheet(
            f"background:{self.COLORS[state]}; border-radius:8px; border:1px solid #555;")


class HistoryLineEdit(QLineEdit):
    """CLI 輸入框：↑ / ↓ 叫出歷史指令。"""
    def __init__(self):
        super().__init__()
        self.history = []
        self.idx = 0

    def push(self, text):
        if text and (not self.history or self.history[-1] != text):
            self.history.append(text)
        self.idx = len(self.history)

    def keyPressEvent(self, e):
        if e.key() == Qt.Key_Up and self.history:
            self.idx = max(0, self.idx - 1)
            self.setText(self.history[self.idx])
        elif e.key() == Qt.Key_Down and self.history:
            self.idx = min(len(self.history), self.idx + 1)
            self.setText(self.history[self.idx] if self.idx < len(self.history) else "")
        else:
            super().keyPressEvent(e)


class HoldButton(QPushButton):
    """按住時送出移動，放開時停止。"""
    def __init__(self, text, on_press, on_release):
        super().__init__(text)
        self.setAutoRepeat(False)
        self.pressed.connect(on_press)
        self.released.connect(on_release)


def _num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return 0.0


def _sign(x):
    v = _num(x)
    return 1 if v > 0 else (-1 if v < 0 else 0)


def limit_text(v):
    return "" if v is None else str(int(v))


def parse_limit(text):
    text = text.strip()
    if not text:
        return None
    return int(float(text))


# ============================================================
# 主視窗
# ============================================================
class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("指甲標定台控制 v2（標定台 + 三維力傳感器）")
        self.settings = load_settings()
        self.stage = StageDevice()
        self.force = ForceDevice()

        self.pos = {a: None for a in AXES}   # 最新位置（步）
        self.last_telem = 0.0
        self.telem_times = []
        self.vel_active = {}                 # 正在用 VEL 移動的軸 → 速度（步/秒，有正負）
        self.homing_since = None             # 送出 ORIGIN 的時間
        self.homing_axes = set()             # 正在回原點的軸
        self.homing_all = False              # 是否為 ORIGIN_ALL
        self._zero_since = None
        self.homed = False
        self.last_telem_log = 0.0
        self.last_z_dir = 0                  # 最近一次 Z 的移動方向（+1 上 / -1 下）

        # 力傳感器資料
        self.f_raw = (0.0, 0.0, 0.0)         # 最新原始值（換算後、未歸零）
        self.f_val = None                    # 最新顯示值（歸零、正負號之後）
        self.f_offset = [0.0, 0.0, 0.0]
        self.last_force = 0.0
        self.force_times = deque()
        n = int(FORCE_BUFFER_S * 200)
        self.fbuf_t = deque(maxlen=n)
        self.fbuf = [deque(maxlen=n) for _ in range(3)]
        self.fbuf_raw = [deque(maxlen=n) for _ in range(3)]
        self.force_tripped = False
        self.plot_paused = False
        self.t0 = time.time()

        # 記錄
        self.session_dir = None
        self.rec_file = None
        self.rec_writer = None
        self.rec_count = 0
        self.rec_rows = 0
        self.rec_start = 0.0

        self._build_ui()
        self._connect_signals()
        self.refresh_ports()

        self.ui_timer = QTimer(self)
        self.ui_timer.timeout.connect(self.update_ui)
        self.ui_timer.start(50)              # 畫面更新 20 Hz

        # Esc：任何時候（包含焦點在輸入框時）都會 STOP ALL
        sc = QShortcut(QKeySequence(Qt.Key_Escape), self)
        sc.setContext(Qt.ApplicationShortcut)
        sc.activated.connect(self.stop_all)

    # ---------------- 介面 ----------------
    def _build_ui(self):
        root = QWidget()
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.addLayout(self._build_connection_bar())

        body = QHBoxLayout()
        outer.addLayout(body, 1)

        left_w = QWidget()
        left = QVBoxLayout(left_w)
        left.setContentsMargins(0, 0, 0, 0)
        left.addWidget(self._build_motion_group())
        left.addWidget(self._build_moveto_group())
        tabs = QTabWidget()
        tabs.addTab(self._build_settings_group(), "標定台設定")
        tabs.addTab(self._build_force_settings_group(), "力傳感器設定")
        left.addWidget(tabs)
        left.addStretch(1)
        scroll = QScrollArea()                 # 螢幕不夠高時左欄可以捲動
        scroll.setWidget(left_w)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setMinimumWidth(left_w.sizeHint().width() + 20)
        body.addWidget(scroll, 0)

        right = QVBoxLayout()
        right.addWidget(self._build_position_group())
        right.addWidget(self._build_force_group(), 3)
        right.addWidget(self._build_cli_group(), 2)
        body.addLayout(right, 1)

        self.statusBar().showMessage("請選擇 COM 埠並連線")
        avail = QApplication.primaryScreen().availableGeometry()
        self.resize(min(1320, avail.width() - 20), min(940, avail.height() - 40))

    def _build_connection_bar(self):
        bar = QHBoxLayout()
        grid = QGridLayout()
        # 第一列：標定台
        grid.addWidget(QLabel("標定台："), 0, 0)
        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(260)
        grid.addWidget(self.port_combo, 0, 1)
        self.connect_btn = QPushButton("連線")
        self.connect_btn.setMinimumWidth(80)
        grid.addWidget(self.connect_btn, 0, 2)
        self.stage_light = StatusLight()
        grid.addWidget(self.stage_light, 0, 3)
        self.stage_state_lbl = QLabel("未連線")
        grid.addWidget(self.stage_state_lbl, 0, 4)
        self.homed_lbl = QLabel()
        grid.addWidget(self.homed_lbl, 0, 5)
        # 第二列：三維力傳感器
        grid.addWidget(QLabel("力傳感器："), 1, 0)
        self.fport_combo = QComboBox()
        self.fport_combo.setMinimumWidth(260)
        grid.addWidget(self.fport_combo, 1, 1)
        self.fconnect_btn = QPushButton("連線")
        self.fconnect_btn.setMinimumWidth(80)
        grid.addWidget(self.fconnect_btn, 1, 2)
        self.force_light = StatusLight()
        grid.addWidget(self.force_light, 1, 3)
        self.force_state_lbl = QLabel("未連線")
        grid.addWidget(self.force_state_lbl, 1, 4)
        self.refresh_btn = QPushButton("重新整理 COM 埠")
        grid.addWidget(self.refresh_btn, 1, 5)
        grid.setColumnMinimumWidth(4, 170)
        bar.addLayout(grid)
        bar.addStretch(1)

        self.stop_btn = QPushButton("STOP ALL  (Esc)")
        self.stop_btn.setMinimumSize(200, 56)
        self.stop_btn.setStyleSheet(
            "QPushButton{background:#d32f2f;color:white;font-size:18px;font-weight:bold;"
            "border-radius:6px;} QPushButton:pressed{background:#9a0007;}")
        bar.addWidget(self.stop_btn)
        return bar

    def _build_motion_group(self):
        g = QGroupBox("標定台控制")
        lay = QVBoxLayout(g)

        row = QHBoxLayout()
        self.origin_btn = QPushButton("回原點（找限位）")
        self.origin_btn.setToolTip("STEPPER ORIGIN_ALL：X、Y 往負方向、Z 往上，碰到限位開關後歸零")
        self.zero_btn = QPushButton("設目前位置為零點")
        self.zero_btn.setToolTip("STEPPER HOME_ALL：不會移動，只把目前位置設成 0")
        self.goto0_btn = QPushButton("回到 0")
        self.goto0_btn.setToolTip("GOTOHOME ALL：三軸同時移回位置 0")
        for b in (self.origin_btn, self.zero_btn, self.goto0_btn):
            row.addWidget(b)
        lay.addLayout(row)

        row = QHBoxLayout()
        self.enable_btn = QPushButton("啟用馬達")
        self.disable_btn = QPushButton("停用馬達")
        row.addWidget(self.enable_btn)
        row.addWidget(self.disable_btn)
        lay.addLayout(row)

        # 點動
        jog = QGroupBox(f"點動（MOVE_TO，速度固定 {MOVE_TO_SPEED_SPS} 步/秒）")
        jl = QGridLayout(jog)
        jl.addWidget(QLabel("步距："), 0, 0)
        self.jog_combo = QComboBox()
        for s in JOG_STEPS:
            self.jog_combo.addItem(f"{s} 步", s)
        i = self.jog_combo.findData(self.settings.get("jog_step", 1000))
        self.jog_combo.setCurrentIndex(i if i >= 0 else 3)
        jl.addWidget(self.jog_combo, 0, 1, 1, 2)
        self.jog_mm_lbl = QLabel()
        jl.addWidget(self.jog_mm_lbl, 0, 3, 1, 2)

        self.jog_btns = {}
        specs = [("Y+", "Y", +1, 1, 1), ("X−", "X", -1, 2, 0), ("X+", "X", +1, 2, 2),
                 ("Y−", "Y", -1, 3, 1), ("Z↑ (+)", "Z", +1, 1, 4), ("Z↓ (−)", "Z", -1, 3, 4)]
        for text, axis, sign, r, c in specs:
            b = QPushButton(text)
            b.setMinimumSize(70, 36)
            b.clicked.connect(lambda _=False, a=axis, s=sign: self.jog(a, s))
            jl.addWidget(b, r, c)
            self.jog_btns[(axis, sign)] = b
        lay.addWidget(jog)

        # Z 慢速
        zs = QGroupBox("Z 慢速移動（按住移動、放開停止）")
        zl = QGridLayout(zs)
        zl.addWidget(QLabel("速度（步/秒）："), 0, 0)
        self.zspeed_spin = QSpinBox()
        self.zspeed_spin.setRange(1, 5000)
        self.zspeed_spin.setValue(int(self.settings.get("z_slow_speed", 200)))
        zl.addWidget(self.zspeed_spin, 0, 1)
        self.zspeed_mm_lbl = QLabel()
        zl.addWidget(self.zspeed_mm_lbl, 0, 2)
        self.zup_btn = HoldButton("按住 Z↑ 慢速", lambda: self.z_hold(+1), self.z_release)
        self.zdn_btn = HoldButton("按住 Z↓ 慢速", lambda: self.z_hold(-1), self.z_release)
        for b in (self.zup_btn, self.zdn_btn):
            b.setMinimumHeight(40)
        zl.addWidget(self.zup_btn, 1, 0, 1, 2)
        zl.addWidget(self.zdn_btn, 1, 2)
        lay.addWidget(zs)
        return g

    def _build_moveto_group(self):
        g = QGroupBox("移動到座標（步，MOVE_TO_MULTI）")
        lay = QGridLayout(g)
        self.target_spins = {}
        for i, a in enumerate(AXES):
            lay.addWidget(QLabel(f"{a}："), 0, i * 2)
            sp = QSpinBox()
            sp.setRange(-100_000_000, 100_000_000)
            sp.setSingleStep(100)
            sp.setMinimumWidth(110)
            lay.addWidget(sp, 0, i * 2 + 1)
            self.target_spins[a] = sp
        self.fill_btn = QPushButton("帶入目前位置")
        self.moveto_btn = QPushButton("移動")
        self.moveto_btn.setStyleSheet("font-weight:bold;")
        lay.addWidget(self.fill_btn, 1, 0, 1, 3)
        lay.addWidget(self.moveto_btn, 1, 3, 1, 3)
        return g

    def _build_settings_group(self):
        g = QWidget()
        lay = QGridLayout(g)
        lay.addWidget(QLabel("軸"), 0, 0)
        lay.addWidget(QLabel("每 mm 步數"), 0, 1)
        lay.addWidget(QLabel("軟限位 最小"), 0, 2)
        lay.addWidget(QLabel("軟限位 最大"), 0, 3)
        self.spm_spins, self.lim_edits = {}, {}
        for r, a in enumerate(AXES, start=1):
            lay.addWidget(QLabel(a), r, 0)
            sp = QDoubleSpinBox()
            sp.setRange(0, 1_000_000)
            sp.setDecimals(3)
            sp.setSpecialValueText("未設定")
            sp.setValue(float(self.settings["steps_per_mm"].get(a, 0.0)))
            lay.addWidget(sp, r, 1)
            self.spm_spins[a] = sp
            lo, hi = self.settings["limits"].get(a, [None, None])
            e_lo, e_hi = QLineEdit(limit_text(lo)), QLineEdit(limit_text(hi))
            for e in (e_lo, e_hi):
                e.setPlaceholderText("不限制")
                e.setMaximumWidth(120)
            lay.addWidget(e_lo, r, 2)
            lay.addWidget(e_hi, r, 3)
            self.lim_edits[a] = (e_lo, e_hi)
        self.limit_chk = QCheckBox("啟用軟限位")
        self.limit_chk.setChecked(bool(self.settings.get("soft_limit_enabled", True)))
        lay.addWidget(self.limit_chk, 4, 0, 1, 2)
        lay.addWidget(QLabel("回原點速度（步/秒）："), 5, 0, 1, 2)
        self.origin_spin = QSpinBox()
        self.origin_spin.setRange(100, 20000)
        self.origin_spin.setValue(int(self.settings.get("origin_speed", 4000)))
        lay.addWidget(self.origin_spin, 5, 2)
        hint = QLabel("軟限位以步數表示，回原點之後才有意義。留白 = 該方向不限制。")
        hint.setStyleSheet("color:#666;")
        hint.setWordWrap(True)
        lay.addWidget(hint, 6, 0, 1, 4)
        return g

    def _build_force_settings_group(self):
        g = QWidget()
        lay = QGridLayout(g)
        s = self.settings
        r = 0
        lay.addWidget(QLabel("鮑率："), r, 0)
        self.fbaud_combo = QComboBox()
        for b in (9600, 19200, 38400, 57600, 115200):
            self.fbaud_combo.addItem(str(b), b)
        i = self.fbaud_combo.findData(int(s["force_baud"]))
        self.fbaud_combo.setCurrentIndex(i if i >= 0 else 1)
        lay.addWidget(self.fbaud_combo, r, 1)
        lay.addWidget(QLabel("從站地址："), r, 2)
        self.fslave_spin = QSpinBox()
        self.fslave_spin.setRange(1, 247)
        self.fslave_spin.setValue(int(s["force_slave"]))
        lay.addWidget(self.fslave_spin, r, 3)
        r += 1
        lay.addWidget(QLabel("起始暫存器（0-based）："), r, 0)
        self.faddr_spin = QSpinBox()
        self.faddr_spin.setRange(0, 65535)
        self.faddr_spin.setValue(int(s["force_address"]))
        lay.addWidget(self.faddr_spin, r, 1)
        lay.addWidget(QLabel("除數："), r, 2)
        self.fdiv_spin = QDoubleSpinBox()
        self.fdiv_spin.setRange(0.001, 1e6)
        self.fdiv_spin.setDecimals(3)
        self.fdiv_spin.setValue(float(s["force_divisor"]))
        lay.addWidget(self.fdiv_spin, r, 3)
        r += 1
        lay.addWidget(QLabel("讀取間隔（ms）："), r, 0)
        self.fpoll_spin = QSpinBox()
        self.fpoll_spin.setRange(0, 1000)
        self.fpoll_spin.setValue(int(s["force_poll_ms"]))
        lay.addWidget(self.fpoll_spin, r, 1)
        lay.addWidget(QLabel("單位（顯示用）："), r, 2)
        self.funit_edit = QLineEdit(s["force_unit"])
        self.funit_edit.setMaximumWidth(80)
        lay.addWidget(self.funit_edit, r, 3)
        r += 1
        lay.addWidget(QLabel("反轉正負號："), r, 0)
        row = QHBoxLayout()
        self.finv_chks = {}
        for a in AXES:
            c = QCheckBox(a)
            c.setChecked(bool(s["force_invert"].get(a, False)))
            row.addWidget(c)
            self.finv_chks[a] = c
        row.addStretch(1)
        lay.addLayout(row, r, 1, 1, 3)
        r += 1
        line = QFrame()
        line.setFrameShape(QFrame.HLine)
        lay.addWidget(line, r, 0, 1, 4)
        r += 1
        self.flimit_chk = QCheckBox("啟用力上限保護")
        self.flimit_chk.setChecked(bool(s["force_limit_enabled"]))
        lay.addWidget(self.flimit_chk, r, 0, 1, 2)
        r += 1
        lay.addWidget(QLabel("力上限（任一軸 |F|）："), r, 0)
        self.flimit_spin = QDoubleSpinBox()
        self.flimit_spin.setRange(0.01, 1000)
        self.flimit_spin.setDecimals(2)
        self.flimit_spin.setValue(float(s["force_limit"]))
        lay.addWidget(self.flimit_spin, r, 1)
        lay.addWidget(QLabel("觸發後 Z 退回（步）："), r, 2)
        self.fretreat_spin = QSpinBox()
        self.fretreat_spin.setRange(0, 100000)
        self.fretreat_spin.setValue(int(s["force_retreat_steps"]))
        lay.addWidget(self.fretreat_spin, r, 3)
        r += 1
        hint = QLabel("鮑率、從站地址、暫存器、除數在下次連線時生效。"
                      "力上限以「歸零後、反轉後」的數值判斷。退回 0 步 = 只停止不退回。")
        hint.setStyleSheet("color:#666;")
        hint.setWordWrap(True)
        lay.addWidget(hint, r, 0, 1, 4)
        return g

    def _build_force_group(self):
        g = QGroupBox("三維力傳感器（3DFS）")
        lay = QVBoxLayout(g)
        big = QFont()
        big.setPointSize(18)
        big.setBold(True)
        nums = QGridLayout()
        self.f_lbls = {}
        colors = {"X": "#d32f2f", "Y": "#2e7d32", "Z": "#1565c0"}
        for c, a in enumerate(AXES):
            t = QLabel(f"F{a.lower()}")
            t.setAlignment(Qt.AlignCenter)
            t.setStyleSheet(f"color:{colors[a]};font-weight:bold;")
            nums.addWidget(t, 0, c)
            v = QLabel("—")
            v.setFont(big)
            v.setAlignment(Qt.AlignCenter)
            v.setFrameShape(QFrame.StyledPanel)
            v.setMinimumHeight(44)
            nums.addWidget(v, 1, c)
            self.f_lbls[a] = v
        lay.addLayout(nums)

        row = QHBoxLayout()
        self.fzero_btn = QPushButton("歸零")
        self.fzero_btn.setToolTip(f"以最近 {ZERO_AVG_S:g} 秒的平均值作為零點")
        self.funzero_btn = QPushButton("清除歸零")
        self.frec_btn = QPushButton("● 開始記錄")
        self.frec_btn.setStyleSheet("color:#c62828;font-weight:bold;")
        self.fpause_btn = QPushButton("暫停圖表")
        self.fpause_btn.setCheckable(True)
        row.addWidget(self.fzero_btn)
        row.addWidget(self.funzero_btn)
        row.addWidget(self.frec_btn)
        row.addWidget(self.fpause_btn)
        row.addWidget(QLabel("時間範圍："))
        self.fwin_combo = QComboBox()
        for w in (10, 30, 60, 120):
            self.fwin_combo.addItem(f"{w} 秒", w)
        i = self.fwin_combo.findData(int(self.settings.get("plot_window_s", 30)))
        self.fwin_combo.setCurrentIndex(i if i >= 0 else 1)
        row.addWidget(self.fwin_combo)
        row.addStretch(1)
        self.finfo_lbl = QLabel("")
        self.finfo_lbl.setStyleSheet("color:#666;")
        row.addWidget(self.finfo_lbl)
        lay.addLayout(row)
        self.frec_lbl = QLabel("")
        self.frec_lbl.setStyleSheet("color:#c62828;")
        lay.addWidget(self.frec_lbl)

        pg.setConfigOptions(antialias=False)
        self.plot = pg.PlotWidget()
        self.plot.setBackground("w")
        self.plot.showGrid(x=True, y=True, alpha=0.3)
        self.plot.setLabel("bottom", "時間 (s)")
        self.plot.addLegend(offset=(10, 5))
        self.curves = [self.plot.plot([], [], pen=pg.mkPen(colors[a], width=1.6), name=f"F{a.lower()}")
                       for a in AXES]
        self.lim_lines = []
        for _ in range(2):
            ln = pg.InfiniteLine(angle=0, pen=pg.mkPen("#c62828", width=1, style=Qt.DashLine))
            self.plot.addItem(ln, ignoreBounds=True)   # 上限線不影響自動縮放
            self.lim_lines.append(ln)
        self.plot.setMinimumHeight(220)
        lay.addWidget(self.plot, 1)
        return g

    def _build_position_group(self):
        g = QGroupBox("目前位置")
        lay = QGridLayout(g)
        big = QFont()
        big.setPointSize(20)
        big.setBold(True)
        self.pos_lbls, self.mm_lbls = {}, {}
        for c, a in enumerate(AXES):
            t = QLabel(a)
            t.setAlignment(Qt.AlignCenter)
            lay.addWidget(t, 0, c)
            v = QLabel("—")
            v.setFont(big)
            v.setAlignment(Qt.AlignCenter)
            v.setFrameShape(QFrame.StyledPanel)
            v.setMinimumHeight(48)
            lay.addWidget(v, 1, c)
            m = QLabel("— mm")
            m.setAlignment(Qt.AlignCenter)
            lay.addWidget(m, 2, c)
            self.pos_lbls[a], self.mm_lbls[a] = v, m
        self.telem_lbl = QLabel("狀態行：—")
        self.telem_lbl.setStyleSheet("color:#666;")
        lay.addWidget(self.telem_lbl, 3, 0, 1, 3)
        return g

    def _build_cli_group(self):
        g = QGroupBox("CLI（任何韌體指令都可以直接打，↑ / ↓ 叫出歷史）")
        lay = QVBoxLayout(g)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(3000)
        mono = QFont("Consolas")
        mono.setStyleHint(QFont.Monospace)
        self.log.setFont(mono)
        lay.addWidget(self.log, 1)
        row = QHBoxLayout()
        self.cli_edit = HistoryLineEdit()
        self.cli_edit.setFont(mono)
        self.cli_edit.setPlaceholderText("例如：STATUS、STEPPER QUIET ALL LOW、SERVO PING 0")
        row.addWidget(self.cli_edit, 1)
        self.cli_send_btn = QPushButton("送出")
        row.addWidget(self.cli_send_btn)
        lay.addLayout(row)
        row = QHBoxLayout()
        self.show_telem_chk = QCheckBox("在紀錄中顯示狀態行（每秒 1 行）")
        self.show_telem_chk.setChecked(bool(self.settings.get("show_telemetry", False)))
        row.addWidget(self.show_telem_chk)
        row.addStretch(1)
        clr = QPushButton("清除紀錄")
        clr.clicked.connect(self.log.clear)
        row.addWidget(clr)
        lay.addLayout(row)
        return g

    def _connect_signals(self):
        self.refresh_btn.clicked.connect(self.refresh_ports)
        self.connect_btn.clicked.connect(self.toggle_connection)
        self.stop_btn.clicked.connect(self.stop_all)
        self.origin_btn.clicked.connect(self.origin_all)
        self.zero_btn.clicked.connect(self.set_zero)
        self.goto0_btn.clicked.connect(self.goto_zero)
        self.enable_btn.clicked.connect(lambda: self.send_many([f"STEPPER ENABLE {a}" for a in AXES]))
        self.disable_btn.clicked.connect(self.disable_motors)
        self.fill_btn.clicked.connect(self.fill_targets)
        self.moveto_btn.clicked.connect(self.move_to_targets)
        self.cli_send_btn.clicked.connect(self.send_cli)
        self.cli_edit.returnPressed.connect(self.send_cli)

        self.stage.telemetry.connect(self.on_telemetry)
        self.stage.response.connect(self.on_response)
        self.stage.connection_changed.connect(self.on_connection_changed)
        self.stage.error.connect(self.on_error)

        for w in list(self.spm_spins.values()) + [self.zspeed_spin, self.origin_spin]:
            w.valueChanged.connect(self.collect_settings)
        for e_lo, e_hi in self.lim_edits.values():
            e_lo.editingFinished.connect(self.collect_settings)
            e_hi.editingFinished.connect(self.collect_settings)
        self.limit_chk.toggled.connect(self.collect_settings)
        self.jog_combo.currentIndexChanged.connect(self.collect_settings)
        self.show_telem_chk.toggled.connect(self.collect_settings)

        # 力傳感器
        self.fconnect_btn.clicked.connect(self.toggle_force_connection)
        self.force.sample.connect(self.on_force_sample)
        self.force.connection_changed.connect(self.on_force_connection_changed)
        self.force.error.connect(self.on_error)
        self.force.status.connect(lambda m: self.log_line(m, "ok"))
        self.fzero_btn.clicked.connect(self.zero_force)
        self.funzero_btn.clicked.connect(self.clear_force_zero)
        self.frec_btn.clicked.connect(self.toggle_recording)
        self.fpause_btn.toggled.connect(self._toggle_pause)
        for w in (self.fslave_spin, self.faddr_spin, self.fpoll_spin, self.fretreat_spin):
            w.valueChanged.connect(self.collect_settings)
        for w in (self.fdiv_spin, self.flimit_spin):
            w.valueChanged.connect(self.collect_settings)
        self.fbaud_combo.currentIndexChanged.connect(self.collect_settings)
        self.fwin_combo.currentIndexChanged.connect(self.collect_settings)
        self.funit_edit.editingFinished.connect(self.collect_settings)
        self.flimit_chk.toggled.connect(self.collect_settings)
        for c in self.finv_chks.values():
            c.toggled.connect(self.collect_settings)

    # ---------------- 紀錄 ----------------
    def log_line(self, text, kind="info"):
        color = {"sent": "#1565c0", "ok": "#2e7d32", "err": "#c62828",
                 "warn": "#ef6c00", "info": "#555555", "telem": "#888888"}[kind]
        stamp = time.strftime("%H:%M:%S")
        safe = text.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
        self.log.appendHtml(f'<span style="color:#999">{stamp}</span> '
                            f'<span style="color:{color}">{safe}</span>')

    def warn(self, text):
        self.log_line(text, "warn")
        self.statusBar().showMessage(text, 6000)

    # ---------------- 連線 ----------------
    def refresh_ports(self):
        ports = list(serial.tools.list_ports.comports())
        for combo, key in ((self.port_combo, "stage_port"), (self.fport_combo, "force_port")):
            if not combo.isEnabled():          # 已連線的不動
                continue
            current = combo.currentData() or self.settings.get(key, "")
            combo.clear()
            for p in ports:
                combo.addItem(f"{p.device} — {p.description}", p.device)
            i = combo.findData(current)
            if i >= 0:
                combo.setCurrentIndex(i)
            if combo.count() == 0:
                combo.addItem("（找不到序列埠）", None)

    def toggle_connection(self):
        if self.stage.connected:
            self.stage.write_line("STEPPER STOP X")
            self.stage.write_line("STEPPER STOP Y")
            self.stage.write_line("STEPPER STOP Z")
            self.stage.close()
            return
        port = self.port_combo.currentData()
        if not port:
            self.warn("請先選擇 COM 埠")
            return
        if self.stage.open(port):
            self.settings["stage_port"] = port
            save_settings(self.settings)
            self.log_line(f"已連線 {port}", "ok")

    def on_connection_changed(self, ok):
        if not ok and self.stage.ser is not None and not self.stage._stop.is_set():
            # 意外斷線：清掉序列埠物件
            self.stage.close()
            return
        self.connect_btn.setText("中斷連線" if ok else "連線")
        self.port_combo.setEnabled(not ok)
        if not ok:
            self.pos = {a: None for a in AXES}
            self.vel_active.clear()
            self.homed = False
            self.homing_since = None
            self.homing_axes = set()
            self.homing_all = False
            self.log_line("已中斷連線", "info")

    def on_error(self, msg):
        self.log_line(msg, "err")
        self.statusBar().showMessage(msg, 8000)

    # ---------------- 收到資料 ----------------
    def on_telemetry(self, obj):
        now = obj["t_pc"]
        self.last_telem = now
        self.telem_times.append(now)
        if len(self.telem_times) > 200:
            del self.telem_times[:100]
        for a in AXES:
            self.pos[a] = int(obj[POS_KEYS[a]])

        # 回原點完成判斷：送出後至少 0.5 秒，且回原點的軸都停在 0 超過 0.8 秒
        if self.homing_since is not None and now - self.homing_since > 0.5:
            if all(self.pos[a] == 0 for a in self.homing_axes):
                if self._zero_since is None:
                    self._zero_since = now
                elif now - self._zero_since > 0.8:
                    axes = "、".join(sorted(self.homing_axes))
                    if self.homing_all:
                        self.homed = True
                    self.homing_since = None
                    self.homing_axes = set()
                    self._zero_since = None
                    self.log_line(f"回原點完成（{axes}）", "ok")
            else:
                self._zero_since = None

        # 軟限位：VEL 移動中超出範圍就停
        if self.vel_active and self.homing_since is None and self.limit_chk.isChecked():
            for a, v in list(self.vel_active.items()):
                lo, hi = self.get_limits(a)
                # 預估下一次狀態行（約 10 ms）加上指令延遲的移動量，提早停下
                p = self.pos[a] + v * LIMIT_LOOKAHEAD_S
                if (v < 0 and lo is not None and p <= lo) or \
                   (v > 0 and hi is not None and p >= hi):
                    self.stage.write_line(f"STEPPER STOP {a}")
                    self.vel_active.pop(a, None)
                    self.warn(f"{a} 軸到達軟限位（{self.pos[a]} 步），已停止")

        if self.show_telem_chk.isChecked() and now - self.last_telem_log >= 1.0:
            self.last_telem_log = now
            self.log_line(f"T px={obj['px']} py={obj['py']} pz={obj['pz']}", "telem")

    def on_response(self, line):
        if line.startswith("OK"):
            kind = "ok"
        elif line.startswith("ERR"):
            kind = "err"
        else:
            kind = "info"
        self.log_line(line, kind)

    # ---------------- 送指令（唯一出口，負責軟限位檢查） ----------------
    def send(self, cmd, quiet=False, check=True):
        cmd = " ".join(cmd.strip().split())
        if not cmd:
            return False
        upper = cmd.upper()
        reason = self.check_command(upper) if check else None
        if reason:
            self.warn(f"已拒絕「{cmd}」：{reason}")
            return False
        if not self.stage.write_line(upper):
            return False
        if not quiet:
            self.log_line(f"> {upper}", "sent")
        self.track_command(upper)
        return True

    def send_many(self, cmds):
        for c in cmds:
            self.send(c)

    def get_limits(self, axis):
        lo, hi = self.settings["limits"].get(axis, [None, None])
        return lo, hi

    def check_command(self, cmd):
        """回傳拒絕原因；可以送則回傳 None。"""
        t = cmd.split()
        if len(t) < 2 or t[0] != "STEPPER":
            return None
        targets = {}
        if t[1] == "MOVE_TO" and len(t) >= 4:
            targets[t[2]] = t[3]
        elif t[1] == "MOVE_TO_MULTI":
            for i in range(2, len(t) - 1, 2):
                targets[t[i]] = t[i + 1]
        if not targets or not self.limit_chk.isChecked():
            return None
        for a, v in targets.items():
            if a not in AXES:
                continue
            try:
                v = int(float(v))
            except ValueError:
                return f"{a} 的目標值不是數字"
            lo, hi = self.get_limits(a)
            if lo is not None and v < lo:
                return f"{a} 目標 {v} 小於軟限位最小值 {lo}"
            if hi is not None and v > hi:
                return f"{a} 目標 {v} 大於軟限位最大值 {hi}"
        return None

    def track_command(self, cmd):
        """記錄哪些軸正在用 VEL 移動（給軟限位監看用），以及 Z 最近的移動方向。"""
        t = cmd.split()
        if not t:
            return
        self._track_z_dir(t)
        if t[0] == "STEPPER" and len(t) >= 3:
            if t[1] == "VEL" and len(t) >= 4:
                self._track_vel(t[2], t[3])
            elif t[1] == "VEL_MULTI":
                for i in range(2, len(t) - 1, 2):
                    self._track_vel(t[i], t[i + 1])
            elif t[1] in ("STOP", "DISABLE"):
                self.vel_active.pop(t[2], None)
            elif t[1] in ("MOVE_TO", "MOVE_TO_MULTI"):
                for a in AXES:
                    if a in t[2:]:
                        self.vel_active.pop(a, None)
            elif t[1] == "ORIGIN" and t[2] in AXES:
                self.vel_active.pop(t[2], None)
                self._start_homing({t[2]}, False)
            elif t[1] == "HOME" and t[2] in AXES:
                self.homed = False
        if t[0] == "STEPPER" and len(t) >= 2 and t[1] == "ORIGIN_ALL":
            self.vel_active.clear()
            self._start_homing(set(AXES), True)
        if t[0] == "STEPPER" and len(t) >= 2 and t[1] == "HOME_ALL":
            self.homed = False

    def _start_homing(self, axes, is_all):
        if self.homing_since is None:
            self.homing_axes = set()
            self.homing_all = False
        self.homing_since = time.time()
        self.homing_axes |= set(axes)
        self.homing_all = self.homing_all or is_all
        self._zero_since = None
        if is_all or "Z" in axes:
            self.homed = False

    def _track_z_dir(self, t):
        """記住 Z 最近一次被命令移動的方向，力上限觸發時往反方向退。"""
        pz = self.pos.get("Z")
        new = None
        if t[0] == "STEPPER" and len(t) >= 4 and t[1] == "VEL" and t[2] == "Z":
            new = _sign(t[3])
        elif t[0] == "STEPPER" and len(t) >= 4 and t[1] == "VEL_MULTI":
            for i in range(2, len(t) - 1, 2):
                if t[i] == "Z":
                    new = _sign(t[i + 1])
        elif t[0] == "STEPPER" and len(t) >= 4 and t[1] in ("MOVE_TO", "MOVE_TO_MULTI") and pz is not None:
            for i in range(2, len(t) - 1, 2 if t[1] == "MOVE_TO_MULTI" else len(t)):
                if t[i] == "Z":
                    new = _sign(_num(t[i + 1]) - pz)
        elif t[0] == "GOTOHOME" and pz is not None:
            new = _sign(-pz)
        elif t[0] == "STEPPER" and len(t) >= 2 and t[1] in ("ORIGIN_ALL",) or \
                (t[0] == "STEPPER" and len(t) >= 3 and t[1] == "ORIGIN" and t[2] == "Z"):
            new = +1
        if new:
            self.last_z_dir = new

    def _track_vel(self, axis, v):
        try:
            v = int(float(v))
        except ValueError:
            return
        if axis in AXES:
            if v == 0:
                self.vel_active.pop(axis, None)
            else:
                self.vel_active[axis] = v

    # ---------------- 動作 ----------------
    def stop_all(self):
        self.vel_active.clear()
        if not self.stage.connected:
            return
        for a in AXES:
            self.stage.write_line(f"STEPPER STOP {a}")
        self.homing_since = None
        self.homing_axes = set()
        self.homing_all = False
        self.log_line("> STOP ALL", "err")
        self.statusBar().showMessage("已送出 STOP ALL", 4000)

    def confirm(self, title, text):
        return QMessageBox.question(self, title, text,
                                    QMessageBox.Yes | QMessageBox.No,
                                    QMessageBox.No) == QMessageBox.Yes

    def origin_all(self):
        if self.confirm("回原點", "三軸會同時移動去找限位開關（X、Y 往負方向，Z 往上）。\n"
                                  "請確認壓頭上方與路徑上沒有障礙物。\n\n要開始嗎？"):
            self.send(f"STEPPER ORIGIN_ALL {self.origin_spin.value()}")

    def set_zero(self):
        if self.confirm("設目前位置為零點",
                        "不會移動，只會把目前位置設成 0。\n"
                        "之後的座標與軟限位都以這個位置為基準。\n\n確定嗎？"):
            self.send("STEPPER HOME_ALL")

    def goto_zero(self):
        if self.confirm("回到 0", "三軸會同時移回位置 0（Z 也會同時移動）。\n"
                                   "請確認路徑上不會撞到指甲或感測器。\n\n要移動嗎？"):
            self.send("GOTOHOME ALL")

    def disable_motors(self):
        if self.confirm("停用馬達", "停用後馬達沒有保持力，Z 軸可能因重力下滑。\n\n確定要停用嗎？"):
            self.send_many([f"STEPPER DISABLE {a}" for a in AXES])

    def jog(self, axis, sign):
        p = self.pos.get(axis)
        if p is None:
            self.warn("還沒收到位置資料，無法點動")
            return
        step = self.jog_combo.currentData()
        self.send(f"STEPPER MOVE_TO {axis} {p + sign * step}")

    def z_hold(self, sign):
        if self.pos.get("Z") is None:
            self.warn("還沒收到位置資料")
            return
        if self.limit_chk.isChecked():
            lo, hi = self.get_limits("Z")
            p = self.pos["Z"]
            if (sign < 0 and lo is not None and p <= lo) or (sign > 0 and hi is not None and p >= hi):
                self.warn("Z 已在軟限位，不能再往這個方向移動")
                return
        self.send(f"STEPPER VEL Z {sign * self.zspeed_spin.value()}")

    def z_release(self):
        if self.stage.connected:
            self.send("STEPPER STOP Z")

    def fill_targets(self):
        for a in AXES:
            if self.pos[a] is not None:
                self.target_spins[a].setValue(self.pos[a])

    def move_to_targets(self):
        parts = " ".join(f"{a} {self.target_spins[a].value()}" for a in AXES)
        self.send(f"STEPPER MOVE_TO_MULTI {parts}")

    def send_cli(self):
        text = self.cli_edit.text().strip()
        if not text:
            return
        self.cli_edit.push(text)
        self.cli_edit.clear()
        self.send(text)

    # ---------------- 力傳感器 ----------------
    def toggle_force_connection(self):
        if self.force.connected:
            self.force.close()
            return
        port = self.fport_combo.currentData()
        if not port:
            self.warn("請先選擇力傳感器的 COM 埠")
            return
        if port == self.port_combo.currentData() and self.stage.connected:
            self.warn("這個 COM 埠已經給標定台使用了")
            return
        self.collect_settings()
        s = self.settings
        if self.force.open(port, s["force_baud"], s["force_slave"], s["force_address"],
                           s["force_divisor"], s["force_poll_ms"]):
            s["force_port"] = port
            save_settings(s)
            self.log_line(f"力傳感器已連線 {port}（{s['force_baud']} baud，從站 {s['force_slave']}）", "ok")

    def on_force_connection_changed(self, ok):
        self.fconnect_btn.setText("中斷連線" if ok else "連線")
        self.fport_combo.setEnabled(not ok)
        if not ok:
            self.f_val = None
            self.log_line("力傳感器已中斷連線", "info")

    def on_force_sample(self, t, x, y, z):
        self.last_force = t
        self.force_times.append(t)
        while self.force_times and t - self.force_times[0] > 1.0:
            self.force_times.popleft()
        raw = (x, y, z)
        self.f_raw = raw
        inv = self.settings["force_invert"]
        val = tuple((raw[i] - self.f_offset[i]) * (-1 if inv.get(a) else 1)
                    for i, a in enumerate(AXES))
        self.f_val = val
        self.fbuf_t.append(t - self.t0)
        for i in range(3):
            self.fbuf[i].append(val[i])
            self.fbuf_raw[i].append(raw[i])
        if self.rec_writer is not None:
            self.rec_rows += 1
            self.rec_writer.writerow(
                [round(t - self.rec_start, 4), datetime.fromtimestamp(t).isoformat(timespec="milliseconds"),
                 *(round(v, 4) for v in val), *(round(v, 4) for v in raw),
                 *("" if self.pos[a] is None else self.pos[a] for a in AXES)])
        self.check_force_limit(val)

    def check_force_limit(self, val):
        if not self.flimit_chk.isChecked():
            self.force_tripped = False
            return
        lim = self.flimit_spin.value()
        peak = max(abs(v) for v in val)
        if peak > lim and not self.force_tripped:
            self.force_tripped = True
            axis = AXES[max(range(3), key=lambda i: abs(val[i]))]
            self.stop_all()
            msg = f"力上限觸發：F{axis.lower()} = {val[AXES.index(axis)]:.3f}（上限 {lim:g}），已 STOP ALL"
            steps = self.fretreat_spin.value()
            pz = self.pos.get("Z")
            if steps and self.stage.connected and pz is not None and self.last_z_dir:
                target = pz - self.last_z_dir * steps
                # 退回是往遠離受力的方向，不受軟限位限制
                self.send(f"STEPPER MOVE_TO Z {target}", check=False)
                msg += f"，Z 退回 {steps} 步（往{'上' if self.last_z_dir < 0 else '下'}）"
            self.log_line(msg, "err")
            self.statusBar().showMessage(msg, 10000)
        elif self.force_tripped and peak < 0.8 * lim:
            self.force_tripped = False

    def zero_force(self):
        if not self.fbuf_t:
            self.warn("還沒有力傳感器資料，無法歸零")
            return
        now = self.fbuf_t[-1]
        idx = [i for i, t in enumerate(self.fbuf_t) if t >= now - ZERO_AVG_S]
        self.f_offset = [float(np.mean([self.fbuf_raw[k][i] for i in idx])) for k in range(3)]
        unit = self.settings["force_unit"]
        self.log_line("力傳感器已歸零（" + "，".join(
            f"F{a.lower()} 零點 {self.f_offset[i]:.4f} {unit}" for i, a in enumerate(AXES))
            + f"，取 {len(idx)} 筆平均）", "ok")

    def clear_force_zero(self):
        self.f_offset = [0.0, 0.0, 0.0]
        self.log_line("已清除力傳感器零點", "info")

    def _toggle_pause(self, on):
        self.plot_paused = on
        self.fpause_btn.setText("繼續圖表" if on else "暫停圖表")

    # ---------------- 記錄 ----------------
    def toggle_recording(self):
        if self.rec_writer is not None:
            self.stop_recording()
            return
        if not self.force.connected:
            self.warn("力傳感器尚未連線")
            return
        if self.session_dir is None:
            self.session_dir = os.path.join(DATA_DIR, datetime.now().strftime("%Y%m%d_%H%M%S"))
            os.makedirs(self.session_dir, exist_ok=True)
        self.rec_count += 1
        path = os.path.join(self.session_dir, f"force_rec_{self.rec_count:02d}.csv")
        self.rec_file = open(path, "w", newline="", encoding="utf-8-sig")
        self.rec_writer = csv.writer(self.rec_file)
        unit = self.settings["force_unit"]
        self.rec_writer.writerow(
            ["time_s", "timestamp", f"Fx({unit})", f"Fy({unit})", f"Fz({unit})",
             "Fx_raw", "Fy_raw", "Fz_raw", "px", "py", "pz"])
        self.rec_writer_path = path
        self.rec_rows = 0
        self.rec_start = time.time()
        self.frec_btn.setText("■ 停止記錄")
        self.log_line(f"開始記錄 → {path}", "ok")

    def stop_recording(self):
        if self.rec_writer is None:
            return
        self.rec_file.close()
        self.rec_file = self.rec_writer = None
        self.frec_btn.setText("● 開始記錄")
        self.frec_lbl.setText("")
        self.log_line(f"已存檔：{self.rec_rows} 筆，{time.time() - self.rec_start:.1f} 秒 → "
                      f"{self.rec_writer_path}", "ok")

    # ---------------- 設定 ----------------
    def collect_settings(self):
        s = self.settings
        for a in AXES:
            s["steps_per_mm"][a] = self.spm_spins[a].value()
            e_lo, e_hi = self.lim_edits[a]
            vals = []
            for e in (e_lo, e_hi):
                try:
                    vals.append(parse_limit(e.text()))
                    e.setStyleSheet("")
                except ValueError:
                    vals.append(None)
                    e.setStyleSheet("background:#ffcdd2;")
            if vals[0] is not None and vals[1] is not None and vals[0] > vals[1]:
                vals = [vals[1], vals[0]]
                e_lo.setText(limit_text(vals[0]))
                e_hi.setText(limit_text(vals[1]))
            s["limits"][a] = vals
        s["soft_limit_enabled"] = self.limit_chk.isChecked()
        s["z_slow_speed"] = self.zspeed_spin.value()
        s["origin_speed"] = self.origin_spin.value()
        s["jog_step"] = self.jog_combo.currentData()
        s["show_telemetry"] = self.show_telem_chk.isChecked()
        if hasattr(self, "fbaud_combo"):
            s["force_baud"] = self.fbaud_combo.currentData()
            s["force_slave"] = self.fslave_spin.value()
            s["force_address"] = self.faddr_spin.value()
            s["force_divisor"] = self.fdiv_spin.value()
            s["force_poll_ms"] = self.fpoll_spin.value()
            s["force_unit"] = self.funit_edit.text().strip() or "N"
            s["force_invert"] = {a: c.isChecked() for a, c in self.finv_chks.items()}
            s["force_limit_enabled"] = self.flimit_chk.isChecked()
            s["force_limit"] = self.flimit_spin.value()
            s["force_retreat_steps"] = self.fretreat_spin.value()
            s["plot_window_s"] = self.fwin_combo.currentData()
            self.force.poll_s = s["force_poll_ms"] / 1000.0
        save_settings(s)

    # ---------------- 畫面更新 ----------------
    def mm_text(self, axis, steps):
        spm = self.settings["steps_per_mm"].get(axis, 0.0)
        if not spm or steps is None:
            return None
        return steps / spm

    def update_ui(self):
        connected = self.stage.connected
        now = time.time()
        if not connected:
            self.stage_light.set_state("off")
            self.stage_state_lbl.setText("未連線")
        elif now - self.last_telem > TELEMETRY_TIMEOUT_S:
            self.stage_light.set_state("stale")
            self.stage_state_lbl.setText("已連線，但沒有收到狀態行")
        else:
            self.stage_light.set_state("ok")
            self.stage_state_lbl.setText("正常")

        if self.homing_since is not None:
            self.homed_lbl.setText("回原點中…")
            self.homed_lbl.setStyleSheet("color:#ef6c00;font-weight:bold;")
        elif self.homed:
            self.homed_lbl.setText("已回原點")
            self.homed_lbl.setStyleSheet("color:#2e7d32;font-weight:bold;")
        else:
            self.homed_lbl.setText("尚未回原點（座標以開機位置為 0）")
            self.homed_lbl.setStyleSheet("color:#c62828;font-weight:bold;")

        for a in AXES:
            p = self.pos[a]
            self.pos_lbls[a].setText("—" if p is None else f"{p:,}")
            mm = self.mm_text(a, p)
            self.mm_lbls[a].setText("— mm（未設定每 mm 步數）" if mm is None and p is not None
                                    else ("— mm" if mm is None else f"{mm:.3f} mm"))
            lo, hi = self.get_limits(a)
            out = (p is not None and self.limit_chk.isChecked() and
                   ((lo is not None and p < lo) or (hi is not None and p > hi)))
            self.pos_lbls[a].setStyleSheet("color:#c62828;" if out else "")

        recent = [t for t in self.telem_times if now - t <= 1.0]
        moving = ", ".join(f"{a}{'+' if s > 0 else '−'}" for a, s in self.vel_active.items())
        self.telem_lbl.setText(
            f"狀態行：{len(recent)} 行/秒"
            + (f"　｜　VEL 移動中：{moving}" if moving else ""))

        step = self.jog_combo.currentData()
        spm = self.settings["steps_per_mm"]
        parts = [f"{a} {step / spm[a]:.3f} mm" for a in AXES if spm.get(a)]
        self.jog_mm_lbl.setText("＝ " + "、".join(parts) if parts else "")
        zmm = self.mm_text("Z", self.zspeed_spin.value())
        self.zspeed_mm_lbl.setText(f"≈ {zmm:.3f} mm/s" if zmm is not None else "")

        self.update_force_ui(now)

        for w in (self.origin_btn, self.zero_btn, self.goto0_btn, self.enable_btn,
                  self.disable_btn, self.moveto_btn, self.zup_btn, self.zdn_btn,
                  self.cli_send_btn, *self.jog_btns.values()):
            w.setEnabled(connected)

    def update_force_ui(self, now):
        fconn = self.force.connected
        stale = now - self.last_force > FORCE_TIMEOUT_S
        if not fconn:
            self.force_light.set_state("off")
            self.force_state_lbl.setText("未連線")
        elif stale:
            self.force_light.set_state("stale")
            self.force_state_lbl.setText("已連線，但沒有讀到資料")
        else:
            self.force_light.set_state("ok")
            self.force_state_lbl.setText(f"正常（{len(self.force_times)} 筆/秒）")

        # 力資料中斷保護：力傳感器已連線但資料中斷時，Z 正在 VEL 移動就停下
        if fconn and stale and "Z" in self.vel_active and self.flimit_chk.isChecked():
            self.stage.write_line("STEPPER STOP Z")
            self.vel_active.pop("Z", None)
            self.warn("力傳感器資料中斷，已停止 Z 軸移動")

        unit = self.settings["force_unit"]
        lim = self.flimit_spin.value()
        for i, a in enumerate(AXES):
            if self.f_val is None or not fconn:
                self.f_lbls[a].setText("—")
                self.f_lbls[a].setStyleSheet("")
            else:
                v = self.f_val[i]
                self.f_lbls[a].setText(f"{v:+.3f} {unit}")
                warn = self.flimit_chk.isChecked() and abs(v) > 0.8 * lim
                self.f_lbls[a].setStyleSheet("color:#c62828;background:#ffebee;" if warn else "")
        zeroed = any(self.f_offset)
        self.finfo_lbl.setText(("已歸零" if zeroed else "未歸零")
                               + (f"　｜　上限 ±{lim:g} {unit}" if self.flimit_chk.isChecked() else "　｜　力上限保護關閉"))
        if self.rec_writer is not None:
            self.frec_lbl.setText(f"● 記錄中：{self.rec_rows} 筆，{now - self.rec_start:.1f} 秒 → "
                                  f"{os.path.basename(self.rec_writer_path)}")
            self.rec_file.flush()

        for ln in self.lim_lines:
            ln.setVisible(self.flimit_chk.isChecked())
        self.lim_lines[0].setValue(lim)
        self.lim_lines[1].setValue(-lim)
        self.plot.setLabel("left", f"力 ({unit})")
        self.fzero_btn.setEnabled(fconn)
        self.frec_btn.setEnabled(fconn or self.rec_writer is not None)

        if self.plot_paused or not self.fbuf_t:
            return
        win = self.fwin_combo.currentData()
        t = np.fromiter(self.fbuf_t, float)
        start = np.searchsorted(t, t[-1] - win)
        for i, c in enumerate(self.curves):
            c.setData(t[start:], np.fromiter(self.fbuf[i], float)[start:])
        self.plot.setXRange(max(t[-1] - win, t[0]), max(t[-1], t[0] + 1), padding=0)

    def closeEvent(self, e):
        self.collect_settings()
        self.stop_recording()
        if self.force.connected:
            self.force.close()
        if self.stage.connected:
            for a in AXES:
                self.stage.write_line(f"STEPPER STOP {a}")
            self.stage.close()
        super().closeEvent(e)


def main():
    app = QApplication(sys.argv)
    w = MainWindow()
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
