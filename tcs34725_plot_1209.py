"""
TCS34725 序列埠即時監測 + 快照記錄（2026-12-09 版，搭配 tcs34725_1209.ino）

一個視窗、四張折線圖（R / G / B / C），每張圖右上角顯示即時讀數。
按「記錄」按鈕或空白鍵：取最近 2 秒內的所有讀數，計算平均值與標準差，
存到 *_shot.csv 檔（只取目前模式的資料，不會混到切換前的讀數）。
按「錄製」按鈕或 R 鍵：開始錄製，再按一次停止；期間每一筆讀數都存到
獨立的 *_NN_rec.csv 檔（每次錄製一個新檔）。
每次執行程式會在本程式所在資料夾建立一個以啟動時間命名的子資料夾
（例如 20261209_133000/），這次產生的所有 CSV 都存在裡面。
按「環境光扣除」按鈕或 A 鍵：切換一般模式 / 環境光扣除模式。
    扣除模式下 LED 一明一滅，圖上的 R G B C 是「亮 − 滅」的值，
    亮、滅各自的原始值也會存進 CSV（Ron..Con、Roff..Coff 欄位）。

用法：
    python tcs34725_plot_1209.py [序列埠] [鮑率]
    例：python tcs34725_plot_1209.py COM3          （鮑率預設 115200）

Arduino 端輸出格式（每筆一行）：
    M: 0,R: 123,G: 456,B: 789,C: 1500
    M: 1,R: ..,G: ..,B: ..,C: ..,Ron: ..,...,Coff: ..
以 '#' 開頭的行是 Arduino 的訊息。

注意：執行前請先關閉 Arduino IDE 的序列埠監控視窗 / 繪圖器。
需要套件：pip install pyserial matplotlib
"""

import sys
import csv
import os
import time
import math
import re
import statistics
from collections import deque
from datetime import datetime

import serial
import serial.tools.list_ports
import matplotlib
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Button

# ---------------- 設定區 ----------------
WINDOW = 300               # 圖上保留最近幾筆
SNAPSHOT_SECONDS = 2.0     # 按下記錄時，取最近幾秒的資料
SAVE_CONTINUOUS_CSV = True # 是否另外存一份「所有讀數」的連續記錄
PRINT_RAW = False          # True：在終端機印出每一行收到的資料

DEFAULT_BAUD = 115200

# 純數值格式時，各欄位對應的名稱
DEFAULT_LABELS = ["R", "G", "B", "C"]

# 每張圖：(欄位名稱, 標題, 單位)，依序排成 2 列 x 2 欄
PANELS = [
    ("R", "紅 R", "counts"),
    ("G", "綠 G", "counts"),
    ("B", "藍 B", "counts"),
    ("C", "清光 C", "counts"),
]
# 環境光扣除模式才有的欄位（亮 / 滅各自的原始值）
EXTRA_KEYS = ["Ron", "Gon", "Bon", "Con", "Roff", "Goff", "Boff", "Coff"]
COLORS = {"R": "#d62728", "G": "#2ca02c", "B": "#1f77b4", "C": "#555555"}
# ---------------------------------------

# 中文字型（Windows / macOS / Linux 擇一可用即可）
matplotlib.rcParams["font.sans-serif"] = [
    "Microsoft JhengHei", "PingFang TC", "Heiti TC",
    "Noto Sans CJK TC", "Arial Unicode MS", "DejaVu Sans"]
matplotlib.rcParams["axes.unicode_minus"] = False
# 避免空白鍵與 R 鍵被 matplotlib 內建快捷鍵佔用（R 原本是「回到原始視角」）
for _name, _keys in matplotlib.rcParams.items():
    if _name.startswith("keymap."):
        for _k in (" ", "r", "R", "a", "A"):
            if _k in _keys:
                _keys.remove(_k)

NUM_RE = re.compile(r"-?\d+(?:\.\d+)?")
PAIR_RE = re.compile(r"([A-Za-z_]\w*)\s*:\s*(-?\d+(?:\.\d+)?)")
NUMERIC_LINE_RE = re.compile(r"[\d.\-\s,;\t]+")


def parse_line(line):
    """把一行文字解析成 {名稱: 數值}，失敗回傳 None。"""
    line = line.strip()
    if not line or line.startswith("#"):
        return None
    result = {}
    if ":" in line:
        for k, v in PAIR_RE.findall(line):
            result[k] = float(v)
    elif NUMERIC_LINE_RE.fullmatch(line):
        # 只有數字和分隔符號的行才當作資料（避免 "TCS34725 sensor found" 被誤讀）
        for k, v in zip(DEFAULT_LABELS, NUM_RE.findall(line)):
            result[k] = float(v)
    return result or None


def list_ports():
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("找不到任何序列埠，請確認 Arduino 已接上。")
    else:
        print("可用的序列埠：")
        for p in ports:
            print(f"  {p.device}  -  {p.description}")


class LiveMonitor:
    def __init__(self, ser, title=""):
        self.ser = ser
        self.keys = [p[0] for p in PANELS]
        self.all_keys = self.keys + EXTRA_KEYS     # 存檔用的全部欄位
        self.t = deque(maxlen=WINDOW)
        self.data = {k: deque(maxlen=WINDOW) for k in self.all_keys}
        self.modes = deque(maxlen=WINDOW)          # 每一筆的模式（0 一般 / 1 扣除）
        self.ambient = False                       # 目前（Arduino 回報的）模式
        self.last_mode = None
        self.start = time.time()
        self.stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        # 本次執行的子資料夾（放在程式所在的資料夾裡）
        base = os.path.dirname(os.path.abspath(__file__))
        self.out_dir = os.path.join(base, self.stamp)
        os.makedirs(self.out_dir, exist_ok=True)
        print(f"本次資料夾：{self.out_dir}")

        # 連續記錄檔
        self.log_file = None
        self.log_writer = None
        if SAVE_CONTINUOUS_CSV:
            name = f"tcs34725_{self.stamp}.csv"
            self.log_file = open(os.path.join(self.out_dir, name), "w", newline="", encoding="utf-8-sig")
            self.log_writer = csv.writer(self.log_file)
            self.log_writer.writerow(["time_s", "timestamp", "mode"] + self.all_keys)
            print(f"連續記錄：{name}")

        # 快照檔（第一次按記錄時才建立）
        self.snap_name = f"tcs34725_{self.stamp}_shot.csv"
        self.snap_file = None
        self.snap_writer = None
        self.snap_count = 0

        # 錄製（每次錄製一個新檔）
        self.rec_file = None
        self.rec_writer = None
        self.rec_name = ""
        self.rec_count = 0
        self.rec_rows = 0
        self.rec_start = 0.0
        self.rec_spans = []     # 錄製中、每張圖上的紅色區塊

        self._build_figure(title)

    # ---------- 畫面 ----------
    def _build_figure(self, title):
        self.fig, axs = plt.subplots(2, 2, sharex=True, figsize=(12, 7))
        self.fig.subplots_adjust(left=0.07, right=0.98, top=0.92,
                                 bottom=0.19, hspace=0.30, wspace=0.18)
        self.fig.suptitle(title, fontsize=12)
        self.panels = {}
        for ax, (k, name, unit) in zip(axs.flat, PANELS):
            (ln,) = ax.plot([], [], color=COLORS.get(k), linewidth=1.4)
            val = ax.text(0.98, 0.93, "--", transform=ax.transAxes,
                          ha="right", va="top", fontsize=18, fontweight="bold",
                          color=COLORS.get(k), zorder=5,
                          bbox=dict(boxstyle="round,pad=0.25", fc="white",
                                    ec="none", alpha=0.85))
            ax.set_title(f"{name}  [{unit}]", loc="left", fontsize=11)
            ax.grid(True, alpha=0.3)
            self.panels[k] = (ax, ln, val)
        for ax in axs[-1]:
            ax.set_xlabel("時間 (秒)")
        self.axes = list(axs.flat)

        btn_ax = self.fig.add_axes([0.05, 0.025, 0.15, 0.055])
        self.button = Button(btn_ax, "記錄（空白鍵）", color="#e8f0fe",
                             hovercolor="#c6dafc")
        self.button.label.set_fontsize(11)
        self.button.on_clicked(lambda _e: self.snapshot())

        rec_ax = self.fig.add_axes([0.21, 0.025, 0.15, 0.055])
        self.rec_button = Button(rec_ax, "● 開始錄製（R）", color="#fde8e8",
                                 hovercolor="#f9c6c6")
        self.rec_button.label.set_fontsize(11)
        self.rec_button.on_clicked(lambda _e: self.toggle_recording())

        amb_ax = self.fig.add_axes([0.37, 0.025, 0.17, 0.055])
        self.amb_button = Button(amb_ax, "環境光扣除：關（A）", color="#eeeeee",
                                 hovercolor="#dddddd")
        self.amb_button.label.set_fontsize(11)
        self.amb_button.on_clicked(lambda _e: self.toggle_ambient())

        self.status = self.fig.text(
            0.56, 0.068,
            f"記錄：取最近 {SNAPSHOT_SECONDS:g} 秒的平均值與標準差",
            va="center", fontsize=9)
        self.rec_status = self.fig.text(
            0.56, 0.035, "錄製：按一下開始，再按一下停止",
            va="center", fontsize=9)
        self.fig.canvas.mpl_connect("key_press_event", self._on_key)
        self.fig.canvas.mpl_connect("close_event", lambda _e: self.close())

    def _on_key(self, event):
        if event.key in (" ", "space"):
            self.snapshot()
        elif event.key in ("r", "R"):
            self.toggle_recording()
        elif event.key in ("a", "A"):
            self.toggle_ambient()

    # ---------- 環境光扣除模式 ----------
    def toggle_ambient(self):
        """送指令給 Arduino；按鈕狀態以 Arduino 實際回報的 M 欄位為準。"""
        want = not self.ambient
        try:
            self.ser.write(b"A" if want else b"N")
        except serial.SerialException as e:
            self._set_status(f"無法送出模式指令：{e}", "red")
            return
        self._set_status("已送出切換指令，等待 Arduino 回應…", "black")

    def _apply_mode(self, mode, t):
        """收到的資料模式改變時，更新按鈕並在圖上畫一條分隔線。"""
        self.ambient = (mode == 1)
        if self.ambient:
            self.amb_button.label.set_text("環境光扣除：開（A）")
            self.amb_button.color = self.amb_button.hovercolor = "#b7e1cd"
            self.amb_button.ax.set_facecolor("#b7e1cd")
        else:
            self.amb_button.label.set_text("環境光扣除：關（A）")
            self.amb_button.color, self.amb_button.hovercolor = "#eeeeee", "#dddddd"
            self.amb_button.ax.set_facecolor("#eeeeee")
        if self.last_mode is not None:
            for ax, _ln, _val in self.panels.values():
                ax.axvline(t, color="purple", linewidth=1.0, alpha=0.7)
            top = self.panels[self.keys[0]][0]
            top.text(t, 1.0, "扣除開" if self.ambient else "扣除關",
                     transform=top.get_xaxis_transform(), ha="left", va="bottom",
                     fontsize=9, color="purple", clip_on=True)
            self._set_status(
                "已切換為環境光扣除模式（圖上為 亮 − 滅）" if self.ambient
                else "已切換為一般模式（LED 常亮）", "purple")
            print("[模式] " + ("環境光扣除" if self.ambient else "一般"))
        self.last_mode = mode

    # ---------- 讀取 ----------
    def read_serial(self):
        got_new = False
        while self.ser.in_waiting:
            raw = self.ser.readline().decode("utf-8", errors="ignore")
            if raw.strip().startswith("#"):
                print(f"[Arduino] {raw.strip()[1:].strip()}")
                continue
            values = parse_line(raw)
            if values is None:
                if raw.strip():
                    print(f"[略過] {raw.strip()}")
                continue
            if PRINT_RAW:
                print(raw.strip())
            t = time.time() - self.start
            mode = int(values.get("M", 0))
            if mode != self.last_mode:
                self._apply_mode(mode, t)
            self.t.append(t)
            self.modes.append(mode)
            row = []
            for k in self.all_keys:
                v = values.get(k, math.nan)
                self.data[k].append(v)
                row.append("" if math.isnan(v) else int(v) if v == int(v) else v)
            stamp = datetime.now().isoformat(timespec="milliseconds")
            if self.log_writer:
                self.log_writer.writerow([round(t, 3), stamp, mode] + row)
            if self.rec_writer:
                self.rec_rows += 1
                self.rec_writer.writerow(
                    [self.rec_rows, round(t - self.rec_start, 3), round(t, 3), stamp, mode]
                    + row)
            got_new = True
        return got_new

    def update(self, _frame=None):
        if not self.read_serial():
            return
        for k, (ax, ln, val) in self.panels.items():
            ln.set_data(self.t, self.data[k])
            latest = self.data[k][-1]
            val.set_text("--" if math.isnan(latest) else f"{latest:.0f}")
        if len(self.t) >= 2:
            self.axes[0].set_xlim(self.t[0], max(self.t[-1], self.t[0] + 1))
        for ax in self.axes:
            ax.relim()
            ax.autoscale_view(scalex=False)
        if self.log_file:
            self.log_file.flush()
        if self.rec_writer:
            self._draw_rec_span(self.t[-1])
            self.rec_file.flush()
            self.rec_status.set_text(
                f"● 錄製中 #{self.rec_count}：{self.t[-1] - self.rec_start:.1f} 秒，"
                f"{self.rec_rows} 筆 → {self.rec_count:02d}_rec.csv")

    # ---------- 錄製 ----------
    def toggle_recording(self):
        if self.rec_writer is None:
            self.start_recording()
        else:
            self.stop_recording()

    def start_recording(self):
        self.rec_count += 1
        self.rec_name = f"tcs34725_{self.stamp}_{self.rec_count:02d}_rec.csv"
        self.rec_file = open(os.path.join(self.out_dir, self.rec_name), "w", newline="", encoding="utf-8-sig")
        self.rec_writer = csv.writer(self.rec_file)
        self.rec_writer.writerow(
            ["n", "rec_time_s", "time_s", "timestamp", "mode"] + self.all_keys)
        self.rec_rows = 0
        self.rec_start = time.time() - self.start
        self.rec_spans = []
        self._draw_rec_span(self.rec_start)

        self.rec_button.label.set_text("■ 停止錄製（R）")
        self.rec_button.color = "#f28b82"
        self.rec_button.hovercolor = "#ee675c"
        self.rec_button.ax.set_facecolor("#f28b82")
        self.rec_status.set_color("red")
        self.rec_status.set_text(f"● 錄製中 #{self.rec_count}：0.0 秒，0 筆 → {self.rec_count:02d}_rec.csv")
        print(f"[錄製 #{self.rec_count}] 開始 → {self.rec_name}")
        self.fig.canvas.draw_idle()

    def stop_recording(self):
        if self.rec_writer is None:
            return
        end = time.time() - self.start
        self._draw_rec_span(end, final=True)
        self.rec_file.close()
        self.rec_file = None
        self.rec_writer = None

        top = self.panels[self.keys[0]][0]
        top.text((self.rec_start + end) / 2, 1.0, f"REC{self.rec_count}",
                 transform=top.get_xaxis_transform(), ha="center", va="bottom",
                 fontsize=9, color="red", clip_on=True)

        self.rec_button.label.set_text("● 開始錄製（R）")
        self.rec_button.color = "#fde8e8"
        self.rec_button.hovercolor = "#f9c6c6"
        self.rec_button.ax.set_facecolor("#fde8e8")
        self.rec_status.set_color("green")
        self.rec_status.set_text(
            f"已儲存錄製 #{self.rec_count}：{end - self.rec_start:.1f} 秒，"
            f"{self.rec_rows} 筆 → {self.rec_count:02d}_rec.csv")
        print(f"[錄製 #{self.rec_count}] 停止：{end - self.rec_start:.1f} 秒，{self.rec_rows} 筆")
        self.fig.canvas.draw_idle()

    def _draw_rec_span(self, end, final=False):
        """在每張圖上畫出錄製區間（錄製中會持續延伸）。"""
        for span in self.rec_spans:
            span.remove()
        self.rec_spans = []
        for ax, _ln, _val in self.panels.values():
            self.rec_spans.append(
                ax.axvspan(self.rec_start, end, color="red",
                           alpha=0.10 if final else 0.15, zorder=0))
        if final:
            self.rec_spans = []     # 定稿，之後不再移除

    # ---------- 快照記錄 ----------
    def snapshot(self):
        now = time.time() - self.start
        times = list(self.t)
        modes = list(self.modes)
        cur_mode = modes[-1] if modes else 0
        # 只取最近幾秒、而且與目前模式相同的資料（避免混到切換前的讀數）
        idx = [i for i, t in enumerate(times)
               if t >= now - SNAPSHOT_SECONDS and modes[i] == cur_mode]
        if not idx:
            self._set_status("最近沒有收到資料，無法記錄", "red")
            return

        stats = {}
        for k in self.all_keys:
            series = list(self.data[k])
            vals = [series[i] for i in idx if not math.isnan(series[i])]
            mean = statistics.fmean(vals) if vals else math.nan
            std = statistics.stdev(vals) if len(vals) >= 2 else 0.0
            stats[k] = (mean, std)

        if self.snap_writer is None:
            self.snap_file = open(os.path.join(self.out_dir, self.snap_name), "w", newline="", encoding="utf-8-sig")
            self.snap_writer = csv.writer(self.snap_file)
            header = ["no", "timestamp", "time_s", "mode", "n_samples", "span_s"]
            for k in self.all_keys:
                header += [f"{k}_mean", f"{k}_std"]
            self.snap_writer.writerow(header)

        self.snap_count += 1
        span = times[idx[-1]] - times[idx[0]]
        row = [self.snap_count, datetime.now().isoformat(timespec="seconds"),
               round(now, 3), cur_mode, len(idx), round(span, 3)]
        for k in self.all_keys:
            m, s = stats[k]
            row += (["", ""] if math.isnan(m) else [round(m, 2), round(s, 2)])
        self.snap_writer.writerow(row)
        self.snap_file.flush()

        # 在每張圖上標出這次取樣的區間
        for k, (ax, _ln, _val) in self.panels.items():
            ax.axvspan(now - SNAPSHOT_SECONDS, now, color="gold", alpha=0.25, zorder=0)
            ax.axvline(now, color="black", linestyle="--", linewidth=0.8, alpha=0.6)
        top = self.panels[self.keys[0]][0]
        top.text(now, 1.0, f"#{self.snap_count}", transform=top.get_xaxis_transform(),
                 ha="center", va="bottom", fontsize=9, clip_on=True)

        summary = "  ".join(f"{k}={stats[k][0]:.0f}±{stats[k][1]:.1f}" for k in self.keys
                            if not math.isnan(stats[k][0]))
        print(f"[記錄 #{self.snap_count}] {len(idx)} 筆 / {span:.2f} 秒  {summary}")
        self._set_status(
            f"已記錄 #{self.snap_count}（{len(idx)} 筆）→ _shot.csv", "green")

    def _set_status(self, text, color="black"):
        self.status.set_text(text)
        self.status.set_color(color)
        self.fig.canvas.draw_idle()

    def close(self):
        if self.rec_writer is not None:
            self.stop_recording()   # 視窗關閉時自動結束錄製並存檔
        for f in (self.log_file, self.snap_file):
            if f and not f.closed:
                f.close()
        if self.ser and self.ser.is_open:
            self.ser.close()


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else None
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else DEFAULT_BAUD
    if port is None:
        list_ports()
        print("\n請指定序列埠，例如：python tcs34725_plot_1209.py COM3")
        sys.exit(1)

    try:
        ser = serial.Serial(port, baud, timeout=0.05)
    except serial.SerialException as e:
        print(f"無法開啟 {port}：{e}")
        print("（常見原因：Arduino IDE 的序列埠監控視窗還開著，或埠名錯誤）\n")
        list_ports()
        sys.exit(1)

    print("等待 Arduino 開機…")
    time.sleep(2)               # 開埠時 Arduino 會重置
    ser.reset_input_buffer()

    app = LiveMonitor(ser, title=f"TCS34725 即時數據  ({port} @ {baud})")
    app.ani = FuncAnimation(app.fig, app.update, interval=50,
                            cache_frame_data=False)
    try:
        plt.show()
    finally:
        app.close()
        print("已關閉。")


if __name__ == "__main__":
    main()
