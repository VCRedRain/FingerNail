# FingerNail
# FingerNail
# Fingernail Force Sensor — TCS34725 Data Acquisition

[English](#english) | [中文](#中文)

---

## English

### Overview

This project is a fingernail-mounted optical force sensor. A **TCS34725** RGB + Clear color sensor sits under a soft encapsulation, between two white LEDs. A colored reflector (color paper with patterned regions) faces the sensor. When force is applied to the nail, the encapsulation deforms, which changes how much light each colored region reflects back to the sensor. The resulting change in the R, G, B and C channels encodes **where** the force is applied (mainly through chromaticity) and **how large** it is (mainly through intensity).

This repository contains the data acquisition tools used for the calibration experiments:

- **Arduino firmware** that reads raw RGBC values and supports an ambient-light subtraction mode.
- **A Python live monitor** that plots the four channels in real time and records continuous logs, averaged snapshots and recordings to CSV files.

The long-term goal is to train a model that estimates contact **force** and **position** from the sensor readings.

The calibration approach is inspired by:
> T. N. D. Yu, H. Ren, Y. Shen, "A 3D-Force and Torsion Sensor Using Patterned Color Encoding," *Sensors* 2026, 26(5), 1534. https://www.mdpi.com/1424-8220/26/5/1534

### Hardware

| Part | Notes |
|---|---|
| Arduino board | Any board supported by the Adafruit TCS34725 library |
| TCS34725 color sensor | I²C address `0x29` |
| 2 × white LEDs | Luminus MP-2016-1100-27-90 (2700 K, CRI 90), both controlled by a single EN signal |
| Colored reflector | Color paper with patterned regions, placed facing the sensor |

**Wiring**

| TCS34725 | Arduino |
|---|---|
| VIN | 3.3 V or 5 V (depending on the breakout board) |
| GND | GND |
| SDA | SDA (A4 on Uno / Nano) |
| SCL | SCL (A5 on Uno / Nano) |

The LED enable (EN) line connects to a digital pin. The default is **D7**. Change `LED_EN_PIN` in the firmware to match your wiring, and set `LED_ON_LEVEL` to `LOW` if your LEDs turn on with a low signal.

### Files

| File | Description |
|---|---|
| `tcs34725_1209.ino` | Current Arduino firmware |
| `tcs34725_plot_1209.py` | Current Python live monitor and logger |
| `TCS34725.ino`, `tcs34725_plot.py`, `tcs34725_plot_v1.py` | Earlier versions, kept for reference |

### Installation

**Arduino**
1. In Arduino IDE, open *Library Manager* and install **Adafruit TCS34725**. Accept the prompt to install its dependency, **Adafruit BusIO**.
2. Open `tcs34725_1209.ino`. The IDE requires a sketch to live in a folder with the same name. If it asks to create a `tcs34725_1209` folder, click OK.
3. Set `LED_EN_PIN` and `LED_ON_LEVEL`, then upload.

**Python** (3.8 or later)
```bash
pip install pyserial matplotlib
```
Install `pyserial`, not `serial`. The two are unrelated packages.

### Usage

1. Close the Arduino IDE Serial Monitor and Serial Plotter. Only one program can use the port at a time.
2. Run the monitor:
   ```bash
   python tcs34725_plot_1209.py COM3          # Windows
   python tcs34725_plot_1209.py /dev/ttyACM0  # Linux / macOS
   ```
   Baud rate defaults to 115200. Run it without arguments to list the available ports.

**Controls**

| Key | Button | Action |
|---|---|---|
| `Space` | 記錄 (Record) | Save the mean and standard deviation of the last 2 s of data as one row in the snapshot file |
| `R` | 錄製 (Rec) | Start or stop a recording. Each recording is saved to its own file |
| `A` | 環境光扣除 (Ambient) | Toggle ambient-light subtraction mode |

### Measurement modes

| Mode | LED behavior | Reported R G B C | Rate |
|---|---|---|---|
| Normal (`M = 0`) | Always on | Raw readings | about 17 Hz |
| Ambient subtraction (`M = 1`) | Alternates on and off | On minus off | about 8 Hz |

In ambient subtraction mode, the raw on values (`Ron`…`Con`) and off values (`Roff`…`Coff`) are also saved. After each LED switch, the firmware restarts a full integration cycle before reading. This ensures every reading reflects only one lighting state.

**Sensor settings:** integration time 50 ms, gain 4×. At this setting, each channel saturates at about 21,500 counts.

### Output files

Each time the program starts, it creates a subfolder named after the start time, next to the script. All files from that session are saved there:

```
20261209_133036/
├─ tcs34725_20261209_133036.csv          # continuous log of every reading
├─ tcs34725_20261209_133036_shot.csv     # snapshots (one row per press of Space)
├─ tcs34725_20261209_133036_01_rec.csv   # recording #1
└─ tcs34725_20261209_133036_02_rec.csv   # recording #2
```

**Columns**

| File | Columns |
|---|---|
| Continuous log | `time_s, timestamp, mode, R, G, B, C, Ron, Gon, Bon, Con, Roff, Goff, Boff, Coff` |
| Recording | `n, rec_time_s, time_s, timestamp, mode, R, G, B, C, Ron … Coff` |
| Snapshot | `no, timestamp, time_s, mode, n_samples, span_s`, then `<key>_mean, <key>_std` for each channel |

In normal mode, the `Ron`…`Coff` columns are empty. A snapshot only averages samples taken in the current mode.

### Serial protocol

One reading per line, at 115200 baud:

```
M: 0,R: 123,G: 456,B: 789,C: 1500
M: 1,R: 98,G: 210,B: 40,C: 900,Ron: 130,Gon: 250,Bon: 60,Con: 1100,Roff: 32,Goff: 40,Boff: 20,Coff: 200
```

Lines starting with `#` are status messages. To switch modes, send `A` (ambient subtraction) or `N` (normal) to the board. You can also type these in the Serial Monitor.

### Calibration workflow (planned)

1. **Feasibility check:** test 3 positions × 3 force levels × 3 repetitions. Plot the change in chromaticity (Δr, Δg) to confirm that different positions can be told apart.
2. **Full calibration:** test about 5 marked positions. At each one, apply force in steps (for example 0.5 N steps up to about 5 N, held about 3 s each), going up and then back down. Repeat over several sessions on different days.
3. **Processing:** white balance using a white reference, subtract the no-load baseline for each trial, and compute features (ΔC, normalized r/g/b).
4. **Modeling:** classify or regress position, and regress force. Validate on sessions that were not used for training.

### Roadmap

- [ ] Add a force reference (load cell + HX711, or calibrated weights) to the logged data
- [ ] Record position, trial and force labels together with each snapshot
- [ ] Add white-reference and baseline capture
- [ ] Add a saturation warning
- [ ] Train and evaluate force and position models

---

## 中文

### 專案簡介

這是一個裝在指甲上的光學式力感測器。**TCS34725** RGB + Clear 顏色感測器包在軟質封裝裡，位於兩顆白光 LED 之間，正對著一片分區上色的反射色紙。指甲受力時，封裝會變形，各色區反射回感測器的光量也跟著改變。R、G、B、C 四個通道的變化同時帶有兩種資訊：**受力位置**（主要看色度）和**力的大小**（主要看亮度）。

本專案提供標定實驗用的資料擷取工具：

- **Arduino 韌體**：讀取原始 RGBC，並支援環境光扣除模式。
- **Python 即時監測程式**：即時畫出四個通道的折線圖，並把連續紀錄、平均快照和錄製資料存成 CSV。

最終目標是訓練一個模型，從感測器讀數回推接觸的**力**和**位置**。

標定方法參考以下論文：
> T. N. D. Yu, H. Ren, Y. Shen, "A 3D-Force and Torsion Sensor Using Patterned Color Encoding," *Sensors* 2026, 26(5), 1534. https://www.mdpi.com/1424-8220/26/5/1534

### 硬體

| 元件 | 說明 |
|---|---|
| Arduino 開發板 | 任何支援 Adafruit TCS34725 程式庫的板子 |
| TCS34725 顏色感測器 | I²C 位址 `0x29` |
| 白光 LED × 2 | Luminus MP-2016-1100-27-90（2700 K、CRI 90），兩顆共用一個 EN 控制 |
| 反射色紙 | 分區上色的色紙，正對感測器 |

**接線**

| TCS34725 | Arduino |
|---|---|
| VIN | 3.3 V 或 5 V（依模組而定） |
| GND | GND |
| SDA | SDA（Uno / Nano 為 A4） |
| SCL | SCL（Uno / Nano 為 A5） |

LED 的 EN 接到一支數位腳位，預設是 **D7**。請把韌體裡的 `LED_EN_PIN` 改成實際接的腳位。如果 LED 是低電位才亮，把 `LED_ON_LEVEL` 改成 `LOW`。

### 檔案說明

| 檔案 | 說明 |
|---|---|
| `tcs34725_1209.ino` | 目前版本的 Arduino 韌體 |
| `tcs34725_plot_1209.py` | 目前版本的 Python 即時監測與記錄程式 |
| `TCS34725.ino`、`tcs34725_plot.py`、`tcs34725_plot_v1.py` | 舊版，保留作參考 |

### 安裝

**Arduino**
1. 在 Arduino IDE 的「程式庫管理員」安裝 **Adafruit TCS34725**。它會提示一起安裝相依的 **Adafruit BusIO**，選擇一起安裝。
2. 開啟 `tcs34725_1209.ino`。Arduino IDE 要求程式放在同名資料夾裡，若詢問是否建立 `tcs34725_1209` 資料夾，選「確定」。
3. 設定 `LED_EN_PIN` 和 `LED_ON_LEVEL`，然後上傳。

**Python**（3.8 以上）
```bash
pip install pyserial matplotlib
```
注意要裝的是 `pyserial`，不是 `serial`，兩者是不同的套件。

### 使用方式

1. 先關閉 Arduino IDE 的序列埠監控視窗和繪圖器。同一時間只有一個程式能使用序列埠。
2. 執行監測程式：
   ```bash
   python tcs34725_plot_1209.py COM3          # Windows
   python tcs34725_plot_1209.py /dev/ttyACM0  # Linux / macOS
   ```
   鮑率預設為 115200。不加參數執行會列出可用的序列埠。

**操作**

| 按鍵 | 按鈕 | 功能 |
|---|---|---|
| `空白鍵` | 記錄 | 把最近 2 秒資料的平均值和標準差，存成快照檔的一行 |
| `R` | 錄製 | 開始或停止錄製，每次錄製存成獨立的檔案 |
| `A` | 環境光扣除 | 切換環境光扣除模式 |

### 量測模式

| 模式 | LED | 輸出的 R G B C | 取樣率 |
|---|---|---|---|
| 一般（`M = 0`） | 常亮 | 原始讀數 | 約 17 Hz |
| 環境光扣除（`M = 1`） | 一亮一滅交替 | 亮 − 滅 | 約 8 Hz |

扣除模式下，亮時（`Ron`…`Con`）和滅時（`Roff`…`Coff`）的原始值也會一併存檔。每次切換 LED 後，韌體會重新開始一次完整的積分才讀值，所以每筆讀數只對應一種照明狀態。

**感測器設定：**積分時間 50 ms、增益 4×。在此設定下，每個通道約在 21,500 counts 飽和。

### 輸出檔案

每次啟動程式，會在程式所在的資料夾裡建立一個以啟動時間命名的子資料夾，這次的所有檔案都存在裡面：

```
20261209_133036/
├─ tcs34725_20261209_133036.csv          # 連續紀錄（每一筆讀數）
├─ tcs34725_20261209_133036_shot.csv     # 快照（每按一次空白鍵一行）
├─ tcs34725_20261209_133036_01_rec.csv   # 第 1 次錄製
└─ tcs34725_20261209_133036_02_rec.csv   # 第 2 次錄製
```

**欄位**

| 檔案 | 欄位 |
|---|---|
| 連續紀錄 | `time_s, timestamp, mode, R, G, B, C, Ron, Gon, Bon, Con, Roff, Goff, Boff, Coff` |
| 錄製 | `n, rec_time_s, time_s, timestamp, mode, R, G, B, C, Ron … Coff` |
| 快照 | `no, timestamp, time_s, mode, n_samples, span_s`，以及每個通道的 `<欄位>_mean, <欄位>_std` |

一般模式下，`Ron`…`Coff` 欄位為空白。快照只會平均目前模式下的資料。

### 序列埠格式

鮑率 115200，每行一筆讀數：

```
M: 0,R: 123,G: 456,B: 789,C: 1500
M: 1,R: 98,G: 210,B: 40,C: 900,Ron: 130,Gon: 250,Bon: 60,Con: 1100,Roff: 32,Goff: 40,Boff: 20,Coff: 200
```

以 `#` 開頭的行是狀態訊息。對開發板送出 `A`（環境光扣除）或 `N`（一般）可以切換模式，也可以直接在序列埠監控視窗輸入。

### 標定流程（規劃中）

1. **可行性測試**：3 個位置 × 3 個力 × 3 次。畫出色度變化（Δr, Δg），確認不同位置分得開。
2. **正式標定**：在約 5 個標記點上階梯加壓（例如每階 0.5 N、最高約 5 N、每階停約 3 秒），先加壓再卸壓。分多個 session、在不同天重複。
3. **資料處理**：用白色參考做白平衡，每次 trial 扣除無負載基線，再計算特徵（ΔC、正規化 r/g/b）。
4. **建模**：位置做分類或回歸，力做回歸。用沒有參與訓練的 session 驗證。

### 待辦事項

- [ ] 加入力的真值（load cell + HX711，或標準砝碼）並一起記錄
- [ ] 快照時一併記錄位置、trial 和力的標籤
- [ ] 新增白色參考與基線擷取功能
- [ ] 新增飽和警告
- [ ] 訓練並評估力與位置模型
