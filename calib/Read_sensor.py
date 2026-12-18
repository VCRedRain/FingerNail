"""Read_sensor.py - Python 版本的 Read_sensor.m

實時讀取並顯示三維傳感器數據 (X / Y / Z 曲線)，按 "end" 按鈕或關閉視窗結束。
讀取函數來自同資料夾的 Read_3DFS.py。

依賴: pip install pymodbus pyserial matplotlib
"""

import time
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.widgets import Button

from Read_3DFS import Read_3DFS, open_3DFS

# 中文字體 (Windows)，避免標題/座標軸中文顯示成方框
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

PORT = "COM8"
WINDOW = 10          # 顯示時間窗口 (秒)
MAX_POINTS = 2000    # 每條曲線最多保留的點數 (對應 MaximumNumPoints)
Y_LIMITS = (-20, 40) # Y 軸範圍，請根據傳感器實際量程調整


def main():
    # ===================== 1. 建立 Modbus 連接 =====================
    vsz_sensor = open_3DFS(PORT, baudrate=19200, bytesize=8, stopbits=1, timeout=1.0)

    # ===================== 2. 初始化繪圖窗口 =====================
    fig = plt.figure("3D传感器实时数据", figsize=(8, 5))
    ax = fig.add_axes([0.08, 0.15, 0.88, 0.78])

    ts = deque(maxlen=MAX_POINTS)
    xs = deque(maxlen=MAX_POINTS)
    ys = deque(maxlen=MAX_POINTS)
    zs = deque(maxlen=MAX_POINTS)

    (hx,) = ax.plot([], [], "r", linewidth=1.5, label="X")
    (hy,) = ax.plot([], [], "g", linewidth=1.5, label="Y")
    (hz,) = ax.plot([], [], "b", linewidth=1.5, label="Z")

    ax.legend(loc="best")
    ax.set_xlabel("时间 t / s")
    ax.set_ylabel("位移 / mm")
    ax.set_title("3D 传感器实时曲线")
    ax.grid(True)
    ax.set_xlim(0, WINDOW)
    ax.set_ylim(*Y_LIMITS)

    # ===================== 3. 添加 "end" 按鈕 =====================
    state = {"running": True}

    def stop(_event=None):
        state["running"] = False

    btn_ax = fig.add_axes([0.85, 0.02, 0.12, 0.06])
    btn_end = Button(btn_ax, "end")
    btn_end.label.set_fontsize(10)
    btn_end.on_clicked(stop)
    fig.canvas.mpl_connect("close_event", stop)

    plt.show(block=False)

    # ===================== 4. 實時循環讀取並繪圖 =====================
    t0 = time.perf_counter()
    last_draw = 0.0
    try:
        while state["running"] and plt.fignum_exists(fig.number):
            x, y, z = Read_3DFS(vsz_sensor)
            t = time.perf_counter() - t0

            ts.append(t)
            xs.append(x)
            ys.append(y)
            zs.append(z)

            # 限制刷新頻率 (約 20 fps)，對應 drawnow limitrate
            if t - last_draw >= 0.05:
                hx.set_data(ts, xs)
                hy.set_data(ts, ys)
                hz.set_data(ts, zs)
                if t > WINDOW:  # 讓 X 軸隨時間滾動
                    ax.set_xlim(t - WINDOW, t)
                fig.canvas.draw_idle()
                fig.canvas.flush_events()  # 刷新圖形並處理按鈕點擊事件
                last_draw = t
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print("程序終止或發生錯誤：")
        print(e)
    finally:
        # ===================== 5. 清理資源 =====================
        vsz_sensor.close()   # 關閉串口
        print("程序已結束。")


if __name__ == "__main__":
    main()
