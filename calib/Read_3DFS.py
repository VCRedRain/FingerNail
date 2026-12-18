"""Read_3DFS.py - Python 版本的 Read_3DFS.m

讀取標定台上三維力傳感器 (3DFS) 的 X / Y / Z 數值。

對應 MATLAB:
    data = read(vsz_sensor, 'holdingregs', 3, 3, 1);
    x = double(typecast(uint16(data(1)),'int16'))/1000;  % y, z 同理
    pause(0.01);

注意: MATLAB 的 Modbus 地址是 1-based，pymodbus 是 0-based (協議實際地址)，
所以 MATLAB 的起始地址 3 對應這裡的 address=2。

依賴: pip install pymodbus pyserial
"""

import inspect
import time

from pymodbus.client import ModbusSerialClient

START_ADDRESS = 2   # MATLAB 起始地址 3 (1-based) -> 協議地址 2 (0-based)
REG_COUNT = 3       # X, Y, Z
SERVER_ID = 1       # Modbus 從站地址
SCALE = 1000.0


def open_3DFS(port="COM8", baudrate=19200, bytesize=8, stopbits=1,
              parity="N", timeout=1.0):
    """建立並連接傳感器 (對應 Read_sensor.m 中的 modbus('serialrtu', ...))."""
    client = ModbusSerialClient(port=port, baudrate=baudrate,
                                bytesize=bytesize, stopbits=stopbits,
                                parity=parity, timeout=timeout)
    if not client.connect():
        raise ConnectionError(f"無法打開串口 {port}")
    return client


def _read_holding(client, address, count, unit):
    # pymodbus 不同版本的從站參數名不同: device_id (>=3.10) / slave (3.x) / unit (2.x)
    params = inspect.signature(client.read_holding_registers).parameters
    for key in ("device_id", "slave", "unit"):
        if key in params:
            return client.read_holding_registers(address, count=count, **{key: unit})
    # pymodbus 2.x 透過 **kwargs 接收 unit
    return client.read_holding_registers(address, count=count, unit=unit)


def _to_int16(v):
    """uint16 -> int16 (等同 MATLAB typecast(uint16(v),'int16'))."""
    return v - 0x10000 if v >= 0x8000 else v


def Read_3DFS(vsz_sensor):
    """讀取傳感器數值，返回 (x, y, z)。"""
    rr = _read_holding(vsz_sensor, START_ADDRESS, REG_COUNT, SERVER_ID)
    if rr.isError():
        raise IOError(f"Modbus 讀取失敗: {rr}")
    data = rr.registers
    x = _to_int16(data[0]) / SCALE
    y = _to_int16(data[1]) / SCALE
    z = _to_int16(data[2]) / SCALE
    time.sleep(0.01)
    return x, y, z


if __name__ == "__main__":
    # 簡單測試: 連續讀取並打印，Ctrl+C 結束
    sensor = open_3DFS("COM8")
    try:
        while True:
            x, y, z = Read_3DFS(sensor)
            print(f"X={x:8.3f}  Y={y:8.3f}  Z={z:8.3f}")
    except KeyboardInterrupt:
        pass
    finally:
        sensor.close()
        print("程序已結束。")
