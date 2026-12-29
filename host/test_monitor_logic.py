#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Regression test for host/monitor.py protocol parsing and serial byte handling.

Only the Python standard library is required: PyQt5 / pyserial / numpy /
pyqtgraph are replaced by small stubs so that the real module source can be
executed headlessly.
"""
import os
import sys
import types

sys.dont_write_bytecode = True


# ---------------- stubs for third-party modules ----------------
class _StubSerial:
    def __init__(self, *a, **k):
        self.is_open = True
        self.timeout = 0

    def read(self, n):
        return b""

    def write(self, data):
        return len(data)

    def close(self):
        self.is_open = False


serial = types.ModuleType("serial")
serial.Serial = _StubSerial
serial_tools = types.ModuleType("serial.tools")
list_ports = types.ModuleType("serial.tools.list_ports")
list_ports.comports = lambda: []
serial_tools.list_ports = list_ports
serial.tools = serial_tools
sys.modules["serial"] = serial
sys.modules["serial.tools"] = serial_tools
sys.modules["serial.tools.list_ports"] = list_ports
sys.modules["numpy"] = types.ModuleType("numpy")
sys.modules["pyqtgraph"] = types.ModuleType("pyqtgraph")


class _Signal:
    def __init__(self, *types_):
        self._slots = []

    def connect(self, fn):
        self._slots.append(fn)

    def emit(self, *args):
        for fn in list(self._slots):
            fn(*args)


class _QObject:
    def __init__(self, parent=None):
        pass


def _pyqtSignal(*a, **k):
    return _Signal()


def _pyqtSlot(*a, **k):
    def deco(fn):
        return fn
    return deco


qtcore = types.ModuleType("PyQt5.QtCore")
qtcore.pyqtSignal = _pyqtSignal
qtcore.pyqtSlot = _pyqtSlot
qtcore.QObject = _QObject
qtcore.QTimer = type("QTimer", (), {})
qtcore.QThread = type("QThread", (), {})
qtcore.QMutex = type("QMutex", (), {})
qtcore.QMetaObject = type("QMetaObject", (), {})
qtcore.Qt = type("Qt", (), {})
pyqt5 = types.ModuleType("PyQt5")
pyqt5.QtCore = qtcore
pyqt5.QtWidgets = types.ModuleType("PyQt5.QtWidgets")
pyqt5.QtWidgets.QMainWindow = type("QMainWindow", (_QObject,), {})
sys.modules["PyQt5"] = pyqt5
sys.modules["PyQt5.QtCore"] = qtcore
sys.modules["PyQt5.QtWidgets"] = pyqt5.QtWidgets

# ---------------- load the real source ----------------
MONITOR_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "monitor.py")
with open(MONITOR_PATH, encoding="utf-8") as f:
    SRC = f.read()
mod = types.ModuleType("monitor_under_test")
mod.__file__ = MONITOR_PATH
exec(compile(SRC, MONITOR_PATH, "exec"), mod.__dict__)

checks = 0


def check(cond, msg):
    global checks
    assert cond, msg
    checks += 1


# ---------------- parse_frame ----------------
pf = mod.parse_frame
d = pf("T:30.00,E:0.0000,D:0.150,I:1.25,TS:5000")
check(d == {"T": 30.0, "E": 0.0, "D": 0.15, "I": 1.25, "TS": 5000.0}, "valid frame")
check(pf(" T:30 , E:0 , D:0 , I:0 , TS:1 ") is not None, "spaces accepted")
check(pf("T:nan,E:0,D:0,I:0,TS:1") is None, "NaN rejected")
check(pf("T:inf,E:0,D:0,I:0,TS:1") is None, "Inf rejected")
check(pf("T:30,E:0,D:0,I:0") is None, "missing TS rejected")
check(pf("") is None, "empty rejected")
check(pf("ESP_LOG: boot message") is None, "log line rejected")
check(pf("T:abc,E:0,D:0,I:0,TS:1") is None, "non-numeric rejected")


# ---------------- SerialWorker byte-stream handling ----------------
class FakeSer:
    def __init__(self, chunks):
        self.chunks = list(chunks)
        self.is_open = True
        self.timeout = 0

    def read(self, n):
        return self.chunks.pop(0) if self.chunks else b""

    def close(self):
        self.is_open = False


worker = mod.SerialWorker()
worker.sample = _Signal()
worker.error = _Signal()
worker.connected = _Signal()
samples = []
worker.sample.connect(samples.append)

frames = [
    b"T:30.00,E:0.0000,D:0.150,I:1.25,TS:5000\r\n",
    b"T:31.00,E:0.0000,D:0.200,I:1.30,TS:10000\r\n",
    b"T:32.00,E:0.0000,D:0.300,I:1.35,TS:25000\r\n",   # 3 个周期 -> 2 个丢拍
    b"garbage line\r\n",
    b"T:30.50,E:0.0000,D:0.100,I:1.20,TS:500\r\n",     # 设备重启，时间回退
    b"T:30.60,E:0.0000,D:0.100,I:1.20,TS:5500\r\n",
]
blob = b"".join(frames)
# 故意把数据拆成多个 USB 分片，其中一刀切在一帧中间
chunks = [blob[:11], blob[11:47], blob[47:130], blob[130:]]
worker._ser = FakeSer(chunks)
for _ in range(len(chunks) + 2):
    worker._poll()

check(len(samples) == 5, "5 valid frames parsed, got %d" % len(samples))
check(worker.rx_frames == 5, "rx_frames == 5")
check(worker.bad_frames == 1, "one bad line counted")
check(worker.gap_count == 2, "two gaps counted, got %d" % worker.gap_count)
check(worker.last_ts == 5500, "last timestamp updated")

# 超长无换行残帧要被丢弃，之后仍能恢复同步
worker.bad_frames = 0
worker._ser = FakeSer([b"X" * 600])
worker._poll()
check(worker.bad_frames == 1, "overlong line counted as bad")
check(len(worker._buf) == 0, "overlong residual dropped")
worker._ser = FakeSer([b"T:40.00,E:0.0000,D:0.000,I:0.00,TS:10500\r\n"])
worker._poll()
check(len(samples) == 6, "recovered after overlong line")
check(worker.gap_count == 2, "exactly one period elapsed -> no new gap, got %d" % worker.gap_count)

# 关闭后端口/缓冲状态复位
worker._timer = None
worker.close_port()
check(worker._ser is None and worker.last_ts is None, "close_port resets state")

print("OK: %d checks passed" % checks)
