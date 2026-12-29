#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
LCE 人工肌肉上位机
- 实时曲线：T / ε / duty / I
- CSV 记录（带时间戳、丢包计数）
- 下行：SET:<温度> / STOP / RUN
- 串口或 USB-Serial-JTAG（按端口名选择）
"""

import sys
import csv
import time
from collections import deque
from datetime import datetime

import numpy as np
import serial
import serial.tools.list_ports

from PyQt5 import QtCore, QtWidgets
import pyqtgraph as pg

# ---------------- 协议解析 ----------------
def parse_frame(line: str):
    """解析 T:xx,E:x,D:x,I:x,TS:xxxx -> dict 或 None"""
    line = line.strip()
    if not line:
        return None
    out = {}
    for kv in line.split(","):
        if ":" not in kv:
            continue
        k, v = kv.split(":", 1)
        k = k.strip().upper()
        try:
            out[k] = float(v)
        except ValueError:
            return None
    # 必需字段
    if not all(k in out for k in ("T", "E", "D", "I", "TS")):
        return None
    return out


# ---------------- 串口读取线程 ----------------
class SerialWorker(QtCore.QObject):
    sample = QtCore.pyqtSignal(dict)
    error = QtCore.pyqtSignal(str)
    connected = QtCore.pyqtSignal(bool)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._ser = None
        self._running = False
        self._lock = QtCore.QMutex()
        self.rx_bytes = 0
        self.rx_frames = 0
        self.bad_frames = 0
        self.last_ts = None
        self.gap_count = 0

    @QtCore.pyqtSlot(str, int)
    def open_port(self, port: str, baud: int):
        self.close_port()
        try:
            self._ser = serial.Serial(port, baud, timeout=0.05)
            self._running = True
            self.connected.emit(True)
        except Exception as e:
            self.error.emit(f"打开串口失败: {e}")
            self.connected.emit(False)

    @QtCore.pyqtSlot()
    def close_port(self):
        self._running = False
        if self._ser:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None
        self.connected.emit(False)

    @QtCore.pyqtSlot(bytes)
    def send(self, data: bytes):
        if self._ser and self._ser.is_open:
            try:
                self._ser.write(data)
            except Exception as e:
                self.error.emit(f"发送失败: {e}")

    @QtCore.pyqtSlot()
    def run(self):
        buf = b""
        while self._running:
            if not self._ser or not self._ser.is_open:
                QtCore.QThread.msleep(50)
                continue
            try:
                chunk = self._ser.read(256)
            except Exception as e:
                self.error.emit(f"读取失败: {e}")
                self._running = False
                break
            if not chunk:
                continue
            self.rx_bytes += len(chunk)
            buf += chunk
            # 按行切分
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                try:
                    text = line.decode("utf-8", errors="ignore")
                except Exception:
                    self.bad_frames += 1
                    continue
                d = parse_frame(text)
                if d is None:
                    if text.strip():
                        self.bad_frames += 1
                    continue
                self.rx_frames += 1
                # 丢包检测（按设备时间戳步进）
                if self.last_ts is not None:
                    dt = d["TS"] - self.last_ts
                    if dt > 8000:  # >8ms 认为丢拍（200Hz=5ms）
                        self.gap_count += int(dt // 5000) - 1
                self.last_ts = d["TS"]
                self.sample.emit(d)
        self.connected.emit(False)


# ---------------- 主窗口 ----------------
class MonitorWindow(QtWidgets.QMainWindow):
    request_open = QtCore.pyqtSignal(str, int)
    request_close = QtCore.pyqtSignal()
    request_send = QtCore.pyqtSignal(bytes)

    MAX_POINTS = 4000  # 20s @200Hz

    def __init__(self):
        super().__init__()
        self.setWindowTitle("LCE 人工肌肉上位机")
        self.resize(1280, 800)

        # 数据缓冲
        self.t0 = None
        self.buf_t = deque(maxlen=self.MAX_POINTS)
        self.buf_T = deque(maxlen=self.MAX_POINTS)
        self.buf_E = deque(maxlen=self.MAX_POINTS)
        self.buf_D = deque(maxlen=self.MAX_POINTS)
        self.buf_I = deque(maxlen=self.MAX_POINTS)

        # CSV
        self.csv_file = None
        self.csv_writer = None
        self.csv_rows = 0

        self._build_ui()
        self._build_thread()

    # ---------- UI ----------
    def _build_ui(self):
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)

        # 顶部工具栏
        top = QtWidgets.QHBoxLayout()
        top.addWidget(QtWidgets.QLabel("端口:"))
        self.cmb_port = QtWidgets.QComboBox()
        self.refresh_ports()
        top.addWidget(self.cmb_port)
        self.btn_refresh = QtWidgets.QPushButton("刷新")
        self.btn_refresh.clicked.connect(self.refresh_ports)
        top.addWidget(self.btn_refresh)

        top.addWidget(QtWidgets.QLabel("波特率:"))
        self.cmb_baud = QtWidgets.QComboBox()
        self.cmb_baud.addItems(["921600", "460800", "230400", "115200"])
        self.cmb_baud.setCurrentText("921600")
        top.addWidget(self.cmb_baud)

        self.btn_connect = QtWidgets.QPushButton("连接")
        self.btn_connect.clicked.connect(self.on_connect)
        top.addWidget(self.btn_connect)

        top.addSpacing(20)
        top.addWidget(QtWidgets.QLabel("目标温度(℃):"))
        self.spin_tref = QtWidgets.QDoubleSpinBox()
        self.spin_tref.setRange(30.0, 100.0)
        self.spin_tref.setSingleStep(1.0)
        self.spin_tref.setValue(60.0)
        top.addWidget(self.spin_tref)
        self.btn_set = QtWidgets.QPushButton("下发 SET")
        self.btn_set.clicked.connect(self.on_set)
        top.addWidget(self.btn_set)

        self.btn_run = QtWidgets.QPushButton("RUN")
        self.btn_run.clicked.connect(lambda: self.on_cmd(b"RUN\n"))
        top.addWidget(self.btn_run)

        self.btn_stop = QtWidgets.QPushButton("STOP")
        self.btn_stop.setStyleSheet("background:#c0392b;color:white;font-weight:bold;")
        self.btn_stop.clicked.connect(lambda: self.on_cmd(b"STOP\n"))
        top.addWidget(self.btn_stop)

        top.addStretch(1)
        self.btn_csv = QtWidgets.QPushButton("开始记录 CSV")
        self.btn_csv.clicked.connect(self.on_toggle_csv)
        top.addWidget(self.btn_csv)
        root.addLayout(top)

        # 曲线区
        pg.setConfigOptions(antialias=True)
        self.plot = pg.GraphicsLayoutWidget()
        root.addWidget(self.plot, stretch=1)

        self.pT = self.plot.addPlot(title="温度 T (℃)")
        self.pT.setLabel("left", "℃")
        self.pT.showGrid(x=True, y=True, alpha=0.3)
        self.cT = self.pT.plot(pen=pg.mkPen("#e74c3c", width=2))
        self.refT = pg.InfiniteLine(angle=0, pen=pg.mkPen("#f1c40f", style=QtCore.Qt.DashLine))
        self.pT.addItem(self.refT)

        self.plot.nextRow()
        self.pE = self.plot.addPlot(title="形变 ε")
        self.pE.setLabel("left", "ε")
        self.pE.showGrid(x=True, y=True, alpha=0.3)
        self.cE = self.pE.plot(pen=pg.mkPen("#3498db", width=2))

        self.plot.nextRow()
        self.pD = self.plot.addPlot(title="占空比 Duty")
        self.pD.setLabel("left", "duty")
        self.pD.setYRange(0, 1.05)
        self.pD.showGrid(x=True, y=True, alpha=0.3)
        self.cD = self.pD.plot(pen=pg.mkPen("#2ecc71", width=2))

        self.plot.nextRow()
        self.pI = self.plot.addPlot(title="电流 I (A)")
        self.pI.setLabel("left", "A")
        self.pI.showGrid(x=True, y=True, alpha=0.3)
        self.cI = self.pI.plot(pen=pg.mkPen("#9b59b6", width=2))

        # 底部状态栏
        self.status = QtWidgets.QStatusBar()
        self.setStatusBar(self.status)
        self.lbl_stat = QtWidgets.QLabel("未连接")
        self.status.addWidget(self.lbl_stat)

        # 定时刷新（20Hz 重绘，降低 UI 负担）
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.on_redraw)
        self.timer.start(50)

    def refresh_ports(self):
        self.cmb_port.clear()
        ports = sorted(serial.tools.list_ports.comports(), key=lambda p: p.device)
        for p in ports:
            self.cmb_port.addItem(p.device)
        if not ports:
            self.cmb_port.addItem("(无串口)")

    # ---------- 线程 ----------
    def _build_thread(self):
        self.thread = QtCore.QThread(self)
        self.worker = SerialWorker()
        self.worker.moveToThread(self.thread)
        self.thread.started.connect(self.worker.run)

        self.request_open.connect(self.worker.open_port)
        self.request_close.connect(self.worker.close_port)
        self.request_send.connect(self.worker.send)
        self.worker.sample.connect(self.on_sample)
        self.worker.error.connect(self.on_error)
        self.worker.connected.connect(self.on_connected)

        self.thread.start()

    # ---------- 事件 ----------
    def on_connect(self):
        if self.btn_connect.text() == "连接":
            port = self.cmb_port.currentText()
            if not port or port.startswith("("):
                self.on_error("请选择串口")
                return
            baud = int(self.cmb_baud.currentText())
            self.request_open.emit(port, baud)
        else:
            self.request_close.emit()

    def on_connected(self, ok: bool):
        self.btn_connect.setText("断开" if ok else "连接")
        self.lbl_stat.setText("已连接" if ok else "未连接")

    def on_error(self, msg: str):
        self.status.showMessage(msg, 3000)
        print("[ERR]", msg, file=sys.stderr)

    def on_set(self):
        tref = self.spin_tref.value()
        self.refT.setValue(tref)
        self.on_cmd(f"SET:{tref:.2f}\n".encode())

    def on_cmd(self, data: bytes):
        self.request_send.emit(data)

    # ---------- 数据 ----------
    def on_sample(self, d: dict):
        ts_us = d["TS"]
        if self.t0 is None:
            self.t0 = ts_us
        t = (ts_us - self.t0) / 1e6  # 秒

        self.buf_t.append(t)
        self.buf_T.append(d["T"])
        self.buf_E.append(d["E"])
        self.buf_D.append(d["D"])
        self.buf_I.append(d["I"])

        if self.csv_writer:
            now = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
            self.csv_writer.writerow([now, t, d["T"], d["E"], d["D"], d["I"], ts_us])
            self.csv_rows += 1

    def on_redraw(self):
        if not self.buf_t:
            return
        t = np.fromiter(self.buf_t, dtype=np.float64)
        self.cT.setData(t, np.fromiter(self.buf_T, dtype=np.float64))
        self.cE.setData(t, np.fromiter(self.buf_E, dtype=np.float64))
        self.cD.setData(t, np.fromiter(self.buf_D, dtype=np.float64))
        self.cI.setData(t, np.fromiter(self.buf_I, dtype=np.float64))

        w = self.worker
        self.lbl_stat.setText(
            f"帧:{w.rx_frames} 坏帧:{w.bad_frames} 丢拍≈:{w.gap_count} "
            f"字节:{w.rx_bytes} CSV行:{self.csv_rows}"
        )

    # ---------- CSV ----------
    def on_toggle_csv(self):
        if self.csv_writer is None:
            default = f"lce_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
            path, _ = QtWidgets.QFileDialog.getSaveFileName(
                self, "保存 CSV", default, "CSV Files (*.csv)"
            )
            if not path:
                return
            self.csv_file = open(path, "w", newline="", encoding="utf-8")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(
                ["host_time", "t_s", "T_C", "strain", "duty", "I_A", "device_ts_us"]
            )
            self.csv_rows = 0
            self.btn_csv.setText("停止记录 CSV")
        else:
            self._close_csv()

    def _close_csv(self):
        if self.csv_file:
            try:
                self.csv_file.flush()
                self.csv_file.close()
            except Exception:
                pass
        self.csv_file = None
        self.csv_writer = None
        self.btn_csv.setText("开始记录 CSV")

    def closeEvent(self, ev):
        self._close_csv()
        self.request_close.emit()
        self.thread.quit()
        self.thread.wait(2000)
        super().closeEvent(ev)


def main():
    app = QtWidgets.QApplication(sys.argv)
    pg.setConfigOption("background", "w")
    pg.setConfigOption("foreground", "k")
    w = MonitorWindow()
    w.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()