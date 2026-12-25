#!/usr/bin/env python3
"""
Intelligent Cardiac Scanning Station - host monitor.

Reads the CSV/annotation stream app.c pushes over UART (921600 8N1) and
renders a real-time ECG trace plus the live vitals (BPM, SpO2, RR, SQI/bSQI).
"#"-prefixed lines (boot banner, "# HRV ...", "# CFG ...", command replies)
are shown in a log panel instead of being parsed as data.

A command bar sends the runtime-config commands app.c understands:
    SET LED <hex1> <hex2>       MAX30102 RED/IR drive registers, e.g. 1F 1F
    SET GAIN <float>            OLED trace vertical zoom
    SET SQI <freeze> <blank>    SQI_GateBPM thresholds, 0..100
    SET ML <period_ms> <min_sqi>  ML inference cadence + trust gate (ml.h)
    SET SPO2CAL <a> <b>         SpO2%% = a - b * ratio
    GET                         dump the current firmware config

"# ML p=... flag=... sqi=... infer_us=..." lines (ml.c, once per inference,
telemetry only - not wired into the ALARM label) update the ML vital label.

The "Kayda Basla" button records every line (CSV rows and "#" annotations
alike) verbatim to recordings/recording_<timestamp>.csv, Excel-readable as-is.

Usage:
    python monitor.py --port COM5 --baud 921600
    python monitor.py --port /dev/ttyACM0

Requires: pyserial, numpy, pyqtgraph, PyQt5 (see requirements.txt).
"""
import argparse
import re
import sys
from datetime import datetime
from pathlib import Path

import numpy as np
import pyqtgraph as pg
import serial
from pyqtgraph.Qt import QtCore, QtWidgets

ECG_HISTORY_S = 8          # seconds of ECG kept on screen
SAMPLE_HZ = 1000
CSV_FIELDS = 13            # t_ms,ecg_raw,ecg_filt,red,ir,bp,bpm,spo2,rr_ms,flags,sqi,r_peak,sb
CSV_HEADER = "t_ms,ecg_raw,ecg_filt,red,ir,bp,bpm,spo2,rr_ms,flags,sqi,r_peak,sb"
LOG_DIR = Path(__file__).resolve().parent / "recordings"

# HRV_FLAG_* bitmask, mirrors hrv.h. Priority order matches HRV_FlagLabel() in hrv.c.
_HRV_FLAGS = (
    (0x20, "LEAD OFF"),
    (0x02, "TACHY"),
    (0x01, "BRADY"),
    (0x10, "IRREG"),
    (0x04, "MISS"),
    (0x08, "PVC?"),
)
# SQI_FREEZE_BELOW / SQI_BLANK_BELOW compile-time defaults (sqi.h). Runtime
# "SET SQI" overrides are not tracked here, so this is an approximation of
# SQI_Label() - good enough for a log/alarm readout, not a control input.
_SQI_FREEZE_BELOW = 40
_SQI_BLANK_BELOW = 20

# "# ML p=0.123 flag=0 sqi=87 infer_us=1234" - see ml.c's log line in app.c.
_ML_LINE_RE = re.compile(
    r"^# ML p=([\d.]+) flag=(\d) sqi=(\d+) infer_us=(\d+)")


def _alarm_label(flags, sqi):
    for bit, label in _HRV_FLAGS:
        if flags & bit:
            return label
    if sqi < _SQI_BLANK_BELOW:
        return "NO SIG"
    if sqi < _SQI_FREEZE_BELOW:
        return "NOISY"
    return "--"


class SerialReader(QtCore.QThread):
    """Owns the serial port; runs in its own thread so a slow/blocked read
    never freezes the Qt event loop or the plot redraw timer."""
    line_received = QtCore.pyqtSignal(str)

    def __init__(self, port, baud):
        super().__init__()
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self._running = True

    def run(self):
        buf = b""
        while self._running:
            try:
                chunk = self.ser.read(4096)
            except serial.SerialException:
                break
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self.line_received.emit(
                    line.decode("ascii", errors="replace").strip())

    def send(self, text):
        self.ser.write((text.strip() + "\n").encode("ascii"))

    def stop(self):
        self._running = False
        self.wait(500)
        self.ser.close()


class MonitorWindow(QtWidgets.QMainWindow):
    def __init__(self, reader):
        super().__init__()
        self.reader = reader
        self.setWindowTitle("ICSS Monitor")

        self.ecg_buf = np.full(ECG_HISTORY_S * SAMPLE_HZ, 2048.0)
        self.write_ptr = 0

        self.recording = False
        self.log_fh = None
        self.log_path = None
        self.rows_logged = 0

        central = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(central)

        vitals = QtWidgets.QHBoxLayout()
        self.lbl_bpm = self._vital_label("BPM")
        self.lbl_spo2 = self._vital_label("SpO2")
        self.lbl_rr = self._vital_label("RR")
        self.lbl_sqi = self._vital_label("SQI")
        self.lbl_alarm = self._vital_label("ALARM")
        self.lbl_ml = self._vital_label("ML")   # telemetry only - see ml.h
        for w in (self.lbl_bpm, self.lbl_spo2, self.lbl_rr, self.lbl_sqi,
                  self.lbl_alarm, self.lbl_ml):
            vitals.addWidget(w)
        layout.addLayout(vitals)

        recbar = QtWidgets.QHBoxLayout()
        self.btn_record = QtWidgets.QPushButton("Kayda Basla")
        self.btn_record.clicked.connect(self._toggle_recording)
        self.lbl_record = QtWidgets.QLabel("Kayit yok")
        recbar.addWidget(self.btn_record)
        recbar.addWidget(self.lbl_record, stretch=1)
        layout.addLayout(recbar)

        self.plot = pg.PlotWidget(background="k")
        self.plot.setYRange(0, 4095)
        self.plot.setLabel("left", "ECG (filtered, ADC counts)")
        self.plot.setLabel("bottom", "time", units="s")
        self.curve = self.plot.plot(pen=pg.mkPen("g", width=1))
        layout.addWidget(self.plot, stretch=3)

        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(500)
        self.log.setStyleSheet("font-family: monospace; font-size: 11px;")
        layout.addWidget(self.log, stretch=1)

        cmdbar = QtWidgets.QHBoxLayout()
        self.cmd_edit = QtWidgets.QLineEdit()
        self.cmd_edit.setPlaceholderText(
            "SET LED 1F 1F | SET GAIN 4.0 | SET SQI 40 20 | SET ML 3000 40 | "
            "SET SPO2CAL 110 25 | GET")
        self.cmd_edit.returnPressed.connect(self._send_cmd)
        btn = QtWidgets.QPushButton("Send")
        btn.clicked.connect(self._send_cmd)
        cmdbar.addWidget(self.cmd_edit)
        cmdbar.addWidget(btn)
        layout.addLayout(cmdbar)

        self.setCentralWidget(central)
        self.resize(1000, 700)

        self.reader.line_received.connect(self._on_line)

        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self._redraw)
        self.timer.start(33)   # ~30 FPS, matches the OLED refresh rate

    def _vital_label(self, name):
        lbl = QtWidgets.QLabel(f"{name}\n--")
        lbl.setAlignment(QtCore.Qt.AlignCenter)
        lbl.setStyleSheet("font-size: 20px; font-weight: bold; padding: 8px;")
        return lbl

    def _send_cmd(self):
        text = self.cmd_edit.text()
        if text:
            self.reader.send(text)
            self.log.appendPlainText(f">> {text}")
            self.cmd_edit.clear()

    def _toggle_recording(self):
        if self.recording:
            self._stop_recording()
        else:
            self._start_recording()

    def _start_recording(self):
        LOG_DIR.mkdir(exist_ok=True)
        path = LOG_DIR / f"recording_{datetime.now():%Y%m%d_%H%M%S}.csv"
        self.log_fh = open(path, "w", encoding="ascii", newline="\n")
        self.log_fh.write(CSV_HEADER + "\n")
        self.log_path = path
        self.rows_logged = 0
        self.recording = True
        self.btn_record.setText("Kaydi Durdur")
        self.btn_record.setStyleSheet("background-color: #b00020; color: white;")
        self.lbl_record.setText(f"Kaydediliyor: 0 satir -> {path.name}")
        self.log.appendPlainText(f">> Kayit basladi: {path}")

    def _stop_recording(self):
        if self.log_fh is not None:
            self.log_fh.close()
            self.log_fh = None
        self.recording = False
        self.btn_record.setText("Kayda Basla")
        self.btn_record.setStyleSheet("")
        self.lbl_record.setText(f"Kayit durdu: {self.rows_logged} satir -> {self.log_path.name}")
        self.log.appendPlainText(f">> Kayit durdu: {self.rows_logged} satir -> {self.log_path}")

    def _on_line(self, line):
        if not line:
            return

        if self.recording and self.log_fh is not None:
            self.log_fh.write(line + "\n")

        if line.startswith("#"):
            self.log.appendPlainText(line)
            m = _ML_LINE_RE.match(line)
            if m:
                p, flag, _sqi_ml, _infer_us = m.groups()
                tag = "ABNORMAL?" if flag == "1" else "normal"
                self.lbl_ml.setText(f"ML\n{float(p):.2f} {tag}")
            return

        parts = line.split(",")
        if len(parts) != CSV_FIELDS or not parts[0].isdigit():
            return   # CSV header row or a malformed line: ignore, don't crash

        (_t_ms, _ecg_raw, ecg_filt, _red, _ir, _bp, bpm, spo2, rr_ms,
         flags, sqi, r_peak, _sb) = parts

        try:
            filt = float(ecg_filt) + 2048.0   # re-center like ECGF_ToPlot does
        except ValueError:
            return

        self.ecg_buf[self.write_ptr] = filt
        self.write_ptr = (self.write_ptr + 1) % len(self.ecg_buf)

        self.lbl_bpm.setText(f"BPM\n{bpm}")
        self.lbl_spo2.setText(f"SpO2\n{spo2}%" if int(spo2) > 0 else "SpO2\n--")
        self.lbl_sqi.setText(f"SQI\n{sqi}")
        self.lbl_alarm.setText(f"ALARM\n{_alarm_label(int(flags), int(sqi))}")

        # rr_ms is only valid on the sample where r_peak fires (see
        # pan_tompkins.c: every other row streams rr_ms=0) - updating on every
        # row would flash "0 ms" on ~999 of every 1000 lines. Hold the last
        # real interval otherwise, same 300-2000 ms sanity gate app.c's own
        # rr_display() uses for the OLED.
        if int(r_peak) == 1 and 300 <= int(rr_ms) <= 2000:
            self.lbl_rr.setText(f"RR\n{rr_ms} ms")

        if self.recording:
            self.rows_logged += 1
            if self.rows_logged % SAMPLE_HZ == 0:   # refresh the counter ~1x/s
                self.lbl_record.setText(
                    f"Kaydediliyor: {self.rows_logged} satir -> {self.log_path.name}")

    def _redraw(self):
        y = np.concatenate((self.ecg_buf[self.write_ptr:], self.ecg_buf[:self.write_ptr]))
        x = np.linspace(-ECG_HISTORY_S, 0, len(y))
        self.curve.setData(x, y)

    def closeEvent(self, event):
        if self.recording:
            self._stop_recording()
        self.reader.stop()
        super().closeEvent(event)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="e.g. COM5 or /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=921600)
    args = ap.parse_args()

    app = QtWidgets.QApplication(sys.argv)
    reader = SerialReader(args.port, args.baud)
    win = MonitorWindow(reader)
    reader.start()
    win.show()

    ret = app.exec_()
    sys.exit(ret)


if __name__ == "__main__":
    main()
