"""Separated single-quantity Plot Cards for 20 Hz Telemetry and 16 kHz FOC Scope."""
from __future__ import annotations

from collections import deque
import math
from typing import Optional

import numpy as np
from PyQt6.QtCore import Qt, QTimer, pyqtSignal
from PyQt6.QtWidgets import (
    QComboBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)
import pyqtgraph as pg

from esc_gui.protocol import (
    SCOPE_TRIG_IMMED,
    SCOPE_TRIG_STEP,
    SCOPE_TRIG_THETA0,
    FocFrame,
    ScopeSample,
    SensorlessFrame,
    TelemetryFrame,
)
from esc_gui.theme import (
    LIGHT_TOKENS,
    PLOT_COLORS,
    SPACING_MD,
    SPACING_SM,
    SPACING_XS,
    set_status_badge,
)

pg.setConfigOptions(antialias=True)

PLOT_WINDOW = 250  # ~12.5 s at 20 Hz


def compute_scope_fft_thd(iu_a: np.ndarray, fs_hz: float) -> tuple[np.ndarray, np.ndarray, float, float, float, float]:
    """Return (freqs_khz, mag_a, f1_hz, thd_pct, h5_pct, h7_pct) using a Hann window."""
    n = len(iu_a)
    if n < 32 or fs_hz <= 0.0:
        return np.zeros(1), np.zeros(1), 0.0, 0.0, 0.0, 0.0
    sig = iu_a - float(np.mean(iu_a))
    win = np.hanning(n)
    cg = float(np.mean(win))
    spec = np.fft.rfft(sig * win) / (n * cg / 2.0)
    freqs = np.fft.rfftfreq(n, d=1.0 / fs_hz)
    mag = np.abs(spec)
    df = fs_hz / float(n)
    if len(mag) <= 4 or float(np.max(mag[2:])) < 1e-4:
        return freqs / 1000.0, mag, 0.0, 0.0, 0.0, 0.0

    f1_idx = 2 + int(np.argmax(mag[2:]))
    f1_hz = float(freqs[f1_idx])

    def band_rms(center_hz: float) -> float:
        c = int(round(center_hz / df))
        if c < 2 or c >= len(mag) - 1:
            return 0.0
        a = max(1, c - 2)
        b = min(len(mag), c + 3)
        return float(np.sqrt(np.sum(mag[a:b] ** 2)))

    p1 = band_rms(f1_hz)
    if p1 < 1e-6:
        return freqs / 1000.0, mag, f1_hz, 0.0, 0.0, 0.0

    h_sq = 0.0
    h5_pct = 0.0
    h7_pct = 0.0
    max_h = min(13, int((fs_hz * 0.48) // max(f1_hz, 1.0)))
    for k in range(2, max_h + 1):
        pk = band_rms(k * f1_hz)
        h_sq += pk * pk
        if k == 5:
            h5_pct = pk / p1 * 100.0
        elif k == 7:
            h7_pct = pk / p1 * 100.0
    thd_pct = math.sqrt(h_sq) / p1 * 100.0
    return freqs / 1000.0, mag, f1_hz, thd_pct, h5_pct, h7_pct


def apply_clean_yrange(plot_widget: pg.PlotWidget, values: list[float], min_span: float, floor_zero: bool = False) -> None:
    """Prevent pyqtgraph from zooming into tiny ADC noise when a signal is steady."""
    if not values:
        return
    lo = min(values)
    hi = max(values)
    span = hi - lo
    if span < min_span:
        mid = 0.5 * (lo + hi)
        lo_out = 0.0 if (floor_zero and mid < min_span * 0.55) else (mid - 0.5 * min_span)
        hi_out = lo_out + min_span
    else:
        pad = span * 0.12
        lo_out = max(0.0, lo - pad) if (floor_zero and lo >= 0.0) else (lo - pad)
        hi_out = hi + pad
    plot_widget.setYRange(lo_out, hi_out, padding=0.0)


def _rgba_hex_fill(hex_color: str, alpha: int = 24) -> tuple[int, int, int, int]:
    h = hex_color.lstrip("#")
    return (int(h[0:2], 16), int(h[2:4], 16), int(h[4:6], 16), alpha)


class PlotCard(QFrame):
    """Single-purpose white card wrapping one clean pyqtgraph PlotWidget with live readout."""

    def __init__(
        self,
        title: str,
        y_label: str,
        x_label: str = "Thời gian (s)",
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.setProperty("class", "card")
        self.setMinimumSize(180, 112)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)

        lay = QVBoxLayout(self)
        lay.setContentsMargins(SPACING_SM + 4, SPACING_SM, SPACING_SM + 4, SPACING_SM)
        lay.setSpacing(SPACING_XS)

        hdr = QHBoxLayout()
        hdr.setSpacing(SPACING_SM)
        self.title_label = QLabel(title)
        self.title_label.setProperty("class", "headline-sm")
        hdr.addWidget(self.title_label)
        hdr.addStretch(1)

        self.value_badge = QLabel("--")
        self.value_badge.setProperty("status", "neutral")
        hdr.addWidget(self.value_badge)
        lay.addLayout(hdr)

        self.plot = pg.PlotWidget()
        self.plot.setMinimumSize(180, 92)
        self.plot.setBackground(LIGHT_TOKENS["plot_bg"])
        self.plot.showGrid(x=True, y=True, alpha=0.35)
        self.plot.setMenuEnabled(False)
        self.plot.setMouseEnabled(x=True, y=False)
        self.plot.setLabel("left", y_label)
        self.plot.setLabel("bottom", x_label)

        for axis_name in ("bottom", "left"):
            ax = self.plot.getAxis(axis_name)
            ax.enableAutoSIPrefix(False)
            ax.setPen(pg.mkPen(LIGHT_TOKENS["outline"]))
            ax.setTextPen(pg.mkPen(LIGHT_TOKENS["plot_muted"]))

        lay.addWidget(self.plot, 1)


class TelemetryPlotsGrid(QWidget):
    """2x2 grid of 4 completely separated real-time plots (Speed, I_Total, V_bus, Effort)."""

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._paused = False
        self._active_algo = "foc"
        self._target_rpm_foc: Optional[int] = None

        self._t_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._rpm_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._target_rpm_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._itot_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._vbus_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._t_effort_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._effort_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._effort_ref_buf: deque[float] = deque(maxlen=PLOT_WINDOW)

        grid = QGridLayout(self)
        grid.setContentsMargins(0, SPACING_XS, 0, 0)
        grid.setSpacing(SPACING_SM + 4)

        # 1. Speed (RPM) - clean lines in legend + background soft fill curve
        self.speed_card = PlotCard("Tốc độ động cơ (RPM)", "RPM")
        spd_legend = self.speed_card.plot.addLegend(
            offset=(8, 6),
            brush=pg.mkBrush(255, 255, 255, 225),
            pen=pg.mkPen(LIGHT_TOKENS["outline_variant"]),
        )
        _ = spd_legend
        self.rpm_fill_curve = self.speed_card.plot.plot(
            pen=pg.mkPen(None),
            fillLevel=0.0,
            brush=pg.mkBrush(*_rgba_hex_fill(PLOT_COLORS["SPEED"], 20)),
        )
        self.rpm_curve = self.speed_card.plot.plot(
            pen=pg.mkPen(PLOT_COLORS["SPEED"], width=2.4),
            name="RPM thực",
        )
        self.target_rpm_curve = self.speed_card.plot.plot(
            pen=pg.mkPen(PLOT_COLORS["TARGET"], width=1.8, style=Qt.PenStyle.DashLine),
            name="RPM đặt",
        )

        # 2. Total Bus Current (A)
        self.itot_card = PlotCard("Dòng điện nguồn I_Total (A)", "Ampe (A)")
        self.itot_curve = self.itot_card.plot.plot(
            pen=pg.mkPen(PLOT_COLORS["ITOT"], width=2.2),
            fillLevel=0.0,
            brush=pg.mkBrush(*_rgba_hex_fill(PLOT_COLORS["ITOT"], 22)),
        )

        # 3. Bus Voltage (V)
        self.vbus_card = PlotCard("Điện áp nguồn Bus V_bus (V)", "Volt (V)")
        self.vbus_curve = self.vbus_card.plot.plot(
            pen=pg.mkPen(PLOT_COLORS["VBUS"], width=2.2),
            fillLevel=0.0,
            brush=pg.mkBrush(*_rgba_hex_fill(PLOT_COLORS["VBUS"], 18)),
        )

        # 4. Adaptive Single Effort Plot (Iq in FOC, Duty % in 6-Step)
        self.effort_card = PlotCard("Dòng mô-men Iq (A)", "Ampe (A)")
        self._effort_legend = self.effort_card.plot.addLegend(
            offset=(8, 6),
            brush=pg.mkBrush(255, 255, 255, 225),
            pen=pg.mkPen(LIGHT_TOKENS["outline_variant"]),
        )
        self.effort_fill_curve = self.effort_card.plot.plot(
            pen=pg.mkPen(None),
            fillLevel=0.0,
            brush=pg.mkBrush(*_rgba_hex_fill(PLOT_COLORS["IQ"], 20)),
        )
        self.effort_curve = self.effort_card.plot.plot(
            pen=pg.mkPen(PLOT_COLORS["IQ"], width=2.2),
            name="Iq thực",
        )
        self.effort_ref_curve = self.effort_card.plot.plot(
            pen=pg.mkPen(PLOT_COLORS["IQ_REF"], width=1.8, style=Qt.PenStyle.DashLine),
            name="Iq đặt",
        )

        self.plot_cards = (self.speed_card, self.itot_card, self.vbus_card, self.effort_card)
        grid.addWidget(self.speed_card, 0, 0)
        grid.addWidget(self.itot_card, 0, 1)
        grid.addWidget(self.vbus_card, 1, 0)
        grid.addWidget(self.effort_card, 1, 1)

    def set_paused(self, paused: bool) -> None:
        self._paused = paused

    def set_algorithm(self, algo: str) -> None:
        if algo not in ("step6", "foc") or algo == self._active_algo:
            return
        self._active_algo = algo
        self._t_effort_buf.clear()
        self._effort_buf.clear()
        self._effort_ref_buf.clear()
        self.effort_fill_curve.setData([], [])
        self.effort_curve.setData([], [])
        self.effort_ref_curve.setData([], [])

        if algo == "foc":
            self.effort_card.title_label.setText("Dòng mô-men Iq (A)")
            self.effort_card.plot.setLabel("left", "Ampe (A)")
            self.effort_curve.setPen(pg.mkPen(PLOT_COLORS["IQ"], width=2.2))
            self.effort_fill_curve.setBrush(pg.mkBrush(*_rgba_hex_fill(PLOT_COLORS["IQ"], 20)))
            self.effort_ref_curve.setVisible(True)
            self._effort_legend.clear()
            self._effort_legend.addItem(self.effort_curve, "Iq thực")
            self._effort_legend.addItem(self.effort_ref_curve, "Iq đặt")
            self._effort_legend.setVisible(True)
        else:
            self.effort_card.title_label.setText("Mức điều chế Duty (%)")
            self.effort_card.plot.setLabel("left", "Duty (%)")
            self.effort_curve.setPen(pg.mkPen(PLOT_COLORS["DUTY"], width=2.2))
            self.effort_fill_curve.setBrush(pg.mkBrush(*_rgba_hex_fill(PLOT_COLORS["DUTY"], 22)))
            self.effort_ref_curve.setVisible(False)
            self._effort_legend.setVisible(False)

    def set_target_rpm_hint(self, target_rpm: Optional[int]) -> None:
        self._target_rpm_foc = target_rpm

    def clear_plots(self) -> None:
        self._t_buf.clear()
        self._rpm_buf.clear()
        self._target_rpm_buf.clear()
        self._itot_buf.clear()
        self._vbus_buf.clear()
        self._t_effort_buf.clear()
        self._effort_buf.clear()
        self._effort_ref_buf.clear()
        for curve in (
            self.rpm_fill_curve,
            self.rpm_curve,
            self.target_rpm_curve,
            self.itot_curve,
            self.vbus_curve,
            self.effort_fill_curve,
            self.effort_curve,
            self.effort_ref_curve,
        ):
            curve.setData([], [])
        for card in self.plot_cards:
            card.value_badge.setText("--")

    def push_sample(
        self,
        tel: TelemetryFrame,
        sl: Optional[SensorlessFrame],
        foc: Optional[FocFrame],
    ) -> None:
        if self._paused:
            return

        t_s = tel.t_ms / 1000.0
        if self._t_buf and t_s < self._t_buf[-1]:
            self.clear_plots()

        itot_a = tel.i_total_ma / 1000.0
        vbus_v = tel.v_bus_mv / 1000.0

        if self._active_algo == "step6" and sl is not None:
            rpm = float(sl.rpm)
            tgt = float(sl.target_rpm if sl.pi_mode else 0)
            effort = sl.duty_pm / 10.0
            effort_ref = 0.0
            self.effort_card.value_badge.setText(f"{effort:.1f} %")
        elif foc is not None:
            rpm = float(foc.rpm)
            tgt = float(self._target_rpm_foc or 0)
            effort = foc.iq_ma / 1000.0
            effort_ref = foc.iq_ref_ma / 1000.0
            self.effort_card.value_badge.setText(f"{effort:+.2f} A")
        else:
            rpm = 0.0
            tgt = 0.0
            effort = 0.0
            effort_ref = 0.0

        self.speed_card.value_badge.setText(f"{int(round(rpm)):,} RPM")
        self.itot_card.value_badge.setText(f"{itot_a:.2f} A")
        self.vbus_card.value_badge.setText(f"{vbus_v:.2f} V")

        self._t_buf.append(t_s)
        self._rpm_buf.append(rpm)
        self._target_rpm_buf.append(tgt)
        self._itot_buf.append(itot_a)
        self._vbus_buf.append(vbus_v)
        self._t_effort_buf.append(t_s)
        self._effort_buf.append(effort)
        self._effort_ref_buf.append(effort_ref)

        t_list = list(self._t_buf)
        rpm_list = list(self._rpm_buf)
        tgt_list = list(self._target_rpm_buf)
        itot_list = list(self._itot_buf)
        vbus_list = list(self._vbus_buf)
        t_eff_list = list(self._t_effort_buf)
        eff_list = list(self._effort_buf)
        eff_ref_list = list(self._effort_ref_buf)

        self.rpm_fill_curve.setData(t_list, rpm_list)
        self.rpm_curve.setData(t_list, rpm_list)
        if any(v > 0.0 for v in tgt_list):
            self.target_rpm_curve.setVisible(True)
            self.target_rpm_curve.setData(t_list, tgt_list)
            apply_clean_yrange(self.speed_card.plot, rpm_list + tgt_list, min_span=500.0, floor_zero=True)
        else:
            self.target_rpm_curve.setVisible(False)
            apply_clean_yrange(self.speed_card.plot, rpm_list, min_span=500.0, floor_zero=True)

        self.itot_curve.setData(t_list, itot_list)
        apply_clean_yrange(self.itot_card.plot, itot_list, min_span=0.6, floor_zero=True)

        self.vbus_curve.setData(t_list, vbus_list)
        apply_clean_yrange(self.vbus_card.plot, vbus_list, min_span=0.6, floor_zero=False)

        self.effort_fill_curve.setData(t_eff_list, eff_list)
        self.effort_curve.setData(t_eff_list, eff_list)
        if self._active_algo == "foc":
            self.effort_ref_curve.setData(t_eff_list, eff_ref_list)
            apply_clean_yrange(self.effort_card.plot, eff_list + eff_ref_list, min_span=0.8, floor_zero=False)
        else:
            apply_clean_yrange(self.effort_card.plot, eff_list, min_span=10.0, floor_zero=True)


class ScopePlotsGrid(QWidget):
    """2x2 grid of 4 separated 16 kHz Scope plots (Iu, Iv, Iw, FFT Spectrum)."""

    capture_requested = pyqtSignal(int, int, int)  # decim, trig, avg
    stat_requested = pyqtSignal()
    dump_requested = pyqtSignal()
    sample_get_requested = pyqtSignal(int)         # idx for missing-sample auto-repair
    perf_requested = pyqtSignal()

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.samples: list[ScopeSample] = []
        self._samples_by_idx: dict[int, ScopeSample] = {}
        self._expected_count = 512
        self._avg_cycles = 1
        self._repair_active = False
        self._repair_rounds = 0
        self._fs_hz = 16000.0
        self._poll_ticks = 0
        self._poll_timer = QTimer(self)
        self._poll_timer.setInterval(80)
        self._poll_timer.timeout.connect(self._on_poll_tick)

        self._repair_timer = QTimer(self)
        self._repair_timer.setSingleShot(True)
        self._repair_timer.setInterval(200)
        self._repair_timer.timeout.connect(self._on_repair_timeout)

        root = QVBoxLayout(self)
        root.setContentsMargins(0, SPACING_XS, 0, 0)
        root.setSpacing(SPACING_SM + 4)

        # Compact control bar (fits cleanly inside 860px width without horizontal overflow)
        bar = QFrame()
        bar.setProperty("class", "card")
        b_lay = QHBoxLayout(bar)
        b_lay.setContentsMargins(SPACING_SM + 4, SPACING_SM, SPACING_SM + 4, SPACING_SM)
        b_lay.setSpacing(SPACING_XS + 2)

        self.decim_combo = QComboBox()
        self.decim_combo.addItem("16 kHz (32ms)", 1)
        self.decim_combo.addItem("8 kHz (64ms)", 2)
        self.decim_combo.addItem("4 kHz (128ms)", 4)
        self.decim_combo.setFixedWidth(104)
        b_lay.addWidget(self.decim_combo)

        self.trig_combo = QComboBox()
        self.trig_combo.addItem("Theta = 0", SCOPE_TRIG_THETA0)
        self.trig_combo.addItem("Tức thì", SCOPE_TRIG_IMMED)
        self.trig_combo.addItem("Bước nhảy", SCOPE_TRIG_STEP)
        self.trig_combo.setFixedWidth(94)
        b_lay.addWidget(self.trig_combo)

        self.avg_combo = QComboBox()
        self.avg_combo.addItem("1x Raw", 1)
        self.avg_combo.addItem("2x Avg", 2)
        self.avg_combo.addItem("4x Avg", 4)
        self.avg_combo.addItem("8x Avg", 8)
        self.avg_combo.setFixedWidth(78)
        self.avg_combo.setToolTip("Trung bình đồng pha THETA0 để giảm nhiễu khi chạy không tải (+6..9 dB SNR)")
        self.avg_combo.currentIndexChanged.connect(self._on_avg_changed)
        b_lay.addWidget(self.avg_combo)

        self.capture_btn = QPushButton("Chụp 16 kHz")
        self.capture_btn.setProperty("class", "primary")
        self.capture_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.capture_btn.clicked.connect(self.request_capture)
        b_lay.addWidget(self.capture_btn)

        self.status_badge = QLabel("IDLE")
        self.status_badge.setProperty("status", "neutral")
        b_lay.addWidget(self.status_badge)

        b_lay.addStretch(1)

        self.perf_badge = QLabel("ISR: -- us")
        self.perf_badge.setProperty("status", "neutral")
        self.perf_badge.setToolTip("Thời gian xử lý ngắt FOC 16 kHz (DWT->CYCCNT) và số lần tràn nhịp (OVR)")
        b_lay.addWidget(self.perf_badge)

        self.thd_badge = QLabel("THD: --% | f1: -- Hz | H5/H7: --/--")
        self.thd_badge.setProperty("class", "mono")
        b_lay.addWidget(self.thd_badge)

        root.addWidget(bar)

        # 4 Separated Scope Plots (Iu, Iv, Iw, FFT)
        grid = QGridLayout()
        grid.setSpacing(SPACING_SM + 4)

        self.iu_card = PlotCard("Dòng pha U - Iu (A)", "Ampe (A)", "Thời gian (ms)")
        self.iu_curve = self.iu_card.plot.plot(pen=pg.mkPen(PLOT_COLORS["PHASE_U"], width=2.0))

        self.iv_card = PlotCard("Dòng pha V - Iv (A)", "Ampe (A)", "Thời gian (ms)")
        self.iv_curve = self.iv_card.plot.plot(pen=pg.mkPen(PLOT_COLORS["PHASE_V"], width=2.0))

        self.iw_card = PlotCard("Dòng pha W - Iw (A)", "Ampe (A)", "Thời gian (ms)")
        self.iw_curve = self.iw_card.plot.plot(pen=pg.mkPen(PLOT_COLORS["PHASE_W"], width=2.0))

        self.fft_card = PlotCard("Phổ FFT dòng pha Iu (0 - 4 kHz)", "Biên độ (A)", "Tần số (kHz)")
        self.fft_curve = self.fft_card.plot.plot(
            pen=pg.mkPen(PLOT_COLORS["FFT"], width=2.2),
            fillLevel=0.0,
            brush=pg.mkBrush(*_rgba_hex_fill(PLOT_COLORS["FFT"], 24)),
        )

        self.plot_cards = (self.iu_card, self.iv_card, self.iw_card, self.fft_card)
        grid.addWidget(self.iu_card, 0, 0)
        grid.addWidget(self.iv_card, 0, 1)
        grid.addWidget(self.iw_card, 1, 0)
        grid.addWidget(self.fft_card, 1, 1)

        root.addLayout(grid, 1)

    def stop_polling(self) -> None:
        self._poll_timer.stop()
        self._repair_timer.stop()
        self._repair_active = False

    def _on_avg_changed(self) -> None:
        avg = int(self.avg_combo.currentData() or 1)
        if avg > 1:
            idx = self.trig_combo.findData(SCOPE_TRIG_THETA0)
            if idx >= 0:
                self.trig_combo.setCurrentIndex(idx)

    def request_capture(self) -> None:
        decim = int(self.decim_combo.currentData())
        avg = int(self.avg_combo.currentData() or 1)
        if avg > 1:
            idx = self.trig_combo.findData(SCOPE_TRIG_THETA0)
            if idx >= 0:
                self.trig_combo.setCurrentIndex(idx)
        trig = int(self.trig_combo.currentData())
        self._fs_hz = 16000.0 / float(max(1, decim))
        self._avg_cycles = avg
        self._expected_count = 512
        self._repair_active = False
        self._repair_rounds = 0
        self._repair_timer.stop()
        self.samples.clear()
        self._samples_by_idx.clear()
        self._poll_ticks = 0
        set_status_badge(self.status_badge, f"Đang chụp ({avg}x)...", "warning")
        self.capture_requested.emit(decim, trig, avg)
        self.stat_requested.emit()
        self._poll_timer.start()

    def _on_poll_tick(self) -> None:
        self._poll_ticks += 1
        max_ticks = 35 + 15 * max(0, self._avg_cycles - 1)
        if self._poll_ticks > max_ticks:
            self._poll_timer.stop()
            set_status_badge(self.status_badge, "Timeout", "warning")
            return
        self.stat_requested.emit()

    def update_stat(self, extra: list[str]) -> None:
        if len(extra) < 4:
            return
        try:
            state = int(extra[0])
            count = int(extra[1])
            fs_hz = int(extra[3])
            avg = int(extra[4]) if len(extra) >= 5 else self._avg_cycles
        except ValueError:
            return
        if fs_hz > 0:
            self._fs_hz = float(fs_hz)
        if avg in (1, 2, 4, 8):
            self._avg_cycles = avg
        if state == 3:
            self._poll_timer.stop()
            self._expected_count = max(1, count)
            set_status_badge(self.status_badge, f"Tải {count} mẫu...", "warning")
            self.samples.clear()
            self._samples_by_idx.clear()
            self.dump_requested.emit()
        elif state in (1, 2):
            set_status_badge(self.status_badge, f"Ghi {count}/512 ({self._avg_cycles}x)", "warning")

    def update_perf(self, extra: list[str]) -> None:
        if len(extra) < 3:
            return
        try:
            last_us = int(extra[0]) / 10.0
            max_us = int(extra[1]) / 10.0
            ovr = int(extra[2])
        except ValueError:
            return
        status = "danger" if ovr > 0 else "success"
        set_status_badge(self.perf_badge, f"ISR: {last_us:.1f}/{max_us:.1f}us | OVR:{ovr}", status)

    def on_sample(self, samp: ScopeSample) -> None:
        if samp.idx == 0 and not self._repair_active:
            self._samples_by_idx.clear()
        self._samples_by_idx[samp.idx] = samp
        if self._repair_active and len(self._samples_by_idx) >= self._expected_count:
            self._repair_timer.stop()
            self._repair_active = False
            self._finalize_plot()

    def on_dump_done(self, expected_count: int = 512) -> None:
        self._poll_timer.stop()
        if expected_count > 0:
            self._expected_count = expected_count
        if not self._samples_by_idx:
            self.samples.clear()
            set_status_badge(self.status_badge, "Trống", "neutral")
            return
        missing = [i for i in range(self._expected_count) if i not in self._samples_by_idx]
        if missing and len(missing) <= 32 and self._repair_rounds < 2:
            self._repair_rounds += 1
            self._repair_active = True
            set_status_badge(self.status_badge, f"Bù {len(missing)} mẫu...", "warning")
            for idx in missing:
                self.sample_get_requested.emit(idx)
            self._repair_timer.start()
            return
        self._finalize_plot()

    def _on_repair_timeout(self) -> None:
        if not self._repair_active:
            return
        self._repair_active = False
        self._finalize_plot()

    def _finalize_plot(self) -> None:
        self.samples = [self._samples_by_idx[k] for k in sorted(self._samples_by_idx.keys())]
        if not self.samples:
            set_status_badge(self.status_badge, "Trống", "neutral")
            return

        dt_ms = 1000.0 / max(1.0, self._fs_hz)
        t_ms = np.array([s.idx * dt_ms for s in self.samples], dtype=float)
        iu = np.array([s.iu_ma * 0.001 for s in self.samples], dtype=float)
        iv = np.array([s.iv_ma * 0.001 for s in self.samples], dtype=float)
        iw = np.array([s.iw_ma * 0.001 for s in self.samples], dtype=float)

        self.iu_curve.setData(t_ms, iu)
        self.iv_curve.setData(t_ms, iv)
        self.iw_curve.setData(t_ms, iw)

        self.iu_card.value_badge.setText(f"Peak {float(np.max(np.abs(iu))):.2f} A")
        self.iv_card.value_badge.setText(f"Peak {float(np.max(np.abs(iv))):.2f} A")
        self.iw_card.value_badge.setText(f"Peak {float(np.max(np.abs(iw))):.2f} A")

        f_khz, mag, f1_hz, thd_pct, h5_pct, h7_pct = compute_scope_fft_thd(iu, self._fs_hz)
        mask = f_khz <= 4.0
        self.fft_curve.setData(f_khz[mask], mag[mask])
        self.fft_card.value_badge.setText(f"THD {thd_pct:.1f}%")
        self.thd_badge.setText(
            f"THD: {thd_pct:.2f}% | f1: {f1_hz:.0f} Hz | H5/H7: {h5_pct:.1f}/{h7_pct:.1f}%"
        )
        got = len(self.samples)
        exp = self._expected_count
        avg_tag = f", {self._avg_cycles}x" if self._avg_cycles > 1 else ""
        if got >= exp:
            set_status_badge(
                self.status_badge,
                f"Xong ({got}/{exp} @ {int(self._fs_hz)} Hz{avg_tag})",
                "success",
            )
        else:
            set_status_badge(
                self.status_badge,
                f"Thiếu ({got}/{exp} @ {int(self._fs_hz)} Hz{avg_tag})",
                "warning",
            )
        self.perf_requested.emit()

    def on_error(self, tag: str) -> None:
        self._poll_timer.stop()
        self._repair_timer.stop()
        self._repair_active = False
        set_status_badge(self.status_badge, f"Lỗi: {tag}", "warning")
