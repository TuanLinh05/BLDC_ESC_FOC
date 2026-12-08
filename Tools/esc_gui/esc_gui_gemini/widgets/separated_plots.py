"""Separated single-quantity Plots (clean typographic headers, zero pill clutter)."""
from __future__ import annotations

from collections import deque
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
from esc_gui.widgets.separated_plots import apply_clean_yrange, compute_scope_fft_thd
from esc_gui_gemini.theme import PLOT_COLORS, SPACING_SM, SPACING_XS, TOKENS, set_status_badge

pg.setConfigOptions(antialias=True)

PLOT_WINDOW = 250


def _rgba_hex_fill(hex_color: str, alpha: int = 16) -> tuple[int, int, int, int]:
    h = hex_color.lstrip("#")
    return (int(h[0:2], 16), int(h[2:4], 16), int(h[4:6], 16), alpha)


class GeminiPlotFrame(QFrame):
    """Minimal gallery-white plot box with crisp typographic title + plain numeric readout."""

    def __init__(
        self,
        title: str,
        y_label: str,
        x_label: str = "Thời gian (s)",
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.setProperty("role", "plotFrame")
        self.setMinimumSize(180, 112)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)

        lay = QVBoxLayout(self)
        lay.setContentsMargins(SPACING_SM + 4, SPACING_SM, SPACING_SM + 4, SPACING_SM)
        lay.setSpacing(SPACING_XS)

        hdr = QHBoxLayout()
        hdr.setSpacing(SPACING_SM)
        self.title_label = QLabel(title)
        self.title_label.setProperty("role", "heading")
        hdr.addWidget(self.title_label)
        hdr.addStretch(1)

        # Plain typographic readout (no decorative capsule around numeric metrics)
        self.value_label = QLabel("--")
        self.value_label.setProperty("role", "mono")
        hdr.addWidget(self.value_label)
        lay.addLayout(hdr)

        self.plot = pg.PlotWidget()
        self.plot.setMinimumSize(180, 92)
        self.plot.setBackground(TOKENS["plot_bg"])
        self.plot.showGrid(x=True, y=True, alpha=0.35)
        self.plot.setMenuEnabled(False)
        self.plot.setMouseEnabled(x=True, y=False)
        self.plot.setLabel("left", y_label)
        self.plot.setLabel("bottom", x_label)

        for axis_name in ("bottom", "left"):
            ax = self.plot.getAxis(axis_name)
            ax.enableAutoSIPrefix(False)
            ax.setPen(pg.mkPen(TOKENS["border_strong"]))
            ax.setTextPen(pg.mkPen(TOKENS["plot_muted"]))

        lay.addWidget(self.plot, 1)


class TelemetryPlotsGrid(QWidget):
    """2x2 grid of 4 completely separated 20 Hz plots."""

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

        # 1. Speed
        self.speed_card = GeminiPlotFrame("Tốc độ động cơ (RPM)", "RPM")
        self.speed_card.plot.addLegend(
            offset=(8, 6),
            brush=pg.mkBrush(255, 255, 255, 230),
            pen=pg.mkPen(TOKENS["border"]),
        )
        self.rpm_fill = self.speed_card.plot.plot(
            pen=pg.mkPen(None),
            fillLevel=0.0,
            brush=pg.mkBrush(*_rgba_hex_fill(PLOT_COLORS["SPEED"], 14)),
        )
        self.rpm_curve = self.speed_card.plot.plot(
            pen=pg.mkPen(PLOT_COLORS["SPEED"], width=2.2),
            name="RPM thực",
        )
        self.target_rpm_curve = self.speed_card.plot.plot(
            pen=pg.mkPen(PLOT_COLORS["TARGET"], width=1.6, style=Qt.PenStyle.DashLine),
            name="RPM đặt",
        )

        # 2. Bus Current
        self.itot_card = GeminiPlotFrame("Dòng nguồn tổng I_Total (A)", "Ampe (A)")
        self.itot_curve = self.itot_card.plot.plot(
            pen=pg.mkPen(PLOT_COLORS["ITOT"], width=2.1),
            fillLevel=0.0,
            brush=pg.mkBrush(*_rgba_hex_fill(PLOT_COLORS["ITOT"], 14)),
        )

        # 3. Bus Voltage
        self.vbus_card = GeminiPlotFrame("Điện áp nguồn Bus V_bus (V)", "Volt (V)")
        self.vbus_curve = self.vbus_card.plot.plot(
            pen=pg.mkPen(PLOT_COLORS["VBUS"], width=2.1),
            fillLevel=0.0,
            brush=pg.mkBrush(*_rgba_hex_fill(PLOT_COLORS["VBUS"], 14)),
        )

        # 4. Control Effort (Iq in FOC / Duty % in 6-Step)
        self.effort_card = GeminiPlotFrame("Dòng mô-men Iq (A)", "Ampe (A)")
        self._effort_legend = self.effort_card.plot.addLegend(
            offset=(8, 6),
            brush=pg.mkBrush(255, 255, 255, 230),
            pen=pg.mkPen(TOKENS["border"]),
        )
        self.effort_fill = self.effort_card.plot.plot(
            pen=pg.mkPen(None),
            fillLevel=0.0,
            brush=pg.mkBrush(*_rgba_hex_fill(PLOT_COLORS["IQ"], 14)),
        )
        self.effort_curve = self.effort_card.plot.plot(
            pen=pg.mkPen(PLOT_COLORS["IQ"], width=2.1),
            name="Iq thực",
        )
        self.effort_ref_curve = self.effort_card.plot.plot(
            pen=pg.mkPen(PLOT_COLORS["IQ_REF"], width=1.6, style=Qt.PenStyle.DashLine),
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
        self.effort_fill.setData([], [])
        self.effort_curve.setData([], [])
        self.effort_ref_curve.setData([], [])

        if algo == "foc":
            self.effort_card.title_label.setText("Dòng mô-men Iq (A)")
            self.effort_card.plot.setLabel("left", "Ampe (A)")
            self.effort_curve.setPen(pg.mkPen(PLOT_COLORS["IQ"], width=2.1))
            self.effort_fill.setBrush(pg.mkBrush(*_rgba_hex_fill(PLOT_COLORS["IQ"], 14)))
            self.effort_ref_curve.setVisible(True)
            self._effort_legend.clear()
            self._effort_legend.addItem(self.effort_curve, "Iq thực")
            self._effort_legend.addItem(self.effort_ref_curve, "Iq đặt")
            self._effort_legend.setVisible(True)
        else:
            self.effort_card.title_label.setText("Mức điều chế Duty (%)")
            self.effort_card.plot.setLabel("left", "Duty (%)")
            self.effort_curve.setPen(pg.mkPen(PLOT_COLORS["DUTY"], width=2.1))
            self.effort_fill.setBrush(pg.mkBrush(*_rgba_hex_fill(PLOT_COLORS["DUTY"], 14)))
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
            self.rpm_fill,
            self.rpm_curve,
            self.target_rpm_curve,
            self.itot_curve,
            self.vbus_curve,
            self.effort_fill,
            self.effort_curve,
            self.effort_ref_curve,
        ):
            curve.setData([], [])
        for card in self.plot_cards:
            card.value_label.setText("--")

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
            self.effort_card.value_label.setText(f"{effort:.1f} %")
        elif foc is not None:
            rpm = float(foc.rpm)
            tgt = float(self._target_rpm_foc or 0)
            effort = foc.iq_ma / 1000.0
            effort_ref = foc.iq_ref_ma / 1000.0
            self.effort_card.value_label.setText(f"{effort:+.2f} A")
        else:
            rpm = 0.0
            tgt = 0.0
            effort = 0.0
            effort_ref = 0.0

        self.speed_card.value_label.setText(f"{int(round(rpm)):,} RPM")
        self.itot_card.value_label.setText(f"{itot_a:.2f} A")
        self.vbus_card.value_label.setText(f"{vbus_v:.2f} V")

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

        self.rpm_fill.setData(t_list, rpm_list)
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

        self.effort_fill.setData(t_eff_list, eff_list)
        self.effort_curve.setData(t_eff_list, eff_list)
        if self._active_algo == "foc":
            self.effort_ref_curve.setData(t_eff_list, eff_ref_list)
            apply_clean_yrange(self.effort_card.plot, eff_list + eff_ref_list, min_span=0.8, floor_zero=False)
        else:
            apply_clean_yrange(self.effort_card.plot, eff_list, min_span=10.0, floor_zero=True)


class ScopePlotsGrid(QWidget):
    """2x2 grid of 4 separated 16 kHz Scope plots (Iu, Iv, Iw, FFT Spectrum)."""

    capture_requested = pyqtSignal(int, int)
    stat_requested = pyqtSignal()
    dump_requested = pyqtSignal()

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.samples: list[ScopeSample] = []
        self._fs_hz = 16000.0
        self._poll_ticks = 0
        self._poll_timer = QTimer(self)
        self._poll_timer.setInterval(80)
        self._poll_timer.timeout.connect(self._on_poll_tick)

        root = QVBoxLayout(self)
        root.setContentsMargins(0, SPACING_XS, 0, 0)
        root.setSpacing(SPACING_SM + 4)

        bar_frame = QFrame()
        bar_frame.setProperty("role", "kpiBar")
        bar = QHBoxLayout(bar_frame)
        bar.setContentsMargins(SPACING_SM + 4, SPACING_SM, SPACING_SM + 4, SPACING_SM)
        bar.setSpacing(SPACING_SM)

        self.decim_combo = QComboBox()
        self.decim_combo.addItem("16 kHz (32ms)", 1)
        self.decim_combo.addItem("8 kHz (64ms)", 2)
        self.decim_combo.addItem("4 kHz (128ms)", 4)
        self.decim_combo.setFixedWidth(116)
        bar.addWidget(self.decim_combo)

        self.trig_combo = QComboBox()
        self.trig_combo.addItem("Theta = 0", SCOPE_TRIG_THETA0)
        self.trig_combo.addItem("Tức thì", SCOPE_TRIG_IMMED)
        self.trig_combo.addItem("Bước nhảy", SCOPE_TRIG_STEP)
        self.trig_combo.setFixedWidth(108)
        bar.addWidget(self.trig_combo)

        self.capture_btn = QPushButton("Chụp sóng 16 kHz")
        self.capture_btn.setProperty("role", "primary")
        self.capture_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.capture_btn.clicked.connect(self.request_capture)
        bar.addWidget(self.capture_btn)

        self.status_badge = QLabel("IDLE")
        self.status_badge.setProperty("status", "neutral")
        bar.addWidget(self.status_badge)

        bar.addStretch(1)

        self.thd_label = QLabel("THD: --% | f1: -- Hz | H5/H7: --/--")
        self.thd_label.setProperty("role", "mono")
        bar.addWidget(self.thd_label)

        root.addWidget(bar_frame)

        grid = QGridLayout()
        grid.setSpacing(SPACING_SM + 4)

        self.iu_card = GeminiPlotFrame("Dòng pha U - Iu (A)", "Ampe (A)", "Thời gian (ms)")
        self.iu_curve = self.iu_card.plot.plot(pen=pg.mkPen(PLOT_COLORS["PHASE_U"], width=2.0))

        self.iv_card = GeminiPlotFrame("Dòng pha V - Iv (A)", "Ampe (A)", "Thời gian (ms)")
        self.iv_curve = self.iv_card.plot.plot(pen=pg.mkPen(PLOT_COLORS["PHASE_V"], width=2.0))

        self.iw_card = GeminiPlotFrame("Dòng pha W - Iw (A)", "Ampe (A)", "Thời gian (ms)")
        self.iw_curve = self.iw_card.plot.plot(pen=pg.mkPen(PLOT_COLORS["PHASE_W"], width=2.0))

        self.fft_card = GeminiPlotFrame("Phổ FFT dòng pha Iu (0 - 4 kHz)", "Biên độ (A)", "Tần số (kHz)")
        self.fft_curve = self.fft_card.plot.plot(
            pen=pg.mkPen(PLOT_COLORS["FFT"], width=2.1),
            fillLevel=0.0,
            brush=pg.mkBrush(*_rgba_hex_fill(PLOT_COLORS["FFT"], 16)),
        )

        self.plot_cards = (self.iu_card, self.iv_card, self.iw_card, self.fft_card)
        grid.addWidget(self.iu_card, 0, 0)
        grid.addWidget(self.iv_card, 0, 1)
        grid.addWidget(self.iw_card, 1, 0)
        grid.addWidget(self.fft_card, 1, 1)

        root.addLayout(grid, 1)

    def stop_polling(self) -> None:
        self._poll_timer.stop()

    def request_capture(self) -> None:
        decim = int(self.decim_combo.currentData())
        trig = int(self.trig_combo.currentData())
        self._fs_hz = 16000.0 / float(max(1, decim))
        self.samples.clear()
        self._poll_ticks = 0
        set_status_badge(self.status_badge, "Đang chụp...", "warning")
        self.capture_requested.emit(decim, trig)
        self.stat_requested.emit()
        self._poll_timer.start()

    def _on_poll_tick(self) -> None:
        self._poll_ticks += 1
        if self._poll_ticks > 35:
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
        except ValueError:
            return
        if fs_hz > 0:
            self._fs_hz = float(fs_hz)
        if state == 3:
            self._poll_timer.stop()
            set_status_badge(self.status_badge, f"Tải {count} mẫu...", "warning")
            self.samples.clear()
            self.dump_requested.emit()
        elif state in (1, 2):
            set_status_badge(self.status_badge, f"Ghi {count}/512", "warning")

    def on_sample(self, samp: ScopeSample) -> None:
        if samp.idx == 0:
            self.samples.clear()
        self.samples.append(samp)

    def on_dump_done(self) -> None:
        self._poll_timer.stop()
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

        self.iu_card.value_label.setText(f"Peak {float(np.max(np.abs(iu))):.2f} A")
        self.iv_card.value_label.setText(f"Peak {float(np.max(np.abs(iv))):.2f} A")
        self.iw_card.value_label.setText(f"Peak {float(np.max(np.abs(iw))):.2f} A")

        f_khz, mag, f1_hz, thd_pct, h5_pct, h7_pct = compute_scope_fft_thd(iu, self._fs_hz)
        mask = f_khz <= 4.0
        self.fft_curve.setData(f_khz[mask], mag[mask])
        self.fft_card.value_label.setText(f"THD {thd_pct:.1f}%")
        self.thd_label.setText(f"THD: {thd_pct:.2f}% | f1: {f1_hz:.0f} Hz | H5/H7: {h5_pct:.1f}/{h7_pct:.1f}%")
        set_status_badge(self.status_badge, f"Xong ({len(self.samples)} @ {int(self._fs_hz)} Hz)", "success")

    def on_error(self, tag: str) -> None:
        self._poll_timer.stop()
        set_status_badge(self.status_badge, f"Lỗi: {tag}", "warning")
