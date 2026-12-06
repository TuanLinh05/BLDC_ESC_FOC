"""Tab 4 — Stage 5: Sensorless 6-Step BEMF Control & Live Tuning (A2212 1000KV)."""
from __future__ import annotations

from collections import deque
from typing import Optional

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import (
    QButtonGroup,
    QComboBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QRadioButton,
    QSlider,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)
import pyqtgraph as pg

from esc_gui.protocol import (
    ESC_MODE_SENSORLESS,
    SL_STATE_ALIGN,
    SL_STATE_CLOSED,
    SL_STATE_IDLE,
    SL_STATE_NAMES,
    SL_STATE_RAMP,
    SensorlessFrame,
    TelemetryFrame,
)
from esc_gui.theme import (
    LIGHT_TOKENS,
    PLOT_COLORS,
    SPACING_MD,
    SPACING_SM,
    SPACING_XS,
    repolish,
)

PLOT_WINDOW = 250  # ~12.5 s at 20 Hz


class TabSensorless(QWidget):
    sl_start_duty_requested = pyqtSignal(int, int)  # duty_pm, dir
    sl_start_rpm_requested = pyqtSignal(int, int)   # target_rpm, dir
    sl_cfg_requested = pyqtSignal(int, int, int, int, int, int, int, int, int)
    sl_pi_requested = pyqtSignal(int, int)          # kp_milli, ki_milli
    stop_requested = pyqtSignal()

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._running = False
        self._t_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._rpm_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._target_rpm_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._duty_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._tstep_ms_buf: deque[float] = deque(maxlen=PLOT_WINDOW)

        root = QVBoxLayout(self)
        root.setContentsMargins(SPACING_MD, SPACING_MD, SPACING_MD, SPACING_MD)
        root.setSpacing(SPACING_MD)

        # Row 1: Sensorless State & Live KPI Banner
        kpi_card = QFrame()
        kpi_card.setProperty("class", "card")
        kpi_lay = QHBoxLayout(kpi_card)
        kpi_lay.setContentsMargins(SPACING_MD, SPACING_SM, SPACING_MD, SPACING_SM)
        kpi_lay.setSpacing(SPACING_MD)

        self.state_badge = QLabel("SL: IDLE")
        self.state_badge.setProperty("status", "neutral")
        kpi_lay.addWidget(self.state_badge)

        self.rpm_label = QLabel("RPM: 0")
        self.rpm_label.setProperty("class", "headline-sm")
        kpi_lay.addWidget(self.rpm_label)

        self.erpm_label = QLabel("eRPM: 0")
        self.erpm_label.setProperty("class", "mono")
        kpi_lay.addWidget(self.erpm_label)

        self.tstep_label = QLabel("t_step: -- µs")
        self.tstep_label.setProperty("class", "mono")
        kpi_lay.addWidget(self.tstep_label)

        self.duty_live_label = QLabel("Duty thực: 0.0%")
        self.duty_live_label.setProperty("class", "mono")
        kpi_lay.addWidget(self.duty_live_label)

        kpi_lay.addStretch(1)

        self.zcd_lock_badge = QLabel("ZCD Lock: 0 | Miss: 0")
        self.zcd_lock_badge.setProperty("status", "neutral")
        kpi_lay.addWidget(self.zcd_lock_badge)

        root.addWidget(kpi_card)

        # Row 2: Drive Controls (Left) + A2212 1000KV Tuning (Right)
        mid_row = QHBoxLayout()
        mid_row.setSpacing(SPACING_MD)

        # Left card: Throttle / Speed PI Drive Control
        drive_card = QFrame()
        drive_card.setProperty("class", "card")
        d_lay = QVBoxLayout(drive_card)
        d_lay.setContentsMargins(SPACING_MD, SPACING_SM, SPACING_MD, SPACING_SM)
        d_lay.setSpacing(SPACING_SM)

        d_hdr = QLabel("Điều khiển Sensorless 6-Step BEMF (TIM1 20 kHz + TIM2 1 µs)")
        d_hdr.setProperty("class", "headline-sm")
        d_lay.addWidget(d_hdr)

        d_hint = QLabel(
            "Dành cho A2212 1000KV (12N14P, 7 cặp cực). Tháo cánh quạt khi thử lần đầu; "
            "bắt đầu ở Duty 15–20% (ALIGN 250 ms → RAMP → CLOSED_LOOP tự động)."
        )
        d_hint.setProperty("class", "muted")
        d_hint.setWordWrap(True)
        d_lay.addWidget(d_hint)

        mode_row = QHBoxLayout()
        mode_row.setSpacing(SPACING_MD)
        self.mode_group = QButtonGroup(self)
        self.mode_duty_radio = QRadioButton("Ga trực tiếp (Duty Throttle %)")
        self.mode_pi_radio = QRadioButton("Ổn tốc vòng kín (Speed PI RPM)")
        self.mode_duty_radio.setChecked(True)
        self.mode_group.addButton(self.mode_duty_radio)
        self.mode_group.addButton(self.mode_pi_radio)
        self.mode_duty_radio.toggled.connect(self._sync_mode_widgets)
        mode_row.addWidget(self.mode_duty_radio)
        mode_row.addWidget(self.mode_pi_radio)
        mode_row.addStretch(1)
        d_lay.addLayout(mode_row)

        ctrl_grid = QGridLayout()
        ctrl_grid.setSpacing(SPACING_SM)

        # Duty slider (80..600 permille = 8.0%..60.0%)
        self.duty_slider = QSlider(Qt.Orientation.Horizontal)
        self.duty_slider.setRange(80, 600)
        self.duty_slider.setSingleStep(10)
        self.duty_slider.setValue(160)
        self.duty_val_lbl = QLabel("16.0 % (160 ‰)")
        self.duty_val_lbl.setProperty("class", "mono")
        self.duty_val_lbl.setMinimumWidth(115)
        self.duty_slider.valueChanged.connect(self._on_duty_slider_changed)
        self.duty_slider.sliderReleased.connect(self._on_live_throttle_update)

        duty_box = QHBoxLayout()
        duty_box.addWidget(self.duty_slider, 1)
        duty_box.addWidget(self.duty_val_lbl)

        self.target_rpm_spin = QSpinBox()
        self.target_rpm_spin.setRange(800, 10000)
        self.target_rpm_spin.setSingleStep(100)
        self.target_rpm_spin.setValue(2500)
        self.target_rpm_spin.setSuffix(" RPM")

        self.dir_combo = QComboBox()
        self.dir_combo.addItem("Thuận chiều (CW: 0→5)", 0)
        self.dir_combo.addItem("Ngược chiều (CCW: 5→0)", 1)

        ctrl_grid.addWidget(QLabel("Mức ga Duty:"), 0, 0)
        ctrl_grid.addLayout(duty_box, 0, 1)
        ctrl_grid.addWidget(QLabel("Tốc độ đặt (PI):"), 1, 0)
        ctrl_grid.addWidget(self.target_rpm_spin, 1, 1)
        ctrl_grid.addWidget(QLabel("Chiều quay:"), 2, 0)
        ctrl_grid.addWidget(self.dir_combo, 2, 1)
        d_lay.addLayout(ctrl_grid)

        btn_row = QHBoxLayout()
        btn_row.setSpacing(SPACING_SM)
        self.start_btn = QPushButton("Khởi động / Cập nhật Sensorless")
        self.start_btn.setProperty("class", "primary")
        self.start_btn.clicked.connect(self.start_sensorless)
        btn_row.addWidget(self.start_btn)

        self.stop_btn = QPushButton("Dừng Motor (ALL OFF)")
        self.stop_btn.setProperty("class", "danger")
        self.stop_btn.clicked.connect(self.stop_requested)
        btn_row.addWidget(self.stop_btn)
        btn_row.addStretch(1)
        d_lay.addLayout(btn_row)
        d_lay.addStretch(1)

        mid_row.addWidget(drive_card, 5)

        # Right card: A2212 1000KV Parameter Tuning
        tune_card = QFrame()
        tune_card.setProperty("class", "card")
        t_lay = QVBoxLayout(tune_card)
        t_lay.setContentsMargins(SPACING_MD, SPACING_SM, SPACING_MD, SPACING_SM)
        t_lay.setSpacing(SPACING_SM)

        t_hdr = QLabel("Tinh chỉnh A2212 1000KV (SL_CFG & SL_PI)")
        t_hdr.setProperty("class", "headline-sm")
        t_lay.addWidget(t_hdr)

        tg = QGridLayout()
        tg.setSpacing(SPACING_XS)

        self.pp_spin = self._mk_spin(1, 24, 7, " PP")
        self.align_duty_spin = self._mk_spin(30, 350, 75, " ‰")
        self.align_ms_spin = self._mk_spin(50, 2000, 250, " ms", step=50)
        self.ramp_duty_spin = self._mk_spin(50, 400, 90, " ‰", step=10)
        self.ramp_start_spin = self._mk_spin(2000, 50000, 13000, " µs", step=1000)
        self.ramp_end_spin = self._mk_spin(400, 10000, 1400, " µs", step=200)
        self.blank_spin = self._mk_spin(5, 40, 10, " %")
        self.zcd_filt_spin = self._mk_spin(1, 8, 2, " mẫu")
        self.adv_spin = self._mk_spin(0, 15, 10, " °")
        self.kp_spin = self._mk_spin(0, 5000, 28, " m‰/R", step=5)
        self.ki_spin = self._mk_spin(0, 20000, 145, " m‰/Rs", step=10)

        left_params = (
            ("Số cặp cực:", self.pp_spin),
            ("Align Duty:", self.align_duty_spin),
            ("Align Time:", self.align_ms_spin),
            ("Ramp Duty:", self.ramp_duty_spin),
            ("Ramp Start:", self.ramp_start_spin),
            ("Ramp End:", self.ramp_end_spin),
        )
        right_params = (
            ("Blanking:", self.blank_spin),
            ("ZCD Filter:", self.zcd_filt_spin),
            ("Advance:", self.adv_spin),
            ("PI Kp:", self.kp_spin),
            ("PI Ki:", self.ki_spin),
        )
        for r, (lbl, sp) in enumerate(left_params):
            tg.addWidget(QLabel(lbl), r, 0)
            tg.addWidget(sp, r, 1)
        for r, (lbl, sp) in enumerate(right_params):
            tg.addWidget(QLabel(lbl), r, 2)
            tg.addWidget(sp, r, 3)
        t_lay.addLayout(tg)

        t_btn_row = QHBoxLayout()
        t_btn_row.setSpacing(SPACING_XS)
        self.apply_cfg_btn = QPushButton("Áp dụng cấu hình")
        self.apply_cfg_btn.setProperty("class", "primary")
        self.apply_cfg_btn.clicked.connect(self.apply_tuning)
        t_btn_row.addWidget(self.apply_cfg_btn)

        self.reset_a2212_btn = QPushButton("Mặc định A2212")
        self.reset_a2212_btn.clicked.connect(self.reset_a2212_defaults)
        t_btn_row.addWidget(self.reset_a2212_btn)
        t_lay.addLayout(t_btn_row)

        mid_row.addWidget(tune_card, 6)
        root.addLayout(mid_row)

        # Row 3: Dual real-time Sensorless plots (RPM vs Target + Duty% & Step Time)
        plots_row = QHBoxLayout()
        plots_row.setSpacing(SPACING_MD)

        self.rpm_plot = pg.PlotWidget(title="Tốc độ cơ học A2212 (RPM)")
        self.rpm_plot.addLegend(offset=(8, 8))
        self.rpm_plot.showGrid(x=True, y=True, alpha=0.25)
        self.rpm_plot.setLabel("left", "RPM")
        self.rpm_plot.setLabel("bottom", "Thời gian", units="s")
        self.rpm_curve = self.rpm_plot.plot(
            pen=pg.mkPen(PLOT_COLORS["U"], width=2.5), name="RPM thực"
        )
        self.target_rpm_curve = self.rpm_plot.plot(
            pen=pg.mkPen(PLOT_COLORS["W"], width=2, style=Qt.PenStyle.DashLine),
            name="RPM đặt (PI)",
        )
        plots_row.addWidget(self.rpm_plot, 1)

        self.duty_plot = pg.PlotWidget(title="Duty thực (%) & Chu kỳ bước (ms)")
        self.duty_plot.addLegend(offset=(8, 8))
        self.duty_plot.showGrid(x=True, y=True, alpha=0.25)
        self.duty_plot.setLabel("left", "% / ms")
        self.duty_plot.setLabel("bottom", "Thời gian", units="s")
        self.duty_curve = self.duty_plot.plot(
            pen=pg.mkPen(PLOT_COLORS["V"], width=2.5), name="Duty (%)"
        )
        self.tstep_curve = self.duty_plot.plot(
            pen=pg.mkPen(PLOT_COLORS["BUS"], width=2), name="t_step (ms)"
        )
        plots_row.addWidget(self.duty_plot, 1)

        root.addLayout(plots_row, 1)
        self._sync_mode_widgets()
        self.apply_plot_theme(LIGHT_TOKENS)

    @staticmethod
    def _mk_spin(lo: int, hi: int, val: int, suffix: str, step: int = 1) -> QSpinBox:
        sp = QSpinBox()
        sp.setRange(lo, hi)
        sp.setSingleStep(step)
        sp.setValue(val)
        sp.setSuffix(suffix)
        return sp

    def apply_plot_theme(self, tokens: dict[str, str]) -> None:
        for pw in (self.rpm_plot, self.duty_plot):
            pw.setBackground(tokens["plot_bg"])
            for axis_name in ("bottom", "left"):
                ax = pw.getAxis(axis_name)
                ax.setPen(pg.mkPen(tokens["plot_fg"]))
                ax.setTextPen(pg.mkPen(tokens["plot_fg"]))

    def _sync_mode_widgets(self) -> None:
        is_duty = self.mode_duty_radio.isChecked()
        self.duty_slider.setEnabled(is_duty)
        self.target_rpm_spin.setEnabled(not is_duty)

    def _on_duty_slider_changed(self, val: int) -> None:
        self.duty_val_lbl.setText(f"{val / 10.0:.1f} % ({val} ‰)")

    def _on_live_throttle_update(self) -> None:
        if self._running and self.mode_duty_radio.isChecked():
            self.start_sensorless()

    def set_duty_cap(self, max_duty_pm: int) -> None:
        capped = max(100, min(950, int(max_duty_pm)))
        self.duty_slider.setMaximum(capped)
        if self.duty_slider.value() > capped:
            self.duty_slider.setValue(capped)

    def start_sensorless(self) -> None:
        direction = int(self.dir_combo.currentData())
        if self.mode_duty_radio.isChecked():
            self.sl_start_duty_requested.emit(self.duty_slider.value(), direction)
        else:
            self.sl_start_rpm_requested.emit(self.target_rpm_spin.value(), direction)

    def apply_tuning(self) -> None:
        self.sl_cfg_requested.emit(
            self.pp_spin.value(),
            self.align_duty_spin.value(),
            self.align_ms_spin.value(),
            self.ramp_duty_spin.value(),
            self.ramp_start_spin.value(),
            self.ramp_end_spin.value(),
            self.blank_spin.value(),
            self.zcd_filt_spin.value(),
            self.adv_spin.value(),
        )
        self.sl_pi_requested.emit(self.kp_spin.value(), self.ki_spin.value())

    def reset_a2212_defaults(self) -> None:
        self.pp_spin.setValue(7)
        self.align_duty_spin.setValue(75)
        self.align_ms_spin.setValue(250)
        self.ramp_duty_spin.setValue(90)
        self.ramp_start_spin.setValue(13000)
        self.ramp_end_spin.setValue(1400)
        self.blank_spin.setValue(10)
        self.zcd_filt_spin.setValue(2)
        self.adv_spin.setValue(10)
        self.kp_spin.setValue(28)
        self.ki_spin.setValue(145)

    def update_telemetry(self, tel: TelemetryFrame) -> None:
        self._running = tel.mode == ESC_MODE_SENSORLESS

    def update_sensorless(self, sl: SensorlessFrame) -> None:
        state_name = SL_STATE_NAMES.get(sl.state, f"STATE {sl.state}")
        if sl.state == SL_STATE_CLOSED:
            status = "success"
        elif sl.state in (SL_STATE_ALIGN, SL_STATE_RAMP):
            status = "warning"
        else:
            status = "neutral"
        self._set_badge(self.state_badge, f"SL: {state_name}", status)

        self.rpm_label.setText(f"RPM: {sl.rpm}")
        self.erpm_label.setText(f"eRPM: {sl.erpm}")
        self.tstep_label.setText(f"t_step: {sl.t_step_us} µs" if sl.state != SL_STATE_IDLE else "t_step: -- µs")
        self.duty_live_label.setText(f"Duty thực: {sl.duty_pm / 10.0:.1f}%")

        lock_st = "success" if sl.zcd_locks >= 6 and sl.zcd_misses == 0 else (
            "danger" if sl.zcd_misses >= 3 else "neutral"
        )
        self._set_badge(
            self.zcd_lock_badge,
            f"ZCD Lock: {sl.zcd_locks} | Miss: {sl.zcd_misses} | Step: {sl.step_idx}",
            lock_st,
        )

        self._t_buf.append(sl.t_ms / 1000.0)
        self._rpm_buf.append(float(sl.rpm))
        self._target_rpm_buf.append(float(sl.target_rpm if sl.pi_mode else 0))
        self._duty_buf.append(sl.duty_pm / 10.0)
        self._tstep_ms_buf.append(sl.t_step_us / 1000.0 if sl.state != SL_STATE_IDLE else 0.0)

        t_list = list(self._t_buf)
        self.rpm_curve.setData(t_list, list(self._rpm_buf))
        self.target_rpm_curve.setData(t_list, list(self._target_rpm_buf))
        self.duty_curve.setData(t_list, list(self._duty_buf))
        self.tstep_curve.setData(t_list, list(self._tstep_ms_buf))

    @staticmethod
    def _set_badge(label: QLabel, text: str, status: str) -> None:
        label.setText(text)
        if label.property("status") != status:
            label.setProperty("status", status)
            repolish(label)
