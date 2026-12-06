"""Tab 6 — Field-Oriented Control v3.3 (16 kHz SVPWM, Ortega / SMO, Flying Start, FW & MT6701)."""
from __future__ import annotations

from collections import deque
from typing import Optional

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import (
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QRadioButton,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)
import pyqtgraph as pg

from esc_gui.protocol import (
    FOC_SENSOR_MT6701,
    FOC_SENSOR_NAMES,
    FOC_SENSOR_OBSERVER,
    FOC_SENSOR_SMO,
    FOC_STATE_ALIGN,
    FOC_STATE_ALIGN_ENC,
    FOC_STATE_CLOSED_IQ,
    FOC_STATE_CLOSED_RPM,
    FOC_STATE_FLYING_START,
    FOC_STATE_IDENT_FLUX,
    FOC_STATE_IDENT_RS,
    FOC_STATE_IDLE,
    FOC_STATE_IF_RAMP,
    FOC_STATE_NAMES,
    FOC_STATE_OPEN_VQ,
    FocFrame,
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


class TabFoc(QWidget):
    foc_open_requested = pyqtSignal(int, int, int)                   # vq_mv, erpm, dir
    foc_iq_requested = pyqtSignal(int, int)                          # iq_ma, sensor
    foc_rpm_requested = pyqtSignal(int, int, int)                    # target_rpm, dir, sensor
    foc_cfg_requested = pyqtSignal(int, int, int, int, int, int, int)
    foc_pi_requested = pyqtSignal(int, int)                          # kp_uA/RPM, ki_uA/RPMs
    foc_adv_requested = pyqtSignal(int, int, int, int, bool)         # slew, fw_ma, rstart_mv, rmax_mv, fly_en
    foc_ident_requested = pyqtSignal()
    foc_ident_flux_requested = pyqtSignal()
    foc_get_id_requested = pyqtSignal()
    foc_align_requested = pyqtSignal()
    enc_info_requested = pyqtSignal()
    stop_requested = pyqtSignal()

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._t_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._rpm_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._id_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._iq_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._iq_ref_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._foc_state: int = FOC_STATE_IDLE

        root = QVBoxLayout(self)
        root.setContentsMargins(SPACING_MD, SPACING_MD, SPACING_MD, SPACING_MD)
        root.setSpacing(SPACING_MD)

        # Row 1: Live FOC KPI Banner
        kpi_card = QFrame()
        kpi_card.setProperty("class", "card")
        kpi_lay = QHBoxLayout(kpi_card)
        kpi_lay.setContentsMargins(SPACING_MD, SPACING_SM, SPACING_MD, SPACING_SM)
        kpi_lay.setSpacing(SPACING_MD)

        self.state_badge = QLabel("FOC: IDLE")
        self.state_badge.setProperty("status", "neutral")
        kpi_lay.addWidget(self.state_badge)

        self.rpm_label = QLabel("RPM: 0")
        self.rpm_label.setProperty("class", "headline-sm")
        kpi_lay.addWidget(self.rpm_label)

        self.theta_label = QLabel("θe: 0.0°")
        self.theta_label.setProperty("class", "mono")
        kpi_lay.addWidget(self.theta_label)

        self.dq_curr_label = QLabel("Id: 0 mA | Iq: 0 mA")
        self.dq_curr_label.setProperty("class", "mono")
        kpi_lay.addWidget(self.dq_curr_label)

        self.dq_volt_label = QLabel("Vd: 0.00 V | Vq: 0.00 V")
        self.dq_volt_label.setProperty("class", "mono")
        kpi_lay.addWidget(self.dq_volt_label)

        kpi_lay.addStretch(1)

        self.obs_badge = QLabel("Observer: --")
        self.obs_badge.setProperty("status", "neutral")
        kpi_lay.addWidget(self.obs_badge)

        self.enc_badge = QLabel("MT6701: Chưa kiểm tra")
        self.enc_badge.setProperty("status", "neutral")
        kpi_lay.addWidget(self.enc_badge)

        root.addWidget(kpi_card)

        # Row 2: Left Drive Control Card + Right Motor/Observer Tuning Card
        mid_row = QHBoxLayout()
        mid_row.setSpacing(SPACING_MD)

        drive_card = QFrame()
        drive_card.setProperty("class", "card")
        d_lay = QVBoxLayout(drive_card)
        d_lay.setContentsMargins(SPACING_MD, SPACING_SM, SPACING_MD, SPACING_SM)
        d_lay.setSpacing(SPACING_SM)

        d_hdr = QLabel("Điều khiển FOC v3.3 (16 kHz SVPWM, Ortega / SMO, Flying Start, FW)")
        d_hdr.setProperty("class", "headline-sm")
        d_lay.addWidget(d_hdr)

        d_hint = QLabel(
            "Trình tự an toàn (nguồn 12V, tháo cánh quạt): "
            "CAL_ZERO → Auto-ID (Rs/DT/Ls) → Auto-ID ψf → Đọc ID → Speed PI (Ortega / SMO / MT6701)."
        )
        d_hint.setProperty("class", "muted")
        d_hint.setWordWrap(True)
        d_lay.addWidget(d_hint)

        mode_row = QHBoxLayout()
        mode_row.setSpacing(SPACING_MD)
        self.mode_group = QButtonGroup(self)
        self.mode_open_radio = QRadioButton("Open-Loop Vq")
        self.mode_iq_radio = QRadioButton("Mô-men (Iq mA)")
        self.mode_rpm_radio = QRadioButton("Ổn tốc (Speed PI RPM)")
        self.mode_rpm_radio.setChecked(True)
        for rb in (self.mode_open_radio, self.mode_iq_radio, self.mode_rpm_radio):
            self.mode_group.addButton(rb)
            rb.toggled.connect(self._sync_mode_widgets)
            mode_row.addWidget(rb)
        mode_row.addStretch(1)
        d_lay.addLayout(mode_row)

        cg = QGridLayout()
        cg.setSpacing(SPACING_XS)

        self.sensor_combo = QComboBox()
        self.sensor_combo.addItem("Sensorless (Ortega Flux Observer)", FOC_SENSOR_OBSERVER)
        self.sensor_combo.addItem("Sensorless (Sliding-Mode Observer — SMO)", FOC_SENSOR_SMO)
        self.sensor_combo.addItem("Encoder MT6701 (I2C1 PB6/PB7)", FOC_SENSOR_MT6701)

        self.dir_combo = QComboBox()
        self.dir_combo.addItem("Thuận chiều (CW)", 0)
        self.dir_combo.addItem("Ngược chiều (CCW)", 1)

        self.vq_spin = self._mk_spin(0, 4000, 350, " mV", step=50)
        self.erpm_spin = self._mk_spin(60, 30000, 1500, " eRPM", step=200)
        self.iq_spin = self._mk_spin(-6000, 6000, 800, " mA", step=100)
        self.rpm_spin = self._mk_spin(0, 14000, 2000, " RPM", step=100)

        cg.addWidget(QLabel("Nguồn góc θe:"), 0, 0)
        cg.addWidget(self.sensor_combo, 0, 1, 1, 3)
        cg.addWidget(QLabel("Open Vq:"), 1, 0)
        cg.addWidget(self.vq_spin, 1, 1)
        cg.addWidget(QLabel("Open eRPM:"), 1, 2)
        cg.addWidget(self.erpm_spin, 1, 3)
        cg.addWidget(QLabel("Iq đặt:"), 2, 0)
        cg.addWidget(self.iq_spin, 2, 1)
        cg.addWidget(QLabel("RPM đặt:"), 2, 2)
        cg.addWidget(self.rpm_spin, 2, 3)
        cg.addWidget(QLabel("Chiều quay:"), 3, 0)
        cg.addWidget(self.dir_combo, 3, 1, 1, 3)
        d_lay.addLayout(cg)

        btn_row = QHBoxLayout()
        btn_row.setSpacing(SPACING_SM)
        self.start_btn = QPushButton("Khởi động / Cập nhật FOC")
        self.start_btn.setProperty("class", "primary")
        self.start_btn.clicked.connect(self.start_foc)
        btn_row.addWidget(self.start_btn)

        self.stop_btn = QPushButton("Dừng Motor (ALL OFF)")
        self.stop_btn.setProperty("class", "danger")
        self.stop_btn.clicked.connect(self.stop_requested)
        btn_row.addWidget(self.stop_btn)
        btn_row.addStretch(1)
        d_lay.addLayout(btn_row)

        cal_row = QHBoxLayout()
        cal_row.setSpacing(SPACING_XS)
        self.ident_btn = QPushButton("Auto-ID Rs/Ls")
        self.ident_btn.clicked.connect(self.foc_ident_requested)
        cal_row.addWidget(self.ident_btn)

        self.ident_flux_btn = QPushButton("Auto-ID ψf")
        self.ident_flux_btn.clicked.connect(self.foc_ident_flux_requested)
        cal_row.addWidget(self.ident_flux_btn)

        self.get_id_btn = QPushButton("Đọc ID")
        self.get_id_btn.clicked.connect(self.foc_get_id_requested)
        cal_row.addWidget(self.get_id_btn)

        self.align_btn = QPushButton("Align MT6701")
        self.align_btn.clicked.connect(self.foc_align_requested)
        cal_row.addWidget(self.align_btn)

        self.enc_btn = QPushButton("Đọc MT6701")
        self.enc_btn.clicked.connect(self.enc_info_requested)
        cal_row.addWidget(self.enc_btn)
        cal_row.addStretch(1)
        d_lay.addLayout(cal_row)
        d_lay.addStretch(1)

        mid_row.addWidget(drive_card, 6)

        # Right Card: Bench-Identified A2212 Motor & FOC Tuning
        tune_card = QFrame()
        tune_card.setProperty("class", "card")
        t_lay = QVBoxLayout(tune_card)
        t_lay.setContentsMargins(SPACING_MD, SPACING_SM, SPACING_MD, SPACING_SM)
        t_lay.setSpacing(SPACING_SM)

        t_hdr = QLabel("Thông số A2212 (v3.3 Calibrated) & Tinh chỉnh FOC (CFG / PI / ADV)")
        t_hdr.setProperty("class", "headline-sm")
        t_lay.addWidget(t_hdr)

        tg = QGridLayout()
        tg.setSpacing(SPACING_XS)

        self.pp_spin = self._mk_spin(1, 24, 7, " PP")
        self.rs_spin = self._mk_spin(10, 20000, 105, " mΩ", step=5)
        self.ls_spin = self._mk_spin(3, 50000, 25, " µH", step=5)
        self.flux_spin = self._mk_spin(50, 200000, 895, " µWb", step=10)
        self.bw_spin = self._mk_spin(50, 2000, 250, " Hz", step=25)
        self.iq_max_spin = self._mk_spin(500, 15000, 6000, " mA", step=200)
        self.obs_bw_spin = self._mk_spin(100, 10000, 2000, " rad/s", step=100)
        self.spd_kp_spin = self._mk_spin(0, 100000, 2000, " µA/R", step=200)
        self.spd_ki_spin = self._mk_spin(0, 1000000, 12000, " µA/Rs", step=1000)
        self.slew_spin = self._mk_spin(0, 50000, 6000, " R/s", step=500)
        self.fw_spin = self._mk_spin(0, 5000, 0, " mA", step=250)
        self.fly_chk = QCheckBox("Flying Start (35 ms BEMF)")
        self.fly_chk.setChecked(True)
        self.id_status_label = QLabel("ID: --")
        self.id_status_label.setProperty("class", "muted")

        left_p = (
            ("Số cặp cực:", self.pp_spin),
            ("Điện trở Rs:", self.rs_spin),
            ("Điện cảm Ls:", self.ls_spin),
            ("Từ thông ψf:", self.flux_spin),
            ("Băng thông dòng:", self.bw_spin),
            ("Slew RPM/s:", self.slew_spin),
        )
        right_p = (
            ("Giới hạn Iq max:", self.iq_max_spin),
            ("Observer BW:", self.obs_bw_spin),
            ("Speed PI Kp:", self.spd_kp_spin),
            ("Speed PI Ki:", self.spd_ki_spin),
            ("FW max |Id|:", self.fw_spin),
        )
        for r, (lbl, sp) in enumerate(left_p):
            tg.addWidget(QLabel(lbl), r, 0)
            tg.addWidget(sp, r, 1)
        for r, (lbl, sp) in enumerate(right_p):
            tg.addWidget(QLabel(lbl), r, 2)
            tg.addWidget(sp, r, 3)
        tg.addWidget(self.fly_chk, 5, 2, 1, 2)
        t_lay.addLayout(tg)

        t_btn_row = QHBoxLayout()
        t_btn_row.setSpacing(SPACING_XS)
        self.apply_cfg_btn = QPushButton("Áp dụng cấu hình FOC")
        self.apply_cfg_btn.setProperty("class", "primary")
        self.apply_cfg_btn.clicked.connect(self.apply_tuning)
        t_btn_row.addWidget(self.apply_cfg_btn)

        self.reset_a2212_btn = QPushButton("Mặc định A2212")
        self.reset_a2212_btn.clicked.connect(self.reset_a2212_defaults)
        t_btn_row.addWidget(self.reset_a2212_btn)
        t_btn_row.addWidget(self.id_status_label, 1)
        t_lay.addLayout(t_btn_row)

        mid_row.addWidget(tune_card, 6)
        root.addLayout(mid_row)

        # Row 3: Dual real-time FOC plots (RPM & Vq + d-q Currents Id / Iq / Iq_ref)
        plots_row = QHBoxLayout()
        plots_row.setSpacing(SPACING_MD)

        self.rpm_plot = pg.PlotWidget(title="Tốc độ cơ học FOC (RPM)")
        self.rpm_plot.addLegend(offset=(8, 8))
        self.rpm_plot.showGrid(x=True, y=True, alpha=0.25)
        self.rpm_plot.setLabel("left", "RPM")
        self.rpm_plot.setLabel("bottom", "Thời gian", units="s")
        self.rpm_curve = self.rpm_plot.plot(
            pen=pg.mkPen(PLOT_COLORS["U"], width=2.5), name="RPM thực"
        )
        plots_row.addWidget(self.rpm_plot, 1)

        self.dq_plot = pg.PlotWidget(title="Dòng trục d-q (Id, Iq, Iq_ref — mA)")
        self.dq_plot.addLegend(offset=(8, 8))
        self.dq_plot.showGrid(x=True, y=True, alpha=0.25)
        self.dq_plot.setLabel("left", "mA")
        self.dq_plot.setLabel("bottom", "Thời gian", units="s")
        self.id_curve = self.dq_plot.plot(
            pen=pg.mkPen(PLOT_COLORS["BUS"], width=2), name="Id (mA)"
        )
        self.iq_curve = self.dq_plot.plot(
            pen=pg.mkPen(PLOT_COLORS["V"], width=2.5), name="Iq (mA)"
        )
        self.iq_ref_curve = self.dq_plot.plot(
            pen=pg.mkPen(PLOT_COLORS["W"], width=2, style=Qt.PenStyle.DashLine),
            name="Iq_ref (mA)",
        )
        plots_row.addWidget(self.dq_plot, 1)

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
        for pw in (self.rpm_plot, self.dq_plot):
            pw.setBackground(tokens["plot_bg"])
            for axis_name in ("bottom", "left"):
                ax = pw.getAxis(axis_name)
                ax.setPen(pg.mkPen(tokens["plot_fg"]))
                ax.setTextPen(pg.mkPen(tokens["plot_fg"]))

    def _sync_mode_widgets(self) -> None:
        is_open = self.mode_open_radio.isChecked()
        is_iq = self.mode_iq_radio.isChecked()
        is_rpm = self.mode_rpm_radio.isChecked()
        self.vq_spin.setEnabled(is_open)
        self.erpm_spin.setEnabled(is_open)
        self.iq_spin.setEnabled(is_iq)
        self.rpm_spin.setEnabled(is_rpm)
        self.sensor_combo.setEnabled(not is_open)
        self.dir_combo.setEnabled(not is_iq)

    def start_foc(self) -> None:
        sensor = int(self.sensor_combo.currentData())
        direction = int(self.dir_combo.currentData())
        if self.mode_open_radio.isChecked():
            self.foc_open_requested.emit(self.vq_spin.value(), self.erpm_spin.value(), direction)
        elif self.mode_iq_radio.isChecked():
            self.foc_iq_requested.emit(self.iq_spin.value(), sensor)
        else:
            self.foc_rpm_requested.emit(self.rpm_spin.value(), direction, sensor)

    def apply_tuning(self) -> None:
        # Only send FOC_CFG when IDLE so live PI/ADV updates never reset an active observer
        if self._foc_state == FOC_STATE_IDLE:
            self.foc_cfg_requested.emit(
                self.pp_spin.value(),
                self.rs_spin.value(),
                self.ls_spin.value(),
                self.flux_spin.value(),
                self.bw_spin.value(),
                self.iq_max_spin.value(),
                self.obs_bw_spin.value(),
            )
        self.foc_pi_requested.emit(self.spd_kp_spin.value(), self.spd_ki_spin.value())
        fw_safe = min(self.fw_spin.value(), int(0.85 * self.iq_max_spin.value()))
        self.foc_adv_requested.emit(
            self.slew_spin.value(),
            fw_safe,
            12800,
            13600,
            self.fly_chk.isChecked(),
        )

    def reset_a2212_defaults(self) -> None:
        self.pp_spin.setValue(7)
        self.rs_spin.setValue(105)
        self.ls_spin.setValue(25)
        self.flux_spin.setValue(895)
        self.bw_spin.setValue(250)
        self.iq_max_spin.setValue(6000)
        self.obs_bw_spin.setValue(2000)
        self.spd_kp_spin.setValue(2000)
        self.spd_ki_spin.setValue(12000)
        self.slew_spin.setValue(6000)
        self.fw_spin.setValue(0)
        self.fly_chk.setChecked(True)

    def update_foc_id(self, extra: list[str]) -> None:
        """Handle OK,FOC_ID,<rs_mohm>,<ls_uh>,<flux_uwb>,<dt_pm>,<flags_hex>."""
        if len(extra) < 5:
            return
        try:
            rs_m = int(extra[0])
            ls_u = int(extra[1])
            flux_u = int(extra[2])
            dt_pm = int(extra[3])
            flags = int(extra[4], 16)
        except ValueError:
            return
        if 10 <= rs_m <= 20000:
            self.rs_spin.setValue(rs_m)
        if 3 <= ls_u <= 50000:
            self.ls_spin.setValue(ls_u)
        if 50 <= flux_u <= 200000:
            self.flux_spin.setValue(flux_u)
        tags = [lbl for bit, lbl in ((1, "Rs"), (2, "Ls"), (4, "ψf")) if flags & bit]
        done_txt = "+".join(tags) if tags else "Default"
        self.id_status_label.setText(f"ID[{done_txt}] DT={dt_pm}‰")

    def update_telemetry(self, tel: TelemetryFrame) -> None:
        _ = tel

    def update_enc_info(self, extra: list[str]) -> None:
        """Handle OK,ENC_INFO,<present>,<raw_14b>,<mdeg>,<cal>,<zero_mdeg>,<dir>."""
        if len(extra) < 6:
            return
        try:
            present = int(extra[0]) != 0
            raw_14b = int(extra[1])
            deg = int(extra[2]) / 1000.0
            cal = int(extra[3]) != 0
        except ValueError:
            return
        if present:
            st = "success" if cal else "warning"
            cal_txt = "CAL" if cal else "Chưa Align"
            self._set_badge(self.enc_badge, f"MT6701: {deg:.1f}° ({raw_14b}) [{cal_txt}]", st)
        else:
            self._set_badge(self.enc_badge, "MT6701: Không phát hiện (I2C1)", "neutral")

    def update_foc(self, foc: FocFrame) -> None:
        self._foc_state = foc.state
        state_name = FOC_STATE_NAMES.get(foc.state, f"STATE {foc.state}")
        if foc.state in (FOC_STATE_CLOSED_IQ, FOC_STATE_CLOSED_RPM):
            status = "success"
        elif foc.state in (
            FOC_STATE_OPEN_VQ,
            FOC_STATE_ALIGN,
            FOC_STATE_IF_RAMP,
            FOC_STATE_IDENT_RS,
            FOC_STATE_ALIGN_ENC,
            FOC_STATE_FLYING_START,
            FOC_STATE_IDENT_FLUX,
        ):
            status = "warning"
        else:
            status = "neutral"
        self._set_badge(self.state_badge, f"FOC: {state_name}", status)

        self.rpm_label.setText(f"RPM: {foc.rpm}")
        self.theta_label.setText(f"θe: {foc.theta_deg:5.1f}°")
        self.dq_curr_label.setText(f"Id: {foc.id_ma:+d} mA | Iq: {foc.iq_ma:+d} mA")
        self.dq_volt_label.setText(f"Vd: {foc.vd_mv / 1000.0:+.2f} V | Vq: {foc.vq_mv / 1000.0:+.2f} V")

        sensor_name = FOC_SENSOR_NAMES.get(foc.sensor_mode, "--")
        if foc.state == FOC_STATE_IDLE:
            self._set_badge(self.obs_badge, f"Sensor: {sensor_name}", "neutral")
        elif foc.obs_locked or foc.sensor_mode == FOC_SENSOR_MT6701:
            self._set_badge(self.obs_badge, f"{sensor_name}: LOCKED", "success")
        else:
            self._set_badge(self.obs_badge, f"{sensor_name}: TRACKING", "warning")

        t_sec = foc.t_ms / 1000.0
        if self._t_buf and t_sec < self._t_buf[-1]:
            self._t_buf.clear()
            self._rpm_buf.clear()
            self._id_buf.clear()
            self._iq_buf.clear()
            self._iq_ref_buf.clear()
        self._t_buf.append(t_sec)
        self._rpm_buf.append(float(foc.rpm))
        self._id_buf.append(float(foc.id_ma))
        self._iq_buf.append(float(foc.iq_ma))
        self._iq_ref_buf.append(float(foc.iq_ref_ma))

        t_list = list(self._t_buf)
        self.rpm_curve.setData(t_list, list(self._rpm_buf))
        self.id_curve.setData(t_list, list(self._id_buf))
        self.iq_curve.setData(t_list, list(self._iq_buf))
        self.iq_ref_curve.setData(t_list, list(self._iq_ref_buf))

    @staticmethod
    def _set_badge(label: QLabel, text: str, status: str) -> None:
        label.setText(text)
        if label.property("status") != status:
            label.setProperty("status", status)
            repolish(label)
