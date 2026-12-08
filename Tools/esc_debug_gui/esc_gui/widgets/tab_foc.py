"""Tab 6 — Field-Oriented Control v3.6 (16 kHz SVPWM, Hybrid/Ortega/SMO, DOB, H6-PR, MT6701 Position & NVM)."""
from __future__ import annotations

from collections import deque
import math
from typing import Optional

import numpy as np
from PyQt6.QtCore import Qt, QTimer, pyqtSignal
from PyQt6.QtWidgets import (
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QRadioButton,
    QSpinBox,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)
import pyqtgraph as pg

from esc_gui.protocol import (
    FOC_SENSOR_HYBRID,
    FOC_SENSOR_MT6701,
    FOC_SENSOR_NAMES,
    FOC_SENSOR_OBSERVER,
    FOC_SENSOR_SMO,
    FOC_STATE_ALIGN,
    FOC_STATE_ALIGN_ENC,
    FOC_STATE_CLOSED_IQ,
    FOC_STATE_CLOSED_POS,
    FOC_STATE_CLOSED_RPM,
    FOC_STATE_FLYING_START,
    FOC_STATE_IDENT_FLUX,
    FOC_STATE_IDENT_RS,
    FOC_STATE_IDLE,
    FOC_STATE_IF_RAMP,
    FOC_STATE_NAMES,
    FOC_STATE_OPEN_VQ,
    SCOPE_TRIG_IMMED,
    SCOPE_TRIG_STEP,
    SCOPE_TRIG_THETA0,
    FocFrame,
    ScopeSample,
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

    # Fundamental peak above DC/sub-harmonic bins (>= 2 bins)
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


class TabFoc(QWidget):
    foc_open_requested = pyqtSignal(int, int, int)                   # vq_mv, erpm, dir
    foc_iq_requested = pyqtSignal(int, int)                          # iq_ma, sensor
    foc_rpm_requested = pyqtSignal(int, int, int)                    # target_rpm, dir, sensor
    foc_pos_requested = pyqtSignal(int)                              # target_mdeg (+/-1000 turns)
    foc_pos_zero_requested = pyqtSignal()
    foc_pos_cfg_requested = pyqtSignal(int, int, int, int)           # kp_mrpm, ki_mrpm, kd_milli, max_rpm
    foc_pos_info_requested = pyqtSignal()
    foc_cfg_requested = pyqtSignal(int, int, int, int, int, int, int)
    foc_pi_requested = pyqtSignal(int, int)                          # kp_uA/RPM, ki_uA/RPMs
    foc_adv_requested = pyqtSignal(int, int, int, int, bool)         # slew, fw_ma, rstart_mv, rmax_mv, fly_en
    foc_v4_requested = pyqtSignal(int, int, int)                     # dob_bw_hz, j_0p1_ukgm2, mod_max_pm
    foc_v5_requested = pyqtSignal(int, int, bool)                    # dt_comp_pm, h6_kr_mohm, delay_comp_en
    foc_perf_requested = pyqtSignal(bool)                            # reset
    foc_ident_requested = pyqtSignal()
    foc_ident_flux_requested = pyqtSignal()
    foc_get_id_requested = pyqtSignal()
    foc_align_requested = pyqtSignal()
    enc_info_requested = pyqtSignal()
    foc_save_requested = pyqtSignal()
    foc_load_requested = pyqtSignal()
    foc_nvm_reset_requested = pyqtSignal()
    foc_cap_requested = pyqtSignal(int, int, int)                    # decim, trig, avg
    foc_cap_stat_requested = pyqtSignal()
    foc_cap_get_requested = pyqtSignal(int)                          # idx
    foc_cap_dump_requested = pyqtSignal()
    stop_requested = pyqtSignal()

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._t_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._rpm_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._id_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._iq_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._iq_ref_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._foc_state: int = FOC_STATE_IDLE

        self._scope_samples: list[ScopeSample] = []
        self._scope_by_idx: dict[int, ScopeSample] = {}
        self._scope_expected: int = 512
        self._scope_avg: int = 1
        self._scope_waiting_ready: bool = False
        self._scope_repair_active: bool = False
        self._scope_repair_rounds: int = 0
        self._scope_fs_hz: float = 16000.0
        self._scope_poll_ticks: int = 0
        self._scope_poll_timer = QTimer(self)
        self._scope_poll_timer.setInterval(80)
        self._scope_poll_timer.timeout.connect(self._on_scope_poll_tick)

        self._scope_repair_timer = QTimer(self)
        self._scope_repair_timer.setSingleShot(True)
        self._scope_repair_timer.setInterval(200)
        self._scope_repair_timer.timeout.connect(self._on_scope_repair_timeout)

        self._pos_poll_timer = QTimer(self)
        self._pos_poll_timer.setInterval(200)
        self._pos_poll_timer.timeout.connect(self.foc_pos_info_requested.emit)

        root = QVBoxLayout(self)
        root.setContentsMargins(SPACING_MD, SPACING_MD, SPACING_MD, SPACING_MD)
        root.setSpacing(SPACING_SM)

        # Row 1: Live FOC KPI Banner (always visible across Control & Scope subtabs)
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

        self.pos_label = QLabel("Pos: 0.00°")
        self.pos_label.setProperty("class", "mono")
        kpi_lay.addWidget(self.pos_label)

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

        # Sub-tabs: Control + 16 kHz Scope/FFT (preserves top-level win.tabs.count() == 5)
        self.subtabs = QTabWidget()
        self._ctrl_page = QWidget()
        self._scope_page = QWidget()
        self._build_control_page(self._ctrl_page)
        self._build_scope_page(self._scope_page)
        self.subtabs.addTab(self._ctrl_page, "Điều khiển & Biểu đồ 20 Hz")
        self.subtabs.addTab(self._scope_page, "Oscilloscope 16 kHz & FFT / THD")
        root.addWidget(self.subtabs, 1)

        self._sync_mode_widgets()
        self.apply_plot_theme(LIGHT_TOKENS)

    def _build_control_page(self, page: QWidget) -> None:
        lay = QVBoxLayout(page)
        lay.setContentsMargins(SPACING_XS, SPACING_SM, SPACING_XS, SPACING_XS)
        lay.setSpacing(SPACING_MD)

        mid_row = QHBoxLayout()
        mid_row.setSpacing(SPACING_MD)

        # Left Card: Drive Control + Auto-ID + Flash NVM
        drive_card = QFrame()
        drive_card.setProperty("class", "card")
        d_lay = QVBoxLayout(drive_card)
        d_lay.setContentsMargins(SPACING_MD, SPACING_SM, SPACING_MD, SPACING_SM)
        d_lay.setSpacing(SPACING_SM)

        d_hdr = QLabel("Điều khiển FOC v3.6 (16 kHz SVPWM, Hybrid, H6-PR, Vị trí MT6701, Flash NVM)")
        d_hdr.setProperty("class", "headline-sm")
        d_lay.addWidget(d_hdr)

        d_hint = QLabel(
            "An toàn (12V, tháo cánh quạt): CAL_ZERO → Align MT6701 (hoặc Auto-ID) → Lưu Flash (IDLE) → Tốc độ / Vị trí."
        )
        d_hint.setProperty("class", "muted")
        d_hint.setWordWrap(True)
        d_lay.addWidget(d_hint)

        mode_row = QHBoxLayout()
        mode_row.setSpacing(SPACING_SM)
        self.mode_group = QButtonGroup(self)
        self.mode_open_radio = QRadioButton("Open-Loop Vq")
        self.mode_iq_radio = QRadioButton("Mô-men (Iq)")
        self.mode_rpm_radio = QRadioButton("Ổn tốc (RPM)")
        self.mode_pos_radio = QRadioButton("Vị trí (MT6701 °)")
        self.mode_rpm_radio.setChecked(True)
        for rb in (self.mode_open_radio, self.mode_iq_radio, self.mode_rpm_radio, self.mode_pos_radio):
            self.mode_group.addButton(rb)
            rb.toggled.connect(self._sync_mode_widgets)
            mode_row.addWidget(rb)
        mode_row.addStretch(1)
        d_lay.addLayout(mode_row)

        cg = QGridLayout()
        cg.setSpacing(SPACING_XS)

        self.sensor_combo = QComboBox()
        self.sensor_combo.addItem("Sensorless (Hybrid SMO + Ortega)", FOC_SENSOR_HYBRID)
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

        self.pos_deg_spin = QDoubleSpinBox()
        self.pos_deg_spin.setRange(-360000.0, 360000.0)
        self.pos_deg_spin.setDecimals(1)
        self.pos_deg_spin.setSingleStep(15.0)
        self.pos_deg_spin.setValue(90.0)
        self.pos_deg_spin.setSuffix(" °")

        self.pos_zero_btn = QPushButton("Zero Home (0°)")
        self.pos_zero_btn.clicked.connect(self._on_pos_zero_clicked)
        self.pos_info_btn = QPushButton("Đọc Vị trí")
        self.pos_info_btn.clicked.connect(self.foc_pos_info_requested)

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
        cg.addWidget(QLabel("Góc vị trí (°):"), 4, 0)
        cg.addWidget(self.pos_deg_spin, 4, 1)
        cg.addWidget(self.pos_zero_btn, 4, 2)
        cg.addWidget(self.pos_info_btn, 4, 3)
        d_lay.addLayout(cg)

        pos_preset_row = QHBoxLayout()
        pos_preset_row.setSpacing(SPACING_XS)
        pos_preset_row.addWidget(QLabel("Bước góc nhanh:"))
        self.pos_preset_btns: dict[int, QPushButton] = {}
        for deg_val in (0, 90, 180, 360, -360):
            lbl = f"{deg_val:+d}°" if deg_val != 0 else "0°"
            btn = QPushButton(lbl)
            btn.clicked.connect(lambda _checked=False, d=deg_val: self.send_pos_preset(float(d)))
            pos_preset_row.addWidget(btn)
            self.pos_preset_btns[deg_val] = btn
        pos_preset_row.addStretch(1)
        d_lay.addLayout(pos_preset_row)

        btn_row = QHBoxLayout()
        btn_row.setSpacing(SPACING_SM)
        self.start_btn = QPushButton("Khởi động / Cập nhật FOC")
        self.start_btn.setProperty("class", "primary")
        self.start_btn.clicked.connect(self.start_foc)
        btn_row.addWidget(self.start_btn)

        self.stop_btn = QPushButton("Dừng Motor (ALL OFF)")
        self.stop_btn.setProperty("class", "danger")
        self.stop_btn.clicked.connect(self._on_stop_clicked)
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

        nvm_row = QHBoxLayout()
        nvm_row.setSpacing(SPACING_XS)
        self.save_nvm_btn = QPushButton("Lưu Flash")
        self.save_nvm_btn.clicked.connect(self.foc_save_requested)
        nvm_row.addWidget(self.save_nvm_btn)

        self.load_nvm_btn = QPushButton("Nạp Flash")
        self.load_nvm_btn.clicked.connect(self.foc_load_requested)
        nvm_row.addWidget(self.load_nvm_btn)

        self.reset_nvm_btn = QPushButton("Xóa Flash")
        self.reset_nvm_btn.clicked.connect(self.foc_nvm_reset_requested)
        nvm_row.addWidget(self.reset_nvm_btn)

        self.nvm_status_label = QLabel("NVM: Sector 5 (IDLE)")
        self.nvm_status_label.setProperty("class", "muted")
        nvm_row.addWidget(self.nvm_status_label, 1)
        d_lay.addLayout(nvm_row)
        d_lay.addStretch(1)

        mid_row.addWidget(drive_card, 6)

        # Right Card: A2212 Motor & FOC v3.4 Tuning (CFG / PI / ADV / V4)
        tune_card = QFrame()
        tune_card.setProperty("class", "card")
        t_lay = QVBoxLayout(tune_card)
        t_lay.setContentsMargins(SPACING_MD, SPACING_SM, SPACING_MD, SPACING_SM)
        t_lay.setSpacing(SPACING_SM)

        t_hdr = QLabel("Thông số A2212 & Tinh chỉnh FOC v3.6 (CFG / PI / ADV / DOB / H6-PR / POS)")
        t_hdr.setProperty("class", "headline-sm")
        t_lay.addWidget(t_hdr)

        tg = QGridLayout()
        tg.setSpacing(SPACING_XS)

        self.pp_spin = self._mk_spin(1, 24, 7, " PP")
        self.rs_spin = self._mk_spin(10, 20000, 105, " mΩ", step=5)
        self.ls_spin = self._mk_spin(3, 50000, 25, " µH", step=5)
        self.flux_spin = self._mk_spin(50, 200000, 895, " µWb", step=10)
        self.bw_spin = self._mk_spin(50, 2000, 350, " Hz", step=25)
        self.iq_max_spin = self._mk_spin(500, 15000, 6000, " mA", step=200)
        self.obs_bw_spin = self._mk_spin(100, 10000, 2000, " rad/s", step=100)
        self.spd_kp_spin = self._mk_spin(0, 100000, 2000, " µA/R", step=200)
        self.spd_ki_spin = self._mk_spin(0, 1000000, 12000, " µA/Rs", step=1000)
        self.slew_spin = self._mk_spin(0, 50000, 6000, " R/s", step=500)
        self.fw_spin = self._mk_spin(0, 5000, 0, " mA", step=250)
        self.dob_bw_spin = self._mk_spin(0, 100, 15, " Hz", step=5)
        self.mod_max_spin = self._mk_spin(700, 1050, 900, " ‰", step=20)
        self.dt_comp_spin = self._mk_spin(0, 40, 12, " ‰", step=2)
        self.h6_kr_spin = self._mk_spin(0, 2000, 700, " mΩ", step=50)
        self.pos_kp_spin = self._mk_spin(0, 50000, 6000, " mR/°", step=500)
        self.pos_ki_spin = self._mk_spin(0, 50000, 45000, " mR/°s", step=1000)
        self.pos_kd_spin = self._mk_spin(0, 1000, 150, " ‰", step=25)
        self.pos_max_rpm_spin = self._mk_spin(100, 6000, 1500, " RPM", step=100)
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
            ("DOB Load BW:", self.dob_bw_spin),
            ("DT Feedforward:", self.dt_comp_spin),
            ("Pos Kp (mR/°):", self.pos_kp_spin),
            ("Pos Kd (damp):", self.pos_kd_spin),
        )
        right_p = (
            ("Giới hạn Iq max:", self.iq_max_spin),
            ("Observer BW:", self.obs_bw_spin),
            ("Speed PI Kp:", self.spd_kp_spin),
            ("Speed PI Ki:", self.spd_ki_spin),
            ("FW max |Id|:", self.fw_spin),
            ("SVPWM Overmod:", self.mod_max_spin),
            ("6th-Harm PR Kr:", self.h6_kr_spin),
            ("Pos Ki (hold):", self.pos_ki_spin),
            ("Pos Max RPM:", self.pos_max_rpm_spin),
        )
        for r, (lbl, sp) in enumerate(left_p):
            tg.addWidget(QLabel(lbl), r, 0)
            tg.addWidget(sp, r, 1)
        for r, (lbl, sp) in enumerate(right_p):
            tg.addWidget(QLabel(lbl), r, 2)
            tg.addWidget(sp, r, 3)
        tg.addWidget(self.fly_chk, 9, 2, 1, 2)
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
        lay.addLayout(mid_row)

        # Row 3: Dual real-time 20 Hz plots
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

        lay.addLayout(plots_row, 1)

    def _build_scope_page(self, page: QWidget) -> None:
        lay = QVBoxLayout(page)
        lay.setContentsMargins(SPACING_XS, SPACING_SM, SPACING_XS, SPACING_XS)
        lay.setSpacing(SPACING_MD)

        ctrl_card = QFrame()
        ctrl_card.setProperty("class", "card")
        c_lay = QHBoxLayout(ctrl_card)
        c_lay.setContentsMargins(SPACING_MD, SPACING_SM, SPACING_MD, SPACING_SM)
        c_lay.setSpacing(SPACING_SM)

        c_lay.addWidget(QLabel("Tần số chụp:"))
        self.scope_decim_combo = QComboBox()
        self.scope_decim_combo.addItem("16 kHz (decim=1, 32 ms)", 1)
        self.scope_decim_combo.addItem("8 kHz (decim=2, 64 ms)", 2)
        self.scope_decim_combo.addItem("4 kHz (decim=4, 128 ms)", 4)
        c_lay.addWidget(self.scope_decim_combo)

        c_lay.addWidget(QLabel("Trigger:"))
        self.scope_trig_combo = QComboBox()
        self.scope_trig_combo.addItem("Tức thì (IMMED)", SCOPE_TRIG_IMMED)
        self.scope_trig_combo.addItem("Khớp pha θe=0° (THETA0)", SCOPE_TRIG_THETA0)
        self.scope_trig_combo.addItem("Bước nhảy lệnh (STEP)", SCOPE_TRIG_STEP)
        self.scope_trig_combo.setCurrentIndex(1)
        c_lay.addWidget(self.scope_trig_combo)

        c_lay.addWidget(QLabel("SNR Avg:"))
        self.scope_avg_combo = QComboBox()
        self.scope_avg_combo.addItem("1× Raw", 1)
        self.scope_avg_combo.addItem("2× Avg", 2)
        self.scope_avg_combo.addItem("4× Avg", 4)
        self.scope_avg_combo.addItem("8× Avg", 8)
        self.scope_avg_combo.currentIndexChanged.connect(self._on_scope_avg_changed)
        c_lay.addWidget(self.scope_avg_combo)

        self.scope_capture_btn = QPushButton("Chụp & Đọc 512 mẫu")
        self.scope_capture_btn.setProperty("class", "primary")
        self.scope_capture_btn.clicked.connect(self.request_scope_capture)
        c_lay.addWidget(self.scope_capture_btn)

        self.scope_dump_btn = QPushButton("Đọc lại Buffer")
        self.scope_dump_btn.clicked.connect(self.foc_cap_dump_requested)
        c_lay.addWidget(self.scope_dump_btn)

        self.scope_perf_btn = QPushButton("Đo ISR")
        self.scope_perf_btn.clicked.connect(lambda: self.foc_perf_requested.emit(False))
        c_lay.addWidget(self.scope_perf_btn)

        self.scope_status_badge = QLabel("Scope: IDLE")
        self.scope_status_badge.setProperty("status", "neutral")
        c_lay.addWidget(self.scope_status_badge)

        self.scope_perf_badge = QLabel("ISR: -- µs")
        self.scope_perf_badge.setProperty("status", "neutral")
        c_lay.addWidget(self.scope_perf_badge)

        c_lay.addStretch(1)

        self.scope_thd_label = QLabel("THD: -- % | f1: -- Hz | H5: --% | H7: --%")
        self.scope_thd_label.setProperty("class", "mono")
        c_lay.addWidget(self.scope_thd_label)

        lay.addWidget(ctrl_card)

        plots_row = QHBoxLayout()
        plots_row.setSpacing(SPACING_MD)

        self.scope_wave_plot = pg.PlotWidget(title="Dạng sóng dòng 3 pha 16 kHz (Iu, Iv, Iw — A)")
        self.scope_wave_plot.addLegend(offset=(8, 8))
        self.scope_wave_plot.showGrid(x=True, y=True, alpha=0.25)
        self.scope_wave_plot.setLabel("left", "Dòng pha", units="A")
        self.scope_wave_plot.setLabel("bottom", "Thời gian", units="ms")
        self.scope_iu_curve = self.scope_wave_plot.plot(
            pen=pg.mkPen(PLOT_COLORS["U"], width=2.0), name="Iu (A)"
        )
        self.scope_iv_curve = self.scope_wave_plot.plot(
            pen=pg.mkPen(PLOT_COLORS["V"], width=2.0), name="Iv (A)"
        )
        self.scope_iw_curve = self.scope_wave_plot.plot(
            pen=pg.mkPen(PLOT_COLORS["W"], width=2.0), name="Iw (A)"
        )
        plots_row.addWidget(self.scope_wave_plot, 1)

        self.scope_fft_plot = pg.PlotWidget(title="Phổ FFT dòng pha Iu (Hann Window, 0–4 kHz) & THD")
        self.scope_fft_plot.addLegend(offset=(8, 8))
        self.scope_fft_plot.showGrid(x=True, y=True, alpha=0.25)
        self.scope_fft_plot.setLabel("left", "Biên độ", units="A")
        self.scope_fft_plot.setLabel("bottom", "Tần số", units="kHz")
        self.scope_fft_curve = self.scope_fft_plot.plot(
            pen=pg.mkPen(PLOT_COLORS["U"], width=2.2), name="|FFT(Iu)|"
        )
        plots_row.addWidget(self.scope_fft_plot, 1)

        lay.addLayout(plots_row, 1)

    @staticmethod
    def _mk_spin(lo: int, hi: int, val: int, suffix: str, step: int = 1) -> QSpinBox:
        sp = QSpinBox()
        sp.setRange(lo, hi)
        sp.setSingleStep(step)
        sp.setValue(val)
        sp.setSuffix(suffix)
        return sp

    def apply_plot_theme(self, tokens: dict[str, str]) -> None:
        for pw in (self.rpm_plot, self.dq_plot, self.scope_wave_plot, self.scope_fft_plot):
            pw.setBackground(tokens["plot_bg"])
            for axis_name in ("bottom", "left"):
                ax = pw.getAxis(axis_name)
                ax.setPen(pg.mkPen(tokens["plot_fg"]))
                ax.setTextPen(pg.mkPen(tokens["plot_fg"]))

    def _on_stop_clicked(self) -> None:
        self._scope_poll_timer.stop()
        self._scope_repair_timer.stop()
        self._pos_poll_timer.stop()
        self._scope_waiting_ready = False
        self._scope_repair_active = False
        self.stop_requested.emit()

    def _on_pos_zero_clicked(self) -> None:
        self.foc_pos_zero_requested.emit()
        self.foc_pos_info_requested.emit()

    def send_pos_preset(self, target_deg: float) -> None:
        self.mode_pos_radio.setChecked(True)
        self.pos_deg_spin.setValue(target_deg)
        self.start_foc()

    def _sync_mode_widgets(self) -> None:
        is_open = self.mode_open_radio.isChecked()
        is_iq = self.mode_iq_radio.isChecked()
        is_rpm = self.mode_rpm_radio.isChecked()
        is_pos = self.mode_pos_radio.isChecked()
        self.vq_spin.setEnabled(is_open)
        self.erpm_spin.setEnabled(is_open)
        self.iq_spin.setEnabled(is_iq)
        self.rpm_spin.setEnabled(is_rpm)
        self.pos_deg_spin.setEnabled(is_pos)
        self.sensor_combo.setEnabled((not is_open) and (not is_pos))
        self.dir_combo.setEnabled(is_open or is_rpm)
        if is_pos:
            enc_idx = self.sensor_combo.findData(FOC_SENSOR_MT6701)
            if enc_idx >= 0:
                self.sensor_combo.setCurrentIndex(enc_idx)

    def start_foc(self) -> None:
        sensor = int(self.sensor_combo.currentData())
        direction = int(self.dir_combo.currentData())
        if self.mode_open_radio.isChecked():
            self.foc_open_requested.emit(self.vq_spin.value(), self.erpm_spin.value(), direction)
        elif self.mode_iq_radio.isChecked():
            self.foc_iq_requested.emit(self.iq_spin.value(), sensor)
        elif self.mode_pos_radio.isChecked():
            target_mdeg = int(round(self.pos_deg_spin.value() * 1000.0))
            self.foc_pos_requested.emit(target_mdeg)
            self.foc_pos_info_requested.emit()
        else:
            self.foc_rpm_requested.emit(self.rpm_spin.value(), direction, sensor)

    def apply_tuning(self) -> None:
        # Only send FOC_CFG when IDLE so live PI/ADV/V4 updates never reset an active observer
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
        self.foc_v4_requested.emit(
            self.dob_bw_spin.value(),
            45,  # Default A2212 rotor inertia = 4.5e-6 kg*m^2 (45 * 0.1 ukg*m^2)
            self.mod_max_spin.value(),
        )
        self.foc_v5_requested.emit(
            self.dt_comp_spin.value(),
            self.h6_kr_spin.value(),
            True,
        )
        self.foc_pos_cfg_requested.emit(
            self.pos_kp_spin.value(),
            self.pos_ki_spin.value(),
            self.pos_kd_spin.value(),
            self.pos_max_rpm_spin.value(),
        )

    def reset_a2212_defaults(self) -> None:
        self.pp_spin.setValue(7)
        self.rs_spin.setValue(105)
        self.ls_spin.setValue(25)
        self.flux_spin.setValue(895)
        self.bw_spin.setValue(350)
        self.iq_max_spin.setValue(6000)
        self.obs_bw_spin.setValue(2000)
        self.spd_kp_spin.setValue(2000)
        self.spd_ki_spin.setValue(12000)
        self.slew_spin.setValue(6000)
        self.fw_spin.setValue(0)
        self.dob_bw_spin.setValue(15)
        self.mod_max_spin.setValue(900)
        self.dt_comp_spin.setValue(12)
        self.h6_kr_spin.setValue(700)
        self.pos_kp_spin.setValue(6000)
        self.pos_ki_spin.setValue(45000)
        self.pos_kd_spin.setValue(150)
        self.pos_max_rpm_spin.setValue(1500)
        self.fly_chk.setChecked(True)

    def _on_scope_avg_changed(self) -> None:
        avg = int(self.scope_avg_combo.currentData() or 1)
        if avg > 1:
            idx = self.scope_trig_combo.findData(SCOPE_TRIG_THETA0)
            if idx >= 0:
                self.scope_trig_combo.setCurrentIndex(idx)

    def request_scope_capture(self) -> None:
        decim = int(self.scope_decim_combo.currentData())
        avg = int(self.scope_avg_combo.currentData() or 1)
        if avg > 1:
            idx = self.scope_trig_combo.findData(SCOPE_TRIG_THETA0)
            if idx >= 0:
                self.scope_trig_combo.setCurrentIndex(idx)
        trig = int(self.scope_trig_combo.currentData())
        self._scope_fs_hz = 16000.0 / float(max(1, decim))
        self._scope_avg = avg
        self._scope_expected = 512
        self._scope_waiting_ready = True
        self._scope_repair_active = False
        self._scope_repair_rounds = 0
        self._scope_repair_timer.stop()
        self._scope_samples.clear()
        self._scope_by_idx.clear()
        self._scope_poll_ticks = 0
        self._set_badge(self.scope_status_badge, f"Scope: ARMED ({avg}×)...", "warning")
        self.foc_cap_requested.emit(decim, trig, avg)
        self.foc_cap_stat_requested.emit()
        self._scope_poll_timer.start()

    def _on_scope_poll_tick(self) -> None:
        self._scope_poll_ticks += 1
        max_ticks = 35 + 15 * max(0, self._scope_avg - 1)
        if self._scope_poll_ticks > max_ticks:
            self._scope_poll_timer.stop()
            self._scope_waiting_ready = False
            self._set_badge(self.scope_status_badge, "Scope: TIMEOUT", "warning")
            return
        self.foc_cap_stat_requested.emit()

    def update_scope_stat(self, extra: list[str]) -> None:
        """Handle OK,CAP_STAT,<state>,<count>,<decim>,<fs_hz>[,<avg>]."""
        if not self._scope_waiting_ready or len(extra) < 4:
            return
        try:
            state = int(extra[0])
            count = int(extra[1])
            fs_hz = int(extra[3])
            avg = int(extra[4]) if len(extra) >= 5 else self._scope_avg
        except ValueError:
            return
        if fs_hz > 0:
            self._scope_fs_hz = float(fs_hz)
        if avg in (1, 2, 4, 8):
            self._scope_avg = avg
        if state == 3:
            self._scope_waiting_ready = False
            self._scope_poll_timer.stop()
            self._scope_expected = max(1, count)
            self._set_badge(self.scope_status_badge, f"Scope: READY ({count}) — Dumping...", "warning")
            self._scope_samples.clear()
            self._scope_by_idx.clear()
            self.foc_cap_dump_requested.emit()
        elif state in (1, 2):
            self._set_badge(self.scope_status_badge, f"Scope: CAPTURING ({count}/512, {self._scope_avg}×)", "warning")

    def update_perf(self, extra: list[str]) -> None:
        """Handle OK,FOC_PERF,<last_0p1us>,<max_0p1us>,<overruns>,<dma_hz>."""
        if len(extra) < 3:
            return
        try:
            last_us = int(extra[0]) / 10.0
            max_us = int(extra[1]) / 10.0
            ovr = int(extra[2])
        except ValueError:
            return
        st = "danger" if ovr > 0 else "success"
        self._set_badge(self.scope_perf_badge, f"ISR: {last_us:.1f}/{max_us:.1f}µs | OVR:{ovr}", st)

    def on_scope_sample(self, samp: ScopeSample) -> None:
        if not (0 <= samp.idx < self._scope_expected):
            return
        if samp.idx == 0 and not self._scope_repair_active:
            self._scope_by_idx.clear()
        self._scope_by_idx[samp.idx] = samp
        if self._scope_repair_active and len(self._scope_by_idx) >= self._scope_expected:
            self._scope_repair_timer.stop()
            self._scope_repair_active = False
            self._finalize_scope_plot()

    def _start_scope_repair_batch(self) -> bool:
        missing = [i for i in range(self._scope_expected) if i not in self._scope_by_idx]
        if not missing or len(missing) > 32 or self._scope_repair_rounds >= 6:
            return False
        self._scope_repair_rounds += 1
        self._scope_repair_active = True
        self._set_badge(self.scope_status_badge, f"Scope: Bù {len(missing)} mẫu...", "warning")
        for idx in missing[:6]:  # Paced <= 6 cmds/round so firmware g_cmd_q never overflows
            self.foc_cap_get_requested.emit(idx)
        self._scope_repair_timer.start()
        return True

    def on_scope_dump_done(self, extra: list[str]) -> None:
        self._scope_poll_timer.stop()
        self._scope_waiting_ready = False
        if extra and extra[0].isdigit() and int(extra[0]) > 0:
            self._scope_expected = int(extra[0])
        if not self._scope_by_idx:
            self._scope_samples.clear()
            self._set_badge(self.scope_status_badge, "Scope: EMPTY", "neutral")
            return
        if self._start_scope_repair_batch():
            return
        self._finalize_scope_plot()

    def _on_scope_repair_timeout(self) -> None:
        if not self._scope_repair_active:
            return
        if self._start_scope_repair_batch():
            return
        self._scope_repair_active = False
        self._finalize_scope_plot()

    def _finalize_scope_plot(self) -> None:
        self._scope_samples = [self._scope_by_idx[k] for k in sorted(self._scope_by_idx.keys())]
        if not self._scope_samples:
            self._set_badge(self.scope_status_badge, "Scope: EMPTY", "neutral")
            return
        n = len(self._scope_samples)
        exp = self._scope_expected
        dt_ms = 1000.0 / max(1.0, self._scope_fs_hz)
        t_ms = np.array([s.idx * dt_ms for s in self._scope_samples], dtype=float)
        iu = np.array([s.iu_ma * 0.001 for s in self._scope_samples], dtype=float)
        iv = np.array([s.iv_ma * 0.001 for s in self._scope_samples], dtype=float)
        iw = np.array([s.iw_ma * 0.001 for s in self._scope_samples], dtype=float)

        self.scope_iu_curve.setData(t_ms, iu)
        self.scope_iv_curve.setData(t_ms, iv)
        self.scope_iw_curve.setData(t_ms, iw)

        f_khz, mag, f1_hz, thd_pct, h5_pct, h7_pct = compute_scope_fft_thd(iu, self._scope_fs_hz)
        mask = f_khz <= 4.0
        self.scope_fft_curve.setData(f_khz[mask], mag[mask])
        self.scope_thd_label.setText(
            f"THD: {thd_pct:.2f}% | f1: {f1_hz:.1f} Hz | H5: {h5_pct:.1f}% | H7: {h7_pct:.1f}%"
        )
        avg_tag = f", {self._scope_avg}×" if self._scope_avg > 1 else ""
        status = "success" if n >= exp else "warning"
        prefix = "DONE" if n >= exp else "INCOMPLETE"
        self._set_badge(
            self.scope_status_badge,
            f"Scope: {prefix} ({n}/{exp} @ {int(self._scope_fs_hz)} Hz{avg_tag})",
            status,
        )
        self.foc_perf_requested.emit(False)

    def on_scope_error(self, tag: str) -> None:
        self._scope_poll_timer.stop()
        self._scope_repair_timer.stop()
        self._scope_waiting_ready = False
        self._scope_repair_active = False
        self._set_badge(self.scope_status_badge, f"Scope Lỗi: {tag}", "warning")

    def update_nvm_status(self, ok: bool, tag: str, extra: list[str]) -> None:
        if ok and tag == "FOC_SAVE" and len(extra) >= 2:
            self.nvm_status_label.setText(f"NVM: Đã lưu (seq={extra[0]}, slot={extra[1]})")
        elif ok and tag == "FOC_LOAD" and len(extra) >= 2:
            self.nvm_status_label.setText(f"NVM: Đã nạp (seq={extra[0]}, slot={extra[1]})")
        elif ok and tag == "FOC_NVM_RESET":
            self.nvm_status_label.setText("NVM: Đã xóa Sector 5")
        elif not ok:
            self.nvm_status_label.setText(f"NVM Lỗi: {tag}")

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

    def update_pos_info(self, extra: list[str]) -> None:
        """Handle OK,POS_INFO,<pos_mdeg>,<tgt_mdeg>,<err_mdeg>,<kp>,<ki>,<kd>,<max_rpm>."""
        if len(extra) < 7:
            return
        try:
            pos_deg = int(extra[0]) / 1000.0
            tgt_deg = int(extra[1]) / 1000.0
            err_deg = int(extra[2]) / 1000.0
        except ValueError:
            return
        self.pos_label.setText(f"Pos: {pos_deg:+.2f}° / {tgt_deg:+.1f}° (e={err_deg:+.2f}°)")

    def update_foc(self, foc: FocFrame) -> None:
        self._foc_state = foc.state
        state_name = FOC_STATE_NAMES.get(foc.state, f"STATE {foc.state}")
        if foc.state in (FOC_STATE_CLOSED_IQ, FOC_STATE_CLOSED_RPM, FOC_STATE_CLOSED_POS):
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

        if foc.state == FOC_STATE_CLOSED_POS:
            if not self._pos_poll_timer.isActive():
                self._pos_poll_timer.start()
        elif self._pos_poll_timer.isActive():
            self._pos_poll_timer.stop()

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
