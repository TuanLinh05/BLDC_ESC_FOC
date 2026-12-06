"""Tab 2 — Stage 2: Static FET Switching (2A P-FET+ZCD, 2B N-FET Pull-up, 2C Cross-Phase Pairs)."""
from __future__ import annotations

from typing import Optional

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import (
    QComboBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from esc_gui.protocol import (
    STEP6_PAIRS,
    VALID_PHASES,
    TelemetryFrame,
    evaluate_hi_phase_check,
)
from esc_gui.theme import SPACING_MD, SPACING_SM, SPACING_XS, repolish


class TabFetTest(QWidget):
    phase_cmd_requested = pyqtSignal(str, str, int)   # phase, drive, pulse_ms
    pair_cmd_requested = pyqtSignal(str, str, int)    # hi_phase, lo_phase, pulse_ms
    all_off_requested = pyqtSignal()

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._last_hi_phase: Optional[str] = None

        root = QVBoxLayout(self)
        root.setContentsMargins(SPACING_MD, SPACING_MD, SPACING_MD, SPACING_MD)
        root.setSpacing(SPACING_MD)

        # Pulse duration bar + Safety reminder
        bar = QFrame()
        bar.setProperty("class", "card")
        bar_lay = QHBoxLayout(bar)
        bar_lay.setContentsMargins(SPACING_MD, SPACING_SM, SPACING_MD, SPACING_SM)
        bar_lay.setSpacing(SPACING_MD)

        bar_lay.addWidget(QLabel("Thời gian kích Auto-Pulse:"))
        self.pulse_combo = QComboBox()
        self.pulse_combo.addItem("500 ms (An toàn nhất)", 500)
        self.pulse_combo.addItem("2000 ms (Đủ thời gian đo đồng hồ)", 2000)
        self.pulse_combo.addItem("5000 ms (Đo nhiều điểm)", 5000)
        self.pulse_combo.addItem("Giữ liên tục (Có Watchdog 600ms)", 0)
        self.pulse_combo.setCurrentIndex(1)
        bar_lay.addWidget(self.pulse_combo)

        all_off_btn = QPushButton("TẮT HẾT 6 FET (ALL OFF)")
        all_off_btn.setProperty("class", "danger")
        all_off_btn.clicked.connect(self.all_off_requested)
        bar_lay.addWidget(all_off_btn)

        bar_lay.addStretch(1)
        self.kirchhoff_badge = QLabel("ΣI = I_U+I_V+I_W: -- mA")
        self.kirchhoff_badge.setProperty("status", "neutral")
        bar_lay.addWidget(self.kirchhoff_badge)
        root.addWidget(bar)

        # Live Bridge Status Card (Q1..Q6 + U_x + I_x + ZCD_x)
        bridge_card = QFrame()
        bridge_card.setProperty("class", "card")
        b_lay = QVBoxLayout(bridge_card)
        b_lay.setContentsMargins(SPACING_MD, SPACING_SM, SPACING_MD, SPACING_SM)
        b_lay.setSpacing(SPACING_SM)

        b_hdr = QLabel("Trạng thái cầu 3 pha thời gian thực (Khóa cứng không trùng dẫn HI+LO)")
        b_hdr.setProperty("class", "headline-sm")
        b_lay.addWidget(b_hdr)

        grid = QGridLayout()
        grid.setSpacing(SPACING_SM)
        for col, h in enumerate(("Pha", "FET P (High-Side)", "FET N (Low-Side)", "Điều khiển độc quyền", "Đo trực tiếp")):
            lbl = QLabel(h)
            lbl.setProperty("class", "label-md")
            grid.addWidget(lbl, 0, col)

        self.hi_badges: list[QLabel] = []
        self.lo_badges: list[QLabel] = []
        self.phase_readouts: list[QLabel] = []

        fet_names = (("Q1 (IRF4905)", "Q2 (IRF3205)"), ("Q3 (IRF4905)", "Q4 (IRF3205)"), ("Q5 (IRF4905)", "Q6 (IRF3205)"))
        for idx, ph in enumerate(VALID_PHASES):
            ph_lbl = QLabel(f"PHA {ph}")
            ph_lbl.setProperty("class", "headline-sm")
            grid.addWidget(ph_lbl, idx + 1, 0)

            hb = QLabel(f"{fet_names[idx][0]}: OFF")
            hb.setProperty("status", "neutral")
            hb.setAlignment(Qt.AlignmentFlag.AlignCenter)
            grid.addWidget(hb, idx + 1, 1)
            self.hi_badges.append(hb)

            lb = QLabel(f"{fet_names[idx][1]}: OFF")
            lb.setProperty("status", "neutral")
            lb.setAlignment(Qt.AlignmentFlag.AlignCenter)
            grid.addWidget(lb, idx + 1, 2)
            self.lo_badges.append(lb)

            btn_row = QHBoxLayout()
            btn_row.setSpacing(SPACING_XS)
            b_off = QPushButton("OFF")
            b_hi = QPushButton(f"HI_{ph} (P)")
            b_lo = QPushButton(f"LO_{ph} (N)")
            b_off.clicked.connect(lambda _=False, p=ph: self._emit_phase(p, "OFF"))
            b_hi.clicked.connect(lambda _=False, p=ph: self.send_hi_preset(p))
            b_lo.clicked.connect(lambda _=False, p=ph: self.send_lo_preset(p))
            btn_row.addWidget(b_off)
            btn_row.addWidget(b_hi)
            btn_row.addWidget(b_lo)
            grid.addLayout(btn_row, idx + 1, 3)

            ro = QLabel("V_pin=--- V | I=--- mA | ZCD=-")
            ro.setProperty("class", "mono")
            grid.addWidget(ro, idx + 1, 4)
            self.phase_readouts.append(ro)

        b_lay.addLayout(grid)
        root.addWidget(bridge_card)

        # Stage 2A / 2B / 2C Guided Presets
        presets_row = QHBoxLayout()
        presets_row.setSpacing(SPACING_MD)

        # 2A: High-side + ZCD auto-verify
        c2a = QFrame()
        c2a.setProperty("class", "card")
        l2a = QVBoxLayout(c2a)
        l2a.setContentsMargins(SPACING_MD, SPACING_SM, SPACING_MD, SPACING_SM)
        l2a.setSpacing(SPACING_SM)
        h2a = QLabel("Bước 2A: Test FET P + Cầu phân áp + LM339 ZCD")
        h2a.setProperty("class", "headline-sm")
        l2a.addWidget(h2a)
        d2a = QLabel(
            "Không gắn motor. Kích đơn pha HI_x → đo MOTOR_x–GND = +12V, Gate Q_P ≈ 0V. "
            "Trên GUI: V_pin ≈ 2.075V (giảm ~10.7% do R39–R41 10kΩ), 2 pha kia ≈ 0.15V, ZCD nhảy đúng bit pha đó!"
        )
        d2a.setProperty("class", "muted")
        d2a.setWordWrap(True)
        l2a.addWidget(d2a)

        r2a = QHBoxLayout()
        for ph in VALID_PHASES:
            b = QPushButton(f"Test HI_{ph}")
            b.setProperty("class", "primary")
            b.clicked.connect(lambda _=False, p=ph: self.send_hi_preset(p))
            r2a.addWidget(b)
        l2a.addLayout(r2a)

        self.zcd_check_badge = QLabel("Chờ kích HI_U / HI_V / HI_W...")
        self.zcd_check_badge.setProperty("status", "neutral")
        l2a.addWidget(self.zcd_check_badge)
        presets_row.addWidget(c2a, 1)

        # 2B: Low-side pull-up guide
        c2b = QFrame()
        c2b.setProperty("class", "card")
        l2b = QVBoxLayout(c2b)
        l2b.setContentsMargins(SPACING_MD, SPACING_SM, SPACING_MD, SPACING_SM)
        l2b.setSpacing(SPACING_SM)
        h2b = QLabel("Bước 2B: Test FET N (Lưu ý KHÔNG ra -12V vs GND!)")
        h2b.setProperty("class", "headline-sm")
        l2b.addWidget(h2b)
        d2b = QLabel(
            "Mạch nguồn đơn 0..12V nên đo MOTOR_x–GND khi mở FET N sẽ ra 0V (không phải -12V). "
            "Gắn trở pull-up 1 kΩ (≥0.25W) từ +12V vào MOTOR_x: khi OFF ≈ 11.1V, khi bấm LO_x sụp về 0.00V & Gate Q_N ≈ 12V."
        )
        d2b.setProperty("class", "muted")
        d2b.setWordWrap(True)
        l2b.addWidget(d2b)

        r2b = QHBoxLayout()
        for ph in VALID_PHASES:
            b = QPushButton(f"Test LO_{ph}")
            b.clicked.connect(lambda _=False, p=ph: self.send_lo_preset(p))
            r2b.addWidget(b)
        l2b.addLayout(r2b)
        l2b.addStretch(1)
        presets_row.addWidget(c2b, 1)

        root.addLayout(presets_row)

        # 2C: Cross-Phase 6-Step Pairs (+12V / -12V across phases + INA240 load verification)
        c2c = QFrame()
        c2c.setProperty("class", "card")
        l2c = QVBoxLayout(c2c)
        l2c.setContentsMargins(SPACING_MD, SPACING_SM, SPACING_MD, SPACING_SM)
        l2c.setSpacing(SPACING_SM)
        h2c = QLabel("Bước 2C: Test 6 cặp chéo pha (Ra đúng +12V / -12V giữa 2 pha & kiểm tra dấu INA240)")
        h2c.setProperty("class", "headline-sm")
        l2c.addWidget(h2c)
        d2c = QLabel(
            "Mắc tải thử 10 Ω/20W hoặc bóng đèn 12V 15–21W giữa 2 pha (VD: U–V). "
            "Bấm U+V- đo V(U-V) = +12V; bấm V+U- đo V(U-V) = -12V; kiểm tra I_Total khớp dòng nguồn & I_HI = -I_LO."
        )
        d2c.setProperty("class", "muted")
        d2c.setWordWrap(True)
        l2c.addWidget(d2c)

        pair_row = QHBoxLayout()
        pair_row.setSpacing(SPACING_XS)
        for hi_ph, lo_ph in STEP6_PAIRS:
            b = QPushButton(f"HI_{hi_ph} + LO_{lo_ph}")
            b.clicked.connect(lambda _=False, h=hi_ph, l=lo_ph: self.send_pair_preset(h, l))
            pair_row.addWidget(b)
        l2c.addLayout(pair_row)
        root.addWidget(c2c)
        root.addStretch(1)

    def current_pulse_ms(self) -> int:
        return int(self.pulse_combo.currentData())

    def _emit_phase(self, phase: str, drive: str) -> None:
        self._last_hi_phase = phase if drive == "HI" else None
        self.phase_cmd_requested.emit(phase, drive, self.current_pulse_ms())

    def send_hi_preset(self, phase: str) -> None:
        self._last_hi_phase = phase
        self.all_off_requested.emit()
        self.phase_cmd_requested.emit(phase, "HI", self.current_pulse_ms())

    def send_lo_preset(self, phase: str) -> None:
        self._last_hi_phase = None
        self.all_off_requested.emit()
        self.phase_cmd_requested.emit(phase, "LO", self.current_pulse_ms())

    def send_pair_preset(self, hi_phase: str, lo_phase: str) -> None:
        self._last_hi_phase = None
        self.pair_cmd_requested.emit(hi_phase, lo_phase, self.current_pulse_ms())

    def update_telemetry(self, tel: TelemetryFrame) -> None:
        pins = tel.v_pin_mv
        zcd = tel.zcd_bits()
        fet_names = (("Q1", "Q2"), ("Q3", "Q4"), ("Q5", "Q6"))

        for idx in range(3):
            hi_on = tel.fet_bit(idx, high_side=True)
            lo_on = tel.fet_bit(idx, high_side=False)
            self._set_badge(
                self.hi_badges[idx],
                f"{fet_names[idx][0]} (P): {'ON' if hi_on else 'OFF'}",
                "danger" if hi_on else "neutral",
            )
            self._set_badge(
                self.lo_badges[idx],
                f"{fet_names[idx][1]} (N): {'ON' if lo_on else 'OFF'}",
                "warning" if lo_on else "neutral",
            )
            self.phase_readouts[idx].setText(
                f"V_pin={pins[5 + idx]/1000.0:.3f}V | I={tel.i_phase_ma[idx]:+d}mA | ZCD={zcd[idx]}"
            )

        k_err = tel.kirchhoff_err_ma
        k_st = "success" if abs(k_err) <= 120 else "warning"
        self._set_badge(self.kirchhoff_badge, f"ΣI = I_U+I_V+I_W: {k_err:+d} mA", k_st)

        if self._last_hi_phase is not None and tel.mode == 1:
            res = evaluate_hi_phase_check(tel, self._last_hi_phase)
            if res["pass"]:
                self._set_badge(
                    self.zcd_check_badge,
                    f"ĐẠT 2A (HI_{res['phase']}): V_pin={res['actual_pin_mv']}mV "
                    f"(kỳ vọng ~{res['expected_pin_mv']}mV), ZCD={zcd}",
                    "success",
                )
            else:
                self._set_badge(
                    self.zcd_check_badge,
                    f"KIỂM TRA HI_{res['phase']}: V_pin={res['actual_pin_mv']}mV "
                    f"(kỳ vọng ~{res['expected_pin_mv']}mV), ZCD={zcd}",
                    "warning",
                )

    @staticmethod
    def _set_badge(label: QLabel, text: str, status: str) -> None:
        label.setText(text)
        if label.property("status") != status:
            label.setProperty("status", status)
            repolish(label)
