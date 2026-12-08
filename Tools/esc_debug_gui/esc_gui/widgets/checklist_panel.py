"""Right-side Bring-Up Checklist (Stages 0-4) and Raw USB CDC Protocol Console."""
from __future__ import annotations

from PyQt6.QtCore import pyqtSignal
from PyQt6.QtWidgets import (
    QCheckBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from esc_gui.protocol import (
    FOC_SENSOR_MT6701,
    FOC_STATE_CLOSED_IQ,
    FOC_STATE_CLOSED_POS,
    FOC_STATE_CLOSED_RPM,
    SL_STATE_CLOSED,
    FocFrame,
    SensorlessFrame,
    TelemetryFrame,
    evaluate_hi_phase_check,
    evaluate_idle_sensors,
)
from esc_gui.theme import SPACING_MD, SPACING_SM, SPACING_XS

CHECKLIST_ITEMS = (
    ("s0_pwr", "GĐ 0: Nguồn 12V (0.02A), 5V, 3.3V & Gate nghỉ (P=12V, N=0V)"),
    ("s1_sen", "GĐ 1: Cảm biến không tải (U_12V ~12V, 4×INA240 ~1.65V)"),
    ("s1_cal", "GĐ 1: Hiệu chuẩn 0A (CAL_ZERO) đạt chuẩn"),
    ("s2a_u", "GĐ 2A: Kích HI_U → MOTOR_U=12V, U_U≈2.08V, ZCD=(1,0,0)"),
    ("s2a_v", "GĐ 2A: Kích HI_V → MOTOR_V=12V, U_V≈2.08V, ZCD=(0,1,0)"),
    ("s2a_w", "GĐ 2A: Kích HI_W → MOTOR_W=12V, U_W≈2.08V, ZCD=(0,0,1)"),
    ("s2b_n", "GĐ 2B: Test FET N (LO_U/V/W) với trở pull-up 1 kΩ (11.1V → 0V)"),
    ("s2c_pair", "GĐ 2C: Test cặp chéo + tải nhẹ (V_UV = ±12V, dấu INA240, ΣI≈0)"),
    ("s3_pwm", "GĐ 3: TIM1 PWM 16 kHz, Dead-time 1000 ns (FET mát, không trùng dẫn)"),
    ("s4_step6", "GĐ 4: Quay thử 6-Step Open-Loop (duty 10–15%) + quan sát ZCD"),
    ("s5_sl", "GĐ 5: Sensorless 6-Step BEMF Closed-Loop khóa mượt (A2212)"),
    ("s6_foc", "GĐ 6: FOC 20 kHz SVPWM vòng kín (Id≈0, Observer / MT6701)"),
)


class ChecklistConsolePanel(QWidget):
    manual_command = pyqtSignal(str)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setMinimumWidth(320)
        self.setMaximumWidth(380)

        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(SPACING_MD)

        # Card 1: Bring-Up Checklist
        chk_card = QFrame()
        chk_card.setProperty("class", "card")
        chk_lay = QVBoxLayout(chk_card)
        chk_lay.setContentsMargins(SPACING_MD, SPACING_MD, SPACING_MD, SPACING_MD)
        chk_lay.setSpacing(SPACING_XS + 2)

        hdr = QLabel("Lộ trình Bring-Up, Sensorless & FOC (GĐ 0 → 6)")
        hdr.setProperty("class", "headline-sm")
        chk_lay.addWidget(hdr)

        hint = QLabel("Tự động đánh dấu các bước có thể xác minh qua Telemetry:")
        hint.setProperty("class", "muted")
        hint.setWordWrap(True)
        chk_lay.addWidget(hint)

        self.checks: dict[str, QCheckBox] = {}
        for key, text in CHECKLIST_ITEMS:
            cb = QCheckBox(text)
            if key == "s0_pwr":
                cb.setChecked(True)  # User already verified 12V / 0.02A
            chk_lay.addWidget(cb)
            self.checks[key] = cb

        root.addWidget(chk_card)

        # Card 2: Raw Protocol Console
        con_card = QFrame()
        con_card.setProperty("class", "card")
        con_lay = QVBoxLayout(con_card)
        con_lay.setContentsMargins(SPACING_MD, SPACING_MD, SPACING_MD, SPACING_MD)
        con_lay.setSpacing(SPACING_SM)

        top_row = QHBoxLayout()
        con_hdr = QLabel("USB CDC Console (ASCII + CRC8)")
        con_hdr.setProperty("class", "headline-sm")
        top_row.addWidget(con_hdr)
        top_row.addStretch()
        clr_btn = QPushButton("Xóa log")
        clr_btn.clicked.connect(self.clear_log)
        top_row.addWidget(clr_btn)
        con_lay.addLayout(top_row)

        self.console = QPlainTextEdit()
        self.console.setReadOnly(True)
        self.console.setProperty("class", "console")
        self.console.setMaximumBlockCount(400)
        con_lay.addWidget(self.console, 1)

        in_row = QHBoxLayout()
        in_row.setSpacing(SPACING_XS)
        self.cmd_input = QLineEdit()
        self.cmd_input.setPlaceholderText("VD: INFO, PHASE,U,HI,500, STOP...")
        self.cmd_input.returnPressed.connect(self._send_manual)
        in_row.addWidget(self.cmd_input, 1)
        send_btn = QPushButton("Gửi")
        send_btn.setProperty("class", "primary")
        send_btn.clicked.connect(self._send_manual)
        in_row.addWidget(send_btn)
        con_lay.addLayout(in_row)

        root.addWidget(con_card, 1)

    def _send_manual(self) -> None:
        text = self.cmd_input.text().strip()
        if text:
            self.manual_command.emit(text)
            self.cmd_input.clear()

    def append_log(self, direction: str, text: str) -> None:
        self.console.appendPlainText(f"[{direction}] {text}")

    def clear_log(self) -> None:
        self.console.clear()

    def mark_done(self, key: str) -> None:
        if key in self.checks:
            self.checks[key].setChecked(True)

    def auto_evaluate_telemetry(self, tel: TelemetryFrame) -> None:
        if tel.mode == 0 and evaluate_idle_sensors(tel)["all_pass"]:
            self.mark_done("s1_sen")
        elif tel.mode == 1:
            for ph, key, bit in (("U", "s2a_u", 0x01), ("V", "s2a_v", 0x04), ("W", "s2a_w", 0x10)):
                if tel.fet_mask == bit and evaluate_hi_phase_check(tel, ph)["pass"]:
                    self.mark_done(key)
            if abs(tel.i_total_ma) >= 800 and abs(tel.kirchhoff_err_ma) <= 150:
                self.mark_done("s2c_pair")
        elif tel.mode == 2 and tel.fault_mask == 0:
            self.mark_done("s3_pwm")
        elif tel.mode == 3 and tel.fault_mask == 0:
            self.mark_done("s4_step6")

    def auto_evaluate_sensorless(self, sl: SensorlessFrame) -> None:
        if sl.state == SL_STATE_CLOSED and sl.zcd_locks >= 10:
            self.mark_done("s5_sl")

    def auto_evaluate_foc(self, foc: FocFrame) -> None:
        if foc.state in (FOC_STATE_CLOSED_IQ, FOC_STATE_CLOSED_RPM, FOC_STATE_CLOSED_POS) and (
            foc.obs_locked or foc.sensor_mode == FOC_SENSOR_MT6701
        ):
            self.mark_done("s6_foc")
