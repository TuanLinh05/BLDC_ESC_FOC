"""Tab 3 & 4 — Stage 3: TIM1 Complementary PWM + Dead-Time & Stage 4: Open-Loop 6-Step."""
from __future__ import annotations

from typing import Optional

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSlider,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from esc_gui.protocol import TelemetryFrame
from esc_gui.theme import SPACING_MD, SPACING_SM, repolish


class TabPwmStep(QWidget):
    pwm_start_requested = pyqtSignal(str, int, int, int)  # target, duty_pm, freq_hz, dt_ns
    step6_start_requested = pyqtSignal(int, int, int)     # duty_pm, step_ms, dir
    stop_requested = pyqtSignal()

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        root = QVBoxLayout(self)
        root.setContentsMargins(SPACING_MD, SPACING_MD, SPACING_MD, SPACING_MD)
        root.setSpacing(SPACING_MD)

        # Card 1: Stage 3 — TIM1 Complementary PWM & Hardware BDTR Dead-Time
        pwm_card = QFrame()
        pwm_card.setProperty("class", "card")
        pl = QVBoxLayout(pwm_card)
        pl.setContentsMargins(SPACING_MD, SPACING_MD, SPACING_MD, SPACING_MD)
        pl.setSpacing(SPACING_SM)

        p_hdr = QLabel("Giai đoạn 3: Test TIM1 Complementary PWM + Dead-Time phần cứng (BDTR)")
        p_hdr.setProperty("class", "headline-sm")
        pl.addWidget(p_hdr)

        p_note = QLabel(
            "PA8/PB13 (TIM1_CH1/1N), PA9/PB14 (CH2/2N), PA10/PB15 (CH3/3N). "
            "IRF4905 (Qg≤180nC) & IRF3205 (Qg≤146nC): bắt đầu an toàn ở Dead-Time = 1000 ns, Duty ≤ 30%."
        )
        p_note.setProperty("class", "muted")
        p_note.setWordWrap(True)
        pl.addWidget(p_note)

        grid = QGridLayout()
        grid.setSpacing(SPACING_SM)

        self.pwm_target = QComboBox()
        for label, val in (
            ("Pha U (PA8 / PB13)", "U"),
            ("Pha V (PA9 / PB14)", "V"),
            ("Pha W (PA10 / PB15)", "W"),
            ("Cả 3 pha (U, V, W)", "ALL"),
        ):
            self.pwm_target.addItem(label, val)

        self.freq_spin = QSpinBox()
        self.freq_spin.setRange(5000, 25000)
        self.freq_spin.setSingleStep(1000)
        self.freq_spin.setValue(16000)
        self.freq_spin.setSuffix(" Hz")

        self.dt_spin = QSpinBox()
        self.dt_spin.setRange(500, 3000)
        self.dt_spin.setSingleStep(100)
        self.dt_spin.setValue(1000)
        self.dt_spin.setSuffix(" ns")

        self.duty_slider = QSlider(Qt.Orientation.Horizontal)
        self.duty_slider.setRange(10, 300)  # Default capped at 30.0%
        self.duty_slider.setValue(200)
        self.duty_label = QLabel("20.0 %")
        self.duty_label.setProperty("class", "mono")
        self.duty_slider.valueChanged.connect(lambda v: self.duty_label.setText(f"{v / 10.0:.1f} %"))

        self.unlock_duty_cb = QCheckBox("Mở khóa trần Duty > 30% (cần tăng trần Duty ở Tab 1)")
        self.unlock_duty_cb.toggled.connect(
            lambda on: self.duty_slider.setMaximum(900 if on else 300)
        )

        grid.addWidget(QLabel("Pha xuất PWM:"), 0, 0)
        grid.addWidget(self.pwm_target, 0, 1)
        grid.addWidget(QLabel("Tần số TIM1:"), 0, 2)
        grid.addWidget(self.freq_spin, 0, 3)

        grid.addWidget(QLabel("Dead-Time BDTR:"), 1, 0)
        grid.addWidget(self.dt_spin, 1, 1)
        grid.addWidget(QLabel("Duty Cycle:"), 1, 2)
        duty_row = QHBoxLayout()
        duty_row.addWidget(self.duty_slider, 1)
        duty_row.addWidget(self.duty_label)
        grid.addLayout(duty_row, 1, 3)

        pl.addLayout(grid)
        pl.addWidget(self.unlock_duty_cb)

        pwm_btns = QHBoxLayout()
        pwm_btns.setSpacing(SPACING_SM)
        self.pwm_start_btn = QPushButton("Bắt đầu PWM (TIM1)")
        self.pwm_start_btn.setProperty("class", "primary")
        self.pwm_start_btn.clicked.connect(self.start_pwm)
        pwm_btns.addWidget(self.pwm_start_btn)

        self.pwm_stop_btn = QPushButton("Dừng PWM (ALL OFF)")
        self.pwm_stop_btn.setProperty("class", "danger")
        self.pwm_stop_btn.clicked.connect(self.stop_requested)
        pwm_btns.addWidget(self.pwm_stop_btn)
        pwm_btns.addStretch(1)
        pl.addLayout(pwm_btns)

        root.addWidget(pwm_card)

        # Card 2: Stage 4 — Low-speed Open-Loop 6-Step BLDC Tester
        s6_card = QFrame()
        s6_card.setProperty("class", "card")
        sl = QVBoxLayout(s6_card)
        sl.setContentsMargins(SPACING_MD, SPACING_MD, SPACING_MD, SPACING_MD)
        sl.setSpacing(SPACING_SM)

        s_hdr = QLabel("Giai đoạn 4: Chạy thử động cơ BLDC vòng hở 6-Step (High-Side PWM Chop)")
        s_hdr.setProperty("class", "headline-sm")
        sl.addWidget(s_hdr)

        s_note = QLabel(
            "Chỉ gắn motor sau khi GĐ 1–3 đã ĐẠT. Đặt giới hạn dòng nguồn bench 1.5–2A, "
            "bắt đầu ở Duty 10–15%, bước 30–60 ms để quan sát motor quay êm và 3 ngõ ZCD đảo đều."
        )
        s_note.setProperty("class", "muted")
        s_note.setWordWrap(True)
        sl.addWidget(s_note)

        sgrid = QGridLayout()
        sgrid.setSpacing(SPACING_SM)

        self.s6_duty = QSpinBox()
        self.s6_duty.setRange(50, 300)
        self.s6_duty.setSingleStep(10)
        self.s6_duty.setValue(120)
        self.s6_duty.setSuffix(" ‰ (12%)")
        self.s6_duty.valueChanged.connect(
            lambda v: self.s6_duty.setSuffix(f" ‰ ({v / 10.0:.1f}%)")
        )

        self.s6_step_ms = QSpinBox()
        self.s6_step_ms.setRange(5, 500)
        self.s6_step_ms.setSingleStep(5)
        self.s6_step_ms.setValue(40)
        self.s6_step_ms.setSuffix(" ms/step")

        self.s6_dir = QComboBox()
        self.s6_dir.addItem("Thuận chiều (CW: 0→5)", 0)
        self.s6_dir.addItem("Ngược chiều (CCW: 5→0)", 1)

        sgrid.addWidget(QLabel("Duty 6-Step:"), 0, 0)
        sgrid.addWidget(self.s6_duty, 0, 1)
        sgrid.addWidget(QLabel("Chu kỳ bước:"), 0, 2)
        sgrid.addWidget(self.s6_step_ms, 0, 3)
        sgrid.addWidget(QLabel("Chiều quay:"), 1, 0)
        sgrid.addWidget(self.s6_dir, 1, 1)
        sl.addLayout(sgrid)

        s6_btns = QHBoxLayout()
        s6_btns.setSpacing(SPACING_SM)
        self.s6_start_btn = QPushButton("Chạy 6-Step Open-Loop")
        self.s6_start_btn.setProperty("class", "primary")
        self.s6_start_btn.clicked.connect(self.start_step6)
        s6_btns.addWidget(self.s6_start_btn)

        self.s6_stop_btn = QPushButton("Dừng Motor (ALL OFF)")
        self.s6_stop_btn.setProperty("class", "danger")
        self.s6_stop_btn.clicked.connect(self.stop_requested)
        s6_btns.addWidget(self.s6_stop_btn)
        s6_btns.addStretch(1)

        self.s6_zcd_label = QLabel("ZCD (U,V,W): (-, -, -) | I_Tot: -- mA")
        self.s6_zcd_label.setProperty("status", "neutral")
        s6_btns.addWidget(self.s6_zcd_label)
        sl.addLayout(s6_btns)

        root.addWidget(s6_card)
        root.addStretch(1)

    def start_pwm(self) -> None:
        self.pwm_start_requested.emit(
            str(self.pwm_target.currentData()),
            int(self.duty_slider.value()),
            int(self.freq_spin.value()),
            int(self.dt_spin.value()),
        )

    def start_step6(self) -> None:
        self.step6_start_requested.emit(
            int(self.s6_duty.value()),
            int(self.s6_step_ms.value()),
            int(self.s6_dir.currentData()),
        )

    def update_telemetry(self, tel: TelemetryFrame) -> None:
        z = tel.zcd_bits()
        self.s6_zcd_label.setText(f"ZCD (U,V,W): {z} | I_Tot: {tel.i_total_ma:+d} mA")
        st = "warning" if tel.mode in (2, 3) else "neutral"
        if self.s6_zcd_label.property("status") != st:
            self.s6_zcd_label.setProperty("status", st)
            repolish(self.s6_zcd_label)
