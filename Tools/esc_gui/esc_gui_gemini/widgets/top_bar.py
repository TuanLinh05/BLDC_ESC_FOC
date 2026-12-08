"""Single-line Gallery Top Bar for Connection, Safety Status, and E-STOP."""
from __future__ import annotations

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import (
    QComboBox,
    QDoubleSpinBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from esc_gui.protocol import ESC_MODE_FAULT, ESC_MODE_FOC, ESC_MODE_IDLE, ESC_MODE_SENSORLESS, TelemetryFrame, decode_faults
from esc_gui.simulator import LoadPreset
from esc_gui_gemini.theme import SPACING_MD, SPACING_SM, set_status_badge


class GeminiTopBar(QFrame):
    connect_clicked = pyqtSignal()
    refresh_clicked = pyqtSignal()
    estop_clicked = pyqtSignal()
    clear_fault_clicked = pyqtSignal()
    mock_load_changed = pyqtSignal(object)
    mock_vbus_changed = pyqtSignal(float)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setProperty("role", "topBar")
        self.setFixedHeight(56)

        row = QHBoxLayout(self)
        row.setContentsMargins(12, 6, 12, 6)
        row.setSpacing(6)

        # Clean editorial wordmark (no floating decorative icons)
        brand_col = QVBoxLayout()
        brand_col.setSpacing(0)
        title = QLabel("BLDC ESC Studio")
        title.setProperty("role", "masthead")
        sub = QLabel("STM32F401 - 6-Step & FOC")
        sub.setProperty("role", "muted")
        brand_col.addWidget(title)
        brand_col.addWidget(sub)
        row.addLayout(brand_col)

        row.addSpacing(2)
        div = QFrame()
        div.setProperty("role", "vHairline")
        div.setFixedHeight(26)
        row.addWidget(div)
        row.addSpacing(2)

        self.port_combo = QComboBox()
        self.port_combo.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.port_combo.setMinimumContentsLength(10)
        self.port_combo.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Fixed)
        self.port_combo.setMaximumWidth(215)
        self.port_combo.setFixedHeight(32)
        row.addWidget(self.port_combo, 1)

        self.refresh_btn = QPushButton("Quét")
        self.refresh_btn.setFixedHeight(32)
        self.refresh_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.refresh_btn.clicked.connect(self.refresh_clicked)
        row.addWidget(self.refresh_btn)

        self.connect_btn = QPushButton("Kết nối")
        self.connect_btn.setProperty("role", "primary")
        self.connect_btn.setFixedHeight(32)
        self.connect_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.connect_btn.clicked.connect(self.connect_clicked)
        row.addWidget(self.connect_btn)

        self.mock_load_combo = QComboBox()
        self.mock_load_combo.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.mock_load_combo.setMinimumContentsLength(8)
        self.mock_load_combo.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Fixed)
        self.mock_load_combo.setMaximumWidth(158)
        self.mock_load_combo.setFixedHeight(32)
        for preset in LoadPreset:
            self.mock_load_combo.addItem(preset.value, preset)
        motor_idx = self.mock_load_combo.findData(LoadPreset.A2212_MOTOR)
        if motor_idx >= 0:
            self.mock_load_combo.setCurrentIndex(motor_idx)
        self.mock_load_combo.currentIndexChanged.connect(
            lambda: self.mock_load_changed.emit(self.mock_load_combo.currentData())
        )
        row.addWidget(self.mock_load_combo, 1)

        self.mock_vbus_spin = QDoubleSpinBox()
        self.mock_vbus_spin.setRange(0.0, 17.0)
        self.mock_vbus_spin.setSingleStep(0.5)
        self.mock_vbus_spin.setValue(12.0)
        self.mock_vbus_spin.setSuffix(" V")
        self.mock_vbus_spin.setFixedHeight(32)
        self.mock_vbus_spin.setFixedWidth(84)
        self.mock_vbus_spin.valueChanged.connect(self.mock_vbus_changed)
        row.addWidget(self.mock_vbus_spin)

        row.addStretch(1)

        self.status_badge = QLabel("Chờ kết nối")
        self.status_badge.setProperty("status", "neutral")
        row.addWidget(self.status_badge)

        self.clear_fault_btn = QPushButton("Xóa lỗi")
        self.clear_fault_btn.setFixedHeight(32)
        self.clear_fault_btn.setEnabled(False)
        self.clear_fault_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.clear_fault_btn.clicked.connect(self.clear_fault_clicked)
        row.addWidget(self.clear_fault_btn)

        self.estop_btn = QPushButton("E-STOP [SPACE]")
        self.estop_btn.setProperty("role", "estop")
        self.estop_btn.setFixedHeight(34)
        self.estop_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.estop_btn.clicked.connect(self.estop_clicked)
        row.addWidget(self.estop_btn)

        self.set_mock_controls_visible(False)

    def set_mock_controls_visible(self, visible: bool) -> None:
        self.mock_load_combo.setVisible(visible)
        self.mock_vbus_spin.setVisible(visible)

    def set_connected_state(self, connected: bool, is_mock: bool) -> None:
        self.connect_btn.setText("Ngắt" if connected else "Kết nối")
        self.port_combo.setEnabled(not connected)
        self.refresh_btn.setEnabled(not connected)
        self.set_mock_controls_visible(connected and is_mock)
        if not connected:
            set_status_badge(self.status_badge, "Chờ kết nối", "neutral")
            self.clear_fault_btn.setEnabled(False)
        else:
            set_status_badge(self.status_badge, "Sẵn sàng", "info")

    def update_telemetry(self, tel: TelemetryFrame) -> None:
        if tel.mode == ESC_MODE_FAULT or tel.fault_mask != 0:
            faults = ", ".join(decode_faults(tel.fault_mask))
            set_status_badge(self.status_badge, f"Fault: {faults}", "danger")
            self.clear_fault_btn.setEnabled(True)
            return

        self.clear_fault_btn.setEnabled(False)
        if tel.mode == ESC_MODE_IDLE:
            set_status_badge(self.status_badge, "IDLE (An toàn)", "success")
        elif tel.mode == ESC_MODE_SENSORLESS:
            set_status_badge(self.status_badge, "6-Step BEMF", "info")
        elif tel.mode == ESC_MODE_FOC:
            set_status_badge(self.status_badge, "FOC SVPWM", "info")
        else:
            set_status_badge(self.status_badge, f"Mode ({tel.mode})", "warning")
