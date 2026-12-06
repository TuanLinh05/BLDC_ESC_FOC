"""Global Safety Top Bar (64px) — Connection, Live Telemetry Pills, Fault Banner & E-STOP."""
from __future__ import annotations

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import (
    QComboBox,
    QDoubleSpinBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QWidget,
)

from esc_gui.protocol import ESC_MODE_FAULT, MODE_NAMES, TelemetryFrame, decode_faults
from esc_gui.simulator import LoadPreset
from esc_gui.theme import SPACING_MD, SPACING_SM, repolish


class SafetyTopBar(QFrame):
    connect_clicked = pyqtSignal()
    refresh_clicked = pyqtSignal()
    estop_clicked = pyqtSignal()
    clear_fault_clicked = pyqtSignal()
    theme_clicked = pyqtSignal()
    mock_load_changed = pyqtSignal(object)
    mock_vbus_changed = pyqtSignal(float)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setProperty("class", "topBar")
        self.setFixedHeight(64)

        row = QHBoxLayout(self)
        row.setContentsMargins(SPACING_MD, SPACING_SM, SPACING_MD, SPACING_SM)
        row.setSpacing(SPACING_SM)

        # Port & Connect controls
        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(210)
        self.port_combo.setFixedHeight(36)
        row.addWidget(self.port_combo)

        self.refresh_btn = QPushButton("Quét COM")
        self.refresh_btn.setFixedHeight(36)
        self.refresh_btn.clicked.connect(self.refresh_clicked)
        row.addWidget(self.refresh_btn)

        self.connect_btn = QPushButton("Kết nối")
        self.connect_btn.setProperty("class", "primary")
        self.connect_btn.setFixedHeight(36)
        self.connect_btn.clicked.connect(self.connect_clicked)
        row.addWidget(self.connect_btn)

        # Mock simulator quick controls (hidden when on real COM port)
        self.mock_load_combo = QComboBox()
        self.mock_load_combo.setFixedHeight(36)
        self.mock_load_combo.setMinimumWidth(200)
        for preset in LoadPreset:
            self.mock_load_combo.addItem(preset.value, preset)
        self.mock_load_combo.currentIndexChanged.connect(
            lambda: self.mock_load_changed.emit(self.mock_load_combo.currentData())
        )
        row.addWidget(self.mock_load_combo)

        self.mock_vbus_spin = QDoubleSpinBox()
        self.mock_vbus_spin.setRange(0.0, 17.0)
        self.mock_vbus_spin.setSingleStep(0.5)
        self.mock_vbus_spin.setValue(12.0)
        self.mock_vbus_spin.setSuffix(" V")
        self.mock_vbus_spin.setFixedHeight(36)
        self.mock_vbus_spin.setFixedWidth(82)
        self.mock_vbus_spin.setToolTip("Điện áp nguồn 12V_MBUS giả lập (Mock)")
        self.mock_vbus_spin.valueChanged.connect(self.mock_vbus_changed)
        row.addWidget(self.mock_vbus_spin)

        row.addStretch(1)

        # Live telemetry safety pills
        self.vbus_badge = QLabel("Bus: --.- V")
        self.vbus_badge.setProperty("status", "neutral")
        self.vbus_badge.setAlignment(Qt.AlignmentFlag.AlignCenter)
        row.addWidget(self.vbus_badge)

        self.itot_badge = QLabel("I_Tot: -- mA")
        self.itot_badge.setProperty("status", "neutral")
        self.itot_badge.setAlignment(Qt.AlignmentFlag.AlignCenter)
        row.addWidget(self.itot_badge)

        self.mode_badge = QLabel("DISCONNECTED")
        self.mode_badge.setProperty("status", "neutral")
        self.mode_badge.setAlignment(Qt.AlignmentFlag.AlignCenter)
        row.addWidget(self.mode_badge)

        self.clear_fault_btn = QPushButton("Clear Fault")
        self.clear_fault_btn.setFixedHeight(36)
        self.clear_fault_btn.setEnabled(False)
        self.clear_fault_btn.clicked.connect(self.clear_fault_clicked)
        row.addWidget(self.clear_fault_btn)

        self.theme_btn = QPushButton("Dark")
        self.theme_btn.setFixedHeight(36)
        self.theme_btn.setToolTip("Chuyển giao diện Sáng / Tối")
        self.theme_btn.clicked.connect(self.theme_clicked)
        row.addWidget(self.theme_btn)

        self.estop_btn = QPushButton("E-STOP [SPACE]")
        self.estop_btn.setProperty("class", "estop")
        self.estop_btn.setFixedHeight(40)
        self.estop_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.estop_btn.clicked.connect(self.estop_clicked)
        row.addWidget(self.estop_btn)

        self.set_mock_controls_visible(False)
        self._imax_ma = 6000

    def set_imax_ma(self, imax_ma: int) -> None:
        self._imax_ma = max(200, int(imax_ma))

    def set_mock_controls_visible(self, visible: bool) -> None:
        self.mock_load_combo.setVisible(visible)
        self.mock_vbus_spin.setVisible(visible)

    def set_connected_state(self, connected: bool, is_mock: bool) -> None:
        self.connect_btn.setText("Ngắt kết nối" if connected else "Kết nối")
        self.port_combo.setEnabled(not connected)
        self.refresh_btn.setEnabled(not connected)
        self.set_mock_controls_visible(connected and is_mock)
        if not connected:
            self.vbus_badge.setText("Bus: --.- V")
            self.itot_badge.setText("I_Tot: -- mA")
            self._set_badge(self.mode_badge, "DISCONNECTED", "neutral")
            self._set_badge(self.vbus_badge, "Bus: --.- V", "neutral")
            self._set_badge(self.itot_badge, "I_Tot: -- mA", "neutral")
            self.clear_fault_btn.setEnabled(False)

    def update_telemetry(self, tel: TelemetryFrame) -> None:
        vbus_v = tel.v_bus_mv / 1000.0
        v_status = "success" if 10.5 <= vbus_v <= 13.5 else ("warning" if vbus_v < 10.5 else "danger")
        self._set_badge(self.vbus_badge, f"Bus: {vbus_v:.2f} V", v_status)

        i_abs = abs(tel.i_total_ma)
        warn_thr = int(self._imax_ma * 0.70)
        danger_thr = int(self._imax_ma * 0.90)
        i_status = "success" if i_abs < warn_thr else ("warning" if i_abs < danger_thr else "danger")
        self._set_badge(self.itot_badge, f"I_Tot: {tel.i_total_ma:+d} mA", i_status)

        if tel.mode == ESC_MODE_FAULT or tel.fault_mask != 0:
            faults = ", ".join(decode_faults(tel.fault_mask))
            self._set_badge(self.mode_badge, f"FAULT: {faults}", "danger")
            self.clear_fault_btn.setEnabled(True)
        elif tel.mode == 0:
            self._set_badge(self.mode_badge, MODE_NAMES[0], "success")
            self.clear_fault_btn.setEnabled(False)
        else:
            self._set_badge(self.mode_badge, MODE_NAMES.get(tel.mode, f"MODE {tel.mode}"), "warning")
            self.clear_fault_btn.setEnabled(False)

    @staticmethod
    def _set_badge(label: QLabel, text: str, status: str) -> None:
        label.setText(text)
        if label.property("status") != status:
            label.setProperty("status", status)
            repolish(label)
