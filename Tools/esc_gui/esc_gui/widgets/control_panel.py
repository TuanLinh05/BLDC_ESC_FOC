"""Left 332px Demo Control Sidebar: Auto Calib + Algorithm & Mode Runner."""
from __future__ import annotations

from typing import Optional

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import (
    QButtonGroup,
    QComboBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QProgressBar,
    QPushButton,
    QSlider,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from esc_gui.auto_calib import CalibResult
from esc_gui.presets import FOC_OBSERVER_CHOICES, OPT_6STEP, OPT_FOC
from esc_gui.theme import (
    SPACING_MD,
    SPACING_SM,
    SPACING_XS,
    set_status_badge,
)


class ControlPanel(QWidget):
    auto_calib_requested = pyqtSignal()
    run_step6_speed_requested = pyqtSignal(int, int)       # rpm, direction
    run_step6_duty_requested = pyqtSignal(int, int)        # duty_pm, direction
    run_foc_speed_requested = pyqtSignal(int, int, int)    # rpm, direction, sensor
    run_foc_torque_requested = pyqtSignal(int, int)        # signed_iq_ma, sensor
    stop_requested = pyqtSignal()

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setFixedWidth(308)

        self._connected = False
        self._calibrating = False
        self._calib_collapsed = False
        self._algo = "foc"      # "step6" | "foc"
        self._mode = "speed"    # "speed" | "duty" | "torque"
        self._direction = 0     # 0=CW, 1=CCW

        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(SPACING_SM)

        self._build_calib_card(root)
        self._build_drive_card(root)
        root.addStretch(1)

        self._sync_algo_ui()
        self.set_connected(False)

    def _build_calib_card(self, root: QVBoxLayout) -> None:
        card = QFrame()
        card.setProperty("class", "card")
        lay = QVBoxLayout(card)
        lay.setContentsMargins(SPACING_MD - 2, SPACING_SM, SPACING_MD - 2, SPACING_SM)
        lay.setSpacing(SPACING_XS + 2)

        hdr_row = QHBoxLayout()
        hdr_row.setSpacing(SPACING_XS)
        hdr = QLabel("1. Tự động hiệu chuẩn")
        hdr.setProperty("class", "headline-sm")
        hdr_row.addWidget(hdr)
        hdr_row.addStretch(1)

        self.calib_status_badge = QLabel("Chưa Calib")
        self.calib_status_badge.setProperty("status", "neutral")
        hdr_row.addWidget(self.calib_status_badge)

        self.calib_toggle_btn = QPushButton("Thu gọn")
        self.calib_toggle_btn.setProperty("class", "compactToggle")
        self.calib_toggle_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.calib_toggle_btn.clicked.connect(self.toggle_calib_collapsed)
        hdr_row.addWidget(self.calib_toggle_btn)
        lay.addLayout(hdr_row)

        self.calib_compact_summary = QLabel("Rs: -- mOhm | Ls: -- uH | Flux: -- uWb")
        self.calib_compact_summary.setProperty("class", "mono")
        self.calib_compact_summary.setVisible(False)
        lay.addWidget(self.calib_compact_summary)

        self.calib_body = QWidget()
        body_lay = QVBoxLayout(self.calib_body)
        body_lay.setContentsMargins(0, 0, 0, 0)
        body_lay.setSpacing(SPACING_XS + 2)

        self.auto_calib_btn = QPushButton("Auto Calib Động Cơ")
        self.auto_calib_btn.setProperty("class", "primary")
        self.auto_calib_btn.setFixedHeight(32)
        self.auto_calib_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.auto_calib_btn.clicked.connect(self.auto_calib_requested)
        body_lay.addWidget(self.auto_calib_btn)

        self.calib_progress = QProgressBar()
        self.calib_progress.setRange(0, 4)
        self.calib_progress.setValue(0)
        self.calib_progress.setTextVisible(False)
        self.calib_progress.setFixedHeight(5)
        body_lay.addWidget(self.calib_progress)

        self.calib_stage_label = QLabel("Kết nối ESC rồi nhấn Auto Calib (0A, Rs, Ls, Flux).")
        self.calib_stage_label.setProperty("class", "muted")
        self.calib_stage_label.setWordWrap(True)
        body_lay.addWidget(self.calib_stage_label)

        # Compact 2x2 summary box for discovered motor parameters
        summary_box = QFrame()
        summary_box.setProperty("class", "subSurface")
        sg = QGridLayout(summary_box)
        sg.setContentsMargins(SPACING_SM + 2, SPACING_XS + 2, SPACING_SM + 2, SPACING_XS + 2)
        sg.setSpacing(SPACING_XS)

        self.rs_value_label = QLabel("Rs: -- mOhm")
        self.rs_value_label.setProperty("class", "mono")
        self.ls_value_label = QLabel("Ls: -- uH")
        self.ls_value_label.setProperty("class", "mono")
        self.flux_value_label = QLabel("Flux: -- uWb")
        self.flux_value_label.setProperty("class", "mono")
        self.enc_value_label = QLabel("MT6701: --")
        self.enc_value_label.setProperty("class", "mono")

        sg.addWidget(self.rs_value_label, 0, 0)
        sg.addWidget(self.ls_value_label, 0, 1)
        sg.addWidget(self.flux_value_label, 1, 0)
        sg.addWidget(self.enc_value_label, 1, 1)
        body_lay.addWidget(summary_box)

        lay.addWidget(self.calib_body)
        root.addWidget(card)

    def toggle_calib_collapsed(self) -> None:
        self.set_calib_collapsed(not self._calib_collapsed)

    def set_calib_collapsed(self, collapsed: bool) -> None:
        self._calib_collapsed = collapsed
        self.calib_body.setVisible(not collapsed)
        self.calib_compact_summary.setVisible(collapsed)
        self.calib_toggle_btn.setText("Mở rộng" if collapsed else "Thu gọn")

    def _build_drive_card(self, root: QVBoxLayout) -> None:
        card = QFrame()
        card.setProperty("class", "card")
        lay = QVBoxLayout(card)
        lay.setContentsMargins(SPACING_MD - 2, SPACING_SM, SPACING_MD - 2, SPACING_SM)
        lay.setSpacing(SPACING_XS + 2)

        hdr = QLabel("2. Chọn thuật toán & Vận hành")
        hdr.setProperty("class", "headline-sm")
        lay.addWidget(hdr)

        # Algorithm segmented toggle
        algo_lbl = QLabel("Thuật toán điều khiển")
        algo_lbl.setProperty("class", "label-md")
        lay.addWidget(algo_lbl)

        algo_row = QHBoxLayout()
        algo_row.setSpacing(SPACING_SM)
        self.algo_group = QButtonGroup(self)
        self.algo_step6_btn = self._make_segment_btn("6-Step BEMF")
        self.algo_foc_btn = self._make_segment_btn("FOC (SVPWM)")
        self.algo_foc_btn.setChecked(True)
        self.algo_group.addButton(self.algo_step6_btn)
        self.algo_group.addButton(self.algo_foc_btn)
        self.algo_step6_btn.clicked.connect(lambda: self.set_algorithm("step6"))
        self.algo_foc_btn.clicked.connect(lambda: self.set_algorithm("foc"))
        algo_row.addWidget(self.algo_step6_btn, 1)
        algo_row.addWidget(self.algo_foc_btn, 1)
        lay.addLayout(algo_row)

        # Control Mode segmented toggle
        mode_lbl = QLabel("Chế độ chạy")
        mode_lbl.setProperty("class", "label-md")
        lay.addWidget(mode_lbl)

        mode_row = QHBoxLayout()
        mode_row.setSpacing(SPACING_SM)
        self.mode_group = QButtonGroup(self)
        self.mode_primary_btn = self._make_segment_btn("Tốc độ (RPM)")
        self.mode_secondary_btn = self._make_segment_btn("Mô-men (Iq)")
        self.mode_primary_btn.setChecked(True)
        self.mode_group.addButton(self.mode_primary_btn)
        self.mode_group.addButton(self.mode_secondary_btn)
        self.mode_primary_btn.clicked.connect(lambda: self.set_mode("speed"))
        self.mode_secondary_btn.clicked.connect(self._on_secondary_mode_clicked)
        mode_row.addWidget(self.mode_primary_btn, 1)
        mode_row.addWidget(self.mode_secondary_btn, 1)
        lay.addLayout(mode_row)

        # FOC Observer selector (hidden in 6-Step)
        self.observer_wrap = QWidget()
        obs_lay = QVBoxLayout(self.observer_wrap)
        obs_lay.setContentsMargins(0, 0, 0, 0)
        obs_lay.setSpacing(SPACING_XS)
        obs_lbl = QLabel("Nguồn ước lượng góc (FOC)")
        obs_lbl.setProperty("class", "label-md")
        self.observer_combo = QComboBox()
        self.observer_combo.setFixedHeight(32)
        for label, code in FOC_OBSERVER_CHOICES:
            self.observer_combo.addItem(label, code)
        obs_lay.addWidget(obs_lbl)
        obs_lay.addWidget(self.observer_combo)
        lay.addWidget(self.observer_wrap)

        # Direction toggle
        dir_row = QHBoxLayout()
        dir_row.setSpacing(SPACING_SM)
        dir_lbl = QLabel("Chiều quay:")
        dir_lbl.setProperty("class", "label-md")
        dir_row.addWidget(dir_lbl)

        self.dir_group = QButtonGroup(self)
        self.dir_cw_btn = self._make_segment_btn("Thuận (CW)")
        self.dir_ccw_btn = self._make_segment_btn("Ngược (CCW)")
        self.dir_cw_btn.setChecked(True)
        self.dir_group.addButton(self.dir_cw_btn)
        self.dir_group.addButton(self.dir_ccw_btn)
        self.dir_cw_btn.clicked.connect(lambda: self._set_direction(0))
        self.dir_ccw_btn.clicked.connect(lambda: self._set_direction(1))
        dir_row.addWidget(self.dir_cw_btn, 1)
        dir_row.addWidget(self.dir_ccw_btn, 1)
        lay.addLayout(dir_row)

        # Setpoint control (label + spinbox + slider + quick presets)
        sp_hdr = QHBoxLayout()
        self.setpoint_title = QLabel("Tốc độ đặt")
        self.setpoint_title.setProperty("class", "label-md")
        sp_hdr.addWidget(self.setpoint_title)
        sp_hdr.addStretch(1)

        self.setpoint_spin = QSpinBox()
        self.setpoint_spin.setMinimumWidth(120)
        self.setpoint_spin.setFixedHeight(32)
        self.setpoint_spin.valueChanged.connect(self._on_spin_changed)
        sp_hdr.addWidget(self.setpoint_spin)
        lay.addLayout(sp_hdr)

        self.setpoint_slider = QSlider(Qt.Orientation.Horizontal)
        self.setpoint_slider.valueChanged.connect(self._on_slider_changed)
        lay.addWidget(self.setpoint_slider)

        # Quick preset chips for live demo
        chips_row = QHBoxLayout()
        chips_row.setSpacing(SPACING_XS)
        self.preset_chips: list[QPushButton] = []
        for _ in range(4):
            chip = QPushButton("--")
            chip.setProperty("class", "chip")
            chip.setCursor(Qt.CursorShape.PointingHandCursor)
            chips_row.addWidget(chip, 1)
            self.preset_chips.append(chip)
        lay.addLayout(chips_row)

        # Start / Stop actions
        act_row = QHBoxLayout()
        act_row.setSpacing(SPACING_SM)
        self.start_btn = QPushButton("Chạy động cơ")
        self.start_btn.setProperty("class", "primary")
        self.start_btn.setFixedHeight(32)
        self.start_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.start_btn.clicked.connect(self.trigger_start)
        act_row.addWidget(self.start_btn, 2)

        self.stop_btn = QPushButton("Dừng")
        self.stop_btn.setProperty("class", "danger")
        self.stop_btn.setFixedHeight(32)
        self.stop_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.stop_btn.clicked.connect(self.stop_requested)
        act_row.addWidget(self.stop_btn, 1)
        lay.addLayout(act_row)

        self.profile_note = QLabel("Đã nạp cấu hình tối ưu cho A2212 1000KV.")
        self.profile_note.setProperty("class", "muted")
        self.profile_note.setWordWrap(True)
        lay.addWidget(self.profile_note)

        root.addWidget(card)

    @staticmethod
    def _make_segment_btn(text: str) -> QPushButton:
        btn = QPushButton(text)
        btn.setProperty("class", "segment")
        btn.setCheckable(True)
        btn.setFixedHeight(30)
        btn.setCursor(Qt.CursorShape.PointingHandCursor)
        return btn

    def set_connected(self, connected: bool) -> None:
        self._connected = connected
        self._refresh_action_states()

    def set_calib_running(self, running: bool) -> None:
        self._calibrating = running
        self._refresh_action_states()

    def _refresh_action_states(self) -> None:
        can_calib = self._connected and not self._calibrating
        can_drive = self._connected and not self._calibrating
        self.auto_calib_btn.setEnabled(can_calib)
        self.start_btn.setEnabled(can_drive)
        self.stop_btn.setEnabled(self._connected)

    def update_calib_stage(self, step_idx: int, total_steps: int, message: str) -> None:
        self.calib_progress.setRange(0, max(1, total_steps))
        self.calib_progress.setValue(step_idx)
        self.calib_stage_label.setText(message)
        if step_idx < total_steps:
            set_status_badge(self.calib_status_badge, f"Bước {step_idx}/{total_steps}", "warning")

    def set_calib_completed(self, res: CalibResult) -> None:
        self.set_calib_running(False)
        self.calib_progress.setValue(self.calib_progress.maximum())
        set_status_badge(self.calib_status_badge, "Đã hiệu chuẩn", "success")
        src = "Đo thực tế" if res.foc_ident_supported else "Mặc định 6-Step"
        self.calib_stage_label.setText(f"Hoàn tất ({src}) - Sẵn sàng chạy 6-Step & FOC.")
        self.rs_value_label.setText(f"Rs: {res.rs_mohm} mOhm")
        self.ls_value_label.setText(f"Ls: {res.ls_uh} uH")
        self.flux_value_label.setText(f"Flux: {res.flux_uwb} uWb")
        self.calib_compact_summary.setText(
            f"Rs: {res.rs_mohm} mOhm | Ls: {res.ls_uh} uH | Flux: {res.flux_uwb} uWb"
        )
        if res.enc_present:
            self.enc_value_label.setText("MT6701: Sẵn sàng" if res.enc_calibrated else "MT6701: Có")
        else:
            self.enc_value_label.setText("0A: Đã Calib")

    def set_calib_failed(self, reason: str) -> None:
        self.set_calib_running(False)
        self.calib_progress.setValue(0)
        set_status_badge(self.calib_status_badge, "Lỗi Calib", "danger")
        self.calib_stage_label.setText(reason)

    def set_calib_cancelled(self) -> None:
        self.set_calib_running(False)
        self.calib_progress.setValue(0)
        set_status_badge(self.calib_status_badge, "Đã hủy", "neutral")
        self.calib_stage_label.setText("Đã hủy Auto Calib - Động cơ ở trạng thái an toàn.")

    def reset_calib_display(self) -> None:
        self.set_calib_running(False)
        self.calib_progress.setValue(0)
        set_status_badge(self.calib_status_badge, "Chưa Calib", "neutral")
        self.calib_stage_label.setText("Kết nối ESC rồi nhấn Auto Calib trước khi chạy.")
        self.rs_value_label.setText("Rs: -- mOhm")
        self.ls_value_label.setText("Ls: -- uH")
        self.flux_value_label.setText("Flux: -- uWb")
        self.enc_value_label.setText("MT6701: --")
        self.calib_compact_summary.setText("Rs: -- mOhm | Ls: -- uH | Flux: -- uWb")

    @property
    def current_algorithm(self) -> str:
        return self._algo

    @property
    def current_mode(self) -> str:
        return self._mode

    def set_algorithm(self, algo: str) -> None:
        if algo not in ("step6", "foc"):
            return
        self._algo = algo
        self.algo_step6_btn.setChecked(algo == "step6")
        self.algo_foc_btn.setChecked(algo == "foc")
        self._mode = "speed"
        self.mode_primary_btn.setChecked(True)
        self._sync_algo_ui()

    def set_mode(self, mode: str) -> None:
        if self._algo == "step6" and mode in ("speed", "duty"):
            self._mode = mode
        elif self._algo == "foc" and mode in ("speed", "torque"):
            self._mode = mode
        else:
            return
        self.mode_primary_btn.setChecked(self._mode == "speed")
        self.mode_secondary_btn.setChecked(self._mode != "speed")
        self._sync_setpoint_controls()

    def _on_secondary_mode_clicked(self) -> None:
        self.set_mode("duty" if self._algo == "step6" else "torque")

    def _set_direction(self, direction: int) -> None:
        self._direction = 1 if direction else 0
        self.dir_cw_btn.setChecked(self._direction == 0)
        self.dir_ccw_btn.setChecked(self._direction == 1)

    def set_setpoint(self, value: int) -> None:
        self.setpoint_spin.setValue(int(value))

    def _sync_algo_ui(self) -> None:
        is_foc = self._algo == "foc"
        self.observer_wrap.setVisible(is_foc)
        self.mode_secondary_btn.setText("Mô-men (Iq)" if is_foc else "Mức ga (Duty %)")
        if is_foc:
            self.profile_note.setText("FOC v3.5: 16 kHz HW-ADC, Ref-DT + H6-PR + DOB.")
        else:
            self.profile_note.setText("6-Step v2.5: 20 kHz PWM + ZCD, Adv 10 deg, IMC PI.")
        self._sync_setpoint_controls()

    def _sync_setpoint_controls(self) -> None:
        self.setpoint_spin.blockSignals(True)
        self.setpoint_slider.blockSignals(True)

        if self._algo == "step6" and self._mode == "speed":
            self.setpoint_title.setText("Tốc độ đặt (6-Step)")
            self._configure_range(800, 6500, 100, OPT_6STEP.default_rpm, " RPM")
            presets = [(f"{v}", v) for v in OPT_6STEP.rpm_presets]
        elif self._algo == "step6" and self._mode == "duty":
            self.setpoint_title.setText("Mức ga Duty (0.1%)")
            self._configure_range(80, 600, 10, OPT_6STEP.default_duty_pm, " pm")
            presets = [(f"{v / 10:.0f}%", v) for v in OPT_6STEP.duty_presets_pm]
        elif self._algo == "foc" and self._mode == "speed":
            self.setpoint_title.setText("Tốc độ đặt (FOC)")
            self._configure_range(500, 10000, 100, OPT_FOC.default_rpm, " RPM")
            presets = [(f"{v}", v) for v in OPT_FOC.rpm_presets]
        else:
            self.setpoint_title.setText("Dòng mô-men Iq")
            self._configure_range(200, 5000, 100, OPT_FOC.default_iq_ma, " mA")
            presets = [(f"{v / 1000:.1f}A", v) for v in OPT_FOC.iq_presets_ma]

        self.setpoint_spin.blockSignals(False)
        self.setpoint_slider.blockSignals(False)

        for chip, (label, val) in zip(self.preset_chips, presets):
            chip.setText(label)
            try:
                chip.clicked.disconnect()
            except TypeError:
                pass
            chip.clicked.connect(lambda _=False, target=val: self.set_setpoint(target))

    def _configure_range(self, lo: int, hi: int, step: int, default: int, suffix: str) -> None:
        self.setpoint_spin.setRange(lo, hi)
        self.setpoint_spin.setSingleStep(step)
        self.setpoint_spin.setSuffix(suffix)
        self.setpoint_spin.setValue(default)

        self.setpoint_slider.setRange(lo, hi)
        self.setpoint_slider.setSingleStep(step)
        self.setpoint_slider.setValue(default)

    def _on_spin_changed(self, value: int) -> None:
        self.setpoint_slider.blockSignals(True)
        self.setpoint_slider.setValue(value)
        self.setpoint_slider.blockSignals(False)

    def _on_slider_changed(self, value: int) -> None:
        self.setpoint_spin.blockSignals(True)
        self.setpoint_spin.setValue(value)
        self.setpoint_spin.blockSignals(False)

    def trigger_start(self) -> None:
        val = self.setpoint_spin.value()
        if self._algo == "step6":
            if self._mode == "speed":
                self.run_step6_speed_requested.emit(val, self._direction)
            else:
                self.run_step6_duty_requested.emit(val, self._direction)
            return

        sensor = int(self.observer_combo.currentData())
        if self._mode == "speed":
            self.run_foc_speed_requested.emit(val, self._direction, sensor)
        else:
            signed_iq = -val if self._direction == 1 else val
            self.run_foc_torque_requested.emit(signed_iq, sensor)
