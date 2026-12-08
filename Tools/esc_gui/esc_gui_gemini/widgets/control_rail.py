"""Flat architectural stone sidebar (zero card-in-card cages, connected segmented toggles)."""
from __future__ import annotations

from typing import Optional

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import (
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
from esc_gui_gemini.theme import SPACING_MD, SPACING_SM, SPACING_XS, set_status_badge
from esc_gui_gemini.widgets.segmented import SegmentedToggle


class ControlRail(QFrame):
    auto_calib_requested = pyqtSignal()
    run_step6_speed_requested = pyqtSignal(int, int)
    run_step6_duty_requested = pyqtSignal(int, int)
    run_foc_speed_requested = pyqtSignal(int, int, int)
    run_foc_torque_requested = pyqtSignal(int, int)
    stop_requested = pyqtSignal()
    algorithm_changed = pyqtSignal(str)

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setProperty("role", "railShell")
        self.setFixedWidth(312)

        self._connected = False
        self._calibrating = False
        self._calib_collapsed = False

        root = QVBoxLayout(self)
        root.setContentsMargins(SPACING_SM + 4, SPACING_SM, SPACING_SM + 4, SPACING_SM)
        root.setSpacing(SPACING_SM)

        self._build_calib_section(root)
        self._build_drive_section(root)
        root.addStretch(1)

        self._on_algo_changed("foc")
        self.set_connected(False)

    def _build_calib_section(self, root: QVBoxLayout) -> None:
        zone = QFrame()
        zone.setProperty("role", "railZone")
        lay = QVBoxLayout(zone)
        lay.setContentsMargins(SPACING_MD - 2, SPACING_SM, SPACING_MD - 2, SPACING_SM)
        lay.setSpacing(SPACING_XS + 2)

        hdr_row = QHBoxLayout()
        hdr_row.setSpacing(SPACING_XS)
        hdr = QLabel("Hiệu chuẩn động cơ")
        hdr.setProperty("role", "heading")
        hdr_row.addWidget(hdr)
        hdr_row.addStretch(1)

        self.calib_status_label = QLabel("Chưa đo")
        self.calib_status_label.setProperty("status", "neutral")
        hdr_row.addWidget(self.calib_status_label)

        self.calib_toggle_btn = QPushButton("Thu gọn")
        self.calib_toggle_btn.setProperty("role", "compactToggle")
        self.calib_toggle_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.calib_toggle_btn.clicked.connect(self.toggle_calib_collapsed)
        hdr_row.addWidget(self.calib_toggle_btn)
        lay.addLayout(hdr_row)

        self.calib_compact_summary = QLabel("Rs: -- mOhm | Ls: -- uH | Flux: -- uWb")
        self.calib_compact_summary.setProperty("role", "mono")
        self.calib_compact_summary.setVisible(False)
        lay.addWidget(self.calib_compact_summary)

        self.calib_body = QWidget()
        body_lay = QVBoxLayout(self.calib_body)
        body_lay.setContentsMargins(0, 0, 0, 0)
        body_lay.setSpacing(SPACING_XS + 2)

        self.auto_calib_btn = QPushButton("Auto Calib động cơ")
        self.auto_calib_btn.setProperty("role", "primary")
        self.auto_calib_btn.setFixedHeight(32)
        self.auto_calib_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.auto_calib_btn.clicked.connect(self.auto_calib_requested)
        body_lay.addWidget(self.auto_calib_btn)

        self.calib_progress = QProgressBar()
        self.calib_progress.setRange(0, 4)
        self.calib_progress.setValue(0)
        self.calib_progress.setTextVisible(False)
        self.calib_progress.setFixedHeight(4)
        body_lay.addWidget(self.calib_progress)

        self.calib_stage_label = QLabel("Kết nối ESC rồi nhấn Auto Calib (0A, Rs, Ls, Flux).")
        self.calib_stage_label.setProperty("role", "muted")
        self.calib_stage_label.setWordWrap(True)
        body_lay.addWidget(self.calib_stage_label)

        sg = QGridLayout()
        sg.setContentsMargins(0, 2, 0, 0)
        sg.setHorizontalSpacing(SPACING_MD)
        sg.setVerticalSpacing(2)

        self.rs_val = QLabel("Rs: -- mOhm")
        self.rs_val.setProperty("role", "mono")
        self.ls_val = QLabel("Ls: -- uH")
        self.ls_val.setProperty("role", "mono")
        self.flux_val = QLabel("Flux: -- uWb")
        self.flux_val.setProperty("role", "mono")
        self.enc_val = QLabel("MT6701: --")
        self.enc_val.setProperty("role", "mono")

        sg.addWidget(self.rs_val, 0, 0)
        sg.addWidget(self.ls_val, 0, 1)
        sg.addWidget(self.flux_val, 1, 0)
        sg.addWidget(self.enc_val, 1, 1)
        body_lay.addLayout(sg)

        lay.addWidget(self.calib_body)
        root.addWidget(zone)

    def toggle_calib_collapsed(self) -> None:
        self.set_calib_collapsed(not self._calib_collapsed)

    def set_calib_collapsed(self, collapsed: bool) -> None:
        self._calib_collapsed = collapsed
        self.calib_body.setVisible(not collapsed)
        self.calib_compact_summary.setVisible(collapsed)
        self.calib_toggle_btn.setText("Mở rộng" if collapsed else "Thu gọn")

    def _build_drive_section(self, root: QVBoxLayout) -> None:
        zone = QFrame()
        zone.setProperty("role", "railZone")
        lay = QVBoxLayout(zone)
        lay.setContentsMargins(SPACING_MD - 2, SPACING_SM, SPACING_MD - 2, SPACING_SM)
        lay.setSpacing(SPACING_XS + 2)

        hdr = QLabel("Điều khiển vận hành")
        hdr.setProperty("role", "heading")
        lay.addWidget(hdr)

        algo_lbl = QLabel("Thuật toán")
        algo_lbl.setProperty("role", "label")
        lay.addWidget(algo_lbl)

        self.algo_toggle = SegmentedToggle([
            ("6-Step BEMF", "step6"),
            ("FOC (SVPWM)", "foc"),
        ], height=30)
        self.algo_toggle.select("foc", emit=False)
        self.algo_toggle.selection_changed.connect(self._on_algo_changed)
        lay.addWidget(self.algo_toggle)

        mode_lbl = QLabel("Chế độ chạy")
        mode_lbl.setProperty("role", "label")
        lay.addWidget(mode_lbl)

        self.mode_toggle = SegmentedToggle([
            ("Tốc độ (RPM)", "speed"),
            ("Mô-men (Iq)", "torque"),
        ], height=30)
        self.mode_toggle.selection_changed.connect(self._on_mode_changed)
        lay.addWidget(self.mode_toggle)

        # FOC Observer selector
        self.observer_wrap = QWidget()
        obs_lay = QVBoxLayout(self.observer_wrap)
        obs_lay.setContentsMargins(0, 0, 0, 0)
        obs_lay.setSpacing(2)
        obs_lbl = QLabel("Nguồn góc (FOC)")
        obs_lbl.setProperty("role", "label")
        self.observer_combo = QComboBox()
        self.observer_combo.setFixedHeight(30)
        for label, code in FOC_OBSERVER_CHOICES:
            self.observer_combo.addItem(label, code)
        obs_lay.addWidget(obs_lbl)
        obs_lay.addWidget(self.observer_combo)
        lay.addWidget(self.observer_wrap)

        dir_lbl = QLabel("Chiều quay")
        dir_lbl.setProperty("role", "label")
        lay.addWidget(dir_lbl)

        self.dir_toggle = SegmentedToggle([
            ("Thuận (CW)", 0),
            ("Ngược (CCW)", 1),
        ], height=30)
        lay.addWidget(self.dir_toggle)

        # Setpoint row
        sp_hdr = QHBoxLayout()
        self.setpoint_title = QLabel("Tốc độ đặt")
        self.setpoint_title.setProperty("role", "label")
        sp_hdr.addWidget(self.setpoint_title)
        sp_hdr.addStretch(1)

        self.setpoint_spin = QSpinBox()
        self.setpoint_spin.setMinimumWidth(122)
        self.setpoint_spin.setFixedHeight(30)
        self.setpoint_spin.valueChanged.connect(self._on_spin_changed)
        sp_hdr.addWidget(self.setpoint_spin)
        lay.addLayout(sp_hdr)

        self.setpoint_slider = QSlider(Qt.Orientation.Horizontal)
        self.setpoint_slider.valueChanged.connect(self._on_slider_changed)
        lay.addWidget(self.setpoint_slider)

        # Connected preset track instead of 4 separate bordered chip buttons
        self.preset_toggle = SegmentedToggle([
            ("1000", 1000),
            ("2500", 2500),
            ("4000", 4000),
            ("6000", 6000),
        ], height=28)
        self.preset_toggle.selection_changed.connect(lambda val: self.set_setpoint(int(val)))
        lay.addWidget(self.preset_toggle)

        act_row = QHBoxLayout()
        act_row.setSpacing(SPACING_SM)
        self.start_btn = QPushButton("Chạy động cơ")
        self.start_btn.setProperty("role", "primary")
        self.start_btn.setFixedHeight(32)
        self.start_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.start_btn.clicked.connect(self.trigger_start)
        act_row.addWidget(self.start_btn, 2)

        self.stop_btn = QPushButton("Dừng")
        self.stop_btn.setProperty("role", "ghostDanger")
        self.stop_btn.setFixedHeight(32)
        self.stop_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.stop_btn.clicked.connect(self.stop_requested)
        act_row.addWidget(self.stop_btn, 1)
        lay.addLayout(act_row)

        self.profile_note = QLabel("Đã nạp cấu hình tối ưu cho A2212 1000KV.")
        self.profile_note.setProperty("role", "muted")
        self.profile_note.setWordWrap(True)
        lay.addWidget(self.profile_note)

        root.addWidget(zone)

    @property
    def current_algorithm(self) -> str:
        return str(self.algo_toggle.current_key or "foc")

    @property
    def current_mode(self) -> str:
        return str(self.mode_toggle.current_key or "speed")

    def set_connected(self, connected: bool) -> None:
        self._connected = connected
        self._refresh_action_states()

    def set_calib_running(self, running: bool) -> None:
        self._calibrating = running
        self._refresh_action_states()

    def _refresh_action_states(self) -> None:
        can = self._connected and not self._calibrating
        self.auto_calib_btn.setEnabled(can)
        self.start_btn.setEnabled(can)
        self.stop_btn.setEnabled(self._connected)

    def update_calib_stage(self, step_idx: int, total_steps: int, message: str) -> None:
        self.calib_progress.setRange(0, max(1, total_steps))
        self.calib_progress.setValue(step_idx)
        self.calib_stage_label.setText(message)
        if step_idx < total_steps:
            set_status_badge(self.calib_status_label, f"Bước {step_idx}/{total_steps}", "warning")

    def set_calib_completed(self, res: CalibResult) -> None:
        self.set_calib_running(False)
        self.calib_progress.setValue(self.calib_progress.maximum())
        set_status_badge(self.calib_status_label, "Đã hiệu chuẩn", "success")
        src = "Đo thực tế" if res.foc_ident_supported else "Mặc định 6-Step"
        self.calib_stage_label.setText(f"Hoàn tất ({src}) - Sẵn sàng vận hành.")
        self.rs_val.setText(f"Rs: {res.rs_mohm} mOhm")
        self.ls_val.setText(f"Ls: {res.ls_uh} uH")
        self.flux_val.setText(f"Flux: {res.flux_uwb} uWb")
        self.calib_compact_summary.setText(
            f"Rs: {res.rs_mohm} mOhm | Ls: {res.ls_uh} uH | Flux: {res.flux_uwb} uWb"
        )
        if res.enc_present:
            self.enc_val.setText("MT6701: Sẵn sàng" if res.enc_calibrated else "MT6701: Có")
        else:
            self.enc_val.setText("0A: Đã Calib")

    def set_calib_failed(self, reason: str) -> None:
        self.set_calib_running(False)
        self.calib_progress.setValue(0)
        set_status_badge(self.calib_status_label, "Lỗi", "danger")
        self.calib_stage_label.setText(reason)

    def set_calib_cancelled(self) -> None:
        self.set_calib_running(False)
        self.calib_progress.setValue(0)
        set_status_badge(self.calib_status_label, "Đã hủy", "neutral")
        self.calib_stage_label.setText("Đã hủy Auto Calib.")

    def reset_calib_display(self) -> None:
        self.set_calib_running(False)
        self.calib_progress.setValue(0)
        set_status_badge(self.calib_status_label, "Chưa đo", "neutral")
        self.calib_stage_label.setText("Kết nối ESC rồi nhấn Auto Calib.")
        self.rs_val.setText("Rs: -- mOhm")
        self.ls_val.setText("Ls: -- uH")
        self.flux_val.setText("Flux: -- uWb")
        self.enc_val.setText("MT6701: --")
        self.calib_compact_summary.setText("Rs: -- mOhm | Ls: -- uH | Flux: -- uWb")

    def set_setpoint(self, value: int) -> None:
        self.setpoint_spin.setValue(int(value))

    def _on_algo_changed(self, algo: str) -> None:
        is_foc = algo == "foc"
        self.observer_wrap.setVisible(is_foc)
        if is_foc:
            self.mode_toggle.set_options([("Tốc độ (RPM)", "speed"), ("Mô-men (Iq)", "torque")], select_key="speed")
            self.profile_note.setText("FOC v3.4: 16 kHz SVPWM, Speed PI + DOB 15 Hz.")
        else:
            self.mode_toggle.set_options([("Tốc độ (RPM)", "speed"), ("Mức ga (Duty %)", "duty")], select_key="speed")
            self.profile_note.setText("6-Step v2.5: 20 kHz PWM + ZCD, Adv 10 deg, IMC PI.")
        self._sync_setpoint_controls()
        self.algorithm_changed.emit(algo)

    def _on_mode_changed(self, _mode: str) -> None:
        self._sync_setpoint_controls()

    def _sync_setpoint_controls(self) -> None:
        algo = self.current_algorithm
        mode = self.current_mode
        self.setpoint_spin.blockSignals(True)
        self.setpoint_slider.blockSignals(True)

        if algo == "step6" and mode == "speed":
            self.setpoint_title.setText("Tốc độ đặt (6-Step)")
            self._configure_range(800, 6500, 100, OPT_6STEP.default_rpm, " RPM")
            presets = [(f"{v}", v) for v in OPT_6STEP.rpm_presets]
            sel = OPT_6STEP.default_rpm
        elif algo == "step6" and mode == "duty":
            self.setpoint_title.setText("Mức ga Duty (0.1%)")
            self._configure_range(80, 600, 10, OPT_6STEP.default_duty_pm, " pm")
            presets = [(f"{v / 10:.0f}%", v) for v in OPT_6STEP.duty_presets_pm]
            sel = OPT_6STEP.default_duty_pm
        elif algo == "foc" and mode == "speed":
            self.setpoint_title.setText("Tốc độ đặt (FOC)")
            self._configure_range(500, 10000, 100, OPT_FOC.default_rpm, " RPM")
            presets = [(f"{v}", v) for v in OPT_FOC.rpm_presets]
            sel = OPT_FOC.default_rpm
        else:
            self.setpoint_title.setText("Dòng mô-men Iq")
            self._configure_range(200, 5000, 100, OPT_FOC.default_iq_ma, " mA")
            presets = [(f"{v / 1000:.1f}A", v) for v in OPT_FOC.iq_presets_ma]
            sel = OPT_FOC.default_iq_ma

        self.setpoint_spin.blockSignals(False)
        self.setpoint_slider.blockSignals(False)
        self.preset_toggle.set_options(presets, select_key=sel)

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
        self.preset_toggle.sync_to_value(value)

    def _on_slider_changed(self, value: int) -> None:
        self.setpoint_spin.blockSignals(True)
        self.setpoint_spin.setValue(value)
        self.setpoint_spin.blockSignals(False)
        self.preset_toggle.sync_to_value(value)

    def trigger_start(self) -> None:
        val = self.setpoint_spin.value()
        direction = int(self.dir_toggle.current_key or 0)
        if self.current_algorithm == "step6":
            if self.current_mode == "speed":
                self.run_step6_speed_requested.emit(val, direction)
            else:
                self.run_step6_duty_requested.emit(val, direction)
            return

        sensor = int(self.observer_combo.currentData())
        if self.current_mode == "speed":
            self.run_foc_speed_requested.emit(val, direction, sensor)
        else:
            signed_iq = -val if direction == 1 else val
            self.run_foc_torque_requested.emit(signed_iq, sensor)
