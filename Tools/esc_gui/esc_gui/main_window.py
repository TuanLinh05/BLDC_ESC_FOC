"""Council Demo Main Window for BLDC ESC (6-Step Sensorless & FOC SVPWM)."""
from __future__ import annotations

from typing import Optional

from PyQt6.QtCore import Qt
from PyQt6.QtGui import QCloseEvent, QKeySequence, QShortcut
from PyQt6.QtWidgets import (
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from esc_gui.auto_calib import AutoCalibCoordinator, CalibResult
from esc_gui.presets import build_optimized_6step_frames, build_optimized_foc_frames
from esc_gui.protocol import (
    ESC_MODE_FOC,
    ESC_MODE_SENSORLESS,
    FocFrame,
    SensorlessFrame,
    TelemetryFrame,
    build_clear,
    build_foc_cap,
    build_foc_cap_dump,
    build_foc_cap_get,
    build_foc_cap_stat,
    build_foc_iq,
    build_foc_perf,
    build_foc_rpm,
    build_info,
    build_sl_rpm,
    build_sl_start,
    build_stop,
)
from esc_gui.simulator import LoadPreset
from esc_gui.theme import LIGHT_QSS, LIGHT_TOKENS, SPACING_MD, SPACING_SM, set_status_badge
from esc_gui.transport import EscTransport, enumerate_ports
from esc_gui.widgets.control_panel import ControlPanel
from esc_gui.widgets.kpi_row import KpiRow
from esc_gui.widgets.separated_plots import ScopePlotsGrid, TelemetryPlotsGrid
from esc_gui.widgets.telemetry_table import TelemetryTable
from esc_gui.widgets.top_bar import SafetyTopBar


class EscDebugMainWindow(QMainWindow):
    """Unified, light-theme Council Demo GUI for STM32F401 BLDC 6-Step & FOC."""

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("BLDC ESC Studio - Demo 6-Step & FOC (STM32F401)")
        self.resize(1360, 800)
        self.setMinimumSize(1120, 660)

        self.transport = EscTransport(self)
        self.auto_calib = AutoCalibCoordinator(self.transport)

        self.last_telemetry: Optional[TelemetryFrame] = None
        self.last_sensorless: Optional[SensorlessFrame] = None
        self.last_foc: Optional[FocFrame] = None
        self._target_rpm_foc: Optional[int] = None
        self._presets_pushed_foc = False
        self._presets_pushed_step6 = False

        central = QWidget()
        self.setCentralWidget(central)
        outer = QVBoxLayout(central)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)

        self.top_bar = SafetyTopBar(self)
        outer.addWidget(self.top_bar)

        # Body: Left Control Rail + Right Dashboard (zero vertical scrolling / zero overflow)
        body_wrap = QWidget()
        body = QHBoxLayout(body_wrap)
        body.setContentsMargins(SPACING_MD, SPACING_SM, SPACING_MD, SPACING_SM)
        body.setSpacing(SPACING_SM + 4)

        self.control_panel = ControlPanel(self)
        body.addWidget(self.control_panel, 0)

        right_container = QWidget()
        right_col = QVBoxLayout(right_container)
        right_col.setContentsMargins(0, 0, 0, 0)
        right_col.setSpacing(SPACING_SM)

        self.kpi_row = KpiRow(self)
        right_col.addWidget(self.kpi_row)

        # View Switcher: Plots, 3-Phase Scope, and Dedicated Details Table Tab
        self.view_tabs = QTabWidget()
        self.view_tabs.setUsesScrollButtons(False)
        self.plots_grid = TelemetryPlotsGrid(self)
        self.scope_grid = ScopePlotsGrid(self)
        self.value_table = TelemetryTable(self)

        details_tab = QWidget()
        d_lay = QVBoxLayout(details_tab)
        d_lay.setContentsMargins(0, SPACING_SM, 0, 0)
        d_lay.setSpacing(SPACING_SM)
        d_lay.addWidget(self.value_table)
        d_lay.addStretch(1)

        self.view_tabs.addTab(self.plots_grid, "Giám sát 20 Hz")
        self.view_tabs.addTab(self.scope_grid, "Sóng 3 pha && FFT")
        self.view_tabs.addTab(details_tab, "Thông số chi tiết")

        corner = QWidget()
        c_lay = QHBoxLayout(corner)
        c_lay.setContentsMargins(0, 0, 0, 4)
        c_lay.setSpacing(SPACING_SM)

        self.pause_btn = QPushButton("Tạm dừng")
        self.pause_btn.setCheckable(True)
        self.pause_btn.setFixedHeight(28)
        self.pause_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.pause_btn.toggled.connect(self._on_pause_plots)
        c_lay.addWidget(self.pause_btn)

        self.clear_plots_btn = QPushButton("Xóa đồ thị")
        self.clear_plots_btn.setFixedHeight(28)
        self.clear_plots_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        self.clear_plots_btn.clicked.connect(self._on_clear_plots)
        c_lay.addWidget(self.clear_plots_btn)

        self.view_tabs.setCornerWidget(corner, Qt.Corner.TopRightCorner)
        right_col.addWidget(self.view_tabs, 1)

        self.feedback_badge = QLabel("Sẵn sàng - Chọn cổng rồi nhấn Kết nối")
        self.feedback_badge.setProperty("status", "neutral")
        right_col.addWidget(self.feedback_badge)

        body.addWidget(right_container, 1)
        outer.addWidget(body_wrap, 1)

        # Spacebar E-STOP shortcut
        self._estop_shortcut = QShortcut(QKeySequence("Space"), self)
        self._estop_shortcut.activated.connect(self.trigger_estop)

        self.setStyleSheet(LIGHT_QSS)
        self._wire_signals()
        self.refresh_ports()

    def _wire_signals(self) -> None:
        # Top bar
        self.top_bar.refresh_clicked.connect(self.refresh_ports)
        self.top_bar.connect_clicked.connect(self._toggle_connect)
        self.top_bar.estop_clicked.connect(self.trigger_estop)
        self.top_bar.clear_fault_clicked.connect(lambda: self._safe_send(build_clear))
        self.top_bar.mock_load_changed.connect(self.set_mock_load)
        self.top_bar.mock_vbus_changed.connect(self.transport.set_mock_vbus)

        # Control panel
        self.control_panel.auto_calib_requested.connect(self._start_auto_calib)
        self.control_panel.algo_step6_btn.clicked.connect(lambda: self._on_algo_selected("step6"))
        self.control_panel.algo_foc_btn.clicked.connect(lambda: self._on_algo_selected("foc"))
        self.control_panel.run_step6_speed_requested.connect(self._run_step6_speed)
        self.control_panel.run_step6_duty_requested.connect(self._run_step6_duty)
        self.control_panel.run_foc_speed_requested.connect(self._run_foc_speed)
        self.control_panel.run_foc_torque_requested.connect(self._run_foc_torque)
        self.control_panel.stop_requested.connect(self.trigger_estop)

        # Scope controls
        self.scope_grid.capture_requested.connect(lambda dec, tr, avg: self._safe_send(build_foc_cap, dec, tr, avg))
        self.scope_grid.stat_requested.connect(lambda: self._safe_send(build_foc_cap_stat))
        self.scope_grid.dump_requested.connect(lambda: self._safe_send(build_foc_cap_dump))
        self.scope_grid.sample_get_requested.connect(lambda idx: self._safe_send(build_foc_cap_get, idx))
        self.scope_grid.perf_requested.connect(lambda: self._safe_send(build_foc_perf))

        # Auto-Calib Coordinator
        self.auto_calib.stage_changed.connect(self._on_calib_stage)
        self.auto_calib.completed.connect(self._on_calib_completed)
        self.auto_calib.failed.connect(self._on_calib_failed)
        self.auto_calib.cancelled.connect(self._on_calib_cancelled)

        # Transport
        self.transport.connected_changed.connect(self._on_connected_changed)
        self.transport.telemetry_received.connect(self._on_telemetry)
        self.transport.sensorless_received.connect(self._on_sensorless)
        self.transport.foc_received.connect(self._on_foc)
        self.transport.scope_sample_received.connect(self.scope_grid.on_sample)
        self.transport.response_received.connect(self._on_response)

    def refresh_ports(self) -> None:
        current = self.top_bar.port_combo.currentData()
        self.top_bar.port_combo.clear()
        for label, port_id in enumerate_ports():
            self.top_bar.port_combo.addItem(label, port_id)
        if current is not None:
            idx = self.top_bar.port_combo.findData(current)
            if idx >= 0:
                self.top_bar.port_combo.setCurrentIndex(idx)

    def _toggle_connect(self) -> None:
        if self.transport.is_connected:
            self.disconnect_device()
        else:
            self.connect_selected()

    def connect_selected(self) -> None:
        port_id = self.top_bar.port_combo.currentData()
        if not port_id:
            return
        load = self.top_bar.mock_load_combo.currentData() or LoadPreset.A2212_MOTOR
        self.transport.connect_port(str(port_id), load=load)
        self.transport.send_command(build_info())

    def disconnect_device(self) -> None:
        self.scope_grid.stop_polling()
        if self.auto_calib.is_running:
            self.auto_calib.cancel()
        self.transport.disconnect_port()

    def set_mock_load(self, load: LoadPreset) -> None:
        if isinstance(load, LoadPreset):
            self.transport.set_mock_load(load)

    def trigger_estop(self) -> None:
        self.scope_grid.stop_polling()
        if self.auto_calib.is_running:
            self.auto_calib.cancel()
        self.transport.send_command(build_stop())
        self._set_feedback("Đã gửi lệnh dừng an toàn (STOP / E-STOP)", "warning")

    def _safe_send(self, builder, *args) -> None:
        try:
            frame = builder(*args)
        except ValueError as exc:
            self._set_feedback(f"Tham số không hợp lệ: {exc}", "danger")
            return
        self.transport.send_command(frame)

    def _start_auto_calib(self) -> None:
        if self.auto_calib.start():
            self.control_panel.set_calib_running(True)

    def _on_calib_stage(self, step_idx: int, total_steps: int, msg: str) -> None:
        self.control_panel.update_calib_stage(step_idx, total_steps, msg)
        self._set_feedback(msg, "info")

    def _on_calib_completed(self, res: CalibResult) -> None:
        self._presets_pushed_foc = True
        self._presets_pushed_step6 = True
        self.control_panel.set_calib_completed(res)
        self.value_table.set_calib_result(res)
        self._set_feedback("Auto Calib hoàn tất - Sẵn sàng chạy 6-Step & FOC", "success")

    def _on_calib_failed(self, reason: str) -> None:
        self.control_panel.set_calib_failed(reason)
        self._set_feedback(reason, "danger")

    def _on_calib_cancelled(self) -> None:
        self.control_panel.set_calib_cancelled()
        self._set_feedback("Đã hủy Auto Calib", "warning")

    def _on_algo_selected(self, algo: str) -> None:
        self.plots_grid.set_algorithm(algo)

    def _ensure_stopped_before_mode_switch(self, desired_mode: int) -> None:
        if self.last_telemetry is not None and self.last_telemetry.mode not in (0, desired_mode):
            self.transport.send_command(build_stop())

    def _ensure_step6_presets(self) -> None:
        if self._presets_pushed_step6:
            return
        for frame in build_optimized_6step_frames():
            self.transport.send_command(frame)
        self._presets_pushed_step6 = True

    def _ensure_foc_presets(self) -> None:
        if self._presets_pushed_foc:
            return
        res = self.auto_calib.last_result
        rs = res.rs_mohm if res else 105
        ls = res.ls_uh if res else 25
        fl = res.flux_uwb if res else 895
        for frame in build_optimized_foc_frames(rs, ls, fl, include_cfg=True):
            self.transport.send_command(frame)
        self._presets_pushed_foc = True

    def _run_step6_speed(self, target_rpm: int, direction: int) -> None:
        self._ensure_stopped_before_mode_switch(ESC_MODE_SENSORLESS)
        self._ensure_step6_presets()
        self.plots_grid.set_algorithm("step6")
        self._safe_send(build_sl_rpm, target_rpm, direction)
        self._set_feedback(f"Chạy 6-Step Speed PI @ {target_rpm} RPM", "info")

    def _run_step6_duty(self, duty_pm: int, direction: int) -> None:
        self._ensure_stopped_before_mode_switch(ESC_MODE_SENSORLESS)
        self._ensure_step6_presets()
        self.plots_grid.set_algorithm("step6")
        self._safe_send(build_sl_start, duty_pm, direction)
        self._set_feedback(f"Chạy 6-Step Duty @ {duty_pm / 10.0:.1f}%", "info")

    def _run_foc_speed(self, target_rpm: int, direction: int, sensor: int) -> None:
        self._ensure_stopped_before_mode_switch(ESC_MODE_FOC)
        self._ensure_foc_presets()
        self._target_rpm_foc = target_rpm
        self.plots_grid.set_algorithm("foc")
        self.plots_grid.set_target_rpm_hint(target_rpm)
        self._safe_send(build_foc_rpm, target_rpm, direction, sensor)
        self._set_feedback(f"Chạy FOC Speed PI @ {target_rpm} RPM", "info")

    def _run_foc_torque(self, signed_iq_ma: int, sensor: int) -> None:
        self._ensure_stopped_before_mode_switch(ESC_MODE_FOC)
        self._ensure_foc_presets()
        self._target_rpm_foc = None
        self.plots_grid.set_algorithm("foc")
        self.plots_grid.set_target_rpm_hint(None)
        self._safe_send(build_foc_iq, signed_iq_ma, sensor)
        self._set_feedback(f"Chạy FOC Torque @ Iq={signed_iq_ma / 1000.0:+.2f} A", "info")

    def _on_pause_plots(self, paused: bool) -> None:
        self.plots_grid.set_paused(paused)
        self.pause_btn.setText("Tiếp tục" if paused else "Tạm dừng")

    def _on_clear_plots(self) -> None:
        self.plots_grid.clear_plots()
        self._set_feedback("Đã xóa dữ liệu đồ thị", "neutral")

    def _on_connected_changed(self, connected: bool, port_id: str) -> None:
        self.top_bar.set_connected_state(connected, self.transport.is_mock)
        self.control_panel.set_connected(connected)
        self._presets_pushed_foc = False
        self._presets_pushed_step6 = False
        if connected:
            self._set_feedback(f"Đã kết nối {port_id} - Nhấn Auto Calib để nhận dạng", "info")
        else:
            self.kpi_row.reset()
            self.control_panel.reset_calib_display()
            self._set_feedback("Đã ngắt kết nối ESC", "neutral")

    def _on_telemetry(self, tel: TelemetryFrame) -> None:
        self.last_telemetry = tel
        self.top_bar.update_telemetry(tel)
        self.kpi_row.update_telemetry(tel)

        algo = self.control_panel.current_algorithm
        self.plots_grid.push_sample(tel, self.last_sensorless, self.last_foc)
        self.value_table.update_live(tel, self.last_sensorless, self.last_foc, algo, self._target_rpm_foc)

    def _on_sensorless(self, sl: SensorlessFrame) -> None:
        self.last_sensorless = sl
        self.kpi_row.update_sensorless(sl, self.control_panel.current_algorithm == "step6")

    def _on_foc(self, foc: FocFrame) -> None:
        self.last_foc = foc
        self.kpi_row.update_foc(
            foc,
            self.control_panel.current_algorithm == "foc",
            self._target_rpm_foc,
        )

    def _on_response(self, ok: bool, tag: str, extra: list[str]) -> None:
        if ok and tag == "CAP_STAT":
            self.scope_grid.update_stat(extra)
        elif ok and tag == "CAP_DONE":
            expected = int(extra[0]) if extra and extra[0].isdigit() else 512
            self.scope_grid.on_dump_done(expected)
            self._set_feedback("Đã chụp xong sóng 3 pha 16 kHz & FFT", "success")
        elif ok and tag == "FOC_PERF":
            self.scope_grid.update_perf(extra)
        elif not ok and (tag.startswith("CAP_") or tag == "NO_SCOPE"):
            self.scope_grid.on_error(tag)
            self._set_feedback(f"Lỗi Scope 16 kHz: {tag}", "warning")
        elif not ok and tag not in ("PING", "UNKNOWN"):
            self._set_feedback(f"Phản hồi ESC: {tag}", "warning")

    def _set_feedback(self, text: str, status: str) -> None:
        set_status_badge(self.feedback_badge, text, status)

    def closeEvent(self, event: QCloseEvent) -> None:
        self.disconnect_device()
        super().closeEvent(event)


EscDemoMainWindow = EscDebugMainWindow
