"""Main Window for ESC_BTL_01122026 Bring-Up Debug GUI (PyQt6 + pyqtgraph + Zephyr USB CDC)."""
from __future__ import annotations

from typing import Optional

from PyQt6.QtGui import QCloseEvent, QKeySequence, QShortcut
from PyQt6.QtWidgets import (
    QHBoxLayout,
    QMainWindow,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from esc_gui.protocol import (
    FocFrame,
    ScopeSample,
    SensorlessFrame,
    TelemetryFrame,
    build_cal_zero,
    build_clear,
    build_enc_info,
    build_foc_adv,
    build_foc_align,
    build_foc_cap,
    build_foc_cap_dump,
    build_foc_cap_get,
    build_foc_cap_stat,
    build_foc_cfg,
    build_foc_get_id,
    build_foc_ident,
    build_foc_ident_flux,
    build_foc_iq,
    build_foc_load,
    build_foc_nvm_reset,
    build_foc_open,
    build_foc_perf,
    build_foc_pi,
    build_foc_pos,
    build_foc_pos_cfg,
    build_foc_pos_info,
    build_foc_pos_zero,
    build_foc_rpm,
    build_foc_save,
    build_foc_v4,
    build_foc_v5,
    build_info,
    build_limit,
    build_pair,
    build_phase,
    build_pwm,
    build_sl_cfg,
    build_sl_pi,
    build_sl_rpm,
    build_sl_start,
    build_step6,
    build_stop,
    wrap_frame,
)
from esc_gui.simulator import LoadPreset
from esc_gui.theme import SPACING_MD, ThemeManager
from esc_gui.transport import EscTransport, enumerate_ports
from esc_gui.widgets.checklist_panel import ChecklistConsolePanel
from esc_gui.widgets.tab_fet_test import TabFetTest
from esc_gui.widgets.tab_foc import TabFoc
from esc_gui.widgets.tab_pwm_step import TabPwmStep
from esc_gui.widgets.tab_sensorless import TabSensorless
from esc_gui.widgets.tab_sensors import TabSensors
from esc_gui.widgets.top_bar import SafetyTopBar


class EscDebugMainWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("ESC_BTL_01122026 — Sensorless 6-Step, FOC & Bring-Up GUI (STM32F401 Zephyr USB-C)")
        self.resize(1380, 860)
        self.setMinimumSize(1120, 700)

        self.transport = EscTransport(self)
        self.last_telemetry: Optional[TelemetryFrame] = None
        self.last_sensorless: Optional[SensorlessFrame] = None
        self.last_foc: Optional[FocFrame] = None

        self.theme_mgr = ThemeManager(self)
        self.theme_mgr.theme_changed.connect(self._on_theme_changed)

        central = QWidget()
        self.setCentralWidget(central)
        outer = QVBoxLayout(central)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)

        # Global 64px Safety Top Bar
        self.top_bar = SafetyTopBar(self)
        outer.addWidget(self.top_bar)

        # Body: Left tabs (ordered Stage 1 -> Stage 2 -> Stage 3/4) + Right Checklist/Console
        body_wrap = QWidget()
        body = QHBoxLayout(body_wrap)
        body.setContentsMargins(SPACING_MD, SPACING_MD, SPACING_MD, SPACING_MD)
        body.setSpacing(SPACING_MD)

        self.tabs = QTabWidget()
        self.tab_sensors = TabSensors(self)
        self.tab_fet = TabFetTest(self)
        self.tab_pwm = TabPwmStep(self)
        self.tab_sensorless = TabSensorless(self)
        self.tab_foc = TabFoc(self)

        self.tabs.addTab(self.tab_sensors, "1. Cảm biến & Hiệu chuẩn")
        self.tabs.addTab(self.tab_fet, "2. Test FET tĩnh & Cặp chéo")
        self.tabs.addTab(self.tab_pwm, "3 & 4. TIM1 PWM & 6-Step Hở")
        self.tabs.addTab(self.tab_sensorless, "5. Sensorless 6-Step (A2212)")
        self.tabs.addTab(self.tab_foc, "6. FOC (SVPWM & Observer)")
        body.addWidget(self.tabs, 1)

        self.side_panel = ChecklistConsolePanel(self)
        body.addWidget(self.side_panel)
        outer.addWidget(body_wrap, 1)

        # Global Spacebar E-STOP shortcut
        self._estop_shortcut = QShortcut(QKeySequence("Space"), self)
        self._estop_shortcut.activated.connect(self.trigger_estop)

        self._wire_signals()
        self.refresh_ports()
        self.theme_mgr.apply_light()

    def _wire_signals(self) -> None:
        # Top bar
        self.top_bar.refresh_clicked.connect(self.refresh_ports)
        self.top_bar.connect_clicked.connect(self._toggle_connect)
        self.top_bar.estop_clicked.connect(self.trigger_estop)
        self.top_bar.clear_fault_clicked.connect(lambda: self.transport.send_command(build_clear()))
        self.top_bar.theme_clicked.connect(self.theme_mgr.toggle)
        self.top_bar.mock_load_changed.connect(self.set_mock_load)
        self.top_bar.mock_vbus_changed.connect(self.transport.set_mock_vbus)

        # Tab 1: Sensors & Calibration
        self.tab_sensors.cal_zero_clicked.connect(lambda: self.transport.send_command(build_cal_zero()))
        self.tab_sensors.limits_apply_clicked.connect(self._on_apply_limits)
        self.tab_sensors.info_clicked.connect(lambda: self.transport.send_command(build_info()))

        # Tab 2: Static FET & Cross-Phase Pairs
        self.tab_fet.phase_cmd_requested.connect(
            lambda ph, dr, ms: self.transport.send_command(build_phase(ph, dr, ms))
        )
        self.tab_fet.pair_cmd_requested.connect(
            lambda hi, lo, ms: self.transport.send_command(build_pair(hi, lo, ms))
        )
        self.tab_fet.all_off_requested.connect(self.trigger_estop)

        # Tab 3 & 4: PWM & 6-Step
        self.tab_pwm.pwm_start_requested.connect(
            lambda tgt, d, f, dt: self.transport.send_command(build_pwm(tgt, d, f, dt))
        )
        self.tab_pwm.step6_start_requested.connect(
            lambda d, ms, dr: self.transport.send_command(build_step6(d, ms, dr))
        )
        self.tab_pwm.stop_requested.connect(self.trigger_estop)

        # Tab 5: Sensorless 6-Step BEMF (A2212 1000KV)
        self.tab_sensorless.sl_start_duty_requested.connect(
            lambda d, dr: self.transport.send_command(build_sl_start(d, dr))
        )
        self.tab_sensorless.sl_start_rpm_requested.connect(
            lambda r, dr: self.transport.send_command(build_sl_rpm(r, dr))
        )
        self.tab_sensorless.sl_cfg_requested.connect(
            lambda *args: self.transport.send_command(build_sl_cfg(*args))
        )
        self.tab_sensorless.sl_pi_requested.connect(
            lambda kp, ki: self.transport.send_command(build_sl_pi(kp, ki))
        )
        self.tab_sensorless.stop_requested.connect(self.trigger_estop)

        # Tab 6: FOC v3.3 (SVPWM + Ortega / SMO + Flying Start + FW + MT6701)
        self.tab_foc.foc_open_requested.connect(
            lambda vq, erpm, dr: self._safe_send(build_foc_open, vq, erpm, dr)
        )
        self.tab_foc.foc_iq_requested.connect(
            lambda iq, sens: self._safe_send(build_foc_iq, iq, sens)
        )
        self.tab_foc.foc_rpm_requested.connect(
            lambda rpm, dr, sens: self._safe_send(build_foc_rpm, rpm, dr, sens)
        )
        self.tab_foc.foc_pos_requested.connect(
            lambda mdeg: self._safe_send(build_foc_pos, mdeg)
        )
        self.tab_foc.foc_pos_zero_requested.connect(lambda: self._safe_send(build_foc_pos_zero))
        self.tab_foc.foc_pos_cfg_requested.connect(
            lambda kp, ki, kd, mrpm: self._safe_send(build_foc_pos_cfg, kp, ki, kd, mrpm)
        )
        self.tab_foc.foc_pos_info_requested.connect(lambda: self._safe_send(build_foc_pos_info))
        self.tab_foc.foc_cfg_requested.connect(
            lambda *args: self._safe_send(build_foc_cfg, *args)
        )
        self.tab_foc.foc_pi_requested.connect(
            lambda kp, ki: self._safe_send(build_foc_pi, kp, ki)
        )
        self.tab_foc.foc_adv_requested.connect(
            lambda slew, fw, rs, rm, fly: self._safe_send(build_foc_adv, slew, fw, rs, rm, fly)
        )
        self.tab_foc.foc_v4_requested.connect(
            lambda dob, j, mod: self._safe_send(build_foc_v4, dob, j, mod)
        )
        self.tab_foc.foc_v5_requested.connect(
            lambda dt, kr, dc: self._safe_send(build_foc_v5, dt, kr, dc)
        )
        self.tab_foc.foc_perf_requested.connect(
            lambda rst: self._safe_send(build_foc_perf, rst)
        )
        self.tab_foc.foc_ident_requested.connect(lambda: self._safe_send(build_foc_ident))
        self.tab_foc.foc_ident_flux_requested.connect(lambda: self._safe_send(build_foc_ident_flux))
        self.tab_foc.foc_get_id_requested.connect(lambda: self._safe_send(build_foc_get_id))
        self.tab_foc.foc_align_requested.connect(lambda: self._safe_send(build_foc_align))
        self.tab_foc.enc_info_requested.connect(lambda: self._safe_send(build_enc_info))
        self.tab_foc.foc_save_requested.connect(lambda: self._safe_send(build_foc_save))
        self.tab_foc.foc_load_requested.connect(lambda: self._safe_send(build_foc_load))
        self.tab_foc.foc_nvm_reset_requested.connect(lambda: self._safe_send(build_foc_nvm_reset))
        self.tab_foc.foc_cap_requested.connect(
            lambda dec, trig, avg: self._safe_send(build_foc_cap, dec, trig, avg)
        )
        self.tab_foc.foc_cap_stat_requested.connect(lambda: self._safe_send(build_foc_cap_stat))
        self.tab_foc.foc_cap_get_requested.connect(lambda idx: self._safe_send(build_foc_cap_get, idx))
        self.tab_foc.foc_cap_dump_requested.connect(lambda: self._safe_send(build_foc_cap_dump))
        self.tab_foc.stop_requested.connect(self.trigger_estop)

        # Console manual command
        self.side_panel.manual_command.connect(self._send_manual_command)

        # Transport events
        self.transport.connected_changed.connect(self._on_connected_changed)
        self.transport.telemetry_received.connect(self._on_telemetry)
        self.transport.sensorless_received.connect(self._on_sensorless)
        self.transport.foc_received.connect(self._on_foc)
        self.transport.scope_sample_received.connect(self._on_scope_sample)
        self.transport.response_received.connect(self._on_response)
        self.transport.log_line.connect(self.side_panel.append_log)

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
        load = self.top_bar.mock_load_combo.currentData() or LoadPreset.NO_LOAD
        self.transport.connect_port(str(port_id), load=load)
        self.transport.send_command(build_info())

    def disconnect_device(self) -> None:
        self.tab_foc._scope_poll_timer.stop()
        self.tab_foc._scope_repair_timer.stop()
        self.tab_foc._pos_poll_timer.stop()
        self.transport.disconnect_port()

    def set_mock_load(self, load: LoadPreset) -> None:
        if isinstance(load, LoadPreset):
            self.transport.set_mock_load(load)

    def trigger_estop(self) -> None:
        self.transport.send_command(build_stop())

    def _safe_send(self, builder, *args) -> None:
        try:
            frame = builder(*args)
        except ValueError as exc:
            self.side_panel.append_log("SYS", f"LOCAL ERR: {exc}")
            return
        self.transport.send_command(frame)

    def _send_manual_command(self, text: str) -> None:
        cmd = text.strip()
        if not cmd:
            return
        if cmd == "STOP":
            self.transport.send_command("STOP\n")
        elif "*" in cmd:
            self.transport.send_command(cmd + "\n")
        else:
            self.transport.send_command(wrap_frame(cmd))

    def _on_apply_limits(self, imax: int, vmin: int, vmax: int, max_duty: int) -> None:
        self.transport.send_command(build_limit(imax, vmin, vmax, max_duty))
        self.tab_sensorless.set_duty_cap(max_duty)
        self.top_bar.set_imax_ma(imax)

    def _on_connected_changed(self, connected: bool, _port_id: str) -> None:
        self.top_bar.set_connected_state(connected, self.transport.is_mock)

    def _on_telemetry(self, tel: TelemetryFrame) -> None:
        self.last_telemetry = tel
        self.top_bar.update_telemetry(tel)
        self.tab_sensors.update_telemetry(tel)
        self.tab_fet.update_telemetry(tel)
        self.tab_pwm.update_telemetry(tel)
        self.tab_sensorless.update_telemetry(tel)
        self.tab_foc.update_telemetry(tel)
        self.side_panel.auto_evaluate_telemetry(tel)

    def _on_sensorless(self, sl: SensorlessFrame) -> None:
        self.last_sensorless = sl
        self.tab_sensorless.update_sensorless(sl)
        self.side_panel.auto_evaluate_sensorless(sl)

    def _on_foc(self, foc: FocFrame) -> None:
        self.last_foc = foc
        self.tab_foc.update_foc(foc)
        self.side_panel.auto_evaluate_foc(foc)

    def _on_scope_sample(self, samp: ScopeSample) -> None:
        self.tab_foc.on_scope_sample(samp)

    def _on_response(self, ok: bool, tag: str, extra: list[str]) -> None:
        if ok and tag == "CAL_DONE":
            self.tab_sensors.set_cal_done_text(extra)
            self.side_panel.mark_done("s1_cal")
        elif ok and tag == "INFO":
            max_duty = self.tab_sensors.sync_from_info(extra)
            self.tab_sensorless.set_duty_cap(max_duty)
            self.top_bar.set_imax_ma(self.tab_sensors.imax_spin.value())
        elif ok and tag == "ENC_INFO":
            self.tab_foc.update_enc_info(extra)
        elif ok and tag == "POS_INFO":
            self.tab_foc.update_pos_info(extra)
        elif ok and tag == "FOC_ID":
            self.tab_foc.update_foc_id(extra)
        elif ok and tag == "CAP_STAT":
            self.tab_foc.update_scope_stat(extra)
        elif ok and tag == "CAP_DONE":
            self.tab_foc.on_scope_dump_done(extra)
        elif ok and tag == "FOC_PERF":
            self.tab_foc.update_perf(extra)
        elif not ok and (tag.startswith("CAP_") or tag == "NO_SCOPE"):
            self.tab_foc.on_scope_error(tag)
        elif tag in ("FOC_SAVE", "FOC_LOAD", "FOC_NVM_RESET", "NO_NVM") or tag.startswith("NVM_"):
            self.tab_foc.update_nvm_status(ok, tag, extra)
            if ok and tag == "FOC_LOAD":
                self._safe_send(build_foc_get_id)
                self._safe_send(build_info)
                self._safe_send(build_enc_info)
                self._safe_send(build_foc_pos_info)

    def _on_theme_changed(self, is_dark: bool) -> None:
        self.top_bar.theme_btn.setText("Light" if is_dark else "Dark")
        self.tab_sensors.apply_plot_theme(self.theme_mgr.tokens)
        self.tab_sensorless.apply_plot_theme(self.theme_mgr.tokens)
        self.tab_foc.apply_plot_theme(self.theme_mgr.tokens)

    def closeEvent(self, event: QCloseEvent) -> None:
        self.disconnect_device()
        super().closeEvent(event)
