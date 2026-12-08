"""Headless PyQt6 integration tests for ESC_BTL_01122026 Debug GUI (offscreen)."""
from __future__ import annotations

import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PyQt6.QtWidgets import QApplication

from esc_gui.main_window import EscDebugMainWindow
from esc_gui.protocol import (
    ESC_MODE_FAULT,
    ESC_MODE_FOC,
    ESC_MODE_IDLE,
    ESC_MODE_PWM,
    ESC_MODE_SENSORLESS,
    ESC_MODE_STATIC,
    FOC_SENSOR_HYBRID,
    FOC_SENSOR_MT6701,
    FOC_SENSOR_SMO,
    FOC_STATE_CLOSED_POS,
    FOC_STATE_CLOSED_RPM,
    SCOPE_LEN,
    SL_STATE_CLOSED,
    build_limit,
    build_ping,
)
from esc_gui.simulator import LoadPreset
from esc_gui.transport import MOCK_PORT_NAME


@pytest.fixture(scope="module")
def qapp():
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    yield app


def _pump(qapp: QApplication, steps: int = 8) -> None:
    for _ in range(steps):
        qapp.processEvents()


def test_gui_connect_mock_stage1_sensors_and_theme_toggle(qapp: QApplication):
    win = EscDebugMainWindow()
    try:
        # Toggle dark / light theme cleanly
        assert win.theme_mgr.is_dark is False
        win.top_bar.theme_btn.click()
        assert win.theme_mgr.is_dark is True
        win.top_bar.theme_btn.click()
        assert win.theme_mgr.is_dark is False

        # Select MOCK simulator and connect
        idx = win.top_bar.port_combo.findData(MOCK_PORT_NAME)
        assert idx >= 0
        win.top_bar.port_combo.setCurrentIndex(idx)
        win.connect_selected()
        _pump(qapp, 10)

        # Force deterministic simulator tick & telemetry push
        win.transport.step_mock(50)
        _pump(qapp, 10)

        assert win.last_telemetry is not None
        assert win.last_telemetry.mode == ESC_MODE_IDLE
        assert 11500 <= win.last_telemetry.v_bus_mv <= 12500
        # Stage 1 sensors table populated with 8 rows
        assert win.tab_sensors.table.rowCount() == 8
        assert "12." in win.top_bar.vbus_badge.text()

        # Trigger Stage 1 zero calibration
        win.tab_sensors.cal_btn.click()
        win.transport.step_mock(20)
        _pump(qapp, 10)
        assert win.transport.mock_sim is not None
        assert win.transport.mock_sim.calibrated is True
    finally:
        win.disconnect_device()
        win.close()
        win.deleteLater()
        _pump(qapp, 8)


def test_gui_stage2_fet_and_stage3_pwm_and_estop(qapp: QApplication):
    win = EscDebugMainWindow()
    try:
        idx = win.top_bar.port_combo.findData(MOCK_PORT_NAME)
        win.top_bar.port_combo.setCurrentIndex(idx)
        win.connect_selected()
        _pump(qapp, 10)

        # Stage 2A: Press HI_U preset -> simulator enters STATIC with ZCD=(1,0,0)
        win.tab_fet.send_hi_preset("U")
        win.transport.step_mock(30)
        _pump(qapp, 10)
        assert win.last_telemetry is not None
        assert win.last_telemetry.mode == ESC_MODE_STATIC
        assert win.last_telemetry.zcd_mask == 0b001

        # Stage 2C: Switch load to 10 Ohm U-V and command PAIR U->V
        win.set_mock_load(LoadPreset.LOAD_10OHM_UV)
        win.tab_fet.send_pair_preset("U", "V")
        win.transport.step_mock(30)
        _pump(qapp, 10)
        assert win.last_telemetry.i_total_ma > 1000
        assert win.last_telemetry.i_phase_ma[0] > 1000
        assert win.last_telemetry.i_phase_ma[1] < -1000

        # Global E-STOP immediately brings ESC back to IDLE (ALL OFF)
        win.top_bar.estop_btn.click()
        win.transport.step_mock(20)
        _pump(qapp, 10)
        assert win.last_telemetry.mode == ESC_MODE_IDLE
        assert win.last_telemetry.fet_mask == 0

        # Stage 3: Start TIM1 PWM (safe 20% duty, 16 kHz, 1000 ns dead-time)
        win.set_mock_load(LoadPreset.NO_LOAD)
        win.tab_pwm.start_pwm()
        win.transport.step_mock(30)
        _pump(qapp, 10)
        assert win.last_telemetry.mode == ESC_MODE_PWM

        # Inject 4 Ohm OCP fault via heavy load + PAIR -> latches FAULT, then Clear Fault
        win.top_bar.estop_btn.click()
        win.set_mock_load(LoadPreset.LOAD_4OHM_UV)
        win.tab_fet.send_pair_preset("U", "V")
        win.transport.step_mock(20)
        _pump(qapp, 10)
        assert win.last_telemetry.mode == ESC_MODE_FAULT
        assert win.last_telemetry.fet_mask == 0

        # Clear fault button recovers to IDLE
        win.top_bar.clear_fault_btn.click()
        win.transport.step_mock(20)
        _pump(qapp, 10)
        assert win.last_telemetry.mode == ESC_MODE_IDLE
    finally:
        win.disconnect_device()
        win.close()
        win.deleteLater()
        _pump(qapp, 8)


def test_gui_tab4_sensorless_a2212_closed_loop_and_fault_banner(qapp: QApplication):
    win = EscDebugMainWindow()
    try:
        idx = win.top_bar.port_combo.findData(MOCK_PORT_NAME)
        win.top_bar.port_combo.setCurrentIndex(idx)
        win.connect_selected()
        win.set_mock_load(LoadPreset.A2212_MOTOR)
        _pump(qapp, 8)

        # Switch to Tab 5 (Sensorless 6-Step A2212), verify v2.5 optimal defaults, start at 25% duty CW
        assert win.tabs.count() == 5
        assert win.tab_sensorless.ramp_start_spin.value() == 13000
        assert win.tab_sensorless.adv_spin.value() == 10
        assert win.tab_sensorless.kp_spin.value() == 28
        assert win.tab_sensorless.ki_spin.value() == 145
        win.tab_sensorless.duty_slider.setValue(250)
        win.tab_sensorless.start_sensorless()

        for _ in range(30):
            win.transport.send_command(build_ping())
            win.transport.step_mock(50)
            _pump(qapp, 3)

        assert win.last_telemetry is not None
        assert win.last_telemetry.mode == ESC_MODE_SENSORLESS
        assert win.last_sensorless is not None
        assert win.last_sensorless.state == SL_STATE_CLOSED
        assert win.last_sensorless.rpm >= 1500
        assert win.side_panel.checks["s5_sl"].isChecked() is True

        # Switch live to Speed PI mode (3200 RPM)
        win.tab_sensorless.mode_pi_radio.setChecked(True)
        win.tab_sensorless.target_rpm_spin.setValue(3200)
        win.tab_sensorless.start_sensorless()
        for _ in range(20):
            win.transport.send_command(build_ping())
            win.transport.step_mock(50)
            _pump(qapp, 3)
        assert win.last_sensorless.pi_mode is True

        # Stop cleanly and verify Tab 1 fault banner text when FAULT occurs
        win.tab_sensorless.stop_btn.click()
        win.transport.step_mock(20)
        _pump(qapp, 5)
        assert win.last_telemetry.mode == ESC_MODE_IDLE

        # Verify Tab 1 idle_badge explicitly reports FAULT (not "Đang kích công suất")
        win.set_mock_load(LoadPreset.LOAD_4OHM_UV)
        win.tab_fet.send_pair_preset("U", "V")
        win.transport.step_mock(20)
        _pump(qapp, 5)
        assert win.last_telemetry.mode == ESC_MODE_FAULT
        assert "FAULT" in win.tab_sensors.idle_badge.text()
    finally:
        win.disconnect_device()
        win.close()
        win.deleteLater()
        _pump(qapp, 8)


def test_gui_tab6_foc_v3_observer_rpm_encoder_and_theme(qapp: QApplication):
    win = EscDebugMainWindow()
    try:
        idx = win.top_bar.port_combo.findData(MOCK_PORT_NAME)
        win.top_bar.port_combo.setCurrentIndex(idx)
        win.connect_selected()
        win.set_mock_load(LoadPreset.A2212_MOTOR)
        win.transport.send_command(build_limit(10000, 9000, 15500, 600))
        _pump(qapp, 8)

        # Verify Tab 6 bench-calibrated A2212 FOC v3.3 defaults
        assert win.tab_foc.rs_spin.value() == 105
        assert win.tab_foc.ls_spin.value() == 25
        assert win.tab_foc.flux_spin.value() == 895
        assert win.tab_foc.bw_spin.value() == 350
        assert win.tab_foc.slew_spin.value() == 6000
        assert win.tab_foc.fly_chk.isChecked() is True

        # Apply FOC_CFG / FOC_PI / FOC_ADV + Query MT6701 & FOC_GET_ID
        win.tab_foc.apply_tuning()
        win.tab_foc.enc_btn.click()
        win.tab_foc.get_id_btn.click()
        _pump(qapp, 8)
        assert "MT6701:" in win.tab_foc.enc_badge.text()

        # Start Sensorless FOC Speed PI @ 2500 RPM CW using SMO (sensor=3)
        smo_idx = win.tab_foc.sensor_combo.findData(FOC_SENSOR_SMO)
        assert smo_idx >= 0
        win.tab_foc.sensor_combo.setCurrentIndex(smo_idx)
        win.tab_foc.mode_rpm_radio.setChecked(True)
        win.tab_foc.rpm_spin.setValue(2500)
        win.tab_foc.start_foc()
        for _ in range(38):
            win.transport.send_command(build_ping())
            win.transport.step_mock(50)
            _pump(qapp, 3)

        assert win.last_telemetry is not None and win.last_telemetry.mode == ESC_MODE_FOC
        assert win.last_foc is not None and win.last_foc.state == FOC_STATE_CLOSED_RPM
        assert win.last_foc.sensor_mode == FOC_SENSOR_SMO
        assert win.last_foc.obs_locked is True
        assert win.side_panel.checks["s6_foc"].isChecked() is True

        # Verify Tab 6 v3.4 + v3.5 defaults (DOB=15 Hz, Overmod=900 pm, DT=12 pm, H6-PR=700 mOhm, Hybrid)
        assert win.tab_foc.dob_bw_spin.value() == 15
        assert win.tab_foc.mod_max_spin.value() == 900
        assert win.tab_foc.dt_comp_spin.value() == 12
        assert win.tab_foc.h6_kr_spin.value() == 700
        hyb_idx = win.tab_foc.sensor_combo.findData(FOC_SENSOR_HYBRID)
        assert hyb_idx >= 0

        # Verify NVM save is safely rejected while motor is spinning
        win.tab_foc.save_nvm_btn.click()
        _pump(qapp, 8)
        assert "NVM_BUSY" in win.tab_foc.nvm_status_label.text()

        # Trigger 16 kHz Coherent 4x Scope capture while spinning & verify FFT/THD + ISR perf + auto-repair
        win.tab_foc.subtabs.setCurrentIndex(1)
        idx_avg4 = win.tab_foc.scope_avg_combo.findData(4)
        assert idx_avg4 >= 0
        win.tab_foc.scope_avg_combo.setCurrentIndex(idx_avg4)
        assert int(win.tab_foc.scope_trig_combo.currentData()) == 1  # Auto-locked to THETA0
        win.tab_foc.request_scope_capture()
        _pump(qapp, 12)
        assert len(win.tab_foc._scope_samples) == SCOPE_LEN
        assert "DONE" in win.tab_foc.scope_status_badge.text() and "512/512" in win.tab_foc.scope_status_badge.text()
        assert "OVR:0" in win.tab_foc.scope_perf_badge.text()
        assert "THD:" in win.tab_foc.scope_thd_label.text() and "--" not in win.tab_foc.scope_thd_label.text()

        # Verify paced missing-sample auto-repair via FOC_CAP_GET
        for drop_idx in (17, 128, 511):
            win.tab_foc._scope_by_idx.pop(drop_idx, None)
        win.tab_foc._scope_repair_rounds = 0
        win.tab_foc.on_scope_dump_done([str(SCOPE_LEN)])
        _pump(qapp, 12)
        assert len(win.tab_foc._scope_samples) == SCOPE_LEN
        assert "512/512" in win.tab_foc.scope_status_badge.text()
        win.tab_foc.subtabs.setCurrentIndex(0)

        # Toggle Dark theme cleanly with Tab 6 + Scope plots active
        win.top_bar.theme_btn.click()
        assert win.theme_mgr.is_dark is True
        win.top_bar.theme_btn.click()
        assert win.theme_mgr.is_dark is False

        # Stop cleanly via Tab 6 stop button, then verify v3.6 Position Control + NVM Save/Load in IDLE
        win.tab_foc.stop_btn.click()
        win.transport.step_mock(20)
        _pump(qapp, 8)
        assert win.tab_foc.pos_kp_spin.value() == 6000
        assert win.tab_foc.pos_ki_spin.value() == 45000
        assert win.tab_foc.pos_kd_spin.value() == 150
        assert win.tab_foc.pos_max_rpm_spin.value() == 1500

        # Align MT6701 -> command +90 deg preset -> verify CLOSED_POS & live Pos KPI -> Zero Home -> STOP
        win.tab_foc.align_btn.click()
        for _ in range(12):
            win.transport.send_command(build_ping())
            win.transport.step_mock(50)
            _pump(qapp, 3)
        win.tab_foc.pos_zero_btn.click()
        win.tab_foc.pos_preset_btns[90].click()
        for _ in range(20):
            win.transport.send_command(build_ping())
            win.transport.step_mock(50)
            _pump(qapp, 3)
        win.tab_foc.pos_info_btn.click()
        _pump(qapp, 8)
        assert win.last_foc is not None and win.last_foc.state == FOC_STATE_CLOSED_POS
        assert win.last_foc.sensor_mode == FOC_SENSOR_MT6701
        assert "/ +90.0°" in win.tab_foc.pos_label.text()

        win.tab_foc.stop_btn.click()
        win.transport.step_mock(20)
        _pump(qapp, 8)
        win.tab_foc.save_nvm_btn.click()
        _pump(qapp, 8)
        assert "Đã lưu" in win.tab_foc.nvm_status_label.text()
        win.tab_foc.load_nvm_btn.click()
        _pump(qapp, 8)
        assert "Đã nạp" in win.tab_foc.nvm_status_label.text()
        win.transport.step_mock(20)
        _pump(qapp, 5)
        assert win.last_telemetry.mode == ESC_MODE_IDLE
    finally:
        win.disconnect_device()
        win.close()
        win.deleteLater()
        _pump(qapp, 8)
