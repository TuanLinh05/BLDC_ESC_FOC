"""Headless PyQt6 integration tests for the Council Demo ESC GUI."""
from __future__ import annotations

import os
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PyQt6.QtWidgets import QApplication, QScrollArea

from esc_gui.main_window import EscDebugMainWindow
from esc_gui.protocol import (
    ESC_MODE_FAULT,
    ESC_MODE_FOC,
    ESC_MODE_IDLE,
    ESC_MODE_SENSORLESS,
    FOC_SENSOR_HYBRID,
    FOC_SENSOR_SMO,
    FOC_STATE_CLOSED_IQ,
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


def test_gui_no_ai_em_or_en_dashes_anywhere_in_esc_gui():
    """Ensure no em-dash (U+2014) or en-dash (U+2013) appears in any esc_gui Python file."""
    pkg_dir = Path(__file__).resolve().parents[1] / "esc_gui"
    offenders: list[str] = []
    for py_file in pkg_dir.rglob("*.py"):
        text = py_file.read_text(encoding="utf-8")
        if "\u2014" in text or "\u2013" in text:
            offenders.append(str(py_file.relative_to(pkg_dir)))
    assert offenders == [], f"Found forbidden long dashes in: {offenders}"


def test_demo_gui_light_only_connect_and_auto_calib(qapp: QApplication):
    win = EscDebugMainWindow()
    try:
        # Light-only UI: no theme toggle button clutter
        assert not hasattr(win.top_bar, "theme_btn")
        # Default mock load is A2212 motor for instant demo readiness
        assert win.top_bar.mock_load_combo.currentData() == LoadPreset.A2212_MOTOR

        # Connect to Mock Simulator
        idx = win.top_bar.port_combo.findData(MOCK_PORT_NAME)
        assert idx >= 0
        win.top_bar.port_combo.setCurrentIndex(idx)
        win.connect_selected()
        win.transport.send_command(build_limit(10000, 9000, 15500, 600))
        _pump(qapp, 8)

        assert win.transport.is_connected is True
        assert win.control_panel.auto_calib_btn.isEnabled() is True

        # Run 1-click Auto Calib
        win.control_panel.auto_calib_btn.click()
        for _ in range(28):
            win.transport.step_mock(50)
            _pump(qapp, 5)
            if not win.auto_calib.is_running:
                break

        assert win.auto_calib.is_running is False
        assert win.auto_calib.last_result is not None
        assert win.auto_calib.last_result.calibrated is True
        assert "105" in win.control_panel.rs_value_label.text()
        assert "895" in win.control_panel.flux_value_label.text()
        assert win.value_table.rowCount() >= 5

        # 3 tabs (Telemetry, Scope, Details Table), zero QScrollArea, collapsible Calib
        assert win.view_tabs.count() == 3
        assert win.findChildren(QScrollArea) == []
        win.show()
        win.resize(1280, 700)
        _pump(qapp, 4)
        assert win.height() == 700

        assert win.control_panel.calib_body.isVisible() is True
        win.control_panel.calib_toggle_btn.click()
        _pump(qapp, 2)
        assert win.control_panel.calib_body.isVisible() is False
        assert win.control_panel.calib_compact_summary.isVisible() is True
        win.control_panel.calib_toggle_btn.click()
        _pump(qapp, 2)
        assert win.control_panel.calib_body.isVisible() is True
    finally:
        win.disconnect_device()
        win.close()
        win.deleteLater()
        _pump(qapp, 8)


def test_demo_gui_6step_and_foc_separated_plots_and_scope(qapp: QApplication):
    win = EscDebugMainWindow()
    try:
        idx = win.top_bar.port_combo.findData(MOCK_PORT_NAME)
        win.top_bar.port_combo.setCurrentIndex(idx)
        win.connect_selected()
        win.transport.send_command(build_limit(10000, 9000, 15500, 600))
        _pump(qapp, 8)

        # Verify 4 separate plots exist (not merged into 1 crowded plot)
        assert len(win.plots_grid.plot_cards) == 4
        assert win.plots_grid.speed_card is not win.plots_grid.itot_card
        assert win.plots_grid.itot_card is not win.plots_grid.vbus_card
        assert win.plots_grid.vbus_card is not win.plots_grid.effort_card

        # 1) Select 6-Step BEMF algorithm + Speed PI @ 3000 RPM and run
        win.control_panel.algo_step6_btn.click()
        win.control_panel.set_mode("speed")
        win.control_panel.set_setpoint(3000)
        win.control_panel.start_btn.click()

        for _ in range(30):
            win.transport.send_command(build_ping())
            win.transport.step_mock(50)
            _pump(qapp, 4)

        assert win.last_telemetry is not None
        assert win.last_telemetry.mode == ESC_MODE_SENSORLESS
        assert win.last_sensorless is not None
        assert win.last_sensorless.state == SL_STATE_CLOSED
        assert win.last_sensorless.rpm >= 1500
        assert "Duty" in win.plots_grid.effort_card.title_label.text()

        # Stop cleanly
        win.control_panel.stop_btn.click()
        win.transport.step_mock(20)
        _pump(qapp, 6)
        assert win.last_telemetry.mode == ESC_MODE_IDLE

        # 2) Switch to FOC SVPWM WITHOUT clearing plots (must not raise X/Y buffer mismatch)
        win.control_panel.algo_foc_btn.click()
        hyb_idx = win.control_panel.observer_combo.findData(FOC_SENSOR_HYBRID)
        assert hyb_idx >= 0
        win.control_panel.observer_combo.setCurrentIndex(hyb_idx)
        win.control_panel.set_mode("speed")
        win.control_panel.set_setpoint(2600)
        win.control_panel.start_btn.click()

        for _ in range(38):
            win.transport.send_command(build_ping())
            win.transport.step_mock(50)
            _pump(qapp, 4)

        assert win.last_telemetry.mode == ESC_MODE_FOC
        assert win.last_foc is not None
        assert win.last_foc.state == FOC_STATE_CLOSED_RPM
        assert win.last_foc.obs_locked is True
        assert "Iq" in win.plots_grid.effort_card.title_label.text()

        # 3) Switch to FOC Torque (Iq) mode live (using SMO)
        win.control_panel.stop_btn.click()
        win.transport.step_mock(20)
        _pump(qapp, 6)
        smo_idx = win.control_panel.observer_combo.findData(FOC_SENSOR_SMO)
        win.control_panel.observer_combo.setCurrentIndex(smo_idx)
        win.control_panel.set_mode("torque")
        win.control_panel.set_setpoint(1000)
        win.control_panel.start_btn.click()

        for _ in range(36):
            win.transport.send_command(build_ping())
            win.transport.step_mock(50)
            _pump(qapp, 4)

        assert win.last_foc.state == FOC_STATE_CLOSED_IQ

        # 4) Capture 16 kHz Coherent 4x Scope and verify 4 separated Scope plots + ISR perf + auto-repair
        win.view_tabs.setCurrentIndex(1)
        idx_avg4 = win.scope_grid.avg_combo.findData(4)
        assert idx_avg4 >= 0
        win.scope_grid.avg_combo.setCurrentIndex(idx_avg4)
        assert int(win.scope_grid.trig_combo.currentData()) == 1  # Auto-locked to THETA0
        win.scope_grid.capture_btn.click()
        _pump(qapp, 12)
        assert len(win.scope_grid.samples) == SCOPE_LEN
        assert len(win.scope_grid.plot_cards) == 4
        assert "THD:" in win.scope_grid.thd_badge.text() and "--" not in win.scope_grid.thd_badge.text()
        assert "512/512" in win.scope_grid.status_badge.text() and "4x" in win.scope_grid.status_badge.text()
        assert "OVR:0" in win.scope_grid.perf_badge.text()

        # Verify automatic missing-sample repair via FOC_CAP_GET
        for drop_idx in (17, 128, 511):
            win.scope_grid._samples_by_idx.pop(drop_idx, None)
        win.scope_grid._repair_rounds = 0
        win.scope_grid.on_dump_done(SCOPE_LEN)
        _pump(qapp, 12)
        assert len(win.scope_grid.samples) == SCOPE_LEN
        assert "512/512" in win.scope_grid.status_badge.text()

        # 5) Global E-STOP stops motor immediately & Fault recovery works
        win.top_bar.estop_btn.click()
        win.transport.step_mock(20)
        _pump(qapp, 6)
        assert win.last_telemetry.mode == ESC_MODE_IDLE

        # Trigger OVP fault via Mock Vbus > 15.5 V while active, then clear fault
        win.control_panel.start_btn.click()
        win.transport.set_mock_vbus(16.5)
        win.transport.step_mock(20)
        _pump(qapp, 6)
        assert win.last_telemetry.mode == ESC_MODE_FAULT
        assert win.top_bar.clear_fault_btn.isEnabled() is True

        win.transport.set_mock_vbus(12.0)
        win.top_bar.clear_fault_btn.click()
        win.transport.step_mock(20)
        _pump(qapp, 6)
        assert win.last_telemetry.mode == ESC_MODE_IDLE
    finally:
        win.disconnect_device()
        win.close()
        win.deleteLater()
        _pump(qapp, 8)
