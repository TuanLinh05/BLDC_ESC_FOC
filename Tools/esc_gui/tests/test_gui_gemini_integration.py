"""Headless PyQt6 integration tests for the gemini-frontend-design ESC GUI variant."""
from __future__ import annotations

import os
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PyQt6.QtWidgets import QApplication, QScrollArea

from esc_gui.protocol import (
    ESC_MODE_FAULT,
    ESC_MODE_FOC,
    ESC_MODE_IDLE,
    ESC_MODE_SENSORLESS,
    FOC_SENSOR_HYBRID,
    FOC_STATE_CLOSED_RPM,
    SCOPE_LEN,
    SL_STATE_CLOSED,
    build_limit,
    build_ping,
)
from esc_gui.simulator import LoadPreset
from esc_gui.transport import MOCK_PORT_NAME
from esc_gui_gemini.main_window import EscGeminiMainWindow


@pytest.fixture(scope="module")
def qapp():
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    yield app


def _pump(qapp: QApplication, steps: int = 8) -> None:
    for _ in range(steps):
        qapp.processEvents()


def test_gemini_gui_no_em_or_en_dashes():
    pkg_dir = Path(__file__).resolve().parents[1] / "esc_gui_gemini"
    offenders: list[str] = []
    for py_file in pkg_dir.rglob("*.py"):
        text = py_file.read_text(encoding="utf-8")
        if "\u2014" in text or "\u2013" in text:
            offenders.append(str(py_file.relative_to(pkg_dir)))
    assert offenders == [], f"Found forbidden long dashes in: {offenders}"


def test_gemini_gui_connect_auto_calib_and_segmented_controls(qapp: QApplication):
    win = EscGeminiMainWindow()
    try:
        assert not hasattr(win.top_bar, "theme_btn")
        assert win.top_bar.mock_load_combo.currentData() == LoadPreset.A2212_MOTOR

        idx = win.top_bar.port_combo.findData(MOCK_PORT_NAME)
        assert idx >= 0
        win.top_bar.port_combo.setCurrentIndex(idx)
        win.connect_selected()
        win.transport.send_command(build_limit(10000, 9000, 15500, 600))
        _pump(qapp, 8)

        assert win.transport.is_connected is True
        win.control_rail.auto_calib_btn.click()
        for _ in range(28):
            win.transport.step_mock(50)
            _pump(qapp, 4)
            if not win.auto_calib.is_running:
                break

        assert win.auto_calib.last_result is not None
        assert win.auto_calib.last_result.calibrated is True
        assert "105 mOhm" in win.control_rail.rs_val.text()
        assert "895 uWb" in win.control_rail.flux_val.text()
        assert win.value_table.rowCount() == 5

        # 3 tabs, zero QScrollArea overflow, compact 700px laptop height, collapsible Calib
        assert win.view_tabs.count() == 3
        assert win.findChildren(QScrollArea) == []
        win.show()
        win.resize(1280, 700)
        _pump(qapp, 4)
        assert win.height() == 700

        assert win.control_rail.calib_body.isVisible() is True
        win.control_rail.calib_toggle_btn.click()
        _pump(qapp, 2)
        assert win.control_rail.calib_body.isVisible() is False
        assert win.control_rail.calib_compact_summary.isVisible() is True
        win.control_rail.calib_toggle_btn.click()
        _pump(qapp, 2)
        assert win.control_rail.calib_body.isVisible() is True
    finally:
        win.disconnect_device()
        win.close()
        win.deleteLater()
        _pump(qapp, 8)


def test_gemini_gui_6step_to_foc_live_switch_separated_plots_and_scope(qapp: QApplication):
    win = EscGeminiMainWindow()
    try:
        idx = win.top_bar.port_combo.findData(MOCK_PORT_NAME)
        win.top_bar.port_combo.setCurrentIndex(idx)
        win.connect_selected()
        win.transport.send_command(build_limit(10000, 9000, 15500, 600))
        _pump(qapp, 8)

        assert len(win.plots_grid.plot_cards) == 4
        assert len(win.scope_grid.plot_cards) == 4

        # 1) 6-Step Speed PI @ 3000 RPM
        win.control_rail.algo_toggle.select("step6")
        win.control_rail.mode_toggle.select("speed")
        win.control_rail.set_setpoint(3000)
        win.control_rail.start_btn.click()

        for _ in range(30):
            win.transport.send_command(build_ping())
            win.transport.step_mock(50)
            _pump(qapp, 3)

        assert win.last_telemetry is not None
        assert win.last_telemetry.mode == ESC_MODE_SENSORLESS
        assert win.last_sensorless is not None
        assert win.last_sensorless.state == SL_STATE_CLOSED
        assert "Duty" in win.plots_grid.effort_card.title_label.text()

        # 2) Switch to FOC Speed PI without clearing plots
        win.control_rail.stop_btn.click()
        win.transport.step_mock(20)
        _pump(qapp, 5)
        win.control_rail.algo_toggle.select("foc")
        hyb_idx = win.control_rail.observer_combo.findData(FOC_SENSOR_HYBRID)
        win.control_rail.observer_combo.setCurrentIndex(hyb_idx)
        win.control_rail.set_setpoint(2800)
        win.control_rail.start_btn.click()

        for _ in range(38):
            win.transport.send_command(build_ping())
            win.transport.step_mock(50)
            _pump(qapp, 3)

        assert win.last_telemetry.mode == ESC_MODE_FOC
        assert win.last_foc is not None
        assert win.last_foc.state == FOC_STATE_CLOSED_RPM
        assert "Iq" in win.plots_grid.effort_card.title_label.text()

        # 3) Scope 16 kHz capture
        win.view_tabs.setCurrentIndex(1)
        win.scope_grid.capture_btn.click()
        _pump(qapp, 12)
        assert len(win.scope_grid.samples) == SCOPE_LEN
        assert "THD:" in win.scope_grid.thd_label.text() and "--" not in win.scope_grid.thd_label.text()

        # 4) E-STOP + Fault Recovery
        win.top_bar.estop_btn.click()
        win.transport.step_mock(20)
        _pump(qapp, 5)
        assert win.last_telemetry.mode == ESC_MODE_IDLE

        win.control_rail.start_btn.click()
        win.transport.set_mock_vbus(16.5)
        win.transport.step_mock(20)
        _pump(qapp, 5)
        assert win.last_telemetry.mode == ESC_MODE_FAULT
        assert win.top_bar.clear_fault_btn.isEnabled() is True

        win.transport.set_mock_vbus(12.0)
        win.top_bar.clear_fault_btn.click()
        win.transport.step_mock(20)
        _pump(qapp, 5)
        assert win.last_telemetry.mode == ESC_MODE_IDLE
    finally:
        win.disconnect_device()
        win.close()
        win.deleteLater()
        _pump(qapp, 8)
