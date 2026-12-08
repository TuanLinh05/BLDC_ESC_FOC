"""Unit tests for AutoCalibCoordinator (happy path, fallback, fault, cancel, timeout)."""
from __future__ import annotations

import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PyQt6.QtWidgets import QApplication

from esc_gui.auto_calib import AutoCalibCoordinator, CalibResult
from esc_gui.protocol import build_limit, wrap_frame
from esc_gui.simulator import LoadPreset
from esc_gui.transport import MOCK_PORT_NAME, EscTransport


@pytest.fixture(scope="module")
def qapp():
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    yield app


def _pump(qapp: QApplication, steps: int = 5) -> None:
    for _ in range(steps):
        qapp.processEvents()


def test_auto_calib_full_sequence_on_mock_a2212(qapp: QApplication):
    transport = EscTransport()
    transport.connect_port(MOCK_PORT_NAME, load=LoadPreset.A2212_MOTOR)
    transport.send_command(build_limit(10000, 9000, 15500, 600))
    _pump(qapp)

    coord = AutoCalibCoordinator(transport, step_timeout_ms=4000)
    stages: list[tuple[int, int, str]] = []
    results: list[CalibResult] = []
    failures: list[str] = []

    coord.stage_changed.connect(lambda idx, tot, msg: stages.append((idx, tot, msg)))
    coord.completed.connect(results.append)
    coord.failed.connect(failures.append)

    assert coord.start() is True
    assert coord.is_running is True

    # Step through mock physics: ~350 ms IDENT_RS + ~500 ms IDENT_FLUX = ~850 ms
    for _ in range(25):
        transport.step_mock(50)
        _pump(qapp)
        if results or failures:
            break

    assert failures == []
    assert len(results) == 1
    res = results[0]
    assert res.calibrated is True
    assert res.foc_ident_supported is True
    assert res.rs_mohm == 105
    assert res.ls_uh == 25
    assert res.flux_uwb == 895
    assert res.id_flags == 0x07
    assert res.enc_present is True
    assert coord.is_running is False
    assert len(stages) >= 4

    transport.disconnect_port()
    transport.deleteLater()
    _pump(qapp)


def test_auto_calib_handles_6step_only_firmware_gracefully(qapp: QApplication):
    """If firmware does not implement FOC_IDENT (returns ERR,UNKNOWN), calib falls back cleanly."""
    transport = EscTransport()
    transport.connect_port(MOCK_PORT_NAME, load=LoadPreset.A2212_MOTOR)
    assert transport.mock_sim is not None

    orig_handle = transport.mock_sim.handle_command

    def six_step_only_handle(line: str) -> str:
        if "FOC_IDENT" in line:
            return wrap_frame("ERR,UNKNOWN")
        return orig_handle(line)

    transport.mock_sim.handle_command = six_step_only_handle  # type: ignore[method-assign]

    coord = AutoCalibCoordinator(transport, step_timeout_ms=2000)
    results: list[CalibResult] = []
    failures: list[str] = []
    coord.completed.connect(results.append)
    coord.failed.connect(failures.append)

    assert coord.start() is True
    for _ in range(10):
        transport.step_mock(50)
        _pump(qapp)

    assert failures == []
    assert len(results) == 1
    res = results[0]
    assert res.calibrated is True
    assert res.foc_ident_supported is False
    assert res.rs_mohm == 105
    assert res.flux_uwb == 895

    transport.disconnect_port()
    transport.deleteLater()
    _pump(qapp)


def test_auto_calib_aborts_on_fault_or_cancel(qapp: QApplication):
    transport = EscTransport()
    transport.connect_port(MOCK_PORT_NAME, load=LoadPreset.A2212_MOTOR)
    coord = AutoCalibCoordinator(transport, step_timeout_ms=2000)

    cancelled_calls: list[bool] = []
    failed_msgs: list[str] = []
    coord.cancelled.connect(lambda: cancelled_calls.append(True))
    coord.failed.connect(failed_msgs.append)

    # Start and cancel immediately during IDENT_RS
    assert coord.start() is True
    transport.step_mock(50)
    _pump(qapp)
    coord.cancel()
    _pump(qapp)
    assert cancelled_calls == [True]
    assert coord.is_running is False

    # Inject UVP fault by dropping mock V_bus below 9V -> start/run must abort with error
    transport.set_mock_vbus(5.0)
    transport.step_mock(50)
    _pump(qapp)
    assert coord.start() is True
    for _ in range(5):
        transport.step_mock(50)
        _pump(qapp)
    assert len(failed_msgs) == 1
    assert coord.is_running is False

    transport.disconnect_port()
    transport.deleteLater()
    _pump(qapp)


def test_auto_calib_rejects_when_disconnected_and_handles_timeout(qapp: QApplication):
    transport = EscTransport()
    coord = AutoCalibCoordinator(transport, step_timeout_ms=40)
    failures: list[str] = []
    coord.failed.connect(failures.append)

    assert coord.start() is False
    assert len(failures) == 1

    # Simulate connected port that never replies to CAL_ZERO
    failures.clear()
    transport._connected = True  # noqa: SLF001 - intentional boundary check
    coord2 = AutoCalibCoordinator(transport, step_timeout_ms=40)
    coord2.failed.connect(failures.append)
    assert coord2.start() is True
    coord2._on_step_timeout()  # noqa: SLF001 - deterministic timeout trigger
    assert len(failures) == 1
    assert coord2.is_running is False

    transport._connected = False  # noqa: SLF001
    transport.deleteLater()
    _pump(qapp)
