"""Non-blocking USB-C CDC Serial & Mock Simulator transport manager (QThread-safe)."""
from __future__ import annotations

from queue import Empty, Queue
from typing import Optional

from PyQt6.QtCore import QObject, QThread, QTimer, pyqtSignal
import serial
from serial.tools import list_ports

from esc_gui.protocol import (
    build_ping,
    build_stop,
    parse_foc,
    parse_response,
    parse_scope_sample,
    parse_sensorless,
    parse_telemetry,
)
from esc_gui.simulator import EscBoardSimulator, LoadPreset

MOCK_PORT_NAME = "MOCK_SIM (ESC_BTL_01122026)"


def enumerate_ports() -> list[tuple[str, str]]:
    """Return list of (display_label, port_id) with built-in Mock Simulator first."""
    items: list[tuple[str, str]] = [(MOCK_PORT_NAME, MOCK_PORT_NAME)]
    for p in list_ports.comports():
        desc = p.description or "USB Serial"
        items.append((f"{p.device} — {desc}", p.device))
    return items


class _SerialReaderThread(QThread):
    line_received = pyqtSignal(str)
    error_occurred = pyqtSignal(str)

    def __init__(self, port: str, baudrate: int = 115200) -> None:
        super().__init__()
        self._port = port
        self._baudrate = baudrate
        self._tx_q: Queue[str] = Queue()
        self._stop_flag = False

    def enqueue(self, line: str) -> None:
        self._tx_q.put(line)

    def request_stop(self) -> None:
        self._stop_flag = True

    def run(self) -> None:
        ser: Optional[serial.Serial] = None
        try:
            ser = serial.Serial(
                port=self._port,
                baudrate=self._baudrate,
                timeout=0.02,
                write_timeout=3.5,  # Tolerate 1-2 s STM32F401 Sector-5 Flash erase stall
            )
            # Assert DTR so Zephyr usb_link_is_open() detects the connected GUI immediately
            ser.dtr = True
            ser.rts = True
            ser.reset_input_buffer()

            rx_buf = bytearray()
            while not self._stop_flag:
                while True:
                    try:
                        out = self._tx_q.get_nowait()
                    except Empty:
                        break
                    ser.write(out.encode("ascii"))

                chunk = ser.read(256)
                if chunk:
                    rx_buf.extend(chunk)
                    while b"\n" in rx_buf:
                        idx = rx_buf.index(b"\n")
                        raw_line = bytes(rx_buf[: idx + 1]).decode("ascii", errors="ignore")
                        del rx_buf[: idx + 1]
                        if raw_line.strip():
                            self.line_received.emit(raw_line)
        except Exception as exc:
            self.error_occurred.emit(str(exc))
        finally:
            if ser is not None and ser.is_open:
                try:
                    ser.write(build_stop().encode("ascii"))
                    ser.flush()
                except Exception:
                    pass
                try:
                    ser.close()
                except Exception:
                    pass


class EscTransport(QObject):
    """Unified interface for both real USB-C CDC hardware and offline Mock ESC Simulator."""

    connected_changed = pyqtSignal(bool, str)
    telemetry_received = pyqtSignal(object)
    sensorless_received = pyqtSignal(object)
    foc_received = pyqtSignal(object)
    scope_sample_received = pyqtSignal(object)
    response_received = pyqtSignal(bool, str, list)
    log_line = pyqtSignal(str, str)  # direction ("TX"|"RX"|"SYS"), message

    def __init__(self, parent: Optional[QObject] = None) -> None:
        super().__init__(parent)
        self._thread: Optional[_SerialReaderThread] = None
        self.mock_sim: Optional[EscBoardSimulator] = None
        self._connected = False
        self._port_id = ""

        # 200 ms heartbeat PING timer (required by firmware 600 ms watchdog)
        self._hb_timer = QTimer(self)
        self._hb_timer.setInterval(200)
        self._hb_timer.timeout.connect(self._on_heartbeat)

        # 50 ms simulator tick timer (20 Hz telemetry in Mock mode)
        self._mock_timer = QTimer(self)
        self._mock_timer.setInterval(50)
        self._mock_timer.timeout.connect(self._on_mock_tick)

    @property
    def is_connected(self) -> bool:
        return self._connected

    @property
    def is_mock(self) -> bool:
        return self.mock_sim is not None

    def connect_port(self, port_id: str, load: LoadPreset = LoadPreset.NO_LOAD) -> None:
        self.disconnect_port()
        self._port_id = port_id

        if port_id == MOCK_PORT_NAME:
            self.mock_sim = EscBoardSimulator(v_bus_v=12.0, load=load, noise_lsb=1.0)
            self._connected = True
            self._mock_timer.start()
            self._hb_timer.start()
            self.log_line.emit("SYS", f"Connected to {MOCK_PORT_NAME} ({load.value})")
            self.connected_changed.emit(True, MOCK_PORT_NAME)
            self._emit_line(self.mock_sim.format_telemetry())
            self._emit_line(self.mock_sim.format_sensorless())
            self._emit_line(self.mock_sim.format_foc())
            return

        self._thread = _SerialReaderThread(port_id, baudrate=115200)
        self._thread.line_received.connect(self._emit_line)
        self._thread.error_occurred.connect(self._on_serial_error)
        self._thread.start()
        self._connected = True
        self._hb_timer.start()
        self.log_line.emit("SYS", f"Opened USB CDC {port_id}")
        self.connected_changed.emit(True, port_id)

    def disconnect_port(self) -> None:
        if self._connected:
            self.send_command(build_stop())
        self._hb_timer.stop()
        self._mock_timer.stop()

        if self._thread is not None:
            self._thread.request_stop()
            self._thread.wait(500)
            self._thread = None

        self.mock_sim = None
        was_connected = self._connected
        self._connected = False
        if was_connected:
            self.log_line.emit("SYS", "Disconnected (STOP sent)")
            self.connected_changed.emit(False, "")

    def set_mock_load(self, load: LoadPreset) -> None:
        if self.mock_sim is not None:
            self.mock_sim.load = load
            self.log_line.emit("SYS", f"Mock load -> {load.value}")

    def set_mock_vbus(self, volts: float) -> None:
        if self.mock_sim is not None:
            self.mock_sim.v_bus_v = volts
            self.log_line.emit("SYS", f"Mock V_bus -> {volts:.2f} V")

    def step_mock(self, dt_ms: int = 50) -> None:
        """Deterministic helper for GUI integration tests and instant mock updates."""
        if self.mock_sim is not None:
            self.mock_sim.step(dt_ms)
            self._emit_line(self.mock_sim.format_telemetry())
            self._emit_line(self.mock_sim.format_sensorless())
            self._emit_line(self.mock_sim.format_foc())

    def send_command(self, framed_cmd: str) -> None:
        if not self._connected:
            return
        clean = framed_cmd.strip()
        if not clean.startswith("PING"):
            self.log_line.emit("TX", clean)

        if self.mock_sim is not None:
            resp = self.mock_sim.handle_command(framed_cmd)
            if not clean.startswith("PING"):
                self._emit_line(resp)
            else:
                # Quietly handle PING ack without spamming console
                ok, tag, extra = parse_response(resp)
                self.response_received.emit(ok, tag, extra)
            for queued in self.mock_sim.drain_pending_lines():
                self._emit_line(queued)
            return

        if self._thread is not None:
            self._thread.enqueue(framed_cmd if framed_cmd.endswith("\n") else framed_cmd + "\n")

    def _on_heartbeat(self) -> None:
        if self._connected:
            self.send_command(build_ping())

    def _on_mock_tick(self) -> None:
        if self.mock_sim is not None:
            self.mock_sim.step(50)
            self._emit_line(self.mock_sim.format_telemetry())
            self._emit_line(self.mock_sim.format_sensorless())
            self._emit_line(self.mock_sim.format_foc())

    def _on_serial_error(self, msg: str) -> None:
        self.log_line.emit("SYS", f"Serial error: {msg}")
        self.disconnect_port()

    def _emit_line(self, line: str) -> None:
        clean = line.strip()
        if not clean:
            return
        if clean.startswith("TEL,"):
            tel = parse_telemetry(clean)
            if tel is not None:
                self.telemetry_received.emit(tel)
            return
        if clean.startswith("SL,"):
            sl = parse_sensorless(clean)
            if sl is not None:
                self.sensorless_received.emit(sl)
            return
        if clean.startswith("FOC,"):
            foc = parse_foc(clean)
            if foc is not None:
                self.foc_received.emit(foc)
            return
        if clean.startswith("CAP,") or clean.startswith("OK,CAP,"):
            samp = parse_scope_sample(clean)
            if samp is not None:
                self.scope_sample_received.emit(samp)
            return

        ok, tag, extra = parse_response(clean)
        if tag != "PING":
            self.log_line.emit("RX", clean)
        self.response_received.emit(ok, tag, extra)
