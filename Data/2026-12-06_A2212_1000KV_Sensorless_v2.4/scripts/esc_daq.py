"""Safe, supervised USB-C CDC data acquisition harness for ESC_BTL_01122026 (STM32F401 v2.4).

Hardware safety guardrails (unregulated 12V adapter, no bench current limit):
  - Always issues bare STOP\n on enter, on exit (finally), and immediately on ANY safety trip.
  - Sends PING heartbeat every 150 ms (< 600 ms firmware watchdog).
  - Monitors every 50 Hz TEL & SL frame for fault_mask, V_bus sag/spike, I_total, I_phase, ZCD misses.
"""
from __future__ import annotations

import csv
import json
from pathlib import Path
import sys
import time
from typing import Any, Optional

import serial

GUI_ROOT = Path(r"D:\HK261\DTCSUD\BTL_02\Tools\esc_debug_gui")
if str(GUI_ROOT) not in sys.path:
    sys.path.insert(0, str(GUI_ROOT))

from esc_gui.protocol import (  # noqa: E402
    SL_STATE_CLOSED,
    SL_STATE_IDLE,
    SensorlessFrame,
    TelemetryFrame,
    build_cal_zero,
    build_clear,
    build_info,
    build_limit,
    build_ping,
    build_sl_cfg,
    build_sl_pi,
    build_sl_rpm,
    build_sl_start,
    build_stop,
    build_stream,
    decode_faults,
    parse_response,
    parse_sensorless,
    parse_telemetry,
)


class SafetyAbort(RuntimeError):
    """Raised when host safety supervisor aborts a run and cuts power."""


class EscSession:
    """Synchronous, safety-supervised session over COM23 with 50 Hz TEL+SL logging."""

    def __init__(
        self,
        port: str = "COM23",
        baudrate: int = 115200,
        vmin_abort_mv: int = 10200,
        vmax_abort_mv: int = 14800,
        imax_total_abort_ma: int = 5500,
        imax_phase_abort_ma: int = 9200,
        max_closed_misses: int = 5,
    ) -> None:
        self.port = port
        self.baudrate = baudrate
        self.vmin_abort_mv = vmin_abort_mv
        self.vmax_abort_mv = vmax_abort_mv
        self.imax_total_abort_ma = imax_total_abort_ma
        self.imax_phase_abort_ma = imax_phase_abort_ma
        self.max_closed_misses = max_closed_misses

        self.ser: Optional[serial.Serial] = None
        self._rx_buf = bytearray()
        self._last_ping = 0.0
        self._t0 = time.monotonic()

        self.tel_rows: list[dict[str, Any]] = []
        self.sl_rows: list[dict[str, Any]] = []
        self.last_tel: Optional[TelemetryFrame] = None
        self.last_sl: Optional[SensorlessFrame] = None
        self.responses: list[tuple[float, bool, str, list[str]]] = []
        self.phase_tag: str = "init"
        self.supervise_active: bool = False
        self.in_startup_window: bool = False
        self._itot_hi_cnt: int = 0
        self._iph_hi_cnt: int = 0
        self._vbus_lo_cnt: int = 0
        self.transient_spikes: int = 0

    def __enter__(self) -> "EscSession":
        self.ser = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            timeout=0.01,
            write_timeout=0.2,
        )
        self.ser.dtr = True
        self.ser.rts = True
        time.sleep(0.15)
        self.ser.reset_input_buffer()
        self._t0 = time.monotonic()
        self._last_ping = self._t0
        self.estop()
        time.sleep(0.1)
        self.pump(0.15, record=False)
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        if self.ser is not None and self.ser.is_open:
            try:
                self.ser.write(b"STOP\n")
                self.ser.flush()
                time.sleep(0.05)
                # Restore GUI default 20 Hz telemetry rate cleanly
                self.ser.write(build_stream(50).encode("ascii"))
                self.ser.flush()
                time.sleep(0.05)
            except Exception:
                pass
            try:
                self.ser.close()
            except Exception:
                pass

    def estop(self) -> None:
        """Immediate bare STOP\n zero-latency hardware bypass."""
        self.supervise_active = False
        if self.ser is not None and self.ser.is_open:
            self.ser.write(b"STOP\n")
            self.ser.flush()

    def clear_buffers(self) -> None:
        self.tel_rows.clear()
        self.sl_rows.clear()
        self._t0 = time.monotonic()

    def send_raw(self, frame: str) -> None:
        assert self.ser is not None
        self.ser.write(frame.encode("ascii"))
        self.ser.flush()

    def send_cmd(self, frame: str, expect_tag: Optional[str] = None, timeout_s: float = 1.0) -> tuple[bool, str, list[str]]:
        """Send CRC-protected frame and wait for matching OK/ERR response while pumping telemetry."""
        before = len(self.responses)
        self.send_raw(frame)
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self.pump(0.02, record=False)
            for idx in range(before, len(self.responses)):
                _, ok, tag, extra = self.responses[idx]
                if expect_tag is None or tag == expect_tag or not ok:
                    return ok, tag, extra
        raise TimeoutError(f"Timeout waiting for reply to {frame.strip()} (expect={expect_tag})")

    def _check_tel_safety(self, tel: TelemetryFrame) -> None:
        if not self.supervise_active:
            return
        if tel.fault_mask != 0:
            self.estop()
            raise SafetyAbort(f"MCU FAULT: {decode_faults(tel.fault_mask)} (0x{tel.fault_mask:02X})")
        if tel.v_bus_mv < 9600:
            self.estop()
            raise SafetyAbort(f"Hard V_bus sag abort: {tel.v_bus_mv} mV < 9600 mV")
        if tel.v_bus_mv > self.vmax_abort_mv:
            self.estop()
            raise SafetyAbort(f"V_bus spike abort: {tel.v_bus_mv} mV > {self.vmax_abort_mv} mV")
        if abs(tel.i_total_ma) > 16000:
            self.estop()
            raise SafetyAbort(f"Hard I_total abort: {tel.i_total_ma} mA > 16000 mA")

        if tel.v_bus_mv < self.vmin_abort_mv:
            self._vbus_lo_cnt += 1
            if self._vbus_lo_cnt >= 3:
                self.estop()
                raise SafetyAbort(f"Sustained V_bus sag: {tel.v_bus_mv} mV < {self.vmin_abort_mv} mV")
        else:
            self._vbus_lo_cnt = 0

        tot_lim = 8500 if self.in_startup_window else self.imax_total_abort_ma
        if abs(tel.i_total_ma) > tot_lim:
            self._itot_hi_cnt += 1
            self.transient_spikes += 1
            if self._itot_hi_cnt >= 3:
                self.estop()
                raise SafetyAbort(f"Sustained I_total abort: {tel.i_total_ma} mA > {tot_lim} mA ({self.phase_tag})")
        else:
            self._itot_hi_cnt = 0

        max_ph = max(abs(x) for x in tel.i_phase_ma)
        if not self.in_startup_window and max_ph > self.imax_phase_abort_ma:
            self._iph_hi_cnt += 1
            self.transient_spikes += 1
            if self._iph_hi_cnt >= 3:
                self.estop()
                raise SafetyAbort(f"Sustained I_phase abort: {max_ph} mA > {self.imax_phase_abort_ma} mA")
        else:
            self._iph_hi_cnt = 0

    def _check_sl_safety(self, sl: SensorlessFrame) -> None:
        if not self.supervise_active:
            return
        if sl.state == SL_STATE_CLOSED and sl.zcd_misses >= self.max_closed_misses:
            self.estop()
            raise SafetyAbort(f"Excessive CLOSED_LOOP ZCD misses: {sl.zcd_misses} >= {self.max_closed_misses}")

    def pump(self, duration_s: float, record: bool = True, phase_tag: Optional[str] = None) -> None:
        """Pump serial RX + 150 ms heartbeat + safety supervisor for duration_s."""
        assert self.ser is not None
        if phase_tag is not None:
            self.phase_tag = phase_tag
        end_t = time.monotonic() + duration_s
        while True:
            now = time.monotonic()
            if now - self._last_ping >= 0.15:
                self.send_raw(build_ping())
                self._last_ping = now

            chunk = self.ser.read(512)
            if chunk:
                self._rx_buf.extend(chunk)
                while b"\n" in self._rx_buf:
                    idx = self._rx_buf.index(b"\n")
                    line = bytes(self._rx_buf[: idx + 1]).decode("ascii", errors="ignore").strip()
                    del self._rx_buf[: idx + 1]
                    if not line:
                        continue
                    self._handle_line(line, record=record)

            if time.monotonic() >= end_t:
                break

    def _handle_line(self, line: str, record: bool) -> None:
        host_t = time.monotonic() - self._t0
        tel = parse_telemetry(line)
        if tel is not None:
            self.last_tel = tel
            if record:
                self.tel_rows.append(
                    {
                        "host_t_s": round(host_t, 4),
                        "mcu_t_ms": tel.t_ms,
                        "phase": self.phase_tag,
                        "mode": tel.mode,
                        "fault_hex": f"0x{tel.fault_mask:02X}",
                        "fet_hex": f"0x{tel.fet_mask:02X}",
                        "zcd_hex": f"0x{tel.zcd_mask:02X}",
                        "vdda_mv": tel.vdda_mv,
                        "raw_iu": tel.raw[0],
                        "raw_iv": tel.raw[1],
                        "raw_iw": tel.raw[2],
                        "raw_itot": tel.raw[3],
                        "raw_u12v": tel.raw[4],
                        "raw_uu": tel.raw[5],
                        "raw_uv": tel.raw[6],
                        "raw_uw": tel.raw[7],
                        "iu_ma": tel.i_phase_ma[0],
                        "iv_ma": tel.i_phase_ma[1],
                        "iw_ma": tel.i_phase_ma[2],
                        "itot_ma": tel.i_total_ma,
                        "vbus_mv": tel.v_bus_mv,
                        "vu_mv": tel.v_phase_mv[0],
                        "vv_mv": tel.v_phase_mv[1],
                        "vw_mv": tel.v_phase_mv[2],
                    }
                )
            self._check_tel_safety(tel)
            return

        sl = parse_sensorless(line)
        if sl is not None:
            self.last_sl = sl
            if record:
                self.sl_rows.append(
                    {
                        "host_t_s": round(host_t, 4),
                        "mcu_t_ms": sl.t_ms,
                        "phase": self.phase_tag,
                        "state": sl.state,
                        "step_idx": sl.step_idx,
                        "dir": sl.direction,
                        "duty_pm": sl.duty_pm,
                        "t_step_us": sl.t_step_us,
                        "erpm": sl.erpm,
                        "rpm": sl.rpm,
                        "target_rpm": sl.target_rpm,
                        "zcd_locks": sl.zcd_locks,
                        "zcd_misses": sl.zcd_misses,
                        "pi_mode": int(sl.pi_mode),
                    }
                )
            self._check_sl_safety(sl)
            return

        resp = parse_response(line)
        if resp is not None:
            ok, tag, extra = resp
            self.responses.append((host_t, ok, tag, extra))

    def save_csvs(self, out_dir: Path, prefix: str = "") -> tuple[Path, Path]:
        out_dir.mkdir(parents=True, exist_ok=True)
        p_tel = out_dir / f"{prefix}tel.csv"
        p_sl = out_dir / f"{prefix}sl.csv"
        if self.tel_rows:
            with p_tel.open("w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=list(self.tel_rows[0].keys()))
                w.writeheader()
                w.writerows(self.tel_rows)
        if self.sl_rows:
            with p_sl.open("w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=list(self.sl_rows[0].keys()))
                w.writeheader()
                w.writerows(self.sl_rows)
        return p_tel, p_sl

    def wait_closed_loop(self, timeout_s: float = 2.5, record: bool = True, phase_tag: str = "startup") -> float:
        """Wait until SL stays steadily in CLOSED_LOOP for >= 0.25 s; return startup duration."""
        t_start = time.monotonic()
        closed_since: Optional[float] = None
        self.in_startup_window = True
        self.supervise_active = True
        while time.monotonic() - t_start < timeout_s:
            self.pump(0.04, record=record, phase_tag=phase_tag)
            if self.last_sl is not None and self.last_sl.state == SL_STATE_CLOSED:
                if closed_since is None:
                    closed_since = time.monotonic()
                elif time.monotonic() - closed_since >= 0.25:
                    self.in_startup_window = False
                    return closed_since - t_start
            else:
                closed_since = None
        self.estop()
        raise SafetyAbort(f"Did not reach CLOSED_LOOP within {timeout_s}s (last_sl={self.last_sl})")

    def stop_and_coast(self, coast_s: float = 3.0, record: bool = True, phase_tag: str = "coast_down") -> None:
        self.estop()
        self.pump(coast_s, record=record, phase_tag=phase_tag)


def write_json(path: Path, data: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
