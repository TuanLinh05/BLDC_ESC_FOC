"""Reusable safe USB-CDC DAQ helper for ESC_BTL_01122026 FOC v3.2 benchmarking on COM23."""
from __future__ import annotations

import csv
import json
import os
import sys
import time
from dataclasses import dataclass
from typing import Optional

import serial

sys.path.insert(0, r"d:\HK261\DTCSUD\BTL_02\Tools\esc_debug_gui")
from esc_gui import protocol as P

DATA_ROOT = r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-07_FOC_v3.2_Benchmark_vs_6Step"
PORT = "COM23"


@dataclass
class SafetyLimits:
    vbus_min_mv: int = 10200
    vbus_max_mv: int = 14200   # Guard against regenerative bus-pumping on unregulated 12V adapter!
    itot_max_ma: int = 6500
    iph_max_ma: int = 9500
    rpm_max_abs: int = 9500
    abort_on_fault: bool = True


class FocDaq:
    def __init__(self, port: str = PORT):
        self.port = port
        self.ser: Optional[serial.Serial] = None

    def __enter__(self) -> "FocDaq":
        self.ser = serial.Serial(self.port, 115200, timeout=0.03)
        self.stop_and_clear()
        return self

    def __exit__(self, exc_type, exc, tb):
        if self.ser is not None:
            try:
                self.send(P.build_stop())
                self.send(P.build_stream(50))
                time.sleep(0.1)
            except Exception:
                pass
            self.ser.close()
            self.ser = None

    def send(self, frame: str) -> None:
        assert self.ser is not None
        self.ser.write(frame.encode("ascii"))
        self.ser.flush()

    def stop_and_clear(self) -> None:
        self.send(P.build_stop())
        time.sleep(0.18)
        self.send(P.build_clear())
        time.sleep(0.12)
        assert self.ser is not None
        self.ser.reset_input_buffer()

    def cmd_wait_reply(self, frame: str, wait_s: float = 0.30) -> list[str]:
        assert self.ser is not None
        self.send(frame)
        t0 = time.monotonic()
        replies = []
        while time.monotonic() - t0 < wait_s:
            raw = self.ser.readline()
            if not raw:
                continue
            line = raw.decode("ascii", errors="ignore").strip()
            payload = P.verify_frame(line)
            if payload and not payload.startswith(("TEL,", "FOC,", "SL,")) and payload not in ("PONG", "OK,PING"):
                replies.append(payload)
        return replies

    def record_segment(
        self,
        duration_s: float,
        phase_tag: str,
        t_origin: float,
        tel_rows: list[dict],
        foc_rows: list[dict],
        msgs: list[tuple[float, str]],
        limits: Optional[SafetyLimits] = None,
        keep_alive: bool = True,
    ) -> Optional[str]:
        assert self.ser is not None
        t_end = time.monotonic() + duration_s
        last_ping = time.monotonic()
        aborted = None
        while time.monotonic() < t_end:
            now = time.monotonic()
            if keep_alive and (now - last_ping) >= 0.18:
                self.send(P.build_ping())
                last_ping = now
            raw = self.ser.readline()
            if not raw:
                continue
            line = raw.decode("ascii", errors="ignore").strip()
            if not line:
                continue
            ts = time.monotonic() - t_origin
            tf = P.parse_telemetry(line)
            if tf is not None:
                tel_rows.append({
                    "host_t_s": round(ts, 4),
                    "mcu_t_ms": tf.t_ms,
                    "phase": phase_tag,
                    "mode": tf.mode,
                    "fault_hex": f"0x{tf.fault_mask:02X}",
                    "fet_hex": f"0x{tf.fet_mask:02X}",
                    "zcd_hex": f"0x{tf.zcd_mask:02X}",
                    "vdda_mv": tf.vdda_mv,
                    "iu_ma": tf.i_phase_ma[0],
                    "iv_ma": tf.i_phase_ma[1],
                    "iw_ma": tf.i_phase_ma[2],
                    "itot_ma": tf.i_total_ma,
                    "vbus_mv": tf.v_bus_mv,
                    "vu_mv": tf.v_phase_mv[0],
                    "vv_mv": tf.v_phase_mv[1],
                    "vw_mv": tf.v_phase_mv[2],
                })
                if limits is not None:
                    if limits.abort_on_fault and tf.fault_mask != 0:
                        aborted = f"HW_FAULT:{P.decode_faults(tf.fault_mask)}"
                        break
                    if tf.v_bus_mv < limits.vbus_min_mv:
                        aborted = f"VBUS_LOW:{tf.v_bus_mv}mV"
                        break
                    if tf.v_bus_mv > limits.vbus_max_mv:
                        aborted = f"VBUS_HIGH:{tf.v_bus_mv}mV"
                        break
                    if tf.i_total_ma > limits.itot_max_ma:
                        aborted = f"ITOT_HIGH:{tf.i_total_ma}mA"
                        break
                    if max(abs(x) for x in tf.i_phase_ma) > limits.iph_max_ma:
                        aborted = f"IPH_HIGH:{tf.i_phase_ma}"
                        break
                continue

            ff = P.parse_foc(line)
            if ff is not None:
                foc_rows.append({
                    "host_t_s": round(ts, 4),
                    "mcu_t_ms": ff.t_ms,
                    "phase": phase_tag,
                    "state": ff.state,
                    "sensor_mode": ff.sensor_mode,
                    "obs_locked": int(ff.obs_locked),
                    "theta_deg": round(ff.theta_deg, 2),
                    "rpm": ff.rpm,
                    "id_ma": ff.id_ma,
                    "iq_ma": ff.iq_ma,
                    "iq_ref_ma": ff.iq_ref_ma,
                    "vd_mv": ff.vd_mv,
                    "vq_mv": ff.vq_mv,
                })
                if limits is not None and abs(ff.rpm) > limits.rpm_max_abs:
                    aborted = f"RPM_CAP:{ff.rpm}"
                    break
                continue

            payload = P.verify_frame(line)
            if payload is not None and payload not in ("PONG", "OK,PING"):
                msgs.append((round(ts, 4), payload))
        return aborted


def save_experiment(subdir: str, tel_rows: list[dict], foc_rows: list[dict], summary: dict) -> str:
    out_dir = os.path.join(DATA_ROOT, subdir)
    os.makedirs(out_dir, exist_ok=True)
    if tel_rows:
        with open(os.path.join(out_dir, "tel.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(tel_rows[0].keys()))
            w.writeheader()
            w.writerows(tel_rows)
    if foc_rows:
        with open(os.path.join(out_dir, "foc.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(foc_rows[0].keys()))
            w.writeheader()
            w.writerows(foc_rows)
    with open(os.path.join(out_dir, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)
    return out_dir
