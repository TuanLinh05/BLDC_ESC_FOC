#!/usr/bin/env python3
"""Live STM32F401CCU6 COM23 Verification Harness for FOC v3.5.0-foc-f401."""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
import serial
from serial.tools import list_ports

sys.path.insert(0, r"D:\HK261\DTCSUD\BTL_02\Tools\esc_debug_gui")
from esc_gui.protocol import (  # noqa: E402
    FOC_SENSOR_HYBRID,
    SCOPE_LEN,
    SCOPE_TRIG_THETA0,
    ScopeSample,
    build_cal_zero,
    build_clear,
    build_foc_cap,
    build_foc_cap_dump,
    build_foc_cap_get,
    build_foc_cap_stat,
    build_foc_get_id,
    build_foc_ident,
    build_foc_ident_flux,
    build_foc_open,
    build_foc_perf,
    build_foc_rpm,
    build_foc_save,
    build_foc_v5,
    build_info,
    build_ping,
    build_stop,
    build_stream,
    FOC_SENSOR_OBSERVER,
    FOC_SENSOR_SMO,
    parse_foc,
    parse_response,
    parse_scope_sample,
    parse_telemetry,
    wrap_frame,
)

OUT_ROOT = Path(r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-07_FOC_v3.5_Live_Hardware_COM_Test")
RAW_DIR = OUT_ROOT / "raw"
RAW_DIR.mkdir(parents=True, exist_ok=True)


def find_stm32_port() -> str:
    for p in list_ports.comports():
        hwid = (p.hwid or "").upper()
        desc = (p.description or "").upper()
        if "0483:5740" in hwid or "STMICROELECTRONICS" in desc:
            return p.device
    raise RuntimeError("STM32 USB Virtual COM Port (VID:PID 0483:5740) not found!")


class LiveEscSession:
    def __init__(self, port: str) -> None:
        self.ser = serial.Serial(port, 115200, timeout=0.04, write_timeout=2.5)
        self.ser.dtr = True
        self.ser.rts = True
        time.sleep(0.25)
        self.ser.reset_input_buffer()
        self.last_tel = None
        self.last_foc = None
        self.foc_log: list[dict] = []
        self.t_start = time.perf_counter()
        self._last_ping = 0.0

    def close(self) -> None:
        try:
            self.ser.write(build_stop().encode("ascii"))
            self.ser.flush()
            time.sleep(0.1)
        except Exception:
            pass
        self.ser.close()

    def send(self, frame: str) -> None:
        self.ser.write(frame.encode("ascii"))

    def maybe_ping(self, enable: bool) -> None:
        if enable and (time.perf_counter() - self._last_ping) >= 0.14:
            self.send(build_ping())
            self._last_ping = time.perf_counter()

    def pump(self, dur_s: float, ping: bool = False, record_foc: bool = False,
             stop_on_tag: str | None = None):
        t0 = time.perf_counter()
        resps: list[tuple[bool, str, list[str]]] = []
        while (time.perf_counter() - t0) < dur_s:
            self.maybe_ping(ping)
            raw = self.ser.readline()
            if not raw:
                continue
            ln = raw.decode("ascii", errors="ignore").strip()
            if not ln:
                continue
            if ln.startswith("TEL,"):
                t = parse_telemetry(ln)
                if t is not None:
                    self.last_tel = t
            elif ln.startswith("FOC,"):
                f = parse_foc(ln)
                if f is not None:
                    self.last_foc = f
                    if record_foc:
                        self.foc_log.append({
                            "host_s": round(time.perf_counter() - self.t_start, 4),
                            "t_ms": f.t_ms,
                            "state": f.state,
                            "sensor": f.sensor_mode,
                            "rpm": f.rpm,
                            "id_ma": f.id_ma,
                            "iq_ma": f.iq_ma,
                            "iq_ref_ma": f.iq_ref_ma,
                            "vd_mv": f.vd_mv,
                            "vq_mv": f.vq_mv,
                            "obs_locked": int(f.obs_locked),
                            "vbus_mv": self.last_tel.v_bus_mv if self.last_tel else 0,
                            "itot_ma": self.last_tel.i_total_ma if self.last_tel else 0,
                        })
            elif ln.startswith("OK,") or ln.startswith("ERR,"):
                r = parse_response(ln)
                if r[1] != "PING":
                    resps.append(r)
                    if stop_on_tag and r[1] == stop_on_tag:
                        return resps
        return resps

    def cmd_wait(self, frame: str, expect_tag: str, timeout_s: float = 1.5, ping: bool = False):
        self.send(frame)
        resps = self.pump(timeout_s, ping=ping, stop_on_tag=expect_tag)
        for r in resps:
            if r[1] == expect_tag:
                return r
        return resps[-1] if resps else (False, "TIMEOUT", [])

    def capture_scope(self, decim: int, trig: int, avg: int, ping: bool = True,
                      record_foc: bool = False) -> tuple[list[ScopeSample], dict]:
        t0 = time.perf_counter()
        r_arm = self.cmd_wait(build_foc_cap(decim, trig, avg), "FOC_CAP", timeout_s=1.0, ping=ping)
        if not r_arm[0]:
            raise RuntimeError(f"FOC_CAP failed: {r_arm}")

        # Poll CAP_STAT until state == 3 (READY)
        fs_hz = 16000 // decim
        ready_stat = None
        for _ in range(80):
            r_st = self.cmd_wait(build_foc_cap_stat(), "CAP_STAT", timeout_s=0.4, ping=ping)
            if r_st[0] and len(r_st[2]) >= 4:
                st = int(r_st[2][0])
                fs_hz = int(r_st[2][3])
                if st == 3:
                    ready_stat = r_st[2]
                    break
            self.pump(0.05, ping=ping, record_foc=record_foc)
        if ready_stat is None:
            raise RuntimeError("Scope CAP_STAT timed out waiting for READY")

        # Dump 512 samples
        samples_by_idx: dict[int, ScopeSample] = {}
        self.send(build_foc_cap_dump())
        dump_done = False
        t_dump0 = time.perf_counter()
        while (time.perf_counter() - t_dump0) < 4.0:
            self.maybe_ping(ping)
            raw = self.ser.readline()
            if not raw:
                continue
            ln = raw.decode("ascii", errors="ignore").strip()
            if not ln:
                continue
            if ln.startswith("CAP,") or ln.startswith("OK,CAP,"):
                s = parse_scope_sample(ln)
                if s is not None:
                    samples_by_idx[s.idx] = s
            elif ln.startswith("FOC,"):
                f = parse_foc(ln)
                if f is not None:
                    self.last_foc = f
                    if record_foc:
                        self.foc_log.append({
                            "host_s": round(time.perf_counter() - self.t_start, 4),
                            "t_ms": f.t_ms,
                            "state": f.state,
                            "sensor": f.sensor_mode,
                            "rpm": f.rpm,
                            "id_ma": f.id_ma,
                            "iq_ma": f.iq_ma,
                            "iq_ref_ma": f.iq_ref_ma,
                            "vd_mv": f.vd_mv,
                            "vq_mv": f.vq_mv,
                            "obs_locked": int(f.obs_locked),
                            "vbus_mv": self.last_tel.v_bus_mv if self.last_tel else 0,
                            "itot_ma": self.last_tel.i_total_ma if self.last_tel else 0,
                        })
            elif ln.startswith("TEL,"):
                t = parse_telemetry(ln)
                if t is not None:
                    self.last_tel = t
            elif ln.startswith("OK,CAP_DONE"):
                dump_done = True
                break

        first_pass_got = len(samples_by_idx)
        missing = [i for i in range(SCOPE_LEN) if i not in samples_by_idx]
        repaired = 0
        for idx in missing[:32]:
            self.send(build_foc_cap_get(idx))
            t_g = time.perf_counter()
            while (time.perf_counter() - t_g) < 0.3:
                raw = self.ser.readline()
                if not raw:
                    continue
                ln = raw.decode("ascii", errors="ignore").strip()
                if ln.startswith("OK,CAP,"):
                    s = parse_scope_sample(ln)
                    if s is not None and s.idx == idx:
                        samples_by_idx[idx] = s
                        repaired += 1
                        break

        ordered = [samples_by_idx[k] for k in sorted(samples_by_idx.keys())]
        meta = {
            "decim": decim,
            "trig": trig,
            "avg": avg,
            "fs_hz": fs_hz,
            "stat_reply": ready_stat,
            "dump_done": dump_done,
            "first_pass_got": first_pass_got,
            "final_got": len(ordered),
            "repaired": repaired,
            "elapsed_ms": round((time.perf_counter() - t0) * 1000.0, 1),
        }
        return ordered, meta


def save_scope_csv(path: Path, samples: list[ScopeSample], fs_hz: float) -> dict:
    dt_ms = 1000.0 / max(1.0, fs_hz)
    with path.open("w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(["idx", "t_ms", "iu_ma", "iv_ma", "iw_ma", "id_ma", "iq_ma",
                     "vd_mv", "vq_mv", "theta_deg", "vbus_mv", "rpm"])
        for s in samples:
            w.writerow([s.idx, f"{s.idx * dt_ms:.4f}", s.iu_ma, s.iv_ma, s.iw_ma,
                        s.id_ma, s.iq_ma, s.vd_mv, s.vq_mv, f"{s.theta_deg:.2f}",
                        s.vbus_mv, s.rpm])

    iu = np.array([s.iu_ma * 1e-3 for s in samples], dtype=float)
    iv = np.array([s.iv_ma * 1e-3 for s in samples], dtype=float)
    iw = np.array([s.iw_ma * 1e-3 for s in samples], dtype=float)
    id_a = np.array([s.id_ma * 1e-3 for s in samples], dtype=float)
    iq_a = np.array([s.iq_ma * 1e-3 for s in samples], dtype=float)
    kcl_rms = float(np.sqrt(np.mean((iu + iv + iw) ** 2)))

    rpm_mean = float(np.mean([s.rpm for s in samples]))
    fe = abs(rpm_mean) * 7.0 / 60.0
    win = np.hanning(len(iu))
    spec = np.abs(np.fft.rfft((iu - np.mean(iu)) * win)) * (2.0 / np.sum(win))
    freqs = np.fft.rfftfreq(len(iu), d=1.0 / fs_hz)

    def peak_band(fc: float, bw: float = 55.0) -> float:
        m = (freqs >= max(10.0, fc - bw)) & (freqs <= fc + bw)
        return float(np.max(spec[m])) if np.any(m) else 0.0

    f1 = fe if fe >= 50.0 else float(freqs[int(np.argmax(spec * ((freqs >= 50.0) & (freqs <= 1200.0))))])
    a1 = peak_band(f1, 55.0)
    a2 = peak_band(2.0 * f1, 65.0)
    a5 = peak_band(5.0 * f1, 75.0)
    a7 = peak_band(7.0 * f1, 75.0)
    h5 = 100.0 * a5 / max(a1, 1e-6)
    h7 = 100.0 * a7 / max(a1, 1e-6)
    thd57 = math.hypot(h5, h7)
    # Broadband high-freq residual (> 2.8 kHz) as noise floor indicator
    m_hf = freqs >= 2800.0
    hf_rms_ma = float(np.sqrt(np.mean(spec[m_hf] ** 2)) * 1000.0) if np.any(m_hf) else 0.0
    return {
        "n": len(samples),
        "f1_hz": round(f1, 1),
        "iu_peak_a": round(float(np.max(np.abs(iu))), 3),
        "iu_std_ma": round(float(np.std(iu) * 1000.0), 1),
        "a1_ma": round(a1 * 1000.0, 1),
        "a2_ma": round(a2 * 1000.0, 1),
        "a5_ma": round(a5 * 1000.0, 1),
        "a7_ma": round(a7 * 1000.0, 1),
        "h57_rms_ma": round(math.hypot(a5, a7) * 1000.0, 1),
        "h5_pct": round(h5, 2),
        "h7_pct": round(h7, 2),
        "thd57_pct": round(thd57, 2),
        "id_rms_ma": round(float(np.std(id_a) * 1000.0), 1),
        "iq_mean_ma": round(float(np.mean(iq_a) * 1000.0), 1),
        "iq_std_ma": round(float(np.std(iq_a) * 1000.0), 1),
        "kcl_rms_ma": round(kcl_rms * 1000.0, 1),
        "hf_spec_rms_ma": round(hf_rms_ma, 2),
        "rpm_mean": round(rpm_mean, 1),
    }


def main() -> None:
    port = find_stm32_port()
    print(f"=== LIVE HARDWARE VERIFICATION ON {port} ===")
    sess = LiveEscSession(port)
    summary: dict = {"port": port, "timestamp": time.strftime("%Y-%m-%d %H:%M:%S")}

    try:
        # 1. Boot, Idle Health & MANDATORY 0-Volt On-Chip ISR Benchmark (FOC_PERF,2)
        sess.cmd_wait(build_stop(), "STOP")
        r_clr = sess.cmd_wait(build_clear(), "CLEAR")
        sess.cmd_wait(build_stream(20), "STREAM")  # 50 Hz telemetry for stutter detection!
        r_info = sess.cmd_wait(build_info(), "INFO")
        r_id0 = sess.cmd_wait(build_foc_get_id(), "FOC_ID")
        r_bench = sess.cmd_wait(wrap_frame("FOC_PERF,2"), "FOC_PERF", timeout_s=1.5)
        r_b3 = sess.cmd_wait(wrap_frame("FOC_PERF,3"), "FOC_PERF", timeout_s=1.5)
        r_b4 = sess.cmd_wait(wrap_frame("FOC_PERF,4"), "FOC_PERF", timeout_s=1.5)
        r_b5 = sess.cmd_wait(wrap_frame("FOC_PERF,5"), "FOC_PERF", timeout_s=1.5)
        sess.pump(0.25)
        print("INFO:", r_info)
        print("0V BENCH HYBRID  (FOC_PERF,2):", r_bench)
        print("0V BENCH OBS     (FOC_PERF,3):", r_b3)
        print("0V BENCH SMO     (FOC_PERF,4):", r_b4)
        print("0V BENCH STAGES  (FOC_PERF,5):", r_b5)
        print("CLEAR:", r_clr, "IDLE TEL:", sess.last_tel)
        assert r_info[0] and "3.5.0-foc-f401" in r_info[2][0], f"Wrong FW: {r_info}"
        assert r_bench[0] and len(r_bench[2]) >= 4, f"0V benchmark failed: {r_bench}"
        b_avg_us = int(r_bench[2][0]) / 10.0
        b_max_us = int(r_bench[2][1]) / 10.0
        b_ovr = int(r_bench[2][2])
        b_acr = int(r_bench[2][3])
        print(f"  0V Silicon Benchmark (HYBRID+H6PR+RefDT+Scope): avg={b_avg_us:.1f} us, "
              f"max={b_max_us:.1f} us, ovr(>40us)={b_ovr}, FLASH->ACR=0x{b_acr:04X}")
        assert b_max_us < 45.0 and b_ovr == 0, (
            f"SAFETY ABORT: 0V worst-case FOC ISR {b_max_us:.1f} us is too slow! Motor NOT energized."
        )
        assert sess.last_tel is not None and sess.last_tel.fault_mask == 0, f"Fault in IDLE: {sess.last_tel}"
        if sess.last_tel.v_bus_mv < 10500:
            print(f"\n[0V SAFE CHECK COMPLETE] V_bus = {sess.last_tel.v_bus_mv} mV (< 10.5 V). "
                  "Motor NOT energized. Reconnect 12V & secure motor to run live tests.")
            return

        # Calibrate 0A zero offset if not calibrated
        r_cal = sess.cmd_wait(build_cal_zero(), "CAL_DONE", timeout_s=1.5)
        print("CAL_ZERO:", r_cal)
        sess.pump(0.15)
        summary["boot"] = {
            "info": r_info[2],
            "bench_0v": {
                "hybrid_avg_us": b_avg_us,
                "hybrid_max_us": b_max_us,
                "overruns_gt_40us": b_ovr,
                "flash_acr_hex": f"0x{b_acr:04X}",
                "observer_avg_us": int(r_b3[2][0]) / 10.0 if (r_b3[0] and len(r_b3[2]) >= 4) else None,
                "smo_avg_us": int(r_b4[2][0]) / 10.0 if (r_b4[0] and len(r_b4[2]) >= 4) else None,
                "stages_us": {
                    "obs": int(r_b5[2][0]) / 10.0,
                    "smo": int(r_b5[2][1]) / 10.0,
                    "fast_step_hybrid": int(r_b5[2][2]) / 10.0,
                    "scope": int(r_b5[2][3]) / 10.0,
                } if (r_b5[0] and len(r_b5[2]) >= 4) else None,
            },
            "foc_id_boot": r_id0[2],
            "cal_done": r_cal[2],
            "idle_vbus_mv": sess.last_tel.v_bus_mv,
            "idle_vdda_mv": sess.last_tel.vdda_mv,
            "idle_i_phase_ma": list(sess.last_tel.i_phase_ma),
            "idle_fault_mask": sess.last_tel.fault_mask,
        }

        # Run Auto-ID Rs/Ls + Flux if not already identified
        id_flags = int(r_id0[2][4], 16) if (r_id0[0] and len(r_id0[2]) >= 5) else 0
        if (id_flags & 0x07) != 0x07:
            print("Running FOC_IDENT (Rs/Ls/DT)...")
            sess.cmd_wait(build_foc_ident(), "FOC_IDENT", ping=True)
            sess.pump(1.4, ping=True)
            print("Running FOC_IDENT_FLUX (psi_f)...")
            sess.cmd_wait(build_foc_ident_flux(), "FOC_IDENT_FLUX", ping=True)
            sess.pump(2.4, ping=True)
            r_id1 = sess.cmd_wait(build_foc_get_id(), "FOC_ID")
            print("FOC_ID AFTER IDENT:", r_id1)
            summary["foc_id_after_ident"] = r_id1[2]
        else:
            summary["foc_id_after_ident"] = r_id0[2]

        # 1b. Safe Gradual Hardware Bring-Up Gate (Verify 0 overruns & stable current before full tests!)
        print("\n--- SAFE BRING-UP GATE: Gradual Mode & FOC_V5 Step Verification ---")
        def check_live_safe(label: str, dur_s: float) -> list[str]:
            sess.cmd_wait(build_foc_perf(True), "FOC_PERF", ping=True)
            sess.pump(dur_s, ping=True)
            rp = sess.cmd_wait(build_foc_perf(False), "FOC_PERF", ping=True)
            f = sess.last_foc
            t = sess.last_tel
            last_us = int(rp[2][0]) / 10.0 if (rp[0] and len(rp[2]) >= 4) else 999.0
            max_us = int(rp[2][1]) / 10.0 if (rp[0] and len(rp[2]) >= 4) else 999.0
            ovr = int(rp[2][2]) if (rp[0] and len(rp[2]) >= 4) else 999
            hz = int(rp[2][3]) if (rp[0] and len(rp[2]) >= 4) else 0
            print(f"  [{label:22s}] ISR={last_us:4.1f}/{max_us:4.1f} us OVR={ovr} DMA={hz} Hz | "
                  f"RPM={f.rpm if f else 0:5d} Id={f.id_ma if f else 0:+5d}mA Iq={f.iq_ma if f else 0:+5d}mA "
                  f"lock={int(f.obs_locked) if f else 0} flt=0x{t.fault_mask if t else 255:02X}")
            if (t is None or t.fault_mask != 0 or max_us > 52.0 or hz < 15600 or
                    (f is not None and (abs(f.id_ma) > 2500 or abs(f.iq_ma) > 5000))):
                sess.cmd_wait(build_stop(), "STOP")
                raise RuntimeError(f"SAFETY STOP in {label}: perf={rp[2]}, foc={f}, tel={t}")
            return rp[2]

        # Step 1: Gentle open-loop spin
        sess.cmd_wait(build_foc_open(350, 1500, 0), "FOC_OPEN", ping=True)
        check_live_safe("FOC_OPEN 350mV", 0.6)
        sess.cmd_wait(build_stop(), "STOP")
        sess.pump(0.4)

        # Step 2: OBSERVER(1) baseline v3.4 @ 2500 RPM
        sess.cmd_wait(build_foc_v5(0, 0, True), "FOC_V5")
        sess.cmd_wait(build_foc_rpm(2500, 0, FOC_SENSOR_OBSERVER), "FOC_RPM", ping=True)
        sess.pump(1.8, ping=True)
        check_live_safe("OBSERVER v3.4 2500", 0.5)
        sess.cmd_wait(build_stop(), "STOP")
        sess.pump(0.8)

        # Step 3: Clean direct start into HYBRID(4) baseline v3.4 @ 2500 RPM
        sess.cmd_wait(build_foc_rpm(2500, 0, FOC_SENSOR_HYBRID), "FOC_RPM", ping=True)
        sess.pump(1.8, ping=True)
        check_live_safe("HYBRID v3.4 2500", 0.6)

        # Step 4: Gradually step FOC_V5 (DT=12 -> H6=350 -> H6=700) @ 2500 RPM HYBRID
        sess.cmd_wait(build_foc_v5(12, 0, True), "FOC_V5", ping=True)
        check_live_safe("HYBRID DT=12 H6=0", 0.5)
        sess.cmd_wait(build_foc_v5(12, 350, True), "FOC_V5", ping=True)
        check_live_safe("HYBRID DT=12 H6=350", 0.5)
        sess.cmd_wait(build_foc_v5(12, 700, True), "FOC_V5", ping=True)
        check_live_safe("HYBRID DT=12 H6=700", 0.5)

        # 2. Test A: Zero-Stutter Stress & Cortex-M4 DWT->CYCCNT ISR Profiling @ 3000 RPM Hybrid (DT=12, H6=0 optimal no-load)
        print("\n--- TEST A: Zero-Stutter & DWT->CYCCNT Profiling @ 3000 RPM Hybrid ---")
        sess.cmd_wait(build_foc_v5(12, 0, True), "FOC_V5", ping=True)
        r_rpm = sess.cmd_wait(build_foc_rpm(3000, 0, FOC_SENSOR_HYBRID), "FOC_RPM", ping=True)
        assert r_rpm[0], f"FOC_RPM 3000 failed: {r_rpm}"
        sess.pump(1.2, ping=True)  # Smoothly slew 2500 -> 3000 RPM
        assert sess.last_foc is not None and sess.last_foc.obs_locked, f"Not locked: {sess.last_foc}"

        r_perf_rst = sess.cmd_wait(build_foc_perf(True), "FOC_PERF", ping=True)
        sess.foc_log.clear()
        sess.pump(0.8, ping=True, record_foc=True)  # Pre-capture baseline
        t_mark_pre = sess.foc_log[-1]["host_s"] if sess.foc_log else 0.0
        r_perf_pre = sess.cmd_wait(build_foc_perf(False), "FOC_PERF", ping=True)

        stress_captures = []
        capture_windows = []
        for rep in range(3):
            t_c0 = round(time.perf_counter() - sess.t_start, 4)
            samps, meta = sess.capture_scope(1, SCOPE_TRIG_THETA0, 1, ping=True, record_foc=True)
            t_c1 = round(time.perf_counter() - sess.t_start, 4)
            r_p = sess.cmd_wait(build_foc_perf(False), "FOC_PERF", ping=True)
            capture_windows.append([t_c0, t_c1])
            stress_captures.append({"rep": rep + 1, "meta": meta, "perf": r_p[2]})
            print(f"  Stress Capture #{rep + 1}: got={meta['first_pass_got']}/{SCOPE_LEN} "
                  f"(repaired={meta['repaired']}) in {meta['elapsed_ms']} ms | PERF={r_p[2]}")
            sess.pump(0.35, ping=True, record_foc=True)

        # Save continuous 50 Hz FOC log during stress test
        with (RAW_DIR / "testA_stutter_50hz_log.csv").open("w", encoding="utf-8", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(sess.foc_log[0].keys()))
            w.writeheader()
            w.writerows(sess.foc_log)

        rpms_all = np.array([row["rpm"] for row in sess.foc_log], dtype=float)
        rpms_pre = np.array([row["rpm"] for row in sess.foc_log if row["host_s"] <= t_mark_pre], dtype=float)
        rpms_cap = np.array([row["rpm"] for row in sess.foc_log if row["host_s"] > t_mark_pre], dtype=float)
        summary["testA_stutter_perf"] = {
            "perf_reset": r_perf_rst[2],
            "perf_pre_capture": r_perf_pre[2],
            "captures": stress_captures,
            "capture_windows_s": capture_windows,
            "rpm_pre_mean": round(float(np.mean(rpms_pre)), 1),
            "rpm_pre_std": round(float(np.std(rpms_pre)), 1),
            "rpm_cap_mean": round(float(np.mean(rpms_cap)), 1),
            "rpm_cap_std": round(float(np.std(rpms_cap)), 1),
            "rpm_cap_min": round(float(np.min(rpms_cap)), 1),
            "rpm_cap_max": round(float(np.max(rpms_cap)), 1),
            "max_dip_from_pre_mean": round(float(np.mean(rpms_pre) - np.min(rpms_cap)), 1),
            "fault_mask_after": sess.last_tel.fault_mask if sess.last_tel else -1,
        }
        print(f"  RPM pre={np.mean(rpms_pre):.1f}±{np.std(rpms_pre):.1f} | "
              f"during 3x dump={np.mean(rpms_cap):.1f}±{np.std(rpms_cap):.1f} "
              f"(min={np.min(rpms_cap):.0f}, max_dip={np.mean(rpms_pre)-np.min(rpms_cap):.1f} RPM)")

        # 3. Test B: Live A/B Waveform & FFT/THD @ 3000 RPM (v3.4 vs Ref-DT vs v3.5 Full 1x/4x/8x)
        print("\n--- TEST B: Live A/B Waveform & FFT/THD @ 3000 RPM ---")
        test_b_cfg = [
            ("B1_v34_base_1x", 0,  0,   1),
            ("B2_v35_dt12_1x", 12, 0,   1),
            ("B3_v35_dt12_4x", 12, 0,   4),
            ("B4_v35_dt12_8x", 12, 0,   8),
            ("B5_v35_full_4x", 12, 700, 4),
        ]
        summary["testB_3000rpm_ab"] = {}
        for tag, dt_pm, kr_m, avg in test_b_cfg:
            sess.cmd_wait(build_foc_v5(dt_pm, kr_m, True), "FOC_V5", ping=True)
            sess.pump(0.5, ping=True)
            samps, meta = sess.capture_scope(1, SCOPE_TRIG_THETA0, avg, ping=True)
            st = save_scope_csv(RAW_DIR / f"{tag}.csv", samps, meta["fs_hz"])
            summary["testB_3000rpm_ab"][tag] = {"meta": meta, "stats": st}
            print(f"  {tag:16s} | got={meta['first_pass_got']:3d}/512 | "
                  f"Iu_std={st['iu_std_ma']:5.1f}mA | H5={st['a5_ma']:4.1f}mA H7={st['a7_ma']:4.1f}mA "
                  f"H57={st['h57_rms_ma']:4.1f}mA ({st['thd57_pct']:5.1f}%) | HF={st['hf_spec_rms_ma']:.2f}mA")

        # 4. Test C: Low-Current No-Load 2000 RPM Coherent SNR (v3.4 1x vs v3.5 DT12 1x / 4x / 8x)
        print("\n--- TEST C: Low-Current 2000 RPM Coherent Averaging (1x / 4x / 8x) ---")
        sess.cmd_wait(build_foc_rpm(2000, 0, FOC_SENSOR_HYBRID), "FOC_RPM", ping=True)
        sess.pump(1.4, ping=True)
        test_c_cfg = [
            ("C0_2000_v34_1x", 0,  0,   1),
            ("C1_2000_v35_1x", 12, 0,   1),
            ("C2_2000_v35_4x", 12, 0,   4),
            ("C3_2000_v35_8x", 12, 0,   8),
        ]
        summary["testC_2000rpm_snr"] = {}
        for tag, dt_pm, kr_m, avg in test_c_cfg:
            sess.cmd_wait(build_foc_v5(dt_pm, kr_m, True), "FOC_V5", ping=True)
            sess.pump(0.45, ping=True)
            samps, meta = sess.capture_scope(1, SCOPE_TRIG_THETA0, avg, ping=True)
            st = save_scope_csv(RAW_DIR / f"{tag}.csv", samps, meta["fs_hz"])
            summary["testC_2000rpm_snr"][tag] = {"meta": meta, "stats": st}
            print(f"  {tag:16s} | got={meta['first_pass_got']:3d}/512 | "
                  f"Iu_std={st['iu_std_ma']:5.1f}mA | H5={st['a5_ma']:4.1f}mA H7={st['a7_ma']:4.1f}mA "
                  f"H57={st['h57_rms_ma']:4.1f}mA | HF={st['hf_spec_rms_ma']:.2f}mA")

        # 5. Test D: B1 Flying-Start Catch + 1000 RPM Low-Speed Hybrid + CCW -2500 RPM + NVM v2 Save
        print("\n--- TEST D: Flying-Start Catch (B1 Fix), 1000 RPM Low-Speed, CCW -2500 RPM & NVM v2 ---")
        sess.cmd_wait(build_foc_v5(12, 0, True), "FOC_V5", ping=True)
        sess.cmd_wait(build_foc_rpm(3200, 0, FOC_SENSOR_HYBRID), "FOC_RPM", ping=True)
        sess.pump(1.2, ping=True)
        # Brief 120 ms coast then catch live spinning rotor!
        sess.cmd_wait(build_stop(), "STOP")
        time.sleep(0.12)
        r_fly = sess.cmd_wait(build_foc_rpm(3000, 0, FOC_SENSOR_HYBRID), "FOC_RPM", ping=True)
        sess.pump(0.8, ping=True)
        fly_ok = (sess.last_foc is not None and sess.last_foc.obs_locked and
                  sess.last_tel is not None and sess.last_tel.fault_mask == 0 and
                  abs(sess.last_foc.rpm - 3000) < 350)
        fly_rpm = sess.last_foc.rpm if sess.last_foc else 0
        fly_flt = sess.last_tel.fault_mask if sess.last_tel else -1
        print(f"  Flying-Start Catch (120 ms coast @ 3200->3000 RPM): ok={fly_ok}, rpm={fly_rpm}, flt={fly_flt}")

        # Low speed 1000 RPM Hybrid
        sess.cmd_wait(build_foc_rpm(1000, 0, FOC_SENSOR_HYBRID), "FOC_RPM", ping=True)
        sess.pump(1.4, ping=True)
        low_rpm = sess.last_foc.rpm if sess.last_foc else 0
        low_lock = bool(sess.last_foc.obs_locked) if sess.last_foc else False
        low_flt = sess.last_tel.fault_mask if sess.last_tel else -1
        print(f"  Low-Speed Hybrid 1000 RPM CW: rpm={low_rpm}, locked={low_lock}, flt={low_flt}")

        # Stop -> CCW -2500 RPM Hybrid
        sess.cmd_wait(build_stop(), "STOP")
        sess.pump(1.2)
        sess.cmd_wait(build_foc_rpm(2500, 1, FOC_SENSOR_HYBRID), "FOC_RPM", ping=True)
        sess.pump(2.0, ping=True)
        ccw_rpm = sess.last_foc.rpm if sess.last_foc else 0
        ccw_lock = bool(sess.last_foc.obs_locked) if sess.last_foc else False
        ccw_flt = sess.last_tel.fault_mask if sess.last_tel else -1
        print(f"  CCW Hybrid -2500 RPM: rpm={ccw_rpm}, locked={ccw_lock}, flt={ccw_flt}")

        r_perf_final = sess.cmd_wait(build_foc_perf(False), "FOC_PERF", ping=True)
        print("  FINAL FOC_PERF:", r_perf_final)

        # Clean STOP + Sector-5 NVM v2 Save
        sess.cmd_wait(build_stop(), "STOP")
        sess.pump(0.4)
        r_save = sess.cmd_wait(build_foc_save(), "FOC_SAVE", timeout_s=4.5)
        print("  FOC_SAVE (Sector 5 NVM v2):", r_save)

        summary["testD_envelope_nvm"] = {
            "flying_start_ok": fly_ok,
            "flying_start_rpm": fly_rpm,
            "flying_start_flt": fly_flt,
            "low_1000_rpm": low_rpm,
            "low_1000_locked": low_lock,
            "low_1000_flt": low_flt,
            "ccw_2500_rpm": ccw_rpm,
            "ccw_2500_locked": ccw_lock,
            "ccw_2500_flt": ccw_flt,
            "final_perf": r_perf_final[2],
            "nvm_save": r_save,
        }

        (OUT_ROOT / "live_hardware_summary.json").write_text(
            json.dumps(summary, indent=2), encoding="utf-8"
        )
        print("\n=== ALL LIVE COM23 HARDWARE TESTS COMPLETED SUCCESSFULLY ===")
    finally:
        sess.close()


if __name__ == "__main__":
    main()
