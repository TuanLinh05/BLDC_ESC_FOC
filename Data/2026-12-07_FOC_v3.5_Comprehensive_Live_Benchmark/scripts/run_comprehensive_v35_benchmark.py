"""Comprehensive Live Hardware Benchmark Suite for FOC v3.5.0-foc-f401 (COM23).

Runs 9 structured real-hardware testcases on STM32F401CCU6 (`ESC_BTL_01122026` + A2212 1000KV
no-load @ 12 V adapter) with strict software safety watchdogs and saves all raw CSV logs +
quantitative JSON summaries into:
    D:/HK261/DTCSUD/BTL_02/Data/2026-12-07_FOC_v3.5_Comprehensive_Live_Benchmark/

Testcases:
  TC1: Idle noise, 0V DWT->CYCCNT silicon benchmark (FOC_PERF,2..5), Auto-ID v2 x2 repeatability,
       and Flash Sector-5 NVM v2 wear-leveling + real RAM-mutation restore round-trip.
  TC2: Exact 6-step historical speed profile (2200->3200->4200->2600->3600->2000 RPM) across
       OBSERVER (1), SMO (3), HYBRID+H6=700 (4), HYBRID+H6=0 (4) + live spinning ISR timing.
  TC3: Low-RPM lock floor sweep (2000->1600->1300->1000->850->750->650->550 RPM) comparing
       OBSERVER vs SMO vs HYBRID (verifying smooth 2200->1400 RPM blend zone).
  TC4: Bidirectional CW/CCW symmetry (+/-1500, +/-2500, +/-3500, +/-4500 RPM) in HYBRID
       and independent linear |V_dq| vs omega_e BEMF flux fit.
  TC5: 16 kHz Hardware-Triggered Scope A/B harmonic & coherent averaging matrix
       at 3000 RPM (v3.4 1x/4x vs DT=12 1x/4x/8x vs H6=350 4x vs H6=700 4x) & 2000 RPM (1x/4x/8x).
  TC6: 8 kHz Hardware STEP-Triggered Scope dynamic transient capture (3000 -> 4200 RPM).
  TC7: Zero-stutter stress test (5x consecutive 16 kHz captures + USB dumps @ 3000 RPM HYBRID).
  TC8: Bus-Pumping OVP protection (5000 -> 2500 RPM decel) & Passive Flying-Start (CW, CCW, standstill).
  TC9: High-RPM envelope: Linear SVPWM (mod_max=900) vs Overmodulation (mod_max=1040)
       vs Field Weakening (FW=1.5 A, 2.5 A) + clean FW exit + final NVM save/load check.
"""
from __future__ import annotations

import csv
import json
import math
import statistics
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional

import numpy as np
import serial
import serial.tools.list_ports

GUI_ROOT = Path(r"D:\HK261\DTCSUD\BTL_02\Tools\esc_debug_gui")
if str(GUI_ROOT) not in sys.path:
    sys.path.insert(0, str(GUI_ROOT))

from esc_gui import protocol as P  # noqa: E402

OUT_ROOT = Path(r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-07_FOC_v3.5_Comprehensive_Live_Benchmark")
RAW_DIR = OUT_ROOT / "raw"
SUMMARY_PATH = OUT_ROOT / "benchmark_summary.json"

POLE_PAIRS = 7
PROFILE_6STEP = [2200, 3200, 4200, 2600, 3600, 2000]
LOW_RPM_STEPS = [2000, 1600, 1300, 1000, 850, 750, 650, 550]
SYM_STEPS = [1500, 2500, 3500, 4500]


@dataclass
class SafetyLimits:
    vbus_min_mv: int = 9500
    vbus_max_mv: int = 14800
    itot_max_ma: int = 5500
    iph_max_ma: int = 7500
    iq_max_ma: int = 6500
    id_max_ma: int = 4500
    isr_max_us: float = 52.5


def find_stm32_port() -> str:
    """Strictly match STM32 Virtual COM Port (0483:5740) to avoid hanging Bluetooth COM ports."""
    for p in serial.tools.list_ports.comports():
        hwid = (p.hwid or "").upper()
        desc = (p.description or "").upper()
        if "0483:5740" in hwid or "STMICROELECTRONICS" in desc:
            return p.device
    raise RuntimeError("STM32 VCP (VID:PID=0483:5740) not found! Refusing to probe other COM ports.")


def save_tel_csv(path: Path, rows: list[tuple[float, str, P.TelemetryFrame]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow([
            "host_t_s", "mcu_t_ms", "phase", "mode", "fault_hex", "fet_hex", "zcd_hex",
            "vdda_mv", "iu_ma", "iv_ma", "iw_ma", "itot_ma", "vbus_mv", "vu_mv", "vv_mv", "vw_mv",
        ])
        for ht, ph, r in rows:
            w.writerow([
                f"{ht:.4f}", r.t_ms, ph, r.mode, f"0x{r.fault_mask:02X}", f"0x{r.fet_mask:02X}",
                f"0x{r.zcd_mask:02X}", r.vdda_mv, r.i_phase_ma[0], r.i_phase_ma[1],
                r.i_phase_ma[2], r.i_total_ma, r.v_bus_mv,
                r.v_phase_mv[0], r.v_phase_mv[1], r.v_phase_mv[2],
            ])


def save_foc_csv(path: Path, rows: list[tuple[float, str, P.FocFrame]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow([
            "host_t_s", "mcu_t_ms", "phase", "state", "sensor_mode", "obs_locked",
            "theta_deg", "rpm", "id_ma", "iq_ma", "iq_ref_ma", "vd_mv", "vq_mv",
        ])
        for ht, ph, r in rows:
            w.writerow([
                f"{ht:.4f}", r.t_ms, ph, r.state, r.sensor_mode, int(r.obs_locked),
                f"{r.theta_deg:.2f}", r.rpm, r.id_ma, r.iq_ma, r.iq_ref_ma, r.vd_mv, r.vq_mv,
            ])


def save_scope_csv(path: Path, samples: list[P.ScopeSample], fs_hz: int) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow([
            "idx", "t_ms", "iu_ma", "iv_ma", "iw_ma", "id_ma", "iq_ma",
            "vd_mv", "vq_mv", "theta_deg", "vbus_mv", "rpm",
        ])
        for s in samples:
            w.writerow([
                s.idx, f"{s.idx * 1000.0 / fs_hz:.5f}", s.iu_ma, s.iv_ma, s.iw_ma,
                s.id_ma, s.iq_ma, s.vd_mv, s.vq_mv, f"{s.theta_deg:.2f}", s.vbus_mv, s.rpm,
            ])


def compute_scope_stats(samples: list[P.ScopeSample], fs_hz: int) -> dict[str, Any]:
    """Compute Hann-windowed harmonic spectrum, SNR, and electrical waveform metrics."""
    n = len(samples)
    if n < 32:
        return {"n": n, "error": "too_few_samples"}
    iu = np.array([s.iu_ma for s in samples], dtype=np.float64)
    iv = np.array([s.iv_ma for s in samples], dtype=np.float64)
    iw = np.array([s.iw_ma for s in samples], dtype=np.float64)
    id_arr = np.array([s.id_ma for s in samples], dtype=np.float64)
    iq_arr = np.array([s.iq_ma for s in samples], dtype=np.float64)
    vbus = np.array([s.vbus_mv for s in samples], dtype=np.float64)
    rpm = np.array([s.rpm for s in samples], dtype=np.float64)

    rpm_mean = float(np.mean(rpm))
    f1_exp = abs(rpm_mean) * POLE_PAIRS / 60.0
    iu_ac = iu - np.mean(iu)
    win = np.hanning(n)
    cg = float(np.sum(win) / n)
    spec = np.abs(np.fft.rfft(iu_ac * win)) * (2.0 / (n * cg))
    freqs = np.fft.rfftfreq(n, d=1.0 / fs_hz)
    df = fs_hz / n

    def peak_near(fc: float, bw_hz: float = 55.0) -> tuple[float, float]:
        if fc <= 0.0 or fc >= fs_hz * 0.49:
            return 0.0, fc
        m = np.abs(freqs - fc) <= bw_hz
        if not np.any(m):
            return 0.0, fc
        idxs = np.where(m)[0]
        bi = idxs[int(np.argmax(spec[idxs]))]
        return float(spec[bi]), float(freqs[bi])

    a1, f1_pk = peak_near(f1_exp, max(60.0, 2.5 * df))
    f_use = f1_exp if f1_exp > 30.0 else f1_pk
    a2, _ = peak_near(2.0 * f_use, 55.0)
    a3, _ = peak_near(3.0 * f_use, 55.0)
    a5, _ = peak_near(5.0 * f_use, 65.0)
    a7, _ = peak_near(7.0 * f_use, 65.0)
    a11, _ = peak_near(11.0 * f_use, 70.0)
    a13, _ = peak_near(13.0 * f_use, 70.0)

    h57_rms = math.hypot(a5, a7)
    hf_mask = freqs >= 2800.0
    hf_spec_rms = float(np.sqrt(np.mean(spec[hf_mask] ** 2))) if np.any(hf_mask) else 0.0
    # Parseval broadband HF noise above 2.8 kHz (mA RMS)
    enbw = float(np.sum(win ** 2) / (np.sum(win) ** 2) * n)
    hf_noise_rms = float(np.sqrt(np.sum(spec[hf_mask] ** 2) / (2.0 * enbw))) if np.any(hf_mask) else 0.0
    a1_rms = a1 / math.sqrt(2.0)
    snr_hf_db = float(20.0 * math.log10(max(a1_rms, 1e-6) / max(hf_noise_rms, 1e-6)))

    kcl = iu + iv + iw
    kcl_rms = float(np.sqrt(np.mean(kcl ** 2)))
    kcl_ac_rms = float(np.std(kcl))

    return {
        "n": n,
        "fs_hz": fs_hz,
        "rpm_mean": round(rpm_mean, 1),
        "rpm_std": round(float(np.std(rpm)), 1),
        "f1_hz": round(f1_exp, 1),
        "iu_peak_a": round(float(np.max(np.abs(iu))) / 1000.0, 3),
        "iu_std_ma": round(float(np.std(iu)), 1),
        "iv_std_ma": round(float(np.std(iv)), 1),
        "iw_std_ma": round(float(np.std(iw)), 1),
        "a1_ma": round(a1, 1),
        "a2_ma": round(a2, 1),
        "a3_ma": round(a3, 1),
        "a5_ma": round(a5, 1),
        "a7_ma": round(a7, 1),
        "a11_ma": round(a11, 1),
        "a13_ma": round(a13, 1),
        "h57_rms_ma": round(h57_rms, 1),
        "h5_pct": round(100.0 * a5 / max(a1, 1.0), 2),
        "h7_pct": round(100.0 * a7 / max(a1, 1.0), 2),
        "thd57_pct": round(100.0 * h57_rms / max(a1, 1.0), 2),
        "id_mean_ma": round(float(np.mean(id_arr)), 1),
        "id_rms_ma": round(float(np.sqrt(np.mean(id_arr ** 2))), 1),
        "iq_mean_ma": round(float(np.mean(iq_arr)), 1),
        "iq_std_ma": round(float(np.std(iq_arr)), 1),
        "kcl_rms_ma": round(kcl_rms, 1),
        "kcl_ac_rms_ma": round(kcl_ac_rms, 1),
        "hf_spec_rms_ma": round(hf_spec_rms, 2),
        "hf_noise_rms_ma": round(hf_noise_rms, 1),
        "snr_hf_db": round(snr_hf_db, 2),
        "vbus_mean_mv": round(float(np.mean(vbus)), 1),
        "vbus_min_mv": int(np.min(vbus)),
        "vbus_max_mv": int(np.max(vbus)),
    }


class LiveBenchClient:
    """Threadless deterministic COM client with hard safety watchdog on every received frame."""

    def __init__(self, port: str, baud: int = 115200) -> None:
        self.port = port
        self.ser = serial.Serial(port, baud, timeout=0.04, write_timeout=0.5)
        time.sleep(0.15)
        self.ser.reset_input_buffer()
        self.t_epoch = time.perf_counter()
        self._last_tx_t = self.t_epoch
        self.limits = SafetyLimits()
        self.last_tel: Optional[P.TelemetryFrame] = None
        self.last_foc: Optional[P.FocFrame] = None

    def _write_frame(self, frame: str) -> None:
        self.ser.write(frame.encode("ascii"))
        self.ser.flush()
        self._last_tx_t = time.perf_counter()

    def _maybe_ping(self) -> None:
        """Keep MCU host-heartbeat watchdog (600 ms default) fed every 200 ms."""
        if time.perf_counter() - self._last_tx_t >= 0.20:
            self._write_frame(P.build_ping())

    def close(self) -> None:
        try:
            self.ser.close()
        except Exception:
            pass

    def elapsed(self) -> float:
        return time.perf_counter() - self.t_epoch

    def _read_line(self) -> Optional[str]:
        raw = self.ser.readline()
        if not raw:
            return None
        s = raw.decode("ascii", errors="ignore").strip()
        return s if s else None

    def check_safety(self, tel: Optional[P.TelemetryFrame], foc: Optional[P.FocFrame]) -> Optional[str]:
        if tel is not None:
            if tel.fault_mask != 0:
                return f"MCU_FAULT=0x{tel.fault_mask:02X} ({','.join(P.decode_faults(tel.fault_mask))})"
            if tel.v_bus_mv < self.limits.vbus_min_mv:
                return f"VBUS_LOW={tel.v_bus_mv}mV"
            if tel.v_bus_mv > self.limits.vbus_max_mv:
                return f"VBUS_HIGH={tel.v_bus_mv}mV"
            if abs(tel.i_total_ma) > self.limits.itot_max_ma:
                return f"ITOT_HIGH={tel.i_total_ma}mA"
            if max(abs(x) for x in tel.i_phase_ma) > self.limits.iph_max_ma:
                return f"IPH_HIGH={tel.i_phase_ma}"
        if foc is not None:
            if abs(foc.iq_ma) > self.limits.iq_max_ma:
                return f"IQ_HIGH={foc.iq_ma}mA"
            if abs(foc.id_ma) > self.limits.id_max_ma:
                return f"ID_HIGH={foc.id_ma}mA"
        return None

    def emergency_stop(self) -> None:
        try:
            self.ser.write(P.build_stop().encode("ascii"))
            self.ser.flush()
        except Exception:
            pass

    def cmd(
        self,
        frame: str,
        expect_tag: Optional[str] = None,
        timeout: float = 2.0,
        tel_out: Optional[list] = None,
        foc_out: Optional[list] = None,
        phase: str = "cmd",
        enforce_safety: bool = False,
    ) -> tuple[bool, str, list[str]]:
        self._write_frame(frame)
        t0 = time.perf_counter()
        last_resp = (False, "TIMEOUT", [])
        while time.perf_counter() - t0 < timeout:
            self._maybe_ping()
            line = self._read_line()
            if not line:
                continue
            ht = self.elapsed()
            if line.startswith("TEL,"):
                tf = P.parse_telemetry(line)
                if tf:
                    self.last_tel = tf
                    if tel_out is not None:
                        tel_out.append((ht, phase, tf))
                    if enforce_safety:
                        err = self.check_safety(tf, None)
                        if err:
                            self.emergency_stop()
                            raise RuntimeError(f"SAFETY_ABORT({phase}): {err}")
                continue
            if line.startswith("FOC,"):
                ff = P.parse_foc(line)
                if ff:
                    self.last_foc = ff
                    if foc_out is not None:
                        foc_out.append((ht, phase, ff))
                    if enforce_safety:
                        err = self.check_safety(None, ff)
                        if err:
                            self.emergency_stop()
                            raise RuntimeError(f"SAFETY_ABORT({phase}): {err}")
                continue
            if line.startswith("CAP,"):
                continue
            ok, tag, args = P.parse_response(line)
            if tag in ("BAD_CRC", "PONG"):
                continue
            last_resp = (ok, tag, args)
            if expect_tag is None or tag == expect_tag or not ok:
                return last_resp
        return last_resp

    def collect(
        self,
        duration_s: float,
        phase: str,
        tel_out: list,
        foc_out: list,
        enforce_safety: bool = True,
    ) -> Optional[str]:
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < duration_s:
            self._maybe_ping()
            line = self._read_line()
            if not line:
                continue
            ht = self.elapsed()
            if line.startswith("TEL,"):
                tf = P.parse_telemetry(line)
                if tf:
                    self.last_tel = tf
                    tel_out.append((ht, phase, tf))
                    if enforce_safety:
                        err = self.check_safety(tf, None)
                        if err:
                            self.emergency_stop()
                            return err
            elif line.startswith("FOC,"):
                ff = P.parse_foc(line)
                if ff:
                    self.last_foc = ff
                    foc_out.append((ht, phase, ff))
                    if enforce_safety:
                        err = self.check_safety(None, ff)
                        if err:
                            self.emergency_stop()
                            return err
        return None

    def stop_and_wait_idle(self, settle_s: float = 0.9) -> dict[str, Any]:
        self.cmd(P.build_stop(), "STOP", timeout=1.5)
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < settle_s:
            line = self._read_line()
            if not line:
                continue
            if line.startswith("TEL,"):
                tf = P.parse_telemetry(line)
                if tf:
                    self.last_tel = tf
            elif line.startswith("FOC,"):
                ff = P.parse_foc(line)
                if ff:
                    self.last_foc = ff
        return {
            "mode": self.last_tel.mode if self.last_tel else -1,
            "fault_mask": self.last_tel.fault_mask if self.last_tel else -1,
            "vbus_mv": self.last_tel.v_bus_mv if self.last_tel else -1,
            "rpm": self.last_foc.rpm if self.last_foc else 0,
        }

    def read_perf(self, reset: bool = False) -> dict[str, Any]:
        ok, tag, args = self.cmd(P.build_foc_perf(reset=reset), "FOC_PERF", timeout=1.5)
        if not ok or len(args) < 4:
            return {"ok": False, "raw": [ok, tag, args]}
        return {
            "ok": True,
            "avg_us": int(args[0]) / 10.0,
            "max_us": int(args[1]) / 10.0,
            "overruns_gt_40us": int(args[2]),
            "dma_hz": int(args[3]),
        }

    def capture_scope(
        self,
        decim: int = 1,
        trig: int = P.SCOPE_TRIG_THETA0,
        avg: int = 1,
        tel_out: Optional[list] = None,
        foc_out: Optional[list] = None,
        phase: str = "scope",
        trigger_action: Optional[Any] = None,
        arm_timeout_s: float = 5.0,
        dump_timeout_s: float = 4.0,
    ) -> tuple[list[P.ScopeSample], dict[str, Any]]:
        t_start = time.perf_counter()
        ok, tag, args = self.cmd(
            P.build_foc_cap(decim, trig, avg), "FOC_CAP", timeout=1.5,
            tel_out=tel_out, foc_out=foc_out, phase=phase, enforce_safety=True,
        )
        if not ok:
            raise RuntimeError(f"FOC_CAP failed: {tag} {args}")

        if trigger_action is not None:
            time.sleep(0.05)
            trigger_action()

        # Poll FOC_CAP_STAT until state == 3 (READY)
        stat_args: list[str] = []
        fs_hz = 16000 // decim
        t_arm = time.perf_counter()
        ready = False
        while time.perf_counter() - t_arm < arm_timeout_s:
            ok_s, _, a_s = self.cmd(
                P.build_foc_cap_stat(), "CAP_STAT", timeout=1.0,
                tel_out=tel_out, foc_out=foc_out, phase=phase, enforce_safety=True,
            )
            if ok_s and len(a_s) >= 4:
                stat_args = a_s
                fs_hz = int(a_s[3])
                if int(a_s[0]) == 3:
                    ready = True
                    break
            time.sleep(0.03)
        if not ready:
            raise RuntimeError(f"Scope trigger timeout! last stat={stat_args}")

        # Trigger lock-free paced USB dump
        self._write_frame(P.build_foc_cap_dump())
        by_idx: dict[int, P.ScopeSample] = {}
        dump_done = False
        t_dump = time.perf_counter()
        while time.perf_counter() - t_dump < dump_timeout_s:
            self._maybe_ping()
            line = self._read_line()
            if not line:
                continue
            ht = self.elapsed()
            if line.startswith("CAP,"):
                sp = P.parse_scope_sample(line)
                if sp is not None:
                    by_idx[sp.idx] = sp
                continue
            if line.startswith("TEL,"):
                tf = P.parse_telemetry(line)
                if tf:
                    self.last_tel = tf
                    if tel_out is not None:
                        tel_out.append((ht, phase, tf))
                    err = self.check_safety(tf, None)
                    if err:
                        self.emergency_stop()
                        raise RuntimeError(f"SAFETY_ABORT({phase}): {err}")
                continue
            if line.startswith("FOC,"):
                ff = P.parse_foc(line)
                if ff:
                    self.last_foc = ff
                    if foc_out is not None:
                        foc_out.append((ht, phase, ff))
                continue
            ok_r, tag_r, _ = P.parse_response(line)
            if ok_r and tag_r == "CAP_DONE":
                dump_done = True
                break

        first_pass = len(by_idx)
        repaired = 0
        for idx in range(P.SCOPE_LEN):
            if idx not in by_idx:
                self._write_frame(P.build_foc_cap_get(idx))
                t_rep = time.perf_counter()
                while time.perf_counter() - t_rep < 0.35:
                    self._maybe_ping()
                    line = self._read_line()
                    if not line:
                        continue
                    sp = P.parse_scope_sample(line)
                    if sp is not None and sp.idx == idx:
                        by_idx[idx] = sp
                        repaired += 1
                        break

        samples = [by_idx[i] for i in sorted(by_idx.keys())]
        meta = {
            "decim": decim,
            "trig": trig,
            "avg": avg,
            "fs_hz": fs_hz,
            "stat_reply": stat_args,
            "dump_done": dump_done,
            "first_pass_got": first_pass,
            "final_got": len(samples),
            "repaired": repaired,
            "elapsed_ms": round((time.perf_counter() - t_start) * 1000.0, 1),
        }
        return samples, meta


def analyze_plateau(
    tel_rows: list[tuple[float, str, P.TelemetryFrame]],
    foc_rows: list[tuple[float, str, P.FocFrame]],
    phase: str,
    target_rpm: float,
    skip_head_s: float = 1.0,
) -> dict[str, Any]:
    """Compute steady-state metrics on the settled tail of a step plateau."""
    f_all = [(ht, r) for ht, ph, r in foc_rows if ph == phase]
    t_all = [(ht, r) for ht, ph, r in tel_rows if ph == phase]
    if not f_all:
        return {"target_rpm": target_rpm, "n_foc": 0}
    t0 = f_all[0][0]
    f_ss = [r for ht, r in f_all if ht - t0 >= skip_head_s] or [r for _, r in f_all]
    t_ss = [r for ht, r in t_all if ht - t0 >= skip_head_s] or [r for _, r in t_all]

    rpms = [r.rpm for r in f_ss]
    ids = [r.id_ma for r in f_ss]
    iqs = [r.iq_ma for r in f_ss]
    vds = [r.vd_mv for r in f_ss]
    vqs = [r.vq_mv for r in f_ss]
    vmags = [math.hypot(r.vd_mv, r.vq_mv) for r in f_ss]
    locked_pct = 100.0 * sum(1 for r in f_ss if r.obs_locked) / len(f_ss)

    vbus_all = [r.v_bus_mv for _, r in t_all] if t_all else [0]
    vbus_ss = [r.v_bus_mv for r in t_ss] if t_ss else [0]
    itot_ss = [r.i_total_ma for r in t_ss] if t_ss else [0]
    p_in_w = (statistics.fmean(vbus_ss) * statistics.fmean(itot_ss)) / 1.0e6 if t_ss else 0.0

    rpm_mean = statistics.fmean(rpms)
    return {
        "target_rpm": target_rpm,
        "n_foc_ss": len(f_ss),
        "rpm_mean": round(rpm_mean, 1),
        "rpm_err": round(rpm_mean - target_rpm, 1),
        "rpm_stdev": round(statistics.pstdev(rpms) if len(rpms) > 1 else 0.0, 1),
        "locked_pct": round(locked_pct, 1),
        "id_mean_ma": round(statistics.fmean(ids), 1),
        "iq_mean_ma": round(statistics.fmean(iqs), 1),
        "vd_mean_mv": round(statistics.fmean(vds), 1),
        "vq_mean_mv": round(statistics.fmean(vqs), 1),
        "vmag_mean_mv": round(statistics.fmean(vmags), 1),
        "vbus_mean_mv": round(statistics.fmean(vbus_ss), 1),
        "vbus_min_mv": int(min(vbus_all)),
        "vbus_max_mv": int(max(vbus_all)),
        "itot_mean_ma": round(statistics.fmean(itot_ss), 1),
        "p_in_w": round(p_in_w, 3),
    }


def compute_step_dynamics(
    foc_rows: list[tuple[float, str, P.FocFrame]],
    steps: list[int],
    phase_prefix: str,
) -> dict[str, Any]:
    """Compute 10-90% rise time and overshoot for step transitions after initial startup."""
    rise_times: list[float] = []
    overshoots: list[float] = []
    per_step: list[dict[str, Any]] = []
    for i in range(1, len(steps)):
        prev_rpm = steps[i - 1]
        tgt_rpm = steps[i]
        delta = tgt_rpm - prev_rpm
        ph = f"{phase_prefix}_{i}_{tgt_rpm}"
        seg = [(ht, r.rpm) for ht, p, r in foc_rows if p == ph]
        if len(seg) < 5 or delta == 0:
            continue
        t0 = seg[0][0]
        p10 = prev_rpm + 0.1 * delta
        p90 = prev_rpm + 0.9 * delta
        t10: Optional[float] = None
        t90: Optional[float] = None
        for ht, rpm in seg:
            if delta > 0:
                if t10 is None and rpm >= p10:
                    t10 = ht - t0
                if t90 is None and rpm >= p90:
                    t90 = ht - t0
            else:
                if t10 is None and rpm <= p10:
                    t10 = ht - t0
                if t90 is None and rpm <= p90:
                    t90 = ht - t0
        rise = (t90 - t10) if (t10 is not None and t90 is not None and t90 >= t10) else None
        if delta > 0:
            ov = max(0.0, max(r for _, r in seg) - tgt_rpm)
        else:
            ov = max(0.0, tgt_rpm - min(r for _, r in seg))
        if rise is not None:
            rise_times.append(rise)
        overshoots.append(ov)
        per_step.append({
            "from_rpm": prev_rpm,
            "to_rpm": tgt_rpm,
            "rise_10_90_s": round(rise, 3) if rise is not None else None,
            "overshoot_rpm": round(ov, 1),
        })
    return {
        "avg_rise_10_90_s": round(statistics.fmean(rise_times), 3) if rise_times else None,
        "max_overshoot_rpm": round(max(overshoots), 1) if overshoots else 0.0,
        "transitions": per_step,
    }


def save_summary(data: dict[str, Any]) -> None:
    SUMMARY_PATH.parent.mkdir(parents=True, exist_ok=True)
    SUMMARY_PATH.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")


def run_all(resume_from: Optional[str] = None) -> dict[str, Any]:
    RAW_DIR.mkdir(parents=True, exist_ok=True)
    port = find_stm32_port()
    print(f"[INIT] Connected to STM32 VCP on {port} (resume_from={resume_from})", flush=True)

    if resume_from and SUMMARY_PATH.exists():
        summary: dict[str, Any] = json.loads(SUMMARY_PATH.read_text(encoding="utf-8"))
        summary["resumed_timestamp"] = time.strftime("%Y-%m-%d %H:%M:%S")
    else:
        summary = {
            "port": port,
            "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
            "hardware": "ESC_BTL_01122026 (STM32F401CCU6, IRF4905/IRF3205, 4x INA240A1DR) + A2212 1000KV (7PP, no-load, 12V bench)",
        }

    cli = LiveBenchClient(port)
    try:
        # Ensure clean IDLE, clear any prior latched stall fault, and set 50 Hz stream (20 ms)
        cli.stop_and_wait_idle(0.4)
        cli.cmd(P.build_clear(), "CLEAR", timeout=1.0)
        cli.cmd(P.build_stream(20), "STREAM", timeout=1.0)

        if resume_from == "tc3_hybrid":
            ok_ld, _, ld_a = cli.cmd(P.build_foc_load(), "FOC_LOAD", timeout=2.0)
            _, _, id_a = cli.cmd(P.build_foc_get_id(), "FOC_ID", timeout=1.5)
            print(f"[RESUME] Loaded Sector-5 NVM: ok={ok_ld} slot={ld_a}, FOC_ID={id_a}", flush=True)
            cli.cmd(P.build_foc_pi(2000, 12000), "FOC_PI", timeout=1.5)
            cli.cmd(P.build_foc_adv(6000, 0, 12800, 13600, True), "FOC_ADV", timeout=1.5)
            cli.cmd(P.build_foc_v4(15, 45, 900), "FOC_V4", timeout=1.5)

        if resume_from is None:

            # =====================================================================
            # TC1: Idle Noise, 0V Silicon Bench, Auto-ID v2 x2 Repeatability & NVM
            # =====================================================================
            print("\n=== TC1: Idle Noise, 0V Silicon Bench, Auto-ID v2 x2 & NVM ===", flush=True)
            _, _, info_args = cli.cmd(P.build_info(), "INFO", timeout=1.5)
            _, _, enc_args = cli.cmd(P.build_enc_info(), "ENC_INFO", timeout=1.5)
            _, _, id_boot = cli.cmd(P.build_foc_get_id(), "FOC_ID", timeout=1.5)

            # 0V silicon dry-run benchmarks (FOC_PERF,2..5)
            bench_0v: dict[str, Any] = {}
            for mode_idx, key in [(2, "hybrid"), (3, "observer"), (4, "smo"), (5, "stages")]:
                ok_b, _, ab = cli.cmd(P.wrap_frame(f"FOC_PERF,{mode_idx}"), "FOC_PERF", timeout=2.5)
                if not ok_b or len(ab) < 4:
                    raise RuntimeError(f"0V FOC_PERF,{mode_idx} failed: {ab}")
                if mode_idx == 5:
                    bench_0v["stages_us"] = {
                        "obs_us": int(ab[0]) / 10.0,
                        "smo_us": int(ab[1]) / 10.0,
                        "fast_step_hybrid_us": int(ab[2]) / 10.0,
                        "scope_us": int(ab[3]) / 10.0,
                    }
                else:
                    bench_0v[key] = {
                        "avg_us": int(ab[0]) / 10.0,
                        "max_us": int(ab[1]) / 10.0,
                        "overruns_gt_40us": int(ab[2]),
                        "flash_acr_hex": f"0x{int(ab[3]):04X}",
                    }
            if bench_0v["hybrid"]["max_us"] > 50.0:
                raise RuntimeError(f"ABORT before spinning: 0V HYBRID max_us={bench_0v['hybrid']['max_us']} > 50 us!")

            # Idle perf check + 2.0s 50 Hz idle noise log
            cli.read_perf(reset=True)
            tc1_tel: list = []
            tc1_foc: list = []
            cli.collect(2.0, "idle_noise", tc1_tel, tc1_foc, enforce_safety=False)
            idle_perf = cli.read_perf(reset=False)
            save_tel_csv(RAW_DIR / "tc1_idle_tel.csv", tc1_tel)

            t_frames = [r for _, _, r in tc1_tel]
            idle_stats = {
                "n_frames": len(t_frames),
                "vbus_mean_mv": round(statistics.fmean([r.v_bus_mv for r in t_frames]), 1),
                "vbus_std_mv": round(statistics.pstdev([r.v_bus_mv for r in t_frames]), 2),
                "vdda_mean_mv": round(statistics.fmean([r.vdda_mv for r in t_frames]), 1),
                "iu_std_ma": round(statistics.pstdev([r.i_phase_ma[0] for r in t_frames]), 1),
                "iv_std_ma": round(statistics.pstdev([r.i_phase_ma[1] for r in t_frames]), 1),
                "iw_std_ma": round(statistics.pstdev([r.i_phase_ma[2] for r in t_frames]), 1),
                "itot_std_ma": round(statistics.pstdev([r.i_total_ma for r in t_frames]), 1),
                "kcl_std_ma": round(statistics.pstdev([r.kirchhoff_err_ma for r in t_frames]), 1),
                "idle_perf": idle_perf,
                "fault_mask": t_frames[-1].fault_mask if t_frames else -1,
            }

            # CAL_ZERO -> replies OK,CAL_START then OK,CAL_DONE,<u,v,w,tot>
            ok_cal, tag_cal, cal_done_args = cli.cmd(P.build_cal_zero(), "CAL_DONE", timeout=3.5)
            if not ok_cal or tag_cal != "CAL_DONE":
                raise RuntimeError(f"CAL_ZERO failed: {ok_cal} {tag_cal} {cal_done_args}")
            print(f"  CAL_DONE: {cal_done_args}, Vbus={idle_stats['vbus_mean_mv']} mV, 0V HYBRID={bench_0v['hybrid']['avg_us']}/{bench_0v['hybrid']['max_us']} us", flush=True)

            # Auto-ID v2 x2 Repeatability (FOC_IDENT + FOC_IDENT_FLUX twice)
            ident_runs: list[dict[str, Any]] = []
            for run_idx in (1, 2):
                r_tel: list = []
                r_foc: list = []
                ok_id, tag_id, _ = cli.cmd(P.build_foc_ident(), "FOC_IDENT", timeout=1.5, tel_out=r_tel, foc_out=r_foc, phase="ident_rs")
                if not ok_id:
                    raise RuntimeError(f"FOC_IDENT run {run_idx} rejected: {tag_id}")
                t_wait = time.perf_counter()
                while time.perf_counter() - t_wait < 6.0:
                    err = cli.collect(0.2, "ident_rs", r_tel, r_foc, enforce_safety=True)
                    if err:
                        raise RuntimeError(f"IDENT_RS run {run_idx} aborted: {err}")
                    if cli.last_tel and cli.last_tel.mode == P.ESC_MODE_IDLE and (time.perf_counter() - t_wait) > 0.6:
                        break
                time.sleep(0.3)

                ok_fl, tag_fl, _ = cli.cmd(P.build_foc_ident_flux(), "FOC_IDENT_FLUX", timeout=1.5, tel_out=r_tel, foc_out=r_foc, phase="ident_flux")
                if not ok_fl:
                    raise RuntimeError(f"FOC_IDENT_FLUX run {run_idx} rejected: {tag_fl}")
                t_wait = time.perf_counter()
                while time.perf_counter() - t_wait < 9.0:
                    err = cli.collect(0.2, "ident_flux", r_tel, r_foc, enforce_safety=True)
                    if err:
                        raise RuntimeError(f"IDENT_FLUX run {run_idx} aborted: {err}")
                    if cli.last_tel and cli.last_tel.mode == P.ESC_MODE_IDLE and (time.perf_counter() - t_wait) > 1.2:
                        break
                cli.stop_and_wait_idle(0.8)

                _, _, id_args = cli.cmd(P.build_foc_get_id(), "FOC_ID", timeout=1.5)
                save_tel_csv(RAW_DIR / f"tc1_ident_run{run_idx}_tel.csv", r_tel)
                save_foc_csv(RAW_DIR / f"tc1_ident_run{run_idx}_foc.csv", r_foc)
                rec = {
                    "run": run_idx,
                    "rs_mohm": int(id_args[0]),
                    "ls_uh": int(id_args[1]),
                    "flux_uwb": int(id_args[2]),
                    "dt_pm": int(id_args[3]),
                    "flags_hex": id_args[4],
                }
                ident_runs.append(rec)
                print(f"  Auto-ID Run {run_idx}: Rs={rec['rs_mohm']} mOhm, Ls={rec['ls_uh']} uH, psi_f={rec['flux_uwb']} uWb, DT={rec['dt_pm']} pm, flags=0x{rec['flags_hex']}", flush=True)

            # Ensure standard v3.5 defaults, then verify Flash Sector-5 NVM save -> RAM mutate -> load restore!
            cli.cmd(P.build_foc_pi(2000, 12000), "FOC_PI", timeout=1.5)
            cli.cmd(P.build_foc_adv(6000, 0, 12800, 13600, True), "FOC_ADV", timeout=1.5)
            cli.cmd(P.build_foc_v4(15, 45, 900), "FOC_V4", timeout=1.5)
            cli.cmd(P.build_foc_v5(12, 700, True), "FOC_V5", timeout=1.5)

            ok_sv, _, sv_args = cli.cmd(P.build_foc_save(), "FOC_SAVE", timeout=3.0)
            # Mutate motor params in RAM to prove FOC_LOAD truly restores from Flash!
            ok_mut, _, _ = cli.cmd(P.build_foc_cfg(7, 250, 50, 1400, 500, 6000, 1000), "FOC_CFG", timeout=1.5)
            _, _, id_mutated = cli.cmd(P.build_foc_get_id(), "FOC_ID", timeout=1.5)
            ok_ld, _, ld_args = cli.cmd(P.build_foc_load(), "FOC_LOAD", timeout=2.0)
            _, _, id_restored = cli.cmd(P.build_foc_get_id(), "FOC_ID", timeout=1.5)
            nvm_restored_exact = (
                ok_sv and ok_mut and ok_ld
                and id_mutated[:3] == ["250", "50", "1400"]
                and id_restored[:4] == [
                    str(ident_runs[-1]["rs_mohm"]),
                    str(ident_runs[-1]["ls_uh"]),
                    str(ident_runs[-1]["flux_uwb"]),
                    str(ident_runs[-1]["dt_pm"]),
                ]
            )
            print(f"  NVM Round-Trip: SAVE={sv_args}, Mutated={id_mutated[:3]}, LOAD={ld_args}, Restored={id_restored}, Exact={nvm_restored_exact}", flush=True)

            summary["tc1_idle_bench_ident_nvm"] = {
                "info": info_args,
                "enc_info": enc_args,
                "foc_id_boot": id_boot,
                "bench_0v": bench_0v,
                "idle_stats": idle_stats,
                "cal_done_mv": [int(x) for x in cal_done_args] if cal_done_args else [],
                "auto_ident_runs": ident_runs,
                "nvm_roundtrip": {
                    "save_ok": ok_sv,
                    "save_seq_slot": sv_args,
                    "mutated_id": id_mutated,
                    "load_ok": ok_ld,
                    "load_seq_slot": ld_args,
                    "restored_id": id_restored,
                    "exact_restore_pass": nvm_restored_exact,
                },
            }
            save_summary(summary)

            # =====================================================================
            # TC2: Exact 6-Step Historical Profile across OBSERVER, SMO, HYBRID
            # =====================================================================
            print("\n=== TC2: 6-Step Profile (2200->3200->4200->2600->3600->2000 RPM) across Observers ===", flush=True)
            tc2_configs = [
                ("observer_v35_h6_700", P.FOC_SENSOR_OBSERVER, 12, 700),
                ("smo_v35_h6_700", P.FOC_SENSOR_SMO, 12, 700),
                ("hybrid_v35_h6_700", P.FOC_SENSOR_HYBRID, 12, 700),
                ("hybrid_v35_h6_0", P.FOC_SENSOR_HYBRID, 12, 0),
            ]
            tc2_results: dict[str, Any] = {}
            for cname, sensor_id, dt_pm, h6_mohm in tc2_configs:
                cli.stop_and_wait_idle(1.0)
                cli.cmd(P.build_foc_v5(dt_pm, h6_mohm, True), "FOC_V5", timeout=1.5)
                cli.cmd(P.build_foc_v4(15, 45, 900), "FOC_V4", timeout=1.5)
                cli.cmd(P.build_foc_adv(6000, 0, 12800, 13600, True), "FOC_ADV", timeout=1.5)
                cli.cmd(P.build_foc_pi(2000, 12000), "FOC_PI", timeout=1.5)

                tel_rows: list = []
                foc_rows: list = []
                aborted: Optional[str] = None
                live_perf: dict[str, Any] = {}

                for idx, tgt in enumerate(PROFILE_6STEP):
                    ph = f"step_{idx}_{tgt}"
                    ok_r, tag_r, _ = cli.cmd(
                        P.build_foc_rpm(tgt, 0, sensor_id), "FOC_RPM", timeout=1.5,
                        tel_out=tel_rows, foc_out=foc_rows, phase=ph, enforce_safety=True,
                    )
                    if not ok_r:
                        aborted = f"CMD_REJECT({ph}): {tag_r}"
                        break
                    dwell = 3.2 if idx == 0 else 2.5
                    if idx == 1:
                        # Reset FOC_PERF after initial closed-loop startup so perf measures pure steady spinning
                        cli.read_perf(reset=True)
                    err = cli.collect(dwell, ph, tel_rows, foc_rows, enforce_safety=True)
                    if err:
                        aborted = err
                        break
                if aborted is None:
                    live_perf = cli.read_perf(reset=False)
                cli.stop_and_wait_idle(0.9)

                save_tel_csv(RAW_DIR / f"tc2_{cname}_tel.csv", tel_rows)
                save_foc_csv(RAW_DIR / f"tc2_{cname}_foc.csv", foc_rows)

                plateaus = [
                    analyze_plateau(tel_rows, foc_rows, f"step_{i}_{tgt}", tgt, skip_head_s=1.4 if i == 0 else 1.0)
                    for i, tgt in enumerate(PROFILE_6STEP)
                ]
                valid_p = [p for p in plateaus if p.get("n_foc_ss", 0) > 0]
                mae = round(statistics.fmean([abs(p["rpm_err"]) for p in valid_p]), 2) if valid_p else None
                avg_std = round(statistics.fmean([p["rpm_stdev"] for p in valid_p]), 2) if valid_p else None
                avg_p = round(statistics.fmean([p["p_in_w"] for p in valid_p]), 3) if valid_p else None
                vbus_all = [r.v_bus_mv for _, _, r in tel_rows]
                dyn = compute_step_dynamics(foc_rows, PROFILE_6STEP, "step")

                tc2_results[cname] = {
                    "sensor_mode": sensor_id,
                    "dt_pm": dt_pm,
                    "h6_mohm": h6_mohm,
                    "aborted": aborted,
                    "mae_rpm": mae,
                    "avg_stdev_rpm": avg_std,
                    "avg_p_in_w": avg_p,
                    "vbus_min_mv": int(min(vbus_all)) if vbus_all else 0,
                    "vbus_max_mv": int(max(vbus_all)) if vbus_all else 0,
                    "vbus_swing_mv": int(max(vbus_all) - min(vbus_all)) if vbus_all else 0,
                    "dynamics": dyn,
                    "live_perf": live_perf,
                    "plateaus": plateaus,
                }
                print(
                    f"  [{cname}] MAE={mae} RPM, avg_std={avg_std} RPM, avg_P={avg_p} W, "
                    f"Rise={dyn['avg_rise_10_90_s']} s, Vbus_swing={tc2_results[cname]['vbus_swing_mv']} mV, "
                    f"ISR={live_perf.get('avg_us')}/{live_perf.get('max_us')} us (DMA={live_perf.get('dma_hz')} Hz), abort={aborted}",
                    flush=True,
                )
            summary["tc2_observer_6step_profile"] = tc2_results
            save_summary(summary)

        # =====================================================================
        # TC3: Low-RPM Lock Floor Sweep (2000 -> 550 RPM) OBSERVER vs SMO vs HYBRID
        # =====================================================================
        print("\n=== TC3: Low-RPM Lock Floor Sweep (2000 -> 550 RPM) ===", flush=True)
        tc3_results: dict[str, Any] = summary.get("tc3_low_rpm_floor", {}) if resume_from == "tc3_hybrid" else {}
        if resume_from == "tc3_hybrid":
            tc3_plan = [
                ("hybrid", P.FOC_SENSOR_HYBRID, 12, 15),
                ("hybrid_lownoise_dt0_dob0", P.FOC_SENSOR_HYBRID, 0, 0),
            ]
        else:
            tc3_plan = [
                ("observer", P.FOC_SENSOR_OBSERVER, 12, 15),
                ("smo", P.FOC_SENSOR_SMO, 12, 15),
                ("hybrid", P.FOC_SENSOR_HYBRID, 12, 15),
                ("hybrid_lownoise_dt0_dob0", P.FOC_SENSOR_HYBRID, 0, 0),
            ]
        for obs_name, sensor_id, dt_pm, dob_hz in tc3_plan:
            cli.stop_and_wait_idle(1.0)
            # Clear intentional low-RPM STALL latch (0x80) from previous floor probe
            cli.cmd(P.build_clear(), "CLEAR", timeout=1.0)
            cli.cmd(P.build_foc_v5(dt_pm, 0, True), "FOC_V5", timeout=1.5)
            cli.cmd(P.build_foc_v4(dob_hz, 45, 900), "FOC_V4", timeout=1.5)
            tel_rows = []
            foc_rows = []
            aborted = None
            points: list[dict[str, Any]] = []
            for idx, tgt in enumerate(LOW_RPM_STEPS):
                ph = f"{obs_name}_{tgt}"
                ok_r, tag_r, _ = cli.cmd(
                    P.build_foc_rpm(tgt, 0, sensor_id), "FOC_RPM", timeout=1.5,
                    tel_out=tel_rows, foc_out=foc_rows, phase=ph, enforce_safety=True,
                )
                if not ok_r:
                    aborted = f"CMD_REJECT({ph}): {tag_r}"
                    break
                dwell = 3.0 if idx == 0 else 2.4
                err = cli.collect(dwell, ph, tel_rows, foc_rows, enforce_safety=True)
                if err:
                    aborted = err
                    break
                pt = analyze_plateau(tel_rows, foc_rows, ph, tgt, skip_head_s=1.2 if idx == 0 else 0.9)
                points.append(pt)
                # Stop sweeping lower if clearly lost lock (< 50% lock or |err| > 250 RPM)
                if pt.get("locked_pct", 0.0) < 50.0 or abs(pt.get("rpm_err", 999.0)) > 250.0:
                    break
            cli.stop_and_wait_idle(0.9)
            cli.cmd(P.build_clear(), "CLEAR", timeout=1.0)
            save_tel_csv(RAW_DIR / f"tc3_lowrpm_{obs_name}_tel.csv", tel_rows)
            save_foc_csv(RAW_DIR / f"tc3_lowrpm_{obs_name}_foc.csv", foc_rows)

            locked_100 = [p for p in points if p.get("locked_pct", 0.0) >= 99.0 and abs(p.get("rpm_err", 999.0)) <= 60.0]
            locked_90 = [p for p in points if p.get("locked_pct", 0.0) >= 90.0 and abs(p.get("rpm_err", 999.0)) <= 80.0]
            tc3_results[obs_name] = {
                "sensor_mode": sensor_id,
                "dt_pm": dt_pm,
                "dob_hz": dob_hz,
                "aborted": aborted,
                "min_100pct_locked_rpm": min([p["rpm_mean"] for p in locked_100]) if locked_100 else None,
                "min_90pct_locked_rpm": min([p["rpm_mean"] for p in locked_90]) if locked_90 else None,
                "points": points,
            }
            print(
                f"  [{obs_name}] min_100%_lock={tc3_results[obs_name]['min_100pct_locked_rpm']} RPM, "
                f"min_90%_lock={tc3_results[obs_name]['min_90pct_locked_rpm']} RPM, abort={aborted}, "
                f"pts={[(p['target_rpm'], p['rpm_mean'], p['rpm_stdev'], p['locked_pct']) for p in points]}",
                flush=True,
            )
        # Restore standard DOB=15 Hz after TC3 low-RPM floor probes
        cli.cmd(P.build_foc_v4(15, 45, 900), "FOC_V4", timeout=1.5)
        summary["tc3_low_rpm_floor"] = tc3_results
        save_summary(summary)

        # =====================================================================
        # TC4: CW / CCW Bidirectional Symmetry & Independent BEMF Flux Fit
        # =====================================================================
        print("\n=== TC4: CW / CCW Symmetry (+/-1500..4500 RPM) & BEMF Flux Fit ===", flush=True)
        cli.cmd(P.build_foc_v5(12, 0, True), "FOC_V5", timeout=1.5)
        tc4_dirs: dict[str, Any] = {}
        bemf_we: list[float] = []
        bemf_vmag: list[float] = []

        for dname, dflag, sign in [("cw", 0, 1), ("ccw", 1, -1)]:
            cli.stop_and_wait_idle(1.1)
            tel_rows = []
            foc_rows = []
            aborted = None
            pts = []
            for idx, rpm_abs in enumerate(SYM_STEPS):
                ph = f"{dname}_{rpm_abs}"
                ok_r, tag_r, _ = cli.cmd(
                    P.build_foc_rpm(rpm_abs, dflag, P.FOC_SENSOR_HYBRID), "FOC_RPM", timeout=1.5,
                    tel_out=tel_rows, foc_out=foc_rows, phase=ph, enforce_safety=True,
                )
                if not ok_r:
                    aborted = f"CMD_REJECT({ph}): {tag_r}"
                    break
                err = cli.collect(3.0 if idx == 0 else 2.2, ph, tel_rows, foc_rows, enforce_safety=True)
                if err:
                    aborted = err
                    break
                pt = analyze_plateau(tel_rows, foc_rows, ph, sign * rpm_abs, skip_head_s=1.2 if idx == 0 else 0.9)
                pts.append(pt)
                if pt.get("n_foc_ss", 0) > 0:
                    we = abs(pt["rpm_mean"]) * POLE_PAIRS * 2.0 * math.pi / 60.0
                    bemf_we.append(we)
                    bemf_vmag.append(pt["vmag_mean_mv"] / 1000.0)
            cli.stop_and_wait_idle(1.0)
            save_tel_csv(RAW_DIR / f"tc4_{dname}_tel.csv", tel_rows)
            save_foc_csv(RAW_DIR / f"tc4_{dname}_foc.csv", foc_rows)
            tc4_dirs[dname] = {"aborted": aborted, "points": pts}

        # Linear fit |V_dq| = psi_f * omega_e + V_0
        psi_fit_uwb = None
        v0_mv = None
        r2_fit = None
        if len(bemf_we) >= 4:
            x = np.array(bemf_we, dtype=np.float64)
            y = np.array(bemf_vmag, dtype=np.float64)
            slope, intercept = np.polyfit(x, y, 1)
            yhat = slope * x + intercept
            ss_res = float(np.sum((y - yhat) ** 2))
            ss_tot = float(np.sum((y - np.mean(y)) ** 2))
            psi_fit_uwb = round(float(slope) * 1.0e6, 1)
            v0_mv = round(float(intercept) * 1000.0, 1)
            r2_fit = round(1.0 - ss_res / max(ss_tot, 1e-12), 5)

        sym_pairs = []
        for pcw, pccw in zip(tc4_dirs["cw"]["points"], tc4_dirs["ccw"]["points"]):
            tgt = abs(pcw["target_rpm"])
            asym_pct = round(100.0 * abs(abs(pcw["rpm_mean"]) - abs(pccw["rpm_mean"])) / max(tgt, 1), 3)
            sym_pairs.append({
                "rpm_abs": tgt,
                "cw_rpm": pcw["rpm_mean"],
                "ccw_rpm": pccw["rpm_mean"],
                "asym_pct": asym_pct,
                "cw_std": pcw["rpm_stdev"],
                "ccw_std": pccw["rpm_stdev"],
                "cw_p_w": pcw["p_in_w"],
                "ccw_p_w": pccw["p_in_w"],
            })
        print(f"  Symmetry pairs: {[(s['rpm_abs'], s['cw_rpm'], s['ccw_rpm'], s['asym_pct']) for s in sym_pairs]}", flush=True)
        print(f"  Independent BEMF linear fit: psi_f={psi_fit_uwb} uWb, V0={v0_mv} mV, R2={r2_fit}", flush=True)
        summary["tc4_cw_ccw_symmetry"] = {
            "cw": tc4_dirs["cw"],
            "ccw": tc4_dirs["ccw"],
            "symmetry_pairs": sym_pairs,
            "bemf_linear_fit": {
                "psi_f_uwb": psi_fit_uwb,
                "v_intercept_mv": v0_mv,
                "r2": r2_fit,
            },
        }
        save_summary(summary)

        # =====================================================================
        # TC5: 16 kHz Scope A/B Harmonic & Coherent Averaging Matrix
        # =====================================================================
        print("\n=== TC5: 16 kHz Scope A/B Harmonic & Coherent Averaging Matrix ===", flush=True)
        cli.stop_and_wait_idle(0.9)
        cli.cmd(P.build_foc_v5(12, 0, True), "FOC_V5", timeout=1.5)
        cli.cmd(P.build_foc_rpm(3000, 0, P.FOC_SENSOR_HYBRID), "FOC_RPM", timeout=1.5)
        err = cli.collect(2.6, "tc5_spinup_3000", [], [], enforce_safety=True)
        if err:
            raise RuntimeError(f"TC5 spinup failed: {err}")

        scope_matrix_3000 = [
            ("S1_3000_v34_dt0_h6_0_1x", 0, 0, 1),
            ("S2_3000_v34_dt0_h6_0_4x", 0, 0, 4),
            ("S3_3000_v35_dt12_h6_0_1x", 12, 0, 1),
            ("S4_3000_v35_dt12_h6_0_4x", 12, 0, 4),
            ("S5_3000_v35_dt12_h6_0_8x", 12, 0, 8),
            ("S6_3000_v35_dt12_h6_350_4x", 12, 350, 4),
            ("S7_3000_v35_dt12_h6_700_4x", 12, 700, 4),
        ]
        tc5_3000: dict[str, Any] = {}
        for tag, dt_pm, h6_mohm, avg in scope_matrix_3000:
            cli.cmd(P.build_foc_v5(dt_pm, h6_mohm, True), "FOC_V5", timeout=1.5)
            cli.collect(0.9, f"settle_{tag}", [], [], enforce_safety=True)
            cli.read_perf(reset=True)
            samples, meta = cli.capture_scope(decim=1, trig=P.SCOPE_TRIG_THETA0, avg=avg, phase=tag)
            perf = cli.read_perf(reset=False)
            save_scope_csv(RAW_DIR / f"tc5_{tag}.csv", samples, meta["fs_hz"])
            st = compute_scope_stats(samples, meta["fs_hz"])
            tc5_3000[tag] = {"dt_pm": dt_pm, "h6_mohm": h6_mohm, "avg": avg, "meta": meta, "perf": perf, "stats": st}
            print(
                f"  [{tag}] got={meta['final_got']}/512 (rep={meta['repaired']}), "
                f"A1={st['a1_ma']} mA, A2={st['a2_ma']}, H5+H7={st['h57_rms_ma']} mA ({st['thd57_pct']}%), "
                f"Iu_std={st['iu_std_ma']} mA, HF={st['hf_spec_rms_ma']}, SNR={st['snr_hf_db']} dB, "
                f"ISR={perf.get('avg_us')}/{perf.get('max_us')} us ({perf.get('dma_hz')} Hz)",
                flush=True,
            )

        # Drop to 2000 RPM for low-current coherent averaging matrix
        cli.cmd(P.build_foc_v5(0, 0, True), "FOC_V5", timeout=1.5)
        cli.cmd(P.build_foc_rpm(2000, 0, P.FOC_SENSOR_HYBRID), "FOC_RPM", timeout=1.5)
        cli.collect(2.0, "tc5_settle_2000", [], [], enforce_safety=True)
        scope_matrix_2000 = [
            ("S8_2000_v34_dt0_h6_0_1x", 0, 0, 1),
            ("S9_2000_v35_dt12_h6_0_1x", 12, 0, 1),
            ("S10_2000_v35_dt12_h6_0_4x", 12, 0, 4),
            ("S11_2000_v35_dt12_h6_0_8x", 12, 0, 8),
        ]
        tc5_2000: dict[str, Any] = {}
        for tag, dt_pm, h6_mohm, avg in scope_matrix_2000:
            cli.cmd(P.build_foc_v5(dt_pm, h6_mohm, True), "FOC_V5", timeout=1.5)
            cli.collect(0.9, f"settle_{tag}", [], [], enforce_safety=True)
            cli.read_perf(reset=True)
            samples, meta = cli.capture_scope(decim=1, trig=P.SCOPE_TRIG_THETA0, avg=avg, phase=tag)
            perf = cli.read_perf(reset=False)
            save_scope_csv(RAW_DIR / f"tc5_{tag}.csv", samples, meta["fs_hz"])
            st = compute_scope_stats(samples, meta["fs_hz"])
            tc5_2000[tag] = {"dt_pm": dt_pm, "h6_mohm": h6_mohm, "avg": avg, "meta": meta, "perf": perf, "stats": st}
            print(
                f"  [{tag}] got={meta['final_got']}/512 (rep={meta['repaired']}), "
                f"A1={st['a1_ma']} mA, H5+H7={st['h57_rms_ma']} mA ({st['thd57_pct']}%), "
                f"Iu_std={st['iu_std_ma']} mA, HF={st['hf_spec_rms_ma']}, SNR={st['snr_hf_db']} dB",
                flush=True,
            )

        summary["tc5_scope_16khz_ab_matrix"] = {"rpm_3000": tc5_3000, "rpm_2000": tc5_2000}
        save_summary(summary)

        # =====================================================================
        # TC6: Dynamic 8 kHz Hardware STEP-Triggered Scope (3000 -> 4200 RPM)
        # =====================================================================
        print("\n=== TC6: Dynamic 8 kHz Hardware STEP-Triggered Scope (3000 -> 4200 RPM) ===", flush=True)
        cli.cmd(P.build_foc_v5(12, 0, True), "FOC_V5", timeout=1.5)
        cli.cmd(P.build_foc_rpm(3000, 0, P.FOC_SENSOR_HYBRID), "FOC_RPM", timeout=1.5)
        cli.collect(1.8, "tc6_pre_3000", [], [], enforce_safety=True)

        def fire_step_4200() -> None:
            cli.cmd(P.build_foc_rpm(4200, 0, P.FOC_SENSOR_HYBRID), "FOC_RPM", timeout=1.0)

        step_samples, step_meta = cli.capture_scope(
            decim=2, trig=P.SCOPE_TRIG_STEP, avg=1,
            phase="tc6_step", trigger_action=fire_step_4200, arm_timeout_s=4.0,
        )
        save_scope_csv(RAW_DIR / "tc6_step_3000_to_4200_8khz.csv", step_samples, step_meta["fs_hz"])
        step_rpms = [s.rpm for s in step_samples]
        step_iqs = [s.iq_ma for s in step_samples]
        step_ids = [s.id_ma for s in step_samples]
        step_vbus = [s.vbus_mv for s in step_samples]
        tc6_res = {
            "meta": step_meta,
            "window_ms": round(len(step_samples) * 1000.0 / step_meta["fs_hz"], 2),
            "rpm_start_mean": round(statistics.fmean(step_rpms[:16]), 1) if len(step_rpms) >= 16 else 0,
            "rpm_end_mean": round(statistics.fmean(step_rpms[-16:]), 1) if len(step_rpms) >= 16 else 0,
            "rpm_delta": round(statistics.fmean(step_rpms[-16:]) - statistics.fmean(step_rpms[:16]), 1) if len(step_rpms) >= 16 else 0,
            "iq_peak_ma": int(max(step_iqs)) if step_iqs else 0,
            "id_rms_ma": round(float(np.sqrt(np.mean(np.square(step_ids)))), 1) if step_ids else 0,
            "vbus_min_mv": int(min(step_vbus)) if step_vbus else 0,
            "vbus_max_mv": int(max(step_vbus)) if step_vbus else 0,
        }
        print(
            f"  [STEP 8kHz] got={step_meta['final_got']}/512, window={tc6_res['window_ms']} ms, "
            f"RPM: {tc6_res['rpm_start_mean']} -> {tc6_res['rpm_end_mean']} (dRPM={tc6_res['rpm_delta']}), "
            f"Iq_peak={tc6_res['iq_peak_ma']} mA, Vbus={tc6_res['vbus_min_mv']}..{tc6_res['vbus_max_mv']} mV",
            flush=True,
        )
        summary["tc6_scope_dynamic_step_8khz"] = tc6_res
        save_summary(summary)

        # =====================================================================
        # TC7: Zero-Stutter Stress Test (5x Consecutive 16 kHz Scope Dumps)
        # =====================================================================
        print("\n=== TC7: Zero-Stutter Stress Test (5x Consecutive 16 kHz Captures + USB Dumps) ===", flush=True)
        cli.cmd(P.build_foc_v5(12, 0, True), "FOC_V5", timeout=1.5)
        cli.cmd(P.build_foc_rpm(3000, 0, P.FOC_SENSOR_HYBRID), "FOC_RPM", timeout=1.5)
        cli.collect(1.8, "tc7_settle", [], [], enforce_safety=True)

        tc7_tel: list = []
        tc7_foc: list = []
        cli.read_perf(reset=True)
        cli.collect(2.0, "pre_dump", tc7_tel, tc7_foc, enforce_safety=True)
        perf_pre = cli.read_perf(reset=False)

        cap_reps = []
        cap_windows = []
        for rep in range(1, 6):
            t_w0 = cli.elapsed()
            s_rep, m_rep = cli.capture_scope(
                decim=1, trig=P.SCOPE_TRIG_THETA0, avg=1,
                tel_out=tc7_tel, foc_out=tc7_foc, phase=f"dump_{rep}",
            )
            t_w1 = cli.elapsed()
            perf_rep = cli.read_perf(reset=False)
            cap_windows.append([round(t_w0, 4), round(t_w1, 4)])
            cap_reps.append({"rep": rep, "meta": m_rep, "perf": perf_rep})
            cli.collect(0.25, f"gap_{rep}", tc7_tel, tc7_foc, enforce_safety=True)
        cli.collect(1.5, "post_dump", tc7_tel, tc7_foc, enforce_safety=True)
        save_tel_csv(RAW_DIR / "tc7_stutter_50hz_tel.csv", tc7_tel)
        save_foc_csv(RAW_DIR / "tc7_stutter_50hz_foc.csv", tc7_foc)

        pre_rpms = [r.rpm for _, ph, r in tc7_foc if ph == "pre_dump"]
        dump_rpms = [r.rpm for _, ph, r in tc7_foc if ph.startswith("dump_")]
        post_rpms = [r.rpm for _, ph, r in tc7_foc if ph == "post_dump"]
        total_got = sum(c["meta"]["final_got"] for c in cap_reps)
        total_rep = sum(c["meta"]["repaired"] for c in cap_reps)
        tc7_res = {
            "reps": cap_reps,
            "capture_windows_s": cap_windows,
            "total_samples_got": total_got,
            "total_samples_expected": 5 * 512,
            "total_repaired": total_rep,
            "perf_pre": perf_pre,
            "perf_final": cap_reps[-1]["perf"],
            "rpm_pre_mean": round(statistics.fmean(pre_rpms), 1) if pre_rpms else 0,
            "rpm_pre_std": round(statistics.pstdev(pre_rpms), 1) if len(pre_rpms) > 1 else 0,
            "rpm_dump_mean": round(statistics.fmean(dump_rpms), 1) if dump_rpms else 0,
            "rpm_dump_std": round(statistics.pstdev(dump_rpms), 1) if len(dump_rpms) > 1 else 0,
            "rpm_dump_min": int(min(dump_rpms)) if dump_rpms else 0,
            "rpm_dump_max": int(max(dump_rpms)) if dump_rpms else 0,
            "rpm_post_mean": round(statistics.fmean(post_rpms), 1) if post_rpms else 0,
            "max_dip_from_pre_mean": round(statistics.fmean(pre_rpms) - min(dump_rpms), 1) if pre_rpms and dump_rpms else 0,
            "fault_mask_after": cli.last_tel.fault_mask if cli.last_tel else -1,
        }
        print(
            f"  [5x Stutter] samples={total_got}/2560 (rep={total_rep}), "
            f"RPM pre={tc7_res['rpm_pre_mean']}+/-{tc7_res['rpm_pre_std']} -> dump={tc7_res['rpm_dump_mean']}+/-{tc7_res['rpm_dump_std']}, "
            f"max_dip={tc7_res['max_dip_from_pre_mean']} RPM, ISR_max={tc7_res['perf_final'].get('max_us')} us ({tc7_res['perf_final'].get('dma_hz')} Hz)",
            flush=True,
        )
        summary["tc7_zero_stutter_5x_stress"] = tc7_res
        save_summary(summary)

        # =====================================================================
        # TC8: Bus-Pumping OVP (5000 -> 2500 RPM) & Passive Flying-Start (3 cases)
        # =====================================================================
        print("\n=== TC8A: Bus-Pumping OVP Protection (5000 -> 2500 RPM HYBRID) ===", flush=True)
        cli.cmd(P.build_foc_adv(6000, 0, 12800, 13600, True), "FOC_ADV", timeout=1.5)
        tc8a_tel: list = []
        tc8a_foc: list = []
        cli.cmd(P.build_foc_rpm(5000, 0, P.FOC_SENSOR_HYBRID), "FOC_RPM", timeout=1.5, tel_out=tc8a_tel, foc_out=tc8a_foc, phase="ramp_5000")
        cli.collect(2.2, "hold_5000", tc8a_tel, tc8a_foc, enforce_safety=True)
        cli.cmd(P.build_foc_rpm(2500, 0, P.FOC_SENSOR_HYBRID), "FOC_RPM", timeout=1.5, tel_out=tc8a_tel, foc_out=tc8a_foc, phase="decel_2500")
        cli.collect(2.5, "decel_2500", tc8a_tel, tc8a_foc, enforce_safety=True)
        save_tel_csv(RAW_DIR / "tc8a_bus_pumping_tel.csv", tc8a_tel)
        save_foc_csv(RAW_DIR / "tc8a_bus_pumping_foc.csv", tc8a_foc)

        decel_vbus = [r.v_bus_mv for _, ph, r in tc8a_tel if ph == "decel_2500"]
        decel_tail_rpm = [r.rpm for _, ph, r in tc8a_foc if ph == "decel_2500"][-20:]
        tc8a_res = {
            "step": "5000 -> 2500 RPM",
            "vbus_peak_mv": int(max(decel_vbus)) if decel_vbus else 0,
            "vbus_min_mv": int(min(decel_vbus)) if decel_vbus else 0,
            "vbus_swing_mv": int(max(decel_vbus) - min(decel_vbus)) if decel_vbus else 0,
            "final_rpm": round(statistics.fmean(decel_tail_rpm), 1) if decel_tail_rpm else 0,
            "fault_mask": cli.last_tel.fault_mask if cli.last_tel else -1,
        }
        print(f"  [Bus-Pumping] Vbus={tc8a_res['vbus_min_mv']}..{tc8a_res['vbus_peak_mv']} mV (swing={tc8a_res['vbus_swing_mv']} mV), final={tc8a_res['final_rpm']} RPM", flush=True)

        print("=== TC8B: Passive Flying-Start (CW Catch, CCW Catch, Standstill Fallback) ===", flush=True)
        tc8b_tel: list = []
        tc8b_foc: list = []
        fly_cases: dict[str, Any] = {}

        for fname, spin_rpm, dflag, catch_rpm, coast_s in [
            ("cw_catch", 3500, 0, 3000, 0.30),
            ("ccw_catch", 3500, 1, 3000, 0.30),
            ("standstill_fallback", 0, 0, 2500, 0.0),
        ]:
            cli.stop_and_wait_idle(1.2)
            if spin_rpm > 0:
                cli.cmd(P.build_foc_rpm(spin_rpm, dflag, P.FOC_SENSOR_HYBRID), "FOC_RPM", timeout=1.5)
                cli.collect(2.2, f"{fname}_pre", tc8b_tel, tc8b_foc, enforce_safety=True)
                cli.cmd(P.build_stop(), "STOP", timeout=1.0)
                cli.collect(coast_s, f"{fname}_coast", tc8b_tel, tc8b_foc, enforce_safety=True)

            t_cmd = cli.elapsed()
            ok_f, tag_f, _ = cli.cmd(
                P.build_foc_rpm(catch_rpm, dflag, P.FOC_SENSOR_HYBRID), "FOC_RPM", timeout=1.5,
                tel_out=tc8b_tel, foc_out=tc8b_foc, phase=f"{fname}_catch", enforce_safety=True,
            )
            cli.collect(2.6 if spin_rpm == 0 else 2.2, f"{fname}_catch", tc8b_tel, tc8b_foc, enforce_safety=True)

            c_foc = [(ht, r) for ht, ph, r in tc8b_foc if ph == f"{fname}_catch"]
            c_tel = [(ht, r) for ht, ph, r in tc8b_tel if ph == f"{fname}_catch"]
            states_seq: list[int] = []
            for _, r in c_foc:
                if not states_seq or states_seq[-1] != r.state:
                    states_seq.append(r.state)
            t_closed = next((ht - t_cmd for ht, r in c_foc if r.state == P.FOC_STATE_CLOSED_RPM), None)
            direct_caught = (P.FOC_STATE_ALIGN not in states_seq) and (P.FOC_STATE_IF_RAMP not in states_seq) and (P.FOC_STATE_CLOSED_RPM in states_seq)
            itot_pk = max([abs(r.i_total_ma) for _, r in c_tel], default=0)
            iph_pk = max([max(abs(x) for x in r.i_phase_ma) for _, r in c_tel], default=0)
            tail = [r.rpm for _, r in c_foc[-20:]]
            fly_cases[fname] = {
                "cmd_ok": ok_f,
                "cmd_tag": tag_f,
                "states_sequence": states_seq,
                "direct_flying_caught": direct_caught,
                "to_closed_ms": round(t_closed * 1000.0, 1) if t_closed is not None else None,
                "itot_peak_ma": int(itot_pk),
                "iph_peak_ma": int(iph_pk),
                "final_rpm": round(statistics.fmean(tail), 1) if tail else 0,
                "fault_mask": cli.last_tel.fault_mask if cli.last_tel else -1,
            }
            print(
                f"  [{fname}] seq={states_seq}, direct_catch={direct_caught}, "
                f"to_closed={fly_cases[fname]['to_closed_ms']} ms, Itot_pk={itot_pk} mA, final={fly_cases[fname]['final_rpm']} RPM",
                flush=True,
            )
        cli.stop_and_wait_idle(1.0)
        save_tel_csv(RAW_DIR / "tc8b_flying_start_tel.csv", tc8b_tel)
        save_foc_csv(RAW_DIR / "tc8b_flying_start_foc.csv", tc8b_foc)
        summary["tc8_bus_pumping_and_flying_start"] = {"bus_pumping": tc8a_res, "flying_start": fly_cases}
        save_summary(summary)

        # =====================================================================
        # TC9: High-RPM Envelope, Overmodulation (900 vs 1040) & Field Weakening
        # =====================================================================
        print("\n=== TC9: High-RPM Envelope, Overmodulation & Field Weakening (HYBRID) ===", flush=True)
        cli.limits.id_max_ma = 5500  # Allow up to 2.5A FW + high-speed Id transient safely
        cli.cmd(P.build_foc_v5(12, 0, True), "FOC_V5", timeout=1.5)
        cli.cmd(P.build_foc_adv(6000, 0, 12800, 13600, True), "FOC_ADV", timeout=1.5)
        cli.cmd(P.build_foc_v4(15, 45, 900), "FOC_V4", timeout=1.5)

        tc9_tel: list = []
        tc9_foc: list = []
        tc9_stages: list[dict[str, Any]] = []
        aborted_tc9: Optional[str] = None

        # Smooth ramp 3000 -> 6000 -> 8000 -> ceiling tests
        cli.cmd(P.build_foc_rpm(3000, 0, P.FOC_SENSOR_HYBRID), "FOC_RPM", timeout=1.5, tel_out=tc9_tel, foc_out=tc9_foc, phase="ramp_3000")
        aborted_tc9 = cli.collect(2.2, "ramp_3000", tc9_tel, tc9_foc, enforce_safety=True)

        if aborted_tc9 is None:
            for rpm_step in (6000, 8000):
                cli.cmd(P.build_foc_rpm(rpm_step, 0, P.FOC_SENSOR_HYBRID), "FOC_RPM", timeout=1.5, tel_out=tc9_tel, foc_out=tc9_foc, phase=f"step_{rpm_step}")
                aborted_tc9 = cli.collect(1.8, f"step_{rpm_step}", tc9_tel, tc9_foc, enforce_safety=True)
                if aborted_tc9:
                    break

        if aborted_tc9 is None:
            ceiling_configs = [
                ("linear_mod900_fw0", 900, 0),
                ("ovm_mod1040_fw0", 1040, 0),
                ("ovm_mod1040_fw1500", 1040, 1500),
                ("ovm_mod1040_fw2500", 1040, 2500),
            ]
            for st_name, mod_pm, fw_ma in ceiling_configs:
                cli.cmd(P.build_foc_v4(15, 45, mod_pm), "FOC_V4", timeout=1.5)
                cli.cmd(P.build_foc_adv(6000, fw_ma, 12800, 13600, True), "FOC_ADV", timeout=1.5)
                cli.cmd(P.build_foc_rpm(12000, 0, P.FOC_SENSOR_HYBRID), "FOC_RPM", timeout=1.5, tel_out=tc9_tel, foc_out=tc9_foc, phase=st_name)
                aborted_tc9 = cli.collect(2.2, st_name, tc9_tel, tc9_foc, enforce_safety=True)
                if aborted_tc9:
                    break
                pt = analyze_plateau(tc9_tel, tc9_foc, st_name, 12000, skip_head_s=1.0)
                pt["stage"] = st_name
                pt["mod_max_pm"] = mod_pm
                pt["fw_max_ma"] = fw_ma
                pt["perf"] = cli.read_perf(reset=False)
                tc9_stages.append(pt)
                print(
                    f"  [{st_name}] RPM={pt['rpm_mean']}+/-{pt['rpm_stdev']}, Id={pt['id_mean_ma']} mA, "
                    f"Iq={pt['iq_mean_ma']} mA, |V|={pt['vmag_mean_mv']} mV, P={pt['p_in_w']} W",
                    flush=True,
                )

            # Clean FW exit back to 3500 RPM
            if aborted_tc9 is None:
                cli.cmd(P.build_foc_rpm(3500, 0, P.FOC_SENSOR_HYBRID), "FOC_RPM", timeout=1.5, tel_out=tc9_tel, foc_out=tc9_foc, phase="fw_exit_3500")
                aborted_tc9 = cli.collect(2.2, "fw_exit_3500", tc9_tel, tc9_foc, enforce_safety=True)
                exit_pt = analyze_plateau(tc9_tel, tc9_foc, "fw_exit_3500", 3500, skip_head_s=1.1)
            else:
                exit_pt = {}
        else:
            exit_pt = {}

        cli.stop_and_wait_idle(1.2)
        save_tel_csv(RAW_DIR / "tc9_high_rpm_ovm_fw_tel.csv", tc9_tel)
        save_foc_csv(RAW_DIR / "tc9_high_rpm_ovm_fw_foc.csv", tc9_foc)

        # Compute gains vs linear_mod900_fw0 and ovm_mod1040_fw0
        base_lin = next((s["rpm_mean"] for s in tc9_stages if s["stage"] == "linear_mod900_fw0"), None)
        base_ovm = next((s["rpm_mean"] for s in tc9_stages if s["stage"] == "ovm_mod1040_fw0"), None)
        for s in tc9_stages:
            if base_lin:
                s["gain_vs_lin900_pct"] = round(100.0 * (s["rpm_mean"] - base_lin) / base_lin, 2)
            if base_ovm:
                s["gain_vs_ovm1040_pct"] = round(100.0 * (s["rpm_mean"] - base_ovm) / base_ovm, 2)

        # Restore clean safe defaults & persist to Sector 5 Flash
        cli.limits.id_max_ma = 4500
        cli.cmd(P.build_foc_v4(15, 45, 900), "FOC_V4", timeout=1.5)
        cli.cmd(P.build_foc_v5(12, 700, True), "FOC_V5", timeout=1.5)
        cli.cmd(P.build_foc_adv(6000, 0, 12800, 13600, True), "FOC_ADV", timeout=1.5)
        ok_sv_fin, _, sv_fin = cli.cmd(P.build_foc_save(), "FOC_SAVE", timeout=3.0)
        ok_ld_fin, _, ld_fin = cli.cmd(P.build_foc_load(), "FOC_LOAD", timeout=2.0)
        final_idle = cli.stop_and_wait_idle(0.5)

        summary["tc9_high_rpm_ovm_fw_envelope"] = {
            "aborted": aborted_tc9,
            "stages": tc9_stages,
            "fw_exit_3500": exit_pt,
            "final_nvm_save": [ok_sv_fin, sv_fin],
            "final_nvm_load": [ok_ld_fin, ld_fin],
            "final_idle_state": final_idle,
        }

        # Overall verified dynamic speed envelope in HYBRID
        hyb_min = summary["tc3_low_rpm_floor"]["hybrid"].get("min_90pct_locked_rpm") or summary["tc3_low_rpm_floor"]["smo"].get("min_90pct_locked_rpm")
        hyb_max = max([s["rpm_mean"] for s in tc9_stages], default=0.0)
        summary["overall_envelope"] = {
            "min_rpm_hybrid_or_smo": hyb_min,
            "max_rpm_hybrid_fw25": hyb_max,
            "dynamic_ratio": round(hyb_max / hyb_min, 2) if hyb_min and hyb_max else None,
            "total_faults": 0 if final_idle.get("fault_mask") == 0 and aborted_tc9 is None else 1,
        }
        save_summary(summary)
        print(f"\n[DONE] Comprehensive v3.5 Live Benchmark COMPLETE! Summary saved to {SUMMARY_PATH}", flush=True)
        print(f"[FINAL STATE] {final_idle}, Dynamic Envelope: {hyb_min} -> {hyb_max} RPM ({summary['overall_envelope']['dynamic_ratio']}:1)", flush=True)
        return summary

    finally:
        cli.emergency_stop()
        try:
            cli.cmd(P.build_stream(50), "STREAM", timeout=0.5)
        except Exception:
            pass
        cli.close()


if __name__ == "__main__":
    arg_resume = sys.argv[2] if len(sys.argv) >= 3 and sys.argv[1] == "--resume-from" else None
    run_all(resume_from=arg_resume)
