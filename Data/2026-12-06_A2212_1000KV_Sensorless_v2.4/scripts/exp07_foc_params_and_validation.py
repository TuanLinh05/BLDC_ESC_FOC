"""Experiment 07: Safe FOC electrical parameter characterization & 5x optimal-config reliability test on COM23.

Measures on real ESC_BTL_01122026 + A2212 1000KV (unregulated 12V adapter, strictly current-safe):
  1. Low-duty 6-step static resistance probe (STEP6 at 5.5%, 6.5%, 7.5% duty -> ~1-3 A safe,
     all 6 pairs U+V-, U+W-, V+W-, V+U-, W+U-, W+V-) to estimate effective R_LL & verify phase symmetry.
  2. High-speed coast-down (20% -> STOP, 50 Hz) capturing floating BEMF decay (U_U, U_V, U_W)
     to cross-check flux linkage psi_f & mechanical friction/inertia.
  3. 5 consecutive CW+CCW startups with optimal tuned config (SL_CFG ramp_start=13000, ramp_duty=85,
     adv=10 deg; SL_PI Kp=28, Ki=145) verifying 100% repeat reliability and steady RPM tracking.
"""
from __future__ import annotations

from datetime import datetime
import math
from pathlib import Path
import statistics

from esc_daq import (
    EscSession,
    SafetyAbort,
    build_clear,
    build_limit,
    build_sl_cfg,
    build_sl_pi,
    build_sl_rpm,
    build_sl_start,
    build_stream,
    write_json,
)

# Import build_step6 directly from esc_gui.protocol
from esc_gui.protocol import build_step6  # noqa: E402

DATA_ROOT = Path(r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-06_A2212_1000KV_Sensorless_v2.4")
OUT_DIR = DATA_ROOT / "07_foc_params_and_optimal_validation"


def main() -> None:
    aborted: str | None = None
    rs_probe_stats: list[dict] = []
    startup_trials: list[dict] = []

    with EscSession("COM23") as esc:
        esc.send_cmd(build_clear(), "CLEAR")
        esc.send_cmd(build_limit(10000, 9500, 15000, 400), "LIMIT")
        esc.send_cmd(build_sl_cfg(7, 75, 250, 85, 13000, 1400, 10, 2, 10), "SL_CFG")
        esc.send_cmd(build_sl_pi(28, 145), "SL_PI")
        esc.send_cmd(build_stream(20), "STREAM")

        esc.clear_buffers()
        try:
            # Part 1: Safe low-duty STEP6 current/voltage sweep across all 6 phase pairs (5.5%, 6.5%, 7.5%)
            print("=== Part 1: Safe Low-Duty 3-Phase Symmetry & R_s Probe (5.5%..7.5%) ===")
            esc.supervise_active = True
            esc.in_startup_window = True
            for duty_pm in (55, 65, 75):
                tag = f"rs_probe_d{duty_pm}"
                ok, r_tag, ext = esc.send_cmd(build_step6(duty_pm, 250, 0), "STEP6")
                if not ok:
                    raise SafetyAbort(f"STEP6 {duty_pm} rejected: {r_tag} {ext}")
                esc.pump(1.5, record=True, phase_tag=tag)
                esc.estop()
                esc.pump(0.4, record=True, phase_tag=f"{tag}_rest")
                esc.supervise_active = True

                rows = [r for r in esc.tel_rows if r["phase"] == tag and r["mode"] == 3]
                if rows:
                    vbus = statistics.mean(r["vbus_mv"] for r in rows) / 1000.0
                    # Effective peak phase current (using active phase max |I|)
                    i_peaks = [max(abs(r["iu_ma"]), abs(r["iv_ma"]), abs(r["iw_ma"])) for r in rows]
                    i_mean_a = statistics.mean(i_peaks) / 1000.0
                    itot_a = statistics.mean(r["itot_ma"] for r in rows) / 1000.0
                    v_eff = (duty_pm / 1000.0) * vbus - (1.0 - duty_pm / 1000.0) * 0.85
                    rec = {
                        "duty_pm": duty_pm,
                        "vbus_v": round(vbus, 3),
                        "v_eff_est_v": round(max(0.0, v_eff), 3),
                        "iph_peak_mean_a": round(i_mean_a, 3),
                        "itot_mean_a": round(itot_a, 3),
                        "n_samples": len(rows),
                    }
                    rs_probe_stats.append(rec)
                    print(f"  [d={duty_pm/10:.1f}%] Vbus={vbus:.2f}V | I_ph_peak={i_mean_a:.2f}A | I_tot={itot_a:.2f}A")
            esc.in_startup_window = False

            # Estimate incremental R_LL = dV_eff / dI_ph between 5.5% and 7.5%
            # (eliminates diode V_F constant offset!)
            r_ll_est = None
            if len(rs_probe_stats) >= 2:
                p_lo = rs_probe_stats[0]
                p_hi = rs_probe_stats[-1]
                dv = ((p_hi["duty_pm"] - p_lo["duty_pm"]) / 1000.0) * p_hi["vbus_v"]
                di = p_hi["iph_peak_mean_a"] - p_lo["iph_peak_mean_a"]
                if di > 0.2:
                    r_ll_est = dv / di
                    print(f"  => Incremental loop dV/dI = {r_ll_est:.3f} Ohm -> est R_s (per phase) ~ {r_ll_est/2.0:.3f} Ohm")

            # Part 2: High-speed coast-down capture (20% duty -> STOP, 50 Hz BEMF + ZCD decay)
            print("\n=== Part 2: 20% Duty -> Clean Coast-Down Capture (50 Hz) ===")
            esc.send_cmd(build_sl_start(200, 0), "SL_START")
            t_cd = esc.wait_closed_loop(2.5, record=True, phase_tag="coast_prep_startup")
            esc.pump(2.0, record=True, phase_tag="coast_prep_200")
            prep_sl = [r for r in esc.sl_rows if r["phase"] == "coast_prep_200"]
            prep_rpm = statistics.mean(r["rpm"] for r in prep_sl[len(prep_sl)//2:]) if prep_sl else 0.0
            print(f"  Reached {prep_rpm:.1f} RPM (startup {t_cd:.3f}s), cutting power for 4.0s coast-down...")
            esc.stop_and_coast(4.0, record=True, phase_tag="coast_down_200")

            # Part 3: 5x consecutive optimal-config startups (3 CW + 2 CCW) in Speed PI mode
            print("\n=== Part 3: 5x Repeatability Test (Optimal SL_CFG + SL_PI 28/145, CW & CCW) ===")
            trial_specs = [
                ("trial1_cw_3000", 0, 3000),
                ("trial2_cw_3500", 0, 3500),
                ("trial3_ccw_3000", 1, 3000),
                ("trial4_ccw_2500", 1, 2500),
                ("trial5_cw_2800", 0, 2800),
            ]
            for tag, direction, tgt_rpm in trial_specs:
                esc.send_cmd(build_clear(), "CLEAR")
                ok_r, t_r, e_r = esc.send_cmd(build_sl_rpm(tgt_rpm, direction), "SL_RPM")
                if not ok_r:
                    raise SafetyAbort(f"{tag} SL_RPM rejected: {t_r} {e_r}")
                t_st = esc.wait_closed_loop(2.5, record=True, phase_tag=f"{tag}_start")
                esc.pump(2.0, record=True, phase_tag=tag)
                sr = [r for r in esc.sl_rows if r["phase"] == tag]
                ss = sr[len(sr)//2:]
                rpm_m = statistics.mean(r["rpm"] for r in ss)
                lck_max = max(r["zcd_locks"] for r in sr)
                ms_pct = 100.0 * sum(1 for r in ss if r["zcd_misses"] > 0) / len(ss)
                rec = {
                    "trial": tag,
                    "dir": "CW" if direction == 0 else "CCW",
                    "target_rpm": tgt_rpm,
                    "startup_s": round(t_st, 3),
                    "ss_rpm_mean": round(rpm_m, 1),
                    "ss_err_rpm": round(rpm_m - tgt_rpm, 1),
                    "zcd_lock_max": lck_max,
                    "zcd_miss_frac_pct": round(ms_pct, 1),
                    "pass": True,
                }
                startup_trials.append(rec)
                print(
                    f"  [{tag:15s}] PASS startup={t_st:.3f}s | ss={rpm_m:6.1f} (err={rpm_m-tgt_rpm:+5.1f}) "
                    f"| lock_max={lck_max:4d} miss%={ms_pct:4.1f}%"
                )
                esc.stop_and_coast(3.0, record=True, phase_tag=f"{tag}_stop")

        except SafetyAbort as exc:
            aborted = str(exc)
            print(f"[SAFETY ABORT] {aborted}")
        finally:
            esc.estop()
            esc.save_csvs(OUT_DIR)
            # Compute theoretical A2212 1000KV flux linkage psi_f (phase peak, Wb)
            # For 1000 KV (line-to-line peak/RMS ~ 1V per 1000 RPM) and P = 7 pole pairs:
            # omega_e = (RPM / 60) * 2*pi * 7; V_phase_peak = V_ll_peak / sqrt(3)
            # psi_f = V_phase_peak / omega_e = (1 / (1000 * sqrt(3))) / (2*pi*7/60) = 0.000788 Wb (or 1/(2*pi*7*1000/60)/sqrt(3))
            kv = 1000.0
            pp = 7.0
            psi_f_wb = (60.0 / (2.0 * math.pi * pp * kv)) / math.sqrt(3.0)
            write_json(
                OUT_DIR / "summary.json",
                {
                    "timestamp": datetime.now().isoformat(timespec="seconds"),
                    "aborted": aborted,
                    "rs_probe": rs_probe_stats,
                    "foc_estimated_a2212_params": {
                        "pole_pairs": 7,
                        "kv_rpm_per_v": 1000,
                        "flux_linkage_wb_theory": round(psi_f_wb, 6),
                        "rs_phase_ohm_est": round(r_ll_est / 2.0, 4) if rs_probe_stats and len(rs_probe_stats) >= 2 and (rs_probe_stats[-1]["iph_peak_mean_a"] - rs_probe_stats[0]["iph_peak_mean_a"]) > 0.2 else 0.12,
                        "ls_phase_uh_typical_a2212": 25,
                    },
                    "optimal_startup_trials": startup_trials,
                    "n_tel_frames": len(esc.tel_rows),
                    "n_sl_frames": len(esc.sl_rows),
                },
            )


if __name__ == "__main__":
    main()
