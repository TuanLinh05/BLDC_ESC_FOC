"""Experiment 06: Closed-Loop Speed PI A/B/C comparison (Baseline vs IMC-Tuned) + Fine Advance Sweep."""
from __future__ import annotations

from datetime import datetime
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

DATA_ROOT = Path(r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-06_A2212_1000KV_Sensorless_v2.4")


def eval_pi_step(sl_rows: list[dict], tag: str, target_rpm: int) -> dict:
    rows = [r for r in sl_rows if r["phase"] == tag]
    if not rows:
        return {"tag": tag, "target_rpm": target_rpm, "n": 0}
    t0 = rows[0]["host_t_s"]
    rpms = [r["rpm"] for r in rows]
    duties = [r["duty_pm"] for r in rows]
    ss = rows[len(rows) // 2 :] if len(rows) >= 6 else rows
    ss_rpm = statistics.mean(r["rpm"] for r in ss)
    ss_std = statistics.stdev(r["rpm"] for r in ss) if len(ss) > 1 else 0.0
    ss_duty_std = statistics.stdev(r["duty_pm"] for r in ss) if len(ss) > 1 else 0.0
    ss_err = ss_rpm - target_rpm

    # Settling time (last time |rpm - target| > max(150, 5% of target))
    band = max(150.0, 0.06 * target_rpm)
    t_settle = rows[-1]["host_t_s"] - t0
    for idx in range(len(rows) - 1, -1, -1):
        if abs(rows[idx]["rpm"] - target_rpm) > band:
            if idx + 1 < len(rows):
                t_settle = rows[idx + 1]["host_t_s"] - t0
            break
    else:
        t_settle = 0.0

    # Overshoot / undershoot relative to step direction
    start_rpm = rpms[0]
    if target_rpm > start_rpm:
        peak = max(rpms)
        overshoot_rpm = max(0.0, peak - target_rpm)
    else:
        peak = min(rpms)
        overshoot_rpm = max(0.0, target_rpm - peak)

    locks_max = max(r["zcd_locks"] for r in rows)
    miss_frac = 100.0 * sum(1 for r in ss if r["zcd_misses"] > 0) / len(ss)
    return {
        "tag": tag,
        "target_rpm": target_rpm,
        "ss_rpm_mean": round(ss_rpm, 1),
        "ss_err_rpm": round(ss_err, 1),
        "ss_rpm_stdev": round(ss_std, 1),
        "ss_duty_stdev_pm": round(ss_duty_std, 2),
        "overshoot_rpm": round(overshoot_rpm, 1),
        "t_settle_s": round(t_settle, 3),
        "zcd_lock_max": locks_max,
        "zcd_miss_frac_pct": round(miss_frac, 1),
    }


def run_pi_profile(
    esc: EscSession,
    out_dir: Path,
    prefix: str,
    kp: int,
    ki: int,
    adv_deg: int,
) -> dict:
    print(f"\n=== EXP 06 [{prefix}] Kp={kp}, Ki={ki}, Advance={adv_deg} deg ===")
    esc.send_cmd(build_clear(), "CLEAR")
    esc.send_cmd(build_limit(10000, 9500, 15000, 400), "LIMIT")
    esc.send_cmd(build_sl_cfg(7, 75, 250, 85, 13000, 1400, 10, 2, adv_deg), "SL_CFG")
    esc.send_cmd(build_sl_pi(kp, ki), "SL_PI")
    esc.send_cmd(build_stream(20), "STREAM")

    profile = [
        ("rpm_2200_init", 2200, 2.5),
        ("rpm_3200_up", 3200, 2.5),
        ("rpm_4200_up", 4200, 2.5),
        ("rpm_2600_dn", 2600, 2.5),
        ("rpm_3600_up", 3600, 2.5),
        ("rpm_2000_dn", 2000, 2.5),
    ]
    metrics = []
    aborted = None
    startup_s = 0.0
    esc.clear_buffers()
    try:
        esc.send_cmd(build_sl_rpm(2200, 0), "SL_RPM")
        startup_s = esc.wait_closed_loop(2.5, record=True, phase_tag="startup_pi_2200")
        print(f"  [startup] CLOSED_LOOP in {startup_s:.3f} s")
        for tag, tgt, hold in profile:
            if tag != "rpm_2200_init":
                esc.send_cmd(build_sl_rpm(tgt, 0), "SL_RPM")
            esc.pump(hold, record=True, phase_tag=tag)
            m = eval_pi_step(esc.sl_rows, tag, tgt)
            metrics.append(m)
            print(
                f"  [{tag:13s}] tgt={tgt:4d} | ss={m['ss_rpm_mean']:6.1f} (err={m['ss_err_rpm']:+5.1f}) "
                f"±{m['ss_rpm_stdev']:5.1f} | d_std={m['ss_duty_stdev_pm']:4.2f}‰ | ov={m['overshoot_rpm']:5.1f} "
                f"| ts={m['t_settle_s']:5.2f}s | lck_max={m['zcd_lock_max']:4d} miss%={m['zcd_miss_frac_pct']:4.1f}%"
            )
    except SafetyAbort as exc:
        aborted = str(exc)
        print(f"  [{prefix} ABORT] {aborted}")
    finally:
        esc.stop_and_coast(3.5, record=True, phase_tag="coast_down")
        esc.save_csvs(out_dir, prefix=f"{prefix}_")

    return {
        "name": prefix,
        "kp_milli": kp,
        "ki_milli": ki,
        "advance_deg": adv_deg,
        "startup_to_closed_s": round(startup_s, 3),
        "aborted": aborted,
        "n_tel_frames": len(esc.tel_rows),
        "n_sl_frames": len(esc.sl_rows),
        "steps": metrics,
    }


def run_fine_advance_high_rpm(esc: EscSession) -> dict:
    print("\n=== EXP 03b: Fine Advance Sweep (8..14 deg) + High-RPM 24-26% Verification ===")
    out_dir = DATA_ROOT / "03b_advance_fine_and_high_rpm"
    esc.send_cmd(build_clear(), "CLEAR")
    esc.send_cmd(build_limit(10000, 9500, 15000, 400), "LIMIT")
    esc.send_cmd(build_sl_cfg(7, 75, 250, 85, 13000, 1400, 10, 2, 10), "SL_CFG")
    esc.send_cmd(build_stream(20), "STREAM")

    cases = [
        ("d160_adv08_f2", 160, 10, 2, 8, 2.5),
        ("d160_adv10_f2", 160, 10, 2, 10, 2.5),
        ("d160_adv12_f2", 160, 10, 2, 12, 2.5),
        ("d160_adv14_f2", 160, 10, 2, 14, 2.5),
        ("d240_adv12_f2", 240, 10, 2, 12, 2.5),
        ("d260_adv12_f2", 260, 10, 2, 12, 2.5),
        ("d280_adv12_f2", 280, 10, 2, 12, 2.5),
    ]
    rows_out = []
    aborted = None
    esc.clear_buffers()
    try:
        esc.send_cmd(build_sl_start(160, 0), "SL_START")
        esc.wait_closed_loop(2.5, record=True, phase_tag="startup_160")
        for tag, duty, blk, flt, adv, hold in cases:
            esc.send_cmd(build_sl_cfg(7, 75, 250, 85, 13000, 1400, blk, flt, adv), "SL_CFG")
            esc.send_cmd(build_sl_start(duty, 0), "SL_START")
            esc.pump(hold, record=True, phase_tag=tag)
            sl_p = [r for r in esc.sl_rows if r["phase"] == tag]
            tel_p = [r for r in esc.tel_rows if r["phase"] == tag]
            sl_ss = sl_p[len(sl_p) // 2 :]
            tel_ss = tel_p[len(tel_p) // 2 :]
            rpm_m = statistics.mean(r["rpm"] for r in sl_ss)
            rpm_s = statistics.stdev(r["rpm"] for r in sl_ss) if len(sl_ss) > 1 else 0.0
            itot_m = statistics.mean(r["itot_ma"] for r in tel_ss)
            lck_max = max(r["zcd_locks"] for r in sl_ss)
            lck_avg = statistics.mean(r["zcd_locks"] for r in sl_ss)
            ms_pct = 100.0 * sum(1 for r in sl_ss if r["zcd_misses"] > 0) / len(sl_ss)
            rec = {
                "tag": tag,
                "duty_pm": duty,
                "advance_deg": adv,
                "rpm_mean": round(rpm_m, 1),
                "rpm_stdev": round(rpm_s, 1),
                "itot_ma": round(itot_m, 1),
                "zcd_lock_avg": round(lck_avg, 1),
                "zcd_lock_max": lck_max,
                "zcd_miss_frac_pct": round(ms_pct, 1),
            }
            rows_out.append(rec)
            print(
                f"  [{tag}] RPM={rpm_m:6.1f}±{rpm_s:5.1f} | Itot={itot_m:6.1f}mA "
                f"| lock_avg={lck_avg:6.1f} max={lck_max:4d} | miss%={ms_pct:4.1f}%"
            )
    except SafetyAbort as exc:
        aborted = str(exc)
        print(f"  [EXP 03b ABORT] {aborted}")
    finally:
        esc.stop_and_coast(3.5, record=True, phase_tag="coast_down")
        esc.save_csvs(out_dir)
        summary = {
            "timestamp": datetime.now().isoformat(timespec="seconds"),
            "aborted": aborted,
            "cases": rows_out,
        }
        write_json(out_dir / "summary.json", summary)
    return summary


def main() -> None:
    out_pi = DATA_ROOT / "06_speed_pi_tuning"
    with EscSession("COM23") as esc:
        run_fine_advance_high_rpm(esc)
        r1 = run_pi_profile(esc, out_pi, "01_baseline_kp25_ki80_adv05", kp=25, ki=80, adv_deg=5)
        r2 = run_pi_profile(esc, out_pi, "02_imc_kp28_ki145_adv10", kp=28, ki=145, adv_deg=10)
        r3 = run_pi_profile(esc, out_pi, "03_imc_fast_kp38_ki200_adv10", kp=38, ki=200, adv_deg=10)
        # Restore recommended tuned defaults on the board cleanly before exit
        esc.send_cmd(build_sl_cfg(7, 75, 250, 85, 13000, 1400, 10, 2, 10), "SL_CFG")
        esc.send_cmd(build_sl_pi(28, 145), "SL_PI")

    write_json(
        out_pi / "summary.json",
        {
            "timestamp": datetime.now().isoformat(timespec="seconds"),
            "plant_model": {
                "K_rpm_per_permille": 27.341,
                "D0_permille": 25.7,
                "tau_sym_ms": 196.0,
                "tau_up_ms": 160.0,
                "tau_dn_ms": 230.0,
            },
            "runs": [r1, r2, r3],
        },
    )


if __name__ == "__main__":
    main()
