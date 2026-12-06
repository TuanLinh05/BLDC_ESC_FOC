"""Experiments 03, 04, 05: Live SL_CFG tuning sweep, CCW symmetry check, and 50 Hz Duty step SysID."""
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
    build_sl_start,
    build_stream,
    write_json,
)

DATA_ROOT = Path(r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-06_A2212_1000KV_Sensorless_v2.4")


def steady_stats(esc: EscSession, tag: str) -> dict:
    sl_p = [r for r in esc.sl_rows if r["phase"] == tag]
    tel_p = [r for r in esc.tel_rows if r["phase"] == tag]
    sl_ss = sl_p[len(sl_p) // 2 :] if len(sl_p) >= 6 else sl_p
    tel_ss = tel_p[len(tel_p) // 2 :] if len(tel_p) >= 6 else tel_p
    if not sl_ss or not tel_ss:
        return {"tag": tag, "n": 0}
    vbus = statistics.mean(r["vbus_mv"] for r in tel_ss)
    itot = statistics.mean(r["itot_ma"] for r in tel_ss)
    rpm_m = statistics.mean(r["rpm"] for r in sl_ss)
    rpm_s = statistics.stdev(r["rpm"] for r in sl_ss) if len(sl_ss) > 1 else 0.0
    lck_m = statistics.mean(r["zcd_locks"] for r in sl_ss)
    lck_max = max(r["zcd_locks"] for r in sl_ss)
    ms_max = max(r["zcd_misses"] for r in sl_p)
    ms_rate = sum(1 for r in sl_ss if r["zcd_misses"] > 0) / len(sl_ss)
    return {
        "tag": tag,
        "duty_pm": round(statistics.mean(r["duty_pm"] for r in sl_ss), 1),
        "rpm_mean": round(rpm_m, 1),
        "rpm_stdev": round(rpm_s, 1),
        "rpm_cv_pct": round(100.0 * rpm_s / rpm_m, 2) if rpm_m > 0 else 0.0,
        "vbus_mv": round(vbus, 1),
        "itot_ma": round(itot, 1),
        "power_w": round((vbus / 1000.0) * (itot / 1000.0), 2),
        "zcd_lock_mean": round(lck_m, 1),
        "zcd_lock_max": lck_max,
        "zcd_miss_max": ms_max,
        "zcd_miss_frac_pct": round(100.0 * ms_rate, 1),
    }


def run_exp03_tuning_sweep(esc: EscSession) -> None:
    print("\n=== EXP 03: Live SL_CFG Tuning Sweep (Advance / Blanking / ZCD Filter) ===")
    out_dir = DATA_ROOT / "03_sensorless_tuning_sweep"
    esc.send_cmd(build_clear(), "CLEAR")
    esc.send_cmd(build_limit(10000, 9500, 15000, 400), "LIMIT")
    esc.send_cmd(build_sl_cfg(7, 75, 250, 90, 18000, 1400, 10, 2, 5), "SL_CFG")
    esc.send_cmd(build_stream(20), "STREAM")

    # (tag, duty_pm, blank_pct, zcd_filt, advance_deg, hold_s)
    cases = [
        ("d160_adv00_b10_f2", 160, 10, 2, 0, 2.5),
        ("d160_adv05_b10_f2", 160, 10, 2, 5, 2.5),
        ("d160_adv10_b10_f2", 160, 10, 2, 10, 2.5),
        ("d160_adv15_b10_f2", 160, 10, 2, 15, 2.5),
        ("d160_adv05_b10_f1", 160, 10, 1, 5, 2.5),
        ("d160_adv05_b15_f1", 160, 15, 1, 5, 2.5),
        ("d160_adv05_b15_f2", 160, 15, 2, 5, 2.5),
        ("d160_adv05_b20_f2", 160, 20, 2, 5, 2.5),
        ("d240_adv05_b10_f1", 240, 10, 1, 5, 2.5),
        ("d260_adv05_b10_f1", 260, 10, 1, 5, 2.5),
    ]
    results = []
    aborted = None
    esc.clear_buffers()
    try:
        esc.send_cmd(build_sl_start(160, 0), "SL_START")
        t_st = esc.wait_closed_loop(2.5, record=True, phase_tag="startup_160")
        print(f"  [startup] CLOSED_LOOP in {t_st:.3f} s")
        for tag, duty, blk, flt, adv, hold in cases:
            esc.send_cmd(build_sl_cfg(7, 75, 250, 90, 18000, 1400, blk, flt, adv), "SL_CFG")
            esc.send_cmd(build_sl_start(duty, 0), "SL_START")
            esc.pump(hold, record=True, phase_tag=tag)
            st = steady_stats(esc, tag)
            st.update({"blank_pct": blk, "zcd_filter": flt, "advance_deg": adv})
            results.append(st)
            print(
                f"  [{tag}] RPM={st['rpm_mean']:6.1f}±{st['rpm_stdev']:5.1f} ({st['rpm_cv_pct']:4.2f}%) "
                f"| Itot={st['itot_ma']:6.1f}mA | lock_avg={st['zcd_lock_mean']:5.1f} max={st['zcd_lock_max']:4d} "
                f"| miss_max={st['zcd_miss_max']} miss%={st['zcd_miss_frac_pct']:4.1f}%"
            )
    except SafetyAbort as exc:
        aborted = str(exc)
        print(f"  [EXP 03 ABORT] {aborted}")
    finally:
        esc.stop_and_coast(3.5, record=True, phase_tag="coast_down")
        esc.send_cmd(build_sl_cfg(7, 75, 250, 90, 18000, 1400, 10, 2, 5), "SL_CFG")
        esc.save_csvs(out_dir)
        write_json(
            out_dir / "summary.json",
            {
                "timestamp": datetime.now().isoformat(timespec="seconds"),
                "aborted": aborted,
                "n_tel_frames": len(esc.tel_rows),
                "n_sl_frames": len(esc.sl_rows),
                "cases": results,
            },
        )


def run_exp04_ccw(esc: EscSession) -> None:
    print("\n=== EXP 04: CCW Direction Verification & Symmetry ===")
    out_dir = DATA_ROOT / "04_ccw_verification_and_symmetry"
    esc.send_cmd(build_clear(), "CLEAR")
    esc.send_cmd(build_limit(10000, 9500, 15000, 400), "LIMIT")
    esc.send_cmd(build_sl_cfg(7, 75, 250, 90, 18000, 1400, 10, 2, 5), "SL_CFG")
    esc.send_cmd(build_stream(20), "STREAM")

    steps = [
        ("ccw_duty_160", 160, 2.2),
        ("ccw_duty_120", 120, 2.2),
        ("ccw_duty_180", 180, 2.2),
        ("ccw_duty_220", 220, 2.2),
        ("ccw_duty_160_dn", 160, 2.0),
    ]
    results = []
    aborted = None
    startup_s = 0.0
    esc.clear_buffers()
    try:
        esc.send_cmd(build_sl_start(160, 1), "SL_START")
        startup_s = esc.wait_closed_loop(2.5, record=True, phase_tag="startup_160_ccw")
        print(f"  [startup CCW] CLOSED_LOOP in {startup_s:.3f} s")
        for tag, duty, hold in steps:
            if tag != "ccw_duty_160":
                esc.send_cmd(build_sl_start(duty, 1), "SL_START")
            esc.pump(hold, record=True, phase_tag=tag)
            st = steady_stats(esc, tag)
            results.append(st)
            print(
                f"  [{tag:15s}] Duty={st['duty_pm']/10:4.1f}% | RPM={st['rpm_mean']:6.1f}±{st['rpm_stdev']:5.1f} "
                f"| Itot={st['itot_ma']:6.1f}mA | lock_avg={st['zcd_lock_mean']:5.1f} miss_max={st['zcd_miss_max']}"
            )
    except SafetyAbort as exc:
        aborted = str(exc)
        print(f"  [EXP 04 ABORT] {aborted}")
    finally:
        esc.stop_and_coast(3.5, record=True, phase_tag="coast_down_ccw")
        esc.save_csvs(out_dir)
        write_json(
            out_dir / "summary.json",
            {
                "timestamp": datetime.now().isoformat(timespec="seconds"),
                "direction": "CCW (1)",
                "startup_to_closed_s": round(startup_s, 3),
                "aborted": aborted,
                "n_tel_frames": len(esc.tel_rows),
                "n_sl_frames": len(esc.sl_rows),
                "phases": results,
            },
        )


def run_exp05_step_sysid(esc: EscSession) -> None:
    print("\n=== EXP 05: 50 Hz Open-Loop Duty Step Responses (SysID) ===")
    out_dir = DATA_ROOT / "05_duty_step_sysid"
    esc.send_cmd(build_clear(), "CLEAR")
    esc.send_cmd(build_limit(10000, 9500, 15000, 400), "LIMIT")
    esc.send_cmd(build_sl_cfg(7, 75, 250, 90, 18000, 1400, 10, 2, 5), "SL_CFG")
    esc.send_cmd(build_stream(20), "STREAM")

    # Clean repeated up/down steps within linear safe 10%-22% envelope
    profile = [
        ("base_120", 120, 2.2),
        ("step_up_120_to_180", 180, 2.5),
        ("step_dn_180_to_120", 120, 2.5),
        ("step_up_120_to_200", 200, 2.5),
        ("step_dn_200_to_100", 100, 2.5),
        ("step_up_100_to_160", 160, 2.2),
    ]
    results = []
    aborted = None
    esc.clear_buffers()
    try:
        esc.send_cmd(build_sl_start(160, 0), "SL_START")
        esc.wait_closed_loop(2.5, record=True, phase_tag="startup_160")
        for tag, duty, hold in profile:
            esc.send_cmd(build_sl_start(duty, 0), "SL_START")
            esc.pump(hold, record=True, phase_tag=tag)
            st = steady_stats(esc, tag)
            results.append(st)
            print(
                f"  [{tag:18s}] Duty={st['duty_pm']/10:4.1f}% | RPM={st['rpm_mean']:6.1f}±{st['rpm_stdev']:5.1f} "
                f"| Itot={st['itot_ma']:6.1f}mA | miss_max={st['zcd_miss_max']}"
            )
    except SafetyAbort as exc:
        aborted = str(exc)
        print(f"  [EXP 05 ABORT] {aborted}")
    finally:
        esc.stop_and_coast(3.5, record=True, phase_tag="coast_down")
        esc.save_csvs(out_dir)
        write_json(
            out_dir / "summary.json",
            {
                "timestamp": datetime.now().isoformat(timespec="seconds"),
                "aborted": aborted,
                "n_tel_frames": len(esc.tel_rows),
                "n_sl_frames": len(esc.sl_rows),
                "phases": results,
            },
        )


def main() -> None:
    with EscSession("COM23") as esc:
        run_exp03_tuning_sweep(esc)
        run_exp04_ccw(esc)
        run_exp05_step_sysid(esc)


if __name__ == "__main__":
    main()
