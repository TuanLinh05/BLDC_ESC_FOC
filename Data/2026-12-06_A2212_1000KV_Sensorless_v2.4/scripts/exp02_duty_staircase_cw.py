"""Experiment 02: Supervised CW startup + Duty staircase (16% -> 35% -> 12%) + coast-down."""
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
OUT_DIR = DATA_ROOT / "02_startup_and_duty_staircase_cw"

STAIRCASE = [
    ("duty_160_start", 160, 2.2),
    ("duty_130_dn", 130, 2.2),
    ("duty_100_dn", 100, 2.2),
    ("duty_090_dn", 90, 2.2),
    ("duty_120_up", 120, 2.2),
    ("duty_150_up", 150, 2.2),
    ("duty_180_up", 180, 2.2),
    ("duty_210_up", 210, 2.2),
    ("duty_240_up", 240, 2.2),
    ("duty_180_dn", 180, 2.0),
    ("duty_120_dn", 120, 2.0),
]


def summarize_phase(esc: EscSession, tag: str) -> dict:
    # Use last 60% of the phase window as steady-state after slew settles
    sl_p = [r for r in esc.sl_rows if r["phase"] == tag]
    tel_p = [r for r in esc.tel_rows if r["phase"] == tag]
    sl_ss = sl_p[len(sl_p) // 2 :] if len(sl_p) >= 6 else sl_p
    tel_ss = tel_p[len(tel_p) // 2 :] if len(tel_p) >= 6 else tel_p
    if not sl_ss or not tel_ss:
        return {"tag": tag, "n": 0}
    vbus_mean = statistics.mean(r["vbus_mv"] for r in tel_ss)
    itot_mean = statistics.mean(r["itot_ma"] for r in tel_ss)
    rpm_mean = statistics.mean(r["rpm"] for r in sl_ss)
    rpm_std = statistics.stdev(r["rpm"] for r in sl_ss) if len(sl_ss) > 1 else 0.0
    duty_mean = statistics.mean(r["duty_pm"] for r in sl_ss)
    tstep_mean = statistics.mean(r["t_step_us"] for r in sl_ss)
    max_miss = max(r["zcd_misses"] for r in sl_p)
    min_lock = min(r["zcd_locks"] for r in sl_ss)
    max_iph = max(max(abs(r["iu_ma"]), abs(r["iv_ma"]), abs(r["iw_ma"])) for r in tel_ss)
    pwr_w = (vbus_mean / 1000.0) * (itot_mean / 1000.0)
    return {
        "tag": tag,
        "n_sl_ss": len(sl_ss),
        "duty_pm": round(duty_mean, 1),
        "rpm_mean": round(rpm_mean, 1),
        "rpm_stdev": round(rpm_std, 1),
        "t_step_us_mean": round(tstep_mean, 1),
        "vbus_mv_mean": round(vbus_mean, 1),
        "itot_ma_mean": round(itot_mean, 1),
        "iph_peak_ma": max_iph,
        "power_w": round(pwr_w, 2),
        "zcd_max_miss": max_miss,
        "zcd_min_lock_ss": min_lock,
    }


def main() -> None:
    aborted: str | None = None
    startup_s = 0.0
    phase_stats: list[dict] = []

    with EscSession("COM23") as esc:
        esc.send_cmd(build_clear(), "CLEAR")
        esc.send_cmd(build_limit(10000, 9500, 15000, 400), "LIMIT")
        # Ensure clean v2.4 A2212 defaults
        esc.send_cmd(build_sl_cfg(7, 75, 250, 90, 18000, 1400, 10, 2, 5), "SL_CFG")
        esc.send_cmd(build_stream(20), "STREAM")

        esc.clear_buffers()
        esc.pump(0.4, record=True, phase_tag="pre_idle")

        try:
            ok, tag, ext = esc.send_cmd(build_sl_start(160, 0), "SL_START")
            if not ok:
                raise SafetyAbort(f"SL_START rejected: {tag} {ext}")
            startup_s = esc.wait_closed_loop(timeout_s=2.5, record=True, phase_tag="startup_160_cw")
            print(f"[STARTUP CW] Locked CLOSED_LOOP in {startup_s:.3f} s (last_sl={esc.last_sl})")

            for tag_name, duty_pm, hold_s in STAIRCASE:
                if tag_name != "duty_160_start":
                    ok_u, t_u, e_u = esc.send_cmd(build_sl_start(duty_pm, 0), "SL_START")
                    if not ok_u:
                        raise SafetyAbort(f"Duty update {duty_pm} rejected: {t_u} {e_u}")
                esc.pump(hold_s, record=True, phase_tag=tag_name)
                st = summarize_phase(esc, tag_name)
                phase_stats.append(st)
                print(
                    f"  [{tag_name:11s}] Duty={st['duty_pm']/10:4.1f}% | RPM={st['rpm_mean']:6.1f}±{st['rpm_stdev']:4.1f} "
                    f"| Vbus={st['vbus_mv_mean']/1000:5.2f}V | Itot={st['itot_ma_mean']:6.1f}mA | Iph_pk={st['iph_peak_ma']:5d}mA "
                    f"| P={st['power_w']:5.2f}W | miss={st['zcd_max_miss']} lock_min={st['zcd_min_lock_ss']}"
                )
        except SafetyAbort as exc:
            aborted = str(exc)
            print(f"[SAFETY ABORT] {aborted}")
        finally:
            esc.stop_and_coast(coast_s=3.5, record=True, phase_tag="coast_down")
            esc.save_csvs(OUT_DIR)
            write_json(
                OUT_DIR / "summary.json",
                {
                    "timestamp": datetime.now().isoformat(timespec="seconds"),
                    "direction": "CW (0)",
                    "aborted": aborted,
                    "startup_to_closed_s": round(startup_s, 3),
                    "cfg": {
                        "pole_pairs": 7,
                        "align_duty_pm": 75,
                        "align_ms": 250,
                        "ramp_duty_pm": 90,
                        "ramp_start_us": 18000,
                        "ramp_end_us": 1400,
                        "blanking_pct": 10,
                        "zcd_filter": 2,
                        "advance_deg": 5,
                    },
                    "n_tel_frames": len(esc.tel_rows),
                    "n_sl_frames": len(esc.sl_rows),
                    "phases": phase_stats,
                },
            )


if __name__ == "__main__":
    main()
