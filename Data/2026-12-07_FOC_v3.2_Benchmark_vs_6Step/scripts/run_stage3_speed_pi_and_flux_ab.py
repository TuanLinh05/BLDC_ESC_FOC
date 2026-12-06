"""Stage 3 Live FOC v3.2 Benchmark on COM23:
- Exp 05: Exact 6-step Speed PI comparison profile (2200 -> 3200 -> 4200 -> 2600 -> 3600 -> 2000 RPM, 3.0s each)
  across 4 FOC configurations (Default v3.2, Tuned Flux 854 uWb + Default PI, Tuned Flux + Fast PI, Tuned Flux + Smooth PI),
  plus CW staircase with Tuned Flux 854 uWb for direct efficiency comparison vs 6-Step!
"""
from __future__ import annotations

import csv
import json
import math
import os
import statistics
import time

from esc_gui import protocol as P
from foc_daq import DATA_ROOT, FocDaq, SafetyLimits

PI_STEPS = [
    ("rpm_2200_init", 2200, 3.2),
    ("rpm_3200_up",   3200, 3.0),
    ("rpm_4200_up",   4200, 3.0),
    ("rpm_2600_dn",   2600, 3.0),
    ("rpm_3600_up",   3600, 3.0),
    ("rpm_2000_dn",   2000, 3.0),
]


def eval_pi_run(tel_rows, foc_rows):
    """Compute exact 1-to-1 metrics matching 6-step 06_speed_pi_tuning/summary.json."""
    step_metrics = []
    prev_rpm = 0.0
    rise_times = []
    maes = []
    for tag, target, _ in PI_STEPS:
        t_seg = [r for r in tel_rows if r["phase"] == tag]
        f_seg = [r for r in foc_rows if r["phase"] == tag]
        if not f_seg or not t_seg:
            continue
        t0 = f_seg[0]["host_t_s"]
        f_ss = f_seg[int(len(f_seg) * 0.55):]
        t_ss = t_seg[int(len(t_seg) * 0.55):]
        rpms_ss = [r["rpm"] for r in f_ss]
        mean_rpm = statistics.mean(rpms_ss)
        sd_rpm = statistics.stdev(rpms_ss) if len(rpms_ss) > 1 else 0.0
        err_rpm = mean_rpm - target
        maes.append(abs(err_rpm))

        # Overshoot & 10-90% rise time for non-init steps
        overshoot = 0.0
        t_rise = None
        if tag != "rpm_2200_init":
            delta = target - prev_rpm
            if delta > 0:
                overshoot = max(0.0, max(r["rpm"] for r in f_seg) - target)
                r10 = prev_rpm + 0.1 * delta
                r90 = prev_rpm + 0.9 * delta
                t10 = next((r["host_t_s"] for r in f_seg if r["rpm"] >= r10), None)
                t90 = next((r["host_t_s"] for r in f_seg if r["rpm"] >= r90), None)
            else:
                overshoot = max(0.0, target - min(r["rpm"] for r in f_seg))
                r10 = prev_rpm + 0.1 * delta
                r90 = prev_rpm + 0.9 * delta
                t10 = next((r["host_t_s"] for r in f_seg if r["rpm"] <= r10), None)
                t90 = next((r["host_t_s"] for r in f_seg if r["rpm"] <= r90), None)
            if t10 is not None and t90 is not None and t90 >= t10:
                t_rise = round(t90 - t10, 3)
                rise_times.append(t_rise)
        else:
            overshoot = max(0.0, max(r["rpm"] for r in f_seg) - target)

        # Settling time (last time outside +-5% of target)
        band = max(80.0, 0.05 * target)
        last_out = None
        for r in f_seg:
            if abs(r["rpm"] - target) > band:
                last_out = r["host_t_s"]
        t_settle = round((last_out - t0) if last_out is not None else 0.0, 3)

        step_metrics.append({
            "tag": tag,
            "target_rpm": target,
            "ss_rpm_mean": round(mean_rpm, 1),
            "ss_err_rpm": round(err_rpm, 1),
            "ss_rpm_stdev": round(sd_rpm, 1),
            "overshoot_rpm": round(overshoot, 1),
            "t_rise_10_90_s": t_rise,
            "t_settle_s": t_settle,
            "itot_mean_ma": round(statistics.mean(r["itot_ma"] for r in t_ss), 1),
            "vbus_min_mv": min(r["vbus_mv"] for r in t_seg),
            "vbus_max_mv": max(r["vbus_mv"] for r in t_seg),
            "id_mean_ma": round(statistics.mean(r["id_ma"] for r in f_ss), 1),
            "iq_mean_ma": round(statistics.mean(r["iq_ma"] for r in f_ss), 1),
        })
        prev_rpm = mean_rpm

    return {
        "ss_mae_rpm": round(statistics.mean(maes), 1) if maes else None,
        "avg_rpm_stdev": round(statistics.mean(s["ss_rpm_stdev"] for s in step_metrics), 1) if step_metrics else None,
        "avg_rise_10_90_s": round(statistics.mean(rise_times), 3) if rise_times else None,
        "max_overshoot_rpm": round(max(s["overshoot_rpm"] for s in step_metrics), 1) if step_metrics else None,
        "max_vbus_mv": max(s["vbus_max_mv"] for s in step_metrics) if step_metrics else None,
        "steps": step_metrics,
    }


def save_csv(path, rows):
    if not rows:
        return
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def main():
    out_dir = os.path.join(DATA_ROOT, "05_speed_pi_tuning_vs_6step")
    os.makedirs(out_dir, exist_ok=True)

    configs = [
        ("01_v32_default_f1200_kp2000_ki12000", 124, 1200, 2000, 12000),
        ("02_flux854_kp2000_ki12000",           105,  854, 2000, 12000),
        ("03_flux854_kp3500_ki24000_fast",      105,  854, 3500, 24000),
        ("04_flux854_kp1400_ki9000_smooth",     105,  854, 1400,  9000),
    ]

    summary_runs = []
    with FocDaq() as daq:
        daq.cmd_wait_reply(P.build_cal_zero(), 0.50)
        daq.send(P.build_stream(20))
        time.sleep(0.10)
        daq.ser.reset_input_buffer()

        for name, rs_mohm, flux_uwb, kp, ki in configs:
            print(f"\n>>> Running {name} (Rs={rs_mohm}, flux={flux_uwb}, Kp={kp}, Ki={ki})...")
            daq.stop_and_clear()
            r1 = daq.cmd_wait_reply(P.build_foc_cfg(7, rs_mohm, 25, flux_uwb, 250, 6000, 2000), 0.25)
            r2 = daq.cmd_wait_reply(P.build_foc_pi(kp, ki), 0.25)
            print("  CFG:", r1, r2)

            tel, foc, msgs = [], [], []
            t0 = time.monotonic()
            ab = None
            for tag, rpm, dur in PI_STEPS:
                daq.send(P.build_foc_rpm(rpm, 0, P.FOC_SENSOR_OBSERVER))
                ab = daq.record_segment(
                    dur, tag, t0, tel, foc, msgs,
                    limits=SafetyLimits(vbus_min_mv=9500, vbus_max_mv=14500), keep_alive=True,
                )
                if ab is not None:
                    print(f"  ABORTED at {tag}: {ab}")
                    break
            daq.stop_and_clear()

            save_csv(os.path.join(out_dir, f"{name}_tel.csv"), tel)
            save_csv(os.path.join(out_dir, f"{name}_foc.csv"), foc)
            ev = eval_pi_run(tel, foc)
            first_closed = next((r["host_t_s"] for r in foc if r["state"] == 5), None)
            run_rec = {
                "name": name,
                "rs_mohm": rs_mohm,
                "flux_uwb": flux_uwb,
                "kp_ua_per_rpm": kp,
                "ki_ua_per_rpms": ki,
                "startup_to_closed_s": first_closed,
                "aborted": ab,
                **ev,
            }
            summary_runs.append(run_rec)
            print(
                f"  RESULT: MAE={ev['ss_mae_rpm']} RPM | avg_sd={ev['avg_rpm_stdev']} RPM | "
                f"rise={ev['avg_rise_10_90_s']} s | max_ov={ev['max_overshoot_rpm']} RPM | "
                f"max_Vbus={ev['max_vbus_mv']} mV | ab={ab}"
            )
            time.sleep(1.5)

        # Bonus: clean steady-state efficiency staircase with tuned flux=854 uWb (1500..6000 RPM)
        print("\n>>> Running 06_cw_staircase_tuned_flux854 (1500 -> 6000 RPM)...")
        daq.stop_and_clear()
        daq.cmd_wait_reply(P.build_foc_cfg(7, 105, 25, 854, 250, 6000, 2000), 0.25)
        daq.cmd_wait_reply(P.build_foc_pi(2000, 12000), 0.25)
        stair = [(f"cw_{r}", r, 2.2) for r in (1500, 2000, 2500, 3000, 3500, 4000, 4500, 5000, 5500, 6000)]
        tel_s, foc_s, msg_s = [], [], []
        t0 = time.monotonic()
        ab_s = None
        for tag, rpm, dur in stair:
            daq.send(P.build_foc_rpm(rpm, 0, P.FOC_SENSOR_OBSERVER))
            ab_s = daq.record_segment(
                dur, tag, t0, tel_s, foc_s, msg_s,
                limits=SafetyLimits(vbus_max_mv=14500), keep_alive=True,
            )
            if ab_s:
                break
        daq.stop_and_clear()
        stair_dir = os.path.join(DATA_ROOT, "06_cw_staircase_tuned_flux854")
        os.makedirs(stair_dir, exist_ok=True)
        save_csv(os.path.join(stair_dir, "tel.csv"), tel_s)
        save_csv(os.path.join(stair_dir, "foc.csv"), foc_s)
        stair_stats = []
        for tag, rpm, _ in stair:
            t_seg = [r for r in tel_s if r["phase"] == tag]
            f_seg = [r for r in foc_s if r["phase"] == tag]
            if not t_seg or not f_seg:
                continue
            t_ss = t_seg[int(len(t_seg) * 0.45):]
            f_ss = f_seg[int(len(f_seg) * 0.45):]
            st = {
                "target_rpm": rpm,
                "rpm_mean": round(statistics.mean(r["rpm"] for r in f_ss), 1),
                "rpm_stdev": round(statistics.stdev(r["rpm"] for r in f_ss), 1) if len(f_ss) > 1 else 0.0,
                "vbus_mean_mv": round(statistics.mean(r["vbus_mv"] for r in t_ss), 1),
                "itot_mean_ma": round(statistics.mean(r["itot_ma"] for r in t_ss), 1),
                "p_in_w": round(statistics.mean(r["vbus_mv"] * r["itot_ma"] * 1e-6 for r in t_ss), 3),
                "id_mean_ma": round(statistics.mean(r["id_ma"] for r in f_ss), 1),
                "iq_mean_ma": round(statistics.mean(r["iq_ma"] for r in f_ss), 1),
                "vmag_mean_mv": round(statistics.mean(math.hypot(r["vd_mv"], r["vq_mv"]) for r in f_ss), 1),
            }
            stair_stats.append(st)
            print(
                f"  {tag:7s} | RPM={st['rpm_mean']:6.1f} (sd {st['rpm_stdev']:4.1f}) | "
                f"Itot={st['itot_mean_ma']:5.1f}mA ({st['p_in_w']:.2f}W) | "
                f"Id={st['id_mean_ma']:+5.0f} Iq={st['iq_mean_ma']:+5.0f}mA | |V|={st['vmag_mean_mv']:4.0f}mV"
            )
        with open(os.path.join(stair_dir, "summary.json"), "w", encoding="utf-8") as f:
            json.dump({"timestamp": time.strftime("%Y-%m-%dT%H:%M:%S"), "aborted": ab_s, "plateaus": stair_stats}, f, indent=2)

        # Bonus 2: True low-RPM floor with tuned flux=854 uWb (2000 -> 1500 -> 1200 -> 1000 -> 850 -> 700 -> 550 RPM)
        print("\n>>> Running 07_low_rpm_floor_flux854 (2000 -> 550 RPM)...")
        time.sleep(1.5)
        daq.stop_and_clear()
        daq.cmd_wait_reply(P.build_foc_cfg(7, 105, 25, 854, 250, 6000, 2000), 0.25)
        daq.cmd_wait_reply(P.build_foc_pi(2000, 12000), 0.25)
        low_s = [(f"low_{r}", r, 2.2) for r in (2000, 1500, 1200, 1000, 850, 750, 650, 550)]
        tel_l, foc_l, msg_l = [], [], []
        t0 = time.monotonic()
        ab_l = None
        for tag, rpm, dur in low_s:
            daq.send(P.build_foc_rpm(rpm, 0, P.FOC_SENSOR_OBSERVER))
            ab_l = daq.record_segment(
                dur, tag, t0, tel_l, foc_l, msg_l,
                limits=SafetyLimits(vbus_min_mv=9500, vbus_max_mv=14500), keep_alive=True,
            )
            if ab_l:
                print(f"  Low-RPM limit reached at {tag}: {ab_l}")
                break
        daq.stop_and_clear()
        low_dir = os.path.join(DATA_ROOT, "07_low_rpm_floor_flux854")
        os.makedirs(low_dir, exist_ok=True)
        save_csv(os.path.join(low_dir, "tel.csv"), tel_l)
        save_csv(os.path.join(low_dir, "foc.csv"), foc_l)
        low_stats = []
        for tag, rpm, _ in low_s:
            t_seg = [r for r in tel_l if r["phase"] == tag]
            f_seg = [r for r in foc_l if r["phase"] == tag]
            if not t_seg or not f_seg:
                continue
            t_ss = t_seg[int(len(t_seg) * 0.45):]
            f_ss = f_seg[int(len(f_seg) * 0.45):]
            if not f_ss:
                continue
            st = {
                "target_rpm": rpm,
                "rpm_mean": round(statistics.mean(r["rpm"] for r in f_ss), 1),
                "rpm_stdev": round(statistics.stdev(r["rpm"] for r in f_ss), 1) if len(f_ss) > 1 else 0.0,
                "itot_mean_ma": round(statistics.mean(r["itot_ma"] for r in t_ss), 1),
                "locked_pct": round(100.0 * sum(r["obs_locked"] for r in f_ss) / len(f_ss), 1),
            }
            low_stats.append(st)
            print(f"  {tag:8s} | RPM={st['rpm_mean']:6.1f} (sd {st['rpm_stdev']:4.1f}) | lck={st['locked_pct']:5.1f}% | Itot={st['itot_mean_ma']:5.1f}mA")
        with open(os.path.join(low_dir, "summary.json"), "w", encoding="utf-8") as f:
            json.dump({"timestamp": time.strftime("%Y-%m-%dT%H:%M:%S"), "aborted": ab_l, "plateaus": low_stats}, f, indent=2)

    with open(os.path.join(out_dir, "summary.json"), "w", encoding="utf-8") as f:
        json.dump({"timestamp": time.strftime("%Y-%m-%dT%H:%M:%S"), "runs": summary_runs}, f, indent=2)


if __name__ == "__main__":
    main()
