"""Stage 1 Live FOC v3.2 Benchmark on COM23:
- Exp 01: INFO, CAL_ZERO, 50 Hz Idle Baseline, FOC_IDENT (Rs & obs_dt_frac @ 1200 ns)
- Exp 02: CW Closed-Loop RPM Staircase (1500 -> 6000 -> 2000 RPM) matching 6-step benchmark range
"""
from __future__ import annotations

import math
import statistics
import time

from esc_gui import protocol as P
from foc_daq import FocDaq, SafetyLimits, save_experiment


def plateau_stats(tel_rows, foc_rows, phase_tag, target_rpm, settle_frac=0.45):
    t_seg = [r for r in tel_rows if r["phase"] == phase_tag]
    f_seg = [r for r in foc_rows if r["phase"] == phase_tag]
    if not t_seg or not f_seg:
        return {}
    t_ss = t_seg[int(len(t_seg) * settle_frac):]
    f_ss = f_seg[int(len(f_seg) * settle_frac):]
    rpms = [r["rpm"] for r in f_ss]
    vbus = [r["vbus_mv"] for r in t_ss]
    itot = [r["itot_ma"] for r in t_ss]
    ids = [r["id_ma"] for r in f_ss]
    iqs = [r["iq_ma"] for r in f_ss]
    vds = [r["vd_mv"] for r in f_ss]
    vqs = [r["vq_mv"] for r in f_ss]
    vmags = [math.hypot(r["vd_mv"], r["vq_mv"]) for r in f_ss]
    p_in_w = sum(r["vbus_mv"] * r["itot_ma"] * 1e-6 for r in t_ss) / len(t_ss)
    vbus_all = [r["vbus_mv"] for r in t_seg]
    return {
        "phase": phase_tag,
        "target_rpm": target_rpm,
        "n_foc_ss": len(f_ss),
        "rpm_mean": round(statistics.mean(rpms), 1),
        "rpm_err": round(statistics.mean(rpms) - target_rpm, 1),
        "rpm_stdev": round(statistics.stdev(rpms), 1) if len(rpms) > 1 else 0.0,
        "vbus_mean_mv": round(statistics.mean(vbus), 1),
        "vbus_min_mv": min(vbus_all),
        "vbus_max_mv": max(vbus_all),
        "itot_mean_ma": round(statistics.mean(itot), 1),
        "itot_stdev_ma": round(statistics.stdev(itot), 1) if len(itot) > 1 else 0.0,
        "p_in_w": round(p_in_w, 3),
        "id_mean_ma": round(statistics.mean(ids), 1),
        "iq_mean_ma": round(statistics.mean(iqs), 1),
        "iq_stdev_ma": round(statistics.stdev(iqs), 1) if len(iqs) > 1 else 0.0,
        "vd_mean_mv": round(statistics.mean(vds), 1),
        "vq_mean_mv": round(statistics.mean(vqs), 1),
        "vmag_mean_mv": round(statistics.mean(vmags), 1),
        "locked_pct": round(100.0 * sum(r["obs_locked"] for r in f_ss) / len(f_ss), 1),
    }


def main():
    with FocDaq() as daq:
        # ================= EXP 01: INFO, CAL_ZERO, IDLE, FOC_IDENT =================
        info_msgs = daq.cmd_wait_reply(P.build_info(), 0.25)
        cal_msgs = daq.cmd_wait_reply(P.build_cal_zero(), 0.50)
        print("INFO:", info_msgs)
        print("CAL :", cal_msgs)

        daq.send(P.build_stream(20))
        time.sleep(0.10)
        daq.ser.reset_input_buffer()

        tel1, foc1, msg1 = [], [], []
        t0 = time.monotonic()
        daq.record_segment(1.5, "idle", t0, tel1, foc1, msg1, limits=SafetyLimits(), keep_alive=True)

        # Run FOC_IDENT (2-point 0.8A -> 1.8A @ 1200 ns DT)
        daq.send(P.build_foc_ident())
        ab1 = daq.record_segment(1.2, "foc_ident", t0, tel1, foc1, msg1, limits=SafetyLimits(), keep_alive=True)
        daq.stop_and_clear()

        # Analyze idle & IDENT
        idle_t = [r for r in tel1 if r["phase"] == "idle"]
        p1 = [r for r in foc1 if r["phase"] == "foc_ident" and r["state"] == 6 and 650 <= r["id_ma"] <= 950]
        p2 = [r for r in foc1 if r["phase"] == "foc_ident" and r["state"] == 6 and 1600 <= r["id_ma"] <= 2000]
        ident_res = {}
        if p1 and p2:
            i1 = statistics.mean(r["id_ma"] for r in p1)
            v1 = statistics.mean(r["vd_mv"] for r in p1)
            i2 = statistics.mean(r["id_ma"] for r in p2)
            v2 = statistics.mean(r["vd_mv"] for r in p2)
            rs_mohm = (v2 - v1) / (i2 - i1) * 1000.0
            vdt_mv = v1 - (rs_mohm / 1000.0) * i1
            vb = statistics.mean(r["vbus_mv"] for r in idle_t)
            dt_frac = vdt_mv / ((4.0 / 3.0) * vb)
            ident_res = {
                "i1_ma": round(i1, 1), "v1_mv": round(v1, 1),
                "i2_ma": round(i2, 1), "v2_mv": round(v2, 1),
                "rs_mohm": round(rs_mohm, 2),
                "vdt_intercept_mv": round(vdt_mv, 1),
                "obs_dt_frac_est": round(dt_frac, 4),
            }

        sum1 = {
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "info": info_msgs,
            "cal": cal_msgs,
            "aborted": ab1,
            "idle": {
                "n": len(idle_t),
                "vbus_mean_mv": round(statistics.mean(r["vbus_mv"] for r in idle_t), 1),
                "vbus_stdev_mv": round(statistics.stdev(r["vbus_mv"] for r in idle_t), 1),
                "vdda_mean_mv": round(statistics.mean(r["vdda_mv"] for r in idle_t), 1),
                "iu_stdev_ma": round(statistics.stdev(r["iu_ma"] for r in idle_t), 1),
                "iv_stdev_ma": round(statistics.stdev(r["iv_ma"] for r in idle_t), 1),
                "iw_stdev_ma": round(statistics.stdev(r["iw_ma"] for r in idle_t), 1),
                "itot_stdev_ma": round(statistics.stdev(r["itot_ma"] for r in idle_t), 1),
            },
            "ident": ident_res,
        }
        save_experiment("01_idle_info_cal_ident", tel1, foc1, sum1)
        print("\n=== EXP 01 SUMMARY ===")
        print("  Idle :", sum1["idle"])
        print("  IDENT:", ident_res)

        time.sleep(0.5)

        # ================= EXP 02: CW CLOSED-LOOP RPM STAIRCASE =================
        # Staircase matching 6-step range (1500..6000 RPM up & down) + coast-down
        steps = [
            ("cw_1500_start", 1500, 3.0),
            ("cw_2000_up",    2000, 2.2),
            ("cw_2500_up",    2500, 2.2),
            ("cw_3000_up",    3000, 2.2),
            ("cw_3500_up",    3500, 2.2),
            ("cw_4000_up",    4000, 2.2),
            ("cw_4500_up",    4500, 2.2),
            ("cw_5000_up",    5000, 2.2),
            ("cw_5500_up",    5500, 2.2),
            ("cw_6000_up",    6000, 2.2),
            ("cw_4500_dn",    4500, 2.2),
            ("cw_3000_dn",    3000, 2.2),
            ("cw_2000_dn",    2000, 2.2),
        ]
        tel2, foc2, msg2 = [], [], []
        t0 = time.monotonic()
        ab2 = None
        for tag, rpm, dur in steps:
            daq.send(P.build_foc_rpm(rpm, 0, P.FOC_SENSOR_OBSERVER))
            ab2 = daq.record_segment(dur, tag, t0, tel2, foc2, msg2, limits=SafetyLimits(), keep_alive=True)
            if ab2 is not None:
                print(f"  ABORTED at {tag}: {ab2}")
                break
        daq.send(P.build_stop())
        daq.record_segment(1.2, "coast_stop", t0, tel2, foc2, msg2, limits=None, keep_alive=False)
        daq.stop_and_clear()

        plateaus = []
        print("\n=== EXP 02: CW STAIRCASE SUMMARY ===")
        for tag, rpm, _ in steps:
            st = plateau_stats(tel2, foc2, tag, rpm)
            if st:
                plateaus.append(st)
                print(
                    f"  {tag:14s} | RPM={st['rpm_mean']:6.1f} (err {st['rpm_err']:+5.1f}, sd {st['rpm_stdev']:4.1f}) | "
                    f"Itot={st['itot_mean_ma']:5.1f}mA ({st['p_in_w']:.2f}W) | Id={st['id_mean_ma']:+5.0f} Iq={st['iq_mean_ma']:+5.0f}mA | "
                    f"|V|={st['vmag_mean_mv']:5.0f}mV | Vbus={st['vbus_min_mv']}..{st['vbus_max_mv']}mV"
                )

        # Measure startup time (ALIGN + IF_RAMP -> CLOSED_RPM)
        first_closed = next((r["host_t_s"] for r in foc2 if r["state"] == 5), None)
        sum2 = {
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "aborted": ab2,
            "startup_to_closed_s": first_closed,
            "plateaus": plateaus,
        }
        save_experiment("02_rpm_staircase_cw", tel2, foc2, sum2)
        print(f"  Startup -> CLOSED_RPM: {first_closed} s | Aborted: {ab2}")


if __name__ == "__main__":
    main()
