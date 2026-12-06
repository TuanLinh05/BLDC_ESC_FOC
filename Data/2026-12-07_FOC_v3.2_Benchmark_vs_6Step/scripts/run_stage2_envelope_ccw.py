"""Stage 2 Live FOC v3.2 Benchmark on COM23:
- Exp 03: Low-RPM floor probe (1500 -> 450 RPM) & High-RPM ceiling probe (2500 -> 8500 RPM)
- Exp 04: CCW Symmetry check (2000 -> 5000 RPM) & Direct Torque FOC_IQ verification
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
    if not t_ss or not f_ss:
        return {}
    rpms = [r["rpm"] for r in f_ss]
    vbus = [r["vbus_mv"] for r in t_ss]
    itot = [r["itot_ma"] for r in t_ss]
    ids = [r["id_ma"] for r in f_ss]
    iqs = [r["iq_ma"] for r in f_ss]
    vmags = [math.hypot(r["vd_mv"], r["vq_mv"]) for r in f_ss]
    p_in_w = sum(r["vbus_mv"] * r["itot_ma"] * 1e-6 for r in t_ss) / len(t_ss)
    return {
        "phase": phase_tag,
        "target_rpm": target_rpm,
        "rpm_mean": round(statistics.mean(rpms), 1),
        "rpm_err": round(statistics.mean(rpms) - target_rpm, 1),
        "rpm_stdev": round(statistics.stdev(rpms), 1) if len(rpms) > 1 else 0.0,
        "vbus_mean_mv": round(statistics.mean(vbus), 1),
        "vbus_min_mv": min(r["vbus_mv"] for r in t_seg),
        "vbus_max_mv": max(r["vbus_mv"] for r in t_seg),
        "itot_mean_ma": round(statistics.mean(itot), 1),
        "p_in_w": round(p_in_w, 3),
        "id_mean_ma": round(statistics.mean(ids), 1),
        "iq_mean_ma": round(statistics.mean(iqs), 1),
        "vmag_mean_mv": round(statistics.mean(vmags), 1),
        "locked_pct": round(100.0 * sum(r["obs_locked"] for r in f_ss) / len(f_ss), 1),
    }


def main():
    with FocDaq() as daq:
        daq.cmd_wait_reply(P.build_cal_zero(), 0.50)
        daq.send(P.build_stream(20))
        time.sleep(0.10)
        daq.ser.reset_input_buffer()

        # ================= EXP 03A: LOW-RPM FLOOR PROBE =================
        low_steps = [
            ("low_1500", 1500, 2.5),
            ("low_1200", 1200, 2.0),
            ("low_1000", 1000, 2.0),
            ("low_850",   850, 2.0),
            ("low_750",   750, 2.0),
            ("low_650",   650, 2.0),
            ("low_550",   550, 2.0),
            ("low_450",   450, 2.0),
        ]
        tel3a, foc3a, msg3a = [], [], []
        t0 = time.monotonic()
        ab3a = None
        for tag, rpm, dur in low_steps:
            daq.send(P.build_foc_rpm(rpm, 0, P.FOC_SENSOR_OBSERVER))
            ab3a = daq.record_segment(dur, tag, t0, tel3a, foc3a, msg3a, limits=SafetyLimits(), keep_alive=True)
            if ab3a is not None:
                print(f"  [EXP 03A] Low-RPM limit reached at {tag}: {ab3a}")
                break
        daq.stop_and_clear()
        time.sleep(1.5)

        low_plateaus = []
        print("\n=== EXP 03A: LOW-RPM FLOOR ===")
        for tag, rpm, _ in low_steps:
            st = plateau_stats(tel3a, foc3a, tag, rpm)
            if st:
                low_plateaus.append(st)
                print(
                    f"  {tag:10s} | RPM={st['rpm_mean']:6.1f} (sd {st['rpm_stdev']:4.1f}) | "
                    f"lck={st['locked_pct']:5.1f}% | Itot={st['itot_mean_ma']:5.1f}mA | |V|={st['vmag_mean_mv']:5.0f}mV"
                )

        # ================= EXP 03B: HIGH-RPM CEILING PROBE =================
        # Use measured true flux_wb=854 uWb & Rs=105 mOhm (from Exp 01/02) for clean MTPA!
        daq.cmd_wait_reply(P.build_foc_cfg(7, 105, 25, 854, 250, 6000, 2000), 0.25)
        hi_steps = [
            ("hi_2500", 2500, 2.5),
            ("hi_4000", 4000, 2.0),
            ("hi_5500", 5500, 2.0),
            ("hi_6500", 6500, 2.0),
            ("hi_7500", 7500, 2.0),
            ("hi_8500", 8500, 2.0),
            ("hi_7500_dn", 7500, 1.2),
            ("hi_6500_dn", 6500, 1.2),
            ("hi_5500_dn", 5500, 1.2),
            ("hi_4500_dn", 4500, 1.2),
            ("hi_3000_dn", 3000, 1.2),
        ]
        tel3b, foc3b, msg3b = [], [], []
        t0 = time.monotonic()
        ab3b = None
        for tag, rpm, dur in hi_steps:
            daq.send(P.build_foc_rpm(rpm, 0, P.FOC_SENSOR_OBSERVER))
            ab3b = daq.record_segment(
                dur, tag, t0, tel3b, foc3b, msg3b,
                limits=SafetyLimits(rpm_max_abs=10000, vbus_max_mv=14500), keep_alive=True,
            )
            if ab3b is not None:
                print(f"  [EXP 03B] High-RPM limit reached at {tag}: {ab3b}")
                break
        daq.stop_and_clear()
        time.sleep(1.8)

        hi_plateaus = []
        print("\n=== EXP 03B: HIGH-RPM CEILING ===")
        for tag, rpm, _ in hi_steps:
            st = plateau_stats(tel3b, foc3b, tag, rpm)
            if st:
                hi_plateaus.append(st)
                print(
                    f"  {tag:10s} | RPM={st['rpm_mean']:6.1f} (err {st['rpm_err']:+6.1f}, sd {st['rpm_stdev']:4.1f}) | "
                    f"Itot={st['itot_mean_ma']:5.1f}mA ({st['p_in_w']:.2f}W) | |V|={st['vmag_mean_mv']:5.0f}mV | Vbus={st['vbus_min_mv']}..{st['vbus_max_mv']}"
                )

        save_experiment(
            "03_min_and_max_rpm_envelope",
            tel3a + tel3b,
            foc3a + foc3b,
            {
                "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S"),
                "low_aborted": ab3a,
                "high_aborted": ab3b,
                "low_plateaus": low_plateaus,
                "high_plateaus": hi_plateaus,
            },
        )

        # ================= EXP 04: CCW SYMMETRY =================
        ccw_steps = [
            ("ccw_2000_start", -2000, 2000, 3.0),
            ("ccw_3000_up",    -3000, 3000, 2.2),
            ("ccw_4000_up",    -4000, 4000, 2.2),
            ("ccw_5000_up",    -5000, 5000, 2.2),
            ("ccw_3000_dn",    -3000, 3000, 2.2),
            ("ccw_2000_dn",    -2000, 2000, 2.2),
        ]
        tel4, foc4, msg4 = [], [], []
        t0 = time.monotonic()
        ab4 = None
        for tag, signed_tgt, cmd_rpm, dur in ccw_steps:
            daq.send(P.build_foc_rpm(cmd_rpm, 1, P.FOC_SENSOR_OBSERVER))
            ab4 = daq.record_segment(dur, tag, t0, tel4, foc4, msg4, limits=SafetyLimits(), keep_alive=True)
            if ab4 is not None:
                print(f"  [EXP 04] CCW aborted at {tag}: {ab4}")
                break
        daq.stop_and_clear()

        ccw_plateaus = []
        print("\n=== EXP 04: CCW SYMMETRY SUMMARY ===")
        for tag, signed_tgt, _, _ in ccw_steps:
            st = plateau_stats(tel4, foc4, tag, signed_tgt)
            if st:
                ccw_plateaus.append(st)
                print(
                    f"  {tag:14s} | RPM={st['rpm_mean']:+7.1f} (err {st['rpm_err']:+5.1f}, sd {st['rpm_stdev']:4.1f}) | "
                    f"Itot={st['itot_mean_ma']:5.1f}mA ({st['p_in_w']:.2f}W) | Id={st['id_mean_ma']:+5.0f} Iq={st['iq_mean_ma']:+5.0f}mA"
                )
        first_closed_ccw = next((r["host_t_s"] for r in foc4 if r["state"] == 5), None)
        save_experiment(
            "04_ccw_symmetry",
            tel4,
            foc4,
            {
                "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S"),
                "aborted": ab4,
                "startup_to_closed_s": first_closed_ccw,
                "plateaus": ccw_plateaus,
            },
        )


if __name__ == "__main__":
    main()
