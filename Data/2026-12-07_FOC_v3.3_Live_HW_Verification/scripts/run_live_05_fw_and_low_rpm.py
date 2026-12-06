"""Live HW Test 5: Real Hardware Field Weakening (0 / 1.5 / 2.5 A) + Low-RPM Floor (Ortega vs SMO)."""
from __future__ import annotations

import math
import statistics
import time

from live_daq import LiveDaq, P, SafetyLimits, save_experiment


def test_field_weakening(daq: LiveDaq) -> dict:
    tel_rows: list[dict] = []
    foc_rows: list[dict] = []
    msgs: list[tuple[float, str]] = []
    t0 = time.monotonic()
    runs: list[dict] = []
    base_rpm = None

    for fw_ma in (0, 1500, 2500):
        daq.stop_and_clear()
        daq.cmd_wait_reply(P.build_limit(10000, 9000, 15500, 600), 0.25)
        daq.cmd_wait_reply(P.build_foc_cfg(7, 105, 25, 895, 250, 6000, 2000), 0.25)
        daq.cmd_wait_reply(P.build_foc_pi(2000, 12000), 0.25)
        adv_r = daq.cmd_wait_reply(P.build_foc_adv(6000, fw_ma, 12800, 13600, True), 0.25)
        daq.cmd_wait_reply(P.build_stream(20), 0.2)

        lim = SafetyLimits(vbus_min_mv=10000, vbus_max_mv=14500, itot_max_ma=7000, iph_max_ma=9500, rpm_max_abs=12500)
        # Spin up to 4000 RPM first, then push to 11000 RPM ceiling, then step cleanly back to 4000 RPM
        daq.cmd_wait_reply(P.build_foc_rpm(4000, 0, P.FOC_SENSOR_OBSERVER), 0.12)
        ab1 = daq.record_segment(2.0, f"fw{fw_ma}_warm", t0, tel_rows, foc_rows, msgs, lim)
        ab2 = None
        ab3 = None
        if not ab1:
            daq.cmd_wait_reply(P.build_foc_rpm(11000, 0, P.FOC_SENSOR_OBSERVER), 0.08)
            ab2 = daq.record_segment(2.8, f"fw{fw_ma}_hi", t0, tel_rows, foc_rows, msgs, lim)
        if not ab1 and not ab2:
            daq.cmd_wait_reply(P.build_foc_rpm(4000, 0, P.FOC_SENSOR_OBSERVER), 0.08)
            ab3 = daq.record_segment(2.0, f"fw{fw_ma}_exit", t0, tel_rows, foc_rows, msgs, lim)
        daq.stop_and_clear()

        hf = [r for r in foc_rows if r["phase"] == f"fw{fw_ma}_hi"]
        ht = [r for r in tel_rows if r["phase"] == f"fw{fw_ma}_hi"]
        ef = [r for r in foc_rows if r["phase"] == f"fw{fw_ma}_exit"]
        ss_h = hf[len(hf) // 2:] if len(hf) >= 10 else hf
        ss_ht = ht[len(ht) // 2:] if len(ht) >= 10 else ht
        ss_e = ef[len(ef) // 2:] if len(ef) >= 10 else ef

        rmax = round(statistics.mean(r["rpm"] for r in ss_h), 1) if ss_h else 0.0
        if fw_ma == 0 and rmax > 0:
            base_rpm = rmax
        gain = round(100.0 * (rmax - base_rpm) / base_rpm, 2) if (base_rpm and rmax > 0) else 0.0
        id_hi = round(statistics.mean(r["id_ma"] for r in ss_h), 1) if ss_h else 0.0
        iq_hi = round(statistics.mean(r["iq_ma"] for r in ss_h), 1) if ss_h else 0.0
        vmag_hi = round(statistics.mean(math.hypot(r["vd_mv"], r["vq_mv"]) for r in ss_h), 1) if ss_h else 0.0
        itot_hi = round(statistics.mean(r["itot_ma"] for r in ss_ht), 1) if ss_ht else 0.0
        vbus_hi = round(statistics.mean(r["vbus_mv"] for r in ss_ht), 1) if ss_ht else 0.0
        exit_rpm = round(statistics.mean(r["rpm"] for r in ss_e), 1) if ss_e else 0.0
        exit_id = round(statistics.mean(r["id_ma"] for r in ss_e), 1) if ss_e else 0.0

        rec = {
            "fw_max_ma": fw_ma,
            "adv_reply": adv_r,
            "aborted": ab1 or ab2 or ab3,
            "max_rpm": rmax,
            "gain_pct": gain,
            "id_hi_ma": id_hi,
            "iq_hi_ma": iq_hi,
            "vmag_hi_mv": vmag_hi,
            "itot_hi_ma": itot_hi,
            "p_hi_w": round(vbus_hi * itot_hi * 1e-6, 2),
            "exit_rpm": exit_rpm,
            "exit_id_ma": exit_id,
        }
        runs.append(rec)
        print(f"=== [Test 5A FW={fw_ma:4d} mA] max={rmax:7.1f} RPM ({gain:+5.2f}%) | Id={id_hi:+6.1f} mA | Iq={iq_hi:+6.1f} mA | "
              f"|V|={vmag_hi:.0f} mV | Itot={itot_hi:.0f} mA ({rec['p_hi_w']:.2f} W) | exit={exit_rpm:.0f} RPM (Id={exit_id:+.1f} mA) | ab={rec['aborted']} ===")
        time.sleep(1.0)

    daq.cmd_wait_reply(P.build_foc_adv(6000, 0, 12800, 13600, True), 0.25)
    summary = {"runs": runs}
    save_experiment("05a_field_weakening_live", tel_rows, foc_rows, summary)
    return summary


def test_low_rpm_floor(daq: LiveDaq) -> dict:
    tel_rows: list[dict] = []
    foc_rows: list[dict] = []
    msgs: list[tuple[float, str]] = []
    t0 = time.monotonic()
    summary: dict = {}

    for name, sensor in (("Ortega", P.FOC_SENSOR_OBSERVER), ("SMO", P.FOC_SENSOR_SMO)):
        daq.stop_and_clear()
        daq.cmd_wait_reply(P.build_limit(10000, 9000, 15500, 600), 0.25)
        daq.cmd_wait_reply(P.build_foc_cfg(7, 105, 25, 895, 250, 6000, 2000), 0.25)
        daq.cmd_wait_reply(P.build_foc_pi(2000, 12000), 0.25)
        daq.cmd_wait_reply(P.build_foc_adv(6000, 0, 12800, 13600, True), 0.25)
        daq.cmd_wait_reply(P.build_stream(20), 0.2)

        pts = []
        aborted = None
        for idx, rpm in enumerate([2000, 1500, 1200, 1000, 850, 750, 650, 550]):
            tag = f"{name.lower()}_{rpm}"
            daq.cmd_wait_reply(P.build_foc_rpm(rpm, 0, sensor), 0.10)
            dur = 2.4 if idx == 0 else 1.8
            ab = daq.record_segment(dur, tag, t0, tel_rows, foc_rows, msgs, SafetyLimits())
            pf = [r for r in foc_rows if r["phase"] == tag]
            ss = pf[len(pf) // 2:] if len(pf) >= 6 else pf
            if ss:
                rm = round(statistics.mean(r["rpm"] for r in ss), 1)
                rsd = round(statistics.stdev(r["rpm"] for r in ss), 1) if len(ss) > 2 else 0.0
                lck = round(100.0 * sum(r["obs_locked"] for r in ss) / len(ss), 1)
                pts.append({"target_rpm": rpm, "rpm_mean": rm, "rpm_stdev": rsd, "locked_pct": lck, "aborted": ab})
            if ab:
                aborted = f"{tag}:{ab}"
                break
        daq.stop_and_clear()
        locked_pts = [p for p in pts if p["locked_pct"] >= 90.0 and p["aborted"] is None]
        min_rpm = min((p["rpm_mean"] for p in locked_pts), default=None)
        summary[name] = {"min_locked_rpm": min_rpm, "aborted": aborted, "points": pts}
        print(f"=== [Test 5B Low-RPM {name}] min_locked_rpm={min_rpm} | aborted={aborted} ===")
        for p in pts:
            print(f"  tgt={p['target_rpm']:4d} -> {p['rpm_mean']:6.1f} ± {p['rpm_stdev']:5.1f} RPM | lock={p['locked_pct']:5.1f}% | ab={p['aborted']}")
        time.sleep(0.8)

    save_experiment("05b_low_rpm_floor_live", tel_rows, foc_rows, summary)
    return summary


def main() -> None:
    with LiveDaq() as daq:
        print(f"Connected to {daq.port}")
        daq.cmd_wait_reply(P.build_cal_zero(), 0.7)
        test_field_weakening(daq)
        test_low_rpm_floor(daq)


if __name__ == "__main__":
    main()
