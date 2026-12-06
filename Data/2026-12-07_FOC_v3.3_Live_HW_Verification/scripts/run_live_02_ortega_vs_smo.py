"""Live HW Test 2: Ortega (sensor=1) vs SMO (sensor=3) on Exact 6-Step Speed Profile + CCW Symmetry."""
from __future__ import annotations

import statistics
import time

from live_daq import LiveDaq, P, SafetyLimits, save_experiment

PROFILE_STEPS = [2200, 3200, 4200, 2600, 3600, 2000]
HOLD_FIRST_S = 2.8
HOLD_STEP_S = 2.2


def run_profile(daq: LiveDaq, name: str, sensor: int) -> dict:
    tel_rows: list[dict] = []
    foc_rows: list[dict] = []
    msgs: list[tuple[float, str]] = []

    daq.stop_and_clear()
    daq.cmd_wait_reply(P.build_limit(10000, 9000, 15500, 600), 0.25)
    cfg_r = daq.cmd_wait_reply(P.build_foc_cfg(7, 105, 25, 895, 250, 6000, 2000), 0.25)
    pi_r = daq.cmd_wait_reply(P.build_foc_pi(2000, 12000), 0.25)
    adv_r = daq.cmd_wait_reply(P.build_foc_adv(6000, 0, 12800, 13600, True), 0.25)
    daq.cmd_wait_reply(P.build_stream(20), 0.2)

    t0 = time.monotonic()
    aborted = None
    plateaus = []

    for idx, rpm in enumerate(PROFILE_STEPS):
        tag = f"step_{idx}_{rpm}"
        r = daq.cmd_wait_reply(P.build_foc_rpm(rpm, 0, sensor), 0.12)
        if not any(x.startswith("OK,FOC_RPM") for x in r):
            aborted = f"CMD_REJECT:{r}"
            break
        dur = HOLD_FIRST_S if idx == 0 else HOLD_STEP_S
        ab = daq.record_segment(dur, tag, t0, tel_rows, foc_rows, msgs, SafetyLimits())
        if ab:
            aborted = f"{tag}:{ab}"
            break
        # Steady-state second half of plateau
        pf = [x for x in foc_rows if x["phase"] == tag]
        pt = [x for x in tel_rows if x["phase"] == tag]
        ss_f = pf[len(pf) // 2:] if len(pf) >= 6 else pf
        ss_t = pt[len(pt) // 2:] if len(pt) >= 6 else pt
        if ss_f and ss_t:
            rpm_mean = statistics.mean(abs(x["rpm"]) for x in ss_f)
            rpm_sd = statistics.stdev(abs(x["rpm"]) for x in ss_f) if len(ss_f) > 2 else 0.0
            vbus_mean = statistics.mean(x["vbus_mv"] for x in ss_t)
            vbus_max = max(x["vbus_mv"] for x in pt)
            vbus_min = min(x["vbus_mv"] for x in pt)
            itot_mean = statistics.mean(x["itot_ma"] for x in ss_t)
            id_mean = statistics.mean(x["id_ma"] for x in ss_f)
            iq_mean = statistics.mean(x["iq_ma"] for x in ss_f)
            lck_pct = 100.0 * sum(x["obs_locked"] for x in ss_f) / len(ss_f)
            plateaus.append({
                "target_rpm": rpm,
                "rpm_mean": round(rpm_mean, 1),
                "rpm_err": round(rpm_mean - rpm, 1),
                "rpm_stdev": round(rpm_sd, 1),
                "vbus_mean_mv": round(vbus_mean, 1),
                "vbus_max_mv": vbus_max,
                "vbus_min_mv": vbus_min,
                "itot_mean_ma": round(itot_mean, 1),
                "p_in_w": round(vbus_mean * itot_mean * 1e-6, 3),
                "id_mean_ma": round(id_mean, 1),
                "iq_mean_ma": round(iq_mean, 1),
                "locked_pct": round(lck_pct, 1),
            })

    daq.stop_and_clear()

    # Also test CCW -3000 RPM symmetry
    ccw_summary: dict = {}
    if not aborted:
        time.sleep(0.5)
        daq.cmd_wait_reply(P.build_stream(20), 0.2)
        r_ccw = daq.cmd_wait_reply(P.build_foc_rpm(3000, 1, sensor), 0.12)
        ab_ccw = daq.record_segment(2.8, "ccw_3000", t0, tel_rows, foc_rows, msgs, SafetyLimits())
        cf = [x for x in foc_rows if x["phase"] == "ccw_3000"]
        ct = [x for x in tel_rows if x["phase"] == "ccw_3000"]
        ss_cf = cf[len(cf) // 2:] if len(cf) >= 6 else cf
        ss_ct = ct[len(ct) // 2:] if len(ct) >= 6 else ct
        if ss_cf and ss_ct:
            ccw_summary = {
                "cmd": r_ccw,
                "aborted": ab_ccw,
                "rpm_mean": round(statistics.mean(x["rpm"] for x in ss_cf), 1),
                "rpm_stdev": round(statistics.stdev(x["rpm"] for x in ss_cf), 1) if len(ss_cf) > 2 else 0.0,
                "p_in_w": round(statistics.mean(x["vbus_mv"] for x in ss_ct) * statistics.mean(x["itot_ma"] for x in ss_ct) * 1e-6, 3),
                "locked_pct": round(100.0 * sum(x["obs_locked"] for x in ss_cf) / len(ss_cf), 1),
            }
        daq.stop_and_clear()

    mae = round(statistics.mean(abs(p["rpm_err"]) for p in plateaus), 2) if plateaus else None
    avg_sd = round(statistics.mean(p["rpm_stdev"] for p in plateaus), 2) if plateaus else None
    vbus_pk = max((p["vbus_max_mv"] for p in plateaus), default=0)
    vbus_lo = min((p["vbus_min_mv"] for p in plateaus), default=0)
    summary = {
        "observer": name,
        "sensor": sensor,
        "cfg": cfg_r,
        "pi": pi_r,
        "adv": adv_r,
        "aborted": aborted,
        "mae_rpm": mae,
        "avg_stdev_rpm": avg_sd,
        "vbus_peak_mv": vbus_pk,
        "vbus_min_mv": vbus_lo,
        "plateaus": plateaus,
        "ccw_3000": ccw_summary,
    }
    out = save_experiment(f"02_profile_{name.lower()}", tel_rows, foc_rows, summary)
    print(f"\n=== [{name}] aborted={aborted} | MAE={mae} RPM | avg_sd={avg_sd} RPM | Vbus=[{vbus_lo}..{vbus_pk}] mV ===")
    for p in plateaus:
        print(f"  tgt={p['target_rpm']:4d} -> {p['rpm_mean']:6.1f} ± {p['rpm_stdev']:4.1f} RPM | "
              f"P={p['p_in_w']:5.2f} W | Id={p['id_mean_ma']:+6.1f} Iq={p['iq_mean_ma']:+6.1f} mA | "
              f"Vbus=[{p['vbus_min_mv']}..{p['vbus_max_mv']}] | lock={p['locked_pct']:.0f}%")
    print(f"  CCW -3000: {ccw_summary}")
    print(f"  Saved -> {out}")
    return summary


def main() -> None:
    with LiveDaq() as daq:
        print(f"Connected to {daq.port}")
        daq.cmd_wait_reply(P.build_cal_zero(), 0.7)
        s_ort = run_profile(daq, "Ortega", P.FOC_SENSOR_OBSERVER)
        time.sleep(0.8)
        s_smo = run_profile(daq, "SMO", P.FOC_SENSOR_SMO)


if __name__ == "__main__":
    main()
