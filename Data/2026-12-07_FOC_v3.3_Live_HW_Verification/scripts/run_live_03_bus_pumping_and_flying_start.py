"""Live HW Tests 2B, 3 & 4: SMO with real Ls=14uH, Adapter Bus-Pumping A/B, and Passive Flying Start."""
from __future__ import annotations

import statistics
import time

from live_daq import LiveDaq, P, SafetyLimits, save_experiment


def test_smo_with_real_ls(daq: LiveDaq) -> dict:
    """Test 2B: Re-run SMO with real FOC_IDENT Ls=14 uH, Rs=115 mOhm to verify ripple & MAE."""
    tel_rows: list[dict] = []
    foc_rows: list[dict] = []
    msgs: list[tuple[float, str]] = []

    daq.stop_and_clear()
    daq.cmd_wait_reply(P.build_limit(10000, 9000, 15500, 600), 0.25)
    daq.cmd_wait_reply(P.build_foc_cfg(7, 115, 14, 895, 250, 6000, 2000), 0.25)
    daq.cmd_wait_reply(P.build_foc_pi(2000, 12000), 0.25)
    daq.cmd_wait_reply(P.build_foc_adv(6000, 0, 12800, 13600, True), 0.25)
    daq.cmd_wait_reply(P.build_stream(20), 0.2)

    t0 = time.monotonic()
    aborted = None
    plateaus = []
    for idx, rpm in enumerate([2200, 3200, 4200, 2600, 3600, 2000]):
        tag = f"step_{idx}_{rpm}"
        r = daq.cmd_wait_reply(P.build_foc_rpm(rpm, 0, P.FOC_SENSOR_SMO), 0.12)
        if not any(x.startswith("OK,FOC_RPM") for x in r):
            aborted = f"CMD_REJECT:{r}"
            break
        dur = 2.6 if idx == 0 else 2.0
        ab = daq.record_segment(dur, tag, t0, tel_rows, foc_rows, msgs, SafetyLimits())
        if ab:
            aborted = f"{tag}:{ab}"
            break
        pf = [x for x in foc_rows if x["phase"] == tag]
        pt = [x for x in tel_rows if x["phase"] == tag]
        ss_f = pf[len(pf) // 2:] if len(pf) >= 6 else pf
        ss_t = pt[len(pt) // 2:] if len(pt) >= 6 else pt
        if ss_f and ss_t:
            rm = statistics.mean(abs(x["rpm"]) for x in ss_f)
            rsd = statistics.stdev(abs(x["rpm"]) for x in ss_f) if len(ss_f) > 2 else 0.0
            iq_sd = statistics.stdev(x["iq_ma"] for x in ss_f) if len(ss_f) > 2 else 0.0
            vm = statistics.mean(x["vbus_mv"] for x in ss_t)
            im = statistics.mean(x["itot_ma"] for x in ss_t)
            plateaus.append({
                "target_rpm": rpm,
                "rpm_mean": round(rm, 1),
                "rpm_err": round(rm - rpm, 1),
                "rpm_stdev": round(rsd, 1),
                "iq_stdev_ma": round(iq_sd, 1),
                "p_in_w": round(vm * im * 1e-6, 3),
                "locked_pct": round(100.0 * sum(x["obs_locked"] for x in ss_f) / len(ss_f), 1),
            })
    daq.stop_and_clear()
    mae = round(statistics.mean(abs(p["rpm_err"]) for p in plateaus), 2) if plateaus else None
    avg_sd = round(statistics.mean(p["rpm_stdev"] for p in plateaus), 2) if plateaus else None
    summary = {"aborted": aborted, "mae_rpm": mae, "avg_stdev_rpm": avg_sd, "plateaus": plateaus}
    save_experiment("02b_profile_smo_ls14", tel_rows, foc_rows, summary)
    print(f"\n=== [Test 2B: SMO Ls=14uH] aborted={aborted} | MAE={mae} RPM | avg_sd={avg_sd} RPM ===")
    for p in plateaus:
        print(f"  tgt={p['target_rpm']:4d} -> {p['rpm_mean']:6.1f} ± {p['rpm_stdev']:4.1f} RPM | "
              f"P={p['p_in_w']:5.2f} W | iq_sd={p['iq_stdev_ma']:5.1f} mA | lock={p['locked_pct']:.0f}%")
    return summary


def test_bus_pumping_ab(daq: LiveDaq) -> dict:
    """Test 3: Adapter Bus-Pumping A/B on real 12V adapter (5000 -> 2500/3000 RPM decel)."""
    tel_rows: list[dict] = []
    foc_rows: list[dict] = []
    msgs: list[tuple[float, str]] = []
    t0 = time.monotonic()
    results: dict = {}

    for mode_name, slew, rstart, rmax, rpm_hi, rpm_lo in (
        ("v33_protected", 6000, 12800, 13600, 5000, 2500),
        ("v32_unprotected", 0, 14800, 15200, 5000, 3000),
    ):
        daq.stop_and_clear()
        daq.cmd_wait_reply(P.build_limit(10000, 9000, 15500, 600), 0.25)
        daq.cmd_wait_reply(P.build_foc_cfg(7, 105, 25, 895, 250, 6000, 2000), 0.25)
        daq.cmd_wait_reply(P.build_foc_pi(2000, 12000), 0.25)
        daq.cmd_wait_reply(P.build_foc_adv(slew, 0, rstart, rmax, True), 0.25)
        daq.cmd_wait_reply(P.build_stream(20), 0.2)

        lim = SafetyLimits(vbus_min_mv=9000, vbus_max_mv=15200)
        daq.cmd_wait_reply(P.build_foc_rpm(rpm_hi, 0, P.FOC_SENSOR_OBSERVER), 0.12)
        ab1 = daq.record_segment(2.5, f"{mode_name}_up", t0, tel_rows, foc_rows, msgs, lim)
        ab2 = None
        if not ab1:
            daq.cmd_wait_reply(P.build_foc_rpm(rpm_lo, 0, P.FOC_SENSOR_OBSERVER), 0.08)
            ab2 = daq.record_segment(2.0, f"{mode_name}_decel", t0, tel_rows, foc_rows, msgs, lim)
        daq.stop_and_clear()

        dt_rows = [r for r in tel_rows if r["phase"] == f"{mode_name}_decel"]
        df_rows = [r for r in foc_rows if r["phase"] == f"{mode_name}_decel"]
        vmax = max((r["vbus_mv"] for r in dt_rows), default=0)
        vmin = min((r["vbus_mv"] for r in dt_rows), default=0)
        final_rpm = round(statistics.mean(r["rpm"] for r in df_rows[-10:]), 1) if len(df_rows) >= 10 else 0
        results[mode_name] = {
            "step": f"{rpm_hi}->{rpm_lo}",
            "slew_rpm_s": slew,
            "regen_band_mv": [rstart, rmax],
            "aborted": ab1 or ab2,
            "vbus_peak_mv": vmax,
            "vbus_min_mv": vmin,
            "vbus_swing_mv": vmax - vmin,
            "final_rpm": final_rpm,
        }
        print(f"=== [Test 3 Bus-Pumping {mode_name}] {rpm_hi}->{rpm_lo} | Vbus_peak={vmax} mV | Vbus_min={vmin} mV | swing={vmax-vmin} mV | final={final_rpm} RPM | ab={ab1 or ab2} ===")
        time.sleep(0.8)

    # Restore v3.3 safe defaults immediately
    daq.cmd_wait_reply(P.build_foc_adv(6000, 0, 12800, 13600, True), 0.25)
    save_experiment("03_bus_pumping_ab", tel_rows, foc_rows, results)
    return results


def test_flying_start(daq: LiveDaq) -> dict:
    """Test 4: Real Hardware Passive Flying Start (CW Ortega, CCW Ortega, CW SMO, Standstill fallback)."""
    tel_rows: list[dict] = []
    foc_rows: list[dict] = []
    msgs: list[tuple[float, str]] = []
    t0 = time.monotonic()
    results: dict = {}

    scenarios = [
        ("fly_cw_ortega", 3500, 0, P.FOC_SENSOR_OBSERVER, True),
        ("fly_ccw_ortega", 3500, 1, P.FOC_SENSOR_OBSERVER, True),
        ("fly_cw_smo", 3500, 0, P.FOC_SENSOR_SMO, True),
        ("fly_standstill_fallback", 2500, 0, P.FOC_SENSOR_OBSERVER, False),
    ]

    for sc_name, rpm_cmd, direction, sensor, do_pre_spin in scenarios:
        daq.stop_and_clear()
        daq.cmd_wait_reply(P.build_limit(10000, 9000, 15500, 600), 0.25)
        daq.cmd_wait_reply(P.build_foc_cfg(7, 105, 25, 895, 250, 6000, 2000), 0.25)
        daq.cmd_wait_reply(P.build_foc_pi(2000, 12000), 0.25)
        daq.cmd_wait_reply(P.build_foc_adv(6000, 0, 12800, 13600, True), 0.25)
        daq.cmd_wait_reply(P.build_stream(20), 0.2)

        ab_pre = None
        if do_pre_spin:
            daq.cmd_wait_reply(P.build_foc_rpm(rpm_cmd, direction, sensor), 0.12)
            ab_pre = daq.record_segment(2.2, f"{sc_name}_prespin", t0, tel_rows, foc_rows, msgs, SafetyLimits())
            # Issue STOP and let rotor coast freely for 120 ms (all 6 FETs OFF!)
            daq.send(P.build_stop())
            daq.record_segment(0.12, f"{sc_name}_coast", t0, tel_rows, foc_rows, msgs, SafetyLimits(), keep_alive=False)
        else:
            time.sleep(1.0)  # Ensure 0 RPM standstill

        t_cmd = time.monotonic()
        r_catch = daq.cmd_wait_reply(P.build_foc_rpm(rpm_cmd, direction, sensor), 0.04)
        ab_catch = daq.record_segment(1.8, f"{sc_name}_catch", t0, tel_rows, foc_rows, msgs, SafetyLimits())
        daq.stop_and_clear()

        cf = [r for r in foc_rows if r["phase"] == f"{sc_name}_catch"]
        ct = [r for r in tel_rows if r["phase"] == f"{sc_name}_catch"]
        states_seen = []
        for r in cf:
            if not states_seen or states_seen[-1] != r["state"]:
                states_seen.append(r["state"])
        direct_caught = (P.FOC_STATE_CLOSED_RPM in states_seen) and (P.FOC_STATE_ALIGN not in states_seen) and (P.FOC_STATE_IF_RAMP not in states_seen)
        # First CLOSED_RPM frame time relative to catch phase start
        t_first_closed_ms = None
        if cf:
            t_start_catch = cf[0]["host_t_s"]
            for r in cf:
                if r["state"] == P.FOC_STATE_CLOSED_RPM:
                    t_first_closed_ms = round((r["host_t_s"] - t_start_catch) * 1000.0, 1)
                    break
        itot_pk = max((abs(r["itot_ma"]) for r in ct), default=0)
        iph_pk = max((max(abs(r["iu_ma"]), abs(r["iv_ma"]), abs(r["iw_ma"])) for r in ct), default=0)
        final_rpm = round(statistics.mean(r["rpm"] for r in cf[-10:]), 1) if len(cf) >= 10 else 0
        results[sc_name] = {
            "cmd_reply": r_catch,
            "aborted": ab_pre or ab_catch,
            "states_sequence": states_seen,
            "direct_flying_caught": direct_caught,
            "to_closed_ms_approx": t_first_closed_ms,
            "itot_peak_ma": itot_pk,
            "iph_peak_ma": iph_pk,
            "final_rpm": final_rpm,
        }
        print(f"=== [Test 4 {sc_name}] states={states_seen} | direct_caught={direct_caught} | to_closed~{t_first_closed_ms} ms | Itot_pk={itot_pk} mA | Iph_pk={iph_pk} mA | final={final_rpm} RPM | ab={ab_pre or ab_catch} ===")
        time.sleep(0.8)

    save_experiment("04_flying_start_live", tel_rows, foc_rows, results)
    return results


def main() -> None:
    with LiveDaq() as daq:
        print(f"Connected to {daq.port}")
        daq.cmd_wait_reply(P.build_cal_zero(), 0.7)
        test_smo_with_real_ls(daq)
        test_bus_pumping_ab(daq)
        test_flying_start(daq)


if __name__ == "__main__":
    main()
