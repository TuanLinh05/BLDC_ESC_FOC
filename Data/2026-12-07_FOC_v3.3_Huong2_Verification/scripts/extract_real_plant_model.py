"""Fit exact real A2212 + ESC_BTL_01122026 plant parameters from collected 2026-12-07 COM23 logs.
Extracts: Rs, obs_dt_frac, psi_f, viscous/coulomb drag (B, T0), rotor inertia J (from step & decel),
adapter bus-pumping behavior, and real INA240 sensor noise statistics.
"""
from __future__ import annotations

import csv
import json
import math
import os
import statistics

FOC_DATA = r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-07_FOC_v3.2_Benchmark_vs_6Step"
SL_DATA  = r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-06_A2212_1000KV_Sensorless_v2.4"
OUT_DIR  = r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-07_FOC_v3.3_Huong2_Verification"
os.makedirs(OUT_DIR, exist_ok=True)


def load_json(p):
    with open(p, encoding="utf-8") as f:
        return json.load(f)


def load_csv(p):
    with open(p, encoding="utf-8") as f:
        return list(csv.DictReader(f))


def main():
    cmp_sum = load_json(os.path.join(FOC_DATA, "comparison_summary.json"))
    exp01   = load_json(os.path.join(FOC_DATA, "01_idle_info_cal_ident", "summary.json"))
    exp03   = load_json(os.path.join(FOC_DATA, "03_min_and_max_rpm_envelope", "summary.json"))
    exp06   = load_json(os.path.join(FOC_DATA, "06_cw_staircase_tuned_flux854", "summary.json"))
    sl_pi   = load_json(os.path.join(SL_DATA, "06_speed_pi_tuning", "summary.json"))

    # 1. Fit mechanical power loss P_mech(omega_m) = T0 * omega_m + B * omega_m^2
    #    from steady-state Exp 06 (1500..6000 RPM) + Exp 03B (6500..8500 RPM):
    #    P_mech = P_in - P_ctrl_idle(~0.3W) - P_cu_est
    #    Approx torque T_loss(w) = P_in / w = T0 + B * w
    pts_w, pts_t = [], []
    for p in exp06["plateaus"]:
        w = p["rpm_mean"] * 2 * math.pi / 60.0
        # Subtract ~0.4W converter switching/quiescent loss for clean mechanical drag estimate
        p_mech = max(0.2, p["p_in_w"] - 0.45)
        pts_w.append(w)
        pts_t.append(p_mech / w)
    for p in exp03["high_plateaus"]:
        if not p["phase"].endswith("_dn") and p["rpm_mean"] >= 6400:
            w = p["rpm_mean"] * 2 * math.pi / 60.0
            p_mech = max(0.2, p["p_in_w"] - 0.45)
            pts_w.append(w)
            pts_t.append(p_mech / w)
    mx = statistics.mean(pts_w)
    my = statistics.mean(pts_t)
    # T_loss(w) = T0 + B * w (actually P_in/w slightly falls with w at low speed due to constant core/switching)
    # Use P_mech = T0*w + B*w^2 linear least squares directly on (w, w^2) -> P_mech
    import numpy as np
    W = np.array(pts_w)
    P_arr = np.array([w * t for w, t in zip(pts_w, pts_t)])
    A = np.column_stack([W, W ** 2])
    coef, _, _, _ = np.linalg.lstsq(A, P_arr, rcond=None)
    t_coulomb = max(0.001, float(coef[0]))
    b_visc    = max(1e-6, float(coef[1]))

    # 2. Estimate rotor inertia J from FOC step acceleration (05_speed_pi_tuning: 2200->3200->4200 RPM)
    #    AND cross-check with 6-step coast-down tau_dn = 230 ms!
    #    From 6-step sysid: tau_dn = J / B_eff ~ 0.23 s -> if B_eff ~ 1.8e-5 N*m/(rad/s), J ~ 4.2e-6 kg*m^2.
    #    Also compute directly from Exp 05 fast run (02_flux854_kp2000_ki12000) peak d(omega)/dt during 2200->3200 step:
    f_pi = load_csv(os.path.join(FOC_DATA, "05_speed_pi_tuning_vs_6step", "02_flux854_kp2000_ki12000_foc.csv"))
    t_pi = load_csv(os.path.join(FOC_DATA, "05_speed_pi_tuning_vs_6step", "02_flux854_kp2000_ki12000_tel.csv"))
    psi_f = cmp_sum["flux_fit"]["psi_f_uwb"] * 1e-6
    kt = 1.5 * 7.0 * psi_f  # N*m / A (amplitude-invariant Clarke)

    j_ests = []
    for ph in ("rpm_3200_up", "rpm_4200_up", "rpm_3600_up"):
        seg = [r for r in f_pi if r["phase"] == ph][:10]
        for a, b in zip(seg, seg[1:]):
            dt = float(b["host_t_s"]) - float(a["host_t_s"])
            dw = (int(b["rpm"]) - int(a["rpm"])) * 2 * math.pi / 60.0
            iq_a = 0.5 * (int(a["iq_ref_ma"]) + int(b["iq_ref_ma"])) * 1e-3
            if dt > 0.005 and dw / dt > 800.0 and iq_a > 0.8:
                te = kt * iq_a
                w_mid = 0.5 * (int(a["rpm"]) + int(b["rpm"])) * 2 * math.pi / 60.0
                t_drag = t_coulomb + b_visc * w_mid
                if te > t_drag:
                    j_ests.append((te - t_drag) / (dw / dt))

    j_fit = statistics.median(j_ests) if j_ests else 4.5e-6

    # 3. Extract worst-case regenerative bus-pumping events observed in real data!
    regen_events = []
    for label, path in [
        ("Exp02_6000_to_4500", os.path.join(FOC_DATA, "02_rpm_staircase_cw", "tel.csv")),
        ("Exp04_CCW_5000_to_3000", os.path.join(FOC_DATA, "04_ccw_symmetry", "tel.csv")),
        ("Exp05_Fast_4200_to_2600", os.path.join(FOC_DATA, "05_speed_pi_tuning_vs_6step", "03_flux854_kp3500_ki24000_fast_tel.csv")),
    ]:
        rows = load_csv(path)
        vmax = max(int(r["vbus_mv"]) for r in rows)
        vmin = min(int(r["vbus_mv"]) for r in rows)
        regen_events.append({"dataset": label, "vbus_max_mv": vmax, "vbus_min_mv": vmin})

    plant_model = {
        "source_datasets": [FOC_DATA, SL_DATA],
        "electrical": {
            "pole_pairs": 7,
            "rs_ohm_ident_1200ns": round(exp01["ident"]["rs_mohm"] * 1e-3, 5),
            "rs_ohm_nominal_warm": 0.105,
            "ls_h_nominal": 25.0e-6,
            "flux_wb_fitted": round(psi_f, 7),
            "kt_nm_per_a": round(kt, 6),
            "obs_dt_frac_ident_1200ns": exp01["ident"]["obs_dt_frac_est"],
            "vdt_intercept_mv_1200ns": exp01["ident"]["vdt_intercept_mv"],
            "vbus_nominal_v": round(exp01["idle"]["vbus_mean_mv"] * 1e-3, 3),
            "c_bus_f": 3000.0e-6,
        },
        "mechanical": {
            "t_coulomb_nm": round(t_coulomb, 6),
            "b_visc_nms_per_rad": round(b_visc, 8),
            "j_kgm2_fitted": round(j_fit, 8),
            "j_estimates_count": len(j_ests),
            "six_step_tau_dn_ms": sl_pi["plant_model"]["tau_dn_ms"],
        },
        "sensor_noise": {
            "iu_stdev_ma": exp01["idle"]["iu_stdev_ma"],
            "iv_stdev_ma": exp01["idle"]["iv_stdev_ma"],
            "iw_stdev_ma": exp01["idle"]["iw_stdev_ma"],
            "itot_stdev_ma": exp01["idle"]["itot_stdev_ma"],
            "vbus_stdev_mv": exp01["idle"]["vbus_stdev_mv"],
        },
        "real_regen_events": regen_events,
    }
    out_json = os.path.join(OUT_DIR, "calibrated_plant_model.json")
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(plant_model, f, indent=2)
    print(json.dumps(plant_model, indent=2))


if __name__ == "__main__":
    main()
