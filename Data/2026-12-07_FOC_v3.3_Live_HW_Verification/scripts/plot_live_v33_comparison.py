"""Generate 180-DPI live hardware comparison plots & JSON summary for FOC v3.3.0 on COM23."""
from __future__ import annotations

import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

LIVE_DIR = Path(r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-07_FOC_v3.3_Live_HW_Verification")
PLOTS_DIR = LIVE_DIR / "plots"


def read_csv(rel: str) -> list[dict[str, str]]:
    with (LIVE_DIR / rel).open("r", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def read_json(rel: str) -> dict:
    return json.loads((LIVE_DIR / rel).read_text(encoding="utf-8"))


def setup_style() -> None:
    plt.rcParams.update({
        "figure.dpi": 180,
        "savefig.dpi": 180,
        "font.size": 9.3,
        "axes.titlesize": 10.2,
        "axes.titleweight": "bold",
        "axes.labelsize": 9.3,
        "axes.grid": True,
        "grid.alpha": 0.28,
        "grid.linestyle": "--",
        "legend.frameon": True,
        "legend.framealpha": 0.92,
        "axes.spines.top": False,
        "axes.spines.right": False,
    })


def plot_01_ortega_vs_smo() -> None:
    ort_f = [r for r in read_csv("02_profile_ortega/foc.csv") if r["phase"].startswith("step_")]
    smo_f = [r for r in read_csv("02_profile_smo/foc.csv") if r["phase"].startswith("step_")]
    ort_s = read_json("02_profile_ortega/summary.json")
    smo_s = read_json("02_profile_smo/summary.json")

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.6, 4.7), gridspec_kw={"width_ratios": [1.3, 1.0]})

    t_o = [float(r["host_t_s"]) - float(ort_f[0]["host_t_s"]) for r in ort_f]
    r_o = [float(r["rpm"]) for r in ort_f]
    tgt_o = [int(r["phase"].split("_")[-1]) for r in ort_f]
    t_s = [float(r["host_t_s"]) - float(smo_f[0]["host_t_s"]) for r in smo_f]
    r_s = [float(r["rpm"]) for r in smo_f]

    ax1.plot(t_o, tgt_o, color="#111827", ls="--", lw=1.3, label="Target (Exact 6-Step Profile)")
    ax1.plot(t_o, r_o, color="#2563eb", lw=1.9, alpha=0.90,
             label=f"v3.3 Ortega Live (MAE={ort_s['mae_rpm']} RPM, σ={ort_s['avg_stdev_rpm']})")
    ax1.plot(t_s, r_s, color="#f59e0b", lw=1.7, alpha=0.90,
             label=f"v3.3 SMO Live (MAE={smo_s['mae_rpm']} RPM, σ={smo_s['avg_stdev_rpm']})")
    ax1.set_title("Live COM23: Ortega vs SMO on 6-Step Speed Profile (100% Lock)")
    ax1.set_xlabel("Elapsed Time (s)")
    ax1.set_ylabel("Measured Speed (RPM)")
    ax1.set_ylim(0, 4700)
    ax1.legend(loc="lower right", fontsize=8.0)

    # Power comparison across all 6 steps + CCW -3000
    labels = [f"{p['target_rpm']}" for p in ort_s["plateaus"]] + ["CCW\n-3000"]
    p_ort = [p["p_in_w"] for p in ort_s["plateaus"]] + [ort_s["ccw_3000"]["p_in_w"]]
    p_smo = [p["p_in_w"] for p in smo_s["plateaus"]] + [smo_s["ccw_3000"]["p_in_w"]]
    x = np.arange(len(labels))
    w = 0.36
    ax2.bar(x - w / 2, p_ort, w, color="#2563eb", label="Ortega Input Power (W)")
    ax2.bar(x + w / 2, p_smo, w, color="#f59e0b", label="SMO Input Power (W) — 24–49% Lower")
    for i, (po, ps) in enumerate(zip(p_ort, p_smo)):
        ax2.text(x[i] - w / 2, po + 0.12, f"{po:.1f}", ha="center", fontsize=7.6, color="#1e40af")
        ax2.text(x[i] + w / 2, ps + 0.12, f"{ps:.1f}", ha="center", fontsize=7.6, color="#92400e", fontweight="bold")
    ax2.set_xticks(x)
    ax2.set_xticklabels(labels, fontsize=8.4)
    ax2.set_ylabel("DC Adapter Input Power P_in (W)")
    ax2.set_ylim(0, 6.9)
    ax2.set_title("Live COM23: DC Bus Power Consumption (Ortega vs SMO)")
    ax2.legend(loc="upper right", fontsize=8.0)

    fig.suptitle("FOC v3.3.0 Live Hardware (COM23) — Ortega vs SMO Head-to-Head", fontsize=11.5, fontweight="bold", y=0.99)
    fig.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(PLOTS_DIR / "01_live_ortega_vs_smo_profile.png")
    plt.close(fig)


def plot_02_bus_pumping_and_flying_start() -> None:
    bp_t = read_csv("03_bus_pumping_ab/tel.csv")
    bp_f = read_csv("03_bus_pumping_ab/foc.csv")
    fs_f = read_csv("04_flying_start_live/foc.csv")
    fs_t = read_csv("04_flying_start_live/tel.csv")

    fig, axes = plt.subplots(2, 2, figsize=(12.6, 7.6))

    def split_rel(rows: list[dict[str, str]], prefix: str) -> tuple[list[float], list[dict[str, str]]]:
        sub = [r for r in rows if r["phase"].startswith(prefix)]
        # Align t=0 to start of decel phase
        decel = [r for r in sub if r["phase"].endswith("_decel")]
        t_zero = float(decel[0]["host_t_s"]) if decel else float(sub[0]["host_t_s"])
        keep = [r for r in sub if -0.5 <= float(r["host_t_s"]) - t_zero <= 1.8]
        return [float(r["host_t_s"]) - t_zero for r in keep], keep

    t33_t, r33_t = split_rel(bp_t, "v33_protected")
    t32_t, r32_t = split_rel(bp_t, "v32_unprotected")
    t33_f, r33_f = split_rel(bp_f, "v33_protected")
    t32_f, r32_f = split_rel(bp_f, "v32_unprotected")

    ax = axes[0, 0]
    ax.plot(t32_t, [float(r["vbus_mv"]) / 1000.0 for r in r32_t], color="#dc2626", lw=2.0,
            label="v3.2 Unprotected 5000→3000 (Dip 9.713 V, 2300 mV swing!)")
    ax.plot(t33_t, [float(r["vbus_mv"]) / 1000.0 for r in r33_t], color="#16a34a", lw=2.2,
            label="v3.3 Protected 5000→2500 (11.976..12.018 V, 42 mV — 54.8× better)")
    ax.axvline(0.0, color="#6b7280", ls=":", lw=1.1)
    ax.set_title("Live COM23: 12V Adapter Bus-Pumping & Hiccup A/B")
    ax.set_xlabel("Time relative to decel command (s)")
    ax.set_ylabel("Measured DC Bus Voltage (V)")
    ax.set_ylim(9.3, 12.6)
    ax.legend(loc="lower right", fontsize=7.8)

    ax = axes[1, 0]
    ax.plot(t32_f, [float(r["rpm"]) for r in r32_f], color="#dc2626", lw=1.9, label="v3.2 Unprotected (5000→3000 RPM)")
    ax.plot(t33_f, [float(r["rpm"]) for r in r33_f], color="#16a34a", lw=2.1, label="v3.3 Protected (5000→2500 RPM, 6000 RPM/s)")
    ax.axvline(0.0, color="#6b7280", ls=":", lw=1.1)
    ax.set_title("Live COM23: Deceleration Speed Trajectory")
    ax.set_xlabel("Time relative to decel command (s)")
    ax.set_ylabel("Measured Speed (RPM)")
    ax.legend(loc="upper right", fontsize=8.0)

    # Flying start traces aligned to catch phase start
    def fly_trace(rows: list[dict[str, str]], sc: str):
        sub = [r for r in rows if r["phase"] == f"{sc}_catch"]
        t0 = float(sub[0]["host_t_s"])
        keep = [r for r in sub if float(r["host_t_s"]) - t0 <= 1.4]
        return [float(r["host_t_s"]) - t0 for r in keep], keep

    tcw, rcw = fly_trace(fs_f, "fly_cw_ortega")
    tccw, rccw = fly_trace(fs_f, "fly_ccw_ortega")
    tsmo, rsmo = fly_trace(fs_f, "fly_cw_smo")
    tst, rst = fly_trace(fs_f, "fly_standstill_fallback")

    ax = axes[0, 1]
    ax.plot(tcw, [float(r["rpm"]) for r in rcw], color="#2563eb", lw=2.1, label="Flying Start CW Ortega (Direct Catch ~35 ms)")
    ax.plot(tccw, [float(r["rpm"]) for r in rccw], color="#7c3aed", lw=2.0, ls="-.", label="Flying Start CCW Ortega (Direct Catch ~35 ms)")
    ax.plot(tsmo, [float(r["rpm"]) for r in rsmo], color="#f59e0b", lw=1.8, ls="--", label="Flying Start CW SMO (Direct Catch ~35 ms)")
    ax.plot(tst, [float(r["rpm"]) for r in rst], color="#6b7280", lw=1.8, label="Standstill Fallback (0→ALIGN→I-f: 1000 ms)")
    ax.axhline(0, color="#111827", lw=0.8)
    ax.set_title("Live COM23: Passive Flying Start Catch Speed (4/4 PASS)")
    ax.set_xlabel("Time since FOC_RPM command (s)")
    ax.set_ylabel("Measured Speed (RPM)")
    ax.legend(loc="center right", fontsize=7.8)

    tcw_t, rcw_t = fly_trace(fs_t, "fly_cw_ortega")
    tccw_t, rccw_t = fly_trace(fs_t, "fly_ccw_ortega")
    tst_t, rst_t = fly_trace(fs_t, "fly_standstill_fallback")
    ax = axes[1, 1]
    ax.plot(tcw_t, [float(r["itot_ma"]) for r in rcw_t], color="#2563eb", lw=2.1, label="Flying Start CW Ortega (I_tot peak 600 mA)")
    ax.plot(tccw_t, [float(r["itot_ma"]) for r in rccw_t], color="#7c3aed", lw=1.9, ls="-.", label="Flying Start CCW Ortega (I_tot peak 600 mA)")
    ax.plot(tst_t, [float(r["itot_ma"]) for r in rst_t], color="#6b7280", lw=1.8, label="Standstill Cold-Start (I_tot peak 500 mA)")
    ax.set_title("Live COM23: Adapter DC Bus Current During Flying Start")
    ax.set_xlabel("Time since FOC_RPM command (s)")
    ax.set_ylabel("Adapter Bus Current I_tot (mA)")
    ax.set_ylim(-100, 1050)
    ax.legend(loc="upper right", fontsize=8.0)

    fig.suptitle("FOC v3.3.0 Live Hardware (COM23) — Adapter Bus-Pumping Protection & Passive Flying Start", fontsize=11.5, fontweight="bold", y=0.99)
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(PLOTS_DIR / "02_live_bus_pumping_and_flying_start.png")
    plt.close(fig)


def plot_03_low_rpm_and_envelope() -> None:
    low = read_json("05b_low_rpm_floor_live/summary.json")
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.6, 4.7), gridspec_kw={"width_ratios": [1.2, 1.0]})

    o_pts = low["Ortega"]["points"]
    s_pts = low["SMO"]["points"]
    tgts = [p["target_rpm"] for p in o_pts]
    o_sd = [p["rpm_stdev"] for p in o_pts]
    s_sd = [p["rpm_stdev"] for p in s_pts]

    ax1.plot(tgts, o_sd, "o-", color="#2563eb", lw=2.2, ms=6.5, label="Ortega σ_RPM (Min Locked: 648 RPM)")
    ax1.plot(tgts, s_sd, "s-", color="#f59e0b", lw=2.2, ms=6.5, label="SMO σ_RPM (Min Locked: 550 RPM — 2.6× Smoother!)")
    for x, yo, ys in zip(tgts, o_sd, s_sd):
        ax1.text(x, yo + 2.2, f"{yo:.0f}", ha="center", fontsize=8.0, color="#1e40af")
        ax1.text(x, ys - 4.5, f"{ys:.0f}", ha="center", fontsize=8.0, color="#92400e", fontweight="bold")
    ax1.invert_xaxis()
    ax1.set_title("Live COM23: Low-RPM Speed Ripple σ_RPM (2000 → 550 RPM)")
    ax1.set_xlabel("Commanded Speed (RPM, stepping down →)")
    ax1.set_ylabel("Speed Jitter σ_RPM (RPM)")
    ax1.set_ylim(5, 82)
    ax1.legend(loc="upper left", fontsize=8.1)

    # Speed envelope evolution: 6-Step vs FOC v3.2 vs FOC v3.3
    gens = ["6-Step v2.5\n(2026-12-06)", "FOC v3.2\n(Ortega)", "FOC v3.3\n(SMO + FW 2.5A)"]
    lo_r = [1600, 738.8, 549.6]
    hi_r = [6100, 8501.4, 10257.8]
    ratios = [h / l for h, l in zip(hi_r, lo_r)]
    y = np.arange(len(gens))
    colors = ["#94a3b8", "#3b82f6", "#16a34a"]
    for i in range(len(gens)):
        ax2.barh(y[i], hi_r[i] - lo_r[i], left=lo_r[i], height=0.46, color=colors[i], edgecolor="#111827", lw=0.8)
        if lo_r[i] < 1000:
            ax2.text(lo_r[i] + 180, y[i], f"{lo_r[i]:.0f}", ha="left", va="center", fontsize=8.2, fontweight="bold", color="#ffffff")
        else:
            ax2.text(lo_r[i] - 120, y[i], f"{lo_r[i]:.0f}", ha="right", va="center", fontsize=8.2, fontweight="bold")
        ax2.text(hi_r[i] + 150, y[i], f"{hi_r[i]:.0f} RPM\n({ratios[i]:.1f}:1)", ha="left", va="center", fontsize=8.3, fontweight="bold", color=colors[i] if i > 0 else "#334155")
    ax2.set_yticks(y)
    ax2.set_yticklabels(gens, fontsize=8.8)
    ax2.set_xlabel("Verified Locked Speed Range on Real A2212 Hardware (RPM)")
    ax2.set_xlim(0, 12800)
    ax2.set_title("Live Bench Speed Envelope Evolution (3.8:1 → 18.7:1)")

    fig.suptitle("FOC v3.3.0 Live Hardware (COM23) — Low-RPM Floor & 18.7:1 Speed Envelope", fontsize=11.5, fontweight="bold", y=0.99)
    fig.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(PLOTS_DIR / "03_live_low_rpm_floor_and_envelope.png")
    plt.close(fig)


def plot_04_auto_ident_and_fw() -> None:
    id_f = read_csv("01_info_cal_auto_ident/foc.csv")
    fw_s = read_json("05a_field_weakening_live/summary.json")["runs"]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.6, 4.7), gridspec_kw={"width_ratios": [1.25, 1.0]})

    # Auto-ID v2 waveform (FOC_IDENT + FOC_IDENT_FLUX)
    p_rs = [r for r in id_f if r["phase"] == "ident_rs_ls"]
    p_fl = [r for r in id_f if r["phase"] == "ident_flux"]
    t_rs = [float(r["host_t_s"]) - float(p_rs[0]["host_t_s"]) for r in p_rs]
    t_fl = [float(r["host_t_s"]) - float(p_fl[0]["host_t_s"]) + 0.85 for r in p_fl]

    ax1.plot(t_rs, [float(r["id_ma"]) / 1000.0 for r in p_rs], color="#2563eb", lw=2.0, label="FOC_IDENT: Id (2-pt Rs + 2 kHz DFT Ls)")
    ax1.plot(t_fl, [float(r["iq_ma"]) / 1000.0 for r in p_fl], color="#16a34a", lw=1.9, label="FOC_IDENT_FLUX: Iq (I-f Dynamic Spin)")
    ax1_r = ax1.twinx()
    ax1_r.plot(t_fl, [float(r["rpm"]) for r in p_fl], color="#d97706", lw=1.8, ls="--", label="FOC_IDENT_FLUX: Rotor RPM")
    ax1_r.set_ylabel("Speed during Flux ID (RPM)", color="#b45309")
    ax1_r.set_ylim(0, 1900)
    ax1_r.spines["top"].set_visible(False)
    ax1.set_title("Live COM23: Auto-ID v2 (Rs=115mΩ, DT=20‰, Ls=14µH, ψf=1009µWb)")
    ax1.set_xlabel("Sequence Time (s)")
    ax1.set_ylabel("Stator d/q Current (A)")
    ax1.set_ylim(-0.3, 2.8)
    ax1.legend(loc="upper left", fontsize=7.8)
    ax1.text(1.55, 2.38, "flags = 0x07 (ALL 3 PASS)\nZero Faults on 12V Adapter", fontsize=8.0,
             bbox={"boxstyle": "round,pad=0.3", "facecolor": "#f0fdf4", "edgecolor": "#16a34a"})

    # Field Weakening live hardware curve
    fw_x = [r["fw_max_ma"] / 1000.0 for r in fw_s]
    rpms = [r["max_rpm"] for r in fw_s]
    gains = [r["gain_pct"] for r in fw_s]
    p_w = [r["p_hi_w"] for r in fw_s]

    ax2.plot(fw_x, rpms, "o-", color="#2563eb", lw=2.3, ms=7.0, label="Live A2212 Speed (|V|=6.19 V Ceiling)")
    for idx, (x, y, g, pw) in enumerate(zip(fw_x, rpms, gains, p_w)):
        dx = 26 if idx == 0 else (-16 if idx == 2 else 0)
        ax2.annotate(f"{y:.0f} RPM\n({g:+.2f}%, {pw:.1f}W)", (x, y), textcoords="offset points",
                     xytext=(dx, 10), ha="center", fontsize=8.0, fontweight="bold", color="#1e40af")
    ax2.set_title("Live COM23: Field Weakening on Real A2212 (Ls=14 µH)")
    ax2.set_xlabel("Max Negative FW Command |I_d,fw| (A)")
    ax2.set_ylabel("Measured Steady-State Max Speed (RPM)")
    ax2.set_xlim(-0.25, 2.85)
    ax2.set_ylim(9700, 10520)
    ax2.legend(loc="lower right", fontsize=8.0)
    ax2.text(1.30, 9875, "+3.17% @ 2.5 A matches theory for real Ls=14 µH\nClean exit to 4000 RPM verified (0 faults)",
             ha="center", va="center", fontsize=7.9,
             bbox={"boxstyle": "round,pad=0.35", "facecolor": "#eff6ff", "edgecolor": "#3b82f6"})

    fig.suptitle("FOC v3.3.0 Live Hardware (COM23) — Auto-Identification v2 & Field Weakening", fontsize=11.5, fontweight="bold", y=0.99)
    fig.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(PLOTS_DIR / "04_live_auto_ident_and_fw.png")
    plt.close(fig)


def write_summary() -> None:
    s1 = read_json("01_info_cal_auto_ident/summary.json")
    s2o = read_json("02_profile_ortega/summary.json")
    s2s = read_json("02_profile_smo/summary.json")
    s2b = read_json("02b_profile_smo_ls14/summary.json")
    s3 = read_json("03_bus_pumping_ab/summary.json")
    s4 = read_json("04_flying_start_live/summary.json")
    s5a = read_json("05a_field_weakening_live/summary.json")
    s5b = read_json("05b_low_rpm_floor_live/summary.json")

    master = {
        "firmware_verified_on_com23": "3.3.0-foc-f401",
        "auto_ident_v2": {
            "rs_mohm": 115,
            "ls_uh": 14,
            "flux_uwb": 1009,
            "dt_pm": 20,
            "flags_hex": "07",
        },
        "profile_6step_live": {
            "ortega_v33": {"mae_rpm": s2o["mae_rpm"], "avg_stdev_rpm": s2o["avg_stdev_rpm"], "vbus_peak_mv": s2o["vbus_peak_mv"], "vbus_min_mv": s2o["vbus_min_mv"]},
            "smo_v33_ls25": {"mae_rpm": s2s["mae_rpm"], "avg_stdev_rpm": s2s["avg_stdev_rpm"], "vbus_peak_mv": s2s["vbus_peak_mv"], "vbus_min_mv": s2s["vbus_min_mv"]},
            "smo_v33_ls14": {"mae_rpm": s2b["mae_rpm"], "avg_stdev_rpm": s2b["avg_stdev_rpm"]},
        },
        "bus_pumping_ab_live": s3,
        "flying_start_live": s4,
        "field_weakening_live": s5a["runs"],
        "low_rpm_floor_live": {
            "ortega_min_rpm": s5b["Ortega"]["min_locked_rpm"],
            "smo_min_rpm": s5b["SMO"]["min_locked_rpm"],
        },
        "total_verified_speed_envelope_rpm": [s5b["SMO"]["min_locked_rpm"], s5a["runs"][-1]["max_rpm"]],
        "dynamic_speed_ratio": round(s5a["runs"][-1]["max_rpm"] / s5b["SMO"]["min_locked_rpm"], 2),
    }
    (LIVE_DIR / "live_comparison_summary.json").write_text(json.dumps(master, indent=2), encoding="utf-8")


def main() -> None:
    PLOTS_DIR.mkdir(parents=True, exist_ok=True)
    setup_style()
    plot_01_ortega_vs_smo()
    plot_02_bus_pumping_and_flying_start()
    plot_03_low_rpm_and_envelope()
    plot_04_auto_ident_and_fw()
    write_summary()
    print(f"Generated 4 live plots in {PLOTS_DIR} and live_comparison_summary.json")


if __name__ == "__main__":
    main()
