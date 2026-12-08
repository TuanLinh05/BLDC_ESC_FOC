"""Generate 180-DPI engineering verification plots for FOC v3.6.2-foc-f401 Position Control (C99 SIL)."""
from __future__ import annotations

import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
RAW = ROOT / "raw"
PLOTS = ROOT / "plots"
PLOTS.mkdir(parents=True, exist_ok=True)

plt.rcParams.update({
    "font.size": 9.5,
    "axes.titlesize": 10.5,
    "axes.titleweight": "bold",
    "axes.labelsize": 9.5,
    "axes.grid": True,
    "grid.alpha": 0.28,
    "legend.fontsize": 8.5,
    "figure.facecolor": "white",
    "axes.facecolor": "#fbfcfe",
})


def load_csv(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def plot_tc1_extrapolator() -> None:
    sweep = load_csv(RAW / "tc1_extrapolator_sweep.csv")
    wave = load_csv(RAW / "tc1_extrapolator_wave_4000rpm.csv")

    rpm = np.array([float(r["rpm"]) for r in sweep])
    v35_rms = np.array([float(r["v35_rms_deg"]) for r in sweep])
    v35_max = np.array([float(r["v35_max_deg"]) for r in sweep])
    v36_rms = np.array([float(r["v36_rms_deg"]) for r in sweep])
    v36_max = np.array([float(r["v36_max_deg"]) for r in sweep])

    t_ms = np.array([float(r["t_ms"]) for r in wave])
    e35 = np.array([float(r["v35_err_deg"]) for r in wave])
    e36 = np.array([float(r["v36_err_deg"]) for r in wave])
    fresh = np.array([int(r["enc_fresh"]) for r in wave])

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.2, 4.6), dpi=180)
    fig.suptitle(
        "TC1 — MT6701 2 kHz I2C -> 16 kHz FOC Extrapolator A/B (7-PP A2212, 14-bit, 60 us lag, enc_dir=-1)",
        fontsize=11.5, fontweight="bold", y=0.98,
    )

    ax1.plot(rpm, v35_max, "o--", color="#d62728", lw=1.8, label="v3.5 Legacy Elec-PLL (Max err)")
    ax1.plot(rpm, v35_rms, "s-", color="#ff7f0e", lw=2.0, label="v3.5 Legacy Elec-PLL (RMS err)")
    ax1.plot(rpm, v36_max, "^--", color="#1f77b4", lw=1.8, label="v3.6.2 Mech-PLL + Extrap (Max err)")
    ax1.plot(rpm, v36_rms, "D-", color="#2ca02c", lw=2.2, label="v3.6.2 Mech-PLL + Extrap (RMS err)")
    ax1.axhline(6.0, color="#666", ls=":", lw=1.2, label="6 deg FOC torque-budget target")
    ax1.set_title("Electrical Phase Error vs Speed (1000–6000 RPM)")
    ax1.set_xlabel("Mechanical Speed (RPM)")
    ax1.set_ylabel("Electrical Angle Error |Δθe| (deg)")
    ax1.set_ylim(0, max(float(np.max(v35_max)) * 1.12, 20.0))
    ax1.legend(loc="upper left", framealpha=0.92)

    ax2.plot(t_ms, e35, color="#d62728", lw=1.6, alpha=0.85, label="v3.5 Legacy Elec-PLL Δθe(t)")
    ax2.plot(t_ms, e36, color="#2ca02c", lw=2.0, label="v3.6.2 Mech-PLL + Extrap Δθe(t)")
    for tf in t_ms[fresh == 1]:
        ax2.axvline(tf, color="#888", ls="--", lw=0.8, alpha=0.55)
    ax2.axhline(0.0, color="#333", lw=0.9)
    ax2.set_title("5 ms Zoom @ 4000 RPM (dashed lines = 2 kHz I2C fresh reads)")
    ax2.set_xlabel("Time (ms)")
    ax2.set_ylabel("Electrical Phase Error Δθe (deg)")
    ax2.legend(loc="upper right", framealpha=0.92)

    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.93))
    fig.savefig(PLOTS / "01_mt6701_1khz_extrapolator_ab.png", dpi=180)
    plt.close(fig)


def plot_tc2_steps() -> None:
    rows = load_csv(RAW / "tc2_position_steps.csv")
    by_step: dict[str, list[dict[str, str]]] = {}
    for r in rows:
        by_step.setdefault(r["step"], []).append(r)

    fig, axes = plt.subplots(2, 2, figsize=(12.2, 7.6), dpi=180)
    fig.suptitle(
        "TC2 — FOC v3.6.2 Multi-Turn Position Step Responses (16 kHz C99 SIL, 2 kHz 14-bit MT6701)",
        fontsize=11.5, fontweight="bold", y=0.98,
    )

    # Panel 1: Normalized small/medium steps (10 deg, 90 deg, 360 deg)
    ax = axes[0, 0]
    for key, lbl, col in (
        ("STEP_10", "+10° step", "#1f77b4"),
        ("STEP_90", "+90° step", "#2ca02c"),
        ("STEP_360", "+360° (1 turn)", "#ff7f0e"),
    ):
        pts = by_step[key]
        t = np.array([float(p["t_s"]) for p in pts])
        y = np.array([float(p["true_deg"]) for p in pts]) / float(pts[0]["target_deg"]) * 100.0
        ax.plot(t, y, lw=2.0, color=col, label=lbl)
    ax.axhline(100.0, color="#444", ls="--", lw=1.0, label="Target (100%)")
    ax.set_title("Normalized Step Response (10° / 90° / 360°)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Normalized Position (% of Target)")
    ax.set_xlim(0.0, 0.85)
    ax.set_ylim(-5, 132)
    ax.legend(loc="lower right", framealpha=0.92)

    # Panel 2: Multi-turn steps (+1080 deg & -540 deg)
    ax = axes[0, 1]
    for key, lbl, col, tgt in (
        ("STEP_1080", "+1080° (+3 turns)", "#1f77b4", 1080.0),
        ("STEP_M540", "-540° (-1.5 turns)", "#9467bd", -540.0),
    ):
        pts = by_step[key]
        t = np.array([float(p["t_s"]) for p in pts])
        y = np.array([float(p["true_deg"]) for p in pts])
        ax.plot(t, y, lw=2.1, color=col, label=lbl)
        ax.axhline(tgt, color=col, ls=":", lw=1.0, alpha=0.7)
    ax.set_title("Multi-Turn Positioning (+1080° & -540°)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Cumulative Shaft Angle (deg)")
    ax.legend(loc="center right", framealpha=0.92)

    # Panel 3: Velocity profile (square-root braking curve)
    ax = axes[1, 0]
    for key, lbl, col in (
        ("STEP_90", "+90°", "#2ca02c"),
        ("STEP_360", "+360°", "#ff7f0e"),
        ("STEP_1080", "+1080°", "#1f77b4"),
        ("STEP_M540", "-540°", "#9467bd"),
    ):
        pts = by_step[key]
        t = np.array([float(p["t_s"]) for p in pts])
        w = np.array([float(p["rpm"]) for p in pts])
        ax.plot(t, w, lw=1.8, color=col, label=lbl)
    ax.axhline(0.0, color="#444", lw=0.8)
    ax.set_title("Velocity Profile (Square-Root Braking Trajectory)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Speed (RPM)")
    ax.set_xlim(0.0, 1.2)
    ax.legend(loc="upper right", framealpha=0.92)

    # Panel 4: Steady-state settling error zoom (90 deg & 1080 deg)
    ax = axes[1, 1]
    for key, lbl, col in (
        ("STEP_10", "+10° err", "#1f77b4"),
        ("STEP_90", "+90° err", "#2ca02c"),
        ("STEP_360", "+360° err", "#ff7f0e"),
        ("STEP_1080", "+1080° err", "#d62728"),
    ):
        pts = by_step[key]
        t = np.array([float(p["t_s"]) for p in pts])
        err = np.array([float(p["true_deg"]) - float(p["target_deg"]) for p in pts])
        ax.plot(t, err, lw=1.8, color=col, label=lbl)
    ax.axhspan(-0.30, 0.30, color="#2ca02c", alpha=0.12, label="±0.30° precision band")
    ax.axhline(0.0, color="#333", lw=0.8)
    ax.set_title("Final Precision Settling Error Zoom")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Position Error (deg)")
    ax.set_ylim(-2.5, 2.5)
    ax.legend(loc="upper right", framealpha=0.92)

    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.94))
    fig.savefig(PLOTS / "02_position_step_responses.png", dpi=180)
    plt.close(fig)


def plot_tc3_disturbance() -> None:
    rows = load_csv(RAW / "tc3_holding_torque_disturbance.csv")
    t = np.array([float(r["t_s"]) for r in rows])
    load_mnm = np.array([float(r["t_load_mnm"]) for r in rows])
    deg = np.array([float(r["true_deg"]) for r in rows])
    iq = np.array([float(r["iq_a"]) for r in rows])
    id_a = np.array([float(r["id_a"]) for r in rows])
    hold = np.array([float(r["hold_a"]) for r in rows])

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11.2, 6.4), dpi=180, sharex=True)
    fig.suptitle(
        "TC3 — Static Holding Torque Disturbance Rejection @ 0 RPM (0 -> 12 mN·m External Load Step)",
        fontsize=11.5, fontweight="bold", y=0.98,
    )

    ax1.axvspan(0.20, 1.60, color="#ff7f0e", alpha=0.12, label="External Load = 12 mN·m (~1.26 A eq.)")
    ax1.plot(t, deg, color="#1f77b4", lw=2.0, label="Shaft Position θ_m (deg)")
    ax1.axhline(0.0, color="#333", ls="--", lw=1.0, label="Target Home (0.00°)")
    ax1.set_ylabel("Mechanical Angle (deg)")
    ax1.set_title("Deflection & Full Recovery to 0.0° Under Constant External Torque")
    ax1.legend(loc="lower right", framealpha=0.92)

    ax2.axvspan(0.20, 1.60, color="#ff7f0e", alpha=0.12)
    ax2.plot(t, iq, color="#d62728", lw=2.0, label="Iq actual (A)")
    ax2.plot(t, hold, "--", color="#2ca02c", lw=1.8, label="Holding Integrator (A)")
    ax2.plot(t, id_a, color="#7f7f7f", lw=1.4, label="Id actual (A, ~0 A MTPA)")
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("d-q Current (A)")
    ax2.set_title("Active Static Holding Current (Iq ≈ 1.25 A @ 0 RPM) & Zero d-Axis Flux Waste")
    ax2.legend(loc="upper right", framealpha=0.92)

    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.94))
    fig.savefig(PLOTS / "03_holding_torque_disturbance.png", dpi=180)
    plt.close(fig)


def plot_tc4_reversal_and_fault() -> None:
    rows = load_csv(RAW / "tc4_reversal_ovp_and_fault.csv")
    t = np.array([float(r["t_s"]) for r in rows])
    tgt = np.array([float(r["target_deg"]) for r in rows])
    deg = np.array([float(r["true_deg"]) for r in rows])
    rpm = np.array([float(r["rpm"]) for r in rows])
    vb = np.array([float(r["vbus_v"]) for r in rows])
    iq = np.array([float(r["iq_a"]) for r in rows])
    inv_on = np.array([int(r["inv_on"]) for r in rows])

    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(11.4, 7.8), dpi=180, sharex=True)
    fig.suptitle(
        "TC4 — Rapid 6-Turn Reversal (+1080° -> -1080° @ 3000 RPM) Bus-Pumping OVP & MT6701 Disconnect Cutoff",
        fontsize=11.3, fontweight="bold", y=0.98,
    )

    ax1.plot(t, tgt, "--", color="#666", lw=1.4, label="Target Angle (deg)")
    ax1.plot(t, deg, color="#1f77b4", lw=2.0, label="Actual Angle (deg)")
    ax1.axvline(2.80, color="#d62728", ls=":", lw=1.6, label="MT6701 Unplug Fault (t=2.80 s)")
    ax1.set_ylabel("Angle (deg)")
    ax1.set_title("Multi-Turn Trajectory & Mid-Motion Encoder Unplug Injection")
    ax1.legend(loc="upper right", framealpha=0.92)

    ax2.plot(t, rpm, color="#2ca02c", lw=1.8, label="Speed (RPM)")
    ax2.axvline(2.80, color="#d62728", ls=":", lw=1.6)
    ax2.set_ylabel("Speed (RPM)")
    ax2.set_title("Velocity & Torque Current (Instant Cutoff to 0 A on Disconnect)")
    ax2_r = ax2.twinx()
    ax2_r.plot(t, iq, color="#ff7f0e", lw=1.4, alpha=0.85, label="Iq (A)")
    ax2_r.set_ylabel("Iq (A)", color="#ff7f0e")
    ax2_r.grid(False)
    lines1, lbls1 = ax2.get_legend_handles_labels()
    lines2, lbls2 = ax2_r.get_legend_handles_labels()
    ax2.legend(lines1 + lines2, lbls1 + lbls2, loc="upper right", framealpha=0.92)

    ax3.plot(t, vb, color="#9467bd", lw=2.0, label="V_bus (12.01 V Adapter + 3000 uF)")
    ax3.axhline(12.8, color="#ff7f0e", ls="--", lw=1.1, label="Regen Taper Start (12.8 V)")
    ax3.axhline(13.6, color="#d62728", ls="--", lw=1.1, label="Regen Zero Limit (13.6 V)")
    ax3.axvline(2.80, color="#d62728", ls=":", lw=1.6)
    ax3.fill_between(t, 11.8, 14.0, where=(inv_on == 0), color="#d62728", alpha=0.12, label="Inverter OFF (Safe STALL Latch)")
    ax3.set_xlabel("Time (s)")
    ax3.set_ylabel("DC Bus Voltage (V)")
    ax3.set_ylim(11.8, 14.0)
    ax3.set_title("Diode-Blocked 12 V Adapter Bus Voltage & Instant 62.5 us Safety Shutdown")
    ax3.legend(loc="upper left", ncol=2, framealpha=0.92)

    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.94))
    fig.savefig(PLOTS / "04_multiturn_reversal_ovp_and_fault.png", dpi=180)
    plt.close(fig)


def plot_tc5_cogging() -> None:
    rows = load_csv(RAW / "tc5_12n14p_cogging_crest.csv")
    by_case: dict[str, list[dict[str, str]]] = {}
    for r in rows:
        by_case.setdefault(r["case"], []).append(r)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.2, 4.7), dpi=180)
    fig.suptitle(
        "TC5 (v3.6.2) — Bare A2212 Bell (J=2.2 ukg·m²) + Real 12N14P ±3.8 mN·m Cogging Crest Stabilization",
        fontsize=11.3, fontweight="bold", y=0.98,
    )

    for key, lbl, col in (
        ("CREST_90", "+90° Dead-on Unstable Crest (Kp=10)", "#d62728"),
        ("VALLEY_90", "+90° Stable Cogging Valley (Kp=10)", "#2ca02c"),
    ):
        pts = by_case[key]
        t = np.array([float(p["t_s"]) for p in pts])
        y = np.array([float(p["true_deg"]) for p in pts])
        ax1.plot(t, y, lw=2.0, color=col, label=lbl)
    ax1.axhline(90.0, color="#444", ls="--", lw=1.0, label="Target (90.00°)")
    ax1.set_title("Step Response on Worst-Case Unstable Cogging Crest")
    ax1.set_xlabel("Time (s)")
    ax1.set_ylabel("Mechanical Angle (deg)")
    ax1.set_xlim(0.0, 0.8)
    ax1.legend(loc="lower right", framealpha=0.92)

    for key, lbl, col in (
        ("CREST_90", "Unstable Crest +90° err (Kp=10)", "#d62728"),
        ("VALLEY_90", "Stable Valley +90° err (Kp=10)", "#2ca02c"),
        ("LOWKP5_360", "Lowered Kp=5.0 +360° err (0 dead-gap)", "#1f77b4"),
    ):
        pts = by_case[key]
        t = np.array([float(p["t_s"]) for p in pts])
        err = np.array([float(p["err_deg"]) for p in pts])
        ax2.plot(t, err, lw=1.8, color=col, label=lbl)
    ax2.axhspan(-0.25, 0.25, color="#2ca02c", alpha=0.14, label="±0.25° lock band")
    ax2.axhline(0.0, color="#333", lw=0.8)
    ax2.set_title("Steady-State Error Zoom (Zero Cogging Snap-Through!)")
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("Position Error (deg)")
    ax2.set_xlim(0.25, 1.50)
    ax2.set_ylim(-2.5, 2.5)
    ax2.legend(loc="upper right", framealpha=0.92)

    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.93))
    fig.savefig(PLOTS / "05_12n14p_cogging_crest_v361.png", dpi=180)
    plt.close(fig)


def main() -> None:
    plot_tc1_extrapolator()
    plot_tc2_steps()
    plot_tc3_disturbance()
    plot_tc4_reversal_and_fault()
    plot_tc5_cogging()
    summary = json.loads((ROOT / "verification_summary.json").read_text(encoding="utf-8"))
    print("PLOTS_OK:", json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
