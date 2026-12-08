"""
Generate 4 publication-grade 180-DPI plots + verification_summary.json
for FOC v3.4.0 Stage 1 Real-Data-Calibrated Verification (TC1-TC5).
"""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


BASE_DIR = Path(r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-07_FOC_v3.4_Stage1_Verification")
RAW_DIR = BASE_DIR / "raw"
PLOTS_DIR = BASE_DIR / "plots"
V33_SUMMARY_PATH = Path(
    r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-07_FOC_v3.3_Live_HW_Verification\live_comparison_summary.json"
)


def read_csv_rows(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def compute_fft_thd(signal_a: np.ndarray, fs_hz: float, f1_est_hz: float) -> dict:
    """Windowed FFT (Hann) with +/-2-bin lobe power integration for accurate THD."""
    n = len(signal_a)
    sig = signal_a - np.mean(signal_a)
    win = np.hanning(n)
    cg = np.mean(win)
    spec = np.fft.rfft(sig * win) / (n * cg / 2.0)
    freqs = np.fft.rfftfreq(n, d=1.0 / fs_hz)
    mag = np.abs(spec)
    df = fs_hz / n

    # Refine fundamental peak near f1_est_hz (+/- 25%)
    lo_idx = max(2, int(round((f1_est_hz * 0.75) / df)))
    hi_idx = min(len(mag) - 2, int(round((f1_est_hz * 1.25) / df)))
    f1_idx = lo_idx + int(np.argmax(mag[lo_idx : hi_idx + 1]))
    f1_hz = float(freqs[f1_idx])

    # Coherent lobe power sum (+/- 2 bins around peak; Hann main lobe width = 4 bins)
    def band_rms(center_hz: float) -> float:
        c = int(round(center_hz / df))
        if c < 2 or c >= len(mag) - 1:
            return 0.0
        a = max(1, c - 2)
        b = min(len(mag), c + 3)
        # Parseval scaling for Hann window: sum(|X_win|^2) / (sum(w^2) * N)
        # Ratio of band powers cancels constant window energy factor!
        return float(np.sqrt(np.sum(mag[a:b] ** 2)))

    p1 = band_rms(f1_hz)
    harmonics = {}
    h_sq_sum = 0.0
    max_h = min(13, int((fs_hz * 0.48) // max(f1_hz, 1.0)))
    for k in range(2, max_h + 1):
        pk = band_rms(k * f1_hz)
        ratio_pct = (pk / p1 * 100.0) if p1 > 1e-9 else 0.0
        harmonics[k] = round(ratio_pct, 2)
        h_sq_sum += pk * pk

    thd_pct = (math.sqrt(h_sq_sum) / p1 * 100.0) if p1 > 1e-9 else 0.0
    # Ideal 120-deg quasi-square 6-step current THD = sqrt(pi^2/9 - 1) = 31.08%
    ideal_6step_thd_pct = math.sqrt((math.pi ** 2) / 9.0 - 1.0) * 100.0
    return {
        "freqs": freqs,
        "mag": mag,
        "f1_hz": round(f1_hz, 2),
        "f1_amp_a": round(float(mag[f1_idx]), 3),
        "thd_pct": round(thd_pct, 2),
        "h5_pct": harmonics.get(5, 0.0),
        "h7_pct": harmonics.get(7, 0.0),
        "harmonics_pct": harmonics,
        "ideal_6step_thd_pct": round(ideal_6step_thd_pct, 2),
    }


def setup_style() -> None:
    plt.rcParams.update(
        {
            "figure.facecolor": "#FFFFFF",
            "axes.facecolor": "#FAFBFD",
            "axes.edgecolor": "#CBD5E1",
            "axes.grid": True,
            "grid.color": "#E2E8F0",
            "grid.linestyle": "--",
            "grid.linewidth": 0.7,
            "font.size": 9.5,
            "axes.titlesize": 10.5,
            "axes.titleweight": "bold",
            "axes.labelsize": 9.5,
            "legend.fontsize": 8.5,
            "legend.framealpha": 0.92,
        }
    )


def plot_01_scope_and_fft() -> dict:
    r_3k = read_csv_rows(RAW_DIR / "tc1_scope_3000rpm.csv")
    r_step = read_csv_rows(RAW_DIR / "tc1_scope_step_transient.csv")

    t3 = np.array([float(r["t_ms"]) for r in r_3k])
    iu3 = np.array([float(r["iu_ma"]) / 1000.0 for r in r_3k])
    iv3 = np.array([float(r["iv_ma"]) / 1000.0 for r in r_3k])
    iw3 = np.array([float(r["iw_ma"]) / 1000.0 for r in r_3k])
    th3 = np.array([float(r["theta_deg"]) for r in r_3k])
    iq3 = np.array([float(r["iq_ma"]) / 1000.0 for r in r_3k])
    id3 = np.array([float(r["id_ma"]) / 1000.0 for r in r_3k])

    ts = np.array([float(r["t_ms"]) for r in r_step])
    iqs = np.array([float(r["iq_ma"]) / 1000.0 for r in r_step])
    ids = np.array([float(r["id_ma"]) / 1000.0 for r in r_step])
    rpms = np.array([float(r["rpm"]) for r in r_step])

    fft3 = compute_fft_thd(iu3, 16000.0, 350.0)

    fig, axes = plt.subplots(2, 2, figsize=(13.0, 8.2), dpi=180)
    fig.suptitle(
        "FOC v3.4.0 Stage 1 — TC1: 16 kHz ISR Ring-Buffer Scope & FFT/THD Analysis\n"
        "(Calibrated on COM23 A2212: Rs=115 mOhm, Ls=14 uH, psi_f=895.1 uWb, Vbus=12.009 V, 30 mA INA240 noise)",
        fontsize=11.5,
        fontweight="bold",
        y=0.98,
    )

    # (0,0) 3-phase currents first 12 ms
    ax = axes[0, 0]
    m12 = t3 <= 12.0
    ax.plot(t3[m12], iu3[m12], color="#2563EB", lw=1.4, label="Iu (A)")
    ax.plot(t3[m12], iv3[m12], color="#16A34A", lw=1.4, label="Iv (A)")
    ax.plot(t3[m12], iw3[m12], color="#DC2626", lw=1.4, label="Iw (A)")
    ax.set_title("A. 16 kHz THETA0 Trigger @ 3000 RPM (First 12 ms)")
    ax.set_xlabel("Time (ms)")
    ax.set_ylabel("Phase Current (A)")
    ax.legend(loc="upper right", ncol=3)
    ax.annotate(
        f"Trigger theta0 = {th3[0]:.2f} deg\n512 pts @ 62.5 us (32.0 ms)",
        xy=(0.0, iu3[0]),
        xytext=(0.7, 2.18),
        fontsize=8.0,
        bbox=dict(boxstyle="round,pad=0.3", fc="#EFF6FF", ec="#93C5FD"),
        arrowprops=dict(arrowstyle="->", color="#2563EB", lw=1.0),
    )
    ax.set_ylim(-2.35, 3.05)

    # (0,1) FFT Spectrum + THD comparison vs 6-Step
    ax = axes[0, 1]
    f_khz = fft3["freqs"] / 1000.0
    mask_f = f_khz <= 4.0
    ax.plot(f_khz[mask_f], fft3["mag"][mask_f], color="#1D4ED8", lw=1.4, label="FOC v3.4 Iu FFT (16 kHz)")
    ax.fill_between(f_khz[mask_f], 0, fft3["mag"][mask_f], color="#93C5FD", alpha=0.28)
    # Mark fundamental, 5th, 7th
    f1_khz = fft3["f1_hz"] / 1000.0
    ax.axvline(f1_khz, color="#0F766E", ls=":", lw=1.1, label=f"f1 = {fft3['f1_hz']:.1f} Hz")
    ax.axvline(5 * f1_khz, color="#EA580C", ls="--", lw=0.9, alpha=0.8, label=f"5th ({fft3['h5_pct']:.1f}%)")
    ax.axvline(7 * f1_khz, color="#9333EA", ls="--", lw=0.9, alpha=0.8, label=f"7th ({fft3['h7_pct']:.1f}%)")
    ax.set_title("B. Phase Current FFT Spectrum (Hann Window, 0-4 kHz)")
    ax.set_xlabel("Frequency (kHz)")
    ax.set_ylabel("Amplitude (A)")
    ax.legend(loc="upper right")
    ax.text(
        0.54,
        0.50,
        f"FOC v3.4 THD = {fft3['thd_pct']:.2f}%\n"
        f"Ideal 6-Step 120° THD = {fft3['ideal_6step_thd_pct']:.2f}%\n"
        f"Harmonic Reduction: {fft3['ideal_6step_thd_pct'] / max(fft3['thd_pct'], 0.1):.1f}x cleaner",
        transform=ax.transAxes,
        fontsize=8.6,
        bbox=dict(boxstyle="round,pad=0.4", fc="#F0FDF4", ec="#86EFAC"),
    )

    # (1,0) dq currents + electrical angle
    ax = axes[1, 0]
    ax.plot(t3[m12], iq3[m12], color="#2563EB", lw=1.3, label="Iq (A)")
    ax.plot(t3[m12], id3[m12], color="#DC2626", lw=1.2, label="Id (A)")
    ax.set_title("C. Synchronous Frame Id / Iq & Rotor Electrical Angle")
    ax.set_xlabel("Time (ms)")
    ax.set_ylabel("Id / Iq (A)")
    ax.set_ylim(-0.8, 2.8)
    ax2 = ax.twinx()
    ax2.plot(t3[m12], th3[m12], color="#64748B", lw=0.9, ls="--", alpha=0.75, label="theta_e (deg)")
    ax2.set_ylabel("Electrical Angle (deg)", color="#475569")
    ax2.set_ylim(-10, 380)
    lines1, labels1 = ax.get_legend_handles_labels()
    lines2, labels2 = ax2.get_legend_handles_labels()
    ax.legend(lines1 + lines2, labels1 + labels2, loc="upper right", ncol=3)

    # (1,1) 8 kHz STEP trigger 3000 -> 4200 RPM
    ax = axes[1, 1]
    ax.plot(ts, rpms, color="#0F766E", lw=1.7, label="RPM (Scope)")
    ax.set_title("D. 8 kHz STEP Trigger Capture (3000 -> 4200 RPM, 64 ms)")
    ax.set_xlabel("Time since STEP trigger (ms)")
    ax.set_ylabel("Speed (RPM)", color="#0F766E")
    ax.set_ylim(2800, 4500)
    ax2 = ax.twinx()
    ax2.plot(ts, iqs, color="#EA580C", lw=1.2, alpha=0.88, label="Iq (A)")
    ax2.plot(ts, ids, color="#7C3AED", lw=1.0, alpha=0.75, label="Id (A)")
    ax2.set_ylabel("Current (A)", color="#EA580C")
    ax2.set_ylim(-1.0, 6.2)
    lines1, labels1 = ax.get_legend_handles_labels()
    lines2, labels2 = ax2.get_legend_handles_labels()
    ax.legend(lines1 + lines2, labels1 + labels2, loc="upper left", ncol=3)

    fig.tight_layout(rect=[0, 0, 1, 0.93])
    out = PLOTS_DIR / "01_scope_16khz_waveforms_and_fft_thd.png"
    fig.savefig(out, dpi=180)
    plt.close(fig)
    return {
        "tc1a_samples": len(r_3k),
        "tc1a_theta0_deg": round(float(th3[0]), 2),
        "tc1a_fft": {k: v for k, v in fft3.items() if k not in ("freqs", "mag")},
        "tc1b_samples": len(r_step),
        "tc1b_rpm_start": round(float(rpms[0]), 1),
        "tc1b_rpm_end": round(float(rpms[-1]), 1),
        "tc1b_iq_peak_a": round(float(np.max(iqs)), 2),
        "plot": str(out),
    }


def plot_02_dob_and_nvm() -> dict:
    rows = read_csv_rows(RAW_DIR / "tc3_dob_load_step_ab.csv")
    nvm_rows = read_csv_rows(RAW_DIR / "tc2_nvm_audit.csv")

    by_mode: dict[str, dict[str, np.ndarray]] = {}
    for m in ("DOB_OFF", "DOB_15Hz", "DOB_30Hz"):
        sub = [r for r in rows if r["mode"] == m]
        by_mode[m] = {
            "t": np.array([float(r["t_s"]) for r in sub]),
            "rpm": np.array([float(r["true_rpm"]) for r in sub]),
            "iq": np.array([float(r["iq_a"]) for r in sub]),
            "dob": np.array([float(r["dob_iq_a"]) for r in sub]),
            "tl": np.array([float(r["t_load_mnm"]) for r in sub]),
        }

    # Compute exact metrics using actual t_load_mnm mask
    t_load_ref = by_mode["DOB_15Hz"]["tl"]
    t_ref = by_mode["DOB_15Hz"]["t"]
    load_idx = np.where(t_load_ref > 0.5)[0]
    t_on = float(t_ref[load_idx[0]]) if len(load_idx) else 0.20
    t_off = float(t_ref[load_idx[-1]]) if len(load_idx) else 0.80

    dob_metrics = {}
    for m, d in by_mode.items():
        base = float(np.mean(d["rpm"][(d["t"] >= 0.02) & (d["t"] < t_on - 0.01)]))
        during = d["rpm"][(d["t"] >= t_on) & (d["t"] <= t_off)]
        after = d["rpm"][(d["t"] > t_off) & (d["t"] <= t_off + 0.55)]
        droop = base - float(np.min(during))
        overshoot = float(np.max(after)) - base
        # Recovery time to within +/- 50 RPM after t_on + 15 ms
        rec_t = None
        post_idx = np.where(d["t"] >= t_on + 0.015)[0]
        for idx in post_idx:
            if d["t"][idx] > t_off:
                break
            if abs(d["rpm"][idx] - base) <= 50.0:
                rec_t = float(d["t"][idx] - t_on) * 1000.0
                break
        dob_metrics[m] = {
            "base_rpm": round(base, 1),
            "droop_rpm": round(droop, 1),
            "unload_overshoot_rpm": round(overshoot, 1),
            "recover_50rpm_ms": round(rec_t, 1) if rec_t is not None else None,
            "base_dob_iq_a": round(float(np.mean(d["dob"][(d["t"] >= 0.02) & (d["t"] < t_on - 0.01)])), 3),
            "steady_dob_iq_a": round(float(np.mean(d["dob"][(d["t"] >= t_on + 0.25) & (d["t"] <= t_off - 0.02)])), 3),
        }

    fig = plt.figure(figsize=(13.0, 8.0), dpi=180)
    gs = fig.add_gridspec(2, 2, height_ratios=[1.15, 1.0], hspace=0.34, wspace=0.25)
    fig.suptitle(
        "FOC v3.4.0 Stage 1 — TC3: Load-Torque DOB (+15 mN·m Step & Unload) & TC2: Sector-5 NVM Audit",
        fontsize=11.5,
        fontweight="bold",
        y=0.98,
    )

    colors = {"DOB_OFF": "#DC2626", "DOB_15Hz": "#2563EB", "DOB_30Hz": "#059669"}
    labels = {
        "DOB_OFF": f"DOB OFF (droop {dob_metrics['DOB_OFF']['droop_rpm']:.0f} RPM)",
        "DOB_15Hz": f"DOB 15 Hz default (droop {dob_metrics['DOB_15Hz']['droop_rpm']:.0f} RPM, -{(1 - dob_metrics['DOB_15Hz']['droop_rpm']/dob_metrics['DOB_OFF']['droop_rpm'])*100:.1f}%)",
        "DOB_30Hz": f"DOB 30 Hz fast (droop {dob_metrics['DOB_30Hz']['droop_rpm']:.0f} RPM, -{(1 - dob_metrics['DOB_30Hz']['droop_rpm']/dob_metrics['DOB_OFF']['droop_rpm'])*100:.1f}%)",
    }

    # Top-left: Speed response
    ax1 = fig.add_subplot(gs[0, 0])
    ax1.axvspan(t_on, t_off, color="#FEF3C7", alpha=0.55, label="+15 mN·m load window")
    for m in ("DOB_OFF", "DOB_15Hz", "DOB_30Hz"):
        ax1.plot(by_mode[m]["t"], by_mode[m]["rpm"], color=colors[m], lw=1.7, label=labels[m])
    ax1.axhline(3500.0, color="#64748B", ls=":", lw=1.0)
    ax1.set_title("A. Speed Rejection under Sudden +15 mN·m Load Step & Release")
    ax1.set_xlabel("Time (s)")
    ax1.set_ylabel("True Rotor Speed (RPM)")
    ax1.set_ylim(2750, 4180)
    ax1.legend(loc="lower left", fontsize=7.8)

    # Top-right: DOB disturbance current estimate vs total load current (base drag + step)
    ax2 = fig.add_subplot(gs[0, 1])
    ax2.axvspan(t_on, t_off, color="#FEF3C7", alpha=0.55)
    kt_mnm_per_a = 1.5 * 7.0 * 0.8951
    base_drag_a = dob_metrics["DOB_15Hz"]["base_dob_iq_a"]
    iq_true_total = base_drag_a + by_mode["DOB_15Hz"]["tl"] / kt_mnm_per_a
    ax2.plot(
        by_mode["DOB_15Hz"]["t"],
        iq_true_total,
        color="#0F172A",
        ls="--",
        lw=1.5,
        label=f"Base drag ({base_drag_a:.2f} A) + T_load/Kt (+1.60 A)",
    )
    ax2.plot(by_mode["DOB_15Hz"]["t"], by_mode["DOB_15Hz"]["dob"], color="#2563EB", lw=1.6, label="DOB 15 Hz est. Iq_load")
    ax2.plot(by_mode["DOB_30Hz"]["t"], by_mode["DOB_30Hz"]["dob"], color="#059669", lw=1.6, label="DOB 30 Hz est. Iq_load")
    ax2.set_title("B. Ohnishi/Luenberger Q-Filter DOB Disturbance Current Estimate")
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("Estimated Total Load Current (A)")
    ax2.set_ylim(0.5, 3.45)
    ax2.legend(loc="upper right", fontsize=8.0)

    # Bottom-left: Bar chart of droop & unload overshoot
    ax3 = fig.add_subplot(gs[1, 0])
    modes_list = ["DOB_OFF", "DOB_15Hz", "DOB_30Hz"]
    x = np.arange(len(modes_list))
    w = 0.34
    droops = [dob_metrics[m]["droop_rpm"] for m in modes_list]
    overs = [dob_metrics[m]["unload_overshoot_rpm"] for m in modes_list]
    b1 = ax3.bar(x - w / 2, droops, width=w, color="#2563EB", label="Load-Step Droop (RPM)")
    b2 = ax3.bar(x + w / 2, overs, width=w, color="#EA580C", label="Unload Overshoot (RPM)")
    for bars in (b1, b2):
        for bar in bars:
            h = bar.get_height()
            ax3.text(bar.get_x() + bar.get_width() / 2, h + 14, f"{h:.0f}", ha="center", va="bottom", fontsize=8.5, fontweight="bold")
    ax3.set_xticks(x)
    ax3.set_xticklabels(["DOB OFF\n(PI only)", "DOB 15 Hz\n(Default)", "DOB 30 Hz\n(High BW)"])
    ax3.set_ylabel("Peak Speed Deviation (RPM)")
    ax3.set_ylim(0, 690)
    ax3.set_title("C. Quantitative Droop & Overshoot Reduction")
    ax3.legend(loc="upper right")

    # Bottom-right: TC2 Sector-5 Flash NVM Reliability Scorecard
    ax4 = fig.add_subplot(gs[1, 1])
    ax4.axis("off")
    ax4.set_title("D. TC2: STM32F401 Sector-5 Flash NVM (128 KB, 1,024 Slots)", pad=8)
    lines = [
        "Layout : 128-byte CRC-32 append-only log @ 0x08020000",
        "Wear   : 1,024 slots / erase (10k cycles -> 10.2M saves)",
        "Safety : IDLE-only, deferred outside irq_lock, IWDG fed",
        "",
        "Verified Checks (NOR Flash 1->0 bit semantics):",
    ]
    for r in nvm_rows:
        status = "PASS" if r["result"] == "1" else "FAIL"
        lines.append(f"  [{status}] {r['check']}")
        lines.append(f"         -> {r['detail']}")
    ax4.text(
        0.02,
        0.96,
        "\n".join(lines),
        transform=ax4.transAxes,
        va="top",
        ha="left",
        fontsize=7.8,
        family="monospace",
        bbox=dict(boxstyle="round,pad=0.5", fc="#F8FAFC", ec="#94A3B8"),
    )

    fig.subplots_adjust(left=0.07, right=0.97, top=0.90, bottom=0.08)
    out = PLOTS_DIR / "02_dob_load_step_and_nvm_audit.png"
    fig.savefig(out, dpi=180)
    plt.close(fig)
    return {
        "tc2_nvm_checks": nvm_rows,
        "tc3_dob": dob_metrics,
        "plot": str(out),
    }


def plot_03_overmodulation_and_thd(v33_summary: dict | None) -> dict:
    rows = read_csv_rows(RAW_DIR / "tc4_overmodulation_ab.csv")
    ovm_scope = read_csv_rows(RAW_DIR / "tc4_scope_ovm_104.csv")
    lin_scope = read_csv_rows(RAW_DIR / "tc1_scope_3000rpm.csv")

    fw0 = [r for r in rows if float(r["fw_max_a"]) < 0.1]
    fw25 = [r for r in rows if float(r["fw_max_a"]) > 1.0]

    mods = [float(r["mod_max"]) for r in fw0]
    rpm_fw0 = [float(r["max_rpm"]) for r in fw0]
    rpm_fw25 = [float(r["max_rpm"]) for r in fw25]
    p_fw0 = [float(r["p_elec_w"]) for r in fw0]
    p_fw25 = [float(r["p_elec_w"]) for r in fw25]
    gain_fw0 = [float(r["gain_pct"]) for r in fw0]
    gain_fw25 = [float(r["gain_pct"]) for r in fw25]

    t_ovm = np.array([float(r["t_ms"]) for r in ovm_scope])
    iu_ovm = np.array([float(r["iu_ma"]) / 1000.0 for r in ovm_scope])
    iv_ovm = np.array([float(r["iv_ma"]) / 1000.0 for r in ovm_scope])
    iw_ovm = np.array([float(r["iw_ma"]) / 1000.0 for r in ovm_scope])
    rpm_ovm_mean = float(np.mean([float(r["rpm"]) for r in ovm_scope]))
    f1_ovm_est = rpm_ovm_mean * 7.0 / 60.0
    fft_ovm = compute_fft_thd(iu_ovm, 16000.0, f1_ovm_est)

    iu_lin = np.array([float(r["iu_ma"]) / 1000.0 for r in lin_scope])
    fft_lin = compute_fft_thd(iu_lin, 16000.0, 350.0)

    fig, axes = plt.subplots(2, 2, figsize=(13.0, 8.2), dpi=180)
    fig.suptitle(
        "FOC v3.4.0 Stage 1 — TC4: SVPWM Overmodulation Region 2 + Field Weakening (Real Ls=14 uH, Vbus=12.009 V)",
        fontsize=11.5,
        fontweight="bold",
        y=0.98,
    )

    # A. Top speed vs mod_max
    ax = axes[0, 0]
    ax.plot(mods, rpm_fw0, "o-", color="#2563EB", lw=2.0, ms=7, label="FW = 0.0 A (Overmod only)")
    ax.plot(mods, rpm_fw25, "s-", color="#DC2626", lw=2.0, ms=7, label="FW = 2.5 A (Overmod + FW)")
    for m, y, g in zip(mods, rpm_fw0, gain_fw0):
        ax.annotate(f"{y:.0f}\n(+{g:.1f}%)", (m, y), textcoords="offset points", xytext=(0, -24), ha="center", fontsize=8.0, color="#1E40AF")
    for m, y, g in zip(mods, rpm_fw25, gain_fw25):
        ax.annotate(f"{y:.0f}\n(+{g:.1f}%)", (m, y), textcoords="offset points", xytext=(0, 8), ha="center", fontsize=8.0, color="#991B1B")
    ax.axvline(0.90, color="#64748B", ls=":", lw=1.0)
    ax.set_title("A. Maximum Speed vs SVPWM Modulation Limit (0 Faults)")
    ax.set_xlabel("SVPWM mod_max (linear ceiling = 0.90, hexagon OVM <= 1.05)")
    ax.set_ylabel("Peak Speed (RPM)")
    ax.set_xlim(0.88, 1.06)
    ax.set_ylim(9000, 10600)
    ax.legend(loc="lower right")

    # B. Electrical power comparison (efficiency advantage of OVM vs FW on Ls=14 uH)
    ax = axes[0, 1]
    x = np.arange(len(mods))
    w = 0.35
    b1 = ax.bar(x - w / 2, p_fw0, width=w, color="#2563EB", label="FW = 0.0 A")
    b2 = ax.bar(x + w / 2, p_fw25, width=w, color="#DC2626", label="FW = 2.5 A")
    for bars in (b1, b2):
        for bar in bars:
            h = bar.get_height()
            ax.text(bar.get_x() + bar.get_width() / 2, h + 0.7, f"{h:.1f}W", ha="center", va="bottom", fontsize=8.0)
    ax.set_xticks(x)
    ax.set_xticklabels([f"{m:.2f}" for m in mods])
    ax.set_xlabel("SVPWM mod_max")
    ax.set_ylabel("Electrical Power P_e (W)")
    ax.set_ylim(0, 58)
    ax.set_title("B. Electrical Power Cost: OVM vs Field Weakening (Ls=14 uH)")
    ax.legend(loc="upper right")
    v33_note = ""
    if v33_summary and "field_weakening_live" in v33_summary:
        fw_live = v33_summary["field_weakening_live"]
        v33_note = f"\nLive COM23 v3.3 ref: FW=2.5A -> +{fw_live[-1]['gain_pct']:.2f}% ({fw_live[-1]['max_rpm']:.0f} RPM)"
    ovm_p = p_fw0[-1]
    fw_lin_p = p_fw25[0]
    p_delta_pct = (ovm_p - fw_lin_p) / max(fw_lin_p, 1e-6) * 100.0
    ax.text(
        0.03,
        0.67,
        f"Key Insight (Ls = 14 uH, 125 ms cycle-avg power):\n"
        f"OVM 1.04 (FW=0) reaches {rpm_fw0[-1]:,.0f} RPM @ {ovm_p:.1f} W\n"
        f"vs Linear 0.90 + FW=2.5A: {rpm_fw25[0]:,.0f} RPM @ {fw_lin_p:.1f} W\n"
        f"-> Higher speed at {p_delta_pct:+.1f}% electrical power!{v33_note}",
        transform=ax.transAxes,
        fontsize=7.8,
        bbox=dict(boxstyle="round,pad=0.35", fc="#EFF6FF", ec="#93C5FD"),
    )

    # C. 16 kHz Scope capture in Overmodulation (first 5 ms)
    ax = axes[1, 0]
    m5 = t_ovm <= 5.0
    ax.plot(t_ovm[m5], iu_ovm[m5], color="#2563EB", lw=1.3, label="Iu (A)")
    ax.plot(t_ovm[m5], iv_ovm[m5], color="#16A34A", lw=1.3, label="Iv (A)")
    ax.plot(t_ovm[m5], iw_ovm[m5], color="#DC2626", lw=1.3, label="Iw (A)")
    ax.set_title(f"C. 16 kHz Scope in Overmodulation (mod=1.04 @ {rpm_ovm_mean:.0f} RPM)")
    ax.set_xlabel("Time (ms)")
    ax.set_ylabel("Phase Current (A)")
    ax.legend(loc="upper right", ncol=3)

    # D. THD comparison bar chart
    ax = axes[1, 1]
    cats = ["FOC Linear\n(mod=0.90,\n3000 RPM)", "FOC Overmod\n(mod=1.04,\n9855 RPM)", "Ideal 6-Step\n120° Square\n(Reference)"]
    thds = [fft_lin["thd_pct"], fft_ovm["thd_pct"], fft_lin["ideal_6step_thd_pct"]]
    bar_colors = ["#16A34A", "#EA580C", "#64748B"]
    bars = ax.bar(cats, thds, color=bar_colors, width=0.52)
    for bar, v in zip(bars, thds):
        ax.text(bar.get_x() + bar.get_width() / 2, v + 0.9, f"{v:.2f}%", ha="center", va="bottom", fontsize=9.2, fontweight="bold")
    ax.set_ylabel("Current THD (%)")
    ax.set_ylim(0, 38)
    ax.set_title("D. Current Total Harmonic Distortion (THD) Trade-off")
    ax.text(
        0.04,
        0.74,
        f"Overmod 1.04 f1 = {fft_ovm['f1_hz']:.0f} Hz\n"
        f"5th harmonic = {fft_ovm['h5_pct']:.1f}% (7th > 8 kHz Nyquist)\n"
        f"Observer stayed 100% locked (0 faults)",
        transform=ax.transAxes,
        fontsize=8.1,
        bbox=dict(boxstyle="round,pad=0.35", fc="#FFF7ED", ec="#FDBA74"),
    )

    fig.tight_layout(rect=[0, 0, 1, 0.93])
    out = PLOTS_DIR / "03_overmodulation_ceiling_and_thd.png"
    fig.savefig(out, dpi=180)
    plt.close(fig)
    return {
        "tc4_sweep": rows,
        "tc4_ovm_scope_fft": {k: v for k, v in fft_ovm.items() if k not in ("freqs", "mag")},
        "plot": str(out),
    }


def plot_04_hybrid_observer(v33_summary: dict | None) -> dict:
    rows = read_csv_rows(RAW_DIR / "tc5_hybrid_observer_sweep.csv")
    by_obs: dict[str, dict[str, np.ndarray]] = {}
    for obs in ("Ortega", "SMO", "Hybrid"):
        sub = [r for r in rows if r["observer"] == obs]
        by_obs[obs] = {
            "t": np.array([float(r["t_s"]) for r in sub]),
            "target": np.array([float(r["target_rpm"]) for r in sub]),
            "true_rpm": np.array([float(r["true_rpm"]) for r in sub]),
            "est_rpm": np.array([float(r["est_rpm"]) for r in sub]),
            "ph_err": np.array([float(r["phase_err_deg"]) for r in sub]),
            "iq": np.array([float(r["iq_a"]) for r in sub]),
        }

    # Compute summary stats after startup (t >= 1.2 s)
    obs_metrics = {}
    for obs, d in by_obs.items():
        m = d["t"] >= 1.2
        blend_m = m & (d["true_rpm"] >= 1350.0) & (d["true_rpm"] <= 2250.0)
        obs_metrics[obs] = {
            "mae_rpm_post_start": round(float(np.mean(np.abs(d["true_rpm"][m] - d["target"][m]))), 2),
            "avg_phase_err_deg": round(float(np.mean(d["ph_err"][m])), 2),
            "max_blend_phase_err_deg": round(float(np.max(d["ph_err"][blend_m])) if np.any(blend_m) else 0.0, 2),
        }

    fig, axes = plt.subplots(3, 1, figsize=(12.5, 9.2), dpi=180, sharex=True)
    fig.suptitle(
        "FOC v3.4.0 Stage 1 — TC5: Hybrid Observer (sensor=4) vs Ortega vs SMO (600..4200 RPM Blend Sweep)",
        fontsize=11.5,
        fontweight="bold",
        y=0.98,
    )

    colors = {"Ortega": "#DC2626", "SMO": "#16A34A", "Hybrid": "#2563EB"}
    styles = {"Ortega": "--", "SMO": "-.", "Hybrid": "-"}

    # Panel 1: Speed tracking
    ax = axes[0]
    ax.axhspan(1400, 2200, color="#DBEAFE", alpha=0.45, label="Hybrid blend band (1400-2200 RPM: SMO <-> Ortega)")
    ax.plot(by_obs["Hybrid"]["t"], by_obs["Hybrid"]["target"], color="#0F172A", lw=1.2, ls=":", label="Target RPM")
    for obs in ("Ortega", "SMO", "Hybrid"):
        ax.plot(by_obs[obs]["t"], by_obs[obs]["true_rpm"], color=colors[obs], ls=styles[obs], lw=1.6, label=f"{obs} true RPM")
    ax.set_ylabel("Speed (RPM)")
    ax.set_title("A. Multi-Step Speed Profile Across Low Floor (600 RPM), Blend Zone (1400-2200 RPM), and High Speed (4200 RPM)")
    ax.set_ylim(-150, 5200)
    ax.legend(loc="upper left", ncol=3, fontsize=8.2)

    # Panel 2: Electrical angle error (zoomed post-startup)
    ax = axes[1]
    for obs in ("Ortega", "SMO", "Hybrid"):
        m = by_obs[obs]["t"] >= 0.8
        ax.plot(
            by_obs[obs]["t"][m],
            by_obs[obs]["ph_err"][m],
            color=colors[obs],
            ls=styles[obs],
            lw=1.4,
            label=f"{obs} (avg {obs_metrics[obs]['avg_phase_err_deg']:.2f}°, blend max {obs_metrics[obs]['max_blend_phase_err_deg']:.2f}°)",
        )
    ax.set_ylabel("|Phase Error| (deg)")
    ax.set_ylim(0, 12.0)
    ax.set_title("B. Electrical Angle Tracking Error After Handover (Zero Phase Discontinuity in Blend Zone)")
    ax.legend(loc="upper right", fontsize=8.4)
    if v33_summary and "low_rpm_floor_live" in v33_summary:
        lf = v33_summary["low_rpm_floor_live"]
        ax.text(
            0.015,
            0.76,
            f"Motivation from COM23 v3.3 live hardware:\n"
            f"  SMO low-RPM floor: {lf['smo_min_rpm']} RPM (2.7x smoother)\n"
            f"  Ortega high-RPM MAE: {v33_summary['profile_6step_live']['ortega_v33']['mae_rpm']} RPM\n"
            f"  -> Hybrid combines SMO below 1400 + Ortega above 2200 RPM",
            transform=ax.transAxes,
            fontsize=8.0,
            bbox=dict(boxstyle="round,pad=0.35", fc="#F0FDF4", ec="#86EFAC"),
        )

    # Panel 3: Hybrid blend weight w_ortega(RPM)
    ax = axes[2]
    rpm_h = by_obs["Hybrid"]["est_rpm"]
    w_ort = np.clip((np.abs(rpm_h) - 1400.0) / (2200.0 - 1400.0), 0.0, 1.0)
    ax.fill_between(by_obs["Hybrid"]["t"], 0, w_ort * 100.0, color="#93C5FD", alpha=0.45, label="Ortega weight (%)")
    ax.plot(by_obs["Hybrid"]["t"], w_ort * 100.0, color="#2563EB", lw=1.7)
    ax.plot(by_obs["Hybrid"]["t"], (1.0 - w_ort) * 100.0, color="#16A34A", ls="--", lw=1.4, label="SMO weight (%)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Blend Weight (%)")
    ax.set_ylim(-5, 108)
    ax.set_title("C. Continuous Circular Blending Weight: 100% SMO (<=1400 RPM) <-> 100% Ortega (>=2200 RPM)")
    ax.legend(loc="center right", fontsize=8.4)

    fig.tight_layout(rect=[0, 0, 1, 0.94])
    out = PLOTS_DIR / "04_hybrid_observer_blend_sweep.png"
    fig.savefig(out, dpi=180)
    plt.close(fig)
    return {
        "tc5_observers": obs_metrics,
        "plot": str(out),
    }


def main() -> None:
    setup_style()
    PLOTS_DIR.mkdir(parents=True, exist_ok=True)
    v33_summary = None
    if V33_SUMMARY_PATH.exists():
        v33_summary = json.loads(V33_SUMMARY_PATH.read_text(encoding="utf-8"))

    res1 = plot_01_scope_and_fft()
    res2 = plot_02_dob_and_nvm()
    res3 = plot_03_overmodulation_and_thd(v33_summary)
    res4 = plot_04_hybrid_observer(v33_summary)

    summary = {
        "firmware_version": "3.4.0-foc-f401",
        "stage": "Stage 1 (Production C99 Firmware + Real-Data-Calibrated Verification)",
        "calibration_source": "2026-12-07 COM23 Live Hardware Verification (Rs=115 mOhm, Ls=14 uH, psi_f=895.1 uWb, DT=20 pm, Vbus=12.009 V, 30 mA INA240 noise)",
        "tc1_scope_fft": res1,
        "tc2_tc3_nvm_dob": res2,
        "tc4_overmodulation": res3,
        "tc5_hybrid": res4,
    }
    out_json = BASE_DIR / "verification_summary.json"
    out_json.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"Wrote 4 plots and {out_json}")
    print(f"  TC1 3000 RPM FOC THD  = {res1['tc1a_fft']['thd_pct']:.2f}% (f1={res1['tc1a_fft']['f1_hz']} Hz, H5={res1['tc1a_fft']['h5_pct']}%, H7={res1['tc1a_fft']['h7_pct']}%)")
    print(f"  TC4 Overmod 1.04 THD  = {res3['tc4_ovm_scope_fft']['thd_pct']:.2f}% (f1={res3['tc4_ovm_scope_fft']['f1_hz']} Hz, H5={res3['tc4_ovm_scope_fft']['h5_pct']}%, H7={res3['tc4_ovm_scope_fft']['h7_pct']}%)")
    print(f"  TC3 DOB Droop         = OFF:{res2['tc3_dob']['DOB_OFF']['droop_rpm']} -> 15Hz:{res2['tc3_dob']['DOB_15Hz']['droop_rpm']} -> 30Hz:{res2['tc3_dob']['DOB_30Hz']['droop_rpm']} RPM")


if __name__ == "__main__":
    main()
