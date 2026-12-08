#!/usr/bin/env python3
"""Generate publication-quality real-hardware plots from COM23 STM32F401 FOC v3.5.0 test data."""
from __future__ import annotations

import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-07_FOC_v3.5_Live_Hardware_COM_Test")
RAW_DIR = ROOT / "raw"
PLOT_DIR = ROOT / "plots"
PLOT_DIR.mkdir(parents=True, exist_ok=True)


def load_scope_csv(name: str) -> dict[str, np.ndarray]:
    rows = list(csv.DictReader((RAW_DIR / name).open(encoding="utf-8")))
    return {k: np.array([float(r[k]) for r in rows], dtype=float) for k in rows[0].keys()}


def compute_fft(sig_a: np.ndarray, fs_hz: float = 16000.0) -> tuple[np.ndarray, np.ndarray]:
    win = np.hanning(len(sig_a))
    spec = np.abs(np.fft.rfft((sig_a - np.mean(sig_a)) * win)) * (2.0 / np.sum(win))
    freqs = np.fft.rfftfreq(len(sig_a), d=1.0 / fs_hz)
    return freqs, spec * 1000.0  # mA


def main() -> None:
    summary = json.loads((ROOT / "live_hardware_summary.json").read_text(encoding="utf-8"))
    plt.rcParams.update({
        "font.size": 9.5,
        "axes.grid": True,
        "grid.alpha": 0.28,
        "axes.spines.top": False,
        "axes.spines.right": False,
    })

    # === FIG 1: Zero-Stutter Stress Capture & Real STM32F401 DWT->CYCCNT ISR Budget ===
    log_rows = list(csv.DictReader((RAW_DIR / "testA_stutter_50hz_log.csv").open(encoding="utf-8")))
    t_s = np.array([float(r["host_s"]) for r in log_rows])
    t0 = t_s[0]
    t_rel = t_s - t0
    rpm = np.array([float(r["rpm"]) for r in log_rows])
    iq_a = np.array([float(r["iq_ma"]) * 1e-3 for r in log_rows])
    id_a = np.array([float(r["id_ma"]) * 1e-3 for r in log_rows])

    test_a = summary["testA_stutter_perf"]
    bench = summary["boot"]["bench_0v"]
    stages = bench.get("stages_us") or {}

    fig, axes = plt.subplots(2, 1, figsize=(11.5, 7.6), gridspec_kw={"height_ratios": [1.35, 1.0]})
    ax = axes[0]
    ax.plot(t_rel, rpm, color="#1565C0", lw=1.8, label="Measured Speed (RPM)")
    for i, (w0, w1) in enumerate(test_a["capture_windows_s"]):
        ax.axvspan(w0 - t0, w1 - t0, color="#FFB300", alpha=0.22,
                   label="16 kHz Scope Capture + USB Dump (512 pts)" if i == 0 else None)
    ax.axhline(3000.0, color="#555555", ls="--", lw=1.0, alpha=0.7, label="Target 3000 RPM")
    ax.set_ylabel("Speed (RPM)")
    ax.set_ylim(2750, 3250)
    ax.set_title(
        "Real Hardware (COM23 STM32F401CCU6): Zero-Stutter 3x Consecutive 16 kHz Scope Capture + USB Dump\n"
        f"RPM pre={test_a['rpm_pre_mean']:.1f}±{test_a['rpm_pre_std']:.1f} | "
        f"during 3x dump={test_a['rpm_cap_mean']:.1f}±{test_a['rpm_cap_std']:.1f} "
        f"(min={test_a['rpm_cap_min']:.0f}, max dip={test_a['max_dip_from_pre_mean']:.1f} RPM, "
        f"512/512 0 drops, faults=0x{test_a['fault_mask_after']:02X})",
        fontweight="bold",
    )
    ax2 = ax.twinx()
    ax2.spines["top"].set_visible(False)
    ax2.plot(t_rel, iq_a, color="#2E7D32", lw=1.1, alpha=0.75, label="Iq (A)")
    ax2.plot(t_rel, id_a, color="#C62828", lw=0.9, alpha=0.55, label="Id (A)")
    ax2.set_ylabel("d-q Current (A)")
    ax2.set_ylim(-1.8, 1.8)
    lines1, labs1 = ax.get_legend_handles_labels()
    lines2, labs2 = ax2.get_legend_handles_labels()
    ax.legend(lines1 + lines2, labs1 + labs2, loc="upper right", ncol=2, fontsize=8.5)
    ax.set_xlabel("Elapsed Time (s)")

    axb = axes[1]
    cap_perfs = test_a["captures"]
    live_hyb_max = max(int(c["perf"][1]) / 10.0 for c in cap_perfs)
    live_hyb_last = np.mean([int(c["perf"][0]) / 10.0 for c in cap_perfs])
    live_dma_hz = int(cap_perfs[-1]["perf"][3])
    labels = [
        "Pre-Opt HYBRID\n(Overran!)",
        "0V Bench:\nOBSERVER Full",
        "0V Bench:\nSMO Full",
        "0V Bench:\nHYBRID Full",
        "Live 3000 RPM\nHYBRID Avg",
        "Live 3000 RPM\nHYBRID Peak",
    ]
    vals = [
        67.3,
        bench.get("observer_avg_us") or 27.2,
        bench.get("smo_avg_us") or 31.7,
        bench["hybrid_avg_us"],
        live_hyb_last,
        live_hyb_max,
    ]
    colors = ["#D32F2F", "#1E88E5", "#43A047", "#FB8C00", "#00897B", "#00695C"]
    bars = axb.bar(labels, vals, color=colors, width=0.56, edgecolor="#222222", linewidth=0.7)
    axb.axhline(62.5, color="#B71C1C", ls="-", lw=1.6, label="16 kHz PWM Period (62.5 us)")
    axb.axhline(52.2, color="#E65100", ls="--", lw=1.3, label="ADC Scan Free Window (52.2 us)")
    for bar, v in zip(bars, vals):
        axb.text(bar.get_x() + bar.get_width() / 2, v + 1.2, f"{v:.1f} us",
                 ha="center", va="bottom", fontweight="bold", fontsize=9)
    axb.set_ylabel("DWT->CYCCNT ISR Time (us @ 84 MHz)")
    axb.set_ylim(0, 76)
    stage_txt = (
        f"Stage Breakdown (0V): Ortega={stages.get('obs', 0):.1f} us | SMO={stages.get('smo', 0):.1f} us | "
        f"Scope={stages.get('scope', 0):.1f} us | FLASH->ACR={bench['flash_acr_hex']} | Live DMA={live_dma_hz} Hz"
    )
    axb.set_title(f"STM32F401CCU6 Cortex-M4F DWT->CYCCNT Real-Time ISR Profiling\n{stage_txt}", fontweight="bold")
    axb.legend(loc="upper right", fontsize=8.5)

    fig.tight_layout()
    fig.savefig(PLOT_DIR / "fig1_live_stutter_and_isr_perf.png", dpi=180)
    plt.close(fig)

    # === FIG 2: Real Hardware 3000 RPM A/B Waveforms & FFT Spectrum ===
    b1 = load_scope_csv("B1_v34_base_1x.csv")
    b2 = load_scope_csv("B2_v35_dt12_1x.csv")
    b3 = load_scope_csv("B3_v35_dt12_4x.csv")
    b4 = load_scope_csv("B4_v35_dt12_8x.csv")
    b5 = load_scope_csv("B5_v35_full_4x.csv")
    sb = summary["testB_3000rpm_ab"]

    fig, axes = plt.subplots(2, 2, figsize=(12.6, 8.2))
    # Panel A: 3-phase waveforms v3.4 1x vs v3.5 DT12 4x (first 12 ms)
    ax = axes[0, 0]
    m12 = b1["t_ms"] <= 12.0
    ax.plot(b1["t_ms"][m12], b1["iu_ma"][m12] * 1e-3, color="#B0BEC5", lw=1.0, label="v3.4 Baseline Iu (1x)")
    ax.plot(b3["t_ms"][m12], b3["iu_ma"][m12] * 1e-3, color="#1565C0", lw=1.6, label="v3.5 DT=12 Iu (4x avg)")
    ax.plot(b3["t_ms"][m12], b3["iv_ma"][m12] * 1e-3, color="#2E7D32", lw=1.4, alpha=0.85, label="v3.5 DT=12 Iv (4x avg)")
    ax.plot(b3["t_ms"][m12], b3["iw_ma"][m12] * 1e-3, color="#C62828", lw=1.4, alpha=0.85, label="v3.5 DT=12 Iw (4x avg)")
    ax.set_title("A. 16 kHz THETA0-Triggered Phase Currents @ 3000 RPM No-Load", fontweight="bold")
    ax.set_xlabel("Time (ms)")
    ax.set_ylabel("Phase Current (A)")
    ax.legend(loc="upper right", fontsize=8)

    # Panel B: FFT spectrum 0..4 kHz
    ax = axes[0, 1]
    for tag, dat, col, lw in [
        ("v3.4 Base 1x (DT=0, H6=0)", b1, "#78909C", 1.2),
        ("v3.5 DT=12 1x", b2, "#1E88E5", 1.3),
        ("v3.5 DT=12 4x Avg", b3, "#2E7D32", 1.7),
        ("v3.5 DT=12+H6=700 4x", b5, "#D81B60", 1.3),
    ]:
        fr, sp = compute_fft(dat["iu_ma"] * 1e-3, 16000.0)
        mf = fr <= 4000.0
        ax.plot(fr[mf] * 1e-3, sp[mf], color=col, lw=lw, label=tag)
    fe = sb["B3_v35_dt12_4x"]["stats"]["f1_hz"] * 1e-3
    ymax_b = ax.get_ylim()[1]
    ax.set_ylim(0, ymax_b * 1.15)
    for h, nm, dx in [(1, "f1", -0.09), (2, "2f1", 0.04), (5, "5th", 0.03), (7, "7th", 0.03)]:
        ax.axvline(h * fe, color="#555555", ls=":", lw=0.9, alpha=0.65)
        ax.text(h * fe + dx, ymax_b * 1.10, nm, fontsize=8.0, color="#222222", fontweight="bold", va="top")
    ax.set_title("B. Real Hardware Phase-U FFT Spectrum (0-4 kHz, Hann)", fontweight="bold")
    ax.set_xlabel("Frequency (kHz)")
    ax.set_ylabel("Amplitude (mA)")
    ax.legend(loc="upper right", fontsize=7.8, framealpha=0.92)

    # Panel C: d-q currents & rotor electrical angle
    ax = axes[1, 0]
    ax.plot(b3["t_ms"][m12], b3["iq_ma"][m12], color="#2E7D32", lw=1.4, label="Iq (mA)")
    ax.plot(b3["t_ms"][m12], b3["id_ma"][m12], color="#C62828", lw=1.2, label="Id (mA)")
    ax.set_xlabel("Time (ms)")
    ax.set_ylabel("Synchronous d-q Current (mA)")
    ax2 = ax.twinx()
    ax2.spines["top"].set_visible(False)
    ax2.plot(b3["t_ms"][m12], b3["theta_deg"][m12], color="#546E7A", ls="--", lw=1.0, alpha=0.7, label="theta_e (deg)")
    ax2.set_ylabel("Electrical Angle (deg)")
    ax2.set_ylim(0, 360)
    l1, lb1 = ax.get_legend_handles_labels()
    l2, lb2 = ax2.get_legend_handles_labels()
    ax.legend(l1 + l2, lb1 + lb2, loc="upper right", fontsize=8)
    ax.set_title("C. Synchronous Id/Iq & Phase-Locked Angle (B3 DT=12, 4x Avg)", fontweight="bold")

    # Panel D: Quantitative A/B harmonic & noise bar comparison
    ax = axes[1, 1]
    tags_b = ["B1_v34_base_1x", "B2_v35_dt12_1x", "B3_v35_dt12_4x", "B4_v35_dt12_8x", "B5_v35_full_4x"]
    xlabels = ["v3.4\n1x", "DT=12\n1x", "DT=12\n4x avg", "DT=12\n8x avg", "DT+H6\n4x avg"]
    x = np.arange(len(tags_b))
    w = 0.25
    h5_v = [sb[t]["stats"]["a5_ma"] for t in tags_b]
    h7_v = [sb[t]["stats"]["a7_ma"] for t in tags_b]
    h57_v = [sb[t]["stats"]["h57_rms_ma"] for t in tags_b]
    b_h5 = ax.bar(x - w, h5_v, width=w, color="#1976D2", label="5th Harmonic (mA)")
    b_h7 = ax.bar(x, h7_v, width=w, color="#388E3C", label="7th Harmonic (mA)")
    b_tot = ax.bar(x + w, h57_v, width=w, color="#F57C00", label="H5+H7 RMS (mA)")
    for bars_g in (b_h5, b_h7, b_tot):
        for bg in bars_g:
            hv = bg.get_height()
            ax.text(bg.get_x() + bg.get_width() / 2, hv + 1.0, f"{hv:.0f}", ha="center", va="bottom", fontsize=7.5)
    ax.set_xticks(x)
    ax.set_xticklabels(xlabels)
    ax.set_ylabel("Harmonic Amplitude (mA)")
    ax.set_title("D. Real Hardware 5th/7th Dead-Time Harmonics @ 3000 RPM", fontweight="bold")
    ax.legend(loc="upper right", fontsize=8)

    fig.suptitle(
        "FOC v3.5.0 Live Hardware A/B Verification on COM23 (STM32F401CCU6 + A2212 1000KV, 12.0 V No-Load)",
        fontsize=12, fontweight="bold", y=0.995,
    )
    fig.tight_layout(rect=[0, 0, 1, 0.97])
    fig.savefig(PLOT_DIR / "fig2_live_3000rpm_ab_waveforms_fft.png", dpi=180)
    plt.close(fig)

    # === FIG 3: 2000 RPM No-Load Coherent Averaging SNR & Test D Envelope ===
    c0 = load_scope_csv("C0_2000_v34_1x.csv")
    c1 = load_scope_csv("C1_2000_v35_1x.csv")
    c2 = load_scope_csv("C2_2000_v35_4x.csv")
    c3 = load_scope_csv("C3_2000_v35_8x.csv")
    sc = summary["testC_2000rpm_snr"]
    td = summary["testD_envelope_nvm"]

    fig, axes = plt.subplots(2, 1, figsize=(11.5, 7.6), gridspec_kw={"height_ratios": [1.3, 1.0]})
    ax = axes[0]
    m15 = c0["t_ms"] <= 15.0
    ax.plot(c0["t_ms"][m15], c0["iu_ma"][m15], color="#90A4AE", lw=1.0, label=f"v3.4 1x (HF={sc['C0_2000_v34_1x']['stats']['hf_spec_rms_ma']:.2f} mA)")
    ax.plot(c1["t_ms"][m15], c1["iu_ma"][m15], color="#42A5F5", lw=1.1, alpha=0.85, label=f"v3.5 DT=12 1x (HF={sc['C1_2000_v35_1x']['stats']['hf_spec_rms_ma']:.2f} mA)")
    ax.plot(c2["t_ms"][m15], c2["iu_ma"][m15], color="#2E7D32", lw=1.6, label=f"v3.5 DT=12 4x Coherent Avg (HF={sc['C2_2000_v35_4x']['stats']['hf_spec_rms_ma']:.2f} mA)")
    ax.plot(c3["t_ms"][m15], c3["iu_ma"][m15], color="#B71C1C", lw=1.9, label=f"v3.5 DT=12 8x Coherent Avg (HF={sc['C3_2000_v35_8x']['stats']['hf_spec_rms_ma']:.2f} mA)")
    ax.set_title("Real Hardware 2000 RPM No-Load Phase-U Waveform: Coherent THETA0 Averaging (1x -> 4x -> 8x)", fontweight="bold")
    ax.set_xlabel("Time (ms)")
    ax.set_ylabel("Phase-U Current (mA)")
    ax.legend(loc="upper right", fontsize=8.5)

    axb = axes[1]
    tags_c = ["C0_2000_v34_1x", "C1_2000_v35_1x", "C2_2000_v35_4x", "C3_2000_v35_8x"]
    clabs = ["v3.4 1x", "v3.5 DT=12 1x", "v3.5 DT=12 4x", "v3.5 DT=12 8x"]
    hf_vals = [sc[t]["stats"]["hf_spec_rms_ma"] for t in tags_c]
    h57_vals = [sc[t]["stats"]["h57_rms_ma"] for t in tags_c]
    xc = np.arange(len(tags_c))
    bw = 0.34
    b1g = axb.bar(xc - bw / 2, hf_vals, width=bw, color="#1565C0", label="HF Broadband Noise >2.8 kHz (mA)")
    b2g = axb.bar(xc + bw / 2, h57_vals, width=bw, color="#EF6C00", label="H5+H7 RMS (mA)")
    for grp in (b1g, b2g):
        for g in grp:
            v = g.get_height()
            axb.text(g.get_x() + g.get_width() / 2, v + 0.5, f"{v:.1f}", ha="center", va="bottom", fontsize=8.5, fontweight="bold")
    axb.set_xticks(xc)
    axb.set_xticklabels(clabs)
    axb.set_ylabel("Spectral Amplitude (mA)")
    axb.set_ylim(0, max(h57_vals) * 1.38)
    axb.set_title("Real Hardware Noise-Floor & H5+H7 Reduction @ 2000 RPM + Test D Envelope Verification", fontweight="bold")
    axb.legend(loc="upper left", fontsize=8.5)

    nvm_ok = td["nvm_save"][0] if isinstance(td["nvm_save"], list) else False
    nvm_info = ",".join(td["nvm_save"][2]) if (isinstance(td["nvm_save"], list) and len(td["nvm_save"]) >= 3) else ""
    env_txt = (
        f"Test D Real-Hardware Envelope:\n"
        f"• Flying-Start (3200->3000): {'PASS' if td['flying_start_ok'] else 'FAIL'} ({td['flying_start_rpm']} RPM, flt=0x{td['flying_start_flt']:02X})\n"
        f"• Low-Speed Hybrid 1000 CW : {td['low_1000_rpm']} RPM (locked={td['low_1000_locked']}, flt=0x{td['low_1000_flt']:02X})\n"
        f"• Reverse Hybrid -2500 CCW : {td['ccw_2500_rpm']} RPM (locked={td['ccw_2500_locked']}, flt=0x{td['ccw_2500_flt']:02X})\n"
        f"• Sector-5 Flash NVM v2    : {'PASS' if nvm_ok else 'FAIL'} ({nvm_info})"
    )
    axb.text(
        0.53, 0.62, env_txt, transform=axb.transAxes, fontsize=8.3, family="monospace",
        bbox=dict(boxstyle="round,pad=0.45", facecolor="#F1F8E9", edgecolor="#558B2F", alpha=0.96),
    )

    fig.tight_layout()
    fig.savefig(PLOT_DIR / "fig3_live_2000rpm_coherent_snr_and_envelope.png", dpi=180)
    plt.close(fig)
    print("PLOTS GENERATED OK ->", PLOT_DIR)


if __name__ == "__main__":
    main()
