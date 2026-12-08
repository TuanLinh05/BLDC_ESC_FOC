"""Publication-grade 180-DPI comparison plots for FOC v3.5.0 Comprehensive Live Benchmark.

Overlays real-hardware telemetry and 16 kHz / 8 kHz scope CSVs from:
  - 6-Step BEMF v2.4 (2026-12-06_A2212_1000KV_Sensorless_v2.4)
  - FOC v3.2 Ortega  (2026-12-07_FOC_v3.2_Benchmark_vs_6Step)
  - FOC v3.3 Ortega & SMO (2026-12-07_FOC_v3.3_Live_HW_Verification)
  - FOC v3.5.0 Comprehensive Live Benchmark (this folder)

Generates 6 clean 180-DPI figures in plots/ for visual inspection and README reporting.
"""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

DATA_ROOT = Path(r"D:\HK261\DTCSUD\BTL_02\Data")
CUR_ROOT = DATA_ROOT / "2026-12-07_FOC_v3.5_Comprehensive_Live_Benchmark"
RAW_DIR = CUR_ROOT / "raw"
PLOTS_DIR = CUR_ROOT / "plots"

V24_ROOT = DATA_ROOT / "2026-12-06_A2212_1000KV_Sensorless_v2.4"
V32_ROOT = DATA_ROOT / "2026-12-07_FOC_v3.2_Benchmark_vs_6Step"
V33_ROOT = DATA_ROOT / "2026-12-07_FOC_v3.3_Live_HW_Verification"

POLE_PAIRS = 7

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 9.5,
    "axes.titlesize": 10.5,
    "axes.titleweight": "bold",
    "axes.labelsize": 9.5,
    "axes.grid": True,
    "grid.alpha": 0.28,
    "grid.linestyle": "--",
    "legend.fontsize": 8.2,
    "figure.facecolor": "white",
    "axes.facecolor": "#FAFBFD",
    "axes.spines.top": False,
    "axes.spines.right": False,
})

COLORS = {
    "v24": "#64748B",      # Slate
    "v32": "#D97706",      # Amber
    "v33_ort": "#7C3AED",  # Violet
    "v33_smo": "#0EA5E9",  # Sky
    "v35_obs": "#2563EB",  # Royal blue
    "v35_smo": "#059669",  # Emerald
    "v35_hyb": "#DC2626",  # Crimson
    "v35_hyb0": "#EA580C", # Orange
    "v35_ln": "#0D9488",   # Teal
    "ref": "#1E293B",      # Charcoal
}


def load_csv(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def load_json(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


def align_profile_trace(
    rows: list[dict[str, str]],
    first_step_match: str,
    rpm_col: str = "rpm",
    t_col: str = "host_t_s",
) -> tuple[np.ndarray, np.ndarray]:
    """Align a 6-step profile trace so t=0 is the moment the second step (3200 RPM) begins,
    shifting by +2.5 s so the settled first plateau sits cleanly on [0, 2.5 s]."""
    ts = np.array([float(r[t_col]) for r in rows], dtype=np.float64)
    rpms = np.array([float(r[rpm_col]) for r in rows], dtype=np.float64)
    # Find first index whose phase contains the 3200 step
    idx_3200 = None
    for i, r in enumerate(rows):
        ph = r.get("phase", "")
        if "3200" in ph:
            idx_3200 = i
            break
    if idx_3200 is not None:
        t_align = ts[idx_3200] - 2.5
    else:
        t_align = ts[0]
    t_rel = ts - t_align
    m = (t_rel >= 0.0) & (t_rel <= 15.2)
    return t_rel[m], rpms[m]


def make_fig1_4gen_evolution(s35: dict[str, Any], s33: dict[str, Any], s32: dict[str, Any]) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(14.5, 9.6), dpi=180)
    fig.suptitle(
        "Tiến hóa 4 thế hệ Firmware trên phần cứng thật ESC_BTL_01122026 (A2212 1000KV, 12 V)",
        fontsize=13, fontweight="bold", y=0.98,
    )

    # Panel A: Verified Dynamic Speed Envelope
    ax = axes[0, 0]
    gens = [
        ("6-Step v2.4\n(BEMF ZCD)", 1691, 6400, COLORS["v24"]),
        ("FOC v3.2\n(Ortega ψf=854)", 738.8, 8501.4, COLORS["v32"]),
        ("FOC v3.3\n(SMO+Ortega FW)", 549.6, 10257.8, COLORS["v33_smo"]),
        ("FOC v3.5\n(HYBRID Default)", 622.5, 10891.8, COLORS["v35_hyb"]),
        ("FOC v3.5\n(HYB Low-Noise)", 655.5, 10891.8, COLORS["v35_ln"]),
    ]
    y_pos = np.arange(len(gens))
    for i, (lbl, mn, mx, col) in enumerate(gens):
        ax.barh(i, mx - mn, left=mn, height=0.52, color=col, alpha=0.86, edgecolor="#1E293B", linewidth=0.7)
        ratio = mx / mn
        ax.text(mn - 120, i, f"{mn:.0f}", va="center", ha="right", fontsize=8.3, fontweight="bold", color="#334155")
        ax.text(mx + 140, i, f"{mx:.0f} ({ratio:.1f}:1)", va="center", ha="left", fontsize=8.3, fontweight="bold", color=col)
    ax.set_yticks(y_pos)
    ax.set_yticklabels([g[0] for g in gens])
    ax.invert_yaxis()
    ax.set_xlim(-700, 14100)
    ax.set_xticks([0, 2000, 4000, 6000, 8000, 10000, 12000])
    ax.set_xlabel("Dải tốc độ khóa kín thực đo [RPM]")
    ax.set_title("A. Mở rộng dải tốc độ thực đo (Sàn thấp → Trần OVM + FW)")

    # Panel B: 6-Step Historical Profile MAE & Power Comparison
    ax = axes[0, 1]
    s33_ort_p = load_json(V33_ROOT / "02_profile_ortega" / "summary.json")
    s33_smo_p = load_json(V33_ROOT / "02_profile_smo" / "summary.json")
    p_v33_ort = float(np.mean([p["p_in_w"] for p in s33_ort_p["plateaus"]]))
    p_v33_smo = float(np.mean([p["p_in_w"] for p in s33_smo_p["plateaus"]]))

    tc2 = s35["tc2_observer_6step_profile"]
    labels_b = [
        "6-Step\nv2.4 IMC",
        "FOC v3.2\nOrtega",
        "FOC v3.3\nOrtega",
        "FOC v3.3\nSMO",
        "FOC v3.5\nOrtega",
        "FOC v3.5\nSMO",
        "FOC v3.5\nHYBRID",
    ]
    mae_vals = [
        17.1,
        1.8,
        s33["profile_6step_live"]["ortega_v33"]["mae_rpm"],
        s33["profile_6step_live"]["smo_v33_ls25"]["mae_rpm"],
        tc2["observer_v35_h6_700"]["mae_rpm"],
        tc2["smo_v35_h6_700"]["mae_rpm"],
        tc2["hybrid_v35_h6_700"]["mae_rpm"],
    ]
    p_vals = [
        3.80,  # Approx reported 6-step average on profile
        3.85,  # Midpoint of 2.8..4.9 W reported in v3.2
        round(p_v33_ort, 2),
        round(p_v33_smo, 2),
        tc2["observer_v35_h6_700"]["avg_p_in_w"],
        tc2["smo_v35_h6_700"]["avg_p_in_w"],
        tc2["hybrid_v35_h6_700"]["avg_p_in_w"],
    ]
    x = np.arange(len(labels_b))
    w = 0.34
    b1 = ax.bar(x - w / 2 - 0.02, mae_vals, w, label="Sai số xác lập MAE [RPM]", color="#2563EB", alpha=0.88)
    ax.set_ylabel("MAE [RPM]", color="#1D4ED8")
    ax.tick_params(axis="y", labelcolor="#1D4ED8")
    ax.set_ylim(0, 22.0)
    for rect, v in zip(b1, mae_vals):
        ax.text(rect.get_x() + rect.get_width() / 2, v + 0.35, f"{v:.1f}", ha="center", va="bottom", fontsize=7.5, color="#1E40AF", fontweight="bold")

    ax2 = ax.twinx()
    ax2.spines["top"].set_visible(False)
    b2 = ax2.bar(x + w / 2 + 0.02, p_vals, w, label="Công suất TB P_in [W]", color="#059669", alpha=0.82)
    ax2.set_ylabel("Công suất nguồn TB P_in [W]", color="#047857")
    ax2.tick_params(axis="y", labelcolor="#047857")
    ax2.set_ylim(0, 6.8)
    ax2.grid(False)
    for rect, v in zip(b2, p_vals):
        ax2.text(rect.get_x() + rect.get_width() / 2 + 0.03, v + 0.12, f"{v:.2f}W", ha="center", va="bottom", fontsize=7.3, color="#065F46", fontweight="bold")

    ax.set_xticks(x)
    ax.set_xticklabels(labels_b, fontsize=8.0)
    ax.set_title("B. Biên dạng 6 bậc (2200–4200 RPM): MAE & Công suất nguồn P_in")
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper right", framealpha=0.92)

    # Panel C: Bus-Pumping V_bus Swing Reduction (log scale)
    ax = axes[1, 0]
    bp_labels = ["FOC v3.2\n(Không bảo vệ\nhiccup 9.71 V)", "FOC v3.3\n(Ortega OVP\n5000→2500)", "FOC v3.5\n(HYBRID OVP\n5000→2500)"]
    bp_vals = [
        s33["bus_pumping_ab_live"]["v32_unprotected"]["vbus_swing_mv"],
        s33["bus_pumping_ab_live"]["v33_protected"]["vbus_swing_mv"],
        s35["tc8_bus_pumping_and_flying_start"]["bus_pumping"]["vbus_swing_mv"],
    ]
    bp_cols = [COLORS["v32"], COLORS["v33_ort"], COLORS["v35_hyb"]]
    bars = ax.bar(np.arange(3), bp_vals, width=0.48, color=bp_cols, alpha=0.88, edgecolor="#1E293B", linewidth=0.7)
    ax.set_yscale("log")
    ax.set_ylim(10, 6000)
    ax.set_xticks(np.arange(3))
    ax.set_xticklabels(bp_labels, fontsize=8.5)
    ax.set_ylabel("Biên độ dao động V_bus [mV] (thang log)")
    ax.set_title("C. Bảo vệ bơm áp ngược Adapter 12V (Bus-Pumping OVP)")
    for rect, v in zip(bars, bp_vals):
        tag = f"{v} mV\n({bp_vals[0]/v:.1f}× ổn định hơn)" if v < 500 else f"{v} mV\n(Sập nguồn hiccup!)"
        ax.text(rect.get_x() + rect.get_width() / 2, v * 1.15, tag, ha="center", va="bottom", fontsize=8.2, fontweight="bold")

    # Panel D: Direct 4-Gen Time-Series Overlay on Exact 6-Step Profile
    ax = axes[1, 1]
    t24, r24 = align_profile_trace(load_csv(V24_ROOT / "06_speed_pi_tuning" / "02_imc_kp28_ki145_adv10_sl.csv"), "2200")
    t32, r32 = align_profile_trace(load_csv(V32_ROOT / "05_speed_pi_tuning_vs_6step" / "02_flux854_kp2000_ki12000_foc.csv"), "2200")
    t33, r33 = align_profile_trace(load_csv(V33_ROOT / "02_profile_ortega" / "foc.csv"), "2200")
    t35s, r35s = align_profile_trace(load_csv(RAW_DIR / "tc2_smo_v35_h6_700_foc.csv"), "2200")
    t35h, r35h = align_profile_trace(load_csv(RAW_DIR / "tc2_hybrid_v35_h6_700_foc.csv"), "2200")

    # Ideal reference staircase
    t_ref = [0, 2.5, 2.5, 5.0, 5.0, 7.5, 7.5, 10.0, 10.0, 12.5, 12.5, 15.0]
    y_ref = [2200, 2200, 3200, 3200, 4200, 4200, 2600, 2600, 3600, 3600, 2000, 2000]
    ax.plot(t_ref, y_ref, "--", color=COLORS["ref"], lw=1.3, label="Tốc độ đặt (Ref)", zorder=2)
    ax.plot(t24, r24, color=COLORS["v24"], lw=1.1, alpha=0.65, label="6-Step v2.4 IMC (σ=141.5)")
    ax.plot(t32, r32, color=COLORS["v32"], lw=1.2, alpha=0.75, label="FOC v3.2 Ortega (3s/bậc, vọt lố 557)")
    ax.plot(t33, r33, color=COLORS["v33_ort"], lw=1.2, alpha=0.75, label="FOC v3.3 Ortega (σ=20.6, 4.49 W)")
    ax.plot(t35s, r35s, color=COLORS["v35_smo"], lw=1.6, label="FOC v3.5 SMO (MAE=3.5, σ=25.1, 2.60 W)")
    ax.plot(t35h, r35h, color=COLORS["v35_hyb"], lw=1.35, alpha=0.85, label="FOC v3.5 HYBRID (2.53 W, 16 kHz)")
    ax.set_xlim(0, 15.0)
    ax.set_ylim(1600, 4800)
    ax.set_xlabel("Thời gian căn chỉnh theo bước 3200 RPM [s]")
    ax.set_ylabel("Tốc độ thực đo [RPM]")
    ax.set_title("D. Chồng đồ thị thực đo 4 thế hệ trên cùng biên dạng 6 bậc")
    ax.legend(loc="upper right", fontsize=7.6, framealpha=0.92)

    fig.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(PLOTS_DIR / "01_4gen_evolution_comparison.png", dpi=180)
    plt.close(fig)


def make_fig2_v35_observers_and_isr(s35: dict[str, Any]) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(14.5, 9.6), dpi=180)
    fig.suptitle(
        "FOC v3.5.0 Nội bộ: So sánh Observer (Ortega vs SMO vs HYBRID), Công suất & Ngân sách ISR 16 kHz",
        fontsize=13, fontweight="bold", y=0.98,
    )
    tc2 = s35["tc2_observer_6step_profile"]
    runs = [
        ("observer_v35_h6_700", "Ortega (H6=700)", COLORS["v35_obs"]),
        ("smo_v35_h6_700", "SMO (H6=700)", COLORS["v35_smo"]),
        ("hybrid_v35_h6_700", "HYBRID (H6=700)", COLORS["v35_hyb"]),
        ("hybrid_v35_h6_0", "HYBRID (H6=0)", COLORS["v35_hyb0"]),
    ]

    # Panel A: 6-step speed tracking overlay
    ax = axes[0, 0]
    t_ref = [0, 2.5, 2.5, 5.0, 5.0, 7.5, 7.5, 10.0, 10.0, 12.5, 12.5, 15.0]
    y_ref = [2200, 2200, 3200, 3200, 4200, 4200, 2600, 2600, 3600, 3600, 2000, 2000]
    ax.plot(t_ref, y_ref, "--", color=COLORS["ref"], lw=1.3, label="Ref (6000 RPM/s slew)")
    for key, lbl, col in runs:
        t, r = align_profile_trace(load_csv(RAW_DIR / f"tc2_{key}_foc.csv"), "2200")
        ax.plot(t, r, color=col, lw=1.45, alpha=0.88, label=f"{lbl} (MAE={tc2[key]['mae_rpm']})")
    ax.set_xlim(0, 15.0)
    ax.set_ylim(1750, 4550)
    ax.set_xlabel("Thời gian [s]")
    ax.set_ylabel("Tốc độ [RPM]")
    ax.set_title("A. Đáp ứng bám tốc độ 6 bậc trong FOC v3.5.0 (50 Hz)")
    ax.legend(loc="upper right", framealpha=0.92)

    # Panel B: Power per speed plateau (v3.5 vs v3.3 Ortega baseline)
    ax = axes[0, 1]
    s33_ort_p = load_json(V33_ROOT / "02_profile_ortega" / "summary.json")
    s33_smo_p = load_json(V33_ROOT / "02_profile_smo" / "summary.json")
    order_rpm = [2000, 2200, 2600, 3200, 3600, 4200]

    def power_by_rpm(plateaus: list[dict[str, Any]]) -> list[float]:
        m = {int(p["target_rpm"]): float(p["p_in_w"]) for p in plateaus}
        return [m[r] for r in order_rpm]

    ax.plot(order_rpm, power_by_rpm(s33_ort_p["plateaus"]), "s--", color=COLORS["v33_ort"], lw=1.5, ms=5.5, label="FOC v3.3 Ortega (Ref cũ)")
    ax.plot(order_rpm, power_by_rpm(s33_smo_p["plateaus"]), "d--", color=COLORS["v33_smo"], lw=1.4, ms=5.5, label="FOC v3.3 SMO (Ref cũ)")
    for key, lbl, col in runs:
        ax.plot(order_rpm, power_by_rpm(tc2[key]["plateaus"]), "o-", color=col, lw=1.7, ms=5.5, label=f"v3.5 {lbl}")
    ax.set_xlabel("Tốc độ đặt [RPM]")
    ax.set_ylabel("Công suất nguồn Adapter P_in [W]")
    ax.set_title("B. Công suất tiêu thụ không tải: v3.5 giảm ~40–50% so với v3.3 Ortega")
    ax.set_ylim(1.0, 6.4)
    ax.legend(loc="upper left", fontsize=7.8, ncol=2, framealpha=0.92)

    # Panel C: Metrics Bar Comparison
    ax = axes[1, 0]
    x = np.arange(len(runs))
    w = 0.25
    maes = [tc2[k]["mae_rpm"] for k, _, _ in runs]
    stds = [tc2[k]["avg_stdev_rpm"] for k, _, _ in runs]
    ovs = [tc2[k]["dynamics"]["max_overshoot_rpm"] / 10.0 for k, _, _ in runs]  # scaled /10 for clarity
    swings = [tc2[k]["vbus_swing_mv"] for k, _, _ in runs]

    b1 = ax.bar(x - 1.5 * w, maes, w, label="MAE [RPM]", color="#2563EB")
    b2 = ax.bar(x - 0.5 * w, stds, w, label="avg σ_RPM [RPM]", color="#059669")
    b3 = ax.bar(x + 0.5 * w, ovs, w, label="Max Overshoot / 10 [×10 RPM]", color="#D97706")
    b4 = ax.bar(x + 1.5 * w, swings, w, label="V_bus swing [mV]", color="#DC2626", alpha=0.85)
    for bars, fmt in [(b1, "{:.1f}"), (b2, "{:.1f}"), (b3, "{:.0f}"), (b4, "{:.0f}")]:
        for rect in bars:
            v = rect.get_height()
            ax.text(rect.get_x() + rect.get_width() / 2, v + 1.5, fmt.format(v), ha="center", va="bottom", fontsize=7.3, fontweight="bold")
    ax.set_xticks(x)
    ax.set_xticklabels([lbl for _, lbl, _ in runs], fontsize=8.5)
    ax.set_ylim(0, 120)
    ax.set_ylabel("Giá trị chỉ tiêu")
    ax.set_title("C. Tổng hợp chỉ tiêu bám tốc độ & ổn định nguồn (TC2)")
    ax.legend(loc="upper left", ncol=2, fontsize=7.8, framealpha=0.92)

    # Panel D: DWT->CYCCNT ISR Timing Budget (0V Bench vs Live 16,008 Hz)
    ax = axes[1, 1]
    b0 = s35["tc1_idle_bench_ident_nvm"]["bench_0v"]
    isr_labels = [
        "IDLE\n(800 Hz)",
        "Ortega\n(H6=700)",
        "SMO\n(H6=700)",
        "HYBRID\n(H6=0)",
        "HYBRID\n(H6=700)",
    ]
    avg_us = [
        s35["tc1_idle_bench_ident_nvm"]["idle_stats"]["idle_perf"]["avg_us"],
        tc2["observer_v35_h6_700"]["live_perf"]["avg_us"],
        tc2["smo_v35_h6_700"]["live_perf"]["avg_us"],
        tc2["hybrid_v35_h6_0"]["live_perf"]["avg_us"],
        tc2["hybrid_v35_h6_700"]["live_perf"]["avg_us"],
    ]
    max_us = [
        s35["tc1_idle_bench_ident_nvm"]["idle_stats"]["idle_perf"]["max_us"],
        tc2["observer_v35_h6_700"]["live_perf"]["max_us"],
        tc2["smo_v35_h6_700"]["live_perf"]["max_us"],
        tc2["hybrid_v35_h6_0"]["live_perf"]["max_us"],
        tc2["hybrid_v35_h6_700"]["live_perf"]["max_us"],
    ]
    x = np.arange(len(isr_labels))
    w = 0.34
    ba = ax.bar(x - w / 2, avg_us, w, label="ISR trung bình (live 16,008 Hz)", color="#2563EB", alpha=0.88)
    bm = ax.bar(x + w / 2, max_us, w, label="ISR đỉnh max (live 16,008 Hz)", color="#F59E0B", alpha=0.9)
    for rect in list(ba) + list(bm):
        v = rect.get_height()
        ax.text(rect.get_x() + rect.get_width() / 2, v + 0.9, f"{v:.1f}", ha="center", va="bottom", fontsize=7.8, fontweight="bold")

    ax.axhline(40.0, color="#D97706", ls=":", lw=1.3, label="Ngưỡng cảnh báo soft (40.0 µs)")
    ax.axhline(52.2, color="#DC2626", ls="--", lw=1.4, label="Cửa sổ scan ADC thực (52.2 µs)")
    ax.axhline(62.5, color="#1E293B", ls="-.", lw=1.2, label="Chu kỳ PWM 16 kHz (62.5 µs)")
    ax.set_xticks(x)
    ax.set_xticklabels(isr_labels, fontsize=8.4)
    ax.set_ylim(0, 82)
    ax.set_ylabel("Thời gian thực thi ISR DWT->CYCCNT [µs]")
    ax.set_title("D. Ngân sách thời gian thực STM32F401 (84 MHz, FLASH=0x0702)")
    ax.legend(loc="upper left", fontsize=7.4, ncol=2, framealpha=0.92)
    ax.text(
        0.50, 0.72,
        f"0V Bench: Obs={b0['observer']['avg_us']}µs | SMO={b0['smo']['avg_us']}µs | HYB={b0['hybrid']['avg_us']}/{b0['hybrid']['max_us']}µs | Scope={b0['stages_us']['scope_us']}µs",
        transform=ax.transAxes, ha="center", va="center", fontsize=7.4,
        bbox=dict(boxstyle="round,pad=0.28", facecolor="#EFF6FF", edgecolor="#93C5FD", alpha=0.95),
    )

    fig.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(PLOTS_DIR / "02_v35_observer_ab_6step_profile.png", dpi=180)
    plt.close(fig)


def make_fig3_low_rpm_and_symmetry(s35: dict[str, Any]) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(14.5, 9.6), dpi=180)
    fig.suptitle(
        "Sàn tốc độ thấp (TC3: 2000 → 550 RPM), Đối xứng hai chiều CW/CCW & Khớp từ thông BEMF (TC4)",
        fontsize=13, fontweight="bold", y=0.98,
    )

    # Panel A: Low-RPM sigma comparison across observers + blend zone
    ax = axes[0, 0]
    tc3 = s35["tc3_low_rpm_floor"]
    ax.axvspan(1400, 2200, color="#FEF3C7", alpha=0.55, label="Vùng trộn HYBRID (1400–2200 RPM)")
    series_tc3 = [
        ("observer", "Ortega (DT=12, DOB=15)", COLORS["v35_obs"], "o-"),
        ("smo", "SMO (DT=12, DOB=15)", COLORS["v35_smo"], "s-"),
        ("hybrid", "HYBRID (DT=12, DOB=15)", COLORS["v35_hyb"], "^-"),
        ("hybrid_lownoise_dt0_dob0", "HYBRID Low-Noise (DT=0, DOB=0)", COLORS["v35_ln"], "D-"),
    ]
    for key, lbl, col, fmt in series_tc3:
        pts = [p for p in tc3[key]["points"] if p["locked_pct"] >= 85.0]
        xs = [p["target_rpm"] for p in pts]
        ys = [p["rpm_stdev"] for p in pts]
        ax.plot(xs, ys, fmt, color=col, lw=1.7, ms=5.8, label=lbl)
    ax.invert_xaxis()
    ax.set_xlim(2100, 580)
    ax.set_ylim(0, 128)
    ax.set_xlabel("Tốc độ đặt giảm dần [RPM] (khóa ≥ 85%)")
    ax.set_ylabel("Độ rung tốc độ xác lập σ_RPM [RPM]")
    ax.set_title("A. Độ mịn tốc độ thấp: Ảnh hưởng của DT_ff + DOB ở không tải")
    ax.annotate(
        "850 RPM: σ = 15.5 RPM\n(6× mịn hơn DT=12+DOB!)",
        xy=(850, 15.5), xytext=(1560, 4.5),
        arrowprops=dict(arrowstyle="->", color=COLORS["v35_ln"], lw=1.3),
        fontsize=8.0, fontweight="bold", color=COLORS["v35_ln"],
        bbox=dict(boxstyle="round,pad=0.25", fc="white", ec=COLORS["v35_ln"], alpha=0.95),
    )
    ax.legend(loc="upper left", fontsize=7.6, framealpha=0.92)

    # Panel B: Live 50 Hz Low-RPM Staircase Trace (HYBRID Default vs Low-Noise)
    ax = axes[0, 1]
    for fn, lbl, col in [
        ("tc3_lowrpm_hybrid_foc.csv", "HYBRID (DT=12, DOB=15): 95.4% @ 622.5 RPM", COLORS["v35_hyb"]),
        ("tc3_lowrpm_hybrid_lownoise_dt0_dob0_foc.csv", "HYBRID Low-Noise (DT=0, DOB=0): 100% @ 655.5 RPM", COLORS["v35_ln"]),
    ]:
        rows = load_csv(RAW_DIR / fn)
        t = np.array([float(r["host_t_s"]) for r in rows])
        t = t - t[0]
        rpm = np.array([float(r["rpm"]) for r in rows])
        ax.plot(t, rpm, color=col, lw=1.35, alpha=0.88, label=lbl)
    ax.axhspan(1400, 2200, color="#FEF3C7", alpha=0.35)
    ax.set_xlabel("Thời gian thí nghiệm [s]")
    ax.set_ylabel("Tốc độ thực đo [RPM]")
    ax.set_ylim(0, 2350)
    ax.set_title("B. Quét bậc thang tốc độ thấp 2000 → 550 RPM (Chuyển tiếp mượt qua vùng trộn)")
    ax.legend(loc="lower left", fontsize=8.0, framealpha=0.92)

    # Panel C: CW vs CCW Symmetry (+/-1500..4500 RPM)
    ax = axes[1, 0]
    pairs = s35["tc4_cw_ccw_symmetry"]["symmetry_pairs"]
    x = np.arange(len(pairs))
    w = 0.34
    cw_p = [p["cw_p_w"] for p in pairs]
    ccw_p = [p["ccw_p_w"] for p in pairs]
    asyms = [p["asym_pct"] for p in pairs]
    b1 = ax.bar(x - w / 2, cw_p, w, label="Chiều thuận CW — P_in [W]", color=COLORS["v35_obs"], alpha=0.88)
    b2 = ax.bar(x + w / 2, ccw_p, w, label="Chiều ngược CCW — P_in [W]", color=COLORS["v35_hyb"], alpha=0.85)
    for i, (r1, r2, a) in enumerate(zip(b1, b2, asyms)):
        top = max(r1.get_height(), r2.get_height())
        ax.text(i, top + 0.14, f"ΔRPM = {a:.2f}%", ha="center", va="bottom", fontsize=8.1, fontweight="bold", color="#0F172A")
    ax.set_xticks(x)
    ax.set_xticklabels([f"±{p['rpm_abs']} RPM" for p in pairs])
    ax.set_ylim(0, 5.1)
    ax.set_ylabel("Công suất nguồn P_in [W]")
    ax.set_title("C. Đối xứng hai chiều CW / CCW trong HYBRID (Lệch tốc độ < 0.39%)")
    ax.legend(loc="upper left", framealpha=0.92)

    # Panel D: Independent Linear BEMF Fit |V_dq| vs omega_e
    ax = axes[1, 1]
    cw_pts = s35["tc4_cw_ccw_symmetry"]["cw"]["points"]
    ccw_pts = s35["tc4_cw_ccw_symmetry"]["ccw"]["points"]
    we_cw = [abs(p["rpm_mean"]) * POLE_PAIRS * 2.0 * math.pi / 60.0 for p in cw_pts]
    v_cw = [p["vmag_mean_mv"] / 1000.0 for p in cw_pts]
    we_ccw = [abs(p["rpm_mean"]) * POLE_PAIRS * 2.0 * math.pi / 60.0 for p in ccw_pts]
    v_ccw = [p["vmag_mean_mv"] / 1000.0 for p in ccw_pts]

    fit = s35["tc4_cw_ccw_symmetry"]["bemf_linear_fit"]
    we_line = np.linspace(0, 3600, 100)
    v_line = (fit["psi_f_uwb"] * 1e-6) * we_line + (fit["v_intercept_mv"] / 1000.0)
    ax.plot(we_line, v_line, "-", color="#1E293B", lw=1.6, label=f"Khớp tuyến tính: ψ_f = {fit['psi_f_uwb']} µWb, V0 = {fit['v_intercept_mv']} mV (R²={fit['r2']})")
    ax.scatter(we_cw, v_cw, s=62, color=COLORS["v35_obs"], marker="o", zorder=4, label="Thực đo CW (1500–4500 RPM)")
    ax.scatter(we_ccw, v_ccw, s=62, color=COLORS["v35_hyb"], marker="x", lw=2.0, zorder=5, label="Thực đo CCW (-1500 đến -4500 RPM)")
    ax.set_xlim(0, 3600)
    ax.set_ylim(0, 3.4)
    ax.set_xlabel("Tần số góc điện ω_e = 2π · 7 · |RPM| / 60 [rad/s]")
    ax.set_ylabel("Biên độ điện áp pha |V_dq| [V]")
    ax.set_title("D. Kiểm chứng chéo từ thông ψ_f độc lập bằng đường đặc tuyến BEMF")
    ax.legend(loc="upper left", fontsize=8.0, framealpha=0.92)
    ax.text(
        0.97, 0.06,
        "So sánh ψ_f:\n• Khớp BEMF TC4: 914.7 µWb\n• Auto-ID v2 TC1: 959 µWb (+4.8%)\n• Khớp v3.2 cũ: 895.1 µWb (-2.1%)",
        transform=ax.transAxes, ha="right", va="bottom", fontsize=7.9,
        bbox=dict(boxstyle="round,pad=0.35", fc="#F0FDF4", ec="#86EFAC"),
    )

    fig.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(PLOTS_DIR / "03_low_rpm_floor_and_cw_ccw_symmetry.png", dpi=180)
    plt.close(fig)


def make_fig4_scope_16khz_ab(s35: dict[str, Any]) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(14.5, 9.6), dpi=180)
    fig.suptitle(
        "Scope 16 kHz Hardware-Triggered (TC5): Ma trận A/B Sóng hài Dead-Time/H6-PR & Trung bình hóa đồng bộ 1×→4×→8×",
        fontsize=12.5, fontweight="bold", y=0.98,
    )
    m3000 = s35["tc5_scope_16khz_ab_matrix"]["rpm_3000"]
    m2000 = s35["tc5_scope_16khz_ab_matrix"]["rpm_2000"]

    def read_scope(fn: str) -> tuple[np.ndarray, np.ndarray]:
        rows = load_csv(RAW_DIR / fn)
        t_ms = np.array([float(r["t_ms"]) for r in rows])
        iu = np.array([float(r["iu_ma"]) for r in rows])
        return t_ms, iu

    # Panel A: 3000 RPM Phase-U Time Waveform (0..10 ms zoom)
    ax = axes[0, 0]
    wave_cfg = [
        ("tc5_S2_3000_v34_dt0_h6_0_4x.csv", "v3.4 Base (DT=0, 4×): H5+H7=36.3 mA", COLORS["v24"], 1.35, "--"),
        ("tc5_S4_3000_v35_dt12_h6_0_4x.csv", "v3.5 DT=12 (4×): H5+H7=27.0 mA", COLORS["v35_obs"], 1.5, "-"),
        ("tc5_S5_3000_v35_dt12_h6_0_8x.csv", "v3.5 DT=12 (8×): HF=2.77, SNR=15.6 dB", COLORS["v35_smo"], 1.8, "-"),
        ("tc5_S7_3000_v35_dt12_h6_700_4x.csv", "v3.5 DT=12+H6=700 (4×): H5+H7=28.8 mA", COLORS["v35_hyb"], 1.25, ":"),
    ]
    for fn, lbl, col, lw, ls in wave_cfg:
        t_ms, iu = read_scope(fn)
        mk = t_ms <= 10.0
        ax.plot(t_ms[mk], iu[mk], ls, color=col, lw=lw, alpha=0.9, label=lbl)
    ax.set_xlim(0, 10.0)
    ax.set_xlabel("Thời gian từ mốc kích THETA0 [ms]")
    ax.set_ylabel("Dòng pha I_U [mA]")
    ax.set_title("A. Dạng sóng dòng pha I_U ở 3000 RPM (16 kHz, 0–10 ms)")
    ax.legend(loc="upper right", fontsize=7.6, framealpha=0.92)

    # Panel B: 3000 RPM FFT Spectrum (0..4000 Hz)
    ax = axes[0, 1]
    fft_cfg = [
        ("tc5_S1_3000_v34_dt0_h6_0_1x.csv", "v3.4 Base 1× (HF=9.10)", COLORS["v24"], 1.15),
        ("tc5_S4_3000_v35_dt12_h6_0_4x.csv", "v3.5 DT=12 4× (THD57=13.9%)", COLORS["v35_obs"], 1.55),
        ("tc5_S5_3000_v35_dt12_h6_0_8x.csv", "v3.5 DT=12 8× (HF=2.77)", COLORS["v35_smo"], 1.75),
        ("tc5_S7_3000_v35_dt12_h6_700_4x.csv", "v3.5 DT=12+H6=700 4×", COLORS["v35_hyb"], 1.3),
    ]
    for fn, lbl, col, lw in fft_cfg:
        _, iu = read_scope(fn)
        n = len(iu)
        win = np.hanning(n)
        spec = np.abs(np.fft.rfft((iu - np.mean(iu)) * win)) * (2.0 / np.sum(win))
        freqs = np.fft.rfftfreq(n, d=1.0 / 16000.0)
        mk = freqs <= 4000.0
        ax.plot(freqs[mk], spec[mk], color=col, lw=lw, alpha=0.88, label=lbl)
    for f_mark, tag, dx, ha, y_pos in [
        (350, "f1", 35, "left", 285),
        (700, "2·f1\n(lệch P/N)", 35, "left", 315),
        (1750, "H5", 35, "left", 285),
        (2450, "H7", -35, "right", 285),
    ]:
        ax.axvline(f_mark, color="#94A3B8", ls=":", lw=1.0)
        ax.text(f_mark + dx, y_pos, tag, fontsize=7.6, color="#334155", fontweight="bold", ha=ha)
    ax.axvspan(2800, 4000, color="#F1F5F9", alpha=0.7)
    ax.text(3400, 210, "Nền nhiễu HF\n(>2.8 kHz)", ha="center", fontsize=7.8, color="#475569")
    ax.set_xlim(0, 4000)
    ax.set_ylim(0, 355)
    ax.set_xlabel("Tần số [Hz]")
    ax.set_ylabel("Biên độ phổ dòng I_U [mA]")
    ax.set_title("B. Phổ FFT cửa sổ Hann ở 3000 RPM (0–4000 Hz)")
    ax.legend(loc="upper right", fontsize=7.6, framealpha=0.92)

    # Panel C: 2000 RPM Coherent Averaging 1x -> 4x -> 8x Time-Domain
    ax = axes[1, 0]
    for fn, lbl, col, lw, alpha in [
        ("tc5_S9_2000_v35_dt12_h6_0_1x.csv", "1× Single-shot: HF=8.70 mA, SNR=4.97 dB", "#94A3B8", 1.15, 0.72),
        ("tc5_S10_2000_v35_dt12_h6_0_4x.csv", "4× Coherent Avg: HF=3.93 mA, SNR=13.25 dB", COLORS["v35_obs"], 1.5, 0.88),
        ("tc5_S11_2000_v35_dt12_h6_0_8x.csv", "8× Coherent Avg: HF=2.65 mA, SNR=16.20 dB (+11.2 dB!)", COLORS["v35_smo"], 1.9, 0.96),
    ]:
        t_ms, iu = read_scope(fn)
        mk = t_ms <= 14.0
        ax.plot(t_ms[mk], iu[mk], color=col, lw=lw, alpha=alpha, label=lbl)
    ax.set_xlim(0, 14.0)
    ax.set_xlabel("Thời gian từ mốc THETA0 [ms]")
    ax.set_ylabel("Dòng pha I_U [mA]")
    ax.set_title("C. Trung bình hóa đồng bộ pha THETA0 ở 2000 RPM (không tải ~180 mA)")
    ax.legend(loc="upper right", fontsize=7.6, framealpha=0.92)

    # Panel D: Quantitative Matrix Bars (H5+H7 & SNR across configs)
    ax = axes[1, 1]
    tags = [
        ("3000\nv3.4 1×", m3000["S1_3000_v34_dt0_h6_0_1x"]["stats"]),
        ("3000\nv3.4 4×", m3000["S2_3000_v34_dt0_h6_0_4x"]["stats"]),
        ("3000\nDT12 4×", m3000["S4_3000_v35_dt12_h6_0_4x"]["stats"]),
        ("3000\nDT12 8×", m3000["S5_3000_v35_dt12_h6_0_8x"]["stats"]),
        ("3000\nH6=700 4×", m3000["S7_3000_v35_dt12_h6_700_4x"]["stats"]),
        ("2000\nDT12 1×", m2000["S9_2000_v35_dt12_h6_0_1x"]["stats"]),
        ("2000\nDT12 8×", m2000["S11_2000_v35_dt12_h6_0_8x"]["stats"]),
    ]
    x = np.arange(len(tags))
    w = 0.36
    h57 = [t[1]["h57_rms_ma"] for t in tags]
    snr = [t[1]["snr_hf_db"] for t in tags]
    b1 = ax.bar(x - w / 2, h57, w, label="Sóng hài H5+H7 RMS [mA]", color="#DC2626", alpha=0.84)
    ax.set_ylabel("H5+H7 RMS [mA]", color="#B91C1C")
    ax.tick_params(axis="y", labelcolor="#B91C1C")
    ax.set_ylim(0, 108)
    for rect, v in zip(b1, h57):
        ax.text(rect.get_x() + rect.get_width() / 2, v + 1.8, f"{v:.1f}", ha="center", va="bottom", fontsize=7.4, color="#991B1B", fontweight="bold")

    ax2 = ax.twinx()
    ax2.spines["top"].set_visible(False)
    ax2.grid(False)
    b2 = ax2.bar(x + w / 2, snr, w, label="Tỷ số tín hiệu / nhiễu HF SNR [dB]", color="#059669", alpha=0.85)
    ax2.set_ylabel("SNR nền HF (>2.8 kHz) [dB]", color="#047857")
    ax2.tick_params(axis="y", labelcolor="#047857")
    ax2.set_ylim(0, 20.5)
    for rect, v in zip(b2, snr):
        ax2.text(rect.get_x() + rect.get_width() / 2, v + 0.35, f"{v:.1f}", ha="center", va="bottom", fontsize=7.4, color="#065F46", fontweight="bold")

    ax.set_xticks(x)
    ax.set_xticklabels([t[0] for t in tags], fontsize=7.8)
    ax.set_title("D. Tổng hợp giảm H5+H7 & tăng SNR qua trung bình hóa đồng bộ")
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper center", fontsize=7.6, framealpha=0.92)

    fig.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(PLOTS_DIR / "04_scope_16khz_ab_harmonics_and_snr.png", dpi=180)
    plt.close(fig)


def make_fig5_dynamic_step_and_zero_stutter(s35: dict[str, Any]) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(14.5, 9.6), dpi=180)
    fig.suptitle(
        "Chụp đáp ứng động 8 kHz STEP-Trigger (TC6) & Stress Test 5× Scope Dump không giật (TC7)",
        fontsize=13, fontweight="bold", y=0.98,
    )

    # Load TC6 8 kHz scope CSV
    rows6 = load_csv(RAW_DIR / "tc6_step_3000_to_4200_8khz.csv")
    t6 = np.array([float(r["t_ms"]) for r in rows6])
    rpm6 = np.array([float(r["rpm"]) for r in rows6])
    iq6 = np.array([float(r["iq_ma"]) for r in rows6])
    id6 = np.array([float(r["id_ma"]) for r in rows6])
    vb6 = np.array([float(r["vbus_mv"]) for r in rows6])

    # Panel A: TC6 8 kHz RPM transient vs 6000 RPM/s slew rate
    ax = axes[0, 0]
    ax.plot(t6, rpm6, color=COLORS["v35_obs"], lw=1.6, label="Tốc độ thực đo 8 kHz (512/512 mẫu)")
    rpm_ideal = rpm6[:16].mean() + 6000.0 * (t6 / 1000.0)
    ax.plot(t6, rpm_ideal, "--", color=COLORS["v35_hyb"], lw=1.35, label="Đường dốc lý thuyết 6,000 RPM/s")
    ax.set_xlim(0, 64.0)
    ax.set_xlabel("Thời gian từ mốc kích phần cứng SCOPE_TRIG_STEP [ms]")
    ax.set_ylabel("Tốc độ rotor [RPM]")
    ax.set_title("A. TC6: Chụp bậc tốc độ 3000 → 4200 RPM ở 8 kHz (64.0 ms)")
    ax.legend(loc="upper left", framealpha=0.92)
    tc6 = s35["tc6_scope_dynamic_step_8khz"]
    rate_meas = tc6["rpm_delta"] / (tc6["window_ms"] / 1000.0)
    ax.text(
        0.97, 0.08,
        f"ΔRPM = +{tc6['rpm_delta']} RPM / 64 ms\nGia tốc thực = {rate_meas:.0f} RPM/s\n(khớp slew 6,000 RPM/s trong 4.4%!)",
        transform=ax.transAxes, ha="right", va="bottom", fontsize=8.0,
        bbox=dict(boxstyle="round,pad=0.32", fc="#EFF6FF", ec="#93C5FD"),
    )

    # Panel B: TC6 Iq, Id, Vbus at 8 kHz
    ax = axes[0, 1]
    ax.plot(t6, iq6, color=COLORS["v35_smo"], lw=1.25, alpha=0.92, label=f"I_q [mA] (đỉnh = {tc6['iq_peak_ma']} mA)")
    ax.plot(t6, id6, color=COLORS["v35_hyb0"], lw=1.0, alpha=0.72, label=f"I_d [mA] (RMS = {tc6['id_rms_ma']} mA)")
    ax.axhline(0, color="#94A3B8", lw=0.8)
    ax.set_xlim(0, 64.0)
    ax.set_xlabel("Thời gian từ mốc kích STEP [ms]")
    ax.set_ylabel("Dòng trục d-q [mA]")
    ax2 = ax.twinx()
    ax2.spines["top"].set_visible(False)
    ax2.grid(False)
    ax2.plot(t6, vb6 / 1000.0, color="#7C3AED", lw=1.1, alpha=0.75, label=f"V_bus [V] ({tc6['vbus_min_mv']/1000:.2f}–{tc6['vbus_max_mv']/1000:.2f} V)")
    ax2.set_ylabel("Điện áp V_bus [V]", color="#6D28D9")
    ax2.tick_params(axis="y", labelcolor="#6D28D9")
    ax2.set_ylim(11.4, 12.6)
    ax.set_title("B. TC6: Đáp ứng mô-men I_q, I_d và V_bus tức thời ở 8,000 Hz")
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper right", fontsize=7.6, framealpha=0.92)

    # Load TC7 50 Hz stutter stress logs
    tc7 = s35["tc7_zero_stutter_5x_stress"]
    f7 = load_csv(RAW_DIR / "tc7_stutter_50hz_foc.csv")
    t7_tel = load_csv(RAW_DIR / "tc7_stutter_50hz_tel.csv")
    t0_7 = float(f7[0]["host_t_s"])
    tf7 = np.array([float(r["host_t_s"]) - t0_7 for r in f7])
    rpm7 = np.array([float(r["rpm"]) for r in f7])
    tt7 = np.array([float(r["host_t_s"]) - t0_7 for r in t7_tel])
    vb7 = np.array([float(r["vbus_mv"]) / 1000.0 for r in t7_tel])
    it7 = np.array([float(r["itot_ma"]) for r in t7_tel])

    # Panel C: TC7 5x Consecutive Capture + Dump RPM trace
    ax = axes[1, 0]
    for i, (w0, w1) in enumerate(tc7["capture_windows_s"]):
        ax.axvspan(w0 - t0_7, w1 - t0_7, color="#FDE68A", alpha=0.55, label="5× Cửa sổ chụp & USB dump" if i == 0 else None)
        ax.text((w0 + w1) / 2 - t0_7, 3155, f"#{i+1}", ha="center", va="bottom", fontsize=7.8, fontweight="bold", color="#92400E")
    ax.plot(tf7, rpm7, color=COLORS["v35_obs"], lw=1.45, label=f"RPM 50 Hz (pre={tc7['rpm_pre_mean']}, dump={tc7['rpm_dump_mean']})")
    ax.axhline(3000, color=COLORS["ref"], ls="--", lw=1.0, alpha=0.6)
    ax.set_xlim(0, tf7[-1])
    ax.set_ylim(2820, 3210)
    ax.set_xlabel("Thời gian thí nghiệm [s]")
    ax.set_ylabel("Tốc độ thực đo [RPM]")
    ax.set_title("C. TC7: Stress 5× Scope 16 kHz liên tiếp (2,560/2,560 mẫu, 0 giật, 0 lỗi)")
    ax.legend(loc="lower left", fontsize=7.8, framealpha=0.92)

    # Panel D: TC7 V_bus & per-dump ISR max_us / DMA rate
    ax = axes[1, 1]
    reps = [r["rep"] for r in tc7["reps"]]
    isr_max = [r["perf"]["max_us"] for r in tc7["reps"]]
    isr_avg = [r["perf"]["avg_us"] for r in tc7["reps"]]
    dma_hz = [r["perf"]["dma_hz"] for r in tc7["reps"]]
    elapsed = [r["meta"]["elapsed_ms"] for r in tc7["reps"]]

    x = np.arange(len(reps))
    w = 0.34
    b1 = ax.bar(x - w / 2, isr_avg, w, label="ISR avg [µs]", color="#2563EB", alpha=0.88)
    b2 = ax.bar(x + w / 2, isr_max, w, label="ISR max [µs]", color="#F59E0B", alpha=0.9)
    ax.axhline(52.2, color="#DC2626", ls="--", lw=1.3, label="Cửa sổ scan ADC (52.2 µs)")
    for i, (ra, rm, hz, el) in enumerate(zip(b1, b2, dma_hz, elapsed)):
        ax.text(ra.get_x() + ra.get_width() / 2, ra.get_height() + 0.8, f"{ra.get_height():.1f}", ha="center", va="bottom", fontsize=7.6, fontweight="bold")
        ax.text(rm.get_x() + rm.get_width() / 2, rm.get_height() + 0.8, f"{rm.get_height():.1f}", ha="center", va="bottom", fontsize=7.6, fontweight="bold")
        ax.text(i, 45.2, f"{hz} Hz\n{el:.0f} ms\n512/512", ha="center", va="bottom", fontsize=7.2, color="#065F46",
                bbox=dict(boxstyle="round,pad=0.2", fc="#ECFDF5", ec="#6EE7B7"))
    ax.set_xticks(x)
    ax.set_xticklabels([f"Dump #{r}" for r in reps])
    ax.set_ylim(0, 62)
    ax.set_ylabel("Thời gian thực thi ISR [µs]")
    ax.set_title("D. TC7: Tải ISR & tốc độ DMA trong 5 lần USB Dump (0 irq_lock)")
    ax.legend(loc="upper center", ncol=3, fontsize=7.5, framealpha=0.94)

    fig.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(PLOTS_DIR / "05_dynamic_step_8khz_and_zero_stutter.png", dpi=180)
    plt.close(fig)


def make_fig6_bus_pumping_flying_and_high_rpm(s35: dict[str, Any]) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(14.5, 9.6), dpi=180)
    fig.suptitle(
        "Bảo vệ Bus-Pumping OVP (TC8A), Bắt trớn Passive Flying-Start (TC8B) & Trần OVM + FW (TC9)",
        fontsize=13, fontweight="bold", y=0.98,
    )

    # Panel A: Bus-Pumping V_bus A/B overlay (v3.2 Unprotected vs v3.3 Protected vs v3.5 HYBRID Protected)
    ax = axes[0, 0]
    t33_ab = load_csv(V33_ROOT / "03_bus_pumping_ab" / "tel.csv")
    unp = [r for r in t33_ab if r["phase"] == "v32_unprotected_decel"]
    if unp:
        tu = np.array([float(r["host_t_s"]) for r in unp])
        tu = tu - tu[0]
        vu = np.array([float(r["vbus_mv"]) / 1000.0 for r in unp])
        ax.plot(tu, vu, color=COLORS["v32"], lw=1.6, label="FOC v3.2 Không bảo vệ (5000→3000: sập 9.713 V, swing 2,300 mV)")
    pr33 = [r for r in t33_ab if r["phase"] == "v33_protected_decel"]
    if pr33:
        tp33 = np.array([float(r["host_t_s"]) for r in pr33])
        tp33 = tp33 - tp33[0]
        vp33 = np.array([float(r["vbus_mv"]) / 1000.0 for r in pr33])
        ax.plot(tp33, vp33, "--", color=COLORS["v33_ort"], lw=1.4, alpha=0.85, label="FOC v3.3 Ortega Bảo vệ (5000→2500: swing 42 mV)")

    t8a = load_csv(RAW_DIR / "tc8a_bus_pumping_tel.csv")
    dec = [r for r in t8a if r["phase"] == "decel_2500"]
    td = np.array([float(r["host_t_s"]) for r in dec])
    td = td - td[0]
    vd = np.array([float(r["vbus_mv"]) / 1000.0 for r in dec])
    ax.plot(td, vd, color=COLORS["v35_hyb"], lw=1.9, label="FOC v3.5 HYBRID Bảo vệ (5000→2500: 11.945–11.997 V, swing 52 mV)")
    ax.axhline(12.0, color="#94A3B8", ls=":", lw=1.0)
    ax.set_xlim(0, 2.5)
    ax.set_ylim(9.4, 12.5)
    ax.set_xlabel("Thời gian từ lệnh giảm tốc đột ngột [s]")
    ax.set_ylabel("Điện áp bus Adapter V_bus [V]")
    ax.set_title("A. TC8A: So sánh sốc áp Bus-Pumping (Ổn định hơn 44.2×)")
    ax.legend(loc="lower right", fontsize=7.5, framealpha=0.94)

    # Panel B: Passive Flying-Start (CW 0.30s, CCW 0.15s, Standstill Fallback)
    ax = axes[0, 1]
    f8b = load_csv(RAW_DIR / "tc8b_flying_start_foc.csv")
    f8c = load_csv(RAW_DIR / "tc8b_ccw_0p15s_foc.csv")

    def extract_fly(rows: list[dict[str, str]], pre_ph: str, coast_ph: str, catch_ph: str) -> tuple[np.ndarray, np.ndarray]:
        sub = [r for r in rows if r["phase"] in (pre_ph, coast_ph, catch_ph)]
        t_catch0 = next(float(r["host_t_s"]) for r in sub if r["phase"] == catch_ph)
        ts = np.array([float(r["host_t_s"]) - t_catch0 for r in sub])
        rpms = np.array([float(r["rpm"]) for r in sub])
        mk = (ts >= -0.8) & (ts <= 1.8)
        return ts[mk], rpms[mk]

    t_cw, r_cw = extract_fly(f8b, "cw_catch_pre", "cw_catch_coast", "cw_catch_catch")
    t_ccw, r_ccw = extract_fly(f8c, "ccw15_pre", "ccw15_coast", "ccw15_catch")
    st_sub = [r for r in f8b if r["phase"] == "standstill_fallback_catch"]
    t_st = np.array([float(r["host_t_s"]) - float(st_sub[0]["host_t_s"]) for r in st_sub])
    r_st = np.array([float(r["rpm"]) for r in st_sub])
    mk_st = t_st <= 1.8

    ax.axvline(0.0, color="#1E293B", ls="--", lw=1.1, label="t = 0: Gửi lệnh FOC_RPM (HYBRID)")
    ax.plot(t_cw, r_cw, color=COLORS["v35_obs"], lw=1.8, label="CW Catch (0.30s coast): Direct 44.3 ms, Itot=425 mA")
    ax.plot(t_ccw, r_ccw, color=COLORS["v35_hyb"], lw=1.8, label="CCW Catch (0.15s coast): Direct 64.6 ms, Itot=400 mA")
    ax.plot(t_st[mk_st], r_st[mk_st], color=COLORS["v35_smo"], lw=1.5, ls="-.", label="Đứng yên (0 RPM): Tự lùi về ALIGN→I-f (1.06 s)")
    ax.set_xlim(-0.8, 1.8)
    ax.set_ylim(-3900, 4100)
    ax.axhline(0, color="#94A3B8", lw=0.8)
    ax.set_xlabel("Thời gian tương đối so với lệnh FOC_RPM [s]")
    ax.set_ylabel("Tốc độ thực đo [RPM]")
    ax.set_title("B. TC8B: Passive Flying-Start trong HYBRID (CW, CCW & Đứng yên)")
    ax.legend(loc="center right", bbox_to_anchor=(0.99, 0.34), fontsize=7.3, framealpha=0.95)

    # Panel C: TC9 High-RPM Raw Staircase Trace (Linear -> OVM 104% -> OVM+FW1.5A -> OCP_PHASE safety)
    ax = axes[1, 0]
    f9 = load_csv(RAW_DIR / "tc9_high_rpm_ovm_fw_foc.csv")
    t9 = np.array([float(r["host_t_s"]) for r in f9])
    t9 = t9 - t9[0]
    rpm9 = np.array([float(r["rpm"]) for r in f9])
    id9 = np.array([float(r["id_ma"]) / 1000.0 for r in f9])

    ax.plot(t9, rpm9, color=COLORS["v35_obs"], lw=2.0, label="Tốc độ thực đo [RPM]", zorder=5)
    ax.set_xlabel("Thời gian thí nghiệm TC9 [s]")
    ax.set_ylabel("Tốc độ thực đo [RPM]", color="#1D4ED8")
    ax.tick_params(axis="y", labelcolor="#1D4ED8")
    ax.set_ylim(0, 12900)

    ax2 = ax.twinx()
    ax2.spines["top"].set_visible(False)
    ax2.grid(False)
    ax2.plot(t9, id9, color=COLORS["v35_hyb"], lw=1.1, alpha=0.48, label="Dòng suy giảm từ thông I_d [A]", zorder=1)
    ax2.set_ylabel("Dòng trục d I_d [A]", color="#B91C1C")
    ax2.tick_params(axis="y", labelcolor="#B91C1C")
    ax2.set_ylim(-5.6, 2.8)
    # Render primary speed axis & annotations crisply on top of background Id trace
    ax.set_zorder(ax2.get_zorder() + 1)
    ax.patch.set_visible(False)

    ax.annotate("Lin 900\n9,810 RPM", xy=(7.3, 9810), xytext=(4.3, 11100),
                arrowprops=dict(arrowstyle="->", color="#1E293B", lw=1.0), fontsize=7.8, fontweight="bold",
                bbox=dict(boxstyle="round,pad=0.18", fc="white", ec="#CBD5E1", alpha=0.95))
    ax.annotate("OVM 104%\n10,511 RPM", xy=(9.6, 10511), xytext=(7.2, 11650),
                arrowprops=dict(arrowstyle="->", color="#1E293B", lw=1.0), fontsize=7.8, fontweight="bold",
                bbox=dict(boxstyle="round,pad=0.18", fc="white", ec="#CBD5E1", alpha=0.95))
    ax.annotate("OVM+FW 1.5A\n10,892 RPM!", xy=(11.6, 10892), xytext=(9.8, 11650),
                arrowprops=dict(arrowstyle="->", color="#059669", lw=1.2), fontsize=7.9, fontweight="bold", color="#047857",
                bbox=dict(boxstyle="round,pad=0.22", fc="#ECFDF5", ec="#34D399", alpha=0.98))
    ax.annotate("FW 2.5A → OCP_PHASE\n(cắt an toàn 0x02)", xy=(t9[-1], rpm9[-1]), xytext=(6.6, 6200),
                arrowprops=dict(arrowstyle="->", color="#DC2626", lw=1.3), fontsize=7.8, fontweight="bold", color="#B91C1C",
                bbox=dict(boxstyle="round,pad=0.22", fc="#FEF2F2", ec="#FCA5A5", alpha=0.98))
    ax.set_title("C. TC9: Leo trần tốc độ HYBRID (Linear → OVM 104% → FW 1.5 A → Cắt OCP)")
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="lower left", fontsize=7.6, framealpha=0.95)

    # Panel D: Ceiling Record Progression Across Generations
    ax = axes[1, 1]
    ceil_items = [
        ("6-Step\nv2.4", 6400, "", COLORS["v24"]),
        ("FOC v3.2\nOrtega", 8501.4, "7.3 W", COLORS["v32"]),
        ("FOC v3.5\nLin 900", 9810.2, "6.19 V\n12.3 W", COLORS["v35_obs"]),
        ("FOC v3.3\nFW 2.5A", 10257.8, "6.19 V\n16.2 W", COLORS["v33_ort"]),
        ("FOC v3.5\nOVM 104%", 10511.1, "7.15 V\n18.6 W", COLORS["v35_hyb0"]),
        ("FOC v3.5\nOVM+FW1.5A", 10891.8, "7.13 V\n20.2 W", COLORS["v35_hyb"]),
    ]
    x = np.arange(len(ceil_items))
    bars = ax.bar(x, [c[1] for c in ceil_items], width=0.56, color=[c[3] for c in ceil_items], alpha=0.88, edgecolor="#1E293B", linewidth=0.7)
    for rect, (_, val, sub, _) in zip(bars, ceil_items):
        ax.text(rect.get_x() + rect.get_width() / 2, val + 170, f"{val:,.0f}", ha="center", va="bottom", fontsize=8.3, fontweight="bold")
        if sub:
            ax.text(rect.get_x() + rect.get_width() / 2, val * 0.52, sub, ha="center", va="center", fontsize=7.4, color="white", fontweight="bold")
    ax.set_xticks(x)
    ax.set_xticklabels([c[0] for c in ceil_items], fontsize=8.0)
    ax.set_ylim(0, 12300)
    ax.set_ylabel("Tốc độ đỉnh ổn định thực đo @ 12 V [RPM]")
    ax.set_title("D. Kỷ lục trần tốc độ trên phần cứng thật (+70.2% so với 6-Step)")

    fig.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(PLOTS_DIR / "06_bus_pumping_flying_start_and_high_rpm.png", dpi=180)
    plt.close(fig)


def main() -> None:
    PLOTS_DIR.mkdir(parents=True, exist_ok=True)
    s35 = load_json(CUR_ROOT / "benchmark_summary.json")
    s33 = load_json(V33_ROOT / "live_comparison_summary.json")
    s32 = load_json(V32_ROOT / "comparison_summary.json")

    make_fig1_4gen_evolution(s35, s33, s32)
    make_fig2_v35_observers_and_isr(s35)
    make_fig3_low_rpm_and_symmetry(s35)
    make_fig4_scope_16khz_ab(s35)
    make_fig5_dynamic_step_and_zero_stutter(s35)
    make_fig6_bus_pumping_flying_and_high_rpm(s35)

    for p in sorted(PLOTS_DIR.glob("*.png")):
        print(f"Saved: {p.name} ({p.stat().st_size:,} bytes)")


if __name__ == "__main__":
    main()
