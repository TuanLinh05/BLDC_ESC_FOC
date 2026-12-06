"""Quantitative analysis & publication-grade 180-DPI plots comparing:
  - Sensorless 6-Step BEMF (v2.4.0, 2026-12-06)
  - Sensorless FOC Ortega Flux Observer (v3.2.0, 2026-12-07)
on ESC_BTL_01122026 + A2212 1000KV (unloaded, 12V unregulated adapter).
"""
from __future__ import annotations

import csv
import json
import math
import os
import statistics

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

FOC_ROOT = r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-07_FOC_v3.2_Benchmark_vs_6Step"
SL_ROOT  = r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-06_A2212_1000KV_Sensorless_v2.4"
PLOT_DIR = os.path.join(FOC_ROOT, "plots")
os.makedirs(PLOT_DIR, exist_ok=True)

plt.rcParams.update({
    "font.size": 10,
    "axes.titlesize": 11,
    "axes.labelsize": 10,
    "legend.fontsize": 8.5,
    "axes.grid": True,
    "grid.alpha": 0.28,
    "figure.facecolor": "white",
})


def load_json(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def load_csv(path):
    with open(path, encoding="utf-8") as f:
        return list(csv.DictReader(f))


def main():
    exp01 = load_json(os.path.join(FOC_ROOT, "01_idle_info_cal_ident", "summary.json"))
    exp02 = load_json(os.path.join(FOC_ROOT, "02_rpm_staircase_cw", "summary.json"))
    exp03 = load_json(os.path.join(FOC_ROOT, "03_min_and_max_rpm_envelope", "summary.json"))
    exp04 = load_json(os.path.join(FOC_ROOT, "04_ccw_symmetry", "summary.json"))
    exp05 = load_json(os.path.join(FOC_ROOT, "05_speed_pi_tuning_vs_6step", "summary.json"))
    exp06 = load_json(os.path.join(FOC_ROOT, "06_cw_staircase_tuned_flux854", "summary.json"))
    exp07 = load_json(os.path.join(FOC_ROOT, "07_low_rpm_floor_flux854", "summary.json"))

    sl_exp02 = load_json(os.path.join(SL_ROOT, "02_startup_and_duty_staircase_cw", "summary.json"))
    sl_exp03b = load_json(os.path.join(SL_ROOT, "03b_advance_fine_and_high_rpm", "summary.json"))
    sl_exp06 = load_json(os.path.join(SL_ROOT, "06_speed_pi_tuning", "summary.json"))

    # ---- Exact BEMF flux linkage linear regression from Exp 03B + Exp 06 (tuned flux=854) ----
    pts_we, pts_vm = [], []
    for p in exp06["plateaus"]:
        if 2000 <= p["rpm_mean"] <= 6000:
            pts_we.append(p["rpm_mean"] * 2 * math.pi * 7 / 60.0)
            pts_vm.append(p["vmag_mean_mv"] / 1000.0)
    for p in exp03["high_plateaus"]:
        if p["phase"].startswith("hi_") and not p["phase"].endswith("_dn") and p["rpm_mean"] >= 4000:
            pts_we.append(p["rpm_mean"] * 2 * math.pi * 7 / 60.0)
            pts_vm.append(p["vmag_mean_mv"] / 1000.0)
    poly = np.polyfit(pts_we, pts_vm, 1)
    psi_fit_uwb = float(poly[0] * 1e6)
    v_intercept_mv = float(poly[1] * 1e3)
    kv_ll_peak = 60.0 / (2 * math.pi * 7 * poly[0] * math.sqrt(3.0))
    kv_ll_rms = 60.0 / (2 * math.pi * 7 * poly[0] * math.sqrt(1.5))

    # ==================== PLOT 1: Speed Envelope, Jitter & BEMF Flux Fit ====================
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5.2), dpi=180)

    # Left: |V_dq| vs RPM linear BEMF fit
    r6 = [p["rpm_mean"] for p in exp06["plateaus"]]
    v6 = [p["vmag_mean_mv"] / 1000.0 for p in exp06["plateaus"]]
    r3 = [p["rpm_mean"] for p in exp03["high_plateaus"] if not p["phase"].endswith("_dn")]
    v3 = [p["vmag_mean_mv"] / 1000.0 for p in exp03["high_plateaus"] if not p["phase"].endswith("_dn")]
    ax1.scatter(r6, v6, s=45, color="#1f77b4", label="FOC v3.2 (Exp 06: 1500–6000 RPM)", zorder=4)
    ax1.scatter(r3, v3, s=55, marker="^", color="#d62728", label="FOC v3.2 (Exp 03B: tới 8500 RPM)", zorder=5)
    rx = np.linspace(500, 8800, 100)
    wx = rx * 2 * math.pi * 7 / 60.0
    ax1.plot(rx, poly[0] * wx + poly[1], "--", color="#222222", lw=1.6,
             label=f"Khớp tuyến tính: ψf = {psi_fit_uwb:.1f} µWb\n(V0 = {v_intercept_mv:.0f} mV, KV_peak ≈ {kv_ll_peak:.0f})")
    ax1.axhline(12.0 * 0.90 / math.sqrt(3.0), color="#ff7f0e", ls=":", lw=1.4, label="Trần SVPWM (90% Vbus/√3 = 6.24 V)")
    ax1.set_title("Đặc tính BEMF |V_dq| theo tốc độ (FOC v3.2)")
    ax1.set_xlabel("Tốc độ thực ước lượng (RPM)")
    ax1.set_ylabel("Biên độ điện áp pha |V_dq| (V)")
    ax1.legend(loc="upper left")

    # Right: Steady-state RPM jitter (stdev) 6-Step vs FOC default vs FOC tuned
    sl_r = [p["rpm_mean"] for p in sl_exp02["phases"] if p["tag"].endswith("_up") or p["tag"].endswith("_dn") or p["tag"].endswith("_start")]
    sl_sd = [p["rpm_stdev"] for p in sl_exp02["phases"] if p["tag"].endswith("_up") or p["tag"].endswith("_dn") or p["tag"].endswith("_start")]
    order_sl = np.argsort(sl_r)
    ax2.plot([sl_r[i] for i in order_sl], [sl_sd[i] for i in order_sl], "o-", color="#d62728", lw=2, ms=6,
             label="6-Step BEMF (v2.4, 1691–5815 RPM)")

    f_def = [p for p in exp02["plateaus"] if not p["phase"].endswith("_dn")]
    ax2.plot([p["rpm_mean"] for p in f_def], [p["rpm_stdev"] for p in f_def], "s--", color="#ff7f0e", lw=1.8, ms=5,
             label="FOC v3.2 mặc định (ψf=1200 µWb)")

    # Combine tuned low-RPM + tuned CW staircase + high-RPM ceiling
    tuned_pts = []
    for p in exp07["plateaus"]:
        if p["locked_pct"] >= 95.0 and p["rpm_mean"] < 1500:
            tuned_pts.append((p["rpm_mean"], p["rpm_stdev"]))
    for p in exp06["plateaus"]:
        tuned_pts.append((p["rpm_mean"], p["rpm_stdev"]))
    for p in exp03["high_plateaus"]:
        if not p["phase"].endswith("_dn") and p["rpm_mean"] > 6200:
            tuned_pts.append((p["rpm_mean"], p["rpm_stdev"]))
    tuned_pts.sort(key=lambda x: x[0])
    ax2.plot([x[0] for x in tuned_pts], [x[1] for x in tuned_pts], "D-", color="#1f77b4", lw=2.2, ms=6,
             label="FOC v3.2 tinh chỉnh (ψf=854 µWb, tới 8500 RPM)")

    ax2.axvline(6400, color="#d62728", ls=":", alpha=0.6, lw=1.2)
    ax2.text(6460, 215, "Trần 6-Step\n(~6400 RPM)", color="#d62728", fontsize=8.5)
    ax2.set_title("Độ gợn tốc độ xác lập σ_RPM: 6-Step vs Sensorless FOC")
    ax2.set_xlabel("Tốc độ quay (RPM)")
    ax2.set_ylabel("Độ lệch chuẩn tốc độ σ_RPM (RPM)")
    ax2.set_ylim(0, 275)
    ax2.legend(loc="upper left")

    fig.tight_layout()
    fig.savefig(os.path.join(PLOT_DIR, "01_speed_envelope_and_jitter_vs_6step.png"))
    plt.close(fig)

    # ==================== PLOT 2: Power, Current & Flux Tuning Impact ====================
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5.2), dpi=180)

    # Left: Input current Itot (mA) vs RPM
    ax1.plot([p["rpm_mean"] for p in f_def], [p["itot_mean_ma"] for p in f_def], "s--", color="#ff7f0e", lw=1.8,
             label="FOC v3.2 (ψf=1200 µWb)")
    foc_t_r = [p["rpm_mean"] for p in exp06["plateaus"]] + [p["rpm_mean"] for p in exp03["high_plateaus"] if not p["phase"].endswith("_dn") and p["rpm_mean"] > 6200]
    foc_t_i = [p["itot_mean_ma"] for p in exp06["plateaus"]] + [p["itot_mean_ma"] for p in exp03["high_plateaus"] if not p["phase"].endswith("_dn") and p["rpm_mean"] > 6200]
    ax1.plot(foc_t_r, foc_t_i, "D-", color="#1f77b4", lw=2.2, label="FOC v3.2 tinh chỉnh (ψf=854 µWb, CW)")

    ccw_pts = [p for p in exp04["plateaus"] if p["phase"].endswith("_up") or p["phase"].endswith("_start")]
    ccw_pts = [p for p in ccw_pts if abs(p["rpm_mean"]) >= 2500]
    ax1.scatter([abs(p["rpm_mean"]) for p in ccw_pts], [p["itot_mean_ma"] for p in ccw_pts],
                s=65, marker="x", color="#2ca02c", lw=2, zorder=6, label="FOC v3.2 tinh chỉnh (CCW đối xứng)")

    # 6-step clean advance points (Exp 03B adv 8..14 deg around 3800-4050 RPM + Exp 02 <= 4300 RPM)
    sl_clean_r = [c["rpm_mean"] for c in sl_exp03b["cases"] if c["rpm_mean"] < 4500]
    sl_clean_i = [c["itot_ma"] for c in sl_exp03b["cases"] if c["rpm_mean"] < 4500]
    ax1.scatter(sl_clean_r, sl_clean_i, s=60, marker="o", color="#d62728", zorder=5,
                label="6-Step v2.4 (adv=8–14° tối ưu, ~3800–4050 RPM)")
    sl_lo_r = [p["rpm_mean"] for p in sl_exp02["phases"] if p["rpm_mean"] < 4400 and p["itot_ma_mean"] < 1500]
    sl_lo_i = [p["itot_ma_mean"] for p in sl_exp02["phases"] if p["rpm_mean"] < 4400 and p["itot_ma_mean"] < 1500]
    ax1.scatter(sl_lo_r, sl_lo_i, s=35, marker="o", facecolors="none", edgecolors="#d62728", lw=1.4,
                label="6-Step v2.4 (adv=5° trước sửa Pha W, ≤4300 RPM)")

    ax1.set_title("Dòng nguồn tiêu thụ I_Total theo tốc độ (Không tải 12 V)")
    ax1.set_xlabel("Tốc độ quay |RPM|")
    ax1.set_ylabel("Dòng nguồn trung bình I_Total (mA)")
    ax1.set_ylim(0, 1450)
    ax1.legend(loc="upper left", fontsize=8)

    # Right: FOC d-q current alignment before vs after flux tuning (1200 vs 854 uWb)
    r_def = [p["rpm_mean"] for p in f_def]
    ax2.plot(r_def, [p["id_mean_ma"] for p in f_def], "o--", color="#ff7f0e", alpha=0.85, label="I_d (ψf=1200 µWb)")
    ax2.plot(r_def, [p["iq_mean_ma"] for p in f_def], "s--", color="#d62728", alpha=0.85, label="I_q (ψf=1200 µWb)")
    r_t6 = [p["rpm_mean"] for p in exp06["plateaus"]]
    ax2.plot(r_t6, [p["id_mean_ma"] for p in exp06["plateaus"]], "o-", color="#1f77b4", lw=2.2, label="I_d (ψf=854 µWb — MTPA ≈ 0)")
    ax2.plot(r_t6, [p["iq_mean_ma"] for p in exp06["plateaus"]], "s-", color="#2ca02c", lw=2.2, label="I_q (ψf=854 µWb — mô-men thuần)")
    ax2.axhline(0, color="#333333", lw=0.9)
    ax2.set_title("Ảnh hưởng hiệu chuẩn ψf (1200 → 854 µWb) lên dòng d-q (MTPA)")
    ax2.set_xlabel("Tốc độ quay (RPM)")
    ax2.set_ylabel("Dòng trục d / q trung bình (mA)")
    ax2.legend(loc="best")

    fig.tight_layout()
    fig.savefig(os.path.join(PLOT_DIR, "02_power_and_dq_mtpa_comparison.png"))
    plt.close(fig)

    # ==================== PLOT 3: Direct Time-Aligned Speed PI Overlay (6-Step vs FOC) ====================
    # Pick best FOC PI run (lowest MAE + clean ripple) and compare against best 6-Step IMC run!
    sl_best_name = "02_imc_kp28_ki145_adv10"
    sl_sl = load_csv(os.path.join(SL_ROOT, "06_speed_pi_tuning", f"{sl_best_name}_sl.csv"))
    sl_tel = load_csv(os.path.join(SL_ROOT, "06_speed_pi_tuning", f"{sl_best_name}_tel.csv"))

    foc_runs = exp05["runs"]
    foc_def_run = foc_runs[0]
    foc_tuned_runs = [r for r in foc_runs[1:] if r["aborted"] is None]
    foc_best_run = min(foc_tuned_runs, key=lambda r: (r["ss_mae_rpm"] or 999) + 0.5 * (r["avg_rpm_stdev"] or 999)) if foc_tuned_runs else foc_runs[1]

    def load_foc_pi_series(run_name):
        f_rows = load_csv(os.path.join(FOC_ROOT, "05_speed_pi_tuning_vs_6step", f"{run_name}_foc.csv"))
        t_rows = load_csv(os.path.join(FOC_ROOT, "05_speed_pi_tuning_vs_6step", f"{run_name}_tel.csv"))
        # Align t=0 to first frame of rpm_3200_up - 3.0s so step edges overlap identically with 6-step!
        t_ref = next((float(r["host_t_s"]) for r in f_rows if r["phase"] == "rpm_3200_up"), 3.2) - 3.0
        tf = [float(r["host_t_s"]) - t_ref for r in f_rows]
        rf = [int(r["rpm"]) for r in f_rows]
        tt = [float(r["host_t_s"]) - t_ref for r in t_rows]
        vb = [int(r["vbus_mv"]) / 1000.0 for r in t_rows]
        it = [int(r["itot_ma"]) for r in t_rows]
        return tf, rf, tt, vb, it

    sl_tref = next((float(r["host_t_s"]) for r in sl_sl if r["phase"] == "rpm_3200_up"), 3.0) - 3.0
    sl_t = [float(r["host_t_s"]) - sl_tref for r in sl_sl]
    sl_rpm = [int(r["rpm"]) for r in sl_sl]
    sl_tgt = [int(r["target_rpm"]) for r in sl_sl]
    sl_tt = [float(r["host_t_s"]) - sl_tref for r in sl_tel]
    sl_vb = [int(r["vbus_mv"]) / 1000.0 for r in sl_tel]

    fb_t, fb_rpm, fb_tt, fb_vb, fb_it = load_foc_pi_series(foc_best_run["name"])
    fd_t, fd_rpm, _, _, _ = load_foc_pi_series(foc_def_run["name"])

    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(13, 8.6), dpi=180, sharex=True, gridspec_kw={"height_ratios": [2.2, 1.3, 1.2]})
    ax1.plot(sl_t, sl_tgt, "--", color="#111111", lw=1.6, label="Tốc độ đặt (2200→3200→4200→2600→3600→2000 RPM)")
    ax1.plot(sl_t, sl_rpm, color="#d62728", alpha=0.78, lw=1.3,
             label=f"6-Step BEMF tối ưu (IMC Kp=28, Ki=145, adv=10° | MAE=17.1 RPM)")
    ax1.plot(fd_t, fd_rpm, color="#ff7f0e", alpha=0.75, lw=1.3,
             label=f"FOC v3.2 mặc định (ψf=1200 | MAE={foc_def_run['ss_mae_rpm']} RPM, σ={foc_def_run['avg_rpm_stdev']})")
    ax1.plot(fb_t, fb_rpm, color="#1f77b4", lw=2.0,
             label=f"FOC v3.2 tinh chỉnh ({foc_best_run['name']} | MAE={foc_best_run['ss_mae_rpm']} RPM, σ={foc_best_run['avg_rpm_stdev']})")
    ax1.set_title("So sánh trực tiếp đáp ứng Speed PI trên cùng biên dạng bậc thang: 6-Step vs Sensorless FOC")
    ax1.set_ylabel("Tốc độ (RPM)")
    ax1.set_ylim(0, 4800)
    ax1.legend(loc="lower right", fontsize=8.3)

    # Subplot 2: Steady tracking error zoom around target (using interpolated step target)
    def step_target_at(t):
        if t < 3.0: return 2200
        if t < 6.0: return 3200
        if t < 9.0: return 4200
        if t < 12.0: return 2600
        if t < 15.0: return 3600
        return 2000

    ax2.axhspan(-50, 50, color="#2ca02c", alpha=0.10, label="Vùng sai số ±50 RPM")
    ax2.plot(sl_t, [r - step_target_at(t) for t, r in zip(sl_t, sl_rpm)], color="#d62728", alpha=0.72, lw=1.1, label="Sai số 6-Step IMC")
    ax2.plot(fb_t, [r - step_target_at(t) for t, r in zip(fb_t, fb_rpm)], color="#1f77b4", lw=1.6, label="Sai số FOC v3.2 tinh chỉnh")
    ax2.axhline(0, color="#333333", lw=0.8)
    ax2.set_ylabel("Sai số RPM\n(Thực − Đặt)")
    ax2.set_ylim(-550, 550)
    ax2.legend(loc="upper right", ncol=3, fontsize=8.3)

    # Subplot 3: Bus voltage V_bus during steps (showing regenerative bus-pumping on decel!)
    ax3.plot(sl_tt, sl_vb, color="#d62728", alpha=0.65, lw=1.1, label="V_bus 6-Step (không phanh tái sinh)")
    ax3.plot(fb_tt, fb_vb, color="#1f77b4", lw=1.6, label="V_bus FOC v3.2 (hãm tái sinh dội nhẹ lên adapter 12V)")
    ax3.axhline(12.0, color="#333333", ls=":", lw=0.9)
    ax3.set_ylabel("Điện áp\nV_bus (V)")
    ax3.set_xlabel("Thời gian chuẩn hóa (s)")
    ax3.set_ylim(10.0, 14.0)
    ax3.legend(loc="lower right", fontsize=8.3)
    ax3.set_xlim(-0.5, 18.2)

    fig.tight_layout()
    fig.savefig(os.path.join(PLOT_DIR, "03_speed_pi_6step_vs_foc_overlay.png"))
    plt.close(fig)

    # ==================== PLOT 4: Bar Chart Comparing All 3 6-Step & 4 FOC PI Tunings ====================
    labels = [
        "6-Step\nBase\n(25/80)",
        "6-Step\nIMC\n(28/145)",
        "6-Step\nFast\n(38/200)",
        "FOC v3.2\nDefault\n(f1200)",
        "FOC\nf854\n(2.0/12)",
        "FOC\nf854\nFast",
        "FOC\nf854\nSmooth",
    ]
    sl_maes = [30.9, 17.1, 24.6]
    sl_rises = [0.535, 0.302, 0.271]
    sl_sds = [
        statistics.mean(s["ss_rpm_stdev"] for s in sl_exp06["runs"][0]["steps"]),
        statistics.mean(s["ss_rpm_stdev"] for s in sl_exp06["runs"][1]["steps"]),
        statistics.mean(s["ss_rpm_stdev"] for s in sl_exp06["runs"][2]["steps"]),
    ]
    foc_maes = [r["ss_mae_rpm"] or 0 for r in foc_runs]
    foc_rises = [r["avg_rise_10_90_s"] or 0 for r in foc_runs]
    foc_sds = [r["avg_rpm_stdev"] or 0 for r in foc_runs]

    colors = ["#e57373", "#d62728", "#b71c1c", "#ff9800", "#1976d2", "#0d47a1", "#2e7d32"]
    x = np.arange(len(labels))
    fig, axes = plt.subplots(1, 3, figsize=(14, 4.6), dpi=180)
    for ax, vals, title, ylabel in [
        (axes[0], sl_maes + foc_maes, "Sai số xác lập trung bình MAE (thấp hơn = tốt)", "MAE (RPM)"),
        (axes[1], sl_sds + foc_sds, "Độ rung tốc độ xác lập σ_RPM (thấp hơn = êm)", "σ_RPM (RPM)"),
        (axes[2], sl_rises + foc_rises, "Thời gian đáp ứng 10–90% (thấp hơn = nhanh)", "Rise time (s)"),
    ]:
        bars = ax.bar(x, vals, color=colors, width=0.62)
        ax.set_xticks(x)
        ax.set_xticklabels(labels, fontsize=7.6)
        ax.set_title(title, fontsize=9.8)
        ax.set_ylabel(ylabel)
        for b, v in zip(bars, vals):
            ax.text(b.get_x() + b.get_width() / 2, v + max(vals) * 0.02, f"{v:.3f}" if ylabel.endswith("(s)") else f"{v:.1f}",
                    ha="center", va="bottom", fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(PLOT_DIR, "04_speed_pi_metrics_matrix.png"))
    plt.close(fig)

    # ==================== PLOT 5: Steady-State Smoothness & 3-Phase Sinusoidal FOC Current ====================
    foc_f6 = load_csv(os.path.join(FOC_ROOT, "06_cw_staircase_tuned_flux854", "foc.csv"))
    sl_s2 = load_csv(os.path.join(SL_ROOT, "02_startup_and_duty_staircase_cw", "sl.csv"))
    foc_4000_f = [r for r in foc_f6 if r["phase"] == "cw_4000"][30:]
    sl_3700_s = [r for r in sl_s2 if r["phase"] == "duty_160_start"][30:]

    open_csv = r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-07_FOC_v3.1_PostMod_Test\open_1000mv_cw.csv"
    open_rows = load_csv(open_csv) if os.path.exists(open_csv) else []

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 4.9), dpi=180)
    # Left: Steady-state RPM ripple distribution (histogram / KDE-like comparison at ~4000 RPM)
    f_r_err = [int(r["rpm"]) - statistics.mean(int(x["rpm"]) for x in foc_4000_f) for r in foc_4000_f]
    s_r_err = [int(r["rpm"]) - statistics.mean(int(x["rpm"]) for x in sl_3700_s) for r in sl_3700_s]
    bins = np.linspace(-360, 360, 37)
    ax1.hist(s_r_err, bins=bins, alpha=0.55, color="#d62728", edgecolor="#8b0000",
             label=f"6-Step BEMF (~3704 RPM | σ = {statistics.stdev(s_r_err):.1f} RPM)")
    ax1.hist(f_r_err, bins=bins, alpha=0.78, color="#1f77b4", edgecolor="#0d47a1",
             label=f"Sensorless FOC v3.2 (4000 RPM | σ = {statistics.stdev(f_r_err):.1f} RPM)")
    ax1.axvline(0, color="#222222", lw=1.0, ls="--")
    ax1.set_title("Phân bố độ rung tốc độ xác lập (RPM − RPM_tb) tại ~4000 RPM")
    ax1.set_xlabel("Độ lệch tốc độ tức thời (RPM)")
    ax1.set_ylabel("Số mẫu đo (50 Hz)")
    ax1.legend(loc="upper right")

    # Right: Low-RPM sensorless floor (Exp 07) showing 100% observer lock down to 739 RPM vs 6-step floor (1691 RPM)!
    low_t = [p["target_rpm"] for p in exp07["plateaus"]]
    low_r = [p["rpm_mean"] for p in exp07["plateaus"]]
    low_l = [p["locked_pct"] for p in exp07["plateaus"]]
    ax2_r = ax2.twinx()
    l1 = ax2.plot(low_t, low_r, "o-", color="#1f77b4", lw=2.0, label="Tốc độ thực FOC v3.2 (RPM)")
    l2 = ax2.plot(low_t, low_t, "--", color="#555555", lw=1.2, label="Đường lý tưởng (Thực = Đặt)")
    l3 = ax2_r.bar(low_t, low_l, width=55, alpha=0.22, color="#2ca02c", label="Tỷ lệ khóa Observer (%)")
    ax2.axvline(1691, color="#d62728", ls=":", lw=1.6)
    ax2.text(1715, 1050, "Ngưỡng thấp nhất\n6-Step (1691 RPM)", color="#d62728", fontsize=8.5)
    ax2.axvline(750, color="#2ca02c", ls=":", lw=1.6)
    ax2.text(775, 1650, "FOC khóa 100%\ntới 739 RPM!", color="#1b5e20", fontsize=8.5, fontweight="bold")
    ax2.set_title("Khả năng giữ khóa tốc độ thấp: FOC (739 RPM) vs 6-Step (1691 RPM)")
    ax2.set_xlabel("Tốc độ đặt (RPM)")
    ax2.set_ylabel("Tốc độ quay thực (RPM)")
    ax2_r.set_ylabel("Tỷ lệ khóa Observer (%)", color="#2e7d32")
    ax2_r.set_ylim(0, 118)
    ax2_r.grid(False)
    lines = l1 + l2
    labs = [l.get_label() for l in lines] + ["Tỷ lệ khóa Observer (%)"]
    ax2.legend(lines + [l3], labs, loc="lower right", fontsize=8.2)

    fig.tight_layout()
    fig.savefig(os.path.join(PLOT_DIR, "05_rpm_ripple_and_low_rpm_floor.png"))
    plt.close(fig)

    # ---- Export consolidated JSON comparison summary ----
    low_locked = [p for p in exp07["plateaus"] if p["locked_pct"] >= 95.0]
    min_rpm_foc = min((p["rpm_mean"] for p in low_locked), default=None)
    max_rpm_foc = max((p["rpm_mean"] for p in exp03["high_plateaus"] if not p["phase"].endswith("_dn")), default=None)

    summary = {
        "flux_fit": {
            "psi_f_uwb": round(psi_fit_uwb, 1),
            "v_intercept_mv": round(v_intercept_mv, 1),
            "kv_ll_peak_rpm_per_v": round(kv_ll_peak, 1),
            "kv_ll_rms_rpm_per_v": round(kv_ll_rms, 1),
        },
        "ident_1200ns": exp01["ident"],
        "envelope": {
            "six_step_min_rpm": 1691,
            "six_step_max_rpm": 6400,
            "foc_v32_tuned_min_rpm": min_rpm_foc,
            "foc_v32_tuned_max_rpm": max_rpm_foc,
        },
        "best_pi_comparison": {
            "six_step_best_imc": {
                "name": sl_best_name,
                "ss_mae_rpm": 17.1,
                "avg_rpm_stdev": round(sl_sds[1], 1),
                "avg_rise_10_90_s": 0.302,
            },
            "foc_v32_default": {
                "name": foc_def_run["name"],
                "ss_mae_rpm": foc_def_run["ss_mae_rpm"],
                "avg_rpm_stdev": foc_def_run["avg_rpm_stdev"],
                "avg_rise_10_90_s": foc_def_run["avg_rise_10_90_s"],
                "max_overshoot_rpm": foc_def_run["max_overshoot_rpm"],
                "max_vbus_mv": foc_def_run["max_vbus_mv"],
            },
            "foc_v32_best_tuned": {
                "name": foc_best_run["name"],
                "ss_mae_rpm": foc_best_run["ss_mae_rpm"],
                "avg_rpm_stdev": foc_best_run["avg_rpm_stdev"],
                "avg_rise_10_90_s": foc_best_run["avg_rise_10_90_s"],
                "max_overshoot_rpm": foc_best_run["max_overshoot_rpm"],
                "max_vbus_mv": foc_best_run["max_vbus_mv"],
            },
        },
        "all_foc_pi_runs": [
            {
                "name": r["name"],
                "ss_mae_rpm": r["ss_mae_rpm"],
                "avg_rpm_stdev": r["avg_rpm_stdev"],
                "avg_rise_10_90_s": r["avg_rise_10_90_s"],
                "max_overshoot_rpm": r["max_overshoot_rpm"],
                "max_vbus_mv": r["max_vbus_mv"],
                "aborted": r["aborted"],
            }
            for r in foc_runs
        ],
    }
    with open(os.path.join(FOC_ROOT, "comparison_summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    print("\nSaved 5 high-res plots to:", PLOT_DIR)


if __name__ == "__main__":
    main()
