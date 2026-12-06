"""Analyze all 2026-12-06 A2212 Sensorless v2.4 datasets and generate high-DPI engineering plots."""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path
import statistics

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

DATA_ROOT = Path(r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-06_A2212_1000KV_Sensorless_v2.4")
PLOT_DIR = DATA_ROOT / "plots"
PLOT_DIR.mkdir(parents=True, exist_ok=True)

plt.rcParams.update({
    "figure.dpi": 180,
    "axes.grid": True,
    "grid.alpha": 0.25,
    "font.size": 10,
    "axes.titlesize": 11,
    "axes.labelsize": 10,
})


def load_csv(path: Path) -> list[dict]:
    with path.open("r", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def moving_avg(x: np.ndarray, w: int = 5) -> np.ndarray:
    if len(x) < w:
        return x.copy()
    k = np.ones(w) / w
    return np.convolve(x, k, mode="same")


def plot_01_duty_rpm_current() -> dict:
    s02 = json.loads((DATA_ROOT / "02_startup_and_duty_staircase_cw" / "summary.json").read_text(encoding="utf-8"))
    s04 = json.loads((DATA_ROOT / "04_ccw_verification_and_symmetry" / "summary.json").read_text(encoding="utf-8"))
    s02b = json.loads((DATA_ROOT / "02b_high_rpm_limit_probe_26pct" / "summary.json").read_text(encoding="utf-8"))

    d_cw = np.array([p["duty_pm"] / 10.0 for p in s02["phases"]])
    r_cw = np.array([p["rpm_mean"] for p in s02["phases"]])
    rs_cw = np.array([p["rpm_stdev"] for p in s02["phases"]])
    i_cw = np.array([p["itot_ma_mean"] for p in s02["phases"]])

    d_ccw = np.array([p["duty_pm"] / 10.0 for p in s04["phases"]])
    r_ccw = np.array([p["rpm_mean"] for p in s04["phases"]])
    i_ccw = np.array([p["itot_ma"] for p in s04["phases"]])

    coef = np.polyfit(d_cw * 10.0, r_cw, 1)
    r2 = 1.0 - np.sum((r_cw - np.polyval(coef, d_cw * 10.0)) ** 2) / np.sum((r_cw - np.mean(r_cw)) ** 2)
    x_line = np.linspace(8.0, 26.0, 100)
    y_line = coef[0] * (x_line * 10.0) + coef[1]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 4.8))
    ax1.errorbar(d_cw, r_cw, yerr=rs_cw, fmt="o", capsize=3, color="#1d4ed8", label="CW thực đo (Exp 02)")
    ax1.scatter(d_ccw, r_ccw, marker="s", s=55, color="#dc2626", zorder=4, label="CCW thực đo (Exp 04)")
    ax1.plot(x_line, y_line, "--", color="#0f766e", lw=1.8,
             label=f"Khớp tuyến tính: RPM = {coef[0]:.2f}·D‰ {coef[1]:+.0f} (R²={r2:.4f})")
    ax1.set_title("Đặc tính tĩnh Duty → RPM (A2212 1000KV không tải, 12.0 V)")
    ax1.set_xlabel("PWM Duty (%)")
    ax1.set_ylabel("Tốc độ cơ học (RPM)")
    ax1.legend(fontsize=8.5, loc="upper left")

    # Sort CW by duty for clean line
    order = np.argsort(d_cw)
    ax2.plot(d_cw[order], i_cw[order], "o-", color="#1d4ed8", label="CW I_total (mA)")
    order_ccw = np.argsort(d_ccw)
    ax2.plot(d_ccw[order_ccw], i_ccw[order_ccw], "s--", color="#dc2626", label="CCW I_total (mA)")
    ax2.axvspan(19.0, 24.5, color="#f59e0b", alpha=0.16,
                label="Vùng mẫu ADC Rank-4 trùng cạnh tắt PWM (t_ON ≈ 10–12 µs)")
    ax2.set_title("Dòng tổng đo qua ADC1 Rank-4 (U6 INA240) theo Duty")
    ax2.set_xlabel("PWM Duty (%)")
    ax2.set_ylabel("I_total trung bình (mA)")
    ax2.legend(fontsize=8.5, loc="upper left")

    fig.tight_layout()
    fig.savefig(PLOT_DIR / "01_duty_rpm_current_cw_ccw.png")
    plt.close(fig)
    return {"slope_rpm_per_pm": round(float(coef[0]), 3), "intercept_rpm": round(float(coef[1]), 1), "r2": round(float(r2), 5)}


def plot_02_advance_tuning() -> None:
    s03 = json.loads((DATA_ROOT / "03_sensorless_tuning_sweep" / "summary.json").read_text(encoding="utf-8"))
    s03b = json.loads((DATA_ROOT / "03b_advance_fine_and_high_rpm" / "summary.json").read_text(encoding="utf-8"))

    # Combine d160 f2 advance points: 0, 5, 8, 10 (avg), 12, 14, 15
    pts: dict[int, list[dict]] = {}
    for c in s03["cases"]:
        if c["duty_pm"] <= 165 and c["blank_pct"] == 10 and c["zcd_filter"] == 2:
            pts.setdefault(c["advance_deg"], []).append(c)
    for c in s03b["cases"]:
        if c["duty_pm"] == 160:
            pts.setdefault(c["advance_deg"], []).append({
                "rpm_mean": c["rpm_mean"],
                "itot_ma": c["itot_ma"],
                "zcd_lock_max": c["zcd_lock_max"],
                "zcd_miss_frac_pct": c["zcd_miss_frac_pct"],
            })

    advs = sorted(pts.keys())
    rpms = [statistics.mean(x["rpm_mean"] for x in pts[a]) for a in advs]
    itots = [statistics.mean(x["itot_ma"] for x in pts[a]) for a in advs]
    lcks = [max(x["zcd_lock_max"] for x in pts[a]) for a in advs]
    miss = [statistics.mean(x["zcd_miss_frac_pct"] for x in pts[a]) for a in advs]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 4.6))
    ax1.bar([str(a) + "°" for a in advs], lcks, color=["#94a3b8" if a != 10 else "#16a34a" for a in advs], alpha=0.85, label="Chuỗi ZCD Lock tối đa")
    ax1_r = ax1.twinx()
    ax1_r.plot([str(a) + "°" for a in advs], miss, "o-", color="#dc2626", lw=2, label="Tỷ lệ mẫu có ZCD Miss (%)")
    ax1_r.grid(False)
    ax1.set_title("Chất lượng khóa ZCD theo góc Advance (Duty 16%, Filter 2)")
    ax1.set_xlabel("Góc đánh lửa sớm advance_deg")
    ax1.set_ylabel("ZCD Lock streak max (bước)", color="#15803d")
    ax1_r.set_ylabel("Tỷ lệ khung ZCD Miss (%)", color="#dc2626")
    ax1.legend(loc="upper left", fontsize=8.5)
    ax1_r.legend(loc="upper right", fontsize=8.5)

    ax2.plot(advs, rpms, "o-", color="#1d4ed8", lw=2, label="RPM trung bình")
    ax2_r = ax2.twinx()
    ax2_r.plot(advs, itots, "s--", color="#d97706", lw=2, label="I_total trung bình (mA)")
    ax2_r.grid(False)
    ax2.axvline(10, color="#16a34a", linestyle=":", lw=1.8, label="Điểm tối ưu chọn: 10°")
    ax2.set_title("Tốc độ & Dòng điện theo góc Advance (Duty 16%)")
    ax2.set_xlabel("Góc đánh lửa sớm (độ điện)")
    ax2.set_ylabel("RPM", color="#1d4ed8")
    ax2_r.set_ylabel("I_total (mA)", color="#b45309")
    ax2.legend(loc="upper left", fontsize=8.5)
    ax2_r.legend(loc="lower right", fontsize=8.5)

    fig.tight_layout()
    fig.savefig(PLOT_DIR / "02_advance_angle_zcd_tuning.png")
    plt.close(fig)


def plot_03_step_sysid(k_rpm_per_pm: float, intercept_rpm: float) -> dict:
    rows = load_csv(DATA_ROOT / "05_duty_step_sysid" / "sl.csv")
    valid = [r for r in rows if r["phase"] in (
        "base_120", "step_up_120_to_180", "step_dn_180_to_120",
        "step_up_120_to_200", "step_dn_200_to_100", "step_up_100_to_160"
    )]
    t = np.array([float(r["host_t_s"]) for r in valid])
    t = t - t[0]
    u = np.array([float(r["duty_pm"]) for r in valid])
    y = np.array([float(r["rpm"]) for r in valid])

    # Simulate symmetric tau=0.196s and asymmetric tau_up=0.160s, tau_dn=0.230s
    y_sym = np.zeros_like(y); y_sym[0] = y[0]
    y_asym = np.zeros_like(y); y_asym[0] = y[0]
    for i in range(1, len(t)):
        dt = max(1e-3, t[i] - t[i - 1])
        y_ss = k_rpm_per_pm * u[i] + intercept_rpm
        y_sym[i] = y_sym[i - 1] + (dt / (0.196 + dt)) * (y_ss - y_sym[i - 1])
        tau = 0.160 if y_ss >= y_asym[i - 1] else 0.230
        y_asym[i] = y_asym[i - 1] + (dt / (tau + dt)) * (y_ss - y_asym[i - 1])

    rmse_sym = math.sqrt(float(np.mean((y - y_sym) ** 2)))
    rmse_asym = math.sqrt(float(np.mean((y - y_asym) ** 2)))

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11.5, 6.2), sharex=True, gridspec_kw={"height_ratios": [2.2, 1]})
    ax1.plot(t, y, color="#93c5fd", lw=1.1, alpha=0.8, label="RPM thực đo (50 Hz thô)")
    ax1.plot(t, moving_avg(y, 5), color="#1d4ed8", lw=1.8, label="RPM thực đo (lọc TB 5 mẫu)")
    ax1.plot(t, y_asym, "--", color="#dc2626", lw=2.0,
             label=f"Mô hình bậc 1 bất đối xứng (τ_up=160ms, τ_dn=230ms, RMSE={rmse_asym:.0f} RPM)")
    ax1.set_title("Nhận dạng hệ thống (SysID) đáp ứng bậc thang Duty vòng hở — A2212 1000KV (Exp 05)")
    ax1.set_ylabel("Tốc độ (RPM)")
    ax1.legend(loc="upper right", fontsize=8.5)

    ax2.plot(t, u / 10.0, color="#0f766e", lw=2.0, label="Duty thực phát trên TIM1 (%) [slew 20%/s]")
    ax2.set_xlabel("Thời gian (s)")
    ax2.set_ylabel("Duty (%)")
    ax2.legend(loc="upper right", fontsize=8.5)

    fig.tight_layout()
    fig.savefig(PLOT_DIR / "03_step_sysid_model_fit.png")
    plt.close(fig)
    return {"rmse_sym_rpm": round(rmse_sym, 1), "rmse_asym_rpm": round(rmse_asym, 1)}


def plot_04_speed_pi() -> dict:
    pi_dir = DATA_ROOT / "06_speed_pi_tuning"
    runs_meta = [
        ("01_baseline_kp25_ki80_adv05", "Baseline (Kp=25, Ki=80, Adv=5°)", "#64748b", "--"),
        ("02_imc_kp28_ki145_adv10", "IMC Tối ưu (Kp=28, Ki=145, Adv=10°)", "#16a34a", "-"),
        ("03_imc_fast_kp38_ki200_adv10", "IMC Nhanh (Kp=38, Ki=200, Adv=10°)", "#ea580c", "-."),
    ]
    step_tags = ["rpm_2200_init", "rpm_3200_up", "rpm_4200_up", "rpm_2600_dn", "rpm_3600_up", "rpm_2000_dn"]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 6.8), sharex=True, gridspec_kw={"height_ratios": [2.2, 1]})
    summary_cmp = {}

    for idx, (pref, lbl, col, ls) in enumerate(runs_meta):
        rows = load_csv(pi_dir / f"{pref}_sl.csv")
        act = [r for r in rows if r["phase"] in step_tags]
        t = np.array([float(r["host_t_s"]) for r in act])
        t = t - t[0]
        rpm = np.array([float(r["rpm"]) for r in act])
        tgt = np.array([float(r["target_rpm"]) for r in act])
        duty = np.array([float(r["duty_pm"]) / 10.0 for r in act])

        if idx == 0:
            ax1.step(t, tgt, where="post", color="#0f172a", lw=2.0, label="RPM đặt (Target)")
        ax1.plot(t, moving_avg(rpm, 3), color=col, linestyle=ls, lw=1.9, label=lbl)
        ax2.plot(t, duty, color=col, linestyle=ls, lw=1.6, label=lbl)

        # Compute clean smoothed 10%-90% rise time & MAE over steady-state halves
        errs = []
        rise_times = []
        for st in step_tags[1:]:
            sr = [r for r in act if r["phase"] == st]
            if len(sr) < 10:
                continue
            st_t = np.array([float(r["host_t_s"]) for r in sr]) - float(sr[0]["host_t_s"])
            st_y = moving_avg(np.array([float(r["rpm"]) for r in sr]), 3)
            y0 = st_y[0]
            yf = float(sr[0]["target_rpm"])
            errs.append(abs(float(np.mean(st_y[len(st_y) // 2 :])) - yf))
            if abs(yf - y0) > 400:
                lo = y0 + 0.1 * (yf - y0)
                hi = y0 + 0.9 * (yf - y0)
                if yf > y0:
                    i1 = np.where(st_y >= lo)[0]
                    i2 = np.where(st_y >= hi)[0]
                else:
                    i1 = np.where(st_y <= lo)[0]
                    i2 = np.where(st_y <= hi)[0]
                if len(i1) and len(i2) and i2[0] >= i1[0]:
                    rise_times.append(float(st_t[i2[0]] - st_t[i1[0]]))
        summary_cmp[pref] = {
            "ss_mae_rpm": round(statistics.mean(errs), 1) if errs else 0.0,
            "avg_rise_10_90_s": round(statistics.mean(rise_times), 3) if rise_times else 0.0,
        }

    ax1.set_title("So sánh bộ điều khiển tốc độ vòng kín Speed PI thực đo trên A2212 (Exp 06)")
    ax1.set_ylabel("Tốc độ (RPM)")
    ax1.legend(loc="upper right", fontsize=8.5)

    ax2.set_xlabel("Thời gian từ lúc khóa vòng kín (s)")
    ax2.set_ylabel("Duty điều khiển (%)")
    ax2.legend(loc="upper right", fontsize=8.5)

    fig.tight_layout()
    fig.savefig(PLOT_DIR / "04_speed_pi_comparison.png")
    plt.close(fig)
    return summary_cmp


def main() -> None:
    fit01 = plot_01_duty_rpm_current()
    plot_02_advance_tuning()
    fit03 = plot_03_step_sysid(fit01["slope_rpm_per_pm"], fit01["intercept_rpm"])
    cmp04 = plot_04_speed_pi()
    out = {"static_fit": fit01, "dynamic_fit": fit03, "pi_comparison": cmp04}
    (DATA_ROOT / "analysis_summary.json").write_text(json.dumps(out, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(out, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
