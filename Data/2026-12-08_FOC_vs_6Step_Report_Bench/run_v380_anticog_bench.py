"""Live Hardware A/B/C Benchmark & Plotter for FOC v3.8.0 (Torque/Accel FF + 256-Bin Self-Learning Anti-Cogging).

Runs on COM23 (ESC_BTL_01122026 running v3.8.0-foc-f401):
  1. Automatic 8.75 s CW+CCW 256-Bin Anti-Cogging Calibration (FOC_CAL_COGGING + 32x FOC_COG_GET)
     -> plots 11_v380_learned_cogging_map_256bins.png (360-deg map + 12N14P harmonic FFT)
  2. Trapezoid 0->360->0 (180 RPM) 3-way A/B/C @ 200 Hz TRJ:
     FF=0% vs FF=100% (Torque/Accel FF + Vel PI, LUT OFF) vs FF=100% + Anti-Cogging LUT ON
     -> plots 12_v380_trap_abc_torque_ff_anticog.png
  3. Sinusoid 0.5 Hz 0<->360 3-way A/B/C @ 200 Hz TRJ:
     FF=0% vs FF=100% (LUT OFF) vs FF=100% + Anti-Cogging LUT ON
     -> plots 13_v380_sin_abc_torque_ff_anticog.png
  4. Low-Speed 60 RPM CLOSED_RPM A/B (LUT OFF vs LUT ON):
     -> plots 14_v380_rpm60_anticog_ab.png
"""
from __future__ import annotations

import csv
import json
import sys
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import serial

PORT = "COM23"
BAUD = 115200
ROOT = Path(__file__).resolve().parent
RAW = ROOT / "raw"
PLOTS = ROOT / "plots"
RAW.mkdir(parents=True, exist_ok=True)
PLOTS.mkdir(parents=True, exist_ok=True)

plt.rcParams.update({
    "font.size": 9.2,
    "axes.titlesize": 10.2,
    "axes.titleweight": "bold",
    "axes.labelsize": 9.0,
    "axes.grid": True,
    "grid.alpha": 0.28,
    "legend.fontsize": 8.2,
    "figure.facecolor": "white",
    "axes.facecolor": "#fbfcfe",
})


def crc8(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if (c & 0x80) else (c << 1) & 0xFF
    return c


def frame(cmd: str) -> bytes:
    return f"{cmd}*{crc8(cmd.encode()):02X}\n".encode()


def save_csv(path: Path, rows: list[dict]) -> None:
    if not rows:
        return
    with path.open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


class BenchLinkV380:
    def __init__(self, port: str = PORT, baud: int = BAUD) -> None:
        self.ser = serial.Serial(port, baud, timeout=0.015)
        time.sleep(0.15)
        self.ser.reset_input_buffer()
        self.last_ping = time.monotonic()
        self.buf = ""
        self.vbus_peak = 0.0
        self.vbus_min = 99.0
        self.fault_seen = 0
        self.latest_foc: dict = {}

    def close(self) -> None:
        try:
            self.ser.write(b"STOP\n")
            time.sleep(0.08)
            self.ser.write(frame("STREAM,50"))
            time.sleep(0.05)
        except Exception:
            pass
        self.ser.close()

    def _keepalive(self) -> None:
        now = time.monotonic()
        if now - self.last_ping >= 0.14:
            self.ser.write(frame("PING"))
            self.last_ping = now

    def poll(self, dt_s: float, check_fault: bool = True) -> list[str]:
        te = time.monotonic() + dt_s
        out: list[str] = []
        while True:
            self._keepalive()
            n = self.ser.in_waiting
            chunk = self.ser.read(n if n > 0 else 1)
            if chunk:
                self.buf += chunk.decode("utf-8", errors="replace")
                while "\n" in self.buf:
                    raw, self.buf = self.buf.split("\n", 1)
                    line = raw.strip()
                    if not line:
                        continue
                    out.append(line)
                    payload = line.split("*")[0]
                    p = payload.split(",")
                    if p[0] == "TEL" and len(p) >= 21:
                        try:
                            flt = int(p[3], 16)
                            vb = int(p[19]) / 1000.0
                            if vb > self.vbus_peak:
                                self.vbus_peak = vb
                            if 1.0 < vb < self.vbus_min:
                                self.vbus_min = vb
                            if flt != 0:
                                self.fault_seen |= flt
                                if check_fault:
                                    raise RuntimeError(f"Hardware FAULT latched: 0x{flt:02X}")
                        except ValueError:
                            pass
                    elif p[0] == "FOC" and len(p) >= 12:
                        try:
                            self.latest_foc = {
                                "t_ms": int(p[1]),
                                "state": int(p[2]),
                                "theta_deg": int(p[4]) / 1000.0,
                                "rpm": int(p[5]),
                                "id_a": int(p[6]) / 1000.0,
                                "iq_a": int(p[7]) / 1000.0,
                                "iq_ref_a": int(p[8]) / 1000.0,
                                "vd_mv": int(p[9]),
                                "vq_mv": int(p[10]),
                            }
                        except ValueError:
                            pass
            if time.monotonic() >= te:
                break
        return out

    def cmd(self, text: str, prefix: str = "OK,", timeout: float = 2.0, check_fault: bool = True) -> str:
        self._keepalive()
        self.ser.write(frame(text))
        te = time.monotonic() + timeout
        while time.monotonic() < te:
            for line in self.poll(0.012, check_fault=check_fault):
                p = line.split("*")[0]
                if p.startswith("ERR,"):
                    raise RuntimeError(f"Command '{text}' rejected: {p}")
                if p.startswith(prefix):
                    return p
        raise TimeoutError(f"Timeout waiting for '{prefix}' on '{text}'")


def parse_trj_line(payload: str) -> dict | None:
    p = payload.split(",")
    if len(p) < 11 or p[0] != "TRJ":
        return None
    try:
        t_ms = int(p[1])
        pos_ref = int(p[2]) / 1000.0
        pos_act = int(p[3]) / 1000.0
        vel_ref = int(p[4]) / 10.0
        vel_act = int(p[5]) / 10.0
        id_a = int(p[6]) / 1000.0
        iq_a = int(p[7]) / 1000.0
        return {
            "t_ms": t_ms,
            "pos_ref_deg": pos_ref,
            "pos_act_deg": pos_act,
            "pos_err_deg": pos_ref - pos_act,
            "vel_ref_rpm": vel_ref,
            "vel_act_rpm": vel_act,
            "vel_err_rpm": vel_ref - vel_act,
            "id_a": id_a,
            "iq_a": iq_a,
            "sec": int(p[8]),
            "hilo": int(p[9]),
            "duty_pm": int(p[10]),
        }
    except ValueError:
        return None


def capture_traj_run(link: BenchLinkV380, cmd_str: str, duration_s: float) -> list[dict]:
    link.cmd("STOP", "OK,STOP")
    link.poll(0.18)
    link.cmd("FOC_POS_ZERO", "OK,FOC_POS_ZERO")
    link.poll(0.05)
    link.cmd(cmd_str, "OK,FOC_TRAJ")
    rows: list[dict] = []
    t0_ms: int | None = None
    t_end = time.monotonic() + duration_s
    while time.monotonic() < t_end:
        for line in link.poll(0.015):
            r = parse_trj_line(line.split("*")[0])
            if r is not None:
                if t0_ms is None:
                    t0_ms = r["t_ms"]
                r["t_s"] = (r["t_ms"] - t0_ms) / 1000.0
                rows.append(r)
    link.cmd("STOP", "OK,STOP")
    link.poll(0.18)
    return rows


def traj_metrics(rows: list[dict]) -> dict:
    if not rows:
        return {"n": 0, "pos_rms_deg": 0.0, "pos_max_deg": 0.0, "vel_rms_rpm": 0.0}
    pe = np.array([r["pos_err_deg"] for r in rows], dtype=float)
    ve = np.array([r["vel_err_rpm"] for r in rows], dtype=float)
    return {
        "n": len(rows),
        "pos_rms_deg": float(np.sqrt(np.mean(pe * pe))),
        "pos_max_deg": float(np.max(np.abs(pe))),
        "vel_rms_rpm": float(np.sqrt(np.mean(ve * ve))),
    }


def plot_cogging_map(bins_ma: list[int], peak_ma: int, rms_ma: int) -> None:
    angles = np.linspace(0.0, 360.0, len(bins_ma), endpoint=False)
    y = np.array(bins_ma, dtype=float)
    fft_mag = np.abs(np.fft.rfft(y)) * (2.0 / len(y))
    orders = np.arange(len(fft_mag))

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10.5, 6.8), dpi=160)
    ax1.plot(angles, y, color="#1d4ed8", lw=1.4, label=f"Learned 256-bin LUT (Peak {peak_ma} mA, RMS {rms_ma} mA)")
    ax1.axhline(0.0, color="#64748b", lw=0.8, ls="--")
    ax1.fill_between(angles, 0.0, y, color="#3b82f6", alpha=0.16)
    ax1.set_xlim(0, 360)
    ax1.set_xlabel("Mechanical Rotor Angle (deg)")
    ax1.set_ylabel("Anti-Cogging Feed-Forward Iq (mA)")
    ax1.set_title("v3.8.0 Self-Learned 256-Bin Magnetic Cogging Torque Map (2-Pass CW+CCW @ +-15 RPM, Friction-Cancelled)")
    ax1.legend(loc="upper right")

    mask = (orders >= 1) & (orders <= 90)
    ax2.bar(orders[mask], fft_mag[mask], width=0.75, color="#0f766e", alpha=0.85)
    for h, lbl in [(14, "14th\n(2*PP)"), (28, "28th\n(4*PP)"), (42, "42nd\n(6*PP)"), (84, "84th\n(LCM 12N14P)")]:
        if h < len(fft_mag):
            ax2.annotate(f"{lbl}\n{fft_mag[h]:.0f} mA", xy=(h, fft_mag[h]),
                         xytext=(h + 2.0, fft_mag[h] + max(4.0, 0.08 * np.max(fft_mag[mask]))),
                         fontsize=7.6, color="#b91c1c", fontweight="bold",
                         arrowprops=dict(arrowstyle="->", color="#b91c1c", lw=0.8))
    ax2.set_xlim(0, 92)
    ax2.set_xlabel("Spatial Harmonic Order (cycles / mechanical rev)")
    ax2.set_ylabel("Amplitude (mA)")
    ax2.set_title("Spatial Harmonic Spectrum of A2212 12N14P Cogging Map")
    fig.tight_layout()
    fig.savefig(PLOTS / "11_v380_learned_cogging_map_256bins.png")
    plt.close(fig)


def plot_abc_traj(
    title: str,
    out_png: Path,
    r_ff0: list[dict],
    r_ff100: list[dict],
    r_cog: list[dict],
    m_ff0: dict,
    m_ff100: dict,
    m_cog: dict,
) -> None:
    fig, axs = plt.subplots(4, 1, figsize=(11.0, 9.8), dpi=160, sharex=True)

    t0 = np.array([r["t_s"] for r in r_ff0])
    t1 = np.array([r["t_s"] for r in r_ff100])
    t2 = np.array([r["t_s"] for r in r_cog])

    axs[0].plot(t2, [r["pos_ref_deg"] for r in r_cog], "k--", lw=1.3, label="Reference")
    axs[0].plot(t0, [r["pos_act_deg"] for r in r_ff0], color="#dc2626", lw=1.1, alpha=0.85, label="A: FF=0% (Classic P)")
    axs[0].plot(t1, [r["pos_act_deg"] for r in r_ff100], color="#d97706", lw=1.2, label="B: FF=100% Torque/Accel+PI (LUT OFF)")
    axs[0].plot(t2, [r["pos_act_deg"] for r in r_cog], color="#059669", lw=1.3, label="C: FF=100% + Anti-Cogging LUT ON")
    axs[0].set_ylabel("Position (deg)")
    axs[0].set_title(title)
    axs[0].legend(loc="upper right", ncol=2)

    axs[1].plot(t0, [r["pos_err_deg"] for r in r_ff0], color="#dc2626", lw=1.0, alpha=0.75,
                label=f"A: FF=0%  (RMS={m_ff0['pos_rms_deg']:.2f} deg, Max={m_ff0['pos_max_deg']:.2f} deg)")
    axs[1].plot(t1, [r["pos_err_deg"] for r in r_ff100], color="#d97706", lw=1.2,
                label=f"B: FF=100% LUT OFF (RMS={m_ff100['pos_rms_deg']:.2f} deg, Max={m_ff100['pos_max_deg']:.2f} deg)")
    axs[1].plot(t2, [r["pos_err_deg"] for r in r_cog], color="#059669", lw=1.3,
                label=f"C: FF=100% + Anti-Cog (RMS={m_cog['pos_rms_deg']:.2f} deg, Max={m_cog['pos_max_deg']:.2f} deg)")
    axs[1].axhline(0.0, color="#64748b", lw=0.7, ls=":")
    axs[1].set_ylabel("Pos Error (deg)")
    axs[1].legend(loc="upper right")

    axs[2].plot(t2, [r["vel_ref_rpm"] for r in r_cog], "k--", lw=1.1, label="Vel Ref")
    axs[2].plot(t1, [r["vel_act_rpm"] for r in r_ff100], color="#d97706", lw=1.0, alpha=0.85, label="B: LUT OFF")
    axs[2].plot(t2, [r["vel_act_rpm"] for r in r_cog], color="#059669", lw=1.2, label="C: Anti-Cogging ON")
    axs[2].set_ylabel("Velocity (RPM)")
    axs[2].legend(loc="upper right", ncol=3)

    axs[3].plot(t1, [r["iq_a"] for r in r_ff100], color="#d97706", lw=1.0, alpha=0.85, label="Iq (B: LUT OFF)")
    axs[3].plot(t2, [r["iq_a"] for r in r_cog], color="#059669", lw=1.2, label="Iq (C: Anti-Cogging ON)")
    axs[3].plot(t2, [r["id_a"] for r in r_cog], color="#2563eb", lw=0.9, alpha=0.8, label="Id (C)")
    axs[3].set_ylabel("Current (A)")
    axs[3].set_xlabel("Time (s) @ 200 Hz TRJ")
    axs[3].legend(loc="upper right", ncol=3)

    fig.tight_layout()
    fig.savefig(out_png)
    plt.close(fig)


def plot_rpm60_ab(off_rows: list[dict], on_rows: list[dict], m_off: dict, m_on: dict) -> None:
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10.5, 6.2), dpi=160, sharex=True)
    t_off = np.array([r["t_s"] for r in off_rows])
    t_on = np.array([r["t_s"] for r in on_rows])
    ax1.axhline(60.0, color="k", lw=1.0, ls="--", label="Target 60 RPM")
    ax1.plot(t_off, [r["rpm"] for r in off_rows], color="#d97706", lw=1.2,
             label=f"Anti-Cogging OFF (RMS ripple={m_off['rpm_std']:.2f} RPM, P-P={m_off['rpm_pp']:.1f} RPM)")
    ax1.plot(t_on, [r["rpm"] for r in on_rows], color="#059669", lw=1.3,
             label=f"Anti-Cogging ON  (RMS ripple={m_on['rpm_std']:.2f} RPM, P-P={m_on['rpm_pp']:.1f} RPM)")
    ax1.set_ylabel("Speed (RPM)")
    ax1.set_title("Low-Speed 60 RPM CLOSED_RPM Speed Ripple: Anti-Cogging OFF vs ON (Real A2212 @ COM23)")
    ax1.legend(loc="upper right")

    ax2.plot(t_off, [r["iq_a"] for r in off_rows], color="#d97706", lw=1.1, label="Iq (LUT OFF)")
    ax2.plot(t_on, [r["iq_a"] for r in on_rows], color="#059669", lw=1.2, label="Iq (LUT ON - Active Cogging Cancellation)")
    ax2.set_ylabel("Iq (A)")
    ax2.set_xlabel("Time (s)")
    ax2.legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(PLOTS / "14_v380_rpm60_anticog_ab.png")
    plt.close(fig)


def run_v380_bench(port: str = PORT) -> dict:
    link = BenchLinkV380(port=port)
    summary: dict = {"port": port, "timestamp": time.strftime("%Y-%m-%d %H:%M:%S")}
    try:
        link.cmd("STOP", "OK,STOP", check_fault=False)
        link.cmd("CLEAR", "OK,CLEAR", check_fault=False)
        link.fault_seen = 0
        link.poll(0.15)

        ver = link.cmd("INFO", "OK,INFO,")
        print("Firmware:", ver)
        summary["ver"] = ver
        if "3.8." not in ver and "3.9." not in ver:
            raise RuntimeError(f"Expected v3.8+/v3.9+ firmware on {port}, got: {ver}")

        enc = link.cmd("ENC_INFO", "OK,ENC_INFO")
        print("Encoder:", enc)
        enc_parts = enc.split(",")
        if len(enc_parts) < 6 or int(enc_parts[2]) != 1:
            raise RuntimeError(f"MT6701 not detected: {enc}")
        if int(enc_parts[5]) != 1:
            print("Running FOC_ALIGN (encoder not yet calibrated)...")
            link.cmd("FOC_ALIGN", "OK,FOC_ALIGN")
            t_wait = time.monotonic() + 4.0
            while time.monotonic() < t_wait:
                link.poll(0.10)
                if link.latest_foc.get("state", 1) == 0:
                    break

        link.cmd("FOC_PI,2000,12000", "OK,FOC_PI")
        link.cmd("FOC_POS_CFG,6000,45000,150,1500", "OK,FOC_POS_CFG")
        link.cmd("FOC_PERF,0", "OK,FOC_PERF")

        # 1. Self-Learning 256-Bin CW+CCW Anti-Cogging Calibration (~8.75 s)
        print("[1/4] Running FOC_CAL_COGGING (8.75 s CW+CCW @ +-15 RPM)...")
        link.cmd("FOC_CAL_COGGING", "OK,FOC_CAL_COGGING")
        t_start = time.monotonic()
        cog_info = ""
        while time.monotonic() - t_start < 15.0:
            link.poll(0.35)
            cog_info = link.cmd("FOC_COG_INFO", "OK,COG_INFO")
            parts = cog_info.split(",")
            valid, en, peak_ma, rms_ma, pct = [int(x) for x in parts[2:7]]
            print(f"  cal progress={pct}% valid={valid} peak={peak_ma} mA rms={rms_ma} mA")
            if valid == 1 and pct == 100 and link.latest_foc.get("state", 0) == 0:
                break
        else:
            raise TimeoutError(f"FOC_CAL_COGGING did not complete in 15 s: {cog_info}")

        # Pull all 256 bins via 32x FOC_COG_GET
        bins_ma: list[int] = []
        for st in range(0, 256, 8):
            resp = link.cmd(f"FOC_COG_GET,{st}", "OK,COG_BIN")
            vals = [int(x) for x in resp.split(",")[3:11]]
            bins_ma.extend(vals)
        save_csv(
            RAW / "v380_cogging_lut_256bins.csv",
            [{"bin": i, "angle_deg": i * 360.0 / 256.0, "iq_ff_ma": v} for i, v in enumerate(bins_ma)],
        )
        dc_avg = float(np.mean(bins_ma))
        summary["cogging_cal"] = {
            "peak_ma": peak_ma,
            "rms_ma": rms_ma,
            "dc_mean_ma": round(dc_avg, 2),
            "bins": len(bins_ma),
        }
        plot_cogging_map(bins_ma, peak_ma, rms_ma)
        print(f"  Saved 256-bin LUT: peak={peak_ma} mA, rms={rms_ma} mA, dc_mean={dc_avg:.2f} mA")

        # 2. Trapezoid A/B/C (0->360->0, 180 RPM)
        print("[2/4] Capturing Trapezoid 0->360->0 (180 RPM) A/B/C @ 200 Hz TRJ...")
        link.cmd("STREAM,100", "OK,STREAM")
        link.cmd("FOC_COG_EN,0", "OK,FOC_COG_EN")
        r_t0 = capture_traj_run(link, "FOC_TRAJ,1,360000,180,0", 2.35)
        r_t1 = capture_traj_run(link, "FOC_TRAJ,1,360000,180,100", 2.35)
        link.cmd("FOC_COG_EN,1", "OK,FOC_COG_EN")
        r_t2 = capture_traj_run(link, "FOC_TRAJ,1,360000,180,100", 2.35)
        save_csv(RAW / "v380_trap_ff0.csv", r_t0)
        save_csv(RAW / "v380_trap_ff100_nocog.csv", r_t1)
        save_csv(RAW / "v380_trap_ff100_cog.csv", r_t2)
        mt0, mt1, mt2 = traj_metrics(r_t0), traj_metrics(r_t1), traj_metrics(r_t2)
        summary["trap_abc"] = {"ff0": mt0, "ff100_nocog": mt1, "ff100_cog": mt2}
        print(f"  TRAP RMS: FF0={mt0['pos_rms_deg']:.2f} -> FF100={mt1['pos_rms_deg']:.2f} -> FF100+COG={mt2['pos_rms_deg']:.2f} deg")
        plot_abc_traj(
            "v3.8.0 Trapezoid (0->360->0 deg, 180 RPM): Torque/Accel FF + Anti-Cogging A/B/C (Real COM23)",
            PLOTS / "12_v380_trap_abc_torque_ff_anticog.png",
            r_t0, r_t1, r_t2, mt0, mt1, mt2,
        )

        # 3. Sinusoid A/B/C (0.5 Hz, 0<->360)
        print("[3/4] Capturing Sinusoid 0.5 Hz (0<->360 deg) A/B/C @ 200 Hz TRJ...")
        link.cmd("FOC_COG_EN,0", "OK,FOC_COG_EN")
        r_s0 = capture_traj_run(link, "FOC_TRAJ,2,360000,500,0", 4.15)
        r_s1 = capture_traj_run(link, "FOC_TRAJ,2,360000,500,100", 4.15)
        link.cmd("FOC_COG_EN,1", "OK,FOC_COG_EN")
        r_s2 = capture_traj_run(link, "FOC_TRAJ,2,360000,500,100", 4.15)
        save_csv(RAW / "v380_sin_ff0.csv", r_s0)
        save_csv(RAW / "v380_sin_ff100_nocog.csv", r_s1)
        save_csv(RAW / "v380_sin_ff100_cog.csv", r_s2)
        ms0, ms1, ms2 = traj_metrics(r_s0), traj_metrics(r_s1), traj_metrics(r_s2)
        summary["sin_abc"] = {"ff0": ms0, "ff100_nocog": ms1, "ff100_cog": ms2}
        print(f"  SIN  RMS: FF0={ms0['pos_rms_deg']:.2f} -> FF100={ms1['pos_rms_deg']:.2f} -> FF100+COG={ms2['pos_rms_deg']:.2f} deg")
        plot_abc_traj(
            "v3.8.0 Sinusoid (0.5 Hz, 0<->360 deg): Torque/Accel FF + Anti-Cogging A/B/C (Real COM23)",
            PLOTS / "13_v380_sin_abc_torque_ff_anticog.png",
            r_s0, r_s1, r_s2, ms0, ms1, ms2,
        )

        # 4. Low-Speed 60 RPM CLOSED_RPM A/B (LUT OFF vs LUT ON)
        print("[4/4] Capturing 60 RPM CLOSED_RPM speed ripple A/B...")
        link.cmd("STREAM,20", "OK,STREAM")
        rpm_runs: dict[str, list[dict]] = {}
        rpm_metrics: dict[str, dict] = {}
        for label, en_val in [("nocog", 0), ("cog", 1)]:
            link.cmd(f"FOC_COG_EN,{en_val}", "OK,FOC_COG_EN")
            link.cmd("FOC_RPM,60,0,2", "OK,FOC_RPM")
            link.poll(1.2)  # settle at 60 RPM
            rows_r: list[dict] = []
            t0 = time.monotonic()
            while time.monotonic() - t0 < 3.0:
                for line in link.poll(0.02):
                    p = line.split("*")[0].split(",")
                    if p[0] == "FOC" and len(p) >= 12:
                        rows_r.append({
                            "t_s": time.monotonic() - t0,
                            "rpm": int(p[5]),
                            "id_a": int(p[6]) / 1000.0,
                            "iq_a": int(p[7]) / 1000.0,
                        })
            link.cmd("STOP", "OK,STOP")
            link.poll(0.25)
            save_csv(RAW / f"v380_rpm60_{label}.csv", rows_r)
            rpms = np.array([r["rpm"] for r in rows_r], dtype=float)
            rpm_runs[label] = rows_r
            rpm_metrics[label] = {
                "n": len(rows_r),
                "rpm_mean": float(np.mean(rpms)) if len(rpms) else 0.0,
                "rpm_std": float(np.std(rpms)) if len(rpms) else 0.0,
                "rpm_pp": float(np.max(rpms) - np.min(rpms)) if len(rpms) else 0.0,
            }
        summary["rpm60_ab"] = rpm_metrics
        plot_rpm60_ab(rpm_runs["nocog"], rpm_runs["cog"], rpm_metrics["nocog"], rpm_metrics["cog"])

        perf = link.cmd("FOC_PERF,1", "OK,FOC_PERF")
        summary["perf"] = perf
        summary["vbus_min_v"] = round(link.vbus_min, 3)
        summary["vbus_peak_v"] = round(link.vbus_peak, 3)
        summary["fault_seen"] = link.fault_seen
        (ROOT / "v380_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
        print("ALL v3.8.0 LIVE BENCH TESTS COMPLETE!", perf, f"Vbus={link.vbus_min:.2f}..{link.vbus_peak:.2f} V")
        return summary
    finally:
        link.close()


if __name__ == "__main__":
    p = sys.argv[1] if len(sys.argv) > 1 else PORT
    run_v380_bench(p)
