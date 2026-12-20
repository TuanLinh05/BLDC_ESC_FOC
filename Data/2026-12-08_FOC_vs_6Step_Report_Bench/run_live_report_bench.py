"""Live Hardware Benchmark & Report Plotter for FOC v3.9.1 (Trap + Sin FF0/FF100, Id 100Hz, Classic Voltage-Mode 6-Step 42/rev).

Captures 100% real hardware data from COM23 (ESC_BTL_01122026 running v3.9.1-foc-f401):
  - FOC-1:  100 Hz d-axis square wave (0 <-> +1.5 A) @ 16 kHz FOC_CAP
  - FOC-2A/B: Trapezoid 0->360->0 (180 RPM) FF=0% vs FF=100% (+Anti-Cogging) (100 Hz macro + 2 kHz Ia/Ib/Ic)
  - FOC-3A/B: Sinusoid upgrade 0.5 Hz 0<->360 FF=0% vs FF=100% (+Anti-Cogging) (100 Hz macro + 2 kHz Ia/Ib/Ic)
  - 6STEP-1/2: Classic Voltage-Mode 6-Step (Pos P -> Speed PI -> Duty, no FF, no current PI, no LUT) (1 kHz 512 ms + 4 kHz zoom + 100 Hz macro)
"""
from __future__ import annotations

import csv
import json
import math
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


def analytic_traj(traj_type: int, t: float, amp_deg: float = 360.0, param: float = 180.0) -> tuple[float, float]:
    """Exact analytic mirror of firmware eval_position_trajectory() -> (pos_ref_deg, vel_ref_rpm)."""
    if traj_type == 1:
        w_max = max(30.0, min(1500.0, param))
        v_max = w_max * 6.0
        a_rpm_s = max(600.0, min(3000.0, 10.0 * w_max))
        a_dps2 = a_rpm_s * 6.0
        dist = abs(amp_deg)
        sgn = 1.0 if amp_deg >= 0.0 else -1.0
        if v_max * v_max <= dist * a_dps2:
            t_acc = v_max / a_dps2
            t_cruise = (dist - v_max * t_acc) / v_max
        else:
            t_acc = math.sqrt(dist / a_dps2)
            t_cruise = 0.0
            v_max = a_dps2 * t_acc
        t_leg = 2.0 * t_acc + t_cruise
        t_hold = 0.60
        if t < 0.0:
            p, v = 0.0, 0.0
        elif t < t_leg:
            if t < t_acc:
                p, v = 0.5 * a_dps2 * t * t, a_dps2 * t
            elif t < t_acc + t_cruise:
                tc = t - t_acc
                p, v = 0.5 * a_dps2 * t_acc * t_acc + v_max * tc, v_max
            else:
                tr = t_leg - t
                p, v = dist - 0.5 * a_dps2 * tr * tr, a_dps2 * tr
        elif t < t_leg + t_hold:
            p, v = dist, 0.0
        elif t < 2.0 * t_leg + t_hold:
            tb = t - (t_leg + t_hold)
            if tb < t_acc:
                p, v = dist - 0.5 * a_dps2 * tb * tb, -a_dps2 * tb
            elif tb < t_acc + t_cruise:
                tc = tb - t_acc
                p, v = dist - (0.5 * a_dps2 * t_acc * t_acc + v_max * tc), -v_max
            else:
                tr = t_leg - tb
                p, v = 0.5 * a_dps2 * tr * tr, -a_dps2 * tr
        else:
            p, v = 0.0, 0.0
        return sgn * p, sgn * v / 6.0
    if traj_type == 2:
        f_hz = max(0.1, min(3.0, param))
        if t < 0.0 or t >= 2.0 / f_hz:
            return 0.0, 0.0
        w = 2.0 * math.pi * f_hz
        p = 0.5 * amp_deg * (1.0 - math.cos(w * t))
        v_rpm = 0.5 * amp_deg * w * math.sin(w * t) / 6.0
        return p, v_rpm
    return 0.0, 0.0


class BenchLink:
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

    def cmd(self, text: str, prefix: str = "OK,", timeout: float = 1.8, check_fault: bool = True) -> str:
        self._keepalive()
        self.ser.write(frame(text))
        te = time.monotonic() + timeout
        while time.monotonic() < te:
            for l in self.poll(0.012, check_fault=check_fault):
                p = l.split("*")[0]
                if p.startswith("ERR,"):
                    raise RuntimeError(f"Command '{text}' rejected: {p}")
                if p.startswith(prefix):
                    return p
        raise TimeoutError(f"Timeout waiting for '{prefix}' on '{text}'")

    def dump_scope(self) -> list[dict]:
        self.ser.write(frame("FOC_CAP_DUMP"))
        caps: list[dict] = []
        te = time.monotonic() + 5.0
        while time.monotonic() < te:
            for l in self.poll(0.025):
                p = l.split("*")[0]
                if p.startswith("CAP,"):
                    v = [int(x) for x in p.split(",")[1:]]
                    if len(v) >= 11:
                        caps.append({
                            "idx": v[0],
                            "iu_a": v[1] / 1000.0,
                            "iv_a": v[2] / 1000.0,
                            "iw_a": v[3] / 1000.0,
                            "id_a": v[4] / 1000.0,
                            "iq_a": v[5] / 1000.0,
                            "vd_mv": v[6],
                            "vq_mv": v[7],
                            "theta_deg": v[8] / 100.0,
                            "vbus_v": v[9] / 1000.0,
                            "rpm_or_idref": v[10],
                        })
                elif p.startswith("OK,CAP_DUMP_END"):
                    return caps
        return caps


def save_csv(path: Path, rows: list[dict]) -> None:
    if not rows:
        return
    with path.open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def decode_sixstep_phase_state(hilo: int, duty_pm: int) -> tuple[float, float, float, float]:
    """Return 3-level gate state per phase U/V/W (+1=HI-PWM, 0=Hi-Z, -1=LO-ON) and active duty%."""
    hi = hilo // 10
    lo = hilo % 10
    d = duty_pm / 10.0
    vals = [0.0, 0.0, 0.0]
    if 0 <= hi < 3 and 0 <= lo < 3 and hi != lo:
        vals[hi] = 1.0
        vals[lo] = -1.0
    return vals[0], vals[1], vals[2], d


def run_capture_all() -> dict:
    link = BenchLink()
    summary: dict = {"port": PORT, "timestamp": time.strftime("%Y-%m-%d %H:%M:%S")}
    try:
        link.cmd("STOP", "OK,STOP", check_fault=False)
        link.cmd("CLEAR", "OK,CLEAR", check_fault=False)
        link.fault_seen = 0
        link.poll(0.12)

        info = link.cmd("INFO", "OK,INFO,")
        enc = link.cmd("ENC_INFO", "OK,ENC_INFO,")
        print("FW:", info)
        print("ENC:", enc)
        summary["fw"] = info.split(",")[2]

        # Enforce clean v3.7.0 defaults (spd_kp=2000 uA/RPM, pos_kp=6000 mR/deg)
        link.cmd("FOC_PI,2000,12000", "OK,FOC_PI")
        link.cmd("FOC_POS_CFG,6000,45000,150,1500", "OK,FOC_POS_CFG")
        link.cmd("STREAM,20", "OK,STREAM")  # 50 Hz continuous FOC telemetry (min allowed period)

        if int(enc.split(",")[5]) == 0:
            print("Running CAL_ZERO + FOC_ALIGN...")
            link.cmd("CAL_ZERO", "OK,CAL_DONE,", timeout=3.0)
            link.cmd("FOC_ALIGN", "OK,FOC_ALIGN")
            t_w = time.monotonic() + 2.5
            while time.monotonic() < t_w:
                link.poll(0.06)
                e2 = link.cmd("ENC_INFO", "OK,ENC_INFO,")
                if int(e2.split(",")[5]) == 1:
                    break

        # ---- 1. FOC Id 100 Hz Square Wave (16 kHz capture, rising-edge synced) ----
        print("\n[1/6] FOC Id 100 Hz square wave (0 <-> +1.5 A, 16 kHz capture)...")
        link.cmd("STOP", "OK,STOP")
        link.poll(0.08)
        link.cmd("FOC_CAP,1,2", "OK,FOC_CAP")  # 16 kHz, rising-edge sync!
        link.cmd("FOC_ID_SQ,1500,100", "OK,FOC_ID_SQ")
        link.poll(0.14)
        link.cmd("STOP", "OK,STOP")
        id_cap = link.dump_scope()
        save_csv(RAW / "01_foc_id_sq_100hz_16khz.csv", id_cap)
        ids = [r["id_a"] for r in id_cap]
        iqs = [r["iq_a"] for r in id_cap]
        print(f"  Captured {len(id_cap)} pts @ 16 kHz | Id=[{min(ids):.3f}..{max(ids):.3f}] A  Iq=[{min(iqs):.3f}..{max(iqs):.3f}] A")
        summary["foc_id_sq"] = {"n": len(id_cap), "id_min_a": round(min(ids), 3), "id_max_a": round(max(ids), 3)}

        def run_traj_case(tag: str, cmd_str: str, traj_type: int, param: float,
                          duration_s: float, cap_at_s: float, cap_decim: int) -> dict:
            print(f"\n[{tag}] {cmd_str} (dur={duration_s:.2f}s, scope@{cap_at_s:.2f}s decim={cap_decim})...")
            link.cmd("STOP", "OK,STOP")
            link.poll(0.10)
            link.cmd("FOC_POS_ZERO", "OK,FOC_POS_ZERO")
            if cap_at_s <= 0.0:
                link.cmd(f"FOC_CAP,{cap_decim},0", "OK,FOC_CAP")
                cap_armed = True
            else:
                cap_armed = False
            t0 = time.monotonic()
            link.cmd(cmd_str, "OK,")
            rows: list[dict] = []
            while True:
                t_now = time.monotonic() - t0
                if not cap_armed and t_now >= cap_at_s:
                    link.cmd(f"FOC_CAP,{cap_decim},0", "OK,FOC_CAP")
                    cap_armed = True
                if t_now >= duration_s:
                    break
                pi_str = link.cmd("FOC_POS_INFO", "OK,POS_INFO,", timeout=0.4)
                p = pi_str.split(",")
                t_sample = time.monotonic() - t0
                pos_deg = int(p[2]) / 1000.0
                tgt_deg = int(p[3]) / 1000.0
                _, vel_ref_rpm = analytic_traj(traj_type, t_sample, 360.0, param)
                foc = dict(link.latest_foc)
                rows.append({
                    "t_s": round(t_sample, 4),
                    "pos_ref_deg": round(tgt_deg, 3),
                    "pos_deg": round(pos_deg, 3),
                    "vel_ref_rpm": round(vel_ref_rpm, 2),
                    "vel_rpm": float(foc.get("rpm", 0)),
                    "id_a": float(foc.get("id_a", 0.0)),
                    "iq_a": float(foc.get("iq_a", 0.0)),
                    "theta_deg": float(foc.get("theta_deg", 0.0)),
                    "vd_mv": int(foc.get("vd_mv", 0)),
                    "vq_mv": int(foc.get("vq_mv", 0)),
                })
                # Keep ~100 Hz pacing (10 ms)
                rem = 0.010 - (time.monotonic() - (t0 + t_now))
                if rem > 0.001:
                    link.poll(rem)

            link.cmd("STOP", "OK,STOP")
            link.poll(0.08)
            cap = link.dump_scope()
            save_csv(RAW / f"{tag}_trj_100hz.csv", rows)
            save_csv(RAW / f"{tag}_cap_{16000 // cap_decim}hz.csv", cap)

            e_pos = np.array([r["pos_ref_deg"] - r["pos_deg"] for r in rows])
            e_vel = np.array([r["vel_ref_rpm"] - r["vel_rpm"] for r in rows])
            metrics = {
                "n_trj": len(rows),
                "n_cap": len(cap),
                "pos_err_rms_deg": round(float(np.sqrt(np.mean(e_pos ** 2))), 3),
                "pos_err_max_deg": round(float(np.max(np.abs(e_pos))), 3),
                "vel_err_rms_rpm": round(float(np.sqrt(np.mean(e_vel ** 2))), 2),
                "vel_err_max_rpm": round(float(np.max(np.abs(e_vel))), 2),
                "final_err_deg": round(float(abs(e_pos[-1])), 3),
            }
            print(f"  TRJ={len(rows)} pts, CAP={len(cap)} pts | "
                  f"e_pos RMS={metrics['pos_err_rms_deg']:.2f}° Max={metrics['pos_err_max_deg']:.2f}° Fin={metrics['final_err_deg']:.2f}° | "
                  f"e_vel RMS={metrics['vel_err_rms_rpm']:.1f} RPM")
            return metrics

        # Check if v3.8.0+ Anti-Cogging LUT is calibrated in RAM so FF=0% has LUT OFF & FF=100% has LUT ON
        cog_valid = False
        if "3.8." in summary["fw"] or "3.9." in summary["fw"]:
            try:
                ci = link.cmd("FOC_COG_INFO", "OK,COG_INFO")
                cog_valid = int(ci.split(",")[2]) == 1
                summary["cog_info"] = ci
                print("COG:", ci)
            except Exception:
                cog_valid = False

        # ---- 2. FOC Trapezoid 0->360->0 (FF=0% and FF=100%) ----
        if cog_valid:
            link.cmd("FOC_COG_EN,0", "OK,FOC_COG_EN")
        summary["foc_trap_ff0"] = run_traj_case("02a_foc_trap_ff0", "FOC_TRAJ,1,360000,180,0", 1, 180.0, 2.25, 0.14, 8)
        if cog_valid:
            link.cmd("FOC_COG_EN,1", "OK,FOC_COG_EN")
        summary["foc_trap_ff100"] = run_traj_case("02b_foc_trap_ff100", "FOC_TRAJ,1,360000,180,100", 1, 180.0, 2.25, 0.12, 8)

        # ---- 3. FOC Sinusoid Upgrade 0.5 Hz 0<->360 (FF=0% and FF=100%) ----
        if cog_valid:
            link.cmd("FOC_COG_EN,0", "OK,FOC_COG_EN")
        summary["foc_sin_ff0"] = run_traj_case("03a_foc_sin_ff0", "FOC_TRAJ,2,360000,500,0", 2, 0.5, 4.15, 0.45, 8)
        if cog_valid:
            link.cmd("FOC_COG_EN,1", "OK,FOC_COG_EN")
        summary["foc_sin_ff100"] = run_traj_case("03b_foc_sin_ff100", "FOC_TRAJ,2,360000,500,100", 2, 0.5, 4.15, 0.45, 8)

        # ---- 4A. Classic Voltage-Mode Six-Step Trapezoid 0->360->0 (Pos P -> Speed PI -> Duty, ff=0) ----
        summary["sixstep_trap_ff100"] = run_traj_case("04_sixstep_trap_ff100", "STEP6_TRAJ,1,360000,180,0", 1, 180.0, 2.35, 0.04, 16)

        # ---- 4B. Classic Voltage-Mode Six-Step 4 kHz ultra-crisp cruise zoom (128 ms during 180 RPM cruise) ----
        print("\n[04b_sixstep_zoom_4khz] Capturing 4 kHz zoomed Classic Six-Step PWM & Ia/Ib/Ic during 180 RPM cruise...")
        link.cmd("STOP", "OK,STOP")
        link.poll(0.10)
        link.cmd("FOC_POS_ZERO", "OK,FOC_POS_ZERO")
        t0 = time.monotonic()
        link.cmd("STEP6_TRAJ,1,360000,180,0", "OK,STEP6_TRAJ")
        cap_armed = False
        while time.monotonic() - t0 < 0.46:
            if not cap_armed and (time.monotonic() - t0) >= 0.16:
                link.cmd("FOC_CAP,4,0", "OK,FOC_CAP")  # 4 kHz, 128 ms window right in 180 RPM cruise!
                cap_armed = True
            link.poll(0.02)
        link.cmd("STOP", "OK,STOP")
        link.poll(0.08)
        cap4k = link.dump_scope()
        save_csv(RAW / "04b_sixstep_cruise_cap_4000hz.csv", cap4k)
        print(f"  Captured {len(cap4k)} pts @ 4 kHz")

        # Save clean v3.7.0 defaults (spd_kp=2000, pos_kp=6000) to Flash Sector 5
        link.cmd("STREAM,50", "OK,STREAM")
        sv = link.cmd("FOC_SAVE", "OK,FOC_SAVE", timeout=3.5)
        summary["flash_save"] = sv
        summary["vbus_min_v"] = round(link.vbus_min, 3)
        summary["vbus_peak_v"] = round(link.vbus_peak, 3)
        summary["fault_seen"] = link.fault_seen
        (ROOT / "live_bench_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
        print(f"\nALL LIVE CAPTURES DONE! FLASH={sv}  Vbus=[{link.vbus_min:.3f}..{link.vbus_peak:.3f}] V  fault=0x{link.fault_seen:02X}")
        return summary
    finally:
        link.close()


def load_csv(path: Path) -> list[dict]:
    with path.open("r", encoding="utf-8", newline="") as f:
        return [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]


def plot_id_square() -> None:
    rows = load_csv(RAW / "01_foc_id_sq_100hz_16khz.csv")
    t_ms = np.array([r["idx"] * (1000.0 / 16000.0) for r in rows])
    id_ref = np.array([r["rpm_or_idref"] / 1000.0 for r in rows])
    id_act = np.array([r["id_a"] for r in rows])
    iq_act = np.array([r["iq_a"] for r in rows])
    vd = np.array([r["vd_mv"] / 1000.0 for r in rows])

    # Estimate 10% -> 90% rise time on first rising step (t in [0..5 ms])
    m0 = t_ms <= 5.0
    t0, y0 = t_ms[m0], id_act[m0]
    i10 = np.where(y0 >= 0.15)[0]
    i90 = np.where(y0 >= 1.35)[0]
    tr_str = f"t_r(10→90%) ≈ {t0[i90[0]] - t0[i10[0]]:.2f} ms" if (len(i10) and len(i90)) else ""

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11.4, 6.5), dpi=180)
    fig.suptitle(
        f"FOC-1 — Đáp ứng Dòng d-Axis (Id) với Xung vuông 100 Hz (0 ↔ +1.5 A, Đo thật COM23 @ 16 kHz, {tr_str})",
        fontsize=10.8, fontweight="bold", y=0.98,
    )
    ax1.step(t_ms, id_ref, where="post", color="#333", ls="--", lw=1.6, label="Id đặt (100 Hz, 0 ↔ 1.5 A)")
    ax1.plot(t_ms, id_act, color="#1f77b4", lw=1.8, label="Id đo thật (INA240 @ 16 kHz)")
    ax1.plot(t_ms, iq_act, color="#2ca02c", lw=1.2, alpha=0.8, label="Iq đo thật (~0 A, rotor đứng yên)")
    ax1.set_ylabel("Dòng điện d-q (A)")
    ax1.set_title("Toàn cảnh 32 ms (3.2 chu kỳ xung vuông 100 Hz)")
    ax1.legend(loc="upper right", framealpha=0.92)

    m = t_ms <= 10.5
    ax2.step(t_ms[m], id_ref[m], where="post", color="#333", ls="--", lw=1.6, label="Id_ref (A)")
    ax2.plot(t_ms[m], id_act[m], color="#1f77b4", lw=2.0, label="Id thực (A)")
    ax2_r = ax2.twinx()
    ax2_r.plot(t_ms[m], vd[m], color="#ff7f0e", lw=1.3, alpha=0.85, label="Vd (V)")
    ax2_r.set_ylabel("Điện áp Vd (V)", color="#ff7f0e")
    ax2_r.grid(False)
    ax2.set_xlabel("Thời gian (ms)")
    ax2.set_ylabel("Dòng điện Id (A)")
    ax2.set_title("Zoom 1 chu kỳ (0 – 10.5 ms): Sườn lên & Sườn xuống vòng dòng PI 16 kHz (curr_bw = 350 Hz)")
    l1, lb1 = ax2.get_legend_handles_labels()
    l2, lb2 = ax2_r.get_legend_handles_labels()
    ax2.legend(l1 + l2, lb1 + lb2, loc="upper right", framealpha=0.92)

    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.94))
    fig.savefig(PLOTS / "01_foc_id_square_100hz.png", dpi=180)
    plt.close(fig)


def plot_foc_6panel(tag: str, title: str, out_name: str) -> None:
    trj = load_csv(RAW / f"{tag}_trj_100hz.csv")
    cap = load_csv(RAW / f"{tag}_cap_2000hz.csv")
    t = np.array([r["t_s"] for r in trj])
    pref = np.array([r["pos_ref_deg"] for r in trj])
    pact = np.array([r["pos_deg"] for r in trj])
    epos = pref - pact
    vref = np.array([r["vel_ref_rpm"] for r in trj])
    vact = np.array([r["vel_rpm"] for r in trj])
    evel = vref - vact
    id_a = np.array([r["id_a"] for r in trj])
    iq_a = np.array([r["iq_a"] for r in trj])

    tc_ms = np.array([r["idx"] * 0.5 for r in cap])
    iu = np.array([r["iu_a"] for r in cap])
    iv = np.array([r["iv_a"] for r in cap])
    iw = np.array([r["iw_a"] for r in cap])

    fig, axes = plt.subplots(3, 2, figsize=(12.6, 8.8), dpi=180)
    fig.suptitle(title, fontsize=11.3, fontweight="bold", y=0.985)

    axes[0, 0].plot(t, pref, "--", color="#333", lw=1.6, label="Vị trí đặt θ_ref")
    axes[0, 0].plot(t, pact, color="#1f77b4", lw=1.9, label="Vị trí thực θ (MT6701)")
    axes[0, 0].set_title("1. Đáp ứng Vị trí")
    axes[0, 0].set_ylabel("Góc cơ (deg)")
    axes[0, 0].legend(loc="best")

    axes[0, 1].plot(t, epos, color="#d62728", lw=1.7)
    axes[0, 1].axhline(0.0, color="#333", lw=0.8)
    axes[0, 1].set_title(f"2. Sai số Vị trí (RMS={np.sqrt(np.mean(epos**2)):.2f}°, Max={np.max(np.abs(epos)):.2f}°)")
    axes[0, 1].set_ylabel("e_θ = θ_ref - θ (deg)")

    axes[1, 0].plot(t, vref, "--", color="#333", lw=1.6, label="Vận tốc đặt ω_ref")
    axes[1, 0].plot(t, vact, color="#2ca02c", lw=1.8, label="Vận tốc thực ω")
    axes[1, 0].set_title("3. Đáp ứng Vận tốc")
    axes[1, 0].set_ylabel("Tốc độ (RPM)")
    axes[1, 0].legend(loc="best")

    axes[1, 1].plot(t, evel, color="#ff7f0e", lw=1.6)
    axes[1, 1].axhline(0.0, color="#333", lw=0.8)
    axes[1, 1].set_title(f"4. Sai số Vận tốc (RMS={np.sqrt(np.mean(evel**2)):.1f} RPM)")
    axes[1, 1].set_ylabel("e_ω = ω_ref - ω (RPM)")

    axes[2, 0].plot(t, iq_a, color="#d62728", lw=1.6, label="Iq (sinh mô-men)")
    axes[2, 0].plot(t, id_a, color="#1f77b4", lw=1.3, alpha=0.85, label="Id (từ thông ~ 0 A)")
    axes[2, 0].set_title("5. Đáp ứng Dòng d-q (FOC)")
    axes[2, 0].set_xlabel("Thời gian (s)")
    axes[2, 0].set_ylabel("Dòng d-q (A)")
    axes[2, 0].legend(loc="best")

    zm = tc_ms <= 120.0
    axes[2, 1].plot(tc_ms[zm], iu[zm], color="#1f77b4", lw=1.5, label="Ia (U)")
    axes[2, 1].plot(tc_ms[zm], iv[zm], color="#ff7f0e", lw=1.5, label="Ib (V)")
    axes[2, 1].plot(tc_ms[zm], iw[zm], color="#2ca02c", lw=1.5, label="Ic (W)")
    axes[2, 1].set_title("6. Dòng điện 3 Pha Ia, Ib, Ic (Zoom 120 ms @ 2 kHz FOC_CAP)")
    axes[2, 1].set_xlabel("Thời gian cửa sổ Scope (ms)")
    axes[2, 1].set_ylabel("Dòng pha (A)")
    axes[2, 1].legend(loc="upper right", ncol=3)

    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.955))
    fig.savefig(PLOTS / out_name, dpi=180)
    plt.close(fig)


def plot_ff_comparison(tag0: str, tag100: str, title: str, out_name: str) -> None:
    r0 = load_csv(RAW / f"{tag0}_trj_100hz.csv")
    r1 = load_csv(RAW / f"{tag100}_trj_100hz.csv")
    t0 = np.array([r["t_s"] for r in r0])
    t1 = np.array([r["t_s"] for r in r1])
    p0_ref = np.array([r["pos_ref_deg"] for r in r0])
    p0 = np.array([r["pos_deg"] for r in r0])
    p1_ref = np.array([r["pos_ref_deg"] for r in r1])
    p1 = np.array([r["pos_deg"] for r in r1])
    e0 = p0_ref - p0
    e1 = p1_ref - p1
    v0_ref = np.array([r["vel_ref_rpm"] for r in r0])
    v0 = np.array([r["vel_rpm"] for r in r0])
    v1_ref = np.array([r["vel_ref_rpm"] for r in r1])
    v1 = np.array([r["vel_rpm"] for r in r1])

    fig, axes = plt.subplots(2, 2, figsize=(12.2, 6.8), dpi=180)
    fig.suptitle(title, fontsize=11.3, fontweight="bold", y=0.98)

    axes[0, 0].plot(t0, p0_ref, "--", color="#222", lw=1.5, label="θ_ref")
    axes[0, 0].plot(t0, p0, color="#d62728", lw=1.8, label="FOC FF = 0%")
    axes[0, 0].plot(t1, p1, color="#2ca02c", lw=1.9, label="FOC FF = 100%")
    axes[0, 0].set_title("Đáp ứng Vị trí: FF = 0% vs FF = 100%")
    axes[0, 0].set_ylabel("Góc cơ (deg)")
    axes[0, 0].legend(loc="best")

    axes[0, 1].plot(t0, e0, color="#d62728", lw=1.7, label=f"FF=0% (Max={np.max(np.abs(e0)):.1f}°, RMS={np.sqrt(np.mean(e0**2)):.1f}°)")
    axes[0, 1].plot(t1, e1, color="#2ca02c", lw=1.9, label=f"FF=100% (Max={np.max(np.abs(e1)):.2f}°, RMS={np.sqrt(np.mean(e1**2)):.2f}°)")
    axes[0, 1].axhline(0.0, color="#333", lw=0.8)
    axes[0, 1].set_title("So sánh Sai số Vị trí e_θ")
    axes[0, 1].set_ylabel("e_θ (deg)")
    axes[0, 1].legend(loc="best")

    axes[1, 0].plot(t0, v0_ref, "--", color="#222", lw=1.5, label="ω_ref")
    axes[1, 0].plot(t0, v0, color="#d62728", lw=1.6, alpha=0.85, label="ω (FF = 0%)")
    axes[1, 0].plot(t1, v1, color="#2ca02c", lw=1.8, label="ω (FF = 100%)")
    axes[1, 0].set_title("Đáp ứng Vận tốc")
    axes[1, 0].set_xlabel("Thời gian (s)")
    axes[1, 0].set_ylabel("Tốc độ (RPM)")
    axes[1, 0].legend(loc="best")

    axes[1, 1].plot(t0, v0_ref - v0, color="#d62728", lw=1.5, alpha=0.85, label="e_ω (FF = 0%)")
    axes[1, 1].plot(t1, v1_ref - v1, color="#2ca02c", lw=1.7, label="e_ω (FF = 100%)")
    axes[1, 1].axhline(0.0, color="#333", lw=0.8)
    axes[1, 1].set_title("So sánh Sai số Vận tốc e_ω")
    axes[1, 1].set_xlabel("Thời gian (s)")
    axes[1, 1].set_ylabel("e_ω (RPM)")
    axes[1, 1].legend(loc="best")

    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.94))
    fig.savefig(PLOTS / out_name, dpi=180)
    plt.close(fig)


def plot_sixstep_all() -> None:
    trj = load_csv(RAW / "04_sixstep_trap_ff100_trj_100hz.csv")
    cap1k = load_csv(RAW / "04_sixstep_trap_ff100_cap_1000hz.csv")
    cap4k = load_csv(RAW / "04b_sixstep_cruise_cap_4000hz.csv")

    t = np.array([r["t_s"] for r in trj])
    pref = np.array([r["pos_ref_deg"] for r in trj])
    pact = np.array([r["pos_deg"] for r in trj])
    epos = pref - pact
    vref = np.array([r["vel_ref_rpm"] for r in trj])
    vact = np.array([r["vel_rpm"] for r in trj])
    evel = vref - vact

    # Full 0->360 deg revolution @ 1 kHz (512 ms) -> exact unwrapped mechanical angle & ALL 42 commutations!
    th_e_1k = np.array([r["theta_deg"] for r in cap1k])
    sec_1k = np.floor(th_e_1k / 60.0).astype(int) % 6 + 1
    # Unwrap electrical angle -> exact mechanical angle (deg) across the 1 kHz capture
    th_e_unw = np.degrees(np.unwrap(np.radians(th_e_1k)))
    th_m_1k = (th_e_unw - th_e_unw[0]) / 7.0
    m_360 = th_m_1k <= 360.5
    n_trans_1rev = int(np.sum(np.diff(sec_1k[m_360]) != 0))

    # Ultra-crisp 4 kHz cruise zoom (128 ms -> ~2.7 electrical cycles = ~16 commutations)
    tc4_ms = np.array([r["idx"] * 0.25 for r in cap4k])
    th4 = np.array([r["theta_deg"] for r in cap4k])
    sec4 = np.floor(th4 / 60.0).astype(int) % 6 + 1
    iu4 = np.array([r["iu_a"] for r in cap4k])
    iv4 = np.array([r["iv_a"] for r in cap4k])
    iw4 = np.array([r["iw_a"] for r in cap4k])
    st4 = np.array([decode_sixstep_phase_state(int(r["vd_mv"]), int(r["vq_mv"])) for r in cap4k])
    duty_avg = float(np.mean(st4[:, 3]))

    # ---- Plot A: Commutation 42 steps / 1 rev + Zoom 1 electrical cycle (6 steps) + 3-Channel PWM ----
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(12.2, 8.6), dpi=180)
    fig.suptitle(
        "6STEP-1 — Đồ thị Chuyển mạch Six-Step (A2212 7 PP = 42 lần/vòng, Đo thật COM23 @ 1 kHz & 4 kHz)",
        fontsize=11.3, fontweight="bold", y=0.985,
    )
    ax1.step(th_m_1k[m_360], sec_1k[m_360], where="post", color="#1f77b4", lw=1.4)
    ax1.set_xlim(0, 360)
    ax1.set_yticks([1, 2, 3, 4, 5, 6])
    ax1.set_xlabel("Góc cơ rotor θ_m (0° – 360°, trọn 1 vòng quay)")
    ax1.set_ylabel("Sector (1..6)")
    ax1.set_title(f"Toàn cảnh 1 vòng cơ 360° (@ 1 kHz FOC_CAP): 7 chu kỳ điện × 6 bước = {n_trans_1rev} lần chuyển mạch (lý thuyết = 42)")

    zm = tc4_ms <= 60.0
    ax2.step(tc4_ms[zm], sec4[zm], where="post", color="#9467bd", lw=2.0, label="Sector điện (1..6)")
    ax2.set_yticks([1, 2, 3, 4, 5, 6])
    ax2.set_ylabel("Sector (1..6)")
    ax2.set_title("Zoom ~1.25 Chu kỳ điện (0 – 60 ms @ 4 kHz): Rõ từng bước chuyển mạch 60° điện (8.57° cơ)")
    ax2.legend(loc="upper right")

    # Stacked 3-channel logic-analyzer view: U (+6), V (+3), W (0), each in [-1=LO, 0=HiZ, +1=HI-PWM]
    for ch_i, (offs, lbl, col) in enumerate(((6.0, "Pha U", "#1f77b4"), (3.0, "Pha V", "#ff7f0e"), (0.0, "Pha W", "#2ca02c"))):
        ax3.axhline(offs, color="#bbb", ls=":", lw=0.8)
        ax3.step(tc4_ms[zm], st4[zm, ch_i] + offs, where="post", color=col, lw=1.8, label=lbl)
    ax3.set_yticks([-1, 0, 1, 2, 3, 4, 5, 6, 7])
    ax3.set_yticklabels(["W:LO", "W:Z", "W:PWM", "V:LO", "V:Z", "V:PWM", "U:LO", "U:Z", "U:PWM"], fontsize=8.0)
    ax3.set_ylim(-1.6, 7.7)
    ax3.set_xlabel("Thời gian cửa sổ Scope 4 kHz (ms)")
    ax3.set_ylabel("Trạng thái cầu 3 pha")
    ax3.set_title(f"Tín hiệu Đóng cắt PWM 3 Pha U/V/W (HI-PWM duty TB ≈ {duty_avg:.1f}% @ 16 kHz / LO-ON / Hi-Z 60°)")
    ax3.legend(loc="upper right", ncol=3, framealpha=0.92)

    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.955))
    fig.savefig(PLOTS / "04_sixstep_commutation_42_and_pwm.png", dpi=180)
    plt.close(fig)

    # ---- Plot B: Six-Step 6-panel standard response ----
    fig, axes = plt.subplots(3, 2, figsize=(12.6, 8.8), dpi=180)
    fig.suptitle(
        "6STEP-2 — Quỹ đạo Hình thang Six-Step Cổ điển (Pos P → Speed PI → Duty, MT6701, Đo thật COM23)",
        fontsize=11.3, fontweight="bold", y=0.985,
    )
    axes[0, 0].plot(t, pref, "--", color="#333", lw=1.6, label="θ_ref")
    axes[0, 0].plot(t, pact, color="#1f77b4", lw=1.9, label="θ thực (Six-Step)")
    axes[0, 0].set_title("1. Đáp ứng Vị trí")
    axes[0, 0].set_ylabel("Góc cơ (deg)")
    axes[0, 0].legend(loc="best")

    axes[0, 1].plot(t, epos, color="#d62728", lw=1.7)
    axes[0, 1].axhline(0.0, color="#333", lw=0.8)
    axes[0, 1].set_title(f"2. Sai số Vị trí (RMS={np.sqrt(np.mean(epos**2)):.2f}°, Max={np.max(np.abs(epos)):.2f}°)")
    axes[0, 1].set_ylabel("e_θ (deg)")

    axes[1, 0].plot(t, vref, "--", color="#333", lw=1.6, label="ω_ref")
    axes[1, 0].plot(t, vact, color="#2ca02c", lw=1.8, label="ω thực (Six-Step)")
    axes[1, 0].set_title("3. Đáp ứng Vận tốc")
    axes[1, 0].set_ylabel("Tốc độ (RPM)")
    axes[1, 0].legend(loc="best")

    axes[1, 1].plot(t, evel, color="#ff7f0e", lw=1.6)
    axes[1, 1].axhline(0.0, color="#333", lw=0.8)
    axes[1, 1].set_title(f"4. Sai số Vận tốc (RMS={np.sqrt(np.mean(evel**2)):.1f} RPM)")
    axes[1, 1].set_ylabel("e_ω (RPM)")

    zm2 = tc4_ms <= 85.0
    for ch_i, (offs, lbl, col) in enumerate(((6.0, "U", "#1f77b4"), (3.0, "V", "#ff7f0e"), (0.0, "W", "#2ca02c"))):
        axes[2, 0].axhline(offs, color="#bbb", ls=":", lw=0.8)
        axes[2, 0].step(tc4_ms[zm2], st4[zm2, ch_i] + offs, where="post", color=col, lw=1.5, label=f"PWM {lbl}")
    axes[2, 0].set_yticks([-1, 0, 1, 2, 3, 4, 5, 6, 7])
    axes[2, 0].set_yticklabels(["W:LO", "W:Z", "W:HI", "V:LO", "V:Z", "V:HI", "U:LO", "U:Z", "U:HI"], fontsize=7.5)
    axes[2, 0].set_ylim(-1.6, 7.8)
    axes[2, 0].set_title(f"5. Tín hiệu PWM 3 Pha (Zoom 85 ms @ 4 kHz, Duty TB ≈ {duty_avg:.1f}%)")
    axes[2, 0].set_xlabel("Thời gian cửa sổ Scope (ms)")
    axes[2, 0].set_ylabel("Trạng thái cầu U/V/W")
    axes[2, 0].legend(loc="upper right", ncol=3, framealpha=0.92)

    axes[2, 1].plot(tc4_ms[zm2], iu4[zm2], color="#1f77b4", lw=1.4, label="Ia (U)")
    axes[2, 1].plot(tc4_ms[zm2], iv4[zm2], color="#ff7f0e", lw=1.4, label="Ib (V)")
    axes[2, 1].plot(tc4_ms[zm2], iw4[zm2], color="#2ca02c", lw=1.4, label="Ic (W)")
    axes[2, 1].set_title("6. Dòng điện 3 Pha Ia, Ib, Ic (Hình thang 120° @ 4 kHz)")
    axes[2, 1].set_xlabel("Thời gian cửa sổ Scope (ms)")
    axes[2, 1].set_ylabel("Dòng pha (A)")
    axes[2, 1].legend(loc="upper right", ncol=3)

    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.955))
    fig.savefig(PLOTS / "05_sixstep_trapezoid_6panels.png", dpi=180)
    plt.close(fig)


def plot_foc_vs_sixstep() -> None:
    rf = load_csv(RAW / "02b_foc_trap_ff100_trj_100hz.csv")
    rs = load_csv(RAW / "04_sixstep_trap_ff100_trj_100hz.csv")
    cf = load_csv(RAW / "02b_foc_trap_ff100_cap_2000hz.csv")
    cs = load_csv(RAW / "04b_sixstep_cruise_cap_4000hz.csv")

    tf = np.array([r["t_s"] for r in rf])
    ts = np.array([r["t_s"] for r in rs])
    ef = np.array([r["pos_ref_deg"] - r["pos_deg"] for r in rf])
    es = np.array([r["pos_ref_deg"] - r["pos_deg"] for r in rs])
    evf = np.array([r["vel_ref_rpm"] - r["vel_rpm"] for r in rf])
    evs = np.array([r["vel_ref_rpm"] - r["vel_rpm"] for r in rs])

    tcf = np.array([r["idx"] * 0.5 for r in cf])
    tcs = np.array([r["idx"] * 0.25 for r in cs])

    fig, axes = plt.subplots(2, 2, figsize=(12.4, 7.0), dpi=180)
    fig.suptitle(
        "SO SÁNH TRỰC TIẾP: FOC (SVPWM + FF=100% + LUT) vs Six-Step Cổ điển (Pos P → Speed PI → Duty) — Đo thật COM23",
        fontsize=10.9, fontweight="bold", y=0.98,
    )
    axes[0, 0].plot(ts, es, color="#ff7f0e", lw=1.7, label=f"Six-Step (RMS={np.sqrt(np.mean(es**2)):.2f}°)")
    axes[0, 0].plot(tf, ef, color="#1f77b4", lw=1.9, label=f"FOC (RMS={np.sqrt(np.mean(ef**2)):.2f}°)")
    axes[0, 0].axhline(0.0, color="#333", lw=0.8)
    axes[0, 0].set_title("Sai số Vị trí e_θ")
    axes[0, 0].set_ylabel("e_θ (deg)")
    axes[0, 0].legend(loc="best")

    axes[0, 1].plot(ts, evs, color="#ff7f0e", lw=1.6, alpha=0.85, label=f"Six-Step (RMS={np.sqrt(np.mean(evs**2)):.1f} RPM)")
    axes[0, 1].plot(tf, evf, color="#1f77b4", lw=1.8, label=f"FOC (RMS={np.sqrt(np.mean(evf**2)):.1f} RPM)")
    axes[0, 1].axhline(0.0, color="#333", lw=0.8)
    axes[0, 1].set_title("Sai số Vận tốc e_ω")
    axes[0, 1].set_ylabel("e_ω (RPM)")
    axes[0, 1].legend(loc="best")

    zf = tcf <= 90.0
    nf = int(np.sum(zf))
    axes[1, 0].plot(tcf[:nf], [r["iu_a"] for r in cf[:nf]], lw=1.6, label="Ia")
    axes[1, 0].plot(tcf[:nf], [r["iv_a"] for r in cf[:nf]], lw=1.6, label="Ib")
    axes[1, 0].plot(tcf[:nf], [r["iw_a"] for r in cf[:nf]], lw=1.6, label="Ic")
    axes[1, 0].set_title("Dòng 3 Pha FOC (Sóng Sin mượt, @ 2 kHz)")
    axes[1, 0].set_xlabel("Thời gian (ms)")
    axes[1, 0].set_ylabel("Dòng pha (A)")
    axes[1, 0].legend(loc="upper right", ncol=3)

    zs = tcs <= 90.0
    ns = int(np.sum(zs))
    axes[1, 1].plot(tcs[:ns], [r["iu_a"] for r in cs[:ns]], lw=1.4, label="Ia")
    axes[1, 1].plot(tcs[:ns], [r["iv_a"] for r in cs[:ns]], lw=1.4, label="Ib")
    axes[1, 1].plot(tcs[:ns], [r["iw_a"] for r in cs[:ns]], lw=1.4, label="Ic")
    axes[1, 1].set_title("Dòng 3 Pha Six-Step (Hình thang 120° + gai chuyển mạch, @ 4 kHz)")
    axes[1, 1].set_xlabel("Thời gian (ms)")
    axes[1, 1].set_ylabel("Dòng pha (A)")
    axes[1, 1].legend(loc="upper right", ncol=3)

    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.94))
    fig.savefig(PLOTS / "06_foc_vs_sixstep_head_to_head.png", dpi=180)
    plt.close(fig)


def plot_all() -> None:
    plot_id_square()
    plot_foc_6panel("02a_foc_trap_ff0", "FOC-2A — Quỹ đạo Hình thang KHÔNG Feed-Forward (FF = 0%, 0° → 360° → 0°, Đo thật COM23)", "02a_foc_trap_ff0_6panels.png")
    plot_foc_6panel("02b_foc_trap_ff100", "FOC-2B — Quỹ đạo Hình thang CÓ Feed-Forward (FF = 100%, 0° → 360° → 0°, Đo thật COM23)", "02b_foc_trap_ff100_6panels.png")
    plot_ff_comparison("02a_foc_trap_ff0", "02b_foc_trap_ff100", "FOC-2 A/B — Quỹ đạo Hình thang: FF = 0% vs FF = 100% (Đo thật COM23)", "02_foc_trap_ff0_vs_ff100.png")
    plot_foc_6panel("03a_foc_sin_ff0", "FOC-3A (Nâng cấp) — Quỹ đạo Hình Sin KHÔNG Feed-Forward (FF = 0%, 0.5 Hz, Đo thật COM23)", "03a_foc_sin_ff0_6panels.png")
    plot_foc_6panel("03b_foc_sin_ff100", "FOC-3B (Nâng cấp) — Quỹ đạo Hình Sin CÓ Feed-Forward (FF = 100%, 0.5 Hz, Đo thật COM23)", "03b_foc_sin_ff100_6panels.png")
    plot_ff_comparison("03a_foc_sin_ff0", "03b_foc_sin_ff100", "FOC-3 A/B (Nâng cấp) — Quỹ đạo Hình Sin 0.5 Hz: FF = 0% vs FF = 100% (Đo thật COM23)", "03_foc_sin_ff0_vs_ff100.png")
    plot_sixstep_all()
    plot_foc_vs_sixstep()
    print(f"ALL 9 REPORT PLOTS GENERATED IN: {PLOTS}")


if __name__ == "__main__":
    import sys
    if "--plot-only" in sys.argv:
        plot_all()
    else:
        run_capture_all()
        plot_all()
