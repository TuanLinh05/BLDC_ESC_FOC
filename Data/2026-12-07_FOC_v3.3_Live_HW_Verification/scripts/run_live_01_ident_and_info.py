"""Live HW Test 1: Connect COM23, verify v3.3.0-foc-f401, CAL_ZERO, Auto-ID v2 (Rs/DT/Ls + Flux)."""
from __future__ import annotations

import statistics
import time

from live_daq import LiveDaq, P, SafetyLimits, save_experiment


def main() -> None:
    tel_rows: list[dict] = []
    foc_rows: list[dict] = []
    msgs: list[tuple[float, str]] = []
    summary: dict = {"timestamp": time.strftime("%Y-%m-%dT%H:%M:%S")}

    with LiveDaq() as daq:
        summary["port"] = daq.port
        print(f"Connected to {daq.port}")

        info = daq.cmd_wait_reply(P.build_info(), 0.4)
        print("INFO:", info)
        summary["info"] = info

        id_def = daq.cmd_wait_reply(P.build_foc_get_id(), 0.3)
        print("FOC_GET_ID (default):", id_def)
        summary["id_default"] = id_def

        # Safe hardware limits matching v3.2 live benchmarks
        lim_r = daq.cmd_wait_reply(P.build_limit(10000, 9000, 15500, 600), 0.3)
        print("LIMIT:", lim_r)

        cal_r = daq.cmd_wait_reply(P.build_cal_zero(), 0.7)
        print("CAL_ZERO:", cal_r)
        summary["cal_zero"] = cal_r

        daq.cmd_wait_reply(P.build_stream(20), 0.25)  # 50 Hz telemetry
        t0 = time.monotonic()

        # 1. Idle sensor baseline (0.8 s)
        ab_idle = daq.record_segment(0.8, "idle", t0, tel_rows, foc_rows, msgs, SafetyLimits())
        idle_t = [r for r in tel_rows if r["phase"] == "idle"]
        summary["idle"] = {
            "aborted": ab_idle,
            "samples": len(idle_t),
            "vbus_mean_mv": round(statistics.mean(r["vbus_mv"] for r in idle_t), 1) if idle_t else 0,
            "itot_mean_ma": round(statistics.mean(r["itot_ma"] for r in idle_t), 1) if idle_t else 0,
            "iu_stdev_ma": round(statistics.stdev(r["iu_ma"] for r in idle_t), 1) if len(idle_t) > 2 else 0,
            "iv_stdev_ma": round(statistics.stdev(r["iv_ma"] for r in idle_t), 1) if len(idle_t) > 2 else 0,
            "iw_stdev_ma": round(statistics.stdev(r["iw_ma"] for r in idle_t), 1) if len(idle_t) > 2 else 0,
        }
        print("IDLE:", summary["idle"])

        # 2. Static Auto-ID: Rs + obs_dt_frac + 2 kHz DFT Ls (~0.64 s)
        id_cmd = daq.cmd_wait_reply(P.build_foc_ident(), 0.15)
        print("FOC_IDENT cmd:", id_cmd)
        ab_id = daq.record_segment(1.2, "ident_rs_ls", t0, tel_rows, foc_rows, msgs, SafetyLimits(), stop_when_idle_after_s=0.45)
        time.sleep(0.15)
        id_after_rs = daq.cmd_wait_reply(P.build_foc_get_id(), 0.35)
        print("FOC_GET_ID (after FOC_IDENT):", id_after_rs, "aborted:", ab_id)
        summary["ident_rs_ls"] = {"cmd": id_cmd, "aborted": ab_id, "foc_id": id_after_rs}

        # Check live FOC_CFG busy protection? Already IDLE here. Now run dynamic FOC_IDENT_FLUX (~1.55 s)
        if not ab_id:
            daq.stop_and_clear()
            daq.cmd_wait_reply(P.build_stream(20), 0.2)
            fl_cmd = daq.cmd_wait_reply(P.build_foc_ident_flux(), 0.15)
            print("FOC_IDENT_FLUX cmd:", fl_cmd)
            ab_fl = daq.record_segment(2.2, "ident_flux", t0, tel_rows, foc_rows, msgs, SafetyLimits(), stop_when_idle_after_s=0.8)
            time.sleep(0.15)
            id_after_fl = daq.cmd_wait_reply(P.build_foc_get_id(), 0.35)
            print("FOC_GET_ID (after FOC_IDENT_FLUX):", id_after_fl, "aborted:", ab_fl)
            summary["ident_flux"] = {"cmd": fl_cmd, "aborted": ab_fl, "foc_id": id_after_fl}

        summary["msgs"] = msgs
        out = save_experiment("01_info_cal_auto_ident", tel_rows, foc_rows, summary)
        print(f"Saved -> {out}")


if __name__ == "__main__":
    main()
