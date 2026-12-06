"""Experiment 01: Passive board INFO, safety LIMIT setup, CAL_ZERO, and 50 Hz idle noise floor."""
from __future__ import annotations

from datetime import datetime
from pathlib import Path
import statistics
import time

from esc_daq import (
    EscSession,
    build_cal_zero,
    build_clear,
    build_info,
    build_limit,
    build_stream,
    write_json,
)

DATA_ROOT = Path(r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-06_A2212_1000KV_Sensorless_v2.4")
OUT_DIR = DATA_ROOT / "01_idle_info_cal_zero"


def main() -> None:
    with EscSession("COM23") as esc:
        ok, tag, info_extra = esc.send_cmd(build_info(), "INFO")
        print(f"[INFO] ok={ok} tag={tag} extra={info_extra}")

        # Clear any stale fault while motor is stopped
        ok_c, tag_c, extra_c = esc.send_cmd(build_clear(), "CLEAR")
        print(f"[CLEAR] ok={ok_c} tag={tag_c} extra={extra_c}")

        # Set conservative safety limits for unregulated 12V adapter (max duty 40.0%, vmin 9.5V, imax 10A)
        ok_l, tag_l, extra_l = esc.send_cmd(build_limit(10000, 9500, 15000, 400), "LIMIT")
        print(f"[LIMIT] ok={ok_l} tag={tag_l} extra={extra_l}")

        # Switch telemetry to 50 Hz (20 ms) for high-resolution DAQ
        ok_s, tag_s, extra_s = esc.send_cmd(build_stream(20), "STREAM")
        print(f"[STREAM,20] ok={ok_s} tag={tag_s} extra={extra_s}")

        # Run CAL_ZERO and wait for CAL_DONE
        ok_z, tag_z, extra_z = esc.send_cmd(build_cal_zero(), "CAL_START")
        print(f"[CAL_ZERO] ok={ok_z} tag={tag_z} extra={extra_z}")
        cal_done = None
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.0:
            esc.pump(0.05, record=False)
            for _, r_ok, r_tag, r_ext in reversed(esc.responses):
                if r_tag == "CAL_DONE":
                    cal_done = r_ext
                    break
            if cal_done is not None:
                break
        print(f"[CAL_DONE] {cal_done}")

        ok2, _, info_after = esc.send_cmd(build_info(), "INFO")
        print(f"[INFO after CAL] ok={ok2} extra={info_after}")

        # Capture 3.0 s of 50 Hz idle sensor baseline
        esc.clear_buffers()
        esc.pump(3.0, record=True, phase_tag="idle_baseline")
        esc.save_csvs(OUT_DIR)

        vbus = [r["vbus_mv"] for r in esc.tel_rows]
        vdda = [r["vdda_mv"] for r in esc.tel_rows]
        itot = [r["itot_ma"] for r in esc.tel_rows]
        iu = [r["iu_ma"] for r in esc.tel_rows]
        iv = [r["iv_ma"] for r in esc.tel_rows]
        iw = [r["iw_ma"] for r in esc.tel_rows]
        summary = {
            "timestamp": datetime.now().isoformat(timespec="seconds"),
            "port": "COM23",
            "power_supply": "12V adapter (unregulated / no current limit)",
            "fw_info_before": info_extra,
            "fw_info_after_cal": info_after,
            "cal_done_mv": cal_done,
            "limits_applied": {"imax_ma": 10000, "vmin_mv": 9500, "vmax_mv": 15000, "max_duty_pm": 400},
            "stream_period_ms": 20,
            "n_tel_frames": len(esc.tel_rows),
            "n_sl_frames": len(esc.sl_rows),
            "idle_stats": {
                "vbus_mean_mv": round(statistics.mean(vbus), 1),
                "vbus_stdev_mv": round(statistics.stdev(vbus), 1) if len(vbus) > 1 else 0.0,
                "vdda_mean_mv": round(statistics.mean(vdda), 1),
                "itot_mean_ma": round(statistics.mean(itot), 1),
                "itot_stdev_ma": round(statistics.stdev(itot), 1) if len(itot) > 1 else 0.0,
                "iu_stdev_ma": round(statistics.stdev(iu), 1) if len(iu) > 1 else 0.0,
                "iv_stdev_ma": round(statistics.stdev(iv), 1) if len(iv) > 1 else 0.0,
                "iw_stdev_ma": round(statistics.stdev(iw), 1) if len(iw) > 1 else 0.0,
                "zcd_unique": sorted({r["zcd_hex"] for r in esc.tel_rows}),
            },
        }
        write_json(OUT_DIR / "summary.json", summary)
        print("[SUMMARY]", summary["idle_stats"])


if __name__ == "__main__":
    main()
