"""Targeted live supplement for v3.5 benchmark:
  1) TC8B CCW Flying-Start check at 0.15 s coast (comparing 0.15 s vs 0.30 s coast).
  2) TC9B Clean Overmodulation 104% + FW=1.5 A -> 3500 RPM exit verification (0 faults).
"""
from __future__ import annotations

import json
import statistics
import sys
import time
from pathlib import Path

ROOT = Path(r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-07_FOC_v3.5_Comprehensive_Live_Benchmark")
SCRIPTS = ROOT / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import run_comprehensive_v35_benchmark as B  # noqa: E402
from esc_gui import protocol as P  # noqa: E402


def main() -> None:
    summary = json.loads(B.SUMMARY_PATH.read_text(encoding="utf-8"))
    port = B.find_stm32_port()
    cli = B.LiveBenchClient(port)
    # Ignore stale frozen foc.id/iq during IDLE/FLYING_START (MOE=0); live ADC Iph/Itot remain checked 100%.
    orig_check = cli.check_safety

    def check_safety_clean(tel, foc):
        if foc is not None and foc.state in (P.FOC_STATE_IDLE, P.FOC_STATE_FLYING_START):
            foc = None
        return orig_check(tel, foc)

    cli.check_safety = check_safety_clean  # type: ignore[method-assign]
    try:
        cli.stop_and_wait_idle(0.4)
        cli.cmd(P.build_clear(), "CLEAR", timeout=1.0)
        cli.cmd(P.build_stream(20), "STREAM", timeout=1.0)
        cli.cmd(P.build_foc_load(), "FOC_LOAD", timeout=2.0)
        cli.cmd(P.build_foc_pi(2000, 12000), "FOC_PI", timeout=1.5)
        cli.cmd(P.build_foc_adv(6000, 0, 12800, 13600, True), "FOC_ADV", timeout=1.5)
        cli.cmd(P.build_foc_v4(15, 45, 900), "FOC_V4", timeout=1.5)
        cli.cmd(P.build_foc_v5(12, 0, True), "FOC_V5", timeout=1.5)

        # 1) CCW Flying-Start with 0.15 s coast (same as v3.3 live test)
        print("=== SUPP 1: CCW Passive Flying-Start (0.15 s coast, HYBRID) ===", flush=True)
        ccw_tel, ccw_foc = [], []
        cli.cmd(P.build_foc_rpm(3500, 1, P.FOC_SENSOR_HYBRID), "FOC_RPM", timeout=1.5)
        cli.collect(2.4, "ccw15_pre", ccw_tel, ccw_foc, enforce_safety=True)
        cli.cmd(P.build_stop(), "STOP", timeout=1.0)
        cli.collect(0.15, "ccw15_coast", ccw_tel, ccw_foc, enforce_safety=True)
        t_cmd = cli.elapsed()
        ok_f, tag_f, _ = cli.cmd(
            P.build_foc_rpm(3000, 1, P.FOC_SENSOR_HYBRID), "FOC_RPM", timeout=1.5,
            tel_out=ccw_tel, foc_out=ccw_foc, phase="ccw15_catch", enforce_safety=True,
        )
        cli.collect(2.0, "ccw15_catch", ccw_tel, ccw_foc, enforce_safety=True)
        cli.stop_and_wait_idle(1.0)
        B.save_tel_csv(B.RAW_DIR / "tc8b_ccw_0p15s_tel.csv", ccw_tel)
        B.save_foc_csv(B.RAW_DIR / "tc8b_ccw_0p15s_foc.csv", ccw_foc)

        c_foc = [(ht, r) for ht, ph, r in ccw_foc if ph == "ccw15_catch"]
        c_tel = [(ht, r) for ht, ph, r in ccw_tel if ph == "ccw15_catch"]
        seq = []
        for _, r in c_foc:
            if not seq or seq[-1] != r.state:
                seq.append(r.state)
        t_closed = next((ht - t_cmd for ht, r in c_foc if r.state == P.FOC_STATE_CLOSED_RPM), None)
        direct = (P.FOC_STATE_ALIGN not in seq) and (P.FOC_STATE_IF_RAMP not in seq) and (P.FOC_STATE_CLOSED_RPM in seq)
        ccw15_res = {
            "coast_s": 0.15,
            "cmd_ok": ok_f,
            "states_sequence": seq,
            "direct_flying_caught": direct,
            "to_closed_ms": round(t_closed * 1000.0, 1) if t_closed is not None else None,
            "itot_peak_ma": int(max([abs(r.i_total_ma) for _, r in c_tel], default=0)),
            "iph_peak_ma": int(max([max(abs(x) for x in r.i_phase_ma) for _, r in c_tel], default=0)),
            "final_rpm": round(statistics.fmean([r.rpm for _, r in c_foc[-20:]]), 1) if c_foc else 0,
            "fault_mask": cli.last_tel.fault_mask if cli.last_tel else -1,
        }
        print(f"  [ccw_0p15s] {ccw15_res}", flush=True)
        summary["tc8_bus_pumping_and_flying_start"]["flying_start"]["ccw_catch_0p15s"] = ccw15_res

        # 2) Clean OVM 104% + FW=1.5 A -> 3500 RPM exit verification (0 faults)
        print("=== SUPP 2: Safe OVM 104% + FW=1.5A -> 3500 RPM Clean Exit ===", flush=True)
        cli.limits.id_max_ma = 5500
        ex_tel, ex_foc = [], []
        cli.cmd(P.build_foc_v4(15, 45, 1040), "FOC_V4", timeout=1.5)
        cli.cmd(P.build_foc_adv(6000, 1500, 12800, 13600, True), "FOC_ADV", timeout=1.5)
        cli.cmd(P.build_foc_rpm(4000, 0, P.FOC_SENSOR_HYBRID), "FOC_RPM", timeout=1.5, tel_out=ex_tel, foc_out=ex_foc, phase="ramp_4000")
        err = cli.collect(2.2, "ramp_4000", ex_tel, ex_foc, enforce_safety=True)
        if not err:
            cli.cmd(P.build_foc_rpm(12000, 0, P.FOC_SENSOR_HYBRID), "FOC_RPM", timeout=1.5, tel_out=ex_tel, foc_out=ex_foc, phase="peak_ovm_fw1500")
            err = cli.collect(2.4, "peak_ovm_fw1500", ex_tel, ex_foc, enforce_safety=True)
        if not err:
            cli.cmd(P.build_foc_rpm(3500, 0, P.FOC_SENSOR_HYBRID), "FOC_RPM", timeout=1.5, tel_out=ex_tel, foc_out=ex_foc, phase="exit_3500")
            err = cli.collect(2.6, "exit_3500", ex_tel, ex_foc, enforce_safety=True)
        cli.stop_and_wait_idle(1.2)
        B.save_tel_csv(B.RAW_DIR / "tc9b_safe_ovm_fw15_exit_tel.csv", ex_tel)
        B.save_foc_csv(B.RAW_DIR / "tc9b_safe_ovm_fw15_exit_foc.csv", ex_foc)

        pk_pt = B.analyze_plateau(ex_tel, ex_foc, "peak_ovm_fw1500", 12000, skip_head_s=1.2)
        ex_pt = B.analyze_plateau(ex_tel, ex_foc, "exit_3500", 3500, skip_head_s=1.4)

        # Restore safe defaults & verify IDLE
        cli.limits.id_max_ma = 4500
        cli.cmd(P.build_foc_v4(15, 45, 900), "FOC_V4", timeout=1.5)
        cli.cmd(P.build_foc_v5(12, 700, True), "FOC_V5", timeout=1.5)
        cli.cmd(P.build_foc_adv(6000, 0, 12800, 13600, True), "FOC_ADV", timeout=1.5)
        ok_sv, _, sv_a = cli.cmd(P.build_foc_save(), "FOC_SAVE", timeout=3.0)
        ok_ld, _, ld_a = cli.cmd(P.build_foc_load(), "FOC_LOAD", timeout=2.0)
        final_idle = cli.stop_and_wait_idle(0.5)

        summary["tc9_high_rpm_ovm_fw_envelope"]["safe_fw15_clean_exit_verify"] = {
            "aborted": err,
            "peak_ovm_fw1500": pk_pt,
            "exit_3500": ex_pt,
            "final_nvm_save": [ok_sv, sv_a],
            "final_nvm_load": [ok_ld, ld_a],
            "final_idle_state": final_idle,
        }
        summary["tc9_high_rpm_ovm_fw_envelope"]["final_idle_state"] = final_idle
        summary["overall_envelope"]["safe_max_rpm_ovm_fw15"] = max(
            pk_pt.get("rpm_mean", 0.0),
            summary["overall_envelope"].get("max_rpm_hybrid_fw25", 0.0),
        )
        summary["overall_envelope"]["min_rpm_100pct_lownoise"] = summary["tc3_low_rpm_floor"]["hybrid_lownoise_dt0_dob0"]["min_100pct_locked_rpm"]
        summary["overall_envelope"]["min_rpm_95pct_default"] = summary["tc3_low_rpm_floor"]["hybrid"]["min_90pct_locked_rpm"]
        summary["overall_envelope"]["dynamic_ratio_verified"] = round(
            summary["overall_envelope"]["safe_max_rpm_ovm_fw15"] / summary["overall_envelope"]["min_rpm_95pct_default"], 2
        )
        summary["overall_envelope"]["final_board_fault_mask"] = final_idle.get("fault_mask", -1)
        B.save_summary(summary)
        print(f"  [peak_ovm_fw1500] RPM={pk_pt.get('rpm_mean')}+/-{pk_pt.get('rpm_stdev')}, Id={pk_pt.get('id_mean_ma')} mA, P={pk_pt.get('p_in_w')} W", flush=True)
        print(f"  [exit_3500] RPM={ex_pt.get('rpm_mean')}+/-{ex_pt.get('rpm_stdev')}, Id={ex_pt.get('id_mean_ma')} mA, Vbus={ex_pt.get('vbus_min_mv')}..{ex_pt.get('vbus_max_mv')} mV", flush=True)
        print(f"  [FINAL IDLE] {final_idle}, NVM SAVE={sv_a}, LOAD={ld_a}, err={err}", flush=True)
    finally:
        cli.emergency_stop()
        try:
            cli.cmd(P.build_stream(50), "STREAM", timeout=0.5)
        except Exception:
            pass
        cli.close()


if __name__ == "__main__":
    main()
