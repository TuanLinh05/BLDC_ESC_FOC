"""Analyze closed-loop FOC CSV telemetry (steady state, angle rate, phase current, voltage budget)."""
import csv
import math
import os

OUT_DIR = r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-07_FOC_v3.1_PostMod_Test"

for fn in ("foc_rpm_cw_steps.csv", "foc_rpm_ccw_2000.csv"):
    path = os.path.join(OUT_DIR, fn)
    rows = list(csv.DictReader(open(path)))
    print(f"\n================ {fn} ({len(rows)} rows) ================")
    # Look at theta_deg progression during CLOSED_RPM (state 5) around t=2.0..3.0s and t=5.0..6.0s
    for t_lo, t_hi in [(0.8, 1.5), (2.5, 3.0), (5.0, 5.5), (7.5, 8.0)]:
        seg = [r for r in rows if t_lo <= float(r["ts_s"]) <= t_hi]
        if not seg:
            continue
        rpms = [int(r["rpm"]) for r in seg]
        vds = [int(r["vd_mv"]) for r in seg]
        vqs = [int(r["vq_mv"]) for r in seg]
        ids = [int(r["id_ma"]) for r in seg]
        iqs = [int(r["iq_ma"]) for r in seg]
        itots = [int(r["itot_ma"]) for r in seg]
        imags = [math.hypot(int(r["id_ma"]), int(r["iq_ma"])) for r in seg]
        vmags = [math.hypot(int(r["vd_mv"]), int(r["vq_mv"])) for r in seg]
        # Compute electrical frequency directly from unwrapped theta_deg
        dths = []
        for a, b in zip(seg, seg[1:]):
            dt = float(b["ts_s"]) - float(a["ts_s"])
            if dt <= 0:
                continue
            dth = float(b["theta_deg"]) - float(a["theta_deg"])
            # Note: at 1300 RPM (9100 eRPM = 151.7 Hz), 20ms step = 3.03 rev = 1092 deg -> aliased!
            dths.append((dt, dth))
        print(
            f"  t={t_lo:.1f}..{t_hi:.1f}s (n={len(seg)}): st={seg[-1]['foc_state']} "
            f"rpm={sum(rpms)/len(rpms):+6.1f} [{min(rpms)}..{max(rpms)}] | "
            f"Id={sum(ids)/len(ids):+6.0f} Iq={sum(iqs)/len(iqs):+6.0f} |I|={sum(imags)/len(imags):.0f}mA | "
            f"Vd={sum(vds)/len(vds):+5.0f} Vq={sum(vqs)/len(vqs):+5.0f} |V|={sum(vmags)/len(vmags):.0f}mV | "
            f"Itot={sum(itots)/len(itots):.0f}mA"
        )
    # Also inspect raw transitions around handoff t=0.8..1.8s
    print("  --- Handoff detail (t=0.75..1.60s) ---")
    for r in rows:
        t = float(r["ts_s"])
        if 0.75 <= t <= 1.60:
            print(
                f"    t={t:5.2f}s st={r['foc_state']} lck={r['obs_locked']} rpm={int(r['rpm']):+5d} "
                f"Id={int(r['id_ma']):+5d} Iq={int(r['iq_ma']):+5d}/{int(r['iq_ref_ma']):+5d} "
                f"Vd={int(r['vd_mv']):+5d} Vq={int(r['vq_mv']):+5d} Itot={int(r['itot_ma']):+4d}"
            )
