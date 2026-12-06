"""Extract exact motor flux linkage psi_f (uWb) from live IF_RAMP CW & CCW logs!"""
import csv
import math
import os

OUT_DIR = r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-07_FOC_v3.1_PostMod_Test"
PP = 7
RS = 0.1244
V_DT = 0.816  # Measured from FOC_IDENT intercept @ 16 kHz / 3000 ns

for fn in ("foc_rpm_cw_steps.csv", "foc_rpm_ccw_2000.csv"):
    rows = [r for r in csv.DictReader(open(os.path.join(OUT_DIR, fn))) if r["foc_state"] == "3"]
    print(f"\n=== {fn} IF_RAMP ({len(rows)} rows) ===")
    pts = []
    for r in rows:
        rpm = int(r["rpm"])
        if abs(rpm) < 250:
            continue
        we = rpm * 2.0 * math.pi * PP / 60.0
        id_a = int(r["id_ma"]) / 1000.0
        iq_a = int(r["iq_ma"]) / 1000.0
        vd = int(r["vd_mv"]) / 1000.0
        vq = int(r["vq_mv"]) / 1000.0
        # Subtract Rs*I and V_dt along current direction!
        imag = math.hypot(id_a, iq_a)
        vdt_d = V_DT * (id_a / imag) if imag > 0.3 else 0.0
        vdt_q = V_DT * (iq_a / imag) if imag > 0.3 else 0.0
        ed = vd - RS * id_a - vdt_d
        eq = vq - RS * iq_a - vdt_q
        emag = math.hypot(ed, eq)
        psi_uwb = (emag / abs(we)) * 1e6
        pts.append((abs(we), emag, psi_uwb, rpm, vd, vq, ed, eq))
        if len(pts) % 3 == 1:
            print(f"  rpm={rpm:+5d} we={we:+6.1f} Vd={vd*1e3:+6.0f} Vq={vq*1e3:+6.0f} -> Ed={ed*1e3:+6.0f} Eq={eq*1e3:+6.0f} |E|={emag*1e3:5.0f}mV -> psi_f={psi_uwb:6.0f} uWb")
    # Linear regression |E| = psi_f * |we| + c on steady part (|rpm| > 450)
    hi = [p for p in pts if abs(p[3]) > 450]
    if len(hi) >= 3:
        xs = [p[0] for p in hi]; ys = [p[1] for p in hi]
        mx = sum(xs)/len(xs); my = sum(ys)/len(ys)
        slope = sum((x-mx)*(y-my) for x,y in zip(xs,ys)) / sum((x-mx)**2 for x in xs)
        inter = my - slope * mx
        avg_psi = sum(p[2] for p in hi) / len(hi)
        print(f"  --> Linear fit (|rpm|>450, n={len(hi)}): slope psi_f = {slope*1e6:.1f} uWb, intercept = {inter*1e3:+.1f} mV | mean |E|/|we| = {avg_psi:.1f} uWb")
