"""Live COM23 Sensorless Closed-Loop FOC (Ortega Flux Observer) test on post-mod PCB."""
import csv
import os
import sys
import time
import serial

sys.path.insert(0, r"d:\HK261\DTCSUD\BTL_02\Tools\esc_debug_gui")
from esc_gui import protocol as P

OUT_DIR = r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-07_FOC_v3.1_PostMod_Test"
PORT = "COM23"


def analyze_ident_csv():
    path = os.path.join(OUT_DIR, "foc_ident.csv")
    if not os.path.exists(path):
        return
    rows = list(csv.DictReader(open(path)))
    p1 = [r for r in rows if r["foc_state"] == "6" and 650 <= int(r["id_ma"] or 0) <= 950]
    p2 = [r for r in rows if r["foc_state"] == "6" and 1600 <= int(r["id_ma"] or 0) <= 2000]
    print("=== FOC_IDENT CSV ANALYSIS ===")
    if p1 and p2:
        id1 = sum(int(r["id_ma"]) for r in p1) / len(p1)
        vd1 = sum(int(r["vd_mv"]) for r in p1) / len(p1)
        id2 = sum(int(r["id_ma"]) for r in p2) / len(p2)
        vd2 = sum(int(r["vd_mv"]) for r in p2) / len(p2)
        rs_mohm = (vd2 - vd1) / (id2 - id1) * 1000.0
        v_dt_mv = vd1 - (rs_mohm / 1000.0) * id1
        print(f"  Low plateau ({len(p1)} pts): Id={id1:.1f} mA, Vd={vd1:.1f} mV")
        print(f"  High plateau ({len(p2)} pts): Id={id2:.1f} mA, Vd={vd2:.1f} mV")
        print(f"  Differential Rs = {rs_mohm:.1f} mOhm | Inverter V_dt intercept = {v_dt_mv:.1f} mV")
    else:
        for r in rows[::5]:
            print(f"  t={r['ts_s']} st={r['foc_state']} Id={r['id_ma']} Vd={r['vd_mv']}")


def send(ser: serial.Serial, frame: str):
    ser.write(frame.encode("ascii"))
    ser.flush()


def stop_and_clear(ser: serial.Serial):
    send(ser, P.build_stop())
    time.sleep(0.20)
    send(ser, P.build_clear())
    time.sleep(0.15)
    ser.reset_input_buffer()


def run_segment(ser: serial.Serial, duration_s: float, tels, focs, others, t_origin: float):
    t_end = time.monotonic() + duration_s
    last_ping = time.monotonic()
    aborted = None
    while time.monotonic() < t_end:
        now = time.monotonic()
        if now - last_ping >= 0.20:
            send(ser, P.build_ping())
            last_ping = now
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("ascii", errors="ignore").strip()
        if not line:
            continue
        ts = time.monotonic() - t_origin
        tf = P.parse_telemetry(line)
        if tf is not None:
            tels.append((ts, tf))
            if tf.fault_mask != 0:
                aborted = f"HW_FAULT:{P.decode_faults(tf.fault_mask)}"
                break
            if tf.v_bus_mv < 10200:
                aborted = f"VBUS_SAG:{tf.v_bus_mv}mV"
                break
            if max(abs(x) for x in tf.i_phase_ma) > 9500 or tf.i_total_ma > 7500:
                aborted = f"SPIKE:Itot={tf.i_total_ma},Iph={tf.i_phase_ma}"
                break
            continue
        ff = P.parse_foc(line)
        if ff is not None:
            focs.append((ts, ff))
            continue
        payload = P.verify_frame(line)
        if payload is not None and payload != "PONG" and payload != "OK,PING":
            others.append((ts, payload))
    return aborted


def save_csv(name: str, tels, focs):
    path = os.path.join(OUT_DIR, f"{name}.csv")
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow([
            "ts_s", "t_ms", "mode", "fault_hex", "vbus_mv", "itot_ma",
            "iu_ma", "iv_ma", "iw_ma", "foc_state", "obs_locked",
            "theta_deg", "rpm", "id_ma", "iq_ma", "iq_ref_ma", "vd_mv", "vq_mv",
        ])
        for ts, tf in tels:
            nf = min(focs, key=lambda p: abs(p[0] - ts))[1] if focs else None
            w.writerow([
                f"{ts:.4f}", tf.t_ms, tf.mode, f"0x{tf.fault_mask:02X}",
                tf.v_bus_mv, tf.i_total_ma, *tf.i_phase_ma,
                nf.state if nf else "", int(nf.obs_locked) if nf else "",
                f"{nf.theta_deg:.2f}" if nf else "", nf.rpm if nf else "",
                nf.id_ma if nf else "", nf.iq_ma if nf else "", nf.iq_ref_ma if nf else "",
                nf.vd_mv if nf else "", nf.vq_mv if nf else "",
            ])


def print_summary(label: str, tels, focs, others, aborted):
    print(f"\n=== {label} ===")
    print(f"Frames: TEL={len(tels)}, FOC={len(focs)}, aborted={aborted}")
    for ts, m in others:
        print(f"  [{ts:5.2f}s] MSG: {m}")
    if tels:
        min_v = min(tf.v_bus_mv for _, tf in tels)
        max_v = max(tf.v_bus_mv for _, tf in tels)
        max_it = max(tf.i_total_ma for _, tf in tels)
        max_ip = max(max(abs(x) for x in tf.i_phase_ma) for _, tf in tels)
        faults = sorted({tf.fault_mask for _, tf in tels if tf.fault_mask != 0})
        print(f"  Vbus={min_v}..{max_v} mV | max Itot={max_it} mA | max |Iph|={max_ip} mA | Faults={[P.decode_faults(f) for f in faults]}")
    if focs:
        # Print state transition timeline
        prev_st = -1
        for ts, ff in focs:
            if ff.state != prev_st:
                print(f"  [{ts:5.2f}s] -> STATE={P.FOC_STATE_NAMES.get(ff.state, ff.state)} locked={ff.obs_locked} rpm={ff.rpm} Id={ff.id_ma} Iq={ff.iq_ma} IqRef={ff.iq_ref_ma} Vd={ff.vd_mv} Vq={ff.vq_mv}")
                prev_st = ff.state
        # Print periodic snapshots every 0.5s
        next_t = 0.5
        for ts, ff in focs:
            if ts >= next_t:
                print(f"  [{ts:5.2f}s] st={ff.state} lck={int(ff.obs_locked)} rpm={ff.rpm:+5d} Id={ff.id_ma:+5d} Iq={ff.iq_ma:+5d}/{ff.iq_ref_ma:+5d} Vd={ff.vd_mv:+5d} Vq={ff.vq_mv:+5d}")
                next_t += 0.5
        closed = [ff for _, ff in focs if ff.state == P.FOC_STATE_CLOSED_RPM]
        if closed:
            tail = closed[-min(25, len(closed)):]
            avg_rpm = sum(f.rpm for f in tail) / len(tail)
            avg_id = sum(f.id_ma for f in tail) / len(tail)
            avg_iq = sum(f.iq_ma for f in tail) / len(tail)
            print(f"  CLOSED_RPM ({len(closed)} frames): steady avg rpm={avg_rpm:.1f}, Id={avg_id:+.1f} mA, Iq={avg_iq:+.1f} mA")
        return (aborted is None) and (len(closed) > 10)
    return False


def main():
    analyze_ident_csv()
    ser = serial.Serial(PORT, 115200, timeout=0.04)
    try:
        stop_and_clear(ser)
        send(ser, P.build_cal_zero())
        time.sleep(0.45)
        ser.reset_input_buffer()
        send(ser, P.build_stream(20))
        time.sleep(0.1)
        ser.reset_input_buffer()

        # TEST 1: FOC_RPM 1500 RPM CW (3.5 s) -> then live step 2500 -> 3500 -> 2000 RPM!
        tels, focs, others = [], [], []
        t0 = time.monotonic()
        send(ser, P.build_foc_rpm(1500, 0, P.FOC_SENSOR_OBSERVER))
        ab = run_segment(ser, 3.5, tels, focs, others, t0)
        if ab is None and any(f.state == P.FOC_STATE_CLOSED_RPM for _, f in focs[-10:]):
            print("  >>> 1500 RPM LOCKED! Stepping to 2500 RPM...")
            send(ser, P.build_foc_rpm(2500, 0, P.FOC_SENSOR_OBSERVER))
            ab = run_segment(ser, 2.5, tels, focs, others, t0)
        if ab is None and any(f.state == P.FOC_STATE_CLOSED_RPM for _, f in focs[-10:]):
            print("  >>> 2500 RPM LOCKED! Stepping to 3500 RPM...")
            send(ser, P.build_foc_rpm(3500, 0, P.FOC_SENSOR_OBSERVER))
            ab = run_segment(ser, 2.5, tels, focs, others, t0)
        if ab is None and any(f.state == P.FOC_STATE_CLOSED_RPM for _, f in focs[-10:]):
            print("  >>> 3500 RPM LOCKED! Stepping down to 2000 RPM...")
            send(ser, P.build_foc_rpm(2000, 0, P.FOC_SENSOR_OBSERVER))
            ab = run_segment(ser, 2.0, tels, focs, others, t0)
        stop_and_clear(ser)
        save_csv("foc_rpm_cw_steps", tels, focs)
        ok_cw = print_summary("TEST 1: FOC_RPM CW (1500 -> 2500 -> 3500 -> 2000 RPM)", tels, focs, others, ab)

        # Let rotor coast to stop
        time.sleep(1.5)

        # TEST 2: FOC_RPM 2000 RPM CCW (3.5 s)
        tels2, focs2, others2 = [], [], []
        t0 = time.monotonic()
        send(ser, P.build_foc_rpm(2000, 1, P.FOC_SENSOR_OBSERVER))
        ab2 = run_segment(ser, 3.5, tels2, focs2, others2, t0)
        stop_and_clear(ser)
        save_csv("foc_rpm_ccw_2000", tels2, focs2)
        ok_ccw = print_summary("TEST 2: FOC_RPM CCW (2000 RPM)", tels2, focs2, others2, ab2)

        print(f"\nSUMMARY: CW_CLOSED_OK={ok_cw} | CCW_CLOSED_OK={ok_ccw}")
    finally:
        try:
            send(ser, P.build_stop())
            send(ser, P.build_stream(50))
            time.sleep(0.1)
        except Exception:
            pass
        ser.close()
        print("COM23 safely stopped and closed.")


if __name__ == "__main__":
    main()
