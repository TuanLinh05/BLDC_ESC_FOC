"""Live COM23 full post-mod FOC verification (Open-Loop CW/CCW + FOC_IDENT + Sensorless Closed-Loop FOC_RPM)."""
import csv
import os
import sys
import time
import serial

sys.path.insert(0, r"d:\HK261\DTCSUD\BTL_02\Tools\esc_debug_gui")
from esc_gui import protocol as P

OUT_DIR = r"D:\HK261\DTCSUD\BTL_02\Data\2026-12-07_FOC_v3.1_PostMod_Test"
os.makedirs(OUT_DIR, exist_ok=True)
PORT = "COM23"


def send(ser: serial.Serial, frame: str):
    ser.write(frame.encode("ascii"))
    ser.flush()


def read_lines(ser: serial.Serial, duration_s: float, safety_abort: bool = False, keep_alive: bool = True):
    t0 = time.monotonic()
    last_ping = t0
    tels = []
    focs = []
    others = []
    aborted_reason = None
    while time.monotonic() - t0 < duration_s:
        now = time.monotonic()
        if keep_alive and (now - last_ping) >= 0.20:
            send(ser, P.build_ping())
            last_ping = now
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("ascii", errors="ignore").strip()
        if not line:
            continue
        tf = P.parse_telemetry(line)
        if tf is not None:
            tels.append((time.monotonic() - t0, tf))
            if safety_abort:
                if tf.fault_mask != 0:
                    aborted_reason = f"HW_FAULT:{P.decode_faults(tf.fault_mask)}"
                    break
                if tf.v_bus_mv < 10200:
                    aborted_reason = f"VBUS_SAG:{tf.v_bus_mv}mV"
                    break
                if max(abs(x) for x in tf.i_phase_ma) > 9000 or tf.i_total_ma > 7500:
                    aborted_reason = f"SPIKE:Itot={tf.i_total_ma},Iph={tf.i_phase_ma}"
                    break
            continue
        ff = P.parse_foc(line)
        if ff is not None:
            focs.append((time.monotonic() - t0, ff))
            continue
        payload = P.verify_frame(line)
        if payload is not None and payload != "PONG":
            others.append(payload)
        elif payload is None:
            others.append(f"RAW:{line}")
    return tels, focs, others, aborted_reason


def stop_and_clear(ser: serial.Serial):
    send(ser, P.build_stop())
    time.sleep(0.15)
    send(ser, P.build_clear())
    time.sleep(0.15)
    ser.reset_input_buffer()


def summarize(label: str, tels, focs, others, aborted, vbus_thresh=11750, itot_thresh=2000, iph_thresh=4000):
    print(f"\n=== {label} ===")
    print(f"Frames: TEL={len(tels)}, FOC={len(focs)}, aborted={aborted}")
    for o in others:
        print(f"  MSG: {o}")
    if not tels:
        print("  NO TELEMETRY!")
        return False, 0

    min_vbus = min(tf.v_bus_mv for _, tf in tels)
    max_vbus = max(tf.v_bus_mv for _, tf in tels)
    max_itot = max(tf.i_total_ma for _, tf in tels)
    min_itot = min(tf.i_total_ma for _, tf in tels)
    iu = [tf.i_phase_ma[0] for _, tf in tels]
    iv = [tf.i_phase_ma[1] for _, tf in tels]
    iw = [tf.i_phase_ma[2] for _, tf in tels]
    faults = sorted({tf.fault_mask for _, tf in tels if tf.fault_mask != 0})
    print(f"  Vbus: {min_vbus}..{max_vbus} mV | Itot: {min_itot}..{max_itot} mA | Faults: {[P.decode_faults(f) for f in faults]}")
    print(f"  I_U : {min(iu):+6d} .. {max(iu):+6d} mA")
    print(f"  I_V : {min(iv):+6d} .. {max(iv):+6d} mA")
    print(f"  I_W : {min(iw):+6d} .. {max(iw):+6d} mA")

    anomalies = []
    for ts, tf in tels:
        if tf.v_bus_mv < vbus_thresh or tf.i_total_ma > itot_thresh or max(abs(x) for x in tf.i_phase_ma) > iph_thresh or tf.fault_mask != 0:
            th_deg = float("nan")
            if focs:
                _, nearest_f = min(focs, key=lambda pair: abs(pair[0] - ts))
                th_deg = nearest_f.theta_deg
            anomalies.append((ts, th_deg, tf))

    print(f"  Anomalies (Vbus<{vbus_thresh} | Itot>{itot_thresh} | |Iph|>{iph_thresh} | Fault): {len(anomalies)}")
    for ts, th_deg, tf in anomalies[:12]:
        print(
            f"    t={ts:.3f}s th={th_deg:5.1f}deg Vbus={tf.v_bus_mv}mV Itot={tf.i_total_ma:+d}mA "
            f"Iph=({tf.i_phase_ma[0]:+d},{tf.i_phase_ma[1]:+d},{tf.i_phase_ma[2]:+d}) "
            f"Vph=({tf.v_phase_mv[0]},{tf.v_phase_mv[1]},{tf.v_phase_mv[2]}) flt=0x{tf.fault_mask:02X}"
        )
    if focs:
        rpms = [f.rpm for _, f in focs]
        ids = [f.id_ma for _, f in focs]
        iqs = [f.iq_ma for _, f in focs]
        states = sorted({P.FOC_STATE_NAMES.get(f.state, str(f.state)) for _, f in focs})
        locked_cnt = sum(1 for _, f in focs if f.obs_locked)
        print(f"  FOC : states={states} | locked={locked_cnt}/{len(focs)}")
        print(f"  FOC : rpm={min(rpms)}..{max(rpms)} (last5={[f.rpm for _, f in focs[-5:]]})")
        print(f"  FOC : Id={min(ids)}..{max(ids)} mA | Iq={min(iqs)}..{max(iqs)} mA | last Vd/Vq=({focs[-1][1].vd_mv},{focs[-1][1].vq_mv})mV")

    clean = (len(anomalies) == 0 and not faults and aborted is None)
    return clean, len(anomalies)


def save_csv(name: str, tels, focs):
    path = os.path.join(OUT_DIR, f"{name}.csv")
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow([
            "ts_s", "t_ms", "mode", "fault_hex", "fet_hex", "vbus_mv", "itot_ma",
            "iu_ma", "iv_ma", "iw_ma", "vu_mv", "vv_mv", "vw_mv",
            "foc_state", "obs_locked", "theta_deg", "rpm", "id_ma", "iq_ma", "iq_ref_ma", "vd_mv", "vq_mv",
        ])
        for ts, tf in tels:
            nf = min(focs, key=lambda p: abs(p[0] - ts))[1] if focs else None
            w.writerow([
                f"{ts:.4f}", tf.t_ms, tf.mode, f"0x{tf.fault_mask:02X}", f"0x{tf.fet_mask:02X}",
                tf.v_bus_mv, tf.i_total_ma, *tf.i_phase_ma, *tf.v_phase_mv,
                nf.state if nf else "", int(nf.obs_locked) if nf else "",
                f"{nf.theta_deg:.2f}" if nf else "", nf.rpm if nf else "",
                nf.id_ma if nf else "", nf.iq_ma if nf else "", nf.iq_ref_ma if nf else "",
                nf.vd_mv if nf else "", nf.vq_mv if nf else "",
            ])


def main():
    ser = serial.Serial(PORT, 115200, timeout=0.04)
    try:
        stop_and_clear(ser)
        send(ser, P.build_info())
        _, _, msgs, _ = read_lines(ser, 0.25, keep_alive=False)
        for m in msgs:
            print("INFO:", m)

        send(ser, P.build_cal_zero())
        _, _, msgs, _ = read_lines(ser, 0.45, keep_alive=False)
        for m in msgs:
            print("CAL:", m)

        send(ser, P.build_stream(20))
        time.sleep(0.1)
        ser.reset_input_buffer()

        # TEST 1A: FOC_OPEN 1000 mV, 1200 eRPM CW (1.0 s)
        send(ser, P.build_foc_open(1000, 1200, 0))
        tels, focs, msgs, ab = read_lines(ser, 1.00, safety_abort=True)
        stop_and_clear(ser)
        save_csv("open_1000mv_cw", tels, focs)
        ok1a, _ = summarize("TEST 1A: FOC_OPEN 1000mV 1200eRPM CW", tels, focs, msgs, ab)

        # TEST 1B: FOC_OPEN 1000 mV, 1200 eRPM CCW (1.0 s)
        send(ser, P.build_foc_open(1000, 1200, 1))
        tels, focs, msgs, ab = read_lines(ser, 1.00, safety_abort=True)
        stop_and_clear(ser)
        save_csv("open_1000mv_ccw", tels, focs)
        ok1b, _ = summarize("TEST 1B: FOC_OPEN 1000mV 1200eRPM CCW", tels, focs, msgs, ab)

        if not (ok1a and ok1b):
            print("\n>>> TEST 1 FAILED — STOPPING HERE FOR SAFETY <<<")
            return

        # TEST 2A & 2B: FOC_OPEN 1250 mV, 1500 eRPM CW & CCW (1.0 s each)
        send(ser, P.build_foc_open(1250, 1500, 0))
        tels, focs, msgs, ab = read_lines(ser, 1.00, safety_abort=True)
        stop_and_clear(ser)
        save_csv("open_1250mv_cw", tels, focs)
        ok2a, _ = summarize("TEST 2A: FOC_OPEN 1250mV 1500eRPM CW", tels, focs, msgs, ab, itot_thresh=2500, iph_thresh=4500)

        send(ser, P.build_foc_open(1250, 1500, 1))
        tels, focs, msgs, ab = read_lines(ser, 1.00, safety_abort=True)
        stop_and_clear(ser)
        save_csv("open_1250mv_ccw", tels, focs)
        ok2b, _ = summarize("TEST 2B: FOC_OPEN 1250mV 1500eRPM CCW", tels, focs, msgs, ab, itot_thresh=2500, iph_thresh=4500)

        # TEST 3: FOC_IDENT (2-point differential Rs: 0.8 A -> 1.8 A)
        send(ser, P.build_foc_ident())
        tels, focs, msgs, ab = read_lines(ser, 1.60, safety_abort=True)
        stop_and_clear(ser)
        save_csv("foc_ident", tels, focs)
        ok3, _ = summarize("TEST 3: FOC_IDENT (0.8A -> 1.8A)", tels, focs, msgs, ab, itot_thresh=2500, iph_thresh=3500)

        if not (ok2a and ok2b and ok3):
            print("\n>>> TEST 2/3 HAD ANOMALIES — STOPPING BEFORE CLOSED-LOOP FOC_RPM <<<")
            return

        print("\n>>> ALL OPEN-LOOP + IDENT TESTS 100% CLEAN! STARTING SENSORLESS CLOSED-LOOP FOC_RPM! <<<")
        time.sleep(0.3)

        # TEST 4A: Sensorless Closed-Loop FOC_RPM 1500 RPM CW (3.0 s)
        send(ser, P.build_foc_rpm(1500, 0, P.FOC_SENSOR_OBSERVER))
        tels, focs, msgs, ab = read_lines(ser, 3.00, safety_abort=True)
        stop_and_clear(ser)
        save_csv("foc_rpm_1500_cw", tels, focs)
        ok4a, _ = summarize("TEST 4A: FOC_RPM 1500 RPM CW (Ortega Observer)", tels, focs, msgs, ab, vbus_thresh=11500, itot_thresh=3500, iph_thresh=5000)

        if ok4a:
            time.sleep(0.5)
            # TEST 4B: Sensorless Closed-Loop FOC_RPM 2500 RPM CW (3.0 s)
            send(ser, P.build_foc_rpm(2500, 0, P.FOC_SENSOR_OBSERVER))
            tels, focs, msgs, ab = read_lines(ser, 3.00, safety_abort=True)
            stop_and_clear(ser)
            save_csv("foc_rpm_2500_cw", tels, focs)
            summarize("TEST 4B: FOC_RPM 2500 RPM CW (Ortega Observer)", tels, focs, msgs, ab, vbus_thresh=11500, itot_thresh=4000, iph_thresh=5500)

            time.sleep(0.5)
            # TEST 4C: Sensorless Closed-Loop FOC_RPM 1500 RPM CCW (3.0 s)
            send(ser, P.build_foc_rpm(1500, 1, P.FOC_SENSOR_OBSERVER))
            tels, focs, msgs, ab = read_lines(ser, 3.00, safety_abort=True)
            stop_and_clear(ser)
            save_csv("foc_rpm_1500_ccw", tels, focs)
            summarize("TEST 4C: FOC_RPM 1500 RPM CCW (Ortega Observer)", tels, focs, msgs, ab, vbus_thresh=11500, itot_thresh=3500, iph_thresh=5000)

    finally:
        try:
            send(ser, P.build_stop())
            send(ser, P.build_stream(50))
            time.sleep(0.1)
        except Exception:
            pass
        ser.close()
        print("\nCOM23 safely stopped and closed.")


if __name__ == "__main__":
    main()
