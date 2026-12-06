"""Safe 3-second post-mod dead-time knee sweep at 16 kHz (PWM,ALL,500) on COM23."""
import sys
import time
import serial

sys.path.insert(0, r"d:\HK261\DTCSUD\BTL_02\Tools\esc_debug_gui")
from esc_gui import protocol as P

ser = serial.Serial("COM23", 115200, timeout=0.04)
try:
    ser.write(P.build_stop().encode()); ser.write(P.build_clear().encode())
    time.sleep(0.15); ser.reset_input_buffer()
    ser.write(P.build_cal_zero().encode())
    time.sleep(0.45); ser.reset_input_buffer()
    ser.write(P.build_stream(20).encode())
    time.sleep(0.1); ser.reset_input_buffer()

    print("Dead-time knee sweep @ 16 kHz, PWM ALL 50% (post Phase-W mod):")
    for dt_ns in (3000, 2400, 2000, 1600, 1400, 1200, 1000, 800):
        ser.write(P.build_pwm("ALL", 500, 16000, dt_ns).encode())
        ser.flush()
        t0 = time.monotonic()
        its, vbs, flts = [], [], []
        while time.monotonic() - t0 < 0.30:
            raw = ser.readline().decode("ascii", errors="ignore").strip()
            tf = P.parse_telemetry(raw)
            if tf:
                its.append(tf.i_total_ma); vbs.append(tf.v_bus_mv)
                if tf.fault_mask:
                    flts.append(tf.fault_mask)
                if tf.i_total_ma > 2500 or tf.v_bus_mv < 11000 or tf.fault_mask:
                    break
        ser.write(P.build_stop().encode()); ser.flush()
        time.sleep(0.10); ser.reset_input_buffer()
        avg_i = sum(its) / len(its) if its else 0
        max_i = max(its) if its else 0
        min_v = min(vbs) if vbs else 0
        print(f"  DT={dt_ns:4d} ns | n={len(its):2d} | Itot avg={avg_i:+6.1f} mA, max={max_i:+5d} mA | min Vbus={min_v} mV | faults={flts}")
        if max_i > 1200 or flts:
            print("  -> Knee reached, stopping sweep safely.")
            break
finally:
    ser.write(P.build_stop().encode())
    ser.write(P.build_stream(50).encode())
    time.sleep(0.1)
    ser.close()
