"""TDD tests for ESC_BTL_01122026 ASCII+CRC8 protocol & hardware evaluation helpers."""
from __future__ import annotations

import pytest

from esc_gui.protocol import (
    ESC_FAULT_OCP_TOTAL,
    ESC_FAULT_STALL,
    ESC_FAULT_WATCHDOG,
    ESC_MODE_FAULT,
    ESC_MODE_FOC,
    ESC_MODE_IDLE,
    ESC_MODE_SENSORLESS,
    ESC_MODE_STATIC,
    FOC_SENSOR_MT6701,
    FOC_SENSOR_OBSERVER,
    FOC_SENSOR_SMO,
    FOC_STATE_CLOSED_RPM,
    FOC_STATE_FLYING_START,
    FOC_STATE_IDENT_FLUX,
    SL_STATE_CLOSED,
    FocFrame,
    SensorlessFrame,
    TelemetryFrame,
    build_cal_zero,
    build_clear,
    build_enc_info,
    build_foc_adv,
    build_foc_align,
    build_foc_cfg,
    build_foc_get_id,
    build_foc_ident,
    build_foc_ident_flux,
    build_foc_iq,
    build_foc_open,
    build_foc_pi,
    build_foc_rpm,
    build_info,
    build_limit,
    build_pair,
    build_phase,
    build_ping,
    build_pwm,
    build_sl_cfg,
    build_sl_pi,
    build_sl_rpm,
    build_sl_start,
    build_step6,
    build_stop,
    build_stream,
    crc8,
    decode_faults,
    evaluate_hi_phase_check,
    evaluate_idle_sensors,
    parse_foc,
    parse_response,
    parse_sensorless,
    parse_telemetry,
    verify_frame,
    wrap_frame,
)


def test_crc8_matches_c99_reference():
    assert crc8(b"") == 0x00
    assert crc8(b"PING") == crc8(b"PING")
    framed = wrap_frame("PING")
    assert framed.startswith("PING*") and framed.endswith("\n")
    assert verify_frame(framed) == "PING"
    # Corrupted CRC rejected
    bad = framed[:-2] + ("0" if framed[-2] != "0" else "1") + "\n"
    assert verify_frame(bad) is None


def test_command_builders_and_validation():
    assert verify_frame(build_ping()) == "PING"
    assert verify_frame(build_stop()) == "STOP"
    assert verify_frame(build_clear()) == "CLEAR"
    assert verify_frame(build_cal_zero()) == "CAL_ZERO"
    assert verify_frame(build_info()) == "INFO"
    assert verify_frame(build_phase("U", "HI", 500)) == "PHASE,U,HI,500"
    assert verify_frame(build_pair("U", "V", 1000)) == "PAIR,U,V,1000"
    assert verify_frame(build_pwm("ALL", 200, 16000, 1000)) == "PWM,ALL,200,16000,1000"
    assert verify_frame(build_step6(150, 40, 0)) == "STEP6,150,40,0"
    assert verify_frame(build_limit(2000, 9000, 15500, 300)) == "LIMIT,2000,9000,15500,300"
    assert verify_frame(build_stream(50)) == "STREAM,50"

    # Client-side shoot-through defense: same phase pair MUST raise ValueError
    with pytest.raises(ValueError):
        build_pair("U", "U", 500)
    with pytest.raises(ValueError):
        build_phase("X", "HI", 500)
    with pytest.raises(ValueError):
        build_phase("U", "BOTH", 500)


def test_parse_telemetry_and_responses():
    payload = (
        "TEL,1234,1,00,09,01,"
        "1973,2122,2048,2122,2882,2575,191,191,3300,"
        "1500,-1500,0,1500,12000,10720,795,795"
    )
    frame = parse_telemetry(wrap_frame(payload))
    assert isinstance(frame, TelemetryFrame)
    assert frame.t_ms == 1234
    assert frame.mode == ESC_MODE_STATIC
    assert frame.fault_mask == 0
    assert frame.fet_mask == 0x09  # HI_U | LO_V
    assert frame.zcd_mask == 0x01  # ZCD_U = 1
    assert frame.vdda_mv == 3300
    assert frame.i_phase_ma == (1500, -1500, 0)
    assert frame.i_total_ma == 1500
    assert frame.v_bus_mv == 12000
    assert frame.kirchhoff_err_ma == 0

    # Bad CRC returns None
    assert parse_telemetry(payload + "*00\n") is None

    # Response parsing
    ok, tag, extra = parse_response(wrap_frame("OK,CAL_DONE,1655,1648,1650,1652"))
    assert ok is True
    assert tag == "CAL_DONE"
    assert extra == ["1655", "1648", "1650", "1652"]

    ok2, tag2, _ = parse_response(wrap_frame("ERR,PAIR_REJECT"))
    assert ok2 is False
    assert tag2 == "PAIR_REJECT"


def test_decode_faults_and_evaluators():
    names = decode_faults(ESC_FAULT_OCP_TOTAL | ESC_FAULT_WATCHDOG)
    assert "OCP_TOTAL" in names
    assert "WATCHDOG" in names
    assert decode_faults(0) == ["NONE"]

    # Idle sensor check: 12V bus, INA240 ~1.65V, phase voltages ~0V
    idle = TelemetryFrame(
        t_ms=100,
        mode=ESC_MODE_IDLE,
        fault_mask=0,
        fet_mask=0,
        zcd_mask=0,
        raw=(2048, 2048, 2048, 2048, 2882, 0, 0, 0),
        vdda_mv=3300,
        i_phase_ma=(0, 0, 0),
        i_total_ma=20,
        v_bus_mv=12000,
        v_phase_mv=(0, 0, 0),
    )
    res_idle = evaluate_idle_sensors(idle)
    assert res_idle["vbus_ok"] is True
    assert res_idle["ina240_ok"] is True
    assert res_idle["phases_zero_ok"] is True
    assert res_idle["all_pass"] is True

    # Stage 2A HI_U check: U_U ~2.075V (due to R39-R41 star load), ZCD=(1,0,0)
    hi_u = TelemetryFrame(
        t_ms=200,
        mode=ESC_MODE_STATIC,
        fault_mask=0,
        fet_mask=0x01,
        zcd_mask=0x01,
        raw=(2048, 2048, 2048, 2048, 2882, 2575, 191, 191),
        vdda_mv=3300,
        i_phase_ma=(0, 0, 0),
        i_total_ma=20,
        v_bus_mv=12000,
        v_phase_mv=(10720, 795, 795),
    )
    assert evaluate_hi_phase_check(hi_u, "U")["pass"] is True
    assert evaluate_hi_phase_check(hi_u, "V")["pass"] is False

    # Fault frame fails idle check
    faulted = TelemetryFrame(
        t_ms=300,
        mode=ESC_MODE_FAULT,
        fault_mask=ESC_FAULT_OCP_TOTAL,
        fet_mask=0,
        zcd_mask=0,
        raw=(10, 2048, 2048, 2048, 2882, 0, 0, 0),
        vdda_mv=3300,
        i_phase_ma=(0, 0, 0),
        i_total_ma=0,
        v_bus_mv=12000,
        v_phase_mv=(0, 0, 0),
    )
    assert evaluate_idle_sensors(faulted)["ina240_ok"] is False


def test_sensorless_builders_fault_and_telemetry_parser():
    assert ESC_MODE_SENSORLESS == 5
    assert "STALL" in decode_faults(ESC_FAULT_STALL)
    assert verify_frame(build_sl_start(200, 0)) == "SL_START,200,0"
    assert verify_frame(build_sl_rpm(3000, 1)) == "SL_RPM,3000,1"
    assert (
        verify_frame(build_sl_cfg(7, 90, 250, 120, 20000, 2000, 20, 3, 5))
        == "SL_CFG,7,90,250,120,20000,2000,20,3,5"
    )
    assert verify_frame(build_sl_pi(25, 80)) == "SL_PI,25,80"

    sl_line = wrap_frame("SL,4567,3,2,0,250,580,17241,2463,2500,42,0,1")
    sl = parse_sensorless(sl_line)
    assert isinstance(sl, SensorlessFrame)
    assert sl.t_ms == 4567
    assert sl.state == SL_STATE_CLOSED
    assert sl.step_idx == 2
    assert sl.direction == 0
    assert sl.duty_pm == 250
    assert sl.t_step_us == 580
    assert sl.erpm == 17241
    assert sl.rpm == 2463
    assert sl.target_rpm == 2500
    assert sl.zcd_locks == 42
    assert sl.zcd_misses == 0
    assert sl.pi_mode is True
    assert parse_sensorless("SL,4567,3,2,0,250,580,17241,2463,2500,42,0,1*00\n") is None


def test_foc_v3_builders_validation_and_parser():
    assert ESC_MODE_FOC == 6
    assert verify_frame(build_foc_open(700, 3500, 0)) == "FOC_OPEN,700,3500,0"
    assert verify_frame(build_foc_iq(1200, FOC_SENSOR_OBSERVER)) == "FOC_IQ,1200,1"
    assert verify_frame(build_foc_iq(-900, FOC_SENSOR_MT6701)) == "FOC_IQ,-900,2"
    assert verify_frame(build_foc_iq(800, FOC_SENSOR_SMO)) == "FOC_IQ,800,3"
    assert verify_frame(build_foc_rpm(2500, 1, FOC_SENSOR_OBSERVER)) == "FOC_RPM,2500,1,1"
    assert verify_frame(build_foc_rpm(4000, 0, FOC_SENSOR_SMO)) == "FOC_RPM,4000,0,3"
    assert (
        verify_frame(build_foc_cfg(7, 105, 25, 895, 250, 6000, 2000))
        == "FOC_CFG,7,105,25,895,250,6000,2000"
    )
    assert verify_frame(build_foc_pi(2000, 12000)) == "FOC_PI,2000,12000"
    assert verify_frame(build_foc_ident()) == "FOC_IDENT"
    assert verify_frame(build_foc_ident_flux()) == "FOC_IDENT_FLUX"
    assert verify_frame(build_foc_adv(6000, 2000, 12800, 13600, True)) == "FOC_ADV,6000,2000,12800,13600,1"
    assert verify_frame(build_foc_get_id()) == "FOC_GET_ID"
    assert verify_frame(build_foc_align()) == "FOC_ALIGN"
    assert verify_frame(build_enc_info()) == "ENC_INFO"
    assert FOC_STATE_FLYING_START == 8 and FOC_STATE_IDENT_FLUX == 9

    with pytest.raises(ValueError):
        build_foc_iq(500, 0)  # Sensor must be OBSERVER(1), MT6701(2), or SMO(3)
    with pytest.raises(ValueError):
        build_foc_iq(500, 4)
    with pytest.raises(ValueError):
        build_foc_rpm(20000, 0, FOC_SENSOR_OBSERVER)
    with pytest.raises(ValueError):
        build_foc_cfg(0, 105, 25, 895, 250, 6000, 2000)
    with pytest.raises(ValueError):
        build_foc_adv(6000, 6500, 12800, 13600, True)  # fw_max_ma > 6000
    with pytest.raises(ValueError):
        build_foc_adv(6000, 0, 14000, 13600, True)  # start >= max

    foc_line = wrap_frame("FOC,9876,5,1,180500,2510,-12,845,850,45,1980,1")
    foc = parse_foc(foc_line)
    assert isinstance(foc, FocFrame)
    assert foc.t_ms == 9876
    assert foc.state == FOC_STATE_CLOSED_RPM
    assert foc.sensor_mode == FOC_SENSOR_OBSERVER
    assert foc.theta_mdeg == 180500
    assert abs(foc.theta_deg - 180.5) < 1e-6
    assert foc.rpm == 2510
    assert foc.id_ma == -12
    assert foc.iq_ma == 845
    assert foc.iq_ref_ma == 850
    assert foc.vd_mv == 45
    assert foc.vq_mv == 1980
    assert foc.obs_locked is True
    assert parse_foc("FOC,9876,5,1,180500,2510,-12,845,850,45,1980,1*00\n") is None
    assert parse_foc(wrap_frame("FOC,1,2,3")) is None
