"""TDD tests for physics-accurate Mock ESC_BTL_01122026 Simulator."""
from __future__ import annotations

from esc_gui.protocol import (
    ESC_FAULT_OCP_TOTAL,
    ESC_FAULT_SHOOT_THROUGH_REQ,
    ESC_FAULT_WATCHDOG,
    ESC_MODE_FAULT,
    ESC_MODE_FOC,
    ESC_MODE_IDLE,
    ESC_MODE_PWM,
    ESC_MODE_SENSORLESS,
    ESC_MODE_STATIC,
    ESC_MODE_STEP6,
    FOC_SENSOR_HYBRID,
    FOC_SENSOR_MT6701,
    FOC_SENSOR_OBSERVER,
    FOC_SENSOR_SMO,
    FOC_STATE_CLOSED_IQ,
    FOC_STATE_CLOSED_POS,
    FOC_STATE_CLOSED_RPM,
    FOC_STATE_OPEN_VQ,
    SCOPE_LEN,
    SCOPE_TRIG_THETA0,
    SL_STATE_CLOSED,
    build_cal_zero,
    build_clear,
    build_enc_info,
    build_foc_adv,
    build_foc_align,
    build_foc_cap,
    build_foc_cap_dump,
    build_foc_cap_get,
    build_foc_cap_stat,
    build_foc_cfg,
    build_foc_get_id,
    build_foc_ident,
    build_foc_ident_flux,
    build_foc_iq,
    build_foc_load,
    build_foc_nvm_reset,
    build_foc_open,
    build_foc_perf,
    build_foc_pi,
    build_foc_pos,
    build_foc_pos_cfg,
    build_foc_pos_info,
    build_foc_pos_zero,
    build_foc_rpm,
    build_foc_save,
    build_foc_v4,
    build_foc_v5,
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
    evaluate_hi_phase_check,
    evaluate_idle_sensors,
    parse_foc,
    parse_pos_info,
    parse_response,
    parse_scope_sample,
    parse_sensorless,
    parse_telemetry,
    wrap_frame,
)
from esc_gui.simulator import EscBoardSimulator, LoadPreset


def test_simulator_stage1_idle_sensors_and_cal_zero():
    sim = EscBoardSimulator(v_bus_v=12.0, noise_lsb=0.0)
    tel = parse_telemetry(sim.format_telemetry())
    assert tel is not None
    assert tel.mode == ESC_MODE_IDLE
    assert 11900 <= tel.v_bus_mv <= 12100
    assert evaluate_idle_sensors(tel)["all_pass"] is True

    # CAL_ZERO succeeds in IDLE
    resp = sim.handle_command(build_cal_zero())
    ok, tag, _ = parse_response(resp)
    assert ok is True and tag in ("CAL_START", "CAL_DONE")


def test_simulator_stage2a_single_hi_phase_star_loading_and_zcd():
    sim = EscBoardSimulator(v_bus_v=12.0, load=LoadPreset.NO_LOAD, noise_lsb=0.0)
    ok, _, _ = parse_response(sim.handle_command(build_phase("U", "HI", 2000)))
    assert ok is True
    tel = parse_telemetry(sim.format_telemetry())
    assert tel is not None
    assert tel.mode == ESC_MODE_STATIC
    # Exact nodal circuit physics: U_U pin ~2.075V, U_V/W ~0.154V, ZCD=(1,0,0)
    assert 2020 <= tel.v_pin_mv[5] <= 2130
    assert 120 <= tel.v_pin_mv[6] <= 190
    assert tel.zcd_mask == 0b001
    assert evaluate_hi_phase_check(tel, "U")["pass"] is True


def test_simulator_stage2b_low_side_with_1k_pullup():
    sim = EscBoardSimulator(v_bus_v=12.0, load=LoadPreset.PULLUP_1K_U, noise_lsb=0.0)

    # With LO_U OFF: 1k pull-up lifts MOTOR_U to ~11.08V (V_pin ~1.92V -> ~9.9V naive)
    tel_off = parse_telemetry(sim.format_telemetry())
    assert tel_off is not None
    assert tel_off.v_pin_mv[5] > 1800

    # Turn LO_U ON: FET N pulls MOTOR_U hard to 0V
    ok, _, _ = parse_response(sim.handle_command(build_phase("U", "LO", 1000)))
    assert ok is True
    tel_on = parse_telemetry(sim.format_telemetry())
    assert tel_on is not None
    assert tel_on.v_pin_mv[5] < 50


def test_simulator_stage2c_cross_phase_load_and_inverted_ina240_polarity():
    # 10 Ohm resistive load between U and V -> ~1.2A current
    sim = EscBoardSimulator(v_bus_v=12.0, load=LoadPreset.LOAD_10OHM_UV, noise_lsb=0.0)
    ok, _, _ = parse_response(sim.handle_command(build_pair("U", "V", 1000)))
    assert ok is True
    tel = parse_telemetry(sim.format_telemetry())
    assert tel is not None
    # Verify raw ADC pin polarity matches schematic:
    #   I_U flows OUT into motor -> raw[0] < 2048 (inverted at INA240), converted i_phase_ma[0] > 0!
    #   I_V returns to MGND      -> raw[1] > 2048, converted i_phase_ma[1] < 0!
    #   I_Total flows from bus   -> raw[3] > 2048, converted i_total_ma > 0!
    assert tel.raw[0] < 2010
    assert tel.raw[1] > 2085
    assert tel.raw[3] > 2085
    assert 1100 <= tel.i_phase_ma[0] <= 1300
    assert -1300 <= tel.i_phase_ma[1] <= -1100
    assert 1120 <= tel.i_total_ma <= 1320
    assert abs(tel.kirchhoff_err_ma) <= 40


def test_simulator_safety_faults_shoot_through_watchdog_ocp():
    sim = EscBoardSimulator(v_bus_v=12.0, load=LoadPreset.LOAD_4OHM_UV, noise_lsb=0.0)

    # 1. Shoot-through raw wire packet PAIR,U,U,500 -> FAULT immediately
    ok, _, _ = parse_response(sim.handle_command(wrap_frame("PAIR,U,U,500")))
    assert ok is False
    tel = parse_telemetry(sim.format_telemetry())
    assert tel is not None and tel.mode == ESC_MODE_FAULT
    assert (tel.fault_mask & ESC_FAULT_SHOOT_THROUGH_REQ) != 0

    # Clear fault
    ok, _, _ = parse_response(sim.handle_command(build_clear()))
    assert ok is True

    # 2. 4 Ohm load @ 12V = 3.0A > default 2.0A OCP limit -> trips OCP_TOTAL on tick!
    sim.handle_command(build_pair("U", "V", 0))
    sim.step(5)
    tel_ocp = parse_telemetry(sim.format_telemetry())
    assert tel_ocp is not None and tel_ocp.mode == ESC_MODE_FAULT
    assert (tel_ocp.fault_mask & ESC_FAULT_OCP_TOTAL) != 0
    assert tel_ocp.fet_mask == 0

    # Raise limit to 4A, clear, verify watchdog trips after >600ms without PING
    sim.handle_command(build_limit(4000, 9000, 15500, 300))
    assert parse_response(sim.handle_command(build_clear()))[0] is True
    assert parse_response(sim.handle_command(build_pwm("U", 200, 16000, 1000)))[0] is True
    tel_pwm = parse_telemetry(sim.format_telemetry())
    assert tel_pwm is not None and tel_pwm.mode == ESC_MODE_PWM

    sim.step(700)
    tel_wdg = parse_telemetry(sim.format_telemetry())
    assert tel_wdg is not None and tel_wdg.mode == ESC_MODE_FAULT
    assert (tel_wdg.fault_mask & ESC_FAULT_WATCHDOG) != 0

    # 3. Clear, start STEP6, keep alive with PING, then STOP
    assert parse_response(sim.handle_command(build_clear()))[0] is True
    assert parse_response(sim.handle_command(build_step6(150, 20, 0)))[0] is True
    for _ in range(6):
        sim.handle_command(build_ping())
        sim.step(20)
    tel_s6 = parse_telemetry(sim.format_telemetry())
    assert tel_s6 is not None and tel_s6.mode == ESC_MODE_STEP6
    sim.handle_command(build_stop())
    assert parse_telemetry(sim.format_telemetry()).mode == ESC_MODE_IDLE

    # 7. FOC v3.4 + v3.5 + v3.6 features: Hybrid (sensor=4), FOC_V4, FOC_V5, FOC_PERF, Coherent Scope, NVM, Position
    ok_in, tag_in, ex_in = parse_response(sim.handle_command(build_info()))
    assert ok_in and tag_in == "INFO" and "3.9.0-foc-sensorless-sim" in ex_in[0]
    assert parse_response(sim.handle_command(build_foc_v4(20, 45, 1020)))[0]
    assert parse_response(sim.handle_command(build_foc_v5(14, 850, True)))[0]
    assert sim.foc_par["dob_bw_hz"] == 20 and sim.foc_par["mod_max_pm"] == 1020
    assert sim.foc_par["deadtime_pm"] == 14 and sim.foc_par["h6_kr_mohm"] == 850

    ok_pf, tag_pf, ex_pf = parse_response(sim.handle_command(build_foc_perf(False)))
    assert ok_pf and tag_pf == "FOC_PERF" and len(ex_pf) == 4 and int(ex_pf[2]) == 0
    ok_pr, tag_pr, ex_pr = parse_response(sim.handle_command(build_foc_perf(True)))
    assert ok_pr and tag_pr == "FOC_PERF" and ex_pr[2] == "0" and ex_pr[3] == "16000"

    # NVM save/load works in IDLE (persists v3.5 params too!), rejected while active
    ok_sv, tag_sv, ex_sv = parse_response(sim.handle_command(build_foc_save()))
    assert ok_sv and tag_sv == "FOC_SAVE" and ex_sv == ["1", "0"]
    assert parse_response(sim.handle_command(build_foc_v4(0, 45, 900)))[0]
    assert parse_response(sim.handle_command(build_foc_v5(0, 0, False)))[0]
    ok_ld, tag_ld, ex_ld = parse_response(sim.handle_command(build_foc_load()))
    assert ok_ld and tag_ld == "FOC_LOAD" and sim.foc_par["dob_bw_hz"] == 20 and sim.foc_par["mod_max_pm"] == 1020
    assert sim.foc_par["deadtime_pm"] == 14 and sim.foc_par["h6_kr_mohm"] == 850

    # Start Hybrid sensor=4 and verify NVM rejected while spinning + 16 kHz Coherent 4x Scope capture & dump
    assert parse_response(sim.handle_command(build_foc_rpm(3000, 0, FOC_SENSOR_HYBRID)))[0]
    assert parse_response(sim.handle_command(build_foc_save())) == (False, "NVM_BUSY", [])
    for _ in range(35):
        sim.handle_command(build_ping())
        sim.step(50)
    foc_hyb = parse_foc(sim.format_foc())
    assert foc_hyb is not None and foc_hyb.state == FOC_STATE_CLOSED_RPM
    assert foc_hyb.sensor_mode == FOC_SENSOR_HYBRID and foc_hyb.obs_locked is True

    assert parse_response(sim.handle_command(build_foc_cap(1, SCOPE_TRIG_THETA0, 4)))[0]
    ok_st, tag_st, ex_st = parse_response(sim.handle_command(build_foc_cap_stat()))
    assert ok_st and tag_st == "CAP_STAT" and ex_st == ["3", str(SCOPE_LEN), "1", "16000", "4"]
    s0 = parse_scope_sample(sim.handle_command(build_foc_cap_get(0)))
    assert s0 is not None and s0.idx == 0 and s0.vbus_mv >= 11500
    ok_dp, tag_dp, ex_dp = parse_response(sim.handle_command(build_foc_cap_dump()))
    assert ok_dp and tag_dp == "CAP_DUMP" and ex_dp == [str(SCOPE_LEN)]
    queued = sim.drain_pending_lines()
    assert len(queued) == SCOPE_LEN + 1
    assert parse_scope_sample(queued[0]) is not None
    assert parse_response(queued[-1])[:2] == (True, "CAP_DONE")

    sim.handle_command(build_stop())
    assert parse_response(sim.handle_command(build_foc_nvm_reset()))[:2] == (True, "FOC_NVM_RESET")
    assert parse_response(sim.handle_command(build_foc_load())) == (False, "NVM_EMPTY", [])

    # 8. FOC v3.6 Sensored Multi-Turn Position Control (MT6701)
    # Must reject FOC_POS before FOC_ALIGN (after NVM reset cleared enc_cal)
    assert parse_response(sim.handle_command(build_foc_pos(90000))) == (False, "FOC_POS_REJECT", [])
    assert parse_response(sim.handle_command(build_foc_align()))[0]
    for _ in range(12):
        sim.handle_command(build_ping())
        sim.step(50)
    assert parse_response(sim.handle_command(build_foc_pos_cfg(9500, 42000, 180, 1800)))[:2] == (True, "FOC_POS_CFG")
    assert parse_response(sim.handle_command(build_foc_pos_zero()))[:2] == (True, "FOC_POS_ZERO")
    assert parse_response(sim.handle_command(build_foc_pos(360000)))[:2] == (True, "FOC_POS")
    for _ in range(30):
        sim.handle_command(build_ping())
        sim.step(50)
    foc_pos = parse_foc(sim.format_foc())
    assert foc_pos is not None and foc_pos.state == FOC_STATE_CLOSED_POS
    assert foc_pos.sensor_mode == FOC_SENSOR_MT6701
    pinfo = parse_pos_info(sim.handle_command(build_foc_pos_info()))
    assert pinfo is not None and abs(pinfo.pos_deg - 360.0) < 2.0
    assert pinfo.kp_mrpm_deg == 9500 and pinfo.max_rpm == 1800

    # Bumpless Zero Home while active in CLOSED_POS + ultra-low 30 RPM MT6701 transition
    assert parse_response(sim.handle_command(build_foc_pos_zero()))[:2] == (True, "FOC_POS_ZERO")
    pinfo_z = parse_pos_info(sim.handle_command(build_foc_pos_info()))
    assert pinfo_z is not None and abs(pinfo_z.pos_deg) < 0.1 and abs(pinfo_z.target_deg) < 0.1
    assert parse_response(sim.handle_command(build_foc_rpm(30, 0, FOC_SENSOR_MT6701)))[:2] == (True, "FOC_RPM")
    sim.handle_command(build_stop())
    assert parse_telemetry(sim.format_telemetry()).mode == ESC_MODE_IDLE


def test_simulator_sensorless_a2212_align_ramp_closed_and_pi():
    sim = EscBoardSimulator(v_bus_v=12.0, load=LoadPreset.A2212_MOTOR, noise_lsb=0.0)
    assert parse_response(sim.handle_command(build_sl_cfg(7, 90, 200, 120, 20000, 2000, 20, 3, 5)))[0]
    assert parse_response(sim.handle_command(build_sl_pi(25, 80)))[0]
    assert parse_response(sim.handle_command(build_sl_start(250, 0)))[0]

    for _ in range(30):
        sim.handle_command(build_ping())
        sim.step(50)

    tel = parse_telemetry(sim.format_telemetry())
    sl = parse_sensorless(sim.format_sensorless())
    assert tel is not None and tel.mode == ESC_MODE_SENSORLESS
    assert sl is not None and sl.state == SL_STATE_CLOSED
    assert sl.rpm >= 1500 and sl.zcd_locks >= 10

    # Switch live to Closed-Loop Speed PI (3500 RPM)
    assert parse_response(sim.handle_command(build_sl_rpm(3500, 0)))[0]
    for _ in range(25):
        sim.handle_command(build_ping())
        sim.step(50)
    sl2 = parse_sensorless(sim.format_sensorless())
    assert sl2 is not None and sl2.pi_mode is True
    assert 3000 <= sl2.rpm <= 4000

    sim.handle_command(build_stop())
    assert parse_telemetry(sim.format_telemetry()).mode == ESC_MODE_IDLE


def test_simulator_foc_v3_ident_align_open_and_closed_rpm():
    sim = EscBoardSimulator(v_bus_v=12.0, load=LoadPreset.A2212_MOTOR, noise_lsb=0.0)
    assert parse_response(sim.handle_command(build_limit(10000, 9000, 15500, 600)))[0]
    assert parse_response(sim.handle_command(build_foc_cfg(7, 123, 25, 788, 350, 6000, 2000)))[0]
    assert parse_response(sim.handle_command(build_foc_pi(2000, 12000)))[0]

    # 1. Self-terminating Rs identification
    assert parse_response(sim.handle_command(build_foc_ident()))[0]
    for _ in range(10):
        sim.handle_command(build_ping())
        sim.step(50)
    assert parse_telemetry(sim.format_telemetry()).mode == ESC_MODE_IDLE

    # 2. MT6701 auto-alignment & ENC_INFO verification
    assert parse_response(sim.handle_command(build_foc_align()))[0]
    for _ in range(12):
        sim.handle_command(build_ping())
        sim.step(50)
    ok_e, tag_e, extra_e = parse_response(sim.handle_command(build_enc_info()))
    assert ok_e and tag_e == "ENC_INFO" and extra_e[0] == "1" and extra_e[3] == "1"

    # 3. Open-Loop Vq spin (jumping directly to FOC_RPM without STOP must be rejected!)
    assert parse_response(sim.handle_command(build_foc_open(700, 3500, 0)))[0]
    sim.step(50)
    f_open = parse_foc(sim.format_foc())
    assert f_open is not None and f_open.state == FOC_STATE_OPEN_VQ and f_open.rpm > 400
    assert parse_response(sim.handle_command(build_foc_rpm(2500, 0, FOC_SENSOR_OBSERVER)))[0] is False
    assert parse_response(sim.handle_command(build_stop()))[0]

    # 4. Sensorless Closed-Loop Speed PI (2500 RPM CW) -> locks Observer, Id~0, Kirchhoff~0
    assert parse_response(sim.handle_command(build_foc_rpm(2500, 0, FOC_SENSOR_OBSERVER)))[0]
    for _ in range(35):
        sim.handle_command(build_ping())
        sim.step(50)
    tel = parse_telemetry(sim.format_telemetry())
    foc = parse_foc(sim.format_foc())
    assert tel is not None and tel.mode == ESC_MODE_FOC and abs(tel.kirchhoff_err_ma) <= 60
    assert foc is not None and foc.state == FOC_STATE_CLOSED_RPM and foc.obs_locked is True
    assert abs(foc.id_ma) <= 50 and 2100 <= foc.rpm <= 2900

    # Cross-sensor switch without STOP rejected; STOP -> Sensored MT6701 Torque Iq succeeds
    assert parse_response(sim.handle_command(build_foc_iq(900, FOC_SENSOR_MT6701)))[0] is False
    assert parse_response(sim.handle_command(build_stop()))[0]

    # 5. Sensored MT6701 Torque Iq mode
    assert parse_response(sim.handle_command(build_foc_iq(900, FOC_SENSOR_MT6701)))[0]
    for _ in range(10):
        sim.handle_command(build_ping())
        sim.step(50)
    foc_iq = parse_foc(sim.format_foc())
    assert foc_iq is not None and foc_iq.state == FOC_STATE_CLOSED_IQ and foc_iq.sensor_mode == FOC_SENSOR_MT6701

    sim.handle_command(build_stop())
    assert parse_telemetry(sim.format_telemetry()).mode == ESC_MODE_IDLE

    # 6. FOC v3.3 Huong 2 commands: FOC_IDENT_FLUX, FOC_ADV, FOC_GET_ID, SMO closed-loop
    assert parse_response(sim.handle_command(build_foc_ident_flux()))[0]
    for _ in range(14):
        sim.handle_command(build_ping())
        sim.step(50)
    assert parse_telemetry(sim.format_telemetry()).mode == ESC_MODE_IDLE

    ok_id, tag_id, ex_id = parse_response(sim.handle_command(build_foc_get_id()))
    assert ok_id and tag_id == "FOC_ID" and len(ex_id) == 5 and ex_id[4] == "07"

    assert parse_response(sim.handle_command(build_foc_adv(5000, 2000, 12800, 13600, True)))[0]
    assert parse_response(sim.handle_command(build_foc_rpm(2800, 0, FOC_SENSOR_SMO)))[0]
    for _ in range(35):
        sim.handle_command(build_ping())
        sim.step(50)
    foc_smo = parse_foc(sim.format_foc())
    assert foc_smo is not None and foc_smo.state == FOC_STATE_CLOSED_RPM
    assert foc_smo.sensor_mode == FOC_SENSOR_SMO and foc_smo.obs_locked is True

    sim.handle_command(build_stop())
    assert parse_telemetry(sim.format_telemetry()).mode == ESC_MODE_IDLE

    # 7. FOC v3.4 + v3.5 + v3.6 features: Hybrid (sensor=4), FOC_V4, FOC_V5, FOC_PERF, Coherent Scope, NVM, Position
    ok_in, tag_in, ex_in = parse_response(sim.handle_command(build_info()))
    assert ok_in and tag_in == "INFO" and "3.9.0-foc-sensorless-sim" in ex_in[0]
    assert parse_response(sim.handle_command(build_foc_v4(20, 45, 1020)))[0]
    assert parse_response(sim.handle_command(build_foc_v5(14, 850, True)))[0]
    assert sim.foc_par["dob_bw_hz"] == 20 and sim.foc_par["mod_max_pm"] == 1020
    assert sim.foc_par["deadtime_pm"] == 14 and sim.foc_par["h6_kr_mohm"] == 850

    ok_pf, tag_pf, ex_pf = parse_response(sim.handle_command(build_foc_perf(False)))
    assert ok_pf and tag_pf == "FOC_PERF" and len(ex_pf) == 4 and int(ex_pf[2]) == 0
    ok_pr, tag_pr, ex_pr = parse_response(sim.handle_command(build_foc_perf(True)))
    assert ok_pr and tag_pr == "FOC_PERF" and ex_pr[2] == "0" and ex_pr[3] == "16000"

    # NVM save/load works in IDLE (persists v3.5 params too!), rejected while active
    ok_sv, tag_sv, ex_sv = parse_response(sim.handle_command(build_foc_save()))
    assert ok_sv and tag_sv == "FOC_SAVE" and ex_sv == ["1", "0"]
    assert parse_response(sim.handle_command(build_foc_v4(0, 45, 900)))[0]
    assert parse_response(sim.handle_command(build_foc_v5(0, 0, False)))[0]
    ok_ld, tag_ld, ex_ld = parse_response(sim.handle_command(build_foc_load()))
    assert ok_ld and tag_ld == "FOC_LOAD" and sim.foc_par["dob_bw_hz"] == 20 and sim.foc_par["mod_max_pm"] == 1020
    assert sim.foc_par["deadtime_pm"] == 14 and sim.foc_par["h6_kr_mohm"] == 850

    # Start Hybrid sensor=4 and verify NVM rejected while spinning + 16 kHz Coherent 4x Scope capture & dump
    assert parse_response(sim.handle_command(build_foc_rpm(3000, 0, FOC_SENSOR_HYBRID)))[0]
    assert parse_response(sim.handle_command(build_foc_save())) == (False, "NVM_BUSY", [])
    for _ in range(35):
        sim.handle_command(build_ping())
        sim.step(50)
    foc_hyb = parse_foc(sim.format_foc())
    assert foc_hyb is not None and foc_hyb.state == FOC_STATE_CLOSED_RPM
    assert foc_hyb.sensor_mode == FOC_SENSOR_HYBRID and foc_hyb.obs_locked is True

    assert parse_response(sim.handle_command(build_foc_cap(1, SCOPE_TRIG_THETA0, 4)))[0]
    ok_st, tag_st, ex_st = parse_response(sim.handle_command(build_foc_cap_stat()))
    assert ok_st and tag_st == "CAP_STAT" and ex_st == ["3", str(SCOPE_LEN), "1", "16000", "4"]
    s0 = parse_scope_sample(sim.handle_command(build_foc_cap_get(0)))
    assert s0 is not None and s0.idx == 0 and s0.vbus_mv >= 11500
    ok_dp, tag_dp, ex_dp = parse_response(sim.handle_command(build_foc_cap_dump()))
    assert ok_dp and tag_dp == "CAP_DUMP" and ex_dp == [str(SCOPE_LEN)]
    queued = sim.drain_pending_lines()
    assert len(queued) == SCOPE_LEN + 1
    assert parse_scope_sample(queued[0]) is not None
    assert parse_response(queued[-1])[:2] == (True, "CAP_DONE")

    sim.handle_command(build_stop())
    assert parse_response(sim.handle_command(build_foc_nvm_reset()))[:2] == (True, "FOC_NVM_RESET")
    assert parse_response(sim.handle_command(build_foc_load())) == (False, "NVM_EMPTY", [])

    # 8. FOC v3.6 Sensored Multi-Turn Position Control (MT6701)
    # Must reject FOC_POS before FOC_ALIGN (after NVM reset cleared enc_cal)
    assert parse_response(sim.handle_command(build_foc_pos(90000))) == (False, "FOC_POS_REJECT", [])
    assert parse_response(sim.handle_command(build_foc_align()))[0]
    for _ in range(12):
        sim.handle_command(build_ping())
        sim.step(50)
    assert parse_response(sim.handle_command(build_foc_pos_cfg(9500, 42000, 180, 1800)))[:2] == (True, "FOC_POS_CFG")
    assert parse_response(sim.handle_command(build_foc_pos_zero()))[:2] == (True, "FOC_POS_ZERO")
    assert parse_response(sim.handle_command(build_foc_pos(360000)))[:2] == (True, "FOC_POS")
    for _ in range(30):
        sim.handle_command(build_ping())
        sim.step(50)
    foc_pos = parse_foc(sim.format_foc())
    assert foc_pos is not None and foc_pos.state == FOC_STATE_CLOSED_POS
    assert foc_pos.sensor_mode == FOC_SENSOR_MT6701
    pinfo = parse_pos_info(sim.handle_command(build_foc_pos_info()))
    assert pinfo is not None and abs(pinfo.pos_deg - 360.0) < 2.0
    assert pinfo.kp_mrpm_deg == 9500 and pinfo.max_rpm == 1800

    # Bumpless Zero Home while active in CLOSED_POS + ultra-low 30 RPM MT6701 transition
    assert parse_response(sim.handle_command(build_foc_pos_zero()))[:2] == (True, "FOC_POS_ZERO")
    pinfo_z = parse_pos_info(sim.handle_command(build_foc_pos_info()))
    assert pinfo_z is not None and abs(pinfo_z.pos_deg) < 0.1 and abs(pinfo_z.target_deg) < 0.1
    assert parse_response(sim.handle_command(build_foc_rpm(30, 0, FOC_SENSOR_MT6701)))[:2] == (True, "FOC_RPM")
    sim.handle_command(build_stop())
    assert parse_telemetry(sim.format_telemetry()).mode == ESC_MODE_IDLE
