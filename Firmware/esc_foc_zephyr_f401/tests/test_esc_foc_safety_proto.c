#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "esc_protocol.h"

static void make_cmd(const char *payload, char *out, size_t cap)
{
    size_t n = esc_proto_wrap_frame(payload, out, cap);
    assert(n > 0u);
    out[n - 1u] = '\0';
}

static void fake_enc_hook(void *ctx, esc_enc_status_t *out)
{
    (void)ctx;
    out->present  = true;
    out->raw_14b  = 4096u;
    out->mech_rad = 1.5707963f;
}

static bool mock_perf_bench(void *ctx, uint8_t mode, esc_perf_stats_t *out)
{
    (void)ctx;
    (void)mode;
    if (out == NULL) {
        return false;
    }
    out->isr_last_us_x10 = 142u;
    out->isr_max_us_x10  = 168u;
    out->isr_overruns    = 0u;
    out->dma_rate_hz     = 0x702u;
    return true;
}

static void test_foc_protocol_and_safety(void)
{
    esc_safety_t sm;
    esc_cal_t    cal;
    esc_meas_t   meas = {0};
    meas.v_bus_mv     = 12000u;

    esc_safety_init(&sm, 0u);
    esc_cal_init_default(&cal, 3300u);

    const esc_proto_hooks_t hooks = {
        .on_cal_zero_req      = NULL,
        .on_stream_period_set = NULL,
        .on_get_enc_status    = fake_enc_hook,
        .ctx                  = NULL,
    };

    char cmd[160];
    char resp[200];
    char payload[200];

    /* INFO returns 3.9.0-foc-f401 */
    make_cmd("INFO", cmd, sizeof(cmd));
    assert(esc_proto_handle_line(cmd, &sm, &meas, &cal, 10u, &hooks, resp, sizeof(resp)) > 0u);
    assert(strstr(resp, "3.9.0-foc-f401") != NULL);

    /* ENC_INFO queries MT6701 status cleanly */
    make_cmd("ENC_INFO", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 12u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,ENC_INFO,1,4096,90000,", 25u) == 0);

    /* FOC_CFG live tuning */
    make_cmd("FOC_CFG,7,123,25,788,350,6000,2000", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 15u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_CFG", 10u) == 0);

    /* FOC_PI live tuning */
    make_cmd("FOC_PI,2000,12000", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 20u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_PI", 9u) == 0);

    /* FOC_OPEN,1200,3000,0 (1.2 V, 3000 eRPM, CW) */
    make_cmd("FOC_OPEN,1200,3000,0", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 25u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_OPEN", 11u) == 0);
    assert(sm.mode == ESC_MODE_FOC && sm.foc.state == ESC_FOC_OPEN_VQ);

    /* Format FOC telemetry frame and verify CRC8 */
    size_t fn = esc_proto_format_foc(1000u, &sm.foc, resp, sizeof(resp));
    assert(fn > 15u);
    resp[fn - 1u] = '\0';
    assert(esc_proto_verify_frame(resp, payload, sizeof(payload)) > 0);
    assert(strncmp(payload, "FOC,1000,1,0,", 13u) == 0);

    /* Reject excessive open-loop voltage (> 4.0 V) */
    make_cmd("FOC_OPEN,9000,3000,0", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 30u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,FOC_OPEN_REJECT", 19u) == 0);

    /* Bare STOP cuts to IDLE */
    esc_proto_handle_line("STOP", &sm, &meas, &cal, 35u, &hooks, resp, sizeof(resp));
    assert(sm.mode == ESC_MODE_IDLE && sm.foc.state == ESC_FOC_IDLE);

    /* FOC_RPM,3000,0,1 (Sensorless Observer FOC -> starts in FLYING_START with fet_mask == 0!) */
    make_cmd("FOC_RPM,3000,0,1", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 40u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_RPM", 10u) == 0);
    assert(sm.mode == ESC_MODE_FOC && sm.foc.state == ESC_FOC_FLYING_START);
    esc_hw_cmd_t hw_fly;
    esc_safety_get_hw_cmd(&sm, &hw_fly);
    assert(hw_fly.fet_mask == 0x00u); /* Passive Flying Start keeps all 6 gates OFF */

    /* Audit regression: live FOC_CFG while FOC is active MUST be rejected (ERR,FOC_CFG_BUSY) */
    make_cmd("FOC_CFG,7,105,25,895,250,6000,2000", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 42u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,FOC_CFG_BUSY", 16u) == 0);

    /* Watchdog timeout trips FAULT and stops FOC */
    esc_safety_tick(&sm, &meas, 800u, 5u);
    assert(sm.mode == ESC_MODE_FAULT && (sm.fault_mask & ESC_FAULT_WATCHDOG) != 0u);
    assert(sm.foc.state == ESC_FOC_IDLE);

    /* Clear fault -> FOC_ADV, FOC_GET_ID, SMO sensor=3, FOC_IDENT_FLUX, FOC_IDENT & FOC_ALIGN */
    make_cmd("CLEAR", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 810u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,CLEAR", 8u) == 0);

    make_cmd("FOC_ADV,5000,2000,12800,13600,1", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 812u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_ADV", 10u) == 0);

    make_cmd("FOC_ADV,5000,2000,13600,12800,1", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 814u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,FOC_ADV_RANGE", 17u) == 0);

    make_cmd("FOC_GET_ID", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 816u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_ID,", 10u) == 0);

    make_cmd("FOC_RPM,2500,0,3", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 818u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_RPM", 10u) == 0 && sm.foc.sensor_mode == ESC_FOC_SENSOR_SMO);

    esc_proto_handle_line("STOP", &sm, &meas, &cal, 819u, &hooks, resp, sizeof(resp));
    make_cmd("FOC_IDENT_FLUX", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 820u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_IDENT_FLUX", 17u) == 0 && sm.foc.state == ESC_FOC_IDENT_FLUX);

    esc_proto_handle_line("STOP", &sm, &meas, &cal, 822u, &hooks, resp, sizeof(resp));
    make_cmd("FOC_IDENT", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 824u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_IDENT", 12u) == 0 && sm.foc.state == ESC_FOC_IDENT_RS);

    esc_proto_handle_line("STOP", &sm, &meas, &cal, 830u, &hooks, resp, sizeof(resp));
    make_cmd("FOC_ALIGN", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 840u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_ALIGN", 12u) == 0 && sm.foc.state == ESC_FOC_ALIGN_ENC);

    /* Audit regression: FOC_RPM(MT6701) while ALIGN_ENC active MUST be rejected */
    make_cmd("FOC_RPM,2500,0,2", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 842u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,FOC_RPM_REJECT", 18u) == 0);

    /* Audit regression: uint32 -> uint16 wraparound on PWM / LIMIT MUST be rejected */
    esc_proto_handle_line("STOP", &sm, &meas, &cal, 845u, &hooks, resp, sizeof(resp));
    make_cmd("PWM,U,65636,16000,1200", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 846u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,PWM_PARAM", 13u) == 0);

    make_cmd("LIMIT,6000,9000,15500,65836", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 847u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,LIMIT_PARAM", 15u) == 0);

    /* Audit regression: FW current exceeding 85% of iq_max_a MUST be rejected */
    make_cmd("FOC_ADV,6000,5500,12800,13600,1", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 848u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,FOC_ADV_RANGE", 17u) == 0);

    /* v3.4 Stage 1 protocol checks: FOC_V4 (incl. exact 1050 upper bound), Hybrid sensor=4, Scope, NVM */
    make_cmd("FOC_V4,25,45,1050", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_V4", 9u) == 0);
    assert(sm.foc.par.dob_bw_hz == 25.0f && sm.foc.par.mod_max >= 1.049f);

    make_cmd("FOC_V4,25,45,1200", cmd, sizeof(cmd)); /* >1050 rejected */
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,FOC_V4_RANGE", 16u) == 0);

    esc_foc_scope_t sc;
    esc_foc_scope_init(&sc);
    esc_proto_hooks_t sc_hooks = hooks;
    sc_hooks.scope = &sc;
    make_cmd("FOC_CAP,1,0", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_CAP", 10u) == 0);
    for (uint32_t k = 0u; k < ESC_FOC_SCOPE_LEN; ++k) {
        esc_foc_scope_push_isr(&sc, 1.0f, -0.5f, -0.5f, 0.0f, 1.0f, 0.1f, 2.0f, 0.5f, 12.0f, 3000.0f);
    }
    make_cmd("FOC_CAP_STAT", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strstr(resp, "OK,CAP_STAT,3,512,1,16000,1") != NULL);
    make_cmd("FOC_CAP_GET,0", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,CAP,0,1000,-500,-500,", 24u) == 0);

    /* v3.5 protocol checks: FOC_V5 (DT comp + H6 PR + delay comp), FOC_PERF, FOC_CAP coherent avg */
    make_cmd("FOC_V5,15,450,1", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_V5", 9u) == 0);
    assert(sm.foc.par.deadtime_frac > 0.014f && sm.foc.par.h6_kr_ohm > 0.44f);
    make_cmd("FOC_V5,50,450,1", cmd, sizeof(cmd)); /* >40 pm rejected */
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,FOC_V5_RANGE", 16u) == 0);
    make_cmd("FOC_PERF", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_PERF,", 12u) == 0);
    sc_hooks.on_run_perf_bench = mock_perf_bench;
    make_cmd("FOC_PERF,2", cmd, sizeof(cmd)); /* 0V IDLE dry-run benchmark */
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strstr(resp, "OK,FOC_PERF,142,168,0,1794") != NULL);
    make_cmd("FOC_PERF,6", cmd, sizeof(cmd)); /* Out-of-range arg rejected */
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,FOC_PERF_PARAM", 18u) == 0);
    make_cmd("FOC_CAP,1,1,4", cmd, sizeof(cmd)); /* THETA0 + 4x coherent averaging */
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_CAP", 10u) == 0 && sc.avg_target == 4u);
    make_cmd("FOC_CAP,1,1,257", cmd, sizeof(cmd)); /* Must NOT uint8-truncate 257 -> 1! */
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,FOC_CAP_PARAM", 17u) == 0);

    make_cmd("FOC_RPM,2500,0,4", cmd, sizeof(cmd)); /* Hybrid observer sensor=4 */
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_RPM", 10u) == 0 && sm.foc.sensor_mode == ESC_FOC_SENSOR_HYBRID);

    /* 0V benchmark MUST be rejected while motor is active (ERR,FOC_PERF_BUSY) */
    make_cmd("FOC_PERF,2", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,FOC_PERF_BUSY", 17u) == 0);

    /* NVM save MUST be rejected while motor is active (ERR,NVM_BUSY) */
    make_cmd("FOC_SAVE", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,NVM_BUSY", 12u) == 0);

    /* v3.6 protocol checks: FOC_POS, FOC_POS_ZERO, FOC_POS_CFG, FOC_POS_INFO */
    esc_proto_handle_line("STOP", &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    /* Uncalibrated MT6701 MUST reject FOC_POS */
    sm.foc.par.enc_calibrated = false;
    make_cmd("FOC_POS,90000", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,FOC_POS_REJECT", 18u) == 0);

    /* Configure position gains & validate range checks */
    make_cmd("FOC_POS_CFG,3000,500,60,1800", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_POS_CFG", 14u) == 0);
    assert(sm.foc.par.pos_kp_rpm_deg > 2.99f && sm.foc.par.pos_max_rpm > 1799.0f);

    make_cmd("FOC_POS_CFG,3000,500,60,9000", cmd, sizeof(cmd)); /* max_rpm > 6000 rejected */
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,FOC_POS_CFG_RANGE", 21u) == 0);

    /* Calibrated MT6701 accepts signed multi-turn FOC_POS, FOC_POS_INFO, and FOC_POS_ZERO */
    sm.foc.par.enc_calibrated = true;
    make_cmd("FOC_POS,-180500", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_POS", 10u) == 0 && sm.foc.state == ESC_FOC_CLOSED_POS);
    assert(sm.foc.sensor_mode == ESC_FOC_SENSOR_MT6701);

    make_cmd("FOC_POS_INFO", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strstr(resp, "OK,POS_INFO,") != NULL && strstr(resp, ",-180500,") != NULL);

    make_cmd("FOC_POS_ZERO", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_POS_ZERO", 15u) == 0);

    /* v3.7 protocol checks: FOC_ID_SQ, FOC_TRAJ (Trap+Sin), STEP6_TRAJ, and TRJ formatter */
    esc_proto_handle_line("STOP", &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    make_cmd("FOC_ID_SQ,1500,100", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_ID_SQ", 12u) == 0 && sm.foc.state == ESC_FOC_ID_SQUARE);

    esc_proto_handle_line("STOP", &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    make_cmd("FOC_ID_SQ,1500,100000", cmd, sizeof(cmd)); /* 100 kHz out-of-range MUST be rejected */
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,FOC_ID_SQ_REJECT", 20u) == 0);

    make_cmd("FOC_TRAJ,1,360000,180,100", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_TRAJ", 11u) == 0 && sm.foc.state == ESC_FOC_CLOSED_POS && sm.foc.traj_type == 1u);

    make_cmd("FOC_TRAJ,2,360000,500,0", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_TRAJ", 11u) == 0 && sm.foc.traj_type == 2u && sm.foc.traj_ff_gain < 0.01f);

    make_cmd("STEP6_TRAJ,1,360000,180,100", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 849u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,STEP6_TRAJ", 13u) == 0 && sm.foc.state == ESC_FOC_STEP6_POS);

    char trj_line[160];
    assert(esc_proto_format_traj(900u, &sm.foc, trj_line, sizeof(trj_line)) > 0u);
    assert(strncmp(trj_line, "TRJ,900,", 8u) == 0);

    /* v3.8 protocol checks: FOC_CAL_COGGING, FOC_COG_EN, FOC_COG_INFO, FOC_COG_GET */
    esc_proto_handle_line("STOP", &sm, &meas, &cal, 900u, &sc_hooks, resp, sizeof(resp));
    make_cmd("FOC_COG_EN,1", cmd, sizeof(cmd)); /* Must reject before calibration */
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 900u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,FOC_COG_NOT_CAL", 19u) == 0);

    make_cmd("FOC_CAL_COGGING", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 900u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_CAL_COGGING", 18u) == 0 && sm.foc.state == ESC_FOC_CAL_COGGING);

    make_cmd("FOC_COG_INFO", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 900u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,COG_INFO,", 12u) == 0);

    make_cmd("FOC_COG_GET,0", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 900u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,COG_BIN,0,", 13u) == 0);

    make_cmd("FOC_COG_GET,250", cmd, sizeof(cmd)); /* >248 rejected */
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 900u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,FOC_COG_GET_RANGE", 21u) == 0);

    /* v3.9 protocol checks: Persistent Home (FOC_HOME_SET/INFO), FOC_CHIME, FOC_BOOTSONG, 12V auto-chime */
    esc_proto_handle_line("STOP", &sm, &meas, &cal, 905u, &sc_hooks, resp, sizeof(resp));
    esc_foc_sync_encoder_idle(&sm.foc, 2.22f, true);
    make_cmd("FOC_HOME_SET", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 910u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_HOME_SET,", 16u) == 0 && sm.foc.par.home_calibrated);

    make_cmd("FOC_HOME_INFO", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 910u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,HOME_INFO,1,", 15u) == 0);

    make_cmd("FOC_BOOTSONG,2", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 910u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_BOOTSONG,2", 17u) == 0 && sm.boot_song_id == 2);

    make_cmd("FOC_BOOTSONG,-1", cmd, sizeof(cmd)); /* Mute allowed */
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 910u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_BOOTSONG,-1", 18u) == 0 && sm.boot_song_id == -1);

    make_cmd("FOC_BOOTSONG,9", cmd, sizeof(cmd)); /* Out of range rejected */
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 910u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,FOC_BOOTSONG_PARAM", 22u) == 0);

    make_cmd("FOC_CHIME,9", cmd, sizeof(cmd)); /* Invalid song rejected */
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 910u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,FOC_CHIME_PARAM", 19u) == 0);

    make_cmd("FOC_CHIME,1", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 910u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_CHIME,1", 14u) == 0 && sm.foc.state == ESC_FOC_CHIME);

    /* Motor command while chiming cleanly overrides chime instead of rejecting! */
    make_cmd("FOC_POS,90000", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 915u, &sc_hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,FOC_POS", 10u) == 0 && sm.foc.state == ESC_FOC_CLOSED_POS);
    esc_proto_handle_line("STOP", &sm, &meas, &cal, 920u, &sc_hooks, resp, sizeof(resp));

    /* Standalone 12V boot auto-chime (NO USB PING, survives >600ms watchdog, re-arms on 12V unplug) */
    {
        esc_safety_t s_boot;
        esc_safety_init(&s_boot, 0u);
        esc_safety_enable_boot_chime(&s_boot, true, 0); /* Song 0: 1.08 s startup fanfare */
        esc_meas_t m12 = {0};
        m12.v_bus_mv   = 12000u;
        uint32_t t     = 0u;
        for (int k = 0; k < 72; ++k) { /* 360 ms settle @ 5 ms/tick -> fires at 350 ms! */
            t += 5u;
            esc_safety_tick(&s_boot, &m12, t, 5u);
        }
        assert(s_boot.mode == ESC_MODE_FOC && s_boot.foc.state == ESC_FOC_CHIME);
        /* Run 1.3 s standalone WITHOUT USB heartbeat -> MUST NOT trip WATCHDOG, self-completes to IDLE */
        for (int k = 0; k < 260; ++k) {
            t += 5u;
            esc_safety_tick(&s_boot, &m12, t, 5u);
            assert(s_boot.fault_mask == ESC_FAULT_NONE);
        }
        assert(s_boot.mode == ESC_MODE_IDLE && s_boot.foc.state == ESC_FOC_IDLE);
        /* Stays IDLE while 12V stays plugged; unplug (<5V) then replug (12V 350ms) re-triggers! */
        esc_meas_t m0 = {0};
        m0.v_bus_mv   = 0u;
        t += 5u;
        esc_safety_tick(&s_boot, &m0, t, 5u);
        for (int k = 0; k < 72; ++k) {
            t += 5u;
            esc_safety_tick(&s_boot, &m12, t, 5u);
        }
        assert(s_boot.mode == ESC_MODE_FOC && s_boot.foc.state == ESC_FOC_CHIME);
        esc_safety_estop(&s_boot);
        assert(s_boot.mode == ESC_MODE_IDLE && s_boot.foc.state == ESC_FOC_IDLE);
    }

    /* Shoot-through PAIR still trips FAULT_SHOOT_THROUGH_REQ */
    esc_proto_handle_line("STOP", &sm, &meas, &cal, 850u, &hooks, resp, sizeof(resp));
    make_cmd("PAIR,U,U,500", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 860u, &hooks, resp, sizeof(resp));
    assert(sm.mode == ESC_MODE_FAULT && (sm.fault_mask & ESC_FAULT_SHOOT_THROUGH_REQ) != 0u);
}

int main(void)
{
    test_foc_protocol_and_safety();
    printf("PASS: test_esc_foc_safety_proto (FOC v3 + v1 compat protocol & safety)\n");
    return 0;
}
