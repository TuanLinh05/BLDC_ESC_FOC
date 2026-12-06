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

    /* INFO returns 3.3.0-foc-f401 */
    make_cmd("INFO", cmd, sizeof(cmd));
    assert(esc_proto_handle_line(cmd, &sm, &meas, &cal, 10u, &hooks, resp, sizeof(resp)) > 0u);
    assert(strstr(resp, "3.3.0-foc-f401") != NULL);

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
