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

static void test_sensorless_commands_and_telemetry(void)
{
    esc_safety_t sm;
    esc_cal_t    cal;
    esc_meas_t   meas = {0};
    meas.v_bus_mv     = 12000u;

    esc_safety_init(&sm, 0u);
    esc_cal_init_default(&cal, 3300u);

    char cmd[128];
    char resp[192];
    char payload[192];

    /* SL_CFG live tuning */
    make_cmd("SL_CFG,7,95,300,130,22000,1800,20,3,6", cmd, sizeof(cmd));
    assert(esc_proto_handle_line(cmd, &sm, &meas, &cal, 10u, 10000u, NULL, resp, sizeof(resp)) > 0u);
    assert(strncmp(resp, "OK,SL_CFG", 9u) == 0);
    assert(sm.sl.par.align_duty_pm == 95u && sm.sl.par.advance_deg == 6u);

    /* SL_PI live tuning */
    make_cmd("SL_PI,30,100", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 15u, 15000u, NULL, resp, sizeof(resp));
    assert(strncmp(resp, "OK,SL_PI", 8u) == 0);
    assert(sm.sl.par.pi_kp_milli == 30u && sm.sl.par.pi_ki_milli == 100u);

    /* SL_START,200,0 (20% duty, CW) */
    make_cmd("SL_START,200,0", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 20u, 20000u, NULL, resp, sizeof(resp));
    assert(strncmp(resp, "OK,SL_START", 11u) == 0);
    assert(sm.mode == ESC_MODE_SENSORLESS);
    assert(sm.sl.target_duty_pm == 200u);

    /* Format SL telemetry line and verify CRC + fields */
    size_t n = esc_proto_format_sensorless(1234u, &sm.sl, resp, sizeof(resp));
    assert(n > 15u);
    resp[n - 1u] = '\0';
    assert(esc_proto_verify_frame(resp, payload, sizeof(payload)) > 0);
    assert(strncmp(payload, "SL,1234,1,0,0,", 14u) == 0);

    /* SL_RPM,3000,0 */
    make_cmd("SL_RPM,3000,0", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 30u, 30000u, NULL, resp, sizeof(resp));
    assert(strncmp(resp, "OK,SL_RPM", 9u) == 0);
    assert(sm.sl.pi_mode == true && sm.sl.target_rpm == 3000u);

    /* Reject negative arguments */
    make_cmd("SL_START,-100,0", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 35u, 35000u, NULL, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,", 4u) == 0);

    /* Bare STOP cuts cleanly */
    esc_proto_handle_line("STOP", &sm, &meas, &cal, 40u, 40000u, NULL, resp, sizeof(resp));
    assert(sm.mode == ESC_MODE_IDLE && sm.sl.state == ESC_SL_IDLE);

    /* Backward-compatibility checks for v1 bring-up commands + INFO version */
    make_cmd("INFO", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 45u, 45000u, NULL, resp, sizeof(resp));
    assert(strstr(resp, "2.5.0-sensorless-f401") != NULL);

    make_cmd("PHASE,U,HI,500", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 50u, 50000u, NULL, resp, sizeof(resp));
    assert(strncmp(resp, "OK,PHASE", 8u) == 0 && sm.mode == ESC_MODE_STATIC);

    make_cmd("PWM,ALL,200,20000,1000", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 55u, 55000u, NULL, resp, sizeof(resp));
    assert(strncmp(resp, "OK,PWM", 6u) == 0 && sm.mode == ESC_MODE_PWM);

    make_cmd("STEP6,100,40,0", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 60u, 60000u, NULL, resp, sizeof(resp));
    assert(strncmp(resp, "OK,STEP6", 8u) == 0 && sm.mode == ESC_MODE_STEP6);

    /* Bad CRC must be rejected */
    esc_proto_handle_line("SL_START,200,0*FF", &sm, &meas, &cal, 65u, 65000u, NULL, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,CRC", 7u) == 0);
}

int main(void)
{
    test_sensorless_commands_and_telemetry();
    printf("PASS: test_esc_protocol (Sensorless v2 + v1 compat commands & telemetry)\n");
    return 0;
}
