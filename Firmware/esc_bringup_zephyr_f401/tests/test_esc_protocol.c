#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "esc_protocol.h"

typedef struct {
    int      cal_calls;
    uint16_t stream_ms;
} test_hooks_ctx_t;

static void on_cal(void *ctx)
{
    ((test_hooks_ctx_t *)ctx)->cal_calls++;
}

static void on_stream(void *ctx, uint16_t period_ms)
{
    ((test_hooks_ctx_t *)ctx)->stream_ms = period_ms;
}

static void make_cmd(const char *payload, char *out, size_t cap)
{
    size_t n = esc_proto_wrap_frame(payload, out, cap);
    assert(n > 0u);
    /* Strip trailing newline as rx thread does */
    if (n > 0u && out[n - 1u] == '\n') {
        out[n - 1u] = '\0';
    }
}

static void test_crc8_and_framing(void)
{
    const char *s   = "PING";
    uint8_t     crc = esc_crc8((const uint8_t *)s, strlen(s));
    char        framed[64];
    char        payload[64];

    size_t n = esc_proto_wrap_frame(s, framed, sizeof(framed));
    assert(n == strlen(s) + 4u); /* *XX\n */
    framed[n - 1u] = '\0';

    int plen = esc_proto_verify_frame(framed, payload, sizeof(payload));
    assert(plen == 4);
    assert(strcmp(payload, "PING") == 0);

    /* Corrupt one hex char -> rejected */
    framed[n - 2u] = (framed[n - 2u] == '0') ? '1' : '0';
    assert(esc_proto_verify_frame(framed, payload, sizeof(payload)) < 0);

    /* Bare STOP without CRC is ALWAYS accepted for emergency safety */
    assert(esc_proto_verify_frame("STOP", payload, sizeof(payload)) == 4);
    assert(strcmp(payload, "STOP") == 0);

    /* Non-STOP command without CRC is rejected */
    assert(esc_proto_verify_frame("PHASE,U,HI,500", payload, sizeof(payload)) < 0);
    (void)crc;
}

static void test_command_dispatch_and_safety(void)
{
    esc_safety_t sm;
    esc_cal_t    cal;
    esc_meas_t   meas = {0};
    meas.v_bus_mv     = 12000u;

    esc_safety_init(&sm, 0u);
    esc_cal_init_default(&cal, 3300u);

    test_hooks_ctx_t hctx  = {0, 50u};
    esc_proto_hooks_t hooks = {on_cal, on_stream, &hctx};

    char cmd[96];
    char resp[192];
    char payload[192];

    /* PING */
    make_cmd("PING", cmd, sizeof(cmd));
    assert(esc_proto_handle_line(cmd, &sm, &meas, &cal, 10u, &hooks, resp, sizeof(resp)) > 0u);
    resp[strlen(resp) - 1u] = '\0';
    assert(esc_proto_verify_frame(resp, payload, sizeof(payload)) > 0);
    assert(strcmp(payload, "OK,PING") == 0);

    /* PHASE,U,HI,500 */
    make_cmd("PHASE,U,HI,500", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 20u, &hooks, resp, sizeof(resp));
    assert(sm.mode == ESC_MODE_STATIC);
    assert(sm.static_phase[ESC_PHASE_U] == ESC_DRIVE_HI);

    /* Bare STOP immediately turns everything OFF */
    esc_proto_handle_line("STOP", &sm, &meas, &cal, 25u, &hooks, resp, sizeof(resp));
    assert(sm.mode == ESC_MODE_IDLE);
    assert(sm.static_phase[ESC_PHASE_U] == ESC_DRIVE_OFF);

    /* PAIR,U,U,500 -> shoot-through rejected & fault latched */
    make_cmd("PAIR,U,U,500", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 30u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,", 4u) == 0);
    assert(sm.mode == ESC_MODE_FAULT);

    /* CLEAR */
    make_cmd("CLEAR", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 35u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,", 3u) == 0);
    assert(sm.mode == ESC_MODE_IDLE);

    /* CAL_ZERO hook triggered only in IDLE */
    make_cmd("CAL_ZERO", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 40u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,", 3u) == 0);
    assert(hctx.cal_calls == 1);

    /* STREAM,20 */
    make_cmd("STREAM,20", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 45u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,", 3u) == 0);
    assert(hctx.stream_ms == 20u);

    /* INFO */
    make_cmd("INFO", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 50u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "OK,INFO,", 8u) == 0);

    /* Negative & overflow numbers MUST be rejected (prevents strtoul wrap-around!) */
    make_cmd("PHASE,U,HI,-500", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 55u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,", 4u) == 0);
    assert(sm.mode == ESC_MODE_IDLE);

    make_cmd("PHASE,U,HI,99999999999", cmd, sizeof(cmd));
    esc_proto_handle_line(cmd, &sm, &meas, &cal, 56u, &hooks, resp, sizeof(resp));
    assert(strncmp(resp, "ERR,", 4u) == 0);
    assert(sm.mode == ESC_MODE_IDLE);
}

static void test_telemetry_format(void)
{
    esc_safety_t     sm;
    esc_raw_sample_t raw  = {0};
    esc_meas_t       meas = {0};
    esc_safety_init(&sm, 0u);
    raw.vdda_mv   = 3305u;
    raw.zcd_mask  = 0x05u;
    raw.raw[4]    = 2882u;
    meas.v_bus_mv = 12005u;
    meas.i_total_ma = 20;

    char line[256];
    size_t n = esc_proto_format_telemetry(1234u, &sm, &raw, &meas, line, sizeof(line));
    assert(n > 20u);
    assert(line[n - 1u] == '\n');
    line[n - 1u] = '\0';

    char payload[256];
    assert(esc_proto_verify_frame(line, payload, sizeof(payload)) > 0);
    assert(strncmp(payload, "TEL,1234,0,00,00,05,", 20u) == 0);
}

int main(void)
{
    test_crc8_and_framing();
    test_command_dispatch_and_safety();
    test_telemetry_format();
    printf("PASS: test_esc_protocol (3 suites)\n");
    return 0;
}
