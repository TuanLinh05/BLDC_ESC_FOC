#include "esc_protocol.h"

#include <stdio.h>
#include <string.h>

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'A' && c <= 'F') {
        return 10 + (c - 'A');
    }
    if (c >= 'a' && c <= 'f') {
        return 10 + (c - 'a');
    }
    return -1;
}

static int parse_phase_char(const char *tok, esc_phase_id_t *out)
{
    if (tok == NULL || out == NULL || tok[0] == '\0' || tok[1] != '\0') {
        return -1;
    }
    if (tok[0] == 'U' || tok[0] == 'u') {
        *out = ESC_PHASE_U;
        return 0;
    }
    if (tok[0] == 'V' || tok[0] == 'v') {
        *out = ESC_PHASE_V;
        return 0;
    }
    if (tok[0] == 'W' || tok[0] == 'w') {
        *out = ESC_PHASE_W;
        return 0;
    }
    return -1;
}

/* Strict digit-only unsigned 32-bit parser (rejects negative signs & overflow). */
static int parse_u32(const char *tok, uint32_t *out)
{
    if (tok == NULL || tok[0] < '0' || tok[0] > '9' || out == NULL) {
        return -1;
    }
    uint64_t acc = 0u;
    for (const char *p = tok; *p != '\0'; ++p) {
        if (*p < '0' || *p > '9') {
            return -1;
        }
        acc = acc * 10ULL + (uint64_t)(*p - '0');
        if (acc > 0xFFFFFFFFULL) {
            return -1;
        }
    }
    *out = (uint32_t)acc;
    return 0;
}

static int split_tokens(char *buf, char *tokens[], int max_tokens)
{
    int   count = 0;
    char *p     = buf;
    while (count < max_tokens) {
        tokens[count++] = p;
        char *comma     = strchr(p, ',');
        if (comma == NULL) {
            break;
        }
        *comma = '\0';
        p      = comma + 1;
    }
    return count;
}

uint8_t esc_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0x00u;
    if (data == NULL) {
        return crc;
    }
    for (size_t i = 0u; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t b = 0u; b < 8u; ++b) {
            if ((crc & 0x80u) != 0u) {
                crc = (uint8_t)((crc << 1) ^ 0x07u);
            } else {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

int esc_proto_verify_frame(const char *line, char *payload_out, size_t payload_cap)
{
    if (line == NULL || payload_out == NULL || payload_cap < 2u) {
        return -1;
    }

    size_t len = strlen(line);
    while (len > 0u && (line[len - 1u] == '\r' || line[len - 1u] == '\n')) {
        len--;
    }
    if (len == 0u) {
        return -1;
    }

    /* Emergency shortcut: bare "STOP" always accepted */
    if (len == 4u && strncmp(line, "STOP", 4u) == 0) {
        if (payload_cap <= 4u) {
            return -1;
        }
        memcpy(payload_out, "STOP", 5u);
        return 4;
    }

    if (len < 4u || line[len - 3u] != '*') {
        return -1;
    }

    int hi = hex_nibble(line[len - 2u]);
    int lo = hex_nibble(line[len - 1u]);
    if (hi < 0 || lo < 0) {
        return -1;
    }

    size_t  plen     = len - 3u;
    uint8_t expected = (uint8_t)((hi << 4) | lo);
    uint8_t actual   = esc_crc8((const uint8_t *)line, plen);
    if (actual != expected || plen >= payload_cap) {
        return -1;
    }

    memcpy(payload_out, line, plen);
    payload_out[plen] = '\0';
    return (int)plen;
}

size_t esc_proto_wrap_frame(const char *payload_in, char *out_buf, size_t out_cap)
{
    if (payload_in == NULL || out_buf == NULL) {
        return 0u;
    }
    size_t plen = strlen(payload_in);
    if (plen + 5u > out_cap) {
        return 0u;
    }

    uint8_t crc = esc_crc8((const uint8_t *)payload_in, plen);
    int     n   = snprintf(out_buf, out_cap, "%s*%02X\n", payload_in, (unsigned)crc);
    if (n < 0 || (size_t)n >= out_cap) {
        return 0u;
    }
    return (size_t)n;
}

static size_t reply(const char *msg, char *resp_buf, size_t resp_cap)
{
    return esc_proto_wrap_frame(msg, resp_buf, resp_cap);
}

size_t esc_proto_handle_line(const char *line, esc_safety_t *sm, const esc_meas_t *meas,
                             const esc_cal_t *cal, uint32_t now_ms, uint32_t now_us,
                             const esc_proto_hooks_t *hooks,
                             char *resp_buf, size_t resp_cap)
{
    if (line == NULL || sm == NULL || resp_buf == NULL || resp_cap < 16u) {
        return 0u;
    }

    char payload[160];
    int  plen = esc_proto_verify_frame(line, payload, sizeof(payload));
    if (plen < 0) {
        return reply("ERR,CRC", resp_buf, resp_cap);
    }

    char *tok[12];
    int   ntok = split_tokens(payload, tok, 12);
    if (ntok <= 0) {
        return reply("ERR,EMPTY", resp_buf, resp_cap);
    }

    const char *cmd = tok[0];

    if (strcmp(cmd, "STOP") == 0) {
        esc_safety_estop(sm);
        return reply("OK,STOP", resp_buf, resp_cap);
    }

    if (strcmp(cmd, "PING") == 0) {
        esc_safety_heartbeat(sm, now_ms);
        return reply("OK,PING", resp_buf, resp_cap);
    }

    if (strcmp(cmd, "CLEAR") == 0) {
        if (esc_safety_clear_fault(sm, meas, now_ms) == 0) {
            return reply("OK,CLEAR", resp_buf, resp_cap);
        }
        return reply("ERR,CLEAR_UNSAFE", resp_buf, resp_cap);
    }

    if (strcmp(cmd, "INFO") == 0) {
        char info[160];
        (void)snprintf(info, sizeof(info),
                       "OK,INFO,%s,%u,%u,%u,%u,%u,%u,%u,%u,%u",
                       ESC_FW_VERSION_STR,
                       (unsigned)sm->limits.imax_ma,
                       (unsigned)sm->limits.vmin_mv,
                       (unsigned)sm->limits.vmax_mv,
                       (unsigned)sm->limits.max_duty_permille,
                       (unsigned)(cal ? cal->calibrated : 0u),
                       (unsigned)(cal ? cal->zero_mv[0] : 1650u),
                       (unsigned)(cal ? cal->zero_mv[1] : 1650u),
                       (unsigned)(cal ? cal->zero_mv[2] : 1650u),
                       (unsigned)(cal ? cal->zero_mv[3] : 1650u));
        return reply(info, resp_buf, resp_cap);
    }

    if (strcmp(cmd, "PHASE") == 0) {
        if (ntok != 4) {
            return reply("ERR,PHASE_ARGS", resp_buf, resp_cap);
        }
        esc_phase_id_t    ph = ESC_PHASE_U;
        esc_phase_drive_t dr = ESC_DRIVE_OFF;
        uint32_t          ms = 0u;
        if (parse_phase_char(tok[1], &ph) != 0 || parse_u32(tok[3], &ms) != 0) {
            return reply("ERR,PHASE_PARAM", resp_buf, resp_cap);
        }
        if (strcmp(tok[2], "OFF") == 0) {
            dr = ESC_DRIVE_OFF;
        } else if (strcmp(tok[2], "HI") == 0) {
            dr = ESC_DRIVE_HI;
        } else if (strcmp(tok[2], "LO") == 0) {
            dr = ESC_DRIVE_LO;
        } else {
            return reply("ERR,PHASE_DRIVE", resp_buf, resp_cap);
        }
        if (esc_safety_cmd_phase(sm, ph, dr, ms, meas, now_ms) == 0) {
            return reply("OK,PHASE", resp_buf, resp_cap);
        }
        return reply("ERR,PHASE_REJECT", resp_buf, resp_cap);
    }

    if (strcmp(cmd, "PAIR") == 0) {
        if (ntok != 4) {
            return reply("ERR,PAIR_ARGS", resp_buf, resp_cap);
        }
        esc_phase_id_t hi_ph = ESC_PHASE_U;
        esc_phase_id_t lo_ph = ESC_PHASE_V;
        uint32_t       ms    = 0u;
        if (parse_phase_char(tok[1], &hi_ph) != 0 ||
            parse_phase_char(tok[2], &lo_ph) != 0 ||
            parse_u32(tok[3], &ms) != 0) {
            return reply("ERR,PAIR_PARAM", resp_buf, resp_cap);
        }
        if (esc_safety_cmd_pair(sm, hi_ph, lo_ph, ms, meas, now_ms) == 0) {
            return reply("OK,PAIR", resp_buf, resp_cap);
        }
        return reply("ERR,PAIR_REJECT", resp_buf, resp_cap);
    }

    if (strcmp(cmd, "PWM") == 0) {
        if (ntok != 5) {
            return reply("ERR,PWM_ARGS", resp_buf, resp_cap);
        }
        uint8_t  mask = 0u;
        uint32_t duty = 0u;
        uint32_t freq = 0u;
        uint32_t dt   = 0u;
        if (strcmp(tok[1], "ALL") == 0) {
            mask = 0x07u;
        } else if (strcmp(tok[1], "OFF") == 0) {
            mask = 0x00u;
        } else {
            esc_phase_id_t ph = ESC_PHASE_U;
            if (parse_phase_char(tok[1], &ph) != 0) {
                return reply("ERR,PWM_PHASE", resp_buf, resp_cap);
            }
            mask = (uint8_t)(1u << (uint8_t)ph);
        }
        if (parse_u32(tok[2], &duty) != 0 ||
            parse_u32(tok[3], &freq) != 0 ||
            parse_u32(tok[4], &dt) != 0) {
            return reply("ERR,PWM_PARAM", resp_buf, resp_cap);
        }
        if (esc_safety_cmd_pwm(sm, mask, (uint16_t)duty, freq, (uint16_t)dt, meas, now_ms) == 0) {
            return reply("OK,PWM", resp_buf, resp_cap);
        }
        return reply("ERR,PWM_REJECT", resp_buf, resp_cap);
    }

    if (strcmp(cmd, "STEP6") == 0) {
        if (ntok != 4) {
            return reply("ERR,STEP6_ARGS", resp_buf, resp_cap);
        }
        uint32_t duty    = 0u;
        uint32_t step_ms = 0u;
        uint32_t dir     = 0u;
        if (parse_u32(tok[1], &duty) != 0 ||
            parse_u32(tok[2], &step_ms) != 0 ||
            parse_u32(tok[3], &dir) != 0) {
            return reply("ERR,STEP6_PARAM", resp_buf, resp_cap);
        }
        if (esc_safety_cmd_step6(sm, (uint16_t)duty, (uint16_t)step_ms, (uint8_t)dir, meas,
                                 now_ms) == 0) {
            return reply("OK,STEP6", resp_buf, resp_cap);
        }
        return reply("ERR,STEP6_REJECT", resp_buf, resp_cap);
    }

    if (strcmp(cmd, "SL_START") == 0) {
        if (ntok != 3) {
            return reply("ERR,SL_START_ARGS", resp_buf, resp_cap);
        }
        uint32_t duty = 0u;
        uint32_t dir  = 0u;
        if (parse_u32(tok[1], &duty) != 0 || parse_u32(tok[2], &dir) != 0 || dir > 1u) {
            return reply("ERR,SL_START_PARAM", resp_buf, resp_cap);
        }
        if (esc_safety_cmd_sl_duty(sm, (uint16_t)duty, (uint8_t)dir, meas, now_ms, now_us) == 0) {
            if (duty > 0u && hooks != NULL && hooks->on_sl_started != NULL) {
                hooks->on_sl_started(hooks->ctx);
            }
            return reply("OK,SL_START", resp_buf, resp_cap);
        }
        return reply("ERR,SL_START_REJECT", resp_buf, resp_cap);
    }

    if (strcmp(cmd, "SL_RPM") == 0) {
        if (ntok != 3) {
            return reply("ERR,SL_RPM_ARGS", resp_buf, resp_cap);
        }
        uint32_t rpm = 0u;
        uint32_t dir = 0u;
        if (parse_u32(tok[1], &rpm) != 0 || parse_u32(tok[2], &dir) != 0 || dir > 1u) {
            return reply("ERR,SL_RPM_PARAM", resp_buf, resp_cap);
        }
        if (esc_safety_cmd_sl_rpm(sm, rpm, (uint8_t)dir, meas, now_ms, now_us) == 0) {
            if (rpm > 0u && hooks != NULL && hooks->on_sl_started != NULL) {
                hooks->on_sl_started(hooks->ctx);
            }
            return reply("OK,SL_RPM", resp_buf, resp_cap);
        }
        return reply("ERR,SL_RPM_REJECT", resp_buf, resp_cap);
    }

    if (strcmp(cmd, "SL_CFG") == 0) {
        if (ntok != 10) {
            return reply("ERR,SL_CFG_ARGS", resp_buf, resp_cap);
        }
        uint32_t vals[9];
        for (int i = 0; i < 9; ++i) {
            if (parse_u32(tok[i + 1], &vals[i]) != 0) {
                return reply("ERR,SL_CFG_PARAM", resp_buf, resp_cap);
            }
        }
        esc_sl_params_t cand = sm->sl.par;
        cand.pole_pairs    = (uint8_t)vals[0];
        cand.align_duty_pm = (uint16_t)vals[1];
        cand.align_ms      = (uint16_t)vals[2];
        cand.ramp_duty_pm  = (uint16_t)vals[3];
        cand.ramp_start_us = vals[4];
        cand.ramp_end_us   = vals[5];
        cand.blanking_pct  = (uint8_t)vals[6];
        cand.zcd_filter    = (uint8_t)vals[7];
        cand.advance_deg   = (uint8_t)vals[8];
        if (vals[0] > 255u || vals[1] > 65535u || vals[2] > 65535u ||
            vals[3] > 65535u || vals[6] > 255u || vals[7] > 255u || vals[8] > 255u ||
            esc_sl_params_validate(&cand) != 0) {
            return reply("ERR,SL_CFG_RANGE", resp_buf, resp_cap);
        }
        sm->sl.par = cand;
        return reply("OK,SL_CFG", resp_buf, resp_cap);
    }

    if (strcmp(cmd, "SL_PI") == 0) {
        if (ntok != 3) {
            return reply("ERR,SL_PI_ARGS", resp_buf, resp_cap);
        }
        uint32_t kp = 0u;
        uint32_t ki = 0u;
        if (parse_u32(tok[1], &kp) != 0 || parse_u32(tok[2], &ki) != 0) {
            return reply("ERR,SL_PI_PARAM", resp_buf, resp_cap);
        }
        esc_sl_params_t cand = sm->sl.par;
        cand.pi_kp_milli = (uint16_t)kp;
        cand.pi_ki_milli = (uint16_t)ki;
        if (kp > 5000u || ki > 20000u || esc_sl_params_validate(&cand) != 0) {
            return reply("ERR,SL_PI_RANGE", resp_buf, resp_cap);
        }
        sm->sl.par = cand;
        return reply("OK,SL_PI", resp_buf, resp_cap);
    }

    if (strcmp(cmd, "LIMIT") == 0) {
        if (ntok != 5) {
            return reply("ERR,LIMIT_ARGS", resp_buf, resp_cap);
        }
        uint32_t imax = 0u, vmin = 0u, vmax = 0u, max_duty = 0u;
        if (parse_u32(tok[1], &imax) != 0 || parse_u32(tok[2], &vmin) != 0 ||
            parse_u32(tok[3], &vmax) != 0 || parse_u32(tok[4], &max_duty) != 0) {
            return reply("ERR,LIMIT_PARAM", resp_buf, resp_cap);
        }
        esc_limits_t lim      = sm->limits;
        lim.imax_ma           = imax;
        lim.vmin_mv           = vmin;
        lim.vmax_mv           = vmax;
        lim.max_duty_permille = (uint16_t)max_duty;
        if (esc_safety_set_limits(sm, &lim) == 0) {
            return reply("OK,LIMIT", resp_buf, resp_cap);
        }
        return reply("ERR,LIMIT_RANGE", resp_buf, resp_cap);
    }

    if (strcmp(cmd, "CAL_ZERO") == 0) {
        if (sm->mode != ESC_MODE_IDLE) {
            return reply("ERR,CAL_NOT_IDLE", resp_buf, resp_cap);
        }
        if (hooks != NULL && hooks->on_cal_zero_req != NULL) {
            hooks->on_cal_zero_req(hooks->ctx);
        }
        return reply("OK,CAL_START", resp_buf, resp_cap);
    }

    if (strcmp(cmd, "STREAM") == 0) {
        if (ntok != 2) {
            return reply("ERR,STREAM_ARGS", resp_buf, resp_cap);
        }
        uint32_t period = 0u;
        if (parse_u32(tok[1], &period) != 0 || (period != 0u && (period < 20u || period > 1000u))) {
            return reply("ERR,STREAM_RANGE", resp_buf, resp_cap);
        }
        if (hooks != NULL && hooks->on_stream_period_set != NULL) {
            hooks->on_stream_period_set(hooks->ctx, (uint16_t)period);
        }
        return reply("OK,STREAM", resp_buf, resp_cap);
    }

    return reply("ERR,UNKNOWN", resp_buf, resp_cap);
}

size_t esc_proto_format_telemetry(uint32_t t_ms, const esc_safety_t *sm,
                                  const esc_raw_sample_t *raw, const esc_meas_t *meas,
                                  char *out_buf, size_t out_cap)
{
    if (sm == NULL || raw == NULL || meas == NULL || out_buf == NULL) {
        return 0u;
    }

    esc_hw_cmd_t hw;
    esc_safety_get_hw_cmd(sm, &hw);

    char payload[220];
    int  n = snprintf(
        payload, sizeof(payload),
        "TEL,%u,%u,%02X,%02X,%02X,%u,%u,%u,%u,%u,%u,%u,%u,%u,%d,%d,%d,%d,%u,%u,%u,%u",
        (unsigned)t_ms,
        (unsigned)sm->mode,
        (unsigned)(sm->fault_mask & 0xFFu),
        (unsigned)hw.fet_mask,
        (unsigned)(raw->zcd_mask & 0x07u),
        (unsigned)raw->raw[0], (unsigned)raw->raw[1], (unsigned)raw->raw[2], (unsigned)raw->raw[3],
        (unsigned)raw->raw[4], (unsigned)raw->raw[5], (unsigned)raw->raw[6], (unsigned)raw->raw[7],
        (unsigned)raw->vdda_mv,
        (int)meas->i_phase_ma[0], (int)meas->i_phase_ma[1], (int)meas->i_phase_ma[2],
        (int)meas->i_total_ma,
        (unsigned)meas->v_bus_mv,
        (unsigned)meas->v_phase_mv[0], (unsigned)meas->v_phase_mv[1], (unsigned)meas->v_phase_mv[2]);

    if (n < 0 || (size_t)n >= sizeof(payload)) {
        return 0u;
    }
    return esc_proto_wrap_frame(payload, out_buf, out_cap);
}

size_t esc_proto_format_sensorless(uint32_t t_ms, const esc_sl_t *sl,
                                   char *out_buf, size_t out_cap)
{
    if (sl == NULL || out_buf == NULL) {
        return 0u;
    }

    char payload[160];
    int  n = snprintf(
        payload, sizeof(payload),
        "SL,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u",
        (unsigned)t_ms,
        (unsigned)sl->state,
        (unsigned)(sl->step_idx % 6u),
        (unsigned)(sl->dir ? 1u : 0u),
        (unsigned)sl->active_duty_pm,
        (unsigned)sl->t_step_us,
        (unsigned)esc_sl_get_erpm(sl),
        (unsigned)esc_sl_get_rpm(sl),
        (unsigned)sl->target_rpm,
        (unsigned)sl->zcd_lock_streak,
        (unsigned)sl->zcd_miss_streak,
        (unsigned)(sl->pi_mode ? 1u : 0u));

    if (n < 0 || (size_t)n >= sizeof(payload)) {
        return 0u;
    }
    return esc_proto_wrap_frame(payload, out_buf, out_cap);
}
