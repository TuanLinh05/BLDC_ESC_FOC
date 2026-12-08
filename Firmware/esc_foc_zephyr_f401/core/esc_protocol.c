#include "esc_protocol.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "esc_chime.h"
#include "esc_foc_math.h"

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

static int parse_i32(const char *tok, int32_t *out)
{
    if (tok == NULL || out == NULL || tok[0] == '\0') {
        return -1;
    }
    bool        neg = false;
    const char *p   = tok;
    if (*p == '-') {
        neg = true;
        p++;
    } else if (*p == '+') {
        p++;
    }
    uint32_t mag = 0u;
    if (parse_u32(p, &mag) != 0) {
        return -1;
    }
    if (!neg && mag > 2147483647u) {
        return -1;
    }
    if (neg && mag > 2147483648u) {
        return -1;
    }
    if (neg) {
        *out = (mag == 2147483648u) ? (-2147483647 - 1) : -(int32_t)mag;
    } else {
        *out = (int32_t)mag;
    }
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
            crc = ((crc & 0x80u) != 0u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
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
    if (esc_crc8((const uint8_t *)line, plen) != expected || plen >= payload_cap) {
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
    return (n < 0 || (size_t)n >= out_cap) ? 0u : (size_t)n;
}

static size_t reply(const char *msg, char *resp_buf, size_t resp_cap)
{
    return esc_proto_wrap_frame(msg, resp_buf, resp_cap);
}

static int32_t round_f_to_i32(float x)
{
    if (!isfinite(x)) {
        return 0;
    }
    return (x >= 0.0f) ? (int32_t)(x + 0.5f) : (int32_t)(x - 0.5f);
}

size_t esc_proto_handle_line(const char *line, esc_safety_t *sm, const esc_meas_t *meas,
                             const esc_cal_t *cal, uint32_t now_ms,
                             const esc_proto_hooks_t *hooks,
                             char *resp_buf, size_t resp_cap)
{
    if (line == NULL || sm == NULL || resp_buf == NULL || resp_cap < 16u) {
        return 0u;
    }

    char payload[160];
    if (esc_proto_verify_frame(line, payload, sizeof(payload)) < 0) {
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
        return (esc_safety_clear_fault(sm, meas, now_ms) == 0)
                   ? reply("OK,CLEAR", resp_buf, resp_cap)
                   : reply("ERR,CLEAR_UNSAFE", resp_buf, resp_cap);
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
        esc_phase_id_t ph = ESC_PHASE_U;
        uint32_t       ms = 0u;
        if (parse_phase_char(tok[1], &ph) != 0 || parse_u32(tok[3], &ms) != 0) {
            return reply("ERR,PHASE_PARAM", resp_buf, resp_cap);
        }
        esc_phase_drive_t dr = ESC_DRIVE_OFF;
        if (strcmp(tok[2], "HI") == 0) {
            dr = ESC_DRIVE_HI;
        } else if (strcmp(tok[2], "LO") == 0) {
            dr = ESC_DRIVE_LO;
        } else if (strcmp(tok[2], "OFF") != 0) {
            return reply("ERR,PHASE_DRIVE", resp_buf, resp_cap);
        }
        return (esc_safety_cmd_phase(sm, ph, dr, ms, meas, now_ms) == 0)
                   ? reply("OK,PHASE", resp_buf, resp_cap)
                   : reply("ERR,PHASE_REJECT", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "PAIR") == 0) {
        if (ntok != 4) {
            return reply("ERR,PAIR_ARGS", resp_buf, resp_cap);
        }
        esc_phase_id_t hi = ESC_PHASE_U, lo = ESC_PHASE_V;
        uint32_t       ms = 0u;
        if (parse_phase_char(tok[1], &hi) != 0 || parse_phase_char(tok[2], &lo) != 0 ||
            parse_u32(tok[3], &ms) != 0) {
            return reply("ERR,PAIR_PARAM", resp_buf, resp_cap);
        }
        return (esc_safety_cmd_pair(sm, hi, lo, ms, meas, now_ms) == 0)
                   ? reply("OK,PAIR", resp_buf, resp_cap)
                   : reply("ERR,PAIR_REJECT", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "PWM") == 0) {
        if (ntok != 5) {
            return reply("ERR,PWM_ARGS", resp_buf, resp_cap);
        }
        uint8_t  mask = 0u;
        uint32_t duty = 0u, freq = 0u, dt = 0u;
        if (strcmp(tok[1], "ALL") == 0) {
            mask = 0x07u;
        } else if (strcmp(tok[1], "OFF") != 0) {
            esc_phase_id_t ph = ESC_PHASE_U;
            if (parse_phase_char(tok[1], &ph) != 0) {
                return reply("ERR,PWM_PHASE", resp_buf, resp_cap);
            }
            mask = (uint8_t)(1u << (uint8_t)ph);
        }
        if (parse_u32(tok[2], &duty) != 0 || parse_u32(tok[3], &freq) != 0 ||
            parse_u32(tok[4], &dt) != 0 || duty > 0xFFFFu || dt > 0xFFFFu) {
            return reply("ERR,PWM_PARAM", resp_buf, resp_cap);
        }
        return (esc_safety_cmd_pwm(sm, mask, (uint16_t)duty, freq, (uint16_t)dt, meas, now_ms) == 0)
                   ? reply("OK,PWM", resp_buf, resp_cap)
                   : reply("ERR,PWM_REJECT", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "STEP6") == 0) {
        if (ntok != 4) {
            return reply("ERR,STEP6_ARGS", resp_buf, resp_cap);
        }
        uint32_t duty = 0u, step_ms = 0u, dir = 0u;
        if (parse_u32(tok[1], &duty) != 0 || parse_u32(tok[2], &step_ms) != 0 ||
            parse_u32(tok[3], &dir) != 0 || duty > 0xFFFFu || step_ms > 0xFFFFu || dir > 1u) {
            return reply("ERR,STEP6_PARAM", resp_buf, resp_cap);
        }
        return (esc_safety_cmd_step6(sm, (uint16_t)duty, (uint16_t)step_ms, (uint8_t)dir, meas, now_ms) == 0)
                   ? reply("OK,STEP6", resp_buf, resp_cap)
                   : reply("ERR,STEP6_REJECT", resp_buf, resp_cap);
    }

    /* ================= FOC v3.3 Commands ================= */
    if (strcmp(cmd, "FOC_OPEN") == 0) {
        /* FOC_OPEN,<vq_mv>,<erpm>,<dir> */
        if (ntok != 4) {
            return reply("ERR,FOC_OPEN_ARGS", resp_buf, resp_cap);
        }
        uint32_t vq_mv = 0u, erpm = 0u, dir = 0u;
        if (parse_u32(tok[1], &vq_mv) != 0 || parse_u32(tok[2], &erpm) != 0 ||
            parse_u32(tok[3], &dir) != 0 || dir > 1u) {
            return reply("ERR,FOC_OPEN_PARAM", resp_buf, resp_cap);
        }
        if (esc_safety_cmd_foc_open(sm, (float)vq_mv / 1000.0f, (float)erpm, (uint8_t)dir,
                                    meas, now_ms) == 0) {
            if (hooks != NULL && hooks->scope != NULL) {
                esc_foc_scope_notify_step(hooks->scope);
            }
            return reply("OK,FOC_OPEN", resp_buf, resp_cap);
        }
        return reply("ERR,FOC_OPEN_REJECT", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_IQ") == 0) {
        /* FOC_IQ,<iq_ma_signed>,<sensor:1=OBS,2=MT6701,3=SMO,4=HYBRID> */
        if (ntok != 3) {
            return reply("ERR,FOC_IQ_ARGS", resp_buf, resp_cap);
        }
        int32_t  iq_ma  = 0;
        uint32_t sensor = 1u;
        if (parse_i32(tok[1], &iq_ma) != 0 || parse_u32(tok[2], &sensor) != 0 ||
            (sensor < 1u || sensor > 4u)) {
            return reply("ERR,FOC_IQ_PARAM", resp_buf, resp_cap);
        }
        if (esc_safety_cmd_foc_iq(sm, (float)iq_ma * 0.001f, (esc_foc_sensor_t)sensor,
                                  meas, now_ms) == 0) {
            if (hooks != NULL && hooks->scope != NULL) {
                esc_foc_scope_notify_step(hooks->scope);
            }
            return reply("OK,FOC_IQ", resp_buf, resp_cap);
        }
        return reply("ERR,FOC_IQ_REJECT", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_RPM") == 0) {
        /* FOC_RPM,<target_rpm>,<dir:0=CW,1=CCW>,<sensor:1=OBS,2=MT6701,3=SMO,4=HYBRID> */
        if (ntok != 4) {
            return reply("ERR,FOC_RPM_ARGS", resp_buf, resp_cap);
        }
        uint32_t rpm = 0u, dir = 0u, sensor = 1u;
        if (parse_u32(tok[1], &rpm) != 0 || parse_u32(tok[2], &dir) != 0 ||
            parse_u32(tok[3], &sensor) != 0 || dir > 1u || (sensor < 1u || sensor > 4u)) {
            return reply("ERR,FOC_RPM_PARAM", resp_buf, resp_cap);
        }
        if (esc_safety_cmd_foc_rpm(sm, (float)rpm, (uint8_t)dir, (esc_foc_sensor_t)sensor,
                                   meas, now_ms) == 0) {
            if (hooks != NULL && hooks->scope != NULL) {
                esc_foc_scope_notify_step(hooks->scope);
            }
            return reply("OK,FOC_RPM", resp_buf, resp_cap);
        }
        return reply("ERR,FOC_RPM_REJECT", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_POS") == 0) {
        /* FOC_POS,<target_mdeg_signed:-360000000..+360000000> (MT6701 calibrated required) */
        if (ntok != 2) {
            return reply("ERR,FOC_POS_ARGS", resp_buf, resp_cap);
        }
        int32_t target_mdeg = 0;
        if (parse_i32(tok[1], &target_mdeg) != 0 ||
            target_mdeg < -360000000 || target_mdeg > 360000000) {
            return reply("ERR,FOC_POS_PARAM", resp_buf, resp_cap);
        }
        float target_rad = (float)target_mdeg * (ESC_FOC_PI / 180000.0f);
        if (esc_safety_cmd_foc_pos(sm, target_rad, meas, now_ms) == 0) {
            if (hooks != NULL && hooks->scope != NULL) {
                esc_foc_scope_notify_step(hooks->scope);
            }
            return reply("OK,FOC_POS", resp_buf, resp_cap);
        }
        return reply("ERR,FOC_POS_REJECT", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_POS_ZERO") == 0) {
        return (esc_safety_cmd_foc_pos_zero(sm, now_ms) == 0)
                   ? reply("OK,FOC_POS_ZERO", resp_buf, resp_cap)
                   : reply("ERR,FOC_POS_ZERO_REJECT", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_HOME_SET") == 0) {
        if (esc_safety_cmd_foc_home_set(sm, now_ms) != 0) {
            return reply("ERR,FOC_HOME_REJECT", resp_buf, resp_cap);
        }
        int32_t home_mdeg = round_f_to_i32(esc_foc_wrap_2pi(sm->foc.par.home_zero_rad) * (180000.0f / ESC_FOC_PI));
        char    out[64];
        (void)snprintf(out, sizeof(out), "OK,FOC_HOME_SET,%d", (int)home_mdeg);
        return reply(out, resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_HOME_INFO") == 0) {
        int32_t home_mdeg = round_f_to_i32(esc_foc_wrap_2pi(sm->foc.par.home_zero_rad) * (180000.0f / ESC_FOC_PI));
        char    out[64];
        (void)snprintf(out, sizeof(out), "OK,HOME_INFO,%u,%d,%d",
                       (unsigned)(sm->foc.par.home_calibrated ? 1u : 0u),
                       (int)home_mdeg,
                       (int)sm->boot_song_id);
        return reply(out, resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_CHIME") == 0) {
        uint32_t sid = ESC_CHIME_DEFAULT_SONG;
        if (ntok == 2) {
            if (parse_u32(tok[1], &sid) != 0 || sid >= ESC_CHIME_SONG_COUNT) {
                return reply("ERR,FOC_CHIME_PARAM", resp_buf, resp_cap);
            }
        } else if (ntok != 1) {
            return reply("ERR,FOC_CHIME_ARGS", resp_buf, resp_cap);
        }
        if (esc_safety_cmd_foc_chime(sm, (uint8_t)sid, meas, now_ms) != 0) {
            return reply("ERR,FOC_CHIME_REJECT", resp_buf, resp_cap);
        }
        char out[48];
        (void)snprintf(out, sizeof(out), "OK,FOC_CHIME,%u", (unsigned)sid);
        return reply(out, resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_BOOTSONG") == 0) {
        if (ntok != 2) {
            return reply("ERR,FOC_BOOTSONG_ARGS", resp_buf, resp_cap);
        }
        int32_t sid = 0;
        if (parse_i32(tok[1], &sid) != 0 || sid < -1 || sid >= (int32_t)ESC_CHIME_SONG_COUNT) {
            return reply("ERR,FOC_BOOTSONG_PARAM", resp_buf, resp_cap);
        }
        if (esc_safety_set_boot_song(sm, (int8_t)sid) != 0) {
            return reply("ERR,FOC_BOOTSONG_PARAM", resp_buf, resp_cap);
        }
        char out[48];
        (void)snprintf(out, sizeof(out), "OK,FOC_BOOTSONG,%d", (int)sid);
        return reply(out, resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_ID_SQ") == 0) {
        /* FOC_ID_SQ,<amp_ma:100..4000>,<freq_hz:5..500> */
        if (ntok != 3) {
            return reply("ERR,FOC_ID_SQ_ARGS", resp_buf, resp_cap);
        }
        uint32_t amp_ma = 0u, freq_hz = 0u;
        if (parse_u32(tok[1], &amp_ma) != 0 || parse_u32(tok[2], &freq_hz) != 0) {
            return reply("ERR,FOC_ID_SQ_PARAM", resp_buf, resp_cap);
        }
        return (esc_safety_cmd_foc_id_sq(sm, (float)amp_ma * 0.001f, (float)freq_hz,
                                         meas, now_ms) == 0)
                   ? reply("OK,FOC_ID_SQ", resp_buf, resp_cap)
                   : reply("ERR,FOC_ID_SQ_REJECT", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_TRAJ") == 0 || strcmp(cmd, "STEP6_TRAJ") == 0) {
        /* FOC_TRAJ|STEP6_TRAJ,<type:0=Step,1=Trap,2=Sin>,<amp_mdeg>,<param:rpm|mHz>,<ff_pct:0..100> */
        bool use_s6 = (cmd[0] == 'S');
        if (ntok != 5) {
            return reply(use_s6 ? "ERR,STEP6_TRAJ_ARGS" : "ERR,FOC_TRAJ_ARGS", resp_buf, resp_cap);
        }
        uint32_t type = 0u, param_u = 0u, ff_pct = 0u;
        int32_t  amp_mdeg = 0;
        if (parse_u32(tok[1], &type) != 0 || parse_i32(tok[2], &amp_mdeg) != 0 ||
            parse_u32(tok[3], &param_u) != 0 || parse_u32(tok[4], &ff_pct) != 0 ||
            type > 2u || ff_pct > 100u || amp_mdeg < -36000000 || amp_mdeg > 36000000) {
            return reply(use_s6 ? "ERR,STEP6_TRAJ_PARAM" : "ERR,FOC_TRAJ_PARAM", resp_buf, resp_cap);
        }
        float amp_rad = (float)amp_mdeg * (ESC_FOC_PI / 180000.0f);
        float param_f = (type == 2u) ? ((float)param_u * 0.001f) : (float)param_u;
        float ff_gain = (float)ff_pct * 0.01f;
        if (esc_safety_cmd_foc_traj(sm, (uint8_t)type, amp_rad, param_f, ff_gain,
                                    use_s6, meas, now_ms) == 0) {
            if (hooks != NULL && hooks->scope != NULL) {
                esc_foc_scope_notify_step(hooks->scope);
            }
            return reply(use_s6 ? "OK,STEP6_TRAJ" : "OK,FOC_TRAJ", resp_buf, resp_cap);
        }
        return reply(use_s6 ? "ERR,STEP6_TRAJ_REJECT" : "ERR,FOC_TRAJ_REJECT", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_CAL_COGGING") == 0) {
        return (esc_safety_cmd_foc_cal_cogging(sm, meas, now_ms) == 0)
                   ? reply("OK,FOC_CAL_COGGING", resp_buf, resp_cap)
                   : reply("ERR,FOC_CAL_COGGING_REJECT", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_COG_EN") == 0) {
        if (ntok != 2) {
            return reply("ERR,FOC_COG_EN_ARGS", resp_buf, resp_cap);
        }
        uint32_t en = 0u;
        if (parse_u32(tok[1], &en) != 0 || en > 1u) {
            return reply("ERR,FOC_COG_EN_PARAM", resp_buf, resp_cap);
        }
        if (esc_foc_set_cog_comp(&sm->foc, en != 0u) != 0) {
            return reply("ERR,FOC_COG_NOT_CAL", resp_buf, resp_cap);
        }
        char out[64];
        (void)snprintf(out, sizeof(out), "OK,FOC_COG_EN,%u,%u",
                       (unsigned)(sm->foc.cog_comp_en ? 1u : 0u),
                       (unsigned)(sm->foc.cog_cal_valid ? 1u : 0u));
        return reply(out, resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_COG_INFO") == 0) {
        char out[80];
        (void)snprintf(out, sizeof(out), "OK,COG_INFO,%u,%u,%u,%u,%u",
                       (unsigned)(sm->foc.cog_cal_valid ? 1u : 0u),
                       (unsigned)(sm->foc.cog_comp_en ? 1u : 0u),
                       (unsigned)sm->foc.cog_peak_ma,
                       (unsigned)sm->foc.cog_rms_ma,
                       (unsigned)sm->foc.cog_cal_pct);
        return reply(out, resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_COG_GET") == 0) {
        /* FOC_COG_GET,<start_bin:0..248> -> OK,COG_BIN,<start>,<v0>..<v7> (8 mA entries) */
        if (ntok != 2) {
            return reply("ERR,FOC_COG_GET_ARGS", resp_buf, resp_cap);
        }
        uint32_t st = 0u;
        if (parse_u32(tok[1], &st) != 0 || st > (ESC_FOC_COG_BINS - 8u)) {
            return reply("ERR,FOC_COG_GET_RANGE", resp_buf, resp_cap);
        }
        char out[120];
        (void)snprintf(out, sizeof(out), "OK,COG_BIN,%u,%d,%d,%d,%d,%d,%d,%d,%d",
                       (unsigned)st,
                       (int)esc_foc_get_cog_bin_ma((uint16_t)(st + 0u)),
                       (int)esc_foc_get_cog_bin_ma((uint16_t)(st + 1u)),
                       (int)esc_foc_get_cog_bin_ma((uint16_t)(st + 2u)),
                       (int)esc_foc_get_cog_bin_ma((uint16_t)(st + 3u)),
                       (int)esc_foc_get_cog_bin_ma((uint16_t)(st + 4u)),
                       (int)esc_foc_get_cog_bin_ma((uint16_t)(st + 5u)),
                       (int)esc_foc_get_cog_bin_ma((uint16_t)(st + 6u)),
                       (int)esc_foc_get_cog_bin_ma((uint16_t)(st + 7u)));
        return reply(out, resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_POS_CFG") == 0) {
        /* FOC_POS_CFG,<kp_mrpm_deg:0..50000>,<ki_mrpm_degs:0..50000>,<kd_milli:0..1000>,<max_rpm:100..6000> */
        if (ntok != 5) {
            return reply("ERR,FOC_POS_CFG_ARGS", resp_buf, resp_cap);
        }
        uint32_t kp_m = 0u, ki_m = 0u, kd_m = 0u, max_rpm = 0u;
        if (parse_u32(tok[1], &kp_m) != 0 || parse_u32(tok[2], &ki_m) != 0 ||
            parse_u32(tok[3], &kd_m) != 0 || parse_u32(tok[4], &max_rpm) != 0) {
            return reply("ERR,FOC_POS_CFG_PARAM", resp_buf, resp_cap);
        }
        esc_foc_params_t cand = sm->foc.par;
        cand.pos_kp_rpm_deg   = (float)kp_m * 0.001f;
        cand.pos_ki_rpm_degs  = (float)ki_m * 0.001f;
        cand.pos_kd_ratio     = (float)kd_m * 0.001f;
        cand.pos_max_rpm      = (float)max_rpm;
        if (esc_foc_params_validate(&cand) != 0) {
            return reply("ERR,FOC_POS_CFG_RANGE", resp_buf, resp_cap);
        }
        esc_foc_apply_params(&sm->foc, &cand);
        return reply("OK,FOC_POS_CFG", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_POS_INFO") == 0) {
        int32_t pos_mdeg = round_f_to_i32(sm->foc.pos_mech_rad * (180000.0f / ESC_FOC_PI));
        int32_t tgt_mdeg = round_f_to_i32(sm->foc.pos_target_rad * (180000.0f / ESC_FOC_PI));
        int32_t err_mdeg = tgt_mdeg - pos_mdeg;
        uint32_t kp_m    = (uint32_t)round_f_to_i32(sm->foc.par.pos_kp_rpm_deg * 1000.0f);
        uint32_t ki_m    = (uint32_t)round_f_to_i32(sm->foc.par.pos_ki_rpm_degs * 1000.0f);
        uint32_t kd_m    = (uint32_t)round_f_to_i32(sm->foc.par.pos_kd_ratio * 1000.0f);
        uint32_t m_rpm   = (uint32_t)round_f_to_i32(sm->foc.par.pos_max_rpm);
        char out[120];
        (void)snprintf(out, sizeof(out), "OK,POS_INFO,%d,%d,%d,%u,%u,%u,%u",
                       (int)pos_mdeg, (int)tgt_mdeg, (int)err_mdeg,
                       (unsigned)kp_m, (unsigned)ki_m, (unsigned)kd_m, (unsigned)m_rpm);
        return reply(out, resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_CFG") == 0) {
        /* FOC_CFG,<pp>,<rs_mohm>,<ls_uh>,<flux_uwb>,<bw_hz>,<iq_max_ma>,<obs_bw_rads> */
        if (sm->foc.state != ESC_FOC_IDLE) {
            return reply("ERR,FOC_CFG_BUSY", resp_buf, resp_cap);
        }
        if (ntok != 8) {
            return reply("ERR,FOC_CFG_ARGS", resp_buf, resp_cap);
        }
        uint32_t v[7];
        for (int i = 0; i < 7; ++i) {
            if (parse_u32(tok[i + 1], &v[i]) != 0) {
                return reply("ERR,FOC_CFG_PARAM", resp_buf, resp_cap);
            }
        }
        esc_foc_params_t cand = sm->foc.par;
        cand.pole_pairs  = (uint8_t)v[0];
        cand.rs_ohm      = (float)v[1] / 1000.0f;
        cand.ls_h        = (float)v[2] * 1.0e-6f;
        cand.flux_wb     = (float)v[3] * 1.0e-6f;
        cand.curr_bw_hz  = (float)v[4];
        cand.iq_max_a    = (float)v[5] / 1000.0f;
        cand.obs_bw_rads = (float)v[6];
        if (v[0] > 24u || esc_foc_params_validate(&cand) != 0) {
            return reply("ERR,FOC_CFG_RANGE", resp_buf, resp_cap);
        }
        esc_foc_apply_params(&sm->foc, &cand);
        return reply("OK,FOC_CFG", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_PI") == 0) {
        /* FOC_PI,<spd_kp_uA_per_rpm>,<spd_ki_uA_per_rpms> (e.g. 2000 = 2.0 mA/RPM, 12000 = 12 mA/RPMs) */
        if (ntok != 3) {
            return reply("ERR,FOC_PI_ARGS", resp_buf, resp_cap);
        }
        uint32_t kp_ua = 0u, ki_ua = 0u;
        if (parse_u32(tok[1], &kp_ua) != 0 || parse_u32(tok[2], &ki_ua) != 0) {
            return reply("ERR,FOC_PI_PARAM", resp_buf, resp_cap);
        }
        esc_foc_params_t cand = sm->foc.par;
        cand.spd_kp_a_per_rpm  = (float)kp_ua * 1.0e-6f;
        cand.spd_ki_a_per_rpms = (float)ki_ua * 1.0e-6f;
        if (esc_foc_params_validate(&cand) != 0) {
            return reply("ERR,FOC_PI_RANGE", resp_buf, resp_cap);
        }
        sm->foc.par.spd_kp_a_per_rpm  = cand.spd_kp_a_per_rpm;
        sm->foc.par.spd_ki_a_per_rpms = cand.spd_ki_a_per_rpms;
        return reply("OK,FOC_PI", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_IDENT") == 0) {
        return (esc_safety_cmd_foc_ident(sm, meas, now_ms) == 0)
                   ? reply("OK,FOC_IDENT", resp_buf, resp_cap)
                   : reply("ERR,FOC_IDENT_REJECT", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_IDENT_FLUX") == 0) {
        return (esc_safety_cmd_foc_ident_flux(sm, meas, now_ms) == 0)
                   ? reply("OK,FOC_IDENT_FLUX", resp_buf, resp_cap)
                   : reply("ERR,FOC_IDENT_FLUX_REJECT", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_ADV") == 0) {
        /* FOC_ADV,<slew_rpm_s>,<fw_max_ma>,<regen_start_mv>,<regen_max_mv>,<fly_en:0|1> */
        if (ntok != 6) {
            return reply("ERR,FOC_ADV_ARGS", resp_buf, resp_cap);
        }
        uint32_t v[5];
        for (int i = 0; i < 5; ++i) {
            if (parse_u32(tok[i + 1], &v[i]) != 0) {
                return reply("ERR,FOC_ADV_PARAM", resp_buf, resp_cap);
            }
        }
        if (v[4] > 1u) {
            return reply("ERR,FOC_ADV_RANGE", resp_buf, resp_cap);
        }
        esc_foc_params_t cand = sm->foc.par;
        cand.rpm_slew_rate      = (float)v[0];
        cand.fw_max_id_a        = (float)v[1] / 1000.0f;
        cand.vbus_regen_start_v = (float)v[2] / 1000.0f;
        cand.vbus_regen_max_v   = (float)v[3] / 1000.0f;
        cand.flying_start_en    = (v[4] != 0u);
        if (esc_foc_params_validate(&cand) != 0) {
            return reply("ERR,FOC_ADV_RANGE", resp_buf, resp_cap);
        }
        esc_foc_apply_params(&sm->foc, &cand);
        return reply("OK,FOC_ADV", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_GET_ID") == 0) {
        uint32_t rs_mohm   = (uint32_t)round_f_to_i32(sm->foc.par.rs_ohm * 1000.0f);
        uint32_t ls_uh     = (uint32_t)round_f_to_i32(sm->foc.par.ls_h * 1.0e6f);
        uint32_t flux_uwb  = (uint32_t)round_f_to_i32(sm->foc.par.flux_wb * 1.0e6f);
        uint32_t dt_pm     = (uint32_t)round_f_to_i32(sm->foc.par.obs_dt_frac * 1000.0f);
        uint32_t flags     = (sm->foc.ident_done ? 1u : 0u) |
                             (sm->foc.ident_ls_done ? 2u : 0u) |
                             (sm->foc.ident_flux_done ? 4u : 0u);
        char out[96];
        (void)snprintf(out, sizeof(out), "OK,FOC_ID,%u,%u,%u,%u,%02X",
                       (unsigned)rs_mohm, (unsigned)ls_uh, (unsigned)flux_uwb,
                       (unsigned)dt_pm, (unsigned)flags);
        return reply(out, resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_V4") == 0) {
        /* FOC_V4,<dob_bw_hz:0..100>,<j_0p1_ukgm2:1..500000>,<mod_max_pm:700..1050> */
        if (ntok != 4) {
            return reply("ERR,FOC_V4_ARGS", resp_buf, resp_cap);
        }
        uint32_t dob_hz = 0u, j_tenth = 0u, mod_pm = 0u;
        if (parse_u32(tok[1], &dob_hz) != 0 || parse_u32(tok[2], &j_tenth) != 0 ||
            parse_u32(tok[3], &mod_pm) != 0) {
            return reply("ERR,FOC_V4_PARAM", resp_buf, resp_cap);
        }
        esc_foc_params_t cand = sm->foc.par;
        cand.dob_bw_hz    = (float)dob_hz;
        cand.rotor_j_kgm2 = (float)j_tenth * 1.0e-7f;
        cand.mod_max      = (float)mod_pm / 1000.0f;
        if (esc_foc_params_validate(&cand) != 0) {
            return reply("ERR,FOC_V4_RANGE", resp_buf, resp_cap);
        }
        esc_foc_apply_params(&sm->foc, &cand);
        return reply("OK,FOC_V4", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_V5") == 0) {
        /* FOC_V5,<dt_comp_pm:0..40>,<h6_kr_mohm:0..2000>,<delay_comp_en:0|1> */
        if (ntok != 4) {
            return reply("ERR,FOC_V5_ARGS", resp_buf, resp_cap);
        }
        uint32_t dt_pm = 0u, h6_mohm = 0u, dly_en = 0u;
        if (parse_u32(tok[1], &dt_pm) != 0 || parse_u32(tok[2], &h6_mohm) != 0 ||
            parse_u32(tok[3], &dly_en) != 0 || dly_en > 1u) {
            return reply("ERR,FOC_V5_PARAM", resp_buf, resp_cap);
        }
        esc_foc_params_t cand = sm->foc.par;
        cand.deadtime_frac = (float)dt_pm / 1000.0f;
        cand.h6_kr_ohm     = (float)h6_mohm / 1000.0f;
        cand.delay_comp_en = (dly_en != 0u);
        if (esc_foc_params_validate(&cand) != 0) {
            return reply("ERR,FOC_V5_RANGE", resp_buf, resp_cap);
        }
        esc_foc_apply_params(&sm->foc, &cand);
        return reply("OK,FOC_V5", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_PERF") == 0) {
        /* FOC_PERF[,0=reset|1=read|2..5=0V IDLE dry-run bench] -> OK,FOC_PERF,<a,b,c,d> */
        uint32_t arg = 1u;
        if (ntok == 2) {
            if (parse_u32(tok[1], &arg) != 0 || arg > 5u) {
                return reply("ERR,FOC_PERF_PARAM", resp_buf, resp_cap);
            }
        } else if (ntok != 1) {
            return reply("ERR,FOC_PERF_ARGS", resp_buf, resp_cap);
        }
        esc_perf_stats_t ps = {0u, 0u, 0u, 0u};
        if (arg >= 2u) {
            if (sm->mode != ESC_MODE_IDLE || sm->foc.state != ESC_FOC_IDLE) {
                return reply("ERR,FOC_PERF_BUSY", resp_buf, resp_cap);
            }
            if (hooks == NULL || hooks->on_run_perf_bench == NULL ||
                !hooks->on_run_perf_bench(hooks->ctx, (uint8_t)arg, &ps)) {
                return reply("ERR,NO_PERF_BENCH", resp_buf, resp_cap);
            }
        } else if (hooks != NULL && hooks->on_get_perf != NULL) {
            hooks->on_get_perf(hooks->ctx, (arg == 0u), &ps);
        }
        char out[80];
        (void)snprintf(out, sizeof(out), "OK,FOC_PERF,%u,%u,%u,%u",
                       (unsigned)ps.isr_last_us_x10,
                       (unsigned)ps.isr_max_us_x10,
                       (unsigned)ps.isr_overruns,
                       (unsigned)ps.dma_rate_hz);
        return reply(out, resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_CAP") == 0) {
        /* FOC_CAP,<decim:1..16>,<trig:0=IMMED,1=THETA0,2=STEP>[,<avg:1|2|4|8>] */
        if (ntok != 3 && ntok != 4) {
            return reply("ERR,FOC_CAP_ARGS", resp_buf, resp_cap);
        }
        if (hooks == NULL || hooks->scope == NULL) {
            return reply("ERR,NO_SCOPE", resp_buf, resp_cap);
        }
        uint32_t decim = 0u, trig = 0u, avg = 1u;
        if (parse_u32(tok[1], &decim) != 0 || parse_u32(tok[2], &trig) != 0 ||
            decim < 1u || decim > 16u || trig > 2u) {
            return reply("ERR,FOC_CAP_PARAM", resp_buf, resp_cap);
        }
        if (ntok == 4 && (parse_u32(tok[3], &avg) != 0 || avg > ESC_FOC_SCOPE_MAX_AVG)) {
            return reply("ERR,FOC_CAP_PARAM", resp_buf, resp_cap);
        }
        return (esc_foc_scope_arm_avg(hooks->scope, (uint8_t)decim, (esc_scope_trig_t)trig,
                                      (uint8_t)avg) == 0)
                   ? reply("OK,FOC_CAP", resp_buf, resp_cap)
                   : reply("ERR,FOC_CAP_FAIL", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_CAP_STAT") == 0) {
        if (hooks == NULL || hooks->scope == NULL) {
            return reply("ERR,NO_SCOPE", resp_buf, resp_cap);
        }
        /* Read state BEFORE count (ISR writes count -> barrier -> state=READY) to prevent torn READY/<512 */
        esc_scope_state_t st = hooks->scope->state;
#if defined(__GNUC__) || defined(__clang__)
        __asm__ volatile("" ::: "memory");
#endif
        uint16_t cnt = hooks->scope->count;
        uint8_t  dec = hooks->scope->decim;
        uint32_t fs  = esc_foc_scope_fs_hz(hooks->scope);
        uint8_t  avg = hooks->scope->avg_target;
        char     out[80];
        (void)snprintf(out, sizeof(out), "OK,CAP_STAT,%u,%u,%u,%u,%u",
                       (unsigned)st, (unsigned)cnt, (unsigned)dec, (unsigned)fs, (unsigned)avg);
        return reply(out, resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_CAP_GET") == 0) {
        if (ntok != 2) {
            return reply("ERR,CAP_GET_ARGS", resp_buf, resp_cap);
        }
        if (hooks == NULL || hooks->scope == NULL) {
            return reply("ERR,NO_SCOPE", resp_buf, resp_cap);
        }
        uint32_t idx = 0u;
        if (parse_u32(tok[1], &idx) != 0 || idx >= ESC_FOC_SCOPE_LEN) {
            return reply("ERR,CAP_GET_IDX", resp_buf, resp_cap);
        }
        esc_foc_scope_sample_t s;
        if (!esc_foc_scope_get(hooks->scope, (uint16_t)idx, &s)) {
            return reply("ERR,CAP_NOT_READY", resp_buf, resp_cap);
        }
        char out[128];
        (void)snprintf(out, sizeof(out), "OK,CAP,%u,%d,%d,%d,%d,%d,%d,%d,%u,%u,%d",
                       (unsigned)idx, (int)s.iu_ma, (int)s.iv_ma, (int)s.iw_ma,
                       (int)s.id_ma, (int)s.iq_ma, (int)s.vd_mv, (int)s.vq_mv,
                       (unsigned)s.theta_cdeg, (unsigned)s.vbus_mv, (int)s.rpm);
        return reply(out, resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_CAP_DUMP") == 0) {
        if (hooks == NULL || hooks->scope == NULL || hooks->on_scope_dump_req == NULL) {
            return reply("ERR,NO_SCOPE", resp_buf, resp_cap);
        }
        if (hooks->scope->state != ESC_SCOPE_READY) {
            return reply("ERR,CAP_NOT_READY", resp_buf, resp_cap);
        }
        hooks->on_scope_dump_req(hooks->ctx);
        char out[48];
        (void)snprintf(out, sizeof(out), "OK,CAP_DUMP,%u", (unsigned)hooks->scope->count);
        return reply(out, resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_SAVE") == 0) {
        if (sm->mode != ESC_MODE_IDLE || sm->foc.state != ESC_FOC_IDLE) {
            return reply("ERR,NVM_BUSY", resp_buf, resp_cap);
        }
        if (hooks == NULL || hooks->on_nvm_save == NULL) {
            return reply("ERR,NO_NVM", resp_buf, resp_cap);
        }
        uint32_t seq = 0u, slot = 0u;
        int      rc  = hooks->on_nvm_save(hooks->ctx, &seq, &slot);
        if (rc == 1) {
            return 0u; /* Deferred async execution in ctrl thread (outside irq_lock) */
        }
        if (rc != 0) {
            return reply("ERR,NVM_SAVE_FAIL", resp_buf, resp_cap);
        }
        char out[64];
        (void)snprintf(out, sizeof(out), "OK,FOC_SAVE,%u,%u", (unsigned)seq, (unsigned)slot);
        return reply(out, resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_LOAD") == 0) {
        if (sm->mode != ESC_MODE_IDLE || sm->foc.state != ESC_FOC_IDLE) {
            return reply("ERR,NVM_BUSY", resp_buf, resp_cap);
        }
        if (hooks == NULL || hooks->on_nvm_load == NULL) {
            return reply("ERR,NO_NVM", resp_buf, resp_cap);
        }
        uint32_t seq = 0u, slot = 0u;
        int      rc  = hooks->on_nvm_load(hooks->ctx, &seq, &slot);
        if (rc == 1) {
            return 0u;
        }
        if (rc != 0) {
            return reply("ERR,NVM_EMPTY", resp_buf, resp_cap);
        }
        char out[64];
        (void)snprintf(out, sizeof(out), "OK,FOC_LOAD,%u,%u", (unsigned)seq, (unsigned)slot);
        return reply(out, resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_NVM_RESET") == 0) {
        if (sm->mode != ESC_MODE_IDLE || sm->foc.state != ESC_FOC_IDLE) {
            return reply("ERR,NVM_BUSY", resp_buf, resp_cap);
        }
        if (hooks == NULL || hooks->on_nvm_reset == NULL) {
            return reply("ERR,NO_NVM", resp_buf, resp_cap);
        }
        int rc = hooks->on_nvm_reset(hooks->ctx);
        if (rc == 1) {
            return 0u;
        }
        return (rc == 0) ? reply("OK,FOC_NVM_RESET", resp_buf, resp_cap)
                         : reply("ERR,NVM_RESET_FAIL", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "FOC_ALIGN") == 0) {
        return (esc_safety_cmd_foc_align(sm, meas, now_ms) == 0)
                   ? reply("OK,FOC_ALIGN", resp_buf, resp_cap)
                   : reply("ERR,FOC_ALIGN_REJECT", resp_buf, resp_cap);
    }
    if (strcmp(cmd, "ENC_INFO") == 0) {
        esc_enc_status_t st = {false, 0u, 0.0f};
        if (hooks != NULL && hooks->on_get_enc_status != NULL) {
            hooks->on_get_enc_status(hooks->ctx, &st);
        }
        int32_t mdeg      = round_f_to_i32(esc_foc_wrap_2pi(st.mech_rad) * (180000.0f / ESC_FOC_PI));
        int32_t zero_mdeg = round_f_to_i32(esc_foc_wrap_2pi(sm->foc.par.enc_zero_rad) * (180000.0f / ESC_FOC_PI));
        char    out[96];
        (void)snprintf(out, sizeof(out), "OK,ENC_INFO,%u,%u,%d,%u,%d,%d",
                       (unsigned)(st.present ? 1u : 0u),
                       (unsigned)st.raw_14b,
                       (int)mdeg,
                       (unsigned)(sm->foc.par.enc_calibrated ? 1u : 0u),
                       (int)zero_mdeg,
                       (int)sm->foc.par.enc_dir);
        return reply(out, resp_buf, resp_cap);
    }

    /* ================= Common Limits / Cal / Stream ================= */
    if (strcmp(cmd, "LIMIT") == 0) {
        if (ntok != 5) {
            return reply("ERR,LIMIT_ARGS", resp_buf, resp_cap);
        }
        uint32_t imax = 0u, vmin = 0u, vmax = 0u, max_duty = 0u;
        if (parse_u32(tok[1], &imax) != 0 || parse_u32(tok[2], &vmin) != 0 ||
            parse_u32(tok[3], &vmax) != 0 || parse_u32(tok[4], &max_duty) != 0 ||
            max_duty > 0xFFFFu) {
            return reply("ERR,LIMIT_PARAM", resp_buf, resp_cap);
        }
        esc_limits_t lim      = sm->limits;
        lim.imax_ma           = imax;
        lim.vmin_mv           = vmin;
        lim.vmax_mv           = vmax;
        lim.max_duty_permille = (uint16_t)max_duty;
        return (esc_safety_set_limits(sm, &lim) == 0)
                   ? reply("OK,LIMIT", resp_buf, resp_cap)
                   : reply("ERR,LIMIT_RANGE", resp_buf, resp_cap);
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

size_t esc_proto_format_foc(uint32_t t_ms, const esc_foc_t *foc,
                            char *out_buf, size_t out_cap)
{
    if (foc == NULL || out_buf == NULL) {
        return 0u;
    }
    int32_t theta_mdeg = round_f_to_i32(esc_foc_wrap_2pi(foc->theta_e_rad) * (180000.0f / ESC_FOC_PI));
    int32_t rpm        = round_f_to_i32(foc->rpm_est);
    int32_t id_ma      = round_f_to_i32(foc->i_d * 1000.0f);
    int32_t iq_ma      = round_f_to_i32(foc->i_q * 1000.0f);
    int32_t iq_ref_ma  = round_f_to_i32(foc->i_q_ref * 1000.0f);
    int32_t vd_mv      = round_f_to_i32(foc->v_d * 1000.0f);
    int32_t vq_mv      = round_f_to_i32(foc->v_q * 1000.0f);
    uint8_t lock_flag = 0u;
    if (foc->sensor_mode == ESC_FOC_SENSOR_SMO) {
        lock_flag = foc->smo.locked ? 1u : 0u;
    } else if (foc->sensor_mode == ESC_FOC_SENSOR_HYBRID) {
        lock_flag = (foc->obs.locked || foc->smo.locked) ? 1u : 0u;
    } else if (foc->sensor_mode == ESC_FOC_SENSOR_MT6701) {
        lock_flag = foc->par.enc_calibrated ? 1u : 0u;
    } else {
        lock_flag = foc->obs.locked ? 1u : 0u;
    }

    char payload[160];
    int  n = snprintf(
        payload, sizeof(payload),
        "FOC,%u,%u,%u,%d,%d,%d,%d,%d,%d,%d,%u",
        (unsigned)t_ms,
        (unsigned)foc->state,
        (unsigned)foc->sensor_mode,
        (int)theta_mdeg,
        (int)rpm,
        (int)id_ma,
        (int)iq_ma,
        (int)iq_ref_ma,
        (int)vd_mv,
        (int)vq_mv,
        (unsigned)lock_flag);
    if (n < 0 || (size_t)n >= sizeof(payload)) {
        return 0u;
    }
    return esc_proto_wrap_frame(payload, out_buf, out_cap);
}

size_t esc_proto_format_scope_sample(uint16_t idx, const esc_foc_scope_sample_t *s,
                                     char *out_buf, size_t out_cap)
{
    if (s == NULL || out_buf == NULL) {
        return 0u;
    }
    char payload[128];
    int  n = snprintf(payload, sizeof(payload), "CAP,%u,%d,%d,%d,%d,%d,%d,%d,%u,%u,%d",
                      (unsigned)idx, (int)s->iu_ma, (int)s->iv_ma, (int)s->iw_ma,
                      (int)s->id_ma, (int)s->iq_ma, (int)s->vd_mv, (int)s->vq_mv,
                      (unsigned)s->theta_cdeg, (unsigned)s->vbus_mv, (int)s->rpm);
    if (n < 0 || (size_t)n >= sizeof(payload)) {
        return 0u;
    }
    return esc_proto_wrap_frame(payload, out_buf, out_cap);
}

size_t esc_proto_format_traj(uint32_t t_ms, const esc_foc_t *foc,
                             char *out_buf, size_t out_cap)
{
    if (foc == NULL || out_buf == NULL) {
        return 0u;
    }
    int32_t  pos_ref_mdeg = round_f_to_i32(foc->pos_target_rad * (180000.0f / ESC_FOC_PI));
    int32_t  pos_mdeg     = round_f_to_i32(foc->pos_mech_rad * (180000.0f / ESC_FOC_PI));
    int32_t  vel_ref_drpm = round_f_to_i32(foc->traj_vel_ref_rpm * 10.0f);
    int32_t  vel_drpm     = round_f_to_i32(foc->rpm_est * 10.0f);
    int32_t  id_ma        = round_f_to_i32(foc->i_d * 1000.0f);
    int32_t  iq_ma        = round_f_to_i32(foc->i_q * 1000.0f);
    uint8_t  sec          = (foc->state == ESC_FOC_STEP6_POS)
                                ? foc->step6_elec_sec
                                : (uint8_t)(((uint32_t)(esc_foc_wrap_2pi(foc->theta_e_rad) *
                                                        (6.0f / ESC_FOC_TWO_PI)) % 6u) + 1u);
    uint8_t  hilo         = (foc->state == ESC_FOC_STEP6_POS)
                                ? (uint8_t)(foc->step6_hi_ph * 10u + foc->step6_lo_ph)
                                : 0u;
    uint16_t duty_pm      = (foc->state == ESC_FOC_STEP6_POS)
                                ? (uint16_t)round_f_to_i32(foc->step6_duty * 1000.0f)
                                : 0u;

    char payload[128];
    int  n = snprintf(payload, sizeof(payload), "TRJ,%u,%d,%d,%d,%d,%d,%d,%u,%u,%u",
                      (unsigned)t_ms, (int)pos_ref_mdeg, (int)pos_mdeg,
                      (int)vel_ref_drpm, (int)vel_drpm, (int)id_ma, (int)iq_ma,
                      (unsigned)sec, (unsigned)hilo, (unsigned)duty_pm);
    if (n < 0 || (size_t)n >= sizeof(payload)) {
        return 0u;
    }
    return esc_proto_wrap_frame(payload, out_buf, out_cap);
}
