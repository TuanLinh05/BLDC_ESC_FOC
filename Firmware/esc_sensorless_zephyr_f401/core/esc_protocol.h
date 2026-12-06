#ifndef ESC_PROTOCOL_H
#define ESC_PROTOCOL_H

#include <stddef.h>
#include "esc_safety.h"
#include "esc_sensors_math.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    void (*on_cal_zero_req)(void *ctx);
    void (*on_stream_period_set)(void *ctx, uint16_t period_ms);
    void (*on_sl_started)(void *ctx);
    void *ctx;
} esc_proto_hooks_t;

uint8_t esc_crc8(const uint8_t *data, size_t len);
int     esc_proto_verify_frame(const char *line, char *payload_out, size_t payload_cap);
size_t  esc_proto_wrap_frame(const char *payload_in, char *out_buf, size_t out_cap);

size_t esc_proto_handle_line(const char *line, esc_safety_t *sm, const esc_meas_t *meas,
                             const esc_cal_t *cal, uint32_t now_ms, uint32_t now_us,
                             const esc_proto_hooks_t *hooks,
                             char *resp_buf, size_t resp_cap);

size_t esc_proto_format_telemetry(uint32_t t_ms, const esc_safety_t *sm,
                                  const esc_raw_sample_t *raw, const esc_meas_t *meas,
                                  char *out_buf, size_t out_cap);

/* Format Sensorless 6-Step telemetry frame:
 * SL,<t_ms>,<sl_state>,<step_idx>,<dir>,<duty_pm>,<t_step_us>,<erpm>,<rpm>,
 *    <target_rpm>,<zcd_locks>,<zcd_misses>,<pi_mode>*<XX>\n */
size_t esc_proto_format_sensorless(uint32_t t_ms, const esc_sl_t *sl,
                                   char *out_buf, size_t out_cap);

#ifdef __cplusplus
}
#endif

#endif /* ESC_PROTOCOL_H */
