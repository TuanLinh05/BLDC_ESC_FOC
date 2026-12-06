#ifndef ESC_PROTOCOL_H
#define ESC_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#include "esc_safety.h"
#include "esc_sensors_math.h"
#include "esc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool     present;
    uint16_t raw_14b;
    float    mech_rad;
} esc_enc_status_t;

typedef struct {
    void (*on_cal_zero_req)(void *ctx);
    void (*on_stream_period_set)(void *ctx, uint16_t period_ms);
    void (*on_get_enc_status)(void *ctx, esc_enc_status_t *out);
    void *ctx;
} esc_proto_hooks_t;

uint8_t esc_crc8(const uint8_t *data, size_t len);
int     esc_proto_verify_frame(const char *line, char *payload_out, size_t payload_cap);
size_t  esc_proto_wrap_frame(const char *payload_in, char *out_buf, size_t out_cap);

size_t esc_proto_handle_line(const char *line, esc_safety_t *sm, const esc_meas_t *meas,
                             const esc_cal_t *cal, uint32_t now_ms,
                             const esc_proto_hooks_t *hooks,
                             char *resp_buf, size_t resp_cap);

size_t esc_proto_format_telemetry(uint32_t t_ms, const esc_safety_t *sm,
                                  const esc_raw_sample_t *raw, const esc_meas_t *meas,
                                  char *out_buf, size_t out_cap);

/* Format FOC telemetry line:
 * FOC,<t_ms>,<state>,<sensor>,<theta_mdeg>,<rpm>,<id_ma>,<iq_ma>,<iq_ref_ma>,<vd_mv>,<vq_mv>,<obs_lock>*CC\n */
size_t esc_proto_format_foc(uint32_t t_ms, const esc_foc_t *foc,
                            char *out_buf, size_t out_cap);

#ifdef __cplusplus
}
#endif

#endif /* ESC_PROTOCOL_H */
