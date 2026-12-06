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
    void *ctx;
} esc_proto_hooks_t;

/* CRC-8/SMBUS (poly 0x07, init 0x00) */
uint8_t esc_crc8(const uint8_t *data, size_t len);

/* Verify optional "*XX" suffix on ASCII frame (returns payload length, or -1 if invalid CRC).
 * Bare "STOP" without CRC is explicitly permitted for terminal emergency stop. */
int esc_proto_verify_frame(const char *line, char *payload_out, size_t payload_cap);

/* Append "*XX\n" CRC trailer to payload_in and write to out_buf. Returns length or 0 on overflow. */
size_t esc_proto_wrap_frame(const char *payload_in, char *out_buf, size_t out_cap);

/* Execute one received ASCII command line against safety state machine.
 * Writes framed response ("OK,...*XX\n" or "ERR,...*XX\n") into resp_buf. */
size_t esc_proto_handle_line(const char *line, esc_safety_t *sm, const esc_meas_t *meas,
                             const esc_cal_t *cal, uint32_t now_ms,
                             const esc_proto_hooks_t *hooks,
                             char *resp_buf, size_t resp_cap);

/* Format framed telemetry line:
 * TEL,<t_ms>,<mode>,<fault_hex>,<fet_hex>,<zcd_hex>,<raw0..7>,<vdda_mv>,
 *     <iu_ma>,<iv_ma>,<iw_ma>,<itot_ma>,<vbus_mv>,<vu_mv>,<vv_mv>,<vw_mv>*<XX>\n */
size_t esc_proto_format_telemetry(uint32_t t_ms, const esc_safety_t *sm,
                                  const esc_raw_sample_t *raw, const esc_meas_t *meas,
                                  char *out_buf, size_t out_cap);

#ifdef __cplusplus
}
#endif

#endif /* ESC_PROTOCOL_H */
