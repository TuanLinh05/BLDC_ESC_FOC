#ifndef ESC_PROTOCOL_H
#define ESC_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#include "esc_foc_scope.h"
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
    uint16_t isr_last_us_x10; /* Last 16 kHz FOC ISR duration in 0.1 us (e.g. 245 = 24.5 us) */
    uint16_t isr_max_us_x10;  /* Peak 16 kHz FOC ISR duration in 0.1 us */
    uint32_t isr_overruns;    /* Count of ADC OVR or ISR ticks exceeding 52 us budget */
    uint32_t dma_rate_hz;     /* Measured DMA2_Stream0 TC callback rate (Hz) */
} esc_perf_stats_t;

typedef struct {
    void (*on_cal_zero_req)(void *ctx);
    void (*on_stream_period_set)(void *ctx, uint16_t period_ms);
    void (*on_get_enc_status)(void *ctx, esc_enc_status_t *out);
    /* v3.4 / v3.5 optional hooks (NULL-safe for backward compatibility) */
    esc_foc_scope_t *scope;
    void (*on_scope_dump_req)(void *ctx);
    int (*on_nvm_save)(void *ctx, uint32_t *out_seq, uint32_t *out_slot);
    int (*on_nvm_load)(void *ctx, uint32_t *out_seq, uint32_t *out_slot);
    int (*on_nvm_reset)(void *ctx);
    void (*on_get_perf)(void *ctx, bool reset, esc_perf_stats_t *out);
    bool (*on_run_perf_bench)(void *ctx, uint8_t mode, esc_perf_stats_t *out);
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

/* Format 16 kHz scope dump sample line:
 * CAP,<idx>,<iu>,<iv>,<iw>,<id>,<iq>,<vd>,<vq>,<theta_cdeg>,<vbus>,<rpm>*CC\n */
size_t esc_proto_format_scope_sample(uint16_t idx, const esc_foc_scope_sample_t *s,
                                     char *out_buf, size_t out_cap);

/* Format 200 Hz synchronized trajectory / 6-step benchmark line:
 * TRJ,<t_ms>,<pos_ref_mdeg>,<pos_mdeg>,<vel_ref_drpm>,<vel_drpm>,<id_ma>,<iq_ma>,<sec>,<hilo>,<duty_pm>*CC\n */
size_t esc_proto_format_traj(uint32_t t_ms, const esc_foc_t *foc,
                             char *out_buf, size_t out_cap);

#ifdef __cplusplus
}
#endif

#endif /* ESC_PROTOCOL_H */
