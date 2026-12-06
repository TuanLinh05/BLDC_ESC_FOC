#ifndef ESC_NVM_H
#define ESC_NVM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ESC_NVM_MAGIC       0x45534334u /* "ESC4" */
#define ESC_NVM_VERSION     1u
#define ESC_NVM_SLOT_SIZE   128u        /* 128 KB Sector 5 / 128 B = 1,024 append-only wear-leveled slots */

#define ESC_NVM_FLAG_CAL_VALID     (1u << 0)
#define ESC_NVM_FLAG_IDENT_RS      (1u << 1)
#define ESC_NVM_FLAG_IDENT_LS      (1u << 2)
#define ESC_NVM_FLAG_IDENT_FLUX    (1u << 3)
#define ESC_NVM_FLAG_ENC_CAL       (1u << 4)

/* Persistent 128-byte record stored append-only in STM32F401 Flash Sector 5 (0x08020000). */
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t flags;
    uint32_t seq;

    /* Zero-current INA240 offsets (mV) */
    uint16_t cal_zero_mv[4];

    /* Motor & FOC inner/observer parameters */
    uint8_t  pole_pairs;
    uint8_t  fly_en;
    uint8_t  delay_comp_en;
    int8_t   enc_dir;

    float    rs_ohm;
    float    ls_h;
    float    flux_wb;
    float    obs_dt_frac;
    float    curr_bw_hz;
    float    obs_bw_rads;
    float    iq_max_a;
    float    spd_kp_a_per_rpm;
    float    spd_ki_a_per_rpms;

    /* v3.3 / v3.4 advanced parameters */
    float    rpm_slew_rate;
    float    fw_max_id_a;
    float    vbus_regen_start_v;
    float    vbus_regen_max_v;
    float    dob_bw_hz;
    float    rotor_j_kgm2;
    float    mod_max;
    float    enc_zero_rad;

    /* Safety limits */
    uint32_t imax_ma;
    uint32_t vmin_mv;
    uint32_t vmax_mv;
    uint16_t max_duty_permille;
    uint16_t reserved_u16;

    uint32_t reserved[4];
    uint32_t crc32; /* IEEE 802.3 CRC-32 over all preceding bytes */
} esc_nvm_record_t;

typedef struct {
    int (*read)(void *ctx, uint32_t offset, void *buf, size_t len);
    int (*write_word)(void *ctx, uint32_t offset, uint32_t word);
    int (*erase_sector)(void *ctx);
    uint32_t size_bytes;
    void    *ctx;
} esc_nvm_backend_t;

typedef struct {
    uint32_t seq;
    uint32_t slot_idx;
    bool     valid;
} esc_nvm_status_t;

uint32_t esc_nvm_crc32(const uint8_t *data, size_t len);
bool     esc_nvm_record_valid(const esc_nvm_record_t *rec);

/* Scan append-only Flash sector and load newest valid CRC-32 record (tolerates torn writes). */
int      esc_nvm_load(const esc_nvm_backend_t *be, esc_nvm_record_t *out_rec, esc_nvm_status_t *out_st);

/* Append record to next erased 128-byte slot; erases sector only when full (every 1024 saves). */
int      esc_nvm_save(const esc_nvm_backend_t *be, const esc_nvm_record_t *rec, esc_nvm_status_t *out_st);

/* Erase entire Flash storage sector (factory reset). */
int      esc_nvm_reset(const esc_nvm_backend_t *be);

#ifdef __cplusplus
}
#endif

#endif /* ESC_NVM_H */
