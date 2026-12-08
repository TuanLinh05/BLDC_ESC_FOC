#ifndef ESC_NVM_H
#define ESC_NVM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ESC_NVM_MAGIC       0x45534334u /* "ESC4" */
#define ESC_NVM_VERSION     4u
#define ESC_NVM_SLOT_SIZE   128u        /* 128 KB Sector 5 / 128 B = 1,024 append-only wear-leveled slots */

#define ESC_NVM_FLAG_CAL_VALID     (1u << 0)
#define ESC_NVM_FLAG_IDENT_RS      (1u << 1)
#define ESC_NVM_FLAG_IDENT_LS      (1u << 2)
#define ESC_NVM_FLAG_IDENT_FLUX    (1u << 3)
#define ESC_NVM_FLAG_ENC_CAL       (1u << 4)
#define ESC_NVM_FLAG_HOME_CAL      (1u << 5) /* v3.9 Persistent MT6701 absolute dial 0-deg Home */

/* Packed boot chime song selector in flags[11:8]: 0=default(Mario), 1..4=song+1, 15=muted */
#define ESC_NVM_BOOTSONG_SHIFT     8u
#define ESC_NVM_BOOTSONG_MASK      0x0F00u
#define ESC_NVM_BOOTSONG_MUTE      15u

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
    uint16_t pos_kd_milli;       /* v3.6 Position velocity damping ratio x1000 (0..1000) */

    /* v3.5 waveform quality, v3.6 position & v3.9 persistent Home (exact 128 B slot preserved!) */
    uint16_t deadtime_x10000;    /* Dead-time comp fraction x10000 (0..400 = 0.0000..0.0400) */
    uint16_t home_zero_u16;      /* v3.9 Persistent MT6701 Home angle [0..65535 -> 0..2*pi, 0.0055 deg] */
    float    h6_kr_ohm;
    float    pos_kp_rpm_deg;     /* v3.6 Position proportional gain (RPM/deg, 0..50) */
    uint16_t pos_ki_mrpm_degs;   /* v3.6 Position integral gain (mRPM/(deg*s), 0..50000) */
    uint16_t pos_max_rpm;        /* v3.6 Max positioning slew speed (RPM, 100..6000) */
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
