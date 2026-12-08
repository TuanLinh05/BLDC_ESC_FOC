#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "esc_foc_math.h"
#include "esc_foc_scope.h"
#include "esc_nvm.h"

/* Simulated STM32F401 Sector 5 NOR Flash (128 KB, erased = 0xFF, strict 1->0 programming rule) */
#define SIM_FLASH_BYTES (128u * 1024u)

typedef struct {
    uint8_t  mem[SIM_FLASH_BYTES];
    uint32_t erase_count;
    uint32_t write_count;
    int      fail_after_writes; /* <0 = normal; >=0 = simulate power loss after N word writes */
} sim_nor_flash_t;

static int sim_flash_read(void *ctx, uint32_t offset, void *buf, size_t len)
{
    sim_nor_flash_t *f = (sim_nor_flash_t *)ctx;
    if (offset + len > SIM_FLASH_BYTES) {
        return -1;
    }
    memcpy(buf, &f->mem[offset], len);
    return 0;
}

static int sim_flash_write_word(void *ctx, uint32_t offset, uint32_t word)
{
    sim_nor_flash_t *f = (sim_nor_flash_t *)ctx;
    if ((offset & 3u) != 0u || offset + 4u > SIM_FLASH_BYTES) {
        return -1;
    }
    if (f->fail_after_writes == 0) {
        return -1; /* Simulated power loss mid-record! */
    }
    if (f->fail_after_writes > 0) {
        f->fail_after_writes--;
    }
    /* Enforce real NOR Flash rule: bits can ONLY transition 1 -> 0 without erase */
    uint32_t cur = 0u;
    memcpy(&cur, &f->mem[offset], 4u);
    if ((cur & word) != word) {
        return -1; /* Illegal 0 -> 1 programming attempt! */
    }
    uint32_t next = cur & word;
    memcpy(&f->mem[offset], &next, 4u);
    f->write_count++;
    return 0;
}

static int sim_flash_erase(void *ctx)
{
    sim_nor_flash_t *f = (sim_nor_flash_t *)ctx;
    memset(f->mem, 0xFF, sizeof(f->mem));
    f->erase_count++;
    return 0;
}

static void test_scope_immediate_decim_triggers_and_guards(void)
{
    esc_foc_scope_t sc;
    esc_foc_scope_init(&sc);
    assert(sc.state == ESC_SCOPE_IDLE);
    assert(esc_foc_scope_arm(NULL, 1u, ESC_SCOPE_TRIG_IMMED) == -1);
    assert(esc_foc_scope_arm(&sc, 0u, ESC_SCOPE_TRIG_IMMED) == -1);
    assert(esc_foc_scope_arm(&sc, 17u, ESC_SCOPE_TRIG_IMMED) == -1);

    /* 1. Immediate trigger at full 16 kHz (decim=1) */
    assert(esc_foc_scope_arm(&sc, 1u, ESC_SCOPE_TRIG_IMMED) == 0);
    assert(esc_foc_scope_fs_hz(&sc) == 16000u);
    for (uint32_t k = 0u; k < 600u; ++k) {
        float th = esc_foc_wrap_2pi((float)k * 0.1f);
        esc_foc_scope_push_isr(&sc, 1.5f * sinf(th), -0.75f, -0.75f,
                               0.05f, 1.5f, 0.1f, 2.5f, th, 12.01f, 3000.0f);
    }
    assert(sc.state == ESC_SCOPE_READY && sc.count == ESC_FOC_SCOPE_LEN);
    esc_foc_scope_sample_t s0, s511;
    assert(esc_foc_scope_get(&sc, 0u, &s0));
    assert(esc_foc_scope_get(&sc, 511u, &s511));
    assert(!esc_foc_scope_get(&sc, 512u, &s0));
    assert(s0.iq_ma == 1500 && s0.vbus_mv == 12010 && s0.rpm == 3000);
    assert(s0.theta_cdeg == 0u);

    /* 2. Electrical angle zero-crossing trigger (decim=2 -> 8 kHz) */
    assert(esc_foc_scope_arm(&sc, 2u, ESC_SCOPE_TRIG_THETA0) == 0);
    assert(esc_foc_scope_fs_hz(&sc) == 8000u);
    assert(sc.state == ESC_SCOPE_ARMED);
    float th = 3.0f; /* Start mid-cycle (~172 deg) */
    for (int k = 0; k < 1400 && sc.state != ESC_SCOPE_READY; ++k) {
        esc_foc_scope_push_isr(&sc, 1.0f, -0.5f, -0.5f, 0.0f, 1.0f, 0.0f, 2.0f, th, 12.0f, 2500.0f);
        th = esc_foc_wrap_2pi(th + 0.15f);
    }
    assert(sc.state == ESC_SCOPE_READY && sc.count == ESC_FOC_SCOPE_LEN);
    assert(esc_foc_scope_get(&sc, 0u, &s0));
    assert(s0.theta_cdeg < 1000u); /* Aligned within <10 deg after 0-deg crossing! */

    /* 3. Step trigger fires only after notify_step */
    assert(esc_foc_scope_arm(&sc, 1u, ESC_SCOPE_TRIG_STEP) == 0);
    for (int k = 0; k < 50; ++k) {
        esc_foc_scope_push_isr(&sc, 0, 0, 0, 0, 0.5f, 0, 1.0f, 0.0f, 12.0f, 2000.0f);
    }
    assert(sc.state == ESC_SCOPE_ARMED && sc.count == 0u);
    esc_foc_scope_notify_step(&sc);
    for (int k = 0; k < 520; ++k) {
        esc_foc_scope_push_isr(&sc, 0, 0, 0, 0, 2.5f, 0, 3.0f, 0.0f, 12.0f, 3500.0f);
    }
    assert(sc.state == ESC_SCOPE_READY && sc.count == ESC_FOC_SCOPE_LEN);
    assert(esc_foc_scope_get(&sc, 0u, &s0) && s0.iq_ma == 2500);

    /* 4. NaN / NULL guards */
    esc_foc_scope_push_isr(NULL, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    assert(esc_foc_scope_arm(&sc, 1u, ESC_SCOPE_TRIG_IMMED) == 0);
    esc_foc_scope_push_isr(&sc, NAN, INFINITY, -INFINITY, NAN, 0, 0, 0, NAN, NAN, NAN);
    assert(sc.count == 1u && sc.buf[0].iu_ma == 0 && sc.buf[0].iv_ma == 32767 && sc.buf[0].iw_ma == -32768);
}

static void test_nvm_wear_leveling_torn_write_crc_and_reset(void)
{
    static sim_nor_flash_t flash;
    memset(flash.mem, 0xFF, sizeof(flash.mem));
    flash.erase_count       = 0u;
    flash.write_count       = 0u;
    flash.fail_after_writes = -1;

    esc_nvm_backend_t be = {
        .read         = sim_flash_read,
        .write_word   = sim_flash_write_word,
        .erase_sector = sim_flash_erase,
        .size_bytes   = SIM_FLASH_BYTES,
        .ctx          = &flash,
    };

    /* 1. Empty erased Flash returns -2 */
    esc_nvm_record_t out;
    esc_nvm_status_t st;
    assert(esc_nvm_load(&be, &out, &st) == -2 && !st.valid);

    /* 2. Save real 2026-12-07 COM23 Auto-ID calibration record & verify exact round-trip */
    esc_nvm_record_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.flags              = ESC_NVM_FLAG_CAL_VALID | ESC_NVM_FLAG_IDENT_RS | ESC_NVM_FLAG_IDENT_LS |
                             ESC_NVM_FLAG_IDENT_FLUX | ESC_NVM_FLAG_HOME_CAL |
                             (uint16_t)(3u << ESC_NVM_BOOTSONG_SHIFT); /* Boot song #2 (Nokia) */
    rec.cal_zero_mv[0]     = 1636u;
    rec.cal_zero_mv[1]     = 1636u;
    rec.cal_zero_mv[2]     = 1636u;
    rec.cal_zero_mv[3]     = 1641u;
    rec.pole_pairs         = 7u;
    rec.fly_en             = 1u;
    rec.delay_comp_en      = 1u;
    rec.enc_dir            = 1;
    rec.rs_ohm             = 0.115f;
    rec.ls_h               = 14.0e-6f;
    rec.flux_wb            = 0.000895f;
    rec.obs_dt_frac        = 0.020f;
    rec.curr_bw_hz         = 250.0f;
    rec.obs_bw_rads        = 2000.0f;
    rec.iq_max_a           = 6.0f;
    rec.spd_kp_a_per_rpm   = 0.0020f;
    rec.spd_ki_a_per_rpms  = 0.0120f;
    rec.rpm_slew_rate      = 6000.0f;
    rec.fw_max_id_a        = 2.5f;
    rec.vbus_regen_start_v = 12.8f;
    rec.vbus_regen_max_v   = 13.6f;
    rec.dob_bw_hz          = 25.0f;
    rec.rotor_j_kgm2       = 4.5e-6f;
    rec.mod_max            = 0.98f;
    rec.imax_ma            = 10000u;
    rec.vmin_mv            = 9000u;
    rec.vmax_mv            = 15500u;
    rec.max_duty_permille  = 600u;
    rec.pos_kp_rpm_deg     = 3.25f;
    rec.pos_ki_mrpm_degs   = 450u;
    rec.pos_kd_milli       = 75u;
    rec.pos_max_rpm        = 1800u;
    rec.deadtime_x10000    = 120u;   /* 0.0120 */
    rec.home_zero_u16      = 23170u; /* ~127.27 deg persistent dial 0-deg Home */

    assert(esc_nvm_save(&be, &rec, &st) == 0);
    assert(st.valid && st.seq == 1u && st.slot_idx == 0u && flash.erase_count == 0u);
    assert(esc_nvm_load(&be, &out, &st) == 0);
    assert(st.seq == 1u && st.slot_idx == 0u);
    assert(out.version == ESC_NVM_VERSION && out.version == 4u);
    assert(out.cal_zero_mv[3] == 1641u && fabsf(out.rs_ohm - 0.115f) < 1e-6f && fabsf(out.ls_h - 14.0e-6f) < 1e-9f);
    assert(fabsf(out.pos_kp_rpm_deg - 3.25f) < 1e-5f && out.pos_ki_mrpm_degs == 450u);
    assert(out.pos_kd_milli == 75u && out.pos_max_rpm == 1800u);
    assert(out.deadtime_x10000 == 120u && out.home_zero_u16 == 23170u);
    assert((out.flags & ESC_NVM_FLAG_HOME_CAL) != 0u);
    assert(((out.flags & ESC_NVM_BOOTSONG_MASK) >> ESC_NVM_BOOTSONG_SHIFT) == 3u);

    /* 3. Simulate mid-write power loss on slot 1 (torn record -> load MUST recover seq=1 cleanly!) */
    rec.rs_ohm = 0.130f;
    flash.fail_after_writes = 10; /* Cut power halfway through slot 1 */
    assert(esc_nvm_save(&be, &rec, &st) == -1);
    flash.fail_after_writes = -1;
    assert(esc_nvm_load(&be, &out, &st) == 0);
    assert(st.seq == 1u && st.slot_idx == 0u && fabsf(out.rs_ohm - 0.115f) < 1e-6f);

    /* Next save skips torn slot 1 cleanly into erased slot 2! */
    assert(esc_nvm_save(&be, &rec, &st) == 0);
    assert(st.seq == 2u && st.slot_idx == 2u);
    assert(esc_nvm_load(&be, &out, &st) == 0 && st.seq == 2u && fabsf(out.rs_ohm - 0.130f) < 1e-6f);

    /* 4. Bit-flip CRC corruption (1->0) on slot 2 -> falls back cleanly to intact slot 0 (seq=1) */
    flash.mem[2u * ESC_NVM_SLOT_SIZE + offsetof(esc_nvm_record_t, cal_zero_mv[3])] &= 0xFEu;
    assert(esc_nvm_load(&be, &out, &st) == 0 && st.seq == 1u);

    /* 5. Full Sector-5 wear-leveling wrap-around: 1,030 saves MUST trigger exactly 1 sector erase */
    assert(esc_nvm_reset(&be) == 0 && flash.erase_count == 1u);
    for (uint32_t i = 1u; i <= 1030u; ++i) {
        rec.imax_ma = 5000u + i;
        assert(esc_nvm_save(&be, &rec, &st) == 0);
        assert(st.seq == i);
    }
    /* 1024 slots fill without erase; save #1025 triggers erase #2 and wraps to slot 0 -> #1030 is slot 5 */
    assert(flash.erase_count == 2u && st.slot_idx == 5u);
    assert(esc_nvm_load(&be, &out, &st) == 0 && st.seq == 1030u && out.imax_ma == 6030u);

    /* 6. Factory reset returns to empty */
    assert(esc_nvm_reset(&be) == 0);
    assert(esc_nvm_load(&be, &out, &st) == -2);
}

static void test_scope_coherent_phase_averaging(void)
{
    esc_foc_scope_t sc;
    esc_foc_scope_init(&sc);

    /* Coherent averaging >1 MUST reject IMMED/STEP and invalid avg counts */
    assert(esc_foc_scope_arm_avg(&sc, 1u, ESC_SCOPE_TRIG_IMMED, 4u) == -1);
    assert(esc_foc_scope_arm_avg(&sc, 1u, ESC_SCOPE_TRIG_THETA0, 3u) == -1);
    assert(esc_foc_scope_arm_avg(&sc, 1u, ESC_SCOPE_TRIG_THETA0, 4u) == 0);
    assert(sc.avg_target == 4u && sc.state == ESC_SCOPE_ARMED);

    /* Feed synthetic 350 Hz sine wave + alternating +/-200 mA per-sweep noise (cancels over 4 sweeps!) */
    const float w_e = 2.0f * ESC_FOC_PI * 350.0f;
    float th = 4.0f;
    for (int tick = 0; tick < 6000 && sc.state != ESC_SCOPE_READY; ++tick) {
        th += w_e * 62.5e-6f;
        if (th >= ESC_FOC_TWO_PI) {
            th -= ESC_FOC_TWO_PI;
        }
        float noise = ((sc.avg_done & 1u) == 0u) ? 0.20f : -0.20f;
        float iu    = 1.0f * sinf(th) + noise;
        float iv    = 1.0f * sinf(th - 2.0943951f) - 0.5f * noise;
        float iw    = 1.0f * sinf(th + 2.0943951f) - 0.5f * noise;
        esc_foc_scope_push_isr(&sc, iu, iv, iw, noise, 1.0f + noise, 0.1f, 2.4f, th, 12.0f, 3000.0f);
    }
    assert(sc.state == ESC_SCOPE_READY && sc.avg_done == 4u && sc.count == ESC_FOC_SCOPE_LEN);

    /* Verify alternating +/-200 mA noise cancelled cleanly on Id (expected ~0 mA) & Iq (~1000 mA) */
    esc_foc_scope_sample_t s;
    assert(esc_foc_scope_get(&sc, 100u, &s));
    assert(abs((int)s.id_ma) <= 5);
    assert(abs((int)s.iq_ma - 1000) <= 5);
}

int main(void)
{
    test_scope_immediate_decim_triggers_and_guards();
    test_scope_coherent_phase_averaging();
    test_nvm_wear_leveling_torn_write_crc_and_reset();
    printf("PASS: test_esc_scope_nvm (16 kHz Scope + Coherent Avg + Sector-5 Flash NVM)\n");
    return 0;
}
