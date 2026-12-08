/*
 * hw_flash_nvm.c — Direct STM32F401CCU6 Sector 5 (0x08020000, 128 KB) Flash backend for esc_nvm.
 * Matches boards/blackpill_f401cc.overlay storage_partition (Sector 5, 128 KB).
 * Strictly IDLE-only: refuses writes/erases if ANY power stage (FOC, STATIC, PWM, STEP6) is active.
 * Flushes STM32F401 ART Accelerator D-Cache/I-Cache after every write/erase (RM0368 §3.5.2).
 */

#include "hw_flash_nvm.h"

#include <string.h>
#include <stm32f4xx.h>
#include <zephyr/irq.h>

#include "hw_foc_power.h"

#define STM32F401_SEC5_ADDR     0x08020000u
#define STM32F401_SEC5_SIZE     (128u * 1024u)
#define STM32F401_SEC5_NUM      5u

#define FLASH_KEY1_VAL          0x45670123u
#define FLASH_KEY2_VAL          0xCDEF89ABu
#define FLASH_ERR_BITS          (FLASH_SR_SOP | FLASH_SR_WRPERR | FLASH_SR_PGAERR | \
                                 FLASH_SR_PGPERR | FLASH_SR_PGSERR | FLASH_SR_RDERR)
#define FLASH_CLEAR_FLAGS       (FLASH_SR_EOP | FLASH_ERR_BITS)

static hw_flash_wdt_feed_fn g_wdt_feed = NULL;

static void flash_wait_busy(void)
{
    while ((FLASH->SR & FLASH_SR_BSY) != 0u) {
        /* Wait for STM32F401 Flash controller */
    }
}

static void flash_flush_art_cache(bool flush_icache)
{
    /* RM0368 §3.5.2: DCRST/ICRST must only be written while DCEN/ICEN is disabled. */
    if ((FLASH->ACR & FLASH_ACR_DCEN) != 0u) {
        FLASH->ACR &= ~FLASH_ACR_DCEN;
        FLASH->ACR |= FLASH_ACR_DCRST;
        FLASH->ACR &= ~FLASH_ACR_DCRST;
        FLASH->ACR |= FLASH_ACR_DCEN;
    }
    if (flush_icache && (FLASH->ACR & FLASH_ACR_ICEN) != 0u) {
        FLASH->ACR &= ~FLASH_ACR_ICEN;
        FLASH->ACR |= FLASH_ACR_ICRST;
        FLASH->ACR &= ~FLASH_ACR_ICRST;
        FLASH->ACR |= FLASH_ACR_ICEN;
    }
    __DSB();
    __ISB();
}

static bool flash_unlock(void)
{
    if ((FLASH->CR & FLASH_CR_LOCK) != 0u) {
        FLASH->KEYR = FLASH_KEY1_VAL;
        FLASH->KEYR = FLASH_KEY2_VAL;
    }
    return (FLASH->CR & FLASH_CR_LOCK) == 0u;
}

static void flash_lock(void)
{
    FLASH->CR |= FLASH_CR_LOCK;
}

static int sec5_read(void *ctx, uint32_t offset, void *buf, size_t len)
{
    (void)ctx;
    if (buf == NULL || offset > STM32F401_SEC5_SIZE || len > (STM32F401_SEC5_SIZE - offset)) {
        return -1;
    }
    const uint8_t *src = (const uint8_t *)(uintptr_t)(STM32F401_SEC5_ADDR + offset);
    memcpy(buf, src, len);
    return 0;
}

static int sec5_write_word(void *ctx, uint32_t offset, uint32_t word)
{
    (void)ctx;
    if (hw_foc_power_is_any_active() || (offset & 3u) != 0u ||
        offset + 4u > STM32F401_SEC5_SIZE) {
        return -1;
    }

    unsigned int key = irq_lock();
    flash_wait_busy();
    FLASH->SR = FLASH_CLEAR_FLAGS;
    if (!flash_unlock()) {
        irq_unlock(key);
        return -1;
    }

    /* Program 32-bit word (PSIZE = 10b for 2.7..3.6 V VDD on BlackPill 3.3 V) */
    FLASH->CR = (FLASH->CR & ~(FLASH_CR_PSIZE_Msk | FLASH_CR_SER | FLASH_CR_MER)) |
                FLASH_CR_PSIZE_1 | FLASH_CR_PG;
    (void)FLASH->CR;
    __DSB();

    volatile uint32_t *dst = (volatile uint32_t *)(uintptr_t)(STM32F401_SEC5_ADDR + offset);
    *dst = word;
    __DSB();
    flash_wait_busy();

    uint32_t sr = FLASH->SR;
    FLASH->CR &= ~FLASH_CR_PG;
    flash_lock();
    flash_flush_art_cache(false);
    uint32_t readback = *dst;
    irq_unlock(key);

    if ((sr & FLASH_ERR_BITS) != 0u) {
        return -1;
    }
    return (readback == word) ? 0 : -1;
}

static int sec5_erase_sector(void *ctx)
{
    (void)ctx;
    if (hw_foc_power_is_any_active()) {
        return -1;
    }
    if (g_wdt_feed != NULL) {
        g_wdt_feed();
    }

    unsigned int key = irq_lock();
    flash_wait_busy();
    FLASH->SR = FLASH_CLEAR_FLAGS;
    if (!flash_unlock()) {
        irq_unlock(key);
        return -1;
    }

    /* Erase Sector 5 (128 KB): PSIZE = 32-bit, SNB = 5, SER = 1, STRT = 1 */
    uint32_t cr = FLASH->CR;
    cr &= ~(FLASH_CR_PSIZE_Msk | FLASH_CR_SNB_Msk | FLASH_CR_PG | FLASH_CR_MER);
    cr |= FLASH_CR_PSIZE_1 | (STM32F401_SEC5_NUM << FLASH_CR_SNB_Pos) | FLASH_CR_SER;
    FLASH->CR = cr;
    FLASH->CR |= FLASH_CR_STRT;
    (void)FLASH->CR;
    __DSB();
    flash_wait_busy();

    uint32_t sr = FLASH->SR;
    FLASH->CR &= ~(FLASH_CR_SER | FLASH_CR_SNB_Msk);
    flash_lock();
    flash_flush_art_cache(true);
    irq_unlock(key);

    if (g_wdt_feed != NULL) {
        g_wdt_feed();
    }
    if ((sr & FLASH_ERR_BITS) != 0u) {
        return -1;
    }
    return 0;
}

void hw_flash_nvm_init(esc_nvm_backend_t *out_be, hw_flash_wdt_feed_fn feed_wdt)
{
    g_wdt_feed = feed_wdt;
    if (out_be == NULL) {
        return;
    }
    out_be->size_bytes   = STM32F401_SEC5_SIZE;
    out_be->read         = sec5_read;
    out_be->write_word   = sec5_write_word;
    out_be->erase_sector = sec5_erase_sector;
    out_be->ctx          = NULL;
}
