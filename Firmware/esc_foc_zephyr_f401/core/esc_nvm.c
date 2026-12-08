#include "esc_nvm.h"

#include <stddef.h>
#include <string.h>

/* Guarantee exact 128-byte power-of-two Flash slot size at compile time */
typedef char esc_nvm_size_check_[(sizeof(esc_nvm_record_t) == ESC_NVM_SLOT_SIZE) ? 1 : -1];

uint32_t esc_nvm_crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    if (data == NULL) {
        return 0u;
    }
    for (size_t i = 0u; i < len; ++i) {
        crc ^= (uint32_t)data[i];
        for (uint8_t b = 0u; b < 8u; ++b) {
            if ((crc & 1u) != 0u) {
                crc = (crc >> 1) ^ 0xEDB88320u;
            } else {
                crc >>= 1;
            }
        }
    }
    return ~crc;
}

bool esc_nvm_record_valid(const esc_nvm_record_t *rec)
{
    if (rec == NULL) {
        return false;
    }
    if (rec->magic != ESC_NVM_MAGIC ||
        rec->version < 1u || rec->version > ESC_NVM_VERSION ||
        rec->seq == 0u) {
        return false;
    }
    uint32_t expected = esc_nvm_crc32((const uint8_t *)rec, offsetof(esc_nvm_record_t, crc32));
    return rec->crc32 == expected;
}

static bool slot_is_erased(const uint8_t *buf, size_t len)
{
    for (size_t i = 0u; i < len; ++i) {
        if (buf[i] != 0xFFu) {
            return false;
        }
    }
    return true;
}

int esc_nvm_load(const esc_nvm_backend_t *be, esc_nvm_record_t *out_rec, esc_nvm_status_t *out_st)
{
    if (out_st != NULL) {
        out_st->seq      = 0u;
        out_st->slot_idx = 0u;
        out_st->valid    = false;
    }
    if (be == NULL || be->read == NULL || be->size_bytes < ESC_NVM_SLOT_SIZE) {
        return -1;
    }

    uint32_t         n_slots  = be->size_bytes / ESC_NVM_SLOT_SIZE;
    bool             found    = false;
    uint32_t         best_seq = 0u;
    uint32_t         best_idx = 0u;
    esc_nvm_record_t best_rec;
    esc_nvm_record_t cand;

    for (uint32_t i = 0u; i < n_slots; ++i) {
        if (be->read(be->ctx, i * ESC_NVM_SLOT_SIZE, &cand, sizeof(cand)) != 0) {
            return -1;
        }
        if (slot_is_erased((const uint8_t *)&cand, sizeof(cand))) {
            break; /* Append-only log stops at first erased slot */
        }
        if (esc_nvm_record_valid(&cand)) {
            if (!found || cand.seq > best_seq) {
                found    = true;
                best_seq = cand.seq;
                best_idx = i;
                best_rec = cand;
            }
        }
    }

    if (!found) {
        return -2; /* Empty or no valid record */
    }
    if (out_rec != NULL) {
        *out_rec = best_rec;
    }
    if (out_st != NULL) {
        out_st->seq      = best_seq;
        out_st->slot_idx = best_idx;
        out_st->valid    = true;
    }
    return 0;
}

int esc_nvm_save(const esc_nvm_backend_t *be, const esc_nvm_record_t *rec, esc_nvm_status_t *out_st)
{
    if (be == NULL || be->read == NULL || be->write_word == NULL || be->erase_sector == NULL ||
        be->size_bytes < ESC_NVM_SLOT_SIZE || rec == NULL) {
        return -1;
    }

    uint32_t         n_slots   = be->size_bytes / ESC_NVM_SLOT_SIZE;
    uint32_t         next_slot = n_slots;
    uint32_t         last_seq  = 0u;
    esc_nvm_record_t scan;

    for (uint32_t i = 0u; i < n_slots; ++i) {
        if (be->read(be->ctx, i * ESC_NVM_SLOT_SIZE, &scan, sizeof(scan)) != 0) {
            return -1;
        }
        if (slot_is_erased((const uint8_t *)&scan, sizeof(scan))) {
            next_slot = i;
            break;
        }
        if (esc_nvm_record_valid(&scan) && scan.seq > last_seq) {
            last_seq = scan.seq;
        }
    }

    if (next_slot >= n_slots) {
        if (be->erase_sector(be->ctx) != 0) {
            return -1;
        }
        next_slot = 0u;
    }

    esc_nvm_record_t to_write = *rec;
    to_write.magic   = ESC_NVM_MAGIC;
    to_write.version = ESC_NVM_VERSION;
    to_write.seq     = (last_seq < 0xFFFFFFFFu) ? (last_seq + 1u) : 1u;
    to_write.crc32   = esc_nvm_crc32((const uint8_t *)&to_write, offsetof(esc_nvm_record_t, crc32));

    uint32_t base_off = next_slot * ESC_NVM_SLOT_SIZE;
    uint32_t words[ESC_NVM_SLOT_SIZE / 4u];
    memcpy(words, &to_write, sizeof(words));

    /* Write payload first, commit magic (word 0) and crc32 (last word) cleanly */
    for (uint32_t w = 1u; w < (ESC_NVM_SLOT_SIZE / 4u); ++w) {
        if (be->write_word(be->ctx, base_off + w * 4u, words[w]) != 0) {
            return -1;
        }
    }
    if (be->write_word(be->ctx, base_off, words[0]) != 0) {
        return -1;
    }

    /* Read-back verify */
    esc_nvm_record_t verify;
    if (be->read(be->ctx, base_off, &verify, sizeof(verify)) != 0 ||
        !esc_nvm_record_valid(&verify) ||
        memcmp(&verify, &to_write, sizeof(verify)) != 0) {
        return -1;
    }

    if (out_st != NULL) {
        out_st->seq      = to_write.seq;
        out_st->slot_idx = next_slot;
        out_st->valid    = true;
    }
    return 0;
}

int esc_nvm_reset(const esc_nvm_backend_t *be)
{
    if (be == NULL || be->erase_sector == NULL) {
        return -1;
    }
    return be->erase_sector(be->ctx);
}
