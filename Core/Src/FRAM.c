/*
 * FRAM.c  —  Bootloader edition
 *
 * Low-level FRAM I/O, CRC functions, and the simplified metadata block
 * helpers used by the bootloader's JumpToApp function.
 */

#include "FRAM.h"
#include <string.h>

#define FRAM_LOAD_ATTEMPTS 3u

extern IWDG_HandleTypeDef hiwdg;

/* FRAMMETA_BL_InitDefaults() is a legacy single-copy initializer. It seeds
 * Golden A's fixed address; normal startup supplies complete Golden A/B facts
 * through FRAMMETA_BL_ReconcileGoldenManifests().                            */
#define BOOTLOADER_GOLDEN_SLOT_IDX   5u

// Flash address of the golden image — must match the golden image
// linker script FLASH ORIGIN and the slot index above.
// Slot 5 = Sector S4 @ 0x08010000.
#define BOOTLOADER_GOLDEN_FLASH_ADDR  0x08010000u

/* ============================================================================
 * CRC16-CCITT
 * init=0xFFFF, poly=0x1021 (same as application and ground software)
 * ============================================================================ */

static uint16_t CRC16_byte(uint16_t crc, uint8_t byte)
{
    for (uint8_t i = 0; i < 8; i++) {
        if (((crc & 0x8000u) >> 8) ^ (byte & 0x80u))
            crc = (crc << 1) ^ 0x1021u;
        else
            crc = (crc << 1);
        byte <<= 1;
    }
    return crc;
}

uint16_t Calc_CRC16(uint8_t* data, uint16_t length)
{
    uint16_t crc = 0xFFFFu;
    for (uint16_t i = 0; i < length; i++)
        crc = CRC16_byte(crc, data[i]);
    return crc;
}

/* ============================================================================
 * CRC-32
 * Reflected polynomial 0xEDB88320, init=0xFFFFFFFF, final XOR=0xFFFFFFFF.
 * This matches Python crcmod 'crc-32' used in img2obc.py and the application's
 * crc32_calc().  The polynomial and init value must be identical on all three
 * sides or image verification will always fail.
 * ============================================================================ */

uint32_t Calc_CRC32(const uint8_t* data, uint32_t length)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++)
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
    }
    return crc ^ 0xFFFFFFFFu;
}

/* ============================================================================
 * Low-level FRAM I/O
 * ============================================================================ */

HAL_StatusTypeDef writeFRAM(uint16_t addr, uint8_t* data, uint32_t size)
{
    // Timeout scaled to transfer size: 2ms per byte minimum, 500ms floor.
    // A 494-byte block write needs ~44ms at 100kHz — the old 50ms was too tight.
    uint32_t timeout = size * 2u;
    if (timeout < 500u) timeout = 500u;
    return HAL_I2C_Mem_Write(&hi2c4, FRAM_I2C_ADDR, addr, 2, data, size, timeout);
}

HAL_StatusTypeDef readFRAM(uint16_t addr, uint8_t* buf, uint32_t size)
{
    uint32_t timeout = size * 2u;
    if (timeout < 500u) timeout = 500u;
    return HAL_I2C_Mem_Read(&hi2c4, FRAM_I2C_ADDR_READ, addr, 2, buf, size, timeout);
}

/* ============================================================================
 * Per-slot record helpers
 * ============================================================================ */

/* Read a u32 stored little-endian starting at raw[offset]. */
static inline uint32_t read_u32_le(const uint8_t* raw, uint8_t offset)
{
    return  (uint32_t)raw[offset]
         | ((uint32_t)raw[offset + 1] <<  8)
         | ((uint32_t)raw[offset + 2] << 16)
         | ((uint32_t)raw[offset + 3] << 24);
}

static inline void write_u32_le(uint8_t* raw, uint8_t offset, uint32_t value)
{
    raw[offset + 0u] = (uint8_t)( value        & 0xFFu);
    raw[offset + 1u] = (uint8_t)((value >>  8) & 0xFFu);
    raw[offset + 2u] = (uint8_t)((value >> 16) & 0xFFu);
    raw[offset + 3u] = (uint8_t)((value >> 24) & 0xFFu);
}

uint32_t SLOT_GetFlashAddr(const uint8_t* rec)  { return read_u32_le(rec, SLOT_OFF_FLASH_ADDR);  }
uint32_t SLOT_GetImageSize(const uint8_t* rec)  { return read_u32_le(rec, SLOT_OFF_IMAGE_SIZE);  }
uint32_t SLOT_GetImageCRC32(const uint8_t* rec) { return read_u32_le(rec, SLOT_OFF_IMAGE_CRC32); }

void SLOT_RecalcCRC(uint8_t* rec)
{
    /* CRC16 covers bytes [2..19] — SLOT_RECORD_DATA_LEN = 18 bytes */
    uint16_t crc = Calc_CRC16(rec + 2, SLOT_RECORD_DATA_LEN);
    rec[SLOT_OFF_CRC16_HI] = (uint8_t)((crc >> 8) & 0xFFu);
    rec[SLOT_OFF_CRC16_LO] = (uint8_t)( crc        & 0xFFu);
}

bool SLOT_CRCValid(const uint8_t* rec)
{
    uint16_t computed = Calc_CRC16((uint8_t*)rec + 2, SLOT_RECORD_DATA_LEN);
    uint16_t stored   = ((uint16_t)rec[SLOT_OFF_CRC16_HI] << 8) | rec[SLOT_OFF_CRC16_LO];
    return computed == stored;
}

void SLOT_SetError(uint8_t* rec, uint8_t error_code)
{
    rec[SLOT_OFF_ERROR_CODE] = error_code;
    SLOT_RecalcCRC(rec);
}

/* ============================================================================
 * Block-level CRC helpers (internal)
 * ============================================================================ */

/* crc16 sits at the END of the struct, so one contiguous Calc_CRC16 call    */
/* covers the entire payload without needing a chained / continued variant.  */
static uint16_t block_crc(const fram_meta_block_t* b)
{
    return Calc_CRC16((uint8_t*)b, offsetof(fram_meta_block_t, crc16));
}

static bool valid_blk(const fram_meta_block_t* b)
{
    if (b->magic   != META_MAGIC) return false;
    if (b->version != META_VER)   return false;
    if (b->commit  != META_OK)    return false;
    return block_crc(b) == b->crc16;
}

static void recover_fram_i2c(void)
{
    HAL_I2C_DeInit(&hi2c4);

    __HAL_RCC_I2C4_FORCE_RESET();
    __NOP();
    __NOP();
    __HAL_RCC_I2C4_RELEASE_RESET();

    /* hi2c4.Init retains the configuration established by MX_I2C4_Init(). */
    HAL_I2C_Init(&hi2c4);
    HAL_I2CEx_ConfigAnalogFilter(&hi2c4, I2C_ANALOGFILTER_ENABLE);
    HAL_I2CEx_ConfigDigitalFilter(&hi2c4, 0);
}

static bool read_valid_copy(uint16_t addr, fram_meta_block_t* out)
{
    if (out == NULL)
        return false;

    for (uint8_t attempt = 0u; attempt < FRAM_LOAD_ATTEMPTS; attempt++) {
        HAL_IWDG_Refresh(&hiwdg);

        if (readFRAM(addr, (uint8_t*)out, sizeof(*out)) == HAL_OK &&
            valid_blk(out)) {
            return true;
        }

        if ((attempt + 1u) < FRAM_LOAD_ATTEMPTS) {
            recover_fram_i2c();
            HAL_Delay(2u);
        }
    }

    return false;
}

static bool manifest_policy_valid(const fram_golden_manifest_t* image)
{
    if (image == NULL || image->image_size < 8u)
        return false;

    if (image->slot_id == 5u) {
        return image->bank_id == 0u &&
               image->flash_addr == 0x08010000u &&
               image->image_size <= 0x00010000u;
    }

    if (image->slot_id == 17u) {
        return image->bank_id == 1u &&
               image->flash_addr == 0x08110000u &&
               image->image_size <= 0x00010000u;
    }

    return false;
}

static bool record_matches_manifest(const uint8_t* rec,
                                    const fram_golden_manifest_t* image)
{
    return rec != NULL &&
           manifest_policy_valid(image) &&
           SLOT_CRCValid(rec) &&
           rec[SLOT_OFF_IMAGE_INDEX] == image->slot_id &&
           rec[SLOT_OFF_BANK_ID] == image->bank_id &&
           SLOT_GetFlashAddr(rec) == image->flash_addr &&
           SLOT_GetImageSize(rec) == image->image_size &&
           SLOT_GetImageCRC32(rec) == image->image_crc;
}

static bool block_has_all_manifests(
    const fram_meta_block_t* blk,
    const fram_golden_manifest_t* images,
    uint8_t image_count)
{
    if (blk == NULL)
        return false;

    for (uint8_t i = 0u; i < image_count; i++) {
        if (!record_matches_manifest(blk->rec[images[i].slot_id - 1u],
                                     &images[i])) {
            return false;
        }
    }

    return true;
}

static void initialize_empty_block(fram_meta_block_t* blk,
                                   uint8_t active_slot)
{
    memset(blk, 0xFFu, sizeof(*blk));
    blk->magic = META_MAGIC;
    blk->version = META_VER;
    blk->seq = 0u;
    blk->active_idx = active_slot;

    for (uint8_t i = 0u; i < NUM_SLOTS; i++) {
        uint8_t* rec = blk->rec[i];
        memset(rec, 0, 20u);
        rec[SLOT_OFF_IMAGE_INDEX] = (uint8_t)(i + 1u);
        rec[SLOT_OFF_BOOT_COUNTER] = 3u;
        rec[SLOT_OFF_BOOT_FB] = BOOT_NEW_IMAGE;
        rec[SLOT_OFF_NEW_META] = META_CONFIRMED;
        rec[SLOT_OFF_ERROR_CODE] = NO_BOOT_ERROR;
        SLOT_RecalcCRC(rec);
    }
}

static void apply_manifest(fram_meta_block_t* blk,
                           const fram_golden_manifest_t* image)
{
    uint8_t* rec = blk->rec[image->slot_id - 1u];

    write_u32_le(rec, SLOT_OFF_FLASH_ADDR, image->flash_addr);
    write_u32_le(rec, SLOT_OFF_IMAGE_SIZE, image->image_size);
    write_u32_le(rec, SLOT_OFF_IMAGE_CRC32, image->image_crc);
    rec[SLOT_OFF_BANK_ID] = image->bank_id;
    rec[SLOT_OFF_IMAGE_INDEX] = image->slot_id;
    rec[SLOT_OFF_BOOT_COUNTER] = 3u;
    rec[SLOT_OFF_BOOT_FB] = BOOT_NEW_IMAGE;
    rec[SLOT_OFF_NEW_META] =
        (blk->active_idx == image->slot_id) ? META_PENDING : META_CONFIRMED;
    rec[SLOT_OFF_ERROR_CODE] = NO_BOOT_ERROR;
    SLOT_RecalcCRC(rec);
}

static bool write_block_verified_at(fram_meta_block_t* blk,
                                    uint16_t dst,
                                    uint16_t seq)
{
    fram_meta_block_t next = *blk;
    next.seq = seq;

    next.commit = META_OK;
    next.crc16 = block_crc(&next);

    next.commit = META_WIP;
    if (writeFRAM(dst, (uint8_t*)&next, sizeof(next)) != HAL_OK)
        return false;

    uint8_t ok = META_OK;
    if (writeFRAM(dst + offsetof(fram_meta_block_t, commit),
                  &ok, 1u) != HAL_OK) {
        return false;
    }

    fram_meta_block_t check;
    if (readFRAM(dst, (uint8_t*)&check, sizeof(check)) != HAL_OK ||
        !valid_blk(&check)) {
        return false;
    }

    *blk = check;
    return true;
}

/* ============================================================================
 * Metadata block API
 * ============================================================================ */

bool FRAMMETA_BL_Load(fram_meta_block_t* out, uint16_t* cur_addr_out)
{
    if (out == NULL || cur_addr_out == NULL)
        return false;

    for (uint8_t attempt = 0u; attempt < FRAM_LOAD_ATTEMPTS; attempt++) {
        fram_meta_block_t A, B;
        bool va = false, vb = false;

        HAL_IWDG_Refresh(&hiwdg);

        if (readFRAM(FRAM_META_BLK_A_ADDR, (uint8_t*)&A, sizeof(A)) == HAL_OK)
            va = valid_blk(&A);
        if (readFRAM(FRAM_META_BLK_B_ADDR, (uint8_t*)&B, sizeof(B)) == HAL_OK)
            vb = valid_blk(&B);

        if (va && vb) {
            /* Both valid — pick the newer one by sequence counter. */
            if ((int16_t)(B.seq - A.seq) > 0) {
                *out = B;
                *cur_addr_out = FRAM_META_BLK_B_ADDR;
            } else {
                *out = A;
                *cur_addr_out = FRAM_META_BLK_A_ADDR;
            }
            return true;
        }

        if (va) {
            *out = A;
            *cur_addr_out = FRAM_META_BLK_A_ADDR;
            return true;
        }

        if (vb) {
            *out = B;
            *cur_addr_out = FRAM_META_BLK_B_ADDR;
            return true;
        }

        if ((attempt + 1u) < FRAM_LOAD_ATTEMPTS) {
            recover_fram_i2c();
            HAL_Delay(2u);
        }
    }

    return false;
}

bool FRAMMETA_BL_InitDefaults(uint8_t active_idx)
{
    fram_meta_block_t blk;
    memset(&blk, 0xFFu, sizeof(blk));

    blk.magic      = META_MAGIC;
    blk.version    = META_VER;
    blk.seq        = 1;
    blk.active_idx = active_idx;
	

    for (uint8_t i = 0; i < NUM_SLOTS; i++) {
        uint8_t* raw = blk.rec[i];
        memset(raw, 0, 20);
        raw[SLOT_OFF_IMAGE_INDEX]  = i + 1;
        raw[SLOT_OFF_BOOT_COUNTER] = 3;
        raw[SLOT_OFF_BOOT_FB]      = BOOT_NEW_IMAGE;
        raw[SLOT_OFF_NEW_META]     = (i == (uint8_t)(active_idx - 1u))
                                    ? META_PENDING : META_CONFIRMED;
        raw[SLOT_OFF_ERROR_CODE]   = NO_BOOT_ERROR;

        // Seed Golden A's address for the legacy default block. Its size and
        // CRC remain zero until manifest reconciliation supplies them. All
        // other slots keep address zero until reconciliation or OTA install.
        if (i == (uint8_t)(BOOTLOADER_GOLDEN_SLOT_IDX - 1u)) {
            uint32_t addr = BOOTLOADER_GOLDEN_FLASH_ADDR;
            raw[SLOT_OFF_FLASH_ADDR + 0] = (uint8_t)( addr        & 0xFF);
            raw[SLOT_OFF_FLASH_ADDR + 1] = (uint8_t)((addr >>  8) & 0xFF);
            raw[SLOT_OFF_FLASH_ADDR + 2] = (uint8_t)((addr >> 16) & 0xFF);
            raw[SLOT_OFF_FLASH_ADDR + 3] = (uint8_t)((addr >> 24) & 0xFF);
        }

        SLOT_RecalcCRC(raw);
    }

    // Compute CRC with META_OK so it matches the final committed state
    blk.commit = META_OK;
    blk.crc16  = block_crc(&blk);

    // Write body with META_WIP so an interrupted write is detectable on readback
    blk.commit = META_WIP;
    if (writeFRAM(FRAM_META_BLK_A_ADDR, (uint8_t*)&blk, sizeof(blk)) != HAL_OK)
        return false;

    // Write commit byte last — this is what makes the block pass valid_blk()
    uint8_t ok = META_OK;
    if (writeFRAM(FRAM_META_BLK_A_ADDR + offsetof(fram_meta_block_t, commit),
                &ok, 1) != HAL_OK)
        return false;

    return true;
}

bool FRAMMETA_BL_CommitNext(fram_meta_block_t* blk, uint16_t cur_addr)
{
    if (blk == NULL)
        return false;

    uint16_t dst = (cur_addr == FRAM_META_BLK_A_ADDR)
                   ? FRAM_META_BLK_B_ADDR
                   : FRAM_META_BLK_A_ADDR;

    /*
     * Build the next generation locally. If the transaction fails, the
     * caller's working copy remains unchanged and can be retried safely.
     */
    fram_meta_block_t next = *blk;
    next.seq = (uint16_t)(next.seq + 1u);

    next.commit = META_OK;
    next.crc16  = block_crc(&next);

    next.commit = META_WIP;
    if (writeFRAM(dst, (uint8_t*)&next, sizeof(next)) != HAL_OK)
        return false;

    uint8_t ok = META_OK;
    if (writeFRAM(dst + offsetof(fram_meta_block_t, commit),
                  &ok, 1) != HAL_OK)
        return false;

    /*
     * HAL_OK only confirms the I2C transaction. Read back the complete block
     * and verify its header, final commit marker, and block CRC.
     */
    fram_meta_block_t check;
    if (readFRAM(dst, (uint8_t*)&check, sizeof(check)) != HAL_OK)
        return false;

    if (!valid_blk(&check))
        return false;

    *blk = check;
    return true;
}

bool FRAMMETA_BL_ReconcileGoldenManifests(
    const fram_golden_manifest_t* images,
    uint8_t image_count,
    uint8_t default_active_slot)
{
    if (image_count == 0u)
        return true;

    if (images == NULL || default_active_slot < 1u ||
        default_active_slot > NUM_SLOTS) {
        return false;
    }

    for (uint8_t i = 0u; i < image_count; i++) {
        if (!manifest_policy_valid(&images[i]))
            return false;

        for (uint8_t j = (uint8_t)(i + 1u); j < image_count; j++) {
            if (images[i].slot_id == images[j].slot_id)
                return false;
        }
    }

    fram_meta_block_t copy_a;
    fram_meta_block_t copy_b;
    bool valid_a = read_valid_copy(FRAM_META_BLK_A_ADDR, &copy_a);
    bool valid_b = read_valid_copy(FRAM_META_BLK_B_ADDR, &copy_b);

    fram_meta_block_t blk;
    uint16_t selected_addr = FRAM_META_BLK_A_ADDR;
    bool metadata_available = valid_a || valid_b;

    if (valid_a && valid_b) {
        if ((int16_t)(copy_b.seq - copy_a.seq) > 0) {
            blk = copy_b;
            selected_addr = FRAM_META_BLK_B_ADDR;
        } else {
            blk = copy_a;
            selected_addr = FRAM_META_BLK_A_ADDR;
        }
    } else if (valid_a) {
        blk = copy_a;
        selected_addr = FRAM_META_BLK_A_ADDR;
    } else if (valid_b) {
        blk = copy_b;
        selected_addr = FRAM_META_BLK_B_ADDR;
    } else {
        bool default_present = false;
        for (uint8_t i = 0u; i < image_count; i++) {
            if (images[i].slot_id == default_active_slot) {
                default_present = true;
                break;
            }
        }

        initialize_empty_block(
            &blk,
            default_present ? default_active_slot : images[0].slot_id);
    }

    bool selected_changed = !metadata_available;

    for (uint8_t i = 0u; i < image_count; i++) {
        if (!record_matches_manifest(blk.rec[images[i].slot_id - 1u],
                                     &images[i])) {
            apply_manifest(&blk, &images[i]);
            selected_changed = true;
        }
    }

    bool a_has_manifests =
        valid_a && block_has_all_manifests(&copy_a, images, image_count);
    bool b_has_manifests =
        valid_b && block_has_all_manifests(&copy_b, images, image_count);

    if (!selected_changed && a_has_manifests && b_has_manifests)
        return true;

    if (!selected_changed) {
        /* The selected generation is already correct; repair only the stale
         * or unreadable redundant copy. */
        uint16_t repair_addr = a_has_manifests
                             ? FRAM_META_BLK_B_ADDR
                             : FRAM_META_BLK_A_ADDR;
        return write_block_verified_at(&blk, repair_addr,
                                       (uint16_t)(blk.seq + 1u));
    }

    /* A manifest changed (or no valid block existed). Write both copies so a
     * later loss of the newest generation cannot reveal stale golden data. */
    uint16_t first_dst = metadata_available
                       ? ((selected_addr == FRAM_META_BLK_A_ADDR)
                          ? FRAM_META_BLK_B_ADDR
                          : FRAM_META_BLK_A_ADDR)
                       : FRAM_META_BLK_A_ADDR;

    if (!write_block_verified_at(&blk, first_dst,
                                 (uint16_t)(blk.seq + 1u))) {
        return false;
    }

    uint16_t second_dst = (first_dst == FRAM_META_BLK_A_ADDR)
                        ? FRAM_META_BLK_B_ADDR
                        : FRAM_META_BLK_A_ADDR;

    return write_block_verified_at(&blk, second_dst,
                                   (uint16_t)(blk.seq + 1u));
}
