/*
 * FRAM.c  —  Bootloader edition
 *
 * Low-level FRAM I/O, CRC functions, and the simplified metadata block
 * helpers used by the bootloader's JumpToApp function.
 */

#include "FRAM.h"
#include <string.h>

/* The "golden image" slot is the permanently installed fail-safe firmware.
 * The bootloader falls back to this slot whenever any other image is corrupt
 * or has exhausted its boot attempts.  It should never be the target of an
 * OTA write unless you are intentionally replacing the golden image.
 *
 * Slot 5 = Sector S4 @ 0x08010000 (64 KB, Bank 1).
 * Change this if the golden image lives in a different sector.              */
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

/* ============================================================================
 * Metadata block API
 * ============================================================================ */

bool FRAMMETA_BL_Load(fram_meta_block_t* out, uint16_t* cur_addr_out)
{
    fram_meta_block_t A, B;
    bool va = false, vb = false;

    if (readFRAM(FRAM_META_BLK_A_ADDR, (uint8_t*)&A, sizeof(A)) == HAL_OK)
        va = valid_blk(&A);
    if (readFRAM(FRAM_META_BLK_B_ADDR, (uint8_t*)&B, sizeof(B)) == HAL_OK)
        vb = valid_blk(&B);

    if (va && vb) {
        /* Both valid — pick the newer one by sequence counter */
        if (B.seq > A.seq) { *out = B; *cur_addr_out = FRAM_META_BLK_B_ADDR; }
        else               { *out = A; *cur_addr_out = FRAM_META_BLK_A_ADDR; }
        return true;
    }
    if (va) { *out = A; *cur_addr_out = FRAM_META_BLK_A_ADDR; return true; }
    if (vb) { *out = B; *cur_addr_out = FRAM_META_BLK_B_ADDR; return true; }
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
                                    ? META_CONFIRMED : META_PENDING;
        raw[SLOT_OFF_ERROR_CODE]   = NO_BOOT_ERROR;

        // Pre-populate the golden slot's flash address so the bootloader
        // can jump to it on first boot without needing an OTA write.
        // All other slots get address=0 until an OTA upload fills them in.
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
    /* Always write to the opposite copy so the current valid copy is preserved
     * until the new one is fully written and committed.                        */
    uint16_t dst = (cur_addr == FRAM_META_BLK_A_ADDR)
                   ? FRAM_META_BLK_B_ADDR
                   : FRAM_META_BLK_A_ADDR;

    blk->seq = (uint16_t)(blk->seq + 1u);   /* bump generation counter */

    // Compute CRC with META_OK so it matches the final committed state
    blk->commit = META_OK;
    blk->crc16  = block_crc(blk);

    // Write body with META_WIP so an interrupted write is detectable on readback
    blk->commit = META_WIP;
    if (writeFRAM(dst, (uint8_t*)blk, sizeof(*blk)) != HAL_OK) return false;

    // Write commit byte last — this is what makes the block pass valid_blk()
    uint8_t ok = META_OK;
    if (writeFRAM(dst + offsetof(fram_meta_block_t, commit), &ok, 1) != HAL_OK)
        return false;


    return true;
}
