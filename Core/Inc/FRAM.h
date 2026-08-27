/*
 * FRAM.h  —  Bootloader edition
 *
 * Defines the FRAM metadata block layout (A/B redundant, 24-slot, 20 bytes
 * per slot) and the low-level helpers the bootloader needs to read it,
 * update it, and commit the next generation before jumping to an application.
 *
 * This file is intentionally self-contained: it duplicates the constants
 * from the application's fram_meta.h so the bootloader has no dependency
 * on the application source tree.
 */

#ifndef INC_FRAM_H_
#define INC_FRAM_H_

#include "main.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* ---- I2C addresses -------------------------------------------------------- */
#define FRAM_I2C_ADDR       0xA0
#define FRAM_I2C_ADDR_READ  0xA1

/* ---- Slot count ----------------------------------------------------------- */
/* Must match NUM_SLOTS in the application's fram_meta.h                       */
#define NUM_SLOTS  24u

/* ---- FRAM A/B block layout ------------------------------------------------ */
/* Block size: 12-byte header + NUM_SLOTS*20 bytes + 2-byte CRC = 494 bytes.   */
/* 0x0200 (512-byte) stride gives a comfortable gap between A and B.           */
/* Both blocks live before the sweep table region which starts at 0x0FC0.      */
#define FRAM_META_BLK_A_ADDR  0x0010u
#define FRAM_META_BLK_B_ADDR  (FRAM_META_BLK_A_ADDR + 0x0200u)   /* = 0x0210 */

/* ---- Block header constants ----------------------------------------------- */
#define META_MAGIC  0x4D455441u   /* 'META' */
#define META_VER    1u
#define META_WIP    0xFFu         /* commit byte value while write is in progress */
#define META_OK     0xA5u         /* commit byte value when block is valid        */

/* ---- Per-slot record byte offsets (within each rec[i][20] array) ---------- */
/* Matches SLOT_OFF_* in the application's fram_meta.h                         */
#define SLOT_OFF_CRC16_HI     0   /* CRC16 MSB  (covers bytes [2..19])          */
#define SLOT_OFF_CRC16_LO     1   /* CRC16 LSB                                  */
#define SLOT_OFF_FLASH_ADDR   2   /* u32 LE flash address of the image          */
#define SLOT_OFF_IMAGE_SIZE   6   /* u32 LE image size in bytes                 */
#define SLOT_OFF_IMAGE_CRC32  10  /* u32 LE CRC-32 of the flash image           */
#define SLOT_OFF_BANK_ID      14  /* u8  flash bank (0=Bank1, 1=Bank2)          */
#define SLOT_OFF_IMAGE_INDEX  15  /* u8  slot index (1-based, mirrors array pos)*/
#define SLOT_OFF_BOOT_COUNTER 16  /* u8  attempts remaining before fallback     */
#define SLOT_OFF_BOOT_FB      17  /* u8  Boot_Feedback value                    */
#define SLOT_OFF_NEW_META     18  /* u8  New_Metadata_Flag value                */
#define SLOT_OFF_ERROR_CODE   19  /* u8  last error recorded by the bootloader  */
#define SLOT_RECORD_DATA_LEN  18  /* bytes [2..19] — region covered by CRC16    */

/* ---- boot_feedback values ------------------------------------------------- */
typedef enum {
    BOOT_NEW_IMAGE = 0,   /* image not yet confirmed healthy by the application  */
    BOOTED_OK      = 1,   /* application confirmed itself via ConfirmBoot()      */
} Boot_Feedback;

/* ---- new_metadata flag values --------------------------------------------- */
typedef enum {
    META_CONFIRMED = 0,   /* new-image flag cleared; health is in boot_feedback  */
    META_PENDING   = 1,   /* newly installed image awaiting its first launch     */
} New_Metadata_Flag;

/* ---- error codes stored per-slot ------------------------------------------ */
typedef enum {
    NO_BOOT_ERROR                     = 0,
    CORRUPTED_METADATA_ERROR          = 1,
    WRONG_METADATA_ERROR              = 2,
    HARDWARE_RESET_ERROR              = 3,
    BOOT_FAILURE_PREVIOUS_IMAGE_ERROR = 4,
    BOOT_FAILURE_CURRENT_IMAGE_ERROR  = 5,
    IMAGE_CRC32_MISMATCH_ERROR        = 6,  /* flash image failed CRC-32 check  */
} Error_Code;

/* ---- Full FRAM metadata block --------------------------------------------- */
/* crc16 is placed at the END of the struct so that a single Calc_CRC16() call */
/* over offsetof(fram_meta_block_t, crc16) bytes covers the entire payload.    */
typedef struct __attribute__((packed)) {
    uint32_t magic;               /* 'META' magic word, used for validity check  */
    uint16_t version;             /* format version = META_VER                   */
    uint16_t seq;                 /* wrapping 16-bit generation counter            */
    uint8_t  active_idx;          /* 1-based index of the slot to boot           */
    uint8_t  commit;              /* WIP=0xFF written first, OK=0xA5 written last */
    uint8_t  _rsv[2];             /* reserved padding, set to 0xFF               */
    uint8_t  rec[NUM_SLOTS][20];  /* packed 20-byte per-slot records             */
    uint16_t crc16;               /* CRC16-CCITT over all bytes before this field */
} fram_meta_block_t;

extern I2C_HandleTypeDef hi2c4;

/* ---- Low-level FRAM I/O --------------------------------------------------- */
HAL_StatusTypeDef writeFRAM(uint16_t addr, uint8_t* data, uint32_t size);
HAL_StatusTypeDef readFRAM(uint16_t addr, uint8_t* buf,  uint32_t size);

/* ---- CRC functions -------------------------------------------------------- */
/* CRC16-CCITT (init=0xFFFF, poly=0x1021) — used for metadata integrity        */
uint16_t Calc_CRC16(uint8_t* data, uint16_t length);

/* CRC-32 (poly=0xEDB88320, init=0xFFFFFFFF) — used for flash image integrity  */
/* Must match crc32_calc() in the application and crc32() in img2obc.py        */
uint32_t Calc_CRC32(const uint8_t* data, uint32_t length);

/* ---- Metadata block API (bootloader edition) ------------------------------ */
/* Simplified versions of the application's FRAMMETA_* functions.             */
/* They share the same FRAM layout so either side can read what the other wrote.*/

/* Load the most recent valid A/B block. Returns false if neither is valid.    */
bool FRAMMETA_BL_Load(fram_meta_block_t* out, uint16_t* cur_addr_out);

/* Immutable image facts supplied by golden_manifest.h after host validation. */
typedef struct {
    uint8_t  slot_id;
    uint8_t  bank_id;
    uint32_t flash_addr;
    uint32_t image_size;
    uint32_t image_crc;
} fram_golden_manifest_t;

/*
 * Reconcile configured golden records without discarding valid OTA records.
 * A manifest change or total metadata loss rewrites both copies. If one copy
 * alone is stale or unreadable, only that redundant copy is repaired. Every
 * write uses commit-byte-last and full readback verification.
 */
bool FRAMMETA_BL_ReconcileGoldenManifests(
    const fram_golden_manifest_t* images,
    uint8_t image_count,
    uint8_t default_active_slot);

/* Legacy helper that writes one default block at copy A. It records Golden A's */
/* address but not its size/CRC; current startup uses manifest reconciliation. */
/* active_idx selects the record that this helper marks META_PENDING.           */
bool FRAMMETA_BL_InitDefaults(uint8_t active_idx);

/* Commit a modified block to the opposite A/B copy (seq++, commit byte last). */
bool FRAMMETA_BL_CommitNext(fram_meta_block_t* blk, uint16_t cur_addr);

/* ---- Per-slot record helpers ---------------------------------------------- */
/* All helpers operate on the raw 20-byte rec[i] array directly.               */

/* Read the 32-bit flash address stored little-endian at SLOT_OFF_FLASH_ADDR.  */
uint32_t SLOT_GetFlashAddr(const uint8_t* rec);

/* Read the 32-bit image size stored little-endian at SLOT_OFF_IMAGE_SIZE.     */
uint32_t SLOT_GetImageSize(const uint8_t* rec);

/* Read the 32-bit CRC-32 stored little-endian at SLOT_OFF_IMAGE_CRC32.        */
uint32_t SLOT_GetImageCRC32(const uint8_t* rec);

/* Write error_code and re-compute the record's CRC16.                         */
void SLOT_SetError(uint8_t* rec, uint8_t error_code);

/* Return true if the record's stored CRC16 matches the computed value.        */
bool SLOT_CRCValid(const uint8_t* rec);

/* Re-compute and write the record's CRC16 (call after mutating any field).    */
void SLOT_RecalcCRC(uint8_t* rec);

#endif /* INC_FRAM_H_ */
