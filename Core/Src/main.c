/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Bootloader — selects and jumps to an application image
  *                   based on FRAM metadata written by the OTA update pipeline.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "FRAM.h"
#include "golden_manifest.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

I2C_HandleTypeDef hi2c4;
IWDG_HandleTypeDef hiwdg;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void) __attribute__((unused));
static void MX_GPIO_Init(void);
static void MX_IWDG_Init(void);
static void MX_I2C4_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ============================================================================
 * BOOTLOADER POLICY CONFIGURATION
 *
 * These constants name the two golden slots and set the launch-attempt budget.
 * The complete executable-slot layout is defined separately in
 * get_executable_slot_bounds().
 * ============================================================================ */

/* Golden A is the Bank 1 fail-safe image. Golden B is the corresponding
 * Bank 2 fail-safe. The bootloader prefers the opposite-bank golden after an
 * OTA failure, then alternates configured goldens after their attempts expire.
 * Golden sectors are excluded from the OTA erase/program allowlist.
 *
 * Slot 5 = Sector S4 @ 0x08010000 (64 KB, Bank 1).
 * Change this if the golden image lives in a different sector.              */
#define BOOTLOADER_GOLDEN_SLOT_IDX   5u

// Flash address of the golden image — must match the golden image
// linker script FLASH ORIGIN and the slot index above.
// Slot 5 = Sector S4 @ 0x08010000.
#define BOOTLOADER_GOLDEN_FLASH_ADDR  0x08010000u

#define BOOTLOADER_GOLDEN_B_SLOT_IDX    17u
#define BOOTLOADER_GOLDEN_B_FLASH_ADDR  0x08110000u

/* Total launches allowed for a newly selected image. Goldens use the complete
 * budget before alternating. A previously confirmed OTA has the separate
 * one-retry policy implemented in JumpToApp rule 4b.                         */
#define BOOTLOADER_MAX_BOOT_ATTEMPTS 3u

#define BOOT_DIAG_MAGIC   0x42444941u /* "BDIA" */
#define BOOT_DIAG_VERSION 1u

enum {
    BOOT_STAGE_RESET = 1u,
    BOOT_STAGE_RECONCILE,
    BOOT_STAGE_METADATA_LOAD,
    BOOT_STAGE_STATE_SELECT,
    BOOT_STAGE_IMAGE_VALIDATE,
    BOOT_STAGE_METADATA_COMMIT,
    BOOT_STAGE_HANDOFF,
    BOOT_STAGE_FAULT = 0x80000000u,
};

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t boot_count;
    uint32_t reset_cause;
    uint32_t previous_stage;
    uint32_t current_stage;
    uint32_t fault_kind;
    uint32_t cfsr;
    uint32_t hfsr;
    uint32_t mmfar;
    uint32_t bfar;
    uint32_t msp;
    uint32_t psp;
} boot_diag_t;

volatile boot_diag_t g_boot_diag
    __attribute__((section(".noinit.boot_diag"), aligned(8), used));

static void boot_diag_begin(uint32_t reset_cause)
{
    uint32_t previous_stage = 0u;
    uint32_t boot_count = 0u;

    if (g_boot_diag.magic == BOOT_DIAG_MAGIC &&
        g_boot_diag.version == BOOT_DIAG_VERSION) {
        previous_stage = g_boot_diag.current_stage;
        boot_count = g_boot_diag.boot_count;
    }

    g_boot_diag.magic = BOOT_DIAG_MAGIC;
    g_boot_diag.version = BOOT_DIAG_VERSION;
    g_boot_diag.boot_count = boot_count + 1u;
    g_boot_diag.reset_cause = reset_cause;
    g_boot_diag.previous_stage = previous_stage;
    g_boot_diag.current_stage = BOOT_STAGE_RESET;
    g_boot_diag.fault_kind = 0u;
    g_boot_diag.cfsr = 0u;
    g_boot_diag.hfsr = 0u;
    g_boot_diag.mmfar = 0u;
    g_boot_diag.bfar = 0u;
    g_boot_diag.msp = 0u;
    g_boot_diag.psp = 0u;
}

static void boot_diag_stage(uint32_t stage)
{
    g_boot_diag.current_stage = stage;
    __DMB();
}

/* Called by the Cortex fault handlers before they request a system reset. */
void BootDiag_RecordFault(uint32_t fault_kind)
{
    g_boot_diag.current_stage = BOOT_STAGE_FAULT;
    g_boot_diag.fault_kind = fault_kind;
    g_boot_diag.cfsr = SCB->CFSR;
    g_boot_diag.hfsr = SCB->HFSR;
    g_boot_diag.mmfar = SCB->MMFAR;
    g_boot_diag.bfar = SCB->BFAR;
    g_boot_diag.msp = __get_MSP();
    g_boot_diag.psp = __get_PSP();
    __DMB();
}

typedef struct {
    uint8_t  bank_id;
    uint32_t base;
    uint32_t capacity;
} boot_slot_bounds_t;

/* Return the fixed placement for executable application slots only. */
static bool get_executable_slot_bounds(uint8_t slot_idx,
                                       boot_slot_bounds_t* out)
{
    if (out == NULL) {
        return false;
    }

    if (slot_idx == 5u) {
        out->bank_id = 0u;
        out->base = 0x08010000u;
        out->capacity = 0x00010000u;
        return true;
    }

    if (slot_idx >= 6u && slot_idx <= 12u) {
        out->bank_id = 0u;
        out->base = 0x08020000u
                  + ((uint32_t)(slot_idx - 6u) * 0x00020000u);
        out->capacity = 0x00020000u;
        return true;
    }

    if (slot_idx == 17u) {
        out->bank_id = 1u;
        out->base = 0x08110000u;
        out->capacity = 0x00010000u;
        return true;
    }

    if (slot_idx >= 18u && slot_idx <= 24u) {
        out->bank_id = 1u;
        out->base = 0x08120000u
                  + ((uint32_t)(slot_idx - 18u) * 0x00020000u);
        out->capacity = 0x00020000u;
        return true;
    }

    /* Slots 1-4 are bootloader; slots 13-16 are reserved. */
    return false;
}

/* Validate placement before reading the image, then validate CRC and vectors. */
static uint8_t validate_boot_image(uint8_t slot_idx,
                                   const uint8_t* rec,
                                   uint32_t* flash_addr_out,
                                   uint32_t* app_sp_out,
                                   uint32_t* app_start_out)
{
    boot_slot_bounds_t slot;

    if (rec == NULL || flash_addr_out == NULL || app_sp_out == NULL ||
        app_start_out == NULL ||
        !get_executable_slot_bounds(slot_idx, &slot)) {
        return WRONG_METADATA_ERROR;
    }

    uint32_t flash_addr = SLOT_GetFlashAddr(rec);
    uint32_t image_size = SLOT_GetImageSize(rec);
    uint32_t stored_crc = SLOT_GetImageCRC32(rec);

    if (rec[SLOT_OFF_IMAGE_INDEX] != slot_idx ||
        rec[SLOT_OFF_BANK_ID] != slot.bank_id ||
        flash_addr != slot.base ||
        image_size < 8u ||
        image_size > slot.capacity) {
        return WRONG_METADATA_ERROR;
    }

    uint32_t image_end = flash_addr + image_size;
    uint32_t slot_end = slot.base + slot.capacity;

    if (image_end < flash_addr || image_end > slot_end) {
        return WRONG_METADATA_ERROR;
    }

    HAL_IWDG_Refresh(&hiwdg);
    uint32_t computed_crc =
        Calc_CRC32((const uint8_t*)flash_addr, image_size);
    HAL_IWDG_Refresh(&hiwdg);

    if (computed_crc != stored_crc) {
        return IMAGE_CRC32_MISMATCH_ERROR;
    }

    const uint32_t* vector_table = (const uint32_t*)flash_addr;
    uint32_t app_sp = vector_table[0];
    uint32_t app_start = vector_table[1];
    uint32_t reset_addr = app_start & ~1u;

    if (app_sp <= 0x20000000u || app_sp > 0x20080000u ||
        (app_sp & 0x7u) != 0u) {
        return WRONG_METADATA_ERROR;
    }

    if ((app_start & 1u) == 0u ||
        reset_addr < flash_addr || reset_addr >= image_end) {
        return WRONG_METADATA_ERROR;
    }

    *flash_addr_out = flash_addr;
    *app_sp_out = app_sp;
    *app_start_out = app_start;
    return NO_BOOT_ERROR;
}

static bool golden_manifest_flash_valid(
    const fram_golden_manifest_t* image)
{
    boot_slot_bounds_t slot;

    if (image == NULL ||
        (image->slot_id != 5u && image->slot_id != 17u) ||
        !get_executable_slot_bounds(image->slot_id, &slot) ||
        image->bank_id != slot.bank_id ||
        image->flash_addr != slot.base ||
        image->image_size < 8u ||
        image->image_size > slot.capacity) {
        return false;
    }

    uint32_t image_end = image->flash_addr + image->image_size;
    if (image_end < image->flash_addr ||
        image_end > (slot.base + slot.capacity)) {
        return false;
    }

    const uint32_t* vectors = (const uint32_t*)image->flash_addr;
    uint32_t app_sp = vectors[0];
    uint32_t app_pc = vectors[1];
    uint32_t reset_addr = app_pc & ~1u;

    if (app_sp <= 0x20000000u || app_sp > 0x20080000u ||
        (app_sp & 0x7u) != 0u ||
        (app_pc & 1u) == 0u ||
        reset_addr < image->flash_addr || reset_addr >= image_end) {
        return false;
    }

    HAL_IWDG_Refresh(&hiwdg);
    uint32_t computed_crc =
        Calc_CRC32((const uint8_t*)image->flash_addr, image->image_size);
    HAL_IWDG_Refresh(&hiwdg);

    return computed_crc == image->image_crc;
}

static bool reconcile_golden_metadata(void)
{
    fram_golden_manifest_t images[2];
    uint8_t image_count = 0u;

#if GOLDEN_A_PRESENT
    images[image_count++] = (fram_golden_manifest_t) {
        .slot_id = 5u,
        .bank_id = 0u,
        .flash_addr = 0x08010000u,
        .image_size = GOLDEN_A_IMAGE_SIZE,
        .image_crc = GOLDEN_A_IMAGE_CRC32,
    };
#endif

#if GOLDEN_B_PRESENT
    images[image_count++] = (fram_golden_manifest_t) {
        .slot_id = 17u,
        .bank_id = 1u,
        .flash_addr = 0x08110000u,
        .image_size = GOLDEN_B_IMAGE_SIZE,
        .image_crc = GOLDEN_B_IMAGE_CRC32,
    };
#endif

    /* With no configured manifests, retain the existing boot behavior and do
     * not touch FRAM. This is the safe template state. */
    if (image_count == 0u)
        return true;

    for (uint8_t i = 0u; i < image_count; i++) {
        if (!golden_manifest_flash_valid(&images[i]))
            return false;
    }

    return FRAMMETA_BL_ReconcileGoldenManifests(
        images, image_count, BOOTLOADER_GOLDEN_SLOT_IDX);
}

/* ============================================================================
 * GOLDEN SELECTION HELPERS
 *
 * Centralises the slot-switch logic so each error path in JumpToApp does
 * not duplicate code.  Updates blk->active_idx and slot_rec_out in-place.
 * Returns false if its arguments are invalid or no golden is configured.
 * ============================================================================ */
static bool golden_present(uint8_t slot_idx)
{
    if (slot_idx == BOOTLOADER_GOLDEN_SLOT_IDX) {
        return GOLDEN_A_PRESENT != 0u;
    }
    if (slot_idx == BOOTLOADER_GOLDEN_B_SLOT_IDX) {
        return GOLDEN_B_PRESENT != 0u;
    }
    return false;
}

static bool is_golden(uint8_t slot_idx)
{
    return slot_idx == BOOTLOADER_GOLDEN_SLOT_IDX ||
           slot_idx == BOOTLOADER_GOLDEN_B_SLOT_IDX;
}

static uint8_t other_golden(uint8_t slot_idx)
{
    if (slot_idx == BOOTLOADER_GOLDEN_SLOT_IDX &&
        golden_present(BOOTLOADER_GOLDEN_B_SLOT_IDX)) {
        return BOOTLOADER_GOLDEN_B_SLOT_IDX;
    }
    return BOOTLOADER_GOLDEN_SLOT_IDX;
}

static uint8_t preferred_golden(uint8_t failed_slot)
{
    boot_slot_bounds_t bounds;

    if (get_executable_slot_bounds(failed_slot, &bounds) &&
        bounds.bank_id == 0u &&
        golden_present(BOOTLOADER_GOLDEN_B_SLOT_IDX)) {
        return BOOTLOADER_GOLDEN_B_SLOT_IDX;
    }
    return BOOTLOADER_GOLDEN_SLOT_IDX;
}

/* Select a golden for a launch in this boot. The first of its three attempts
 * is consumed now; images installed by OTA consume their first attempt when
 * META_PENDING is processed on the following reset. */
static bool select_golden_for_launch(fram_meta_block_t* blk,
                                     uint8_t** slot_rec_out,
                                     uint8_t target_slot,
                                     uint8_t error_code)
{
    if (blk == NULL || slot_rec_out == NULL) {
        return false;
    }

    if (!golden_present(target_slot)) {
        target_slot = golden_present(BOOTLOADER_GOLDEN_SLOT_IDX)
                    ? BOOTLOADER_GOLDEN_SLOT_IDX
                    : BOOTLOADER_GOLDEN_B_SLOT_IDX;
    }
    if (!golden_present(target_slot)) {
        return false;
    }

    if (*slot_rec_out != NULL) {
        SLOT_SetError(*slot_rec_out, error_code);
    }

    blk->active_idx = target_slot;
    *slot_rec_out = blk->rec[target_slot - 1u];
    (*slot_rec_out)[SLOT_OFF_NEW_META] = META_CONFIRMED;
    (*slot_rec_out)[SLOT_OFF_BOOT_FB] = BOOT_NEW_IMAGE;
    (*slot_rec_out)[SLOT_OFF_BOOT_COUNTER] =
        BOOTLOADER_MAX_BOOT_ATTEMPTS - 1u;
    (*slot_rec_out)[SLOT_OFF_ERROR_CODE] = error_code;
    SLOT_RecalcCRC(*slot_rec_out);
    return true;
}

/* Arm a golden as the starting candidate on the next reset without consuming
 * an attempt. Used when every configured golden was invalid in this boot. */
static void select_golden_for_next_reset(fram_meta_block_t* blk,
                                         uint8_t target_slot,
                                         uint8_t error_code)
{
    if (!golden_present(target_slot)) {
        target_slot = golden_present(BOOTLOADER_GOLDEN_SLOT_IDX)
                    ? BOOTLOADER_GOLDEN_SLOT_IDX
                    : BOOTLOADER_GOLDEN_B_SLOT_IDX;
    }
    if (!golden_present(target_slot)) {
        return;
    }

    uint8_t* rec = blk->rec[target_slot - 1u];
    blk->active_idx = target_slot;
    rec[SLOT_OFF_NEW_META] = META_PENDING;
    rec[SLOT_OFF_BOOT_FB] = BOOT_NEW_IMAGE;
    rec[SLOT_OFF_BOOT_COUNTER] = BOOTLOADER_MAX_BOOT_ATTEMPTS;
    rec[SLOT_OFF_ERROR_CODE] = error_code;
    SLOT_RecalcCRC(rec);
}

static void jump_to_image(uint32_t flash_addr,
                          uint32_t app_sp,
                          uint32_t app_start)
    __attribute__((noreturn));

static void jump_to_image(uint32_t flash_addr,
                          uint32_t app_sp,
                          uint32_t app_start)
{
    boot_diag_stage(BOOT_STAGE_HANDOFF);

    HAL_I2C_DeInit(&hi2c4);
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_8 | GPIO_PIN_9);
    __HAL_RCC_I2C4_FORCE_RESET();
    HAL_Delay(10);
    __HAL_RCC_I2C4_RELEASE_RESET();

    __disable_irq();
    SysTick->CTRL = 0u;
    SysTick->LOAD = 0u;
    SysTick->VAL = 0u;

    uint32_t irq_banks = (SCnSCB->ICTR & 0x0Fu) + 1u;
    for (uint32_t i = 0u; i < irq_banks; i++) {
        NVIC->ICER[i] = 0xFFFFFFFFu;
        NVIC->ICPR[i] = 0xFFFFFFFFu;
    }
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;

    SCB->VTOR = flash_addr;
    __DSB();
    __ISB();
    __set_MSP(app_sp);

    ((void (*)(void))app_start)();
    while (1) { }
}

/* FRAM is not a prerequisite for the compiled-in Golden A recovery path. */
static void boot_golden_a_without_metadata(void)
    __attribute__((noreturn));

static void boot_golden_a_without_metadata(void)
{
#if GOLDEN_A_PRESENT
    const fram_golden_manifest_t golden_a = {
        .slot_id = BOOTLOADER_GOLDEN_SLOT_IDX,
        .bank_id = 0u,
        .flash_addr = BOOTLOADER_GOLDEN_FLASH_ADDR,
        .image_size = GOLDEN_A_IMAGE_SIZE,
        .image_crc = GOLDEN_A_IMAGE_CRC32,
    };

    if (golden_manifest_flash_valid(&golden_a)) {
        const uint32_t* vectors =
            (const uint32_t*)BOOTLOADER_GOLDEN_FLASH_ADDR;
        jump_to_image(BOOTLOADER_GOLDEN_FLASH_ADDR,
                      vectors[0], vectors[1]);
    }
#endif

    Error_Handler();
    while (1) { }
}

/* ============================================================================
 * JumpToApp
 *
 * Boot-decision sequence:
 *
 *  1. Load A/B FRAM metadata; pick the valid, newer block.
 *     → If FRAM remains unavailable after bounded recovery, boot Golden A
 *       directly from its compiled manifest without requiring a FRAM write.
 *
 *  2. Read active_idx to find which slot to boot.
 *     → If out of range [1..NUM_SLOTS], select the first configured golden
 *       (Golden A when present, otherwise Golden B).
 *
 *  3. Check the slot record's CRC16.
 *     → If invalid, fall back to the first configured golden.
 *
 *  4. Evaluate the boot-counter / confirmation state:
 *
 *     a) META_PENDING (new OTA image, first boot attempt):
 *        Clear the pending flag, set boot_feedback = BOOT_NEW_IMAGE.
 *        The application must call ConfirmBoot() before next reset.
 *
 *     b) META_CONFIRMED + BOOTED_OK (application confirmed itself):
 *        A confirmed OTA gets one retry after an IWDG reset. Goldens restart
 *        their three-attempt budget. Otherwise boot normally.
 *
 *     c) META_CONFIRMED + BOOT_NEW_IMAGE (previous boot did not confirm):
 *        Decrement boot_counter.  If counter > 0, retry the same image.
 *        If counter == 0, enter or advance the Golden A/B cycle.
 *
 *     d) Unknown new_metadata value: fall back to golden.
 *
 *  5. Verify the flash image CRC-32 against the value stored in the slot.
 *     → Invalid images are skipped immediately; each configured golden is
 *       checked at most once per boot, then the device resets.
 *     → flash_addr == 0 or out of range: fall back without CRC check.
 *
 *  6. Commit the updated metadata block to FRAM (A/B flip, seq++).
 *
 *  7. Clear inherited NVIC state, set VTOR/MSP, and jump with PRIMASK set.
 *     The application re-enables IRQs before HAL_Init().
 *
 * To change the retry count, edit BOOTLOADER_MAX_BOOT_ATTEMPTS above.
 * ============================================================================ */
void JumpToApp(void)
{
    fram_meta_block_t blk;
    uint16_t cur_addr = 0;

    bool was_iwdg_reset =
        (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET);
    bool was_software_reset =
        (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST) != RESET);
    bool was_commanded_software_reset =
        was_software_reset &&
        g_boot_diag.previous_stage == BOOT_STAGE_HANDOFF;

    /* Reset flags are sticky, so consume them exactly once per boot. */
    __HAL_RCC_CLEAR_RESET_FLAGS();

    /* ---------------------------------------------------------------------- */
    /* Step 1 — Load FRAM metadata                                             */
    /* ---------------------------------------------------------------------- */
    boot_diag_stage(BOOT_STAGE_METADATA_LOAD);
    if (!FRAMMETA_BL_Load(&blk, &cur_addr))
    {
        boot_golden_a_without_metadata();
    }

    /* ---------------------------------------------------------------------- */
    /* Step 2 — Identify which slot to boot                                    */
    /* ---------------------------------------------------------------------- */
    uint8_t  slot_idx = blk.active_idx;
    uint8_t* slot_rec = NULL;
    bool launch_already_prepared = false;

    if (slot_idx < 1u || slot_idx > NUM_SLOTS)
    {
        if (!select_golden_for_launch(&blk, &slot_rec,
                                      BOOTLOADER_GOLDEN_SLOT_IDX,
                                      WRONG_METADATA_ERROR)) {
            Error_Handler();
        }
        launch_already_prepared = true;
        slot_idx = blk.active_idx;
    }
    else
    {
        slot_rec = blk.rec[slot_idx - 1u];  /* convert 1-based to 0-based    */
    }

    /* ---------------------------------------------------------------------- */
    /* Step 3 — Validate the slot record's CRC16                               */
    /* ---------------------------------------------------------------------- */
    if (slot_rec == NULL || !SLOT_CRCValid(slot_rec))
    {
        if (!select_golden_for_launch(&blk, &slot_rec,
                                      BOOTLOADER_GOLDEN_SLOT_IDX,
                                      CORRUPTED_METADATA_ERROR)) {
            Error_Handler();
        }
        launch_already_prepared = true;
        slot_idx = blk.active_idx;
    }

    boot_diag_stage(BOOT_STAGE_STATE_SELECT);

    /* ---------------------------------------------------------------------- */
    /* Step 4 — Boot counter / confirmation logic                              */
    /*                                                                         */
    /* Read the relevant state fields once up front. State-transition branches */
    /* update slot_rec directly and recalculate its CRC before continuing.     */
    /* ---------------------------------------------------------------------- */
    uint8_t new_meta     = slot_rec[SLOT_OFF_NEW_META];
    uint8_t boot_fb      = slot_rec[SLOT_OFF_BOOT_FB];
    uint8_t boot_counter = slot_rec[SLOT_OFF_BOOT_COUNTER];

    if (launch_already_prepared)
    {
        /* The selection helper already consumed this launch's first golden
         * attempt. Do not run the selected record through rule 4c again. */
    }
    else if (new_meta == META_PENDING)
    {
        /* ------------------------------------------------------------------ */
        /* 4a — Newly written OTA image, first boot attempt.                  */
        /*                                                                     */
        /* Clear the pending flag so the application knows it is on a fresh   */
        /* boot.  boot_counter was set to BOOTLOADER_MAX_BOOT_ATTEMPTS when   */
        /* FWUP_FLASH committed the metadata.  Consume one attempt before     */
        /* every launch, including this first launch, so the configured       */
        /* maximum is the total number of launches rather than retry count.   */
        /*                                                                     */
        /* The application is responsible for calling ConfirmBoot() which     */
        /* sets BOOTED_OK and commits the metadata before the next reset.     */
        /* ------------------------------------------------------------------ */
        slot_rec[SLOT_OFF_NEW_META]     = META_CONFIRMED;
        slot_rec[SLOT_OFF_BOOT_FB]      = BOOT_NEW_IMAGE;
        slot_rec[SLOT_OFF_BOOT_COUNTER] =
            (boot_counter > 0u) ? (boot_counter - 1u) : 0u;
        slot_rec[SLOT_OFF_ERROR_CODE]   = NO_BOOT_ERROR;
        SLOT_RecalcCRC(slot_rec);
    }
    else if (new_meta == META_CONFIRMED && boot_fb == BOOTED_OK)
    {
        /* ------------------------------------------------------------------ */
        /* 4b — Image confirmed healthy on a previous boot.                   */
        /*                                                                     */
        /* A confirmed OTA gets one retry after an IWDG reset. Confirmed       */
        /* goldens restart their own three-attempt budget.                     */
        /* ------------------------------------------------------------------ */
        if (was_iwdg_reset)
        {
            if (is_golden(slot_idx)) {
                if (!select_golden_for_launch(&blk, &slot_rec, slot_idx,
                                              HARDWARE_RESET_ERROR)) {
                    Error_Handler();
                }
            } else {
                slot_rec[SLOT_OFF_NEW_META] = META_CONFIRMED;
                slot_rec[SLOT_OFF_BOOT_FB] = BOOT_NEW_IMAGE;
                slot_rec[SLOT_OFF_BOOT_COUNTER] = 0u;
                slot_rec[SLOT_OFF_ERROR_CODE] = HARDWARE_RESET_ERROR;
                SLOT_RecalcCRC(slot_rec);
            }
            slot_idx = blk.active_idx;
        }
        else
        {
            /* Normal healthy boot — clear any prior boot error. */
            slot_rec[SLOT_OFF_ERROR_CODE] = NO_BOOT_ERROR;
            SLOT_RecalcCRC(slot_rec);
        }
    }
    else if (new_meta == META_CONFIRMED && boot_fb == BOOT_NEW_IMAGE)
    {
        /* ------------------------------------------------------------------ */
        /* 4c — Image was not confirmed on the previous boot attempt.         */
        /*                                                                     */
        /* Decrement the boot counter and decide whether to retry or fall     */
        /* back.  boot_counter == 0 means all attempts are exhausted.         */
        /*                                                                     */
        /* Change the threshold or fallback target here if needed.            */
        /* ------------------------------------------------------------------ */
        if (was_commanded_software_reset)
        {
            /* A commanded reboot is not evidence that the image failed. */
            SLOT_RecalcCRC(slot_rec);
        }
        else if (boot_counter > 0u)
        {
            /* Still have attempts remaining.  Retry the same image.         */
            slot_rec[SLOT_OFF_BOOT_COUNTER] = boot_counter - 1u;
            slot_rec[SLOT_OFF_ERROR_CODE]   = BOOT_FAILURE_CURRENT_IMAGE_ERROR;
            SLOT_RecalcCRC(slot_rec);
        }
        else
        {
            uint8_t target = is_golden(slot_idx)
                           ? other_golden(slot_idx)
                           : preferred_golden(slot_idx);
            uint8_t fallback_error =
                slot_rec[SLOT_OFF_ERROR_CODE] == HARDWARE_RESET_ERROR
                ? HARDWARE_RESET_ERROR
                : BOOT_FAILURE_PREVIOUS_IMAGE_ERROR;
            if (!select_golden_for_launch(
                    &blk, &slot_rec, target, fallback_error)) {
                Error_Handler();
            }
            slot_idx = blk.active_idx;
        }
    }
    else
    {
        /* ------------------------------------------------------------------ */
        /* 4d — Unknown / invalid new_metadata value.  Treat as corrupted.   */
        /* ------------------------------------------------------------------ */
        if (!select_golden_for_launch(&blk, &slot_rec,
                                      BOOTLOADER_GOLDEN_SLOT_IDX,
                                      WRONG_METADATA_ERROR)) {
            Error_Handler();
        }
        slot_idx = blk.active_idx;
    }

    /* ---------------------------------------------------------------------- */
    /* Step 5 — Read flash address and verify CRC-32                           */
    /* ---------------------------------------------------------------------- */
    uint32_t flash_addr = 0;
    uint32_t app_sp = 0;
    uint32_t app_start = 0;

    bool golden_a_checked = false;
    bool golden_b_checked = false;
    uint8_t validation_error;

    boot_diag_stage(BOOT_STAGE_IMAGE_VALIDATE);
    for (;;)
    {
        validation_error =
            (is_golden(slot_idx) && !golden_present(slot_idx))
            ? WRONG_METADATA_ERROR
            : validate_boot_image(
                  slot_idx, slot_rec, &flash_addr, &app_sp, &app_start);
        if (validation_error == NO_BOOT_ERROR) {
            break;
        }

        if (slot_rec != NULL) {
            SLOT_SetError(slot_rec, validation_error);
        }
        if (slot_idx == BOOTLOADER_GOLDEN_SLOT_IDX) {
            golden_a_checked = true;
        } else if (slot_idx == BOOTLOADER_GOLDEN_B_SLOT_IDX) {
            golden_b_checked = true;
        }

        uint8_t target = is_golden(slot_idx)
                       ? other_golden(slot_idx)
                       : preferred_golden(slot_idx);
        bool already_checked =
            (target == BOOTLOADER_GOLDEN_SLOT_IDX && golden_a_checked) ||
            (target == BOOTLOADER_GOLDEN_B_SLOT_IDX && golden_b_checked);

        if (already_checked || !golden_present(target)) {
            /* Every configured golden was placement/vector/CRC invalid. Arm
             * the next cycle's starting candidate, persist if possible, and
             * reset instead of spinning in the bootloader. */
            select_golden_for_next_reset(
                &blk, other_golden(slot_idx), validation_error);
            bool saved = FRAMMETA_BL_CommitNext(&blk, cur_addr);
            if (!saved) {
                saved = FRAMMETA_BL_CommitNext(&blk, cur_addr);
            }
            (void)saved;
            Error_Handler();
        }

        if (!select_golden_for_launch(&blk, &slot_rec, target,
                                      validation_error)) {
            Error_Handler();
        }
        slot_idx = blk.active_idx;
    }

    /* ---------------------------------------------------------------------- */
    /* Step 6 — Commit updated metadata to FRAM                                */
    /*                                                                         */
    /* This writes to the opposite A/B copy, increments seq, and writes the   */
    /* commit byte last.  The previous valid copy is preserved until the new   */
    /* one is fully committed, ensuring power-loss safety.                     */
    /* ---------------------------------------------------------------------- */
    boot_diag_stage(BOOT_STAGE_METADATA_COMMIT);
    bool metadata_committed = FRAMMETA_BL_CommitNext(&blk, cur_addr);

    if (!metadata_committed)
    {
        metadata_committed = FRAMMETA_BL_CommitNext(&blk, cur_addr);
    }

    if (!metadata_committed)
    {
        /*
         * Do not boot using a state transition that was not persisted.
         * The previous A/B copy remains available for a later reset.
         */
        Error_Handler();
    }

    /* Step 7 — the handoff helper clears inherited interrupt state, then the
     * application explicitly re-enables IRQs before HAL_Init(). */
    jump_to_image(flash_addr, app_sp, app_start);
}

/* USER CODE END 0 */

/**
  * @brief  The bootloader entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* NOTE: Keep MPU_Config() commented out.
   * If you regenerate this file with STM32CubeIDE it will be uncommented
   * automatically — comment it out again before building the bootloader.    */

  boot_diag_begin(RCC->CSR);

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
	//  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/
  if (HAL_Init() != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_IWDG_Init();
  MX_I2C4_Init();

  /* USER CODE BEGIN 2 */

  /* Freeze the IWDG counter in debug mode so step-debugging does not trigger
   * an unintended watchdog reset while stepping through JumpToApp.           */
  __HAL_DBGMCU_FREEZE_IWDG();

  /* Small delay to allow I2C and FRAM to settle after power-on.             */
  HAL_Delay(50);

  /* Manifest entries are normally already reflected in FRAM. After a golden
   * image rebuild, or on blank metadata, validate the exact flash bytes and
   * reconcile only the golden records before normal boot selection. */
  boot_diag_stage(BOOT_STAGE_RECONCILE);
  (void)reconcile_golden_metadata();

  JumpToApp();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C4 Initialization Function
  */
static void MX_I2C4_Init(void)
{
  /* USER CODE BEGIN I2C4_Init 0 */

  /* USER CODE END I2C4_Init 0 */

  /* USER CODE BEGIN I2C4_Init 1 */

  /* USER CODE END I2C4_Init 1 */
  hi2c4.Instance = I2C4;
  hi2c4.Init.Timing = 0x00303D5B;
  hi2c4.Init.OwnAddress1 = 0;
  hi2c4.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c4.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c4.Init.OwnAddress2 = 0;
  hi2c4.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c4.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c4.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c4) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c4, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c4, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C4_Init 2 */

  /* USER CODE END I2C4_Init 2 */
}

/**
  * @brief IWDG Initialization Function
  */
static void MX_IWDG_Init(void)
{
  /* USER CODE BEGIN IWDG_Init 0 */

  /* USER CODE END IWDG_Init 0 */

  /* USER CODE BEGIN IWDG_Init 1 */

  /* USER CODE END IWDG_Init 1 */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_128;
  hiwdg.Init.Window = 4095;
  hiwdg.Init.Reload = 4095;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN IWDG_Init 2 */

  /* USER CODE END IWDG_Init 2 */
}

/**
  * @brief GPIO Initialization Function
  */
static void MX_GPIO_Init(void)
{
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */
  __HAL_RCC_GPIOB_CLK_ENABLE();
/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};
  HAL_MPU_Disable();
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;
  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

/**
  * @brief  Record a bootloader failure, disable interrupts, and reset.
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  g_boot_diag.current_stage = BOOT_STAGE_FAULT;
  g_boot_diag.fault_kind = 0xEEEE0001u;
  __DMB();
  __disable_irq();
  NVIC_SystemReset();
  while (1) { }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
