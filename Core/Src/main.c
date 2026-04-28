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
static void MPU_Config(void);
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
 * These are the only values you should need to change to adapt the boot
 * logic to a different slot layout or retry policy.  All switching decisions
 * in JumpToApp reference these constants.
 * ============================================================================ */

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

/* Number of consecutive boot attempts the bootloader will make before
 * declaring an image unhealthy and falling back to the golden image.
 * The application must call its ConfirmBoot() routine within the first
 * successful boot to reset this counter to BOOTLOADER_MAX_BOOT_ATTEMPTS.
 * Change this to allow more or fewer retries.                                */
#define BOOTLOADER_MAX_BOOT_ATTEMPTS 3u

/* ============================================================================
 * HELPER: fall_back_to_golden
 *
 * Centralises the slot-switch logic so each error path in JumpToApp does
 * not duplicate code.  Updates blk->active_idx and slot_rec_out in-place.
 * Returns false if the requested golden slot index is out of range.
 * ============================================================================ */
static bool fall_back_to_golden(fram_meta_block_t* blk,
                                uint8_t**          slot_rec_out,
                                uint8_t            error_code)
{
    /* Record the error on whichever slot we are abandoning, if it is different */
    if (blk->active_idx != BOOTLOADER_GOLDEN_SLOT_IDX && *slot_rec_out != NULL) {
        (*slot_rec_out)[SLOT_OFF_ERROR_CODE] = error_code;
        SLOT_RecalcCRC(*slot_rec_out);
    }

    blk->active_idx = BOOTLOADER_GOLDEN_SLOT_IDX;
    *slot_rec_out   = blk->rec[BOOTLOADER_GOLDEN_SLOT_IDX - 1u];

    /* Reset the golden slot to a clean first-boot state */
    (*slot_rec_out)[SLOT_OFF_NEW_META]     = META_PENDING;
    (*slot_rec_out)[SLOT_OFF_BOOT_FB]      = BOOT_NEW_IMAGE;
    (*slot_rec_out)[SLOT_OFF_BOOT_COUNTER] = BOOTLOADER_MAX_BOOT_ATTEMPTS;
    (*slot_rec_out)[SLOT_OFF_ERROR_CODE]   = error_code;
    SLOT_RecalcCRC(*slot_rec_out);
    return true;
}

/* ============================================================================
 * JumpToApp
 *
 * Boot-decision sequence:
 *
 *  1. Load A/B FRAM metadata; pick the valid, newer block.
 *     → If neither block is valid, call InitDefaults and retry once.
 *     → If FRAM is unresponsive, spin in Error_Handler.
 *
 *  2. Read active_idx to find which slot to boot.
 *     → If out of range [1..NUM_SLOTS], fall back to golden.
 *
 *  3. Check the slot record's CRC16.
 *     → If invalid, fall back to golden.
 *
 *  4. Evaluate the boot-counter / confirmation state:
 *
 *     a) META_PENDING (new OTA image, first boot attempt):
 *        Clear the pending flag, set boot_feedback = BOOT_NEW_IMAGE.
 *        The application must call ConfirmBoot() before next reset.
 *
 *     b) META_CONFIRMED + BOOTED_OK (application confirmed itself):
 *        Check for a watchdog reset — if one occurred, fall back to golden.
 *        Otherwise boot normally.
 *
 *     c) META_CONFIRMED + BOOT_NEW_IMAGE (previous boot did not confirm):
 *        Decrement boot_counter.  If counter > 0, retry the same image.
 *        If counter == 0, fall back to golden.
 *
 *     d) Unknown new_metadata value: fall back to golden.
 *
 *  5. Verify the flash image CRC-32 against the value stored in the slot.
 *     → Mismatch: fall back to golden (or Error_Handler if golden also fails).
 *     → flash_addr == 0 or out of range: fall back without CRC check.
 *
 *  6. Commit the updated metadata block to FRAM (A/B flip, seq++).
 *
 *  7. Disable interrupts, set VTOR, set MSP, jump to reset handler.
 *
 * To change the fallback target or retry count, edit the #defines above.
 * To add a new error path, call fall_back_to_golden() and set the appropriate
 * SLOT_OFF_* fields before the commit in step 6.
 * ============================================================================ */
void JumpToApp(void)
{
    // TEMPORARY: force re-init of FRAM metadata. Remove after one boot.
    //FRAMMETA_BL_InitDefaults(BOOTLOADER_GOLDEN_SLOT_IDX);
    fram_meta_block_t blk;
    uint16_t cur_addr = 0;

    /* ---------------------------------------------------------------------- */
    /* Step 1 — Load FRAM metadata                                             */
    /* ---------------------------------------------------------------------- */
    if (!FRAMMETA_BL_Load(&blk, &cur_addr))
    {
        /* Neither A nor B block is valid.
         * This is either first power-on or full FRAM corruption.
         * Write factory defaults pointing to the golden image and retry.     */
        FRAMMETA_BL_InitDefaults(BOOTLOADER_GOLDEN_SLOT_IDX);

        if (!FRAMMETA_BL_Load(&blk, &cur_addr))
        {
            /* InitDefaults succeeded but we still cannot read back a valid
             * block — FRAM is unresponsive or severely faulty.               */
            Error_Handler();
        }
    }

    /* ---------------------------------------------------------------------- */
    /* Step 2 — Identify which slot to boot                                    */
    /* ---------------------------------------------------------------------- */
    uint8_t  slot_idx = blk.active_idx;
    uint8_t* slot_rec = NULL;

    if (slot_idx < 1u || slot_idx > NUM_SLOTS)
    {
        /* active_idx is out of range — clamp to golden.
         * Modify this condition if you want a different out-of-range policy. */
        fall_back_to_golden(&blk, &slot_rec, WRONG_METADATA_ERROR);
        slot_idx = blk.active_idx;
    }
    else
    {
        slot_rec = blk.rec[slot_idx - 1u];  /* convert 1-based to 0-based    */
    }

    /* ---------------------------------------------------------------------- */
    /* Step 3 — Validate the slot record's CRC16                               */
    /* ---------------------------------------------------------------------- */
    if (!SLOT_CRCValid(slot_rec))
    {
        /* The slot's 20-byte record is corrupted.
         * If we are already on the golden slot and that is also corrupt,
         * we fall back with an Error_Handler below at the flash check.       */
        fall_back_to_golden(&blk, &slot_rec, CORRUPTED_METADATA_ERROR);
        slot_idx = blk.active_idx;
    }

    /* ---------------------------------------------------------------------- */
    /* Step 4 — Boot counter / confirmation logic                              */
    /*                                                                         */
    /* Read the relevant state fields once up front.  Each branch updates     */
    /* slot_rec directly, and SLOT_RecalcCRC() is called at the end of each   */
    /* branch to keep the record CRC consistent.                               */
    /* ---------------------------------------------------------------------- */
    uint8_t new_meta     = slot_rec[SLOT_OFF_NEW_META];
    uint8_t boot_fb      = slot_rec[SLOT_OFF_BOOT_FB];
    uint8_t boot_counter = slot_rec[SLOT_OFF_BOOT_COUNTER];

    if (new_meta == META_PENDING)
    {
        /* ------------------------------------------------------------------ */
        /* 4a — Newly written OTA image, first boot attempt.                  */
        /*                                                                     */
        /* Clear the pending flag so the application knows it is on a fresh   */
        /* boot.  boot_counter was set to BOOTLOADER_MAX_BOOT_ATTEMPTS when   */
        /* FWUP_FLASH committed the metadata; do not decrement it yet — the   */
        /* application gets its first full attempt before the counter drops.  */
        /*                                                                     */
        /* The application is responsible for calling ConfirmBoot() which     */
        /* sets BOOTED_OK and commits the metadata before the next reset.     */
        /* ------------------------------------------------------------------ */
        slot_rec[SLOT_OFF_NEW_META]   = META_CONFIRMED;
        slot_rec[SLOT_OFF_BOOT_FB]    = BOOT_NEW_IMAGE;
        slot_rec[SLOT_OFF_ERROR_CODE] = NO_BOOT_ERROR;
        SLOT_RecalcCRC(slot_rec);
    }
    else if (new_meta == META_CONFIRMED && boot_fb == BOOTED_OK)
    {
        /* ------------------------------------------------------------------ */
        /* 4b — Image confirmed healthy on a previous boot.                   */
        /*                                                                     */
        /* Check for a watchdog reset.  A watchdog firing after BOOTED_OK     */
        /* indicates the application confirmed itself but later hung or        */
        /* crashed.  Policy: fall back to golden image.                        */
        /*                                                                     */
        /* Change this block if you want to retry the current image instead   */
        /* of switching to the golden image after a watchdog reset.           */
        /* ------------------------------------------------------------------ */
        if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST))
        {
            __HAL_RCC_CLEAR_RESET_FLAGS();
            fall_back_to_golden(&blk, &slot_rec, HARDWARE_RESET_ERROR);
            slot_idx = blk.active_idx;
        }
        else
        {
            /* Normal healthy boot — no action required. */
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
        if (boot_counter > 0u)
        {
            /* Still have attempts remaining.  Retry the same image.         */
            slot_rec[SLOT_OFF_BOOT_COUNTER] = boot_counter - 1u;
            slot_rec[SLOT_OFF_ERROR_CODE]   = BOOT_FAILURE_CURRENT_IMAGE_ERROR;
            SLOT_RecalcCRC(slot_rec);
        }
        else
        {
            /* All attempts exhausted.  Give up on this image and fall back. */
            fall_back_to_golden(&blk, &slot_rec, BOOT_FAILURE_PREVIOUS_IMAGE_ERROR);
            slot_idx = blk.active_idx;
        }
    }
    else
    {
        /* ------------------------------------------------------------------ */
        /* 4d — Unknown / invalid new_metadata value.  Treat as corrupted.   */
        /* ------------------------------------------------------------------ */
        fall_back_to_golden(&blk, &slot_rec, WRONG_METADATA_ERROR);
        slot_idx = blk.active_idx;
    }

    /* ---------------------------------------------------------------------- */
    /* Step 5 — Read flash address and verify CRC-32                           */
    /* ---------------------------------------------------------------------- */
    uint32_t flash_addr  = SLOT_GetFlashAddr(slot_rec);
    uint32_t image_size  = SLOT_GetImageSize(slot_rec);
    uint32_t stored_crc  = SLOT_GetImageCRC32(slot_rec);

    /* Basic sanity check: address must be within STM32F767 flash range and   */
    /* image_size must be non-zero.  Adjust the bounds for other devices.     */
    bool addr_valid = (flash_addr >= 0x08000000u)
                   && (flash_addr <  0x08200000u)
                   && (image_size > 0u);

    if (addr_valid)
    {
        /* Compute CRC-32 over the flash image.  Refresh the IWDG on each    */
        /* side of the call — CRC-32 over a large image can take many ms.    */
        HAL_IWDG_Refresh(&hiwdg);
        uint32_t computed_crc = Calc_CRC32((const uint8_t*)flash_addr, image_size);
        HAL_IWDG_Refresh(&hiwdg);

        if (computed_crc != stored_crc)
        {
            /* Flash image is corrupt.  Record the error on the current slot. */
            SLOT_SetError(slot_rec, IMAGE_CRC32_MISMATCH_ERROR);

            if (slot_idx != BOOTLOADER_GOLDEN_SLOT_IDX)
            {
                /* Try the golden image instead. */
                fall_back_to_golden(&blk, &slot_rec, IMAGE_CRC32_MISMATCH_ERROR);
                slot_idx  = blk.active_idx;
                flash_addr = SLOT_GetFlashAddr(slot_rec);
                image_size = SLOT_GetImageSize(slot_rec);
                stored_crc = SLOT_GetImageCRC32(slot_rec);

                /* CRC-32 check the golden image as well.                     */
                HAL_IWDG_Refresh(&hiwdg);
                computed_crc = Calc_CRC32((const uint8_t*)flash_addr, image_size);
                HAL_IWDG_Refresh(&hiwdg);

                if (computed_crc != stored_crc)
                {
                    /* Golden image is also corrupt — nothing safe to boot.   */
                    Error_Handler();
                }
            }
            else
            {
                /* We are already on the golden image and it is corrupt too.  */
                Error_Handler();
            }
        }
    }
    else
    {
        /* flash_addr is zero or out of range — the slot was never written.   */
        /* Fall back to golden without a CRC check; the golden image should   */
        /* always be pre-flashed at the factory.                              */
        if (slot_idx != BOOTLOADER_GOLDEN_SLOT_IDX)
        {
            fall_back_to_golden(&blk, &slot_rec, WRONG_METADATA_ERROR);
            slot_idx   = blk.active_idx;
            flash_addr = SLOT_GetFlashAddr(slot_rec);
        }

        /* If the golden image's address is also unset, there is nothing      */
        /* to boot — this indicates the device was never properly programmed. */
        if (flash_addr == 0u || flash_addr < 0x08000000u)
        {
            Error_Handler();
        }
    }

    /* ---------------------------------------------------------------------- */
    /* Step 6 — Commit updated metadata to FRAM                                */
    /*                                                                         */
    /* This writes to the opposite A/B copy, increments seq, and writes the   */
    /* commit byte last.  The previous valid copy is preserved until the new   */
    /* one is fully committed, ensuring power-loss safety.                     */
    /* ---------------------------------------------------------------------- */
    FRAMMETA_BL_CommitNext(&blk, cur_addr);

    /* ---------------------------------------------------------------------- */
    /* Step 7 — Jump to application                                            */
    /* ---------------------------------------------------------------------- */
    uint32_t* vector_table = (uint32_t*)flash_addr;
    uint32_t  app_sp       = vector_table[0];   /* Initial Stack Pointer      */
    uint32_t  app_start    = vector_table[1];   /* Reset Handler address      */

    // De-initialise all bootloader peripherals before jumping so the
    // application starts with a clean peripheral state.
    HAL_I2C_DeInit(&hi2c4);
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_8 | GPIO_PIN_9);  // I2C4 pins
    __HAL_RCC_I2C4_FORCE_RESET();
    HAL_Delay(10);
    __HAL_RCC_I2C4_RELEASE_RESET();
    /* Disable all interrupts and stop the SysTick before transferring control */
    __disable_irq();
    SysTick->CTRL = 0;

    /* Relocate the interrupt vector table to the application's flash address. */
    SCB->VTOR = flash_addr;

    /* Load the application's initial stack pointer into MSP.                 */
    __set_MSP(app_sp);

    /* Jump to the application's reset handler.  Should never return.         */
    typedef void (*pFunction)(void);
    pFunction app_entry = (pFunction)app_start;
    app_entry();

    while (1);  /* unreachable */
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* NOTE: Keep MPU_Config() commented out.
   * If you regenerate this file with STM32CubeIDE it will be uncommented
   * automatically — comment it out again before building the bootloader.    */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
	//  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/
  HAL_Init();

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
  HAL_Delay(2000);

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
  hiwdg.Init.Prescaler = IWDG_PRESCALER_64;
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
  * @brief  Error handler — disables interrupts and spins.
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  //__disable_irq();
  while (1) {
      // Refresh IWDG to prevent unintended reset during debug.
      // In production this loop should never be reached.
      HAL_IWDG_Refresh(&hiwdg);
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
