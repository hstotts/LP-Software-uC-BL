/*
 * golden_manifest.h
 *
 * Expected size and CRC-32 for the factory/development golden images.
 * Generate these values from the exact .bin programmed into flash:
 *
 *   python3 JULIET_FWUP/inspect_golden.py <golden.bin> --slot 5
 *   python3 JULIET_FWUP/inspect_golden.py <golden.bin> --slot 17
 *
 * Only PRESENT, IMAGE_SIZE, and IMAGE_CRC32 are manually maintained. Slot,
 * bank, base, and capacity remain fixed bootloader policy.
 */

#ifndef INC_GOLDEN_MANIFEST_H_
#define INC_GOLDEN_MANIFEST_H_

/* Golden A: metadata slot 5, Bank 1 S4 @ 0x08010000, capacity 64 KiB. */
#define GOLDEN_A_PRESENT       1u
#define GOLDEN_A_IMAGE_SIZE    0x0000C6E0u
#define GOLDEN_A_IMAGE_CRC32   0x16E9B453u

/* Golden B: metadata slot 17, Bank 2 S16 @ 0x08110000, capacity 64 KiB. */
#define GOLDEN_B_PRESENT       1u
#define GOLDEN_B_IMAGE_SIZE    0x0000C6E0u
#define GOLDEN_B_IMAGE_CRC32   0xF3C1079Fu

#if GOLDEN_A_PRESENT && \
    ((GOLDEN_A_IMAGE_SIZE < 8u) || (GOLDEN_A_IMAGE_SIZE > 0x00010000u))
#error "Golden A manifest size must be between 8 bytes and 64 KiB"
#endif

#if GOLDEN_B_PRESENT && \
    ((GOLDEN_B_IMAGE_SIZE < 8u) || (GOLDEN_B_IMAGE_SIZE > 0x00010000u))
#error "Golden B manifest size must be between 8 bytes and 64 KiB"
#endif

#endif /* INC_GOLDEN_MANIFEST_H_ */
