/**
 * \author Mr.Nobody
 * \file Ut_FlashMem.h
 * \ingroup Flash
 * \brief Emulation of the STM32H7 flash memory in the host memory for unit tests.
 *
 * The flash memory (user flash of both banks from 0x08000000, OTP area and the flash size register of
 * STM32H7A3 / H7B0 / H7B3 at 0x08FFF000, the flash size register of the other lines at 0x1FF1E880) is mapped
 * to the same addresses the MCU uses before main() is executed. The code under test and the tests access it
 * by plain pointers. \ref UtFlashMem_Reset sets the whole memory to the erased value (0xFF) - the flash size
 * register then reads 0xFFFF (default size of the device).
 */

#ifndef FLASH_UT_FLASHMEM_H
#define FLASH_UT_FLASHMEM_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= INCLUDES =================================== */
#include "stdint.h"                         /* Standard integer types         */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** First address of the emulated flash memory */
#define UTFLASHMEM_BASE                     ( 0x08000000u )

/** Size of the emulated flash memory (user flash, OTP area, flash size register of STM32H7A3 / H7B0 / H7B3) */
#define UTFLASHMEM_SIZE                     ( 0x01000000u )

/** First address of the emulated block of the system memory (the flash size register at 0x1FF1E880) */
#define UTFLASHMEM_SYSTEM_BASE              ( 0x1FF10000u )

/** Size of the emulated block of the system memory (the allocation granularity of Windows, 64 KB) */
#define UTFLASHMEM_SYSTEM_SIZE              ( 0x00010000u )

/* ======================== EXPORTED FUNCTIONS ============================== */

/** Sets the whole emulated flash memory to the erased value, returns 1 if the memory is mapped */
uint32_t UtFlashMem_Reset       ( void );

/** Presets the flash size register at its address (size of the user flash in KB, 0 or 0xFFFF = default size) */
void     UtFlashMem_Set_SizeKb  ( uintptr_t regAddress, uint16_t sizeKb );

#ifdef __cplusplus
}
#endif

#endif /* FLASH_UT_FLASHMEM_H */
