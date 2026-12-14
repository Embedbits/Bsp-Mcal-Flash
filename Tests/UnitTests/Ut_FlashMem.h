/**
 * \author Mr.Nobody
 * \file Ut_FlashMem.h
 * \ingroup Flash
 * \brief Emulation of the STM32C0 flash memory in the host memory for unit tests.
 *
 * The user flash and the information block (OTP, engineering bytes with the flash size word) are mapped at the
 * addresses of the MCU before main() is executed.
 */

#ifndef FLASH_UT_FLASHMEM_H
#define FLASH_UT_FLASHMEM_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= INCLUDES =================================== */
#include "stdint.h"                         /* Standard integer types         */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** First address of the emulated user flash */
#define UTFLASHMEM_USER_BASE                ( 0x08000000u )

/** Size of the emulated user flash (the largest STM32C0 line, 256 KB) */
#define UTFLASHMEM_USER_SIZE                ( 0x00040000u )

/** First address of the emulated information block (aligned to the 64 KB allocation unit of Windows) */
#define UTFLASHMEM_INFO_BASE                ( 0x1FFF0000u )

/** Size of the emulated information block (system memory, OTP, engineering bytes, option bytes) */
#define UTFLASHMEM_INFO_SIZE                ( 0x00010000u )

/* ======================== EXPORTED FUNCTIONS ============================== */

/** Sets the whole emulated flash memory to the erased value, returns 1 if the memory is mapped */
uint32_t UtFlashMem_Reset       ( void );

/** Presets the flash size word of the engineering bytes (size of the user flash in KB) */
void     UtFlashMem_Set_SizeKb  ( uint16_t sizeKb );

#ifdef __cplusplus
}
#endif

#endif /* FLASH_UT_FLASHMEM_H */
