/**
 * \author Mr.Nobody
 * \file Flash_Hw.h
 * \ingroup Flash
 * \brief Internal flash memory controller (FLASH) MCAL module register level functionality header file.
 *
 * Private functions that work directly with the registers of the flash controller (the ST LL has no
 * flash erase / program functionality). Nothing from this file is available outside of the module.
 *
 */

#ifndef FLASH_FLASH_HW_H
#define FLASH_FLASH_HW_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= INCLUDES =================================== */
#include "Flash_Types.h"                    /* Module types definitions       */
#include "Stm32.h"                          /* STM32 peripheral registers     */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/**
 * Count of the iterations of the busy-wait loop of a flash operation: the longest operation is the erase of a
 * 128 KB sector of STM32H742 .. H757 / STM32H72x / H73x, which takes seconds (datasheet, tERASE128KB)
 */
#define FLASH_HW_BUSY_TIMEOUT_CNT           ( 100000000u )

#if defined(FLASH_NB_32BITWORD_IN_FLASHWORD)
/** Count of the 32-bit words of the flash word programmed at once (8 = 256 bit, 4 = 128 bit) */
#define FLASH_HW_FLASHWORD_WORD_CNT         ( FLASH_NB_32BITWORD_IN_FLASHWORD )
#else
/** Count of the 32-bit words of the flash word programmed at once (STM32H7R / H7S: 128 bit, RM0477 Rev 10 5.3.8) */
#define FLASH_HW_FLASHWORD_WORD_CNT         ( 4u )
#endif /* FLASH_NB_32BITWORD_IN_FLASHWORD */

/** Size of the flash word programmed at once in bytes */
#define FLASH_HW_FLASHWORD_SIZE             ( FLASH_HW_FLASHWORD_WORD_CNT * 4u )

/* ============================= TYPEDEFS =================================== */

/** Type representing iteration count of busy-wait loops */
typedef uint32_t flash_TimeoutCnt_t;

/* ========================= EXPORTED FUNCTIONS ============================= */

flash_RequestState_t    Flash_Hw_Unlock             ( flash_BankId_t bankId );
void                    Flash_Hw_Lock               ( flash_BankId_t bankId );
void                    Flash_Hw_Clear_Flags        ( flash_BankId_t bankId );
flash_Error_t           Flash_Hw_Wait_Ready         ( flash_BankId_t bankId );
flash_FlagState_t       Flash_Hw_Get_BusyState      ( flash_BankId_t bankId );
flash_Error_t           Flash_Hw_Get_Result         ( flash_BankId_t bankId );
void                    Flash_Hw_Set_Interrupts     ( flash_BankId_t bankId, flash_FunctionState_t interruptState );
flash_RequestState_t    Flash_Hw_Set_EccInterrupt   ( flash_FunctionState_t interruptState );

flash_RequestState_t    Flash_Hw_Start_SectorErase  ( flash_BankId_t bankId, uint32_t sectorId );
void                    Flash_Hw_Stop_SectorErase   ( flash_BankId_t bankId );

flash_RequestState_t    Flash_Hw_Start_Program      ( flash_BankId_t bankId );
void                    Flash_Hw_Program_FlashWord  ( flash_Address_t address, const uint32_t * const words );
void                    Flash_Hw_Stop_Program       ( flash_BankId_t bankId );

flash_RequestState_t    Flash_Hw_Start_OtpProgram   ( void );
void                    Flash_Hw_Program_HalfWord   ( flash_Address_t address, uint16_t value );
void                    Flash_Hw_Stop_OtpProgram    ( void );

flash_Error_t           Flash_Hw_Read_Ecc           ( flash_Address_t * const address );
void                    Flash_Hw_Clear_Ecc          ( flash_Error_t eccMask );
uint32_t                Flash_Hw_Mask_EccFault      ( void );
void                    Flash_Hw_Restore_EccFault   ( uint32_t previousState );

void                    Flash_Hw_Get_TrustZoneState ( flash_TrustZoneState_t * const state );

#ifdef __cplusplus
}
#endif

#endif /* FLASH_FLASH_HW_H */
