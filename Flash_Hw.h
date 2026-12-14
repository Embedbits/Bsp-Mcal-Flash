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
#include "Flash.h"                          /* Page number type               */
#include "Flash_Types.h"                    /* Module types definitions       */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Count of the iterations of the busy-wait loop of a flash operation (the longest operation is a page erase, max
 *  40 ms in the STM32C071 datasheet DS14693 Rev 2 Table 44; at 48 MHz and one cycle per iteration the count lasts
 *  104 ms) */
#define FLASH_HW_BUSY_TIMEOUT_CNT           ( 5000000u )

/** Size of the double word programmed at once in bytes */
#define FLASH_HW_DOUBLEWORD_SIZE            ( 8u )

/** Count of the 32-bit words of the double word */
#define FLASH_HW_DOUBLEWORD_WORD_CNT        ( 2u )

/* ============================= TYPEDEFS =================================== */

/** Type representing iteration count of busy-wait loops */
typedef uint32_t flash_TimeoutCnt_t;

/* ========================= EXPORTED FUNCTIONS ============================= */

flash_RequestState_t    Flash_Hw_Unlock             ( void );
void                    Flash_Hw_Lock               ( void );
void                    Flash_Hw_Clear_Flags        ( void );
flash_Error_t           Flash_Hw_Wait_Idle          ( void );
flash_FlagState_t       Flash_Hw_Get_BusyState      ( void );
flash_Error_t           Flash_Hw_Get_Result         ( void );
void                    Flash_Hw_Set_Interrupts     ( flash_FunctionState_t interruptState );

flash_RequestState_t    Flash_Hw_Start_PageErase    ( flash_PageId_t pageId );
void                    Flash_Hw_Stop_PageErase     ( void );

flash_RequestState_t    Flash_Hw_Start_Program      ( void );
void                    Flash_Hw_Program_DoubleWord ( flash_Address_t address,
                                                      const uint32_t * const words );
void                    Flash_Hw_Stop_Program       ( void );

#ifdef __cplusplus
}
#endif

#endif /* FLASH_FLASH_HW_H */
