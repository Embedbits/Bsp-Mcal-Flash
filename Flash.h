/**
 * \author Mr.Nobody
 * \file Flash.h
 * \ingroup Flash
 * \brief Internal flash memory controller (FLASH) MCAL module common functionality header file.
 *
 * This file contains the common functionality used internally by the module
 * (STM32H7 flash controller). Nothing from this file is available outside of the
 * module - the public interface is Flash_Port.h.
 *
 */

#ifndef FLASH_FLASH_H
#define FLASH_FLASH_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= INCLUDES =================================== */
#include "Flash_Types.h"                    /* Module types definitions       */
#include "Stm32.h"                          /* STM32 peripheral registers     */
/* ========================== SYMBOLIC CONSTANTS ============================ */

#if defined(DUAL_BANK)
/** Count of the flash banks (STM32H742 .. H757, STM32H7A3 / H7B3) */
#define FLASH_BANK_CNT                      ( 2u )
#else
/** Count of the flash banks (STM32H72x / H73x, STM32H750, STM32H7B0, STM32H7R / STM32H7S) */
#define FLASH_BANK_CNT                      ( 1u )
#endif /* DUAL_BANK */

/** Maximal count of the areas in the area list (user flash of every bank, OTP) */
#define FLASH_AREA_CNT_MAX                  ( FLASH_BANK_CNT + 1u )

#if defined(FLASH_OTP_BASE)
/** Address of the OTP area (STM32H7A3 / H7B0 / H7B3) */
#define FLASH_OTP_ADDRESS                   ( (flash_Address_t)FLASH_OTP_BASE )

/** Size of the OTP area in bytes */
#define FLASH_OTP_AREA_SIZE                 ( (flash_Size_t)( FLASH_OTP_END - FLASH_OTP_BASE + 1u ) )
#elif defined(OTP_AREA_BASE)
/** Address of the OTP area (STM32H7R / STM32H7S) */
#define FLASH_OTP_ADDRESS                   ( (flash_Address_t)OTP_AREA_BASE )

/** Size of the OTP area in bytes */
#define FLASH_OTP_AREA_SIZE                 ( (flash_Size_t)OTP_SIZE )
#else
/* STM32H742 .. H757, STM32H72x / H73x: no OTP area */
#endif /* FLASH_OTP_BASE */

/* ============================= TYPEDEFS =================================== */

/* ========================== EXPORTED VARIABLES ============================ */

/* ========================= EXPORTED FUNCTIONS ============================= */

/* Memory map (Flash_Map.c) */
flash_AreaId_t          Flash_Build_AreaList    ( flash_AreaInfo_t * const areaList );
flash_RequestState_t    Flash_Find_Area         ( flash_Address_t address,
                                                  flash_Size_t size,
                                                  flash_AreaInfo_t * const areaInfo );
uint32_t                Flash_Get_SectorId      ( const flash_AreaInfo_t * const areaInfo, flash_Address_t address );
flash_Size_t            Flash_Get_BankSize      ( void );
flash_Address_t         Flash_Get_BankAddress   ( flash_BankId_t bankId );

#ifdef __cplusplus
}
#endif

#endif /* FLASH_FLASH_H */
