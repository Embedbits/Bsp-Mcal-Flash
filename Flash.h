/**
 * \author Mr.Nobody
 * \file Flash.h
 * \ingroup Flash
 * \brief Internal flash memory controller (FLASH) MCAL module private header file.
 *
 * Constants and functions shared by the files of the module (memory map). Nothing from this file is available
 * outside of the module.
 *
 */

#ifndef FLASH_FLASH_H
#define FLASH_FLASH_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= INCLUDES =================================== */
#include "Flash_Types.h"                    /* Module types definitions       */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Maximal count of the areas in the area list (user flash, OTP) */
#define FLASH_AREA_CNT_MAX                  ( 2u )

/* ============================= TYPEDEFS =================================== */

/** Number of a page of the user flash */
typedef uint32_t flash_PageId_t;

/* ========================== EXPORTED VARIABLES ============================ */

/* ========================= EXPORTED FUNCTIONS ============================= */

/* Memory map (Flash_Map.c) */
flash_AreaId_t          Flash_Map_Build_AreaList    ( flash_AreaInfo_t * const areaList );
flash_RequestState_t    Flash_Map_Find_Area         ( flash_Address_t address,
                                                      flash_Size_t size,
                                                      flash_AreaInfo_t * const areaInfo );
flash_PageId_t          Flash_Map_Get_PageId        ( const flash_AreaInfo_t * const areaInfo,
                                                      flash_Address_t address );

#ifdef __cplusplus
}
#endif

#endif /* FLASH_FLASH_H */
