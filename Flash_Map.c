/**
 * \author Mr.Nobody
 * \file Flash_Map.c
 * \ingroup Flash
 * \brief Internal flash memory controller (FLASH) MCAL module memory map (list of the flash areas)
 *
 * The flash memory of STM32C0 (RM0490 Rev 6 chapter 4) is one bank of 2 KB pages (16 pages on STM32C011 / C031,
 * 32 on C051, 64 on C071, 128 on C091 / C092) and the information block with the 1 KB OTP area. The areas of the
 * device are built from the flash size word of the engineering bytes and the constants of the reference manual:
 *  - USER: one area, the whole main flash memory (page size 2 KB, programmed by 64-bit double words, no ECC)
 *  - OTP: one area of 128 double words, write once (a double word with one bit at 0 can not be written again)
 * STM32C0 has no high-cycle data flash and no ECC.
 *
 * \note The flash size word is read on every use (it is in the information block, no cache maintenance is needed on
 *       STM32C0). A value of 0x0000 or 0xFFFF is replaced by the default size of the CMSIS device header, a size above
 *       the pages that FLASH_CR.PNB can select is limited to them (an erase can never select a wrong page).
 *
 */
/* ============================== INCLUDES ================================== */
#include "Flash.h"                          /* Self include                   */
#include "Flash_Types.h"                    /* Module types definitions       */
#include "Stm32.h"                          /* STM32 peripheral registers     */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Erase unit of the user flash (page, RM0490 Rev 6 4.2) in bytes */
#define FLASH_MAP_PAGE_SIZE                 ( 0x800u )

/** Program unit of the user flash and of the OTP area (double word, RM0490 Rev 6 4.3.6) in bytes */
#define FLASH_MAP_PROGRAM_SIZE              ( 8u )

/** Guaranteed erase cycles of a page (NEND min 10 kcycles, STM32C071 datasheet DS14693 Rev 2 Table 45; not in
 *  RM0490) */
#define FLASH_MAP_USER_ENDURANCE            ( 10000u )

/** Count of the pages that FLASH_CR.PNB can select */
#define FLASH_MAP_PAGE_CNT_MAX              ( ( FLASH_CR_PNB_Msk >> FLASH_CR_PNB_Pos ) + 1u )

/** Size of the user flash that FLASH_CR.PNB can address in bytes */
#define FLASH_MAP_USER_SIZE_MAX             ( FLASH_MAP_PAGE_CNT_MAX * FLASH_MAP_PAGE_SIZE )

/** First address of the OTP area (RM0490 Rev 6 Tables 10 - 13) */
#define FLASH_MAP_OTP_BASE                  ( 0x1FFF7000u )

/** Size of the OTP area (128 double words) in bytes */
#define FLASH_MAP_OTP_SIZE                  ( 0x400u )

/** Unit of the flash size word (KB) in bytes */
#define FLASH_MAP_SIZE_UNIT                 ( 1024u )

/** Flash size word of a device without the programmed value (erased) */
#define FLASH_MAP_SIZE_ERASED               ( 0xFFFFu )

/** Flash size word of a device without the programmed value (cleared) */
#define FLASH_MAP_SIZE_CLEARED              ( 0x0000u )

/** Bank of the areas (STM32C0 has one bank) */
#define FLASH_MAP_BANK                      ( 0u )

/** Index of the user flash in the area list */
#define FLASH_MAP_AREA_ID_USER              ( 0u )

/** Index of the OTP area in the area list */
#define FLASH_MAP_AREA_ID_OTP               ( 1u )

/** Erase unit of an area that can not be erased */
#define FLASH_MAP_NO_ERASE                  ( 0u )

/** Endurance of a write once area */
#define FLASH_MAP_WRITE_ONCE                ( 0u )

/* ======================= FORWARD DECLARATIONS ============================= */

static flash_Size_t     Flash_Map_Get_UserSize      ( void );
static void             Flash_Map_Fill_User         ( flash_AreaInfo_t * const areaInfo );
static void             Flash_Map_Fill_Otp          ( flash_AreaInfo_t * const areaInfo );

/* ======================== EXPORTED FUNCTIONS ============================== */

/**
 * \brief Builds the list of the flash areas of the device.
 *
 * Order of the list: user flash, OTP.
 *
 * \param areaList [out]: Array of at least \ref FLASH_AREA_CNT_MAX areas
 *
 * \return Count of the areas in the list
 */
flash_AreaId_t Flash_Map_Build_AreaList( flash_AreaInfo_t * const areaList )
{
    Flash_Map_Fill_User( &areaList[FLASH_MAP_AREA_ID_USER] );
    Flash_Map_Fill_Otp( &areaList[FLASH_MAP_AREA_ID_OTP] );

    return ( (flash_AreaId_t)FLASH_AREA_CNT_MAX );
}


/**
 * \brief Finds the area that contains the whole range of the memory.
 *
 * \param address: Start address of the range
 * \param size: Size of the range in bytes (at least 1)
 * \param areaInfo [out]: Description of the area
 *
 * \return \ref FLASH_REQUEST_OK if the whole range lies in one area, otherwise \ref FLASH_REQUEST_ERROR
 */
flash_RequestState_t Flash_Map_Find_Area( flash_Address_t address,
                                          flash_Size_t size,
                                          flash_AreaInfo_t * const areaInfo )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;
    flash_AreaInfo_t     areaList[FLASH_AREA_CNT_MAX];
    const flash_AreaId_t areaCnt  = Flash_Map_Build_AreaList( areaList );

    for( flash_AreaId_t areaId = 0u; areaCnt > areaId; areaId++ )
    {
        const flash_AreaInfo_t * const area = &areaList[areaId];

        if( ( 0u                          <  size                  ) &&
            ( address                     >= area->Address         ) &&
            ( size                        <= area->Size            ) &&
            ( ( address - area->Address ) <= ( area->Size - size ) )    )
        {
            *areaInfo = *area;
            retState  = FLASH_REQUEST_OK;
        }
        else
        {
            /* The range is not inside of this area */
        }
    }

    return ( retState );
}


/**
 * \brief Returns the number of the page of the user flash that holds an address.
 *
 * \param areaInfo [in]: Area that contains the address (user flash)
 * \param address: Address in the area
 *
 * \return Number of the page (FLASH_CR.PNB)
 */
flash_PageId_t Flash_Map_Get_PageId( const flash_AreaInfo_t * const areaInfo,
                                     flash_Address_t address )
{
    return ( (flash_PageId_t)( ( address - areaInfo->Address ) / areaInfo->EraseSize ) );
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * \brief Reads the size of the user flash from the flash size word of the engineering bytes.
 *
 * \return Size of the user flash in bytes (the default of the device when the word is not programmed, at most the
 *         pages that FLASH_CR.PNB can select)
 */
static flash_Size_t Flash_Map_Get_UserSize( void )
{
    const uint16_t sizeKb   = *(const volatile uint16_t *)(uintptr_t)FLASHSIZE_BASE;
    flash_Size_t   userSize = (flash_Size_t)FLASH_SIZE_DEFAULT;

    if( ( FLASH_MAP_SIZE_ERASED  != sizeKb ) &&
        ( FLASH_MAP_SIZE_CLEARED != sizeKb )    )
    {
        userSize = (flash_Size_t)sizeKb * FLASH_MAP_SIZE_UNIT;
    }
    else
    {
        /* The word is not programmed, the default size of the device is used */
    }

    if( FLASH_MAP_USER_SIZE_MAX < userSize )
    {
        userSize = FLASH_MAP_USER_SIZE_MAX;
    }
    else
    {
        /* All pages of the size can be selected */
    }

    return ( userSize );
}


/**
 * \brief Fills the description of the user flash.
 *
 * \param areaInfo [out]: Area description
 */
static void Flash_Map_Fill_User( flash_AreaInfo_t * const areaInfo )
{
    areaInfo->Type        = FLASH_AREA_USER;
    areaInfo->Bank        = FLASH_MAP_BANK;
    areaInfo->Address     = (flash_Address_t)FLASH_BASE;
    areaInfo->Size        = Flash_Map_Get_UserSize();
    areaInfo->EraseSize   = FLASH_MAP_PAGE_SIZE;
    areaInfo->ProgramSize = FLASH_MAP_PROGRAM_SIZE;
    areaInfo->Endurance   = FLASH_MAP_USER_ENDURANCE;
    areaInfo->Attributes  = FLASH_AREA_ATTR_ERASE_REQUIRED;
}


/**
 * \brief Fills the description of the OTP area.
 *
 * \param areaInfo [out]: Area description
 */
static void Flash_Map_Fill_Otp( flash_AreaInfo_t * const areaInfo )
{
    areaInfo->Type        = FLASH_AREA_OTP;
    areaInfo->Bank        = FLASH_MAP_BANK;
    areaInfo->Address     = FLASH_MAP_OTP_BASE;
    areaInfo->Size        = FLASH_MAP_OTP_SIZE;
    areaInfo->EraseSize   = FLASH_MAP_NO_ERASE;
    areaInfo->ProgramSize = FLASH_MAP_PROGRAM_SIZE;
    areaInfo->Endurance   = FLASH_MAP_WRITE_ONCE;
    areaInfo->Attributes  = FLASH_AREA_ATTR_WRITE_ONCE;
}
