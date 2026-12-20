/**
 * \author Mr.Nobody
 * \file Flash_Map.c
 * \ingroup Flash
 * \brief Internal flash memory controller (FLASH) MCAL module memory map (list of the flash areas)
 *
 * The user flash of STM32H7 consists of one or two banks of uniform sectors, programmed by flash words:
 *  - STM32H742 .. H757: two banks (the bank 2 at 0x08100000 also when the bank is smaller than 1 MB), 128 KB
 *    sectors, 256-bit flash words (RM0433, RM0399);
 *  - STM32H72x / H73x, STM32H750: one bank, 128 KB sectors, 256-bit flash words (RM0468, RM0433);
 *  - STM32H7A3 / H7B3: two banks, STM32H7B0: one bank, 8 KB sectors, 128-bit flash words, OTP area (RM0455);
 *  - STM32H7R / STM32H7S: one bank of 64 KB, 8 KB sectors, 128-bit flash words, OTP area (RM0477).
 * No line has a high-cycle data flash. The areas of the device are built from the flash size register and the
 * constants of the ST CMSIS device header:
 *  - USER: one area per bank;
 *  - OTP: one area (only the lines that have it), programmed by 16-bit words.
 *
 * \note The ST LL has no flash erase / program functionality, the module uses the registers of the CMSIS
 *       device header.
 *
 */
/* ============================== INCLUDES ================================== */
#include "Flash.h"                          /* Self include                   */
#include "Flash_Hw.h"                       /* Size of the flash word         */
#include "Flash_Types.h"                    /* Module types definitions       */
#include "Stm32.h"                          /* STM32 peripheral registers     */
/* ========================== SYMBOLIC CONSTANTS ============================ */

#if defined(FLASH_ISR_EOPF)
/** Erase unit of the user flash (8 KB sector of STM32H7R / STM32H7S, RM0477 Rev 10 Table 28) in bytes */
#define FLASH_USER_ERASE_SIZE               ( 0x2000u )

/** Size of a bank of the user flash (one bank) in bytes */
#define FLASH_USER_BANK_SIZE                ( (flash_Size_t)FLASH_SIZE )
#else
/** Erase unit of the user flash (sector) in bytes */
#define FLASH_USER_ERASE_SIZE               ( (flash_Size_t)FLASH_SECTOR_SIZE )

/** Size of a bank of the user flash in bytes (the flash size register: the whole flash or a half of it) */
#define FLASH_USER_BANK_SIZE                ( (flash_Size_t)FLASH_BANK_SIZE )
#endif /* FLASH_ISR_EOPF */

/** Program unit of the user flash (flash word) in bytes */
#define FLASH_USER_PROGRAM_SIZE             ( FLASH_HW_FLASHWORD_SIZE )

/** Guaranteed erase cycles of the user flash (datasheets, NEND) */
#define FLASH_USER_ENDURANCE                ( 10000u )

/** Program unit of the OTP area (16 bits) in bytes */
#define FLASH_OTP_PROGRAM_SIZE              ( 2u )

/* ======================= FORWARD DECLARATIONS ============================= */

static void             Flash_Fill_User         ( flash_AreaInfo_t * const areaInfo, flash_BankId_t bankId );

#if defined(FLASH_OTP_ADDRESS)
static void             Flash_Fill_Otp          ( flash_AreaInfo_t * const areaInfo );
#endif /* FLASH_OTP_ADDRESS */

/* ======================== EXPORTED FUNCTIONS ============================== */

/**
 * \brief Builds the list of the flash areas of the device.
 *
 * Order of the list: user flash of the bank 1 and 2, OTP (only on the lines that have it).
 *
 * \param areaList [out]: Array of at least \ref FLASH_AREA_CNT_MAX areas
 *
 * \return Count of the areas in the list
 */
flash_AreaId_t Flash_Build_AreaList( flash_AreaInfo_t * const areaList )
{
    flash_AreaId_t areaCnt = 0u;

    for ( flash_BankId_t bankId = 0u; bankId < FLASH_BANK_CNT; bankId++ )
    {
        Flash_Fill_User( &areaList[ areaCnt ], bankId );
        areaCnt++;
    }

#if defined(FLASH_OTP_ADDRESS)
    Flash_Fill_Otp( &areaList[ areaCnt ] );
    areaCnt++;
#endif /* FLASH_OTP_ADDRESS */

    return (areaCnt);
}


/**
 * \brief Returns the size of a bank of the user flash.
 *
 * STM32H7R / STM32H7S: the constant of the CMSIS header; other lines: the flash size register (a half of it on
 * the lines with two banks, the default size of the device if the register reads 0xFFFF or 0, as the ST CMSIS
 * header decodes it).
 *
 * \return Size of a bank in bytes
 */
flash_Size_t Flash_Get_BankSize( void )
{
    return (FLASH_USER_BANK_SIZE);
}


/**
 * \brief Returns the first address of the user flash of a bank.
 *
 * \param bankId: Flash bank (0 based)
 *
 * \return Address of the bank (the bank 2 starts at 0x08100000 independently of the size of the bank)
 */
flash_Address_t Flash_Get_BankAddress( flash_BankId_t bankId )
{
    flash_Address_t address = (flash_Address_t)FLASH_BASE;

#if defined(DUAL_BANK)
    if ( 0u != bankId )
    {
        address = (flash_Address_t)FLASH_BANK2_BASE;
    }
    else
    {
        /* The bank 1 starts at the base of the flash */
    }
#else
    (void)bankId;
#endif /* DUAL_BANK */

    return (address);
}


/**
 * \brief Returns the number of the sector of the bank that holds an address of an area.
 *
 * The user flash starts at the first sector of the bank.
 *
 * \param areaInfo [in]: Area that contains the address
 * \param address: Address in the area
 *
 * \return Number of the sector in the bank of the area
 */
uint32_t Flash_Get_SectorId( const flash_AreaInfo_t * const areaInfo, flash_Address_t address )
{
    return ( ( address - areaInfo->Address ) / areaInfo->EraseSize );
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
flash_RequestState_t Flash_Find_Area( flash_Address_t address, flash_Size_t size, flash_AreaInfo_t * const areaInfo )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;
    flash_AreaInfo_t     areaList[ FLASH_AREA_CNT_MAX ];
    flash_AreaId_t       areaCnt;

    areaCnt = Flash_Build_AreaList( areaList );

    for ( flash_AreaId_t areaId = 0u; areaId < areaCnt; areaId++ )
    {
        if (    ( 0u < size )
             && ( address >= areaList[ areaId ].Address )
             && ( size <= areaList[ areaId ].Size )
             && ( ( address - areaList[ areaId ].Address ) <= ( areaList[ areaId ].Size - size ) ) )
        {
            *areaInfo = areaList[ areaId ];
            retState  = FLASH_REQUEST_OK;
        }
        else
        {
            /* The range is not in this area */
        }
    }

    return (retState);
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * \brief Fills the description of the user flash of a bank.
 *
 * \param areaInfo [out]: Area description
 * \param bankId: Flash bank (0 based)
 */
static void Flash_Fill_User( flash_AreaInfo_t * const areaInfo, flash_BankId_t bankId )
{
    areaInfo->Type        = FLASH_AREA_USER;
    areaInfo->Bank        = bankId;
    areaInfo->Address     = Flash_Get_BankAddress( bankId );
    areaInfo->Size        = Flash_Get_BankSize();
    areaInfo->EraseSize   = FLASH_USER_ERASE_SIZE;
    areaInfo->ProgramSize = FLASH_USER_PROGRAM_SIZE;
    areaInfo->Endurance   = FLASH_USER_ENDURANCE;
    areaInfo->Attributes  = FLASH_AREA_ATTR_ERASE_REQUIRED | FLASH_AREA_ATTR_ECC;
}

#if defined(FLASH_OTP_ADDRESS)
/**
 * \brief Fills the description of the OTP area.
 *
 * The OTP area is programmed by the status flags of the bank 1 (RM0455 Rev 13 4.3.14, RM0477 Rev 10 5.3.11).
 *
 * \param areaInfo [out]: Area description
 */
static void Flash_Fill_Otp( flash_AreaInfo_t * const areaInfo )
{
    areaInfo->Type        = FLASH_AREA_OTP;
    areaInfo->Bank        = 0u;
    areaInfo->Address     = FLASH_OTP_ADDRESS;
    areaInfo->Size        = FLASH_OTP_AREA_SIZE;
    areaInfo->EraseSize   = 0u;
    areaInfo->ProgramSize = FLASH_OTP_PROGRAM_SIZE;
    areaInfo->Endurance   = 0u;
    areaInfo->Attributes  = FLASH_AREA_ATTR_ECC | FLASH_AREA_ATTR_WRITE_ONCE;
}
#endif /* FLASH_OTP_ADDRESS */
