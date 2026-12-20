/**
 * \author Mr.Nobody
 * \file Test_Flash.c
 * \ingroup Flash
 * \brief Unit tests of the internal flash memory controller (FLASH) module on STM32H7.
 *
 * All Flash sources are compiled unchanged. The registers of the flash controller and the core registers (SCB)
 * are emulated by RegMem, the flash memory (user flash, OTP, flash size register) by Ut_FlashMem.c at the
 * addresses of the MCU, the NVIC module is mocked by CMock. The tests run on every STM32H7 preset: one or two
 * banks, 128 KB or 8 KB sectors, 256-bit or 128-bit flash words, the register set per bank (STM32H742 .. H757,
 * STM32H72x / H73x, STM32H7A3 / H7B0 / H7B3) or the register set of STM32H7R / STM32H7S, with or without the
 * OTP area. The tests of a feature the line does not have are ignored. The tests use the first
 * UT_FLASH_TEST_SECTOR_MAX sectors of the bank 1, every sector of a smaller bank (STM32H730 / H750: one sector);
 * a test that needs a sector outside of its access window is ignored on a bank with one sector.
 *
 * \note Emulated registers are plain RAM, so the tests emulate the behaviour of the controller:
 *       - The control register is locked by the module (Init, end of an operation) and the unlock key sequence
 *         can not clear the LOCK bit of the plain memory: the tests clear it (UtFlash_Unlock) before an
 *         operation, or activate the HW model (UtFlash_HwModel: the second key clears LOCK / OPTLOCK, the
 *         flag clear register clears the flags) where the module unlocks itself (interrupt style).
 *       - The busy flags are clear (operation finished at once), the error and ECC flags are preset by the tests
 *         and stay set without the HW model.
 *       - The erase is verified by the sector selection that stays in the control register, the write by the
 *         content of the emulated flash memory.
 *       - A read of a blank OTP word flags the double ECC error on the device: the tests preset the flag, it
 *         stays set for every read.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "RegMem.h"                         /* Register memory emulation      */
#include "CmsisHost.h"                      /* Emulated core registers        */
#include "Ut_FlashMem.h"                    /* Flash memory emulation         */
#include "Flash_Port.h"                     /* Module under test              */
#include "MockNvic_Port.h"                  /* NVIC module mock               */
#include "Stm32.h"                          /* STM32 registers definition     */
#include <string.h>                         /* Test data handling             */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** First key of the control register unlock sequence */
#define UT_FLASH_KEY1                       ( 0x45670123u )

/** Second key of the control register unlock sequence */
#define UT_FLASH_KEY2                       ( 0xCDEF89ABu )

/** Second key of the option control register unlock sequence */
#define UT_FLASH_OPT_KEY2                   ( 0x4C5D6E7Fu )

/** Address of the user flash of the bank 1 */
#define UT_FLASH_BANK1                      ( 0x08000000u )

/** Address of the user flash of the bank 2 */
#define UT_FLASH_BANK2                      ( 0x08100000u )

/** Address outside of every area */
#define UT_FLASH_NO_AREA                    ( 0x07000000u )

/** Address of the system flash (no area of the module) */
#define UT_FLASH_SYSTEM                     ( 0x1FF00100u )

/** Priority of the flash interrupt used by the tests */
#define UT_FLASH_IRQ_PRIO                   ( 5u )

/** Size of the flash in KB preset in the flash size register */
#define UT_FLASH_SIZE_KB                    ( 512u )

/** Bytes of a KB */
#define UT_FLASH_KB                         ( 1024u )

/** Guaranteed erase cycles of the user flash */
#define UT_FLASH_ENDURANCE                  ( 10000u )

/** Program unit of the OTP area (16 bits) */
#define UT_FLASH_OTP_PROGRAM_SIZE           ( 2u )

/** Size of the access window of the OTP area used by the tests */
#define UT_FLASH_OTP_WINDOW                 ( 64u )

/** Multiplier of the address of an ECC error of the OTP area (STM32H7A3 / H7B0 / H7B3, 32-bit words) */
#define UT_FLASH_ECC_OTP_FACTOR             ( 4u )

/** Flash word / address offset used by the ECC tests */
#define UT_FLASH_ECC_WORD                   ( 0x12u )

/** Value of an erased byte */
#define UT_FLASH_ERASED                     ( 0xFFu )

/** Value of a programmed byte */
#define UT_FLASH_PROGRAMMED                 ( 0x00u )

/** Pattern of the memory preset by the tests (filled with UtFlash_Fill) */
#define UT_FLASH_SEED                       ( 0x21u )

/** Offset of the test data in a sector (not aligned) */
#define UT_FLASH_OFFSET                     ( 3u )

/** Most sectors of the bank 1 used by the tests */
#define UT_FLASH_TEST_SECTOR_MAX            ( 4u )

/** Sectors of the access window tests: the window and the last test sector outside of it */
#define UT_FLASH_WINDOW_TEST_SECTORS        ( 2u )

#if defined(DUAL_BANK)
/** Count of the banks */
#define UT_FLASH_BANK_CNT                   ( 2u )
#else
/** Count of the banks */
#define UT_FLASH_BANK_CNT                   ( 1u )
#endif /* DUAL_BANK */

#if defined(FLASH_ISR_EOPF)
/** Erase unit of the user flash (8 KB sector of STM32H7R / STM32H7S) */
#define UT_FLASH_SECTOR_SIZE                ( 0x2000u )

/** Program unit of the user flash (128-bit flash word) */
#define UT_FLASH_WORD_SIZE                  ( 16u )

/** Size of a bank (default of the device) */
#define UT_FLASH_BANK_SIZE                  ( (uint32_t)FLASH_SIZE )

/** Busy flag */
#define UT_FLASH_BSY                        ( FLASH_SR_BUSY )

/** End of the operation flag */
#define UT_FLASH_EOP                        ( FLASH_ISR_EOPF )

/** Write protection error flag */
#define UT_FLASH_WRPERR                     ( FLASH_ISR_WRPERRF )

/** Programming sequence error flag */
#define UT_FLASH_PGSERR                     ( FLASH_ISR_PGSERRF )

/** Strobe error flag */
#define UT_FLASH_STRBERR                    ( FLASH_ISR_STRBERRF )

/** Inconsistency error flag */
#define UT_FLASH_INCERR                     ( FLASH_ISR_INCERRF )

/** Single (corrected) ECC error flag */
#define UT_FLASH_SNECC                      ( FLASH_ISR_SNECCERRF )

/** Double (detected) ECC error flag */
#define UT_FLASH_DBECC                      ( FLASH_ISR_DBECCERRF )

/** Write / erase error flag (none) */
#define UT_FLASH_OPERR                      ( 0u )

/** Interrupt enables of the operation */
#define UT_FLASH_IE_OPERATION               ( FLASH_IER_EOPIE     | FLASH_IER_WRPERRIE | FLASH_IER_PGSERRIE | \
                                              FLASH_IER_STRBERRIE | FLASH_IER_INCERRIE                        )

/** Interrupt enables of the ECC errors */
#define UT_FLASH_IE_ECC                     ( FLASH_IER_SNECCERRIE | FLASH_IER_DBECCERRIE )

/** Sector selection field of the control register */
#define UT_FLASH_SECTOR_MSK                 ( FLASH_CR_SSN )

/** Position of the sector selection field of the control register */
#define UT_FLASH_SECTOR_POS                 ( FLASH_CR_SSN_Pos )
#else
/** Erase unit of the user flash (sector) */
#define UT_FLASH_SECTOR_SIZE                ( (uint32_t)FLASH_SECTOR_SIZE )

/** Program unit of the user flash (flash word) */
#define UT_FLASH_WORD_SIZE                  ( (uint32_t)FLASH_NB_32BITWORD_IN_FLASHWORD * 4u )

/** Size of a bank (the flash size register reads 0xFFFF: default of the device) */
#define UT_FLASH_BANK_SIZE                  ( (uint32_t)FLASH_BANK_SIZE )

/** Busy flag */
#define UT_FLASH_BSY                        ( FLASH_SR_BSY )

/** End of the operation flag */
#define UT_FLASH_EOP                        ( FLASH_SR_EOP )

/** Write protection error flag */
#define UT_FLASH_WRPERR                     ( FLASH_SR_WRPERR )

/** Programming sequence error flag */
#define UT_FLASH_PGSERR                     ( FLASH_SR_PGSERR )

/** Strobe error flag */
#define UT_FLASH_STRBERR                    ( FLASH_SR_STRBERR )

/** Inconsistency error flag */
#define UT_FLASH_INCERR                     ( FLASH_SR_INCERR )

/** Single (corrected) ECC error flag */
#define UT_FLASH_SNECC                      ( FLASH_SR_SNECCERR )

/** Double (detected) ECC error flag */
#define UT_FLASH_DBECC                      ( FLASH_SR_DBECCERR )

#if defined(FLASH_SR_OPERR)
/** Write / erase error flag */
#define UT_FLASH_OPERR                      ( FLASH_SR_OPERR )

/** Interrupt enables of the operation */
#define UT_FLASH_IE_OPERATION               ( FLASH_CR_EOPIE     | FLASH_CR_WRPERRIE | FLASH_CR_PGSERRIE | \
                                              FLASH_CR_STRBERRIE | FLASH_CR_INCERRIE | FLASH_CR_OPERRIE    )
#else
/** Write / erase error flag (none) */
#define UT_FLASH_OPERR                      ( 0u )

/** Interrupt enables of the operation */
#define UT_FLASH_IE_OPERATION               ( FLASH_CR_EOPIE     | FLASH_CR_WRPERRIE | FLASH_CR_PGSERRIE | \
                                              FLASH_CR_STRBERRIE | FLASH_CR_INCERRIE                       )
#endif /* FLASH_SR_OPERR */

/** Interrupt enables of the ECC errors */
#define UT_FLASH_IE_ECC                     ( FLASH_CR_SNECCERRIE | FLASH_CR_DBECCERRIE )

/** Sector selection field of the control register */
#define UT_FLASH_SECTOR_MSK                 ( FLASH_CR_SNB )

/** Position of the sector selection field of the control register */
#define UT_FLASH_SECTOR_POS                 ( FLASH_CR_SNB_Pos )
#endif /* FLASH_ISR_EOPF */

/** Flags of a finished operation cleared by the module */
#define UT_FLASH_OPERATION_FLAGS            ( UT_FLASH_EOP     | UT_FLASH_WRPERR | UT_FLASH_PGSERR | \
                                              UT_FLASH_STRBERR | UT_FLASH_INCERR | UT_FLASH_OPERR    )

#if defined(FLASH_OTP_BASE)
/** The line has the OTP area (STM32H7A3 / H7B0 / H7B3) */
#define UT_FLASH_HAS_OTP

/** Address of the OTP area */
#define UT_FLASH_OTP_ADDR                   ( (uint32_t)FLASH_OTP_BASE )

/** Size of the OTP area */
#define UT_FLASH_OTP_SIZE                   ( (uint32_t)( FLASH_OTP_END - FLASH_OTP_BASE + 1u ) )
#elif defined(OTP_AREA_BASE)
/** The line has the OTP area (STM32H7R / STM32H7S) */
#define UT_FLASH_HAS_OTP

/** Address of the OTP area */
#define UT_FLASH_OTP_ADDR                   ( (uint32_t)OTP_AREA_BASE )

/** Size of the OTP area */
#define UT_FLASH_OTP_SIZE                   ( (uint32_t)OTP_SIZE )
#endif /* FLASH_OTP_BASE */

/** Address of the sector n of the bank 1 */
#define UT_FLASH_SECTOR( n )                ( UT_FLASH_BANK1 + ( (uint32_t)( n ) * UT_FLASH_SECTOR_SIZE ) )

/** Address of the last sector used by the tests (the sector of the tests that need one sector) */
#define UT_FLASH_LAST_SECTOR                UT_FLASH_SECTOR( utFlash_SectorCnt - 1u )

/** Size of the sectors used by the tests */
#define UT_FLASH_TEST_SIZE                  ( utFlash_SectorCnt * UT_FLASH_SECTOR_SIZE )

/** Sector selected in the control register of a bank */
#define UT_FLASH_SELECTED( bank )           ( ( *utFlash_Cr[ bank ] & UT_FLASH_SECTOR_MSK ) >> UT_FLASH_SECTOR_POS )

/** Byte of the emulated flash memory */
#define UT_FLASH_BYTE( address )            ( *(volatile uint8_t *)(uintptr_t)( address ) )

/** Half word of the emulated flash memory */
#define UT_FLASH_HALFWORD( address )        ( *(volatile uint16_t *)(uintptr_t)( address ) )

/** Pointer to the emulated flash memory */
#define UT_FLASH_PTR( address )             ( (const uint8_t *)(uintptr_t)( address ) )

/* ============================= TYPEDEFS =================================== */

/** Record of the error callback calls */
typedef struct
{
    uint32_t         CallCnt;  /**< Count of calls            */
    flash_PeriphId_t PeriphId; /**< Controller                */
    flash_Error_t    Error;    /**< Error mask                */
    flash_Address_t  Address;  /**< Address of the error      */
}   utFlash_ErrorRecord_t;

/** Record of the end of operation callback calls */
typedef struct
{
    uint32_t              CallCnt;   /**< Count of calls            */
    flash_PeriphId_t      PeriphId;  /**< Controller                */
    flash_OperationType_t Operation; /**< Operation                 */
    flash_Address_t       Address;   /**< Start address             */
    flash_Size_t          Size;      /**< Size in bytes             */
    flash_Error_t         Error;     /**< Error mask                */
}   utFlash_OpRecord_t;

/* ======================= FORWARD DECLARATIONS ============================= */

static void UtFlash_Init                ( void );
static void UtFlash_Init_Window         ( flash_Address_t address, flash_Size_t size );
static void UtFlash_Init_Style          ( flash_OperationStyle_t style,
                                          flash_Address_t windowAddress,
                                          flash_Size_t windowSize );
static void UtFlash_Init_Callbacks      ( void );
static void UtFlash_Unlock              ( void );
static void UtFlash_Fill                ( flash_DataByte_t * data, uint32_t dataLen, uint8_t seed );
static void UtFlash_HwModel             ( void );
static void UtFlash_OperationCallback   ( flash_PeriphId_t periphId,
                                          flash_OperationType_t operation,
                                          flash_Address_t address,
                                          flash_Size_t size,
                                          flash_Error_t error );
static void UtFlash_ErrorCallback       ( flash_PeriphId_t periphId, flash_Error_t error, flash_Address_t address );
static nvic_RequestState_t UtFlash_NvicSetHandlerStub( nvic_PeriphIrqList_t irqId,
                                                       const nvic_IsrCallback_t irqHandler,
                                                       int callCnt );

/* ========================== LOCAL VARIABLES =============================== */

/** Record of the last error callback call */
static utFlash_ErrorRecord_t utFlash_ErrorRecord;

/** Record of the last end of operation callback call */
static utFlash_OpRecord_t utFlash_OpRecord;

/** Handler of the flash interrupt registered in the NVIC module */
static nvic_IsrCallback_t utFlash_Isr = FLASH_NULL_PTR;

/** Flags the HW model does not clear (flagged again by every read, e.g. the double ECC error of blank OTP words) */
static uint32_t utFlash_ModelKeptFlags = 0u;

/** Flags of the bank 1 the HW model raises for every read of the flash with the bus fault masked (BFHFNMIGN set) */
static uint32_t utFlash_ModelReadFlags = 0u;

/** Count of the sectors used by the tests: the sectors of the bank 1, UT_FLASH_TEST_SECTOR_MAX at most (setUp) */
static uint32_t utFlash_SectorCnt = 0u;

/** Key registers of the banks */
static volatile uint32_t * const utFlash_Keyr[ UT_FLASH_BANK_CNT ] =
{
#if defined(FLASH_ISR_EOPF)
    &FLASH->KEYR,
#else
    &FLASH->KEYR1,
#endif
#if defined(DUAL_BANK)
    &FLASH->KEYR2,
#endif
};

/** Control registers of the banks */
static volatile uint32_t * const utFlash_Cr[ UT_FLASH_BANK_CNT ] =
{
#if defined(FLASH_ISR_EOPF)
    &FLASH->CR,
#else
    &FLASH->CR1,
#endif
#if defined(DUAL_BANK)
    &FLASH->CR2,
#endif
};

/** Status registers (busy flags) of the banks */
static volatile uint32_t * const utFlash_Sr[ UT_FLASH_BANK_CNT ] =
{
#if defined(FLASH_ISR_EOPF)
    &FLASH->SR,
#else
    &FLASH->SR1,
#endif
#if defined(DUAL_BANK)
    &FLASH->SR2,
#endif
};

/** Registers of the operation and ECC flags of the banks */
static volatile uint32_t * const utFlash_Fr[ UT_FLASH_BANK_CNT ] =
{
#if defined(FLASH_ISR_EOPF)
    &FLASH->ISR,
#else
    &FLASH->SR1,
#endif
#if defined(DUAL_BANK)
    &FLASH->SR2,
#endif
};

/** Flag clear registers of the banks */
static volatile uint32_t * const utFlash_Fcr[ UT_FLASH_BANK_CNT ] =
{
#if defined(FLASH_ISR_EOPF)
    &FLASH->ICR,
#else
    &FLASH->CCR1,
#endif
#if defined(DUAL_BANK)
    &FLASH->CCR2,
#endif
};

/** Interrupt enable registers of the banks */
static volatile uint32_t * const utFlash_Ier[ UT_FLASH_BANK_CNT ] =
{
#if defined(FLASH_ISR_EOPF)
    &FLASH->IER,
#else
    &FLASH->CR1,
#endif
#if defined(DUAL_BANK)
    &FLASH->CR2,
#endif
};

/* ============================ TEST FIXTURE ================================ */

void setUp( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Reset() );
    CmsisHost_Reset();
    (void)memset( &utFlash_ErrorRecord, 0, sizeof( utFlash_ErrorRecord ) );
    (void)memset( &utFlash_OpRecord, 0, sizeof( utFlash_OpRecord ) );
    utFlash_Isr            = FLASH_NULL_PTR;
    utFlash_ModelKeptFlags = 0u;
    utFlash_ModelReadFlags = 0u;
    Nvic_Set_PeriphIrq_Handler_Stub( UtFlash_NvicSetHandlerStub );
    TEST_ASSERT_EQUAL_UINT32( 1u, UtFlashMem_Reset() );

    utFlash_SectorCnt = UT_FLASH_BANK_SIZE / UT_FLASH_SECTOR_SIZE;      /* erased size register: default size */

    if ( UT_FLASH_TEST_SECTOR_MAX < utFlash_SectorCnt )
    {
        utFlash_SectorCnt = UT_FLASH_TEST_SECTOR_MAX;
    }
    else
    {
        /* Every sector of a smaller bank is used */
    }
}

void tearDown( void )
{
    (void)RegMem_Set_ModelInactive();
    (void)Flash_Deinit( FLASH_PERIPH_1 );     /* the context of the module is static */
}

/* ============================ MODULE VERSION ============================== */

/**
 * \brief   Flash_Get_ModuleVersion() returns the version of the module.
 *
 * \par Expected results
 * - Version is 1.0.0.
 */
void Ut_Flash_Get_ModuleVersion_ReturnVersion( void )
{
    flash_ModuleVersion_t version = Flash_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( 1u, version.Major );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Minor );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Patch );
}

/* ============================ MEMORY MAP ================================== */

/**
 * \brief   The area list has one user flash area per bank and the OTP area on the lines that have it.
 *
 * \par Expected results
 * - Count of the areas = count of the banks (+ 1 with the OTP area).
 */
void Ut_Flash_Get_AreaCount_Device_BanksAndOtp( void )
{
    flash_AreaId_t areaCount = 0u;
    flash_AreaId_t expected  = UT_FLASH_BANK_CNT;

#if defined(UT_FLASH_HAS_OTP)
    expected++;
#endif

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaCount( FLASH_PERIPH_1, &areaCount ) );
    TEST_ASSERT_EQUAL_UINT8( expected, areaCount );
}

/**
 * \brief   The areas describe the user flash of every bank (the bank 2 at 0x08100000) and the OTP area.
 *
 * \par Expected results
 * - User flash: sector erase unit, flash word program unit, 10000 cycles, erase required, ECC.
 * - OTP area: not erasable, 16-bit program unit, write once, ECC.
 * - An index after the list is refused.
 */
void Ut_Flash_Get_AreaInfo_Device_UserBanksAndOtp( void )
{
    flash_AreaInfo_t area;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaInfo( FLASH_PERIPH_1, 0u, &area ) );
    TEST_ASSERT_EQUAL( FLASH_AREA_USER, area.Type );
    TEST_ASSERT_EQUAL_UINT8( 0u, area.Bank );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_BANK1, area.Address );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_BANK_SIZE, area.Size );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_SECTOR_SIZE, area.EraseSize );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_WORD_SIZE, area.ProgramSize );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_ENDURANCE, area.Endurance );
    TEST_ASSERT_EQUAL_HEX32( FLASH_AREA_ATTR_ERASE_REQUIRED | FLASH_AREA_ATTR_ECC, area.Attributes );

#if defined(DUAL_BANK)
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaInfo( FLASH_PERIPH_1, 1u, &area ) );
    TEST_ASSERT_EQUAL( FLASH_AREA_USER, area.Type );
    TEST_ASSERT_EQUAL_UINT8( 1u, area.Bank );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_BANK2, area.Address );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_BANK_SIZE, area.Size );
#endif

#if defined(UT_FLASH_HAS_OTP)
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaInfo( FLASH_PERIPH_1, UT_FLASH_BANK_CNT, &area ) );
    TEST_ASSERT_EQUAL( FLASH_AREA_OTP, area.Type );
    TEST_ASSERT_EQUAL_UINT8( 0u, area.Bank );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_OTP_ADDR, area.Address );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_OTP_SIZE, area.Size );
    TEST_ASSERT_EQUAL_UINT32( 0u, area.EraseSize );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_OTP_PROGRAM_SIZE, area.ProgramSize );
    TEST_ASSERT_EQUAL_UINT32( 0u, area.Endurance );
    TEST_ASSERT_EQUAL_HEX32( FLASH_AREA_ATTR_ECC | FLASH_AREA_ATTR_WRITE_ONCE, area.Attributes );
#endif

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_AreaInfo( FLASH_PERIPH_1, UT_FLASH_BANK_CNT + 1u, &area ) );
}

/**
 * \brief   The size of a bank is read from the flash size register (a half of it on the lines with two banks).
 *
 * \par Expected results
 * - 512 KB in the register: the last bank has 512 KB / count of the banks, the bank 2 stays at 0x08100000.
 * - STM32H7R / STM32H7S: ignored (constant size).
 */
void Ut_Flash_Get_AreaInfo_FlashSizeRegister_UsedForBankSize( void )
{
#if defined(FLASH_SIZE_DATA_REGISTER)
    flash_AreaInfo_t area;

    UtFlashMem_Set_SizeKb( (uintptr_t)FLASH_SIZE_DATA_REGISTER, UT_FLASH_SIZE_KB );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaInfo( FLASH_PERIPH_1, UT_FLASH_BANK_CNT - 1u, &area ) );
    TEST_ASSERT_EQUAL_UINT32( ( UT_FLASH_SIZE_KB * UT_FLASH_KB ) / UT_FLASH_BANK_CNT, area.Size );

#if defined(DUAL_BANK)
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_BANK2, area.Address );
#endif
#else
    TEST_IGNORE_MESSAGE( "STM32H7R / STM32H7S: the flash size is a constant" );
#endif
}

/**
 * \brief   Flash_Get_AreaCount() validates its parameters.
 *
 * \par Expected results
 * - Invalid controller and FLASH_NULL_PTR pointer are refused.
 */
void Ut_Flash_Get_AreaCount_InvalidParameters_ReturnError( void )
{
    flash_AreaId_t areaCount = 0u;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_AreaCount( FLASH_PERIPH_CNT, &areaCount ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_AreaCount( FLASH_PERIPH_1, FLASH_NULL_PTR ) );
}

/**
 * \brief   Flash_Get_AreaInfo() validates its parameters.
 *
 * \par Expected results
 * - Invalid controller, FLASH_NULL_PTR pointer and an index outside of the list are refused.
 */
void Ut_Flash_Get_AreaInfo_InvalidParameters_ReturnError( void )
{
    flash_AreaInfo_t area;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_AreaInfo( FLASH_PERIPH_CNT, 0u, &area ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_AreaInfo( FLASH_PERIPH_1, 0u, FLASH_NULL_PTR ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_AreaInfo( FLASH_PERIPH_1, UINT8_MAX, &area ) );
}

/* ========================= DEFAULT CONFIGURATION ========================== */

/**
 * \brief   The default configuration is the blocking style without callbacks and without access windows (no
 *          high-cycle data flash on STM32H7).
 *
 * \par Expected results
 * - Every field of the structure is set, no window.
 */
void Ut_Flash_Get_DefaultConfig_Device_BlockingWithoutWindows( void )
{
    flash_Config_t config;

    (void)memset( &config, UT_FLASH_SEED, sizeof( config ) );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( FLASH_PERIPH_1, config.PeriphId );
    TEST_ASSERT_EQUAL( FLASH_STYLE_BLOCKING, config.OperationStyle );
    TEST_ASSERT_EQUAL_UINT8( 0u, config.IrqPrio );
    TEST_ASSERT_EQUAL_UINT8( 0u, config.WindowCount );
    TEST_ASSERT_EQUAL_HEX32( 0u, config.Windows[ 0 ].Address );
    TEST_ASSERT_EQUAL_UINT32( 0u, config.Windows[ FLASH_WINDOW_MAX - 1u ].Size );
    TEST_ASSERT_NULL( config.OperationCallback );
    TEST_ASSERT_NULL( config.ErrorCallback );
}

/**
 * \brief   Flash_Get_DefaultConfig() refuses a FLASH_NULL_PTR pointer.
 *
 * \par Expected results
 * - Error.
 */
void Ut_Flash_Get_DefaultConfig_NullPointer_ReturnError( void )
{
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_DefaultConfig( FLASH_NULL_PTR ) );
}

/* ========================= INITIALIZATION ================================= */

/**
 * \brief   Flash_Init() locks the control register of every bank and clears its operation flags; the RCC
 *          module is not used (the flash interface clock of STM32H7 has no enable bit).
 *
 * \par Expected results
 * - LOCK set and the clear register written with the operation flags in every bank, the module is active.
 */
void Ut_Flash_Init_DefaultConfig_LocksAndClearsFlagsOfEveryBank( void )
{
    flash_Config_t    config;
    flash_FlagState_t state = FLASH_FLAG_INACTIVE;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Init( &config ) );

    for ( uint32_t bankId = 0u; bankId < UT_FLASH_BANK_CNT; bankId++ )
    {
        TEST_ASSERT_BITS_HIGH( FLASH_CR_LOCK, *utFlash_Cr[ bankId ] );
        TEST_ASSERT_EQUAL_HEX32( UT_FLASH_OPERATION_FLAGS, *utFlash_Fcr[ bankId ] );
    }

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_PeriphState( FLASH_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_ACTIVE, state );
}

/**
 * \brief   Flash_Init() refuses an invalid configuration before any register is touched.
 *
 * \par Expected results
 * - FLASH_NULL_PTR pointer, invalid controller, style and count of the windows are refused, the module stays inactive.
 */
void Ut_Flash_Init_InvalidConfig_ReturnError( void )
{
    flash_Config_t    config;
    flash_FlagState_t state = FLASH_FLAG_ACTIVE;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( FLASH_NULL_PTR ) );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );
    config.PeriphId = FLASH_PERIPH_CNT;
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );
    config.OperationStyle = (flash_OperationStyle_t)( FLASH_STYLE_INTERRUPT + 1u );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );
    config.WindowCount = FLASH_WINDOW_MAX + 1u;
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_PeriphState( FLASH_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_INACTIVE, state );
    TEST_ASSERT_EQUAL_HEX32( 0u, *utFlash_Cr[ 0 ] );
}

/**
 * \brief   Flash_Init() refuses a second initialization.
 *
 * \par Expected results
 * - Error.
 */
void Ut_Flash_Init_AlreadyInitialized_ReturnError( void )
{
    flash_Config_t config;

    UtFlash_Init();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );
}

/**
 * \brief   The programming parallelism (PSIZE) set before is not changed by the initialization and the erase.
 *
 * \par Expected results
 * - PSIZE keeps its value; lines without PSIZE: ignored.
 */
void Ut_Flash_Init_ProgrammingParallelism_NotChanged( void )
{
#if defined(FLASH_CR_PSIZE)
    *utFlash_Cr[ 0 ] = FLASH_CR_PSIZE_0;

    UtFlash_Init_Window( UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE );
    UtFlash_Unlock();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_CR_PSIZE_0, *utFlash_Cr[ 0 ] & FLASH_CR_PSIZE );
#else
    TEST_IGNORE_MESSAGE( "No programming parallelism (PSIZE) on this line" );
#endif
}

/**
 * \brief   Flash_Deinit() locks the control register of every bank and deactivates the module.
 *
 * \par Expected results
 * - LOCK set in every bank, the module is inactive.
 */
void Ut_Flash_Deinit_Initialized_LocksAndDeactivates( void )
{
    flash_FlagState_t state = FLASH_FLAG_ACTIVE;

    UtFlash_Init();
    UtFlash_Unlock();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Deinit( FLASH_PERIPH_1 ) );

    for ( uint32_t bankId = 0u; bankId < UT_FLASH_BANK_CNT; bankId++ )
    {
        TEST_ASSERT_BITS_HIGH( FLASH_CR_LOCK, *utFlash_Cr[ bankId ] );
    }

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_PeriphState( FLASH_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_INACTIVE, state );
}

/**
 * \brief   Flash_Deinit() refuses an invalid controller and a module that is not initialized.
 *
 * \par Expected results
 * - Error.
 */
void Ut_Flash_Deinit_InvalidOrNotInitialized_ReturnError( void )
{
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Deinit( FLASH_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Deinit( FLASH_PERIPH_CNT ) );
}

/**
 * \brief   Flash_Get_PeriphState() validates its parameters.
 *
 * \par Expected results
 * - Invalid controller and FLASH_NULL_PTR pointer are refused.
 */
void Ut_Flash_Get_PeriphState_InvalidParameters_ReturnError( void )
{
    flash_FlagState_t state;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_PeriphState( FLASH_PERIPH_CNT, &state ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_PeriphState( FLASH_PERIPH_1, FLASH_NULL_PTR ) );
}

/* ============================ READ AND BLANK CHECK ======================== */

/**
 * \brief   Flash_Get_Data() copies an unaligned range of the user flash.
 *
 * \par Expected results
 * - The buffer holds the content of the memory.
 */
void Ut_Flash_Get_Data_UserFlash_CopiesBytes( void )
{
    flash_DataByte_t data[ 8 ];
    flash_DataByte_t readBack[ 8 ];
    flash_Address_t  address = UT_FLASH_LAST_SECTOR + UT_FLASH_OFFSET;

    UtFlash_Fill( data, sizeof( data ), UT_FLASH_SEED );
    (void)memcpy( (void *)(uintptr_t)address, data, sizeof( data ) );
    UtFlash_Init();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_Data( FLASH_PERIPH_1, address, readBack, sizeof( readBack ) ) );
    TEST_ASSERT_EQUAL_UINT8_ARRAY( data, readBack, sizeof( data ) );
}

/**
 * \brief   The bus fault of an uncorrectable ECC error is masked for the read of every byte (FAULTMASK and
 *          BFHFNMIGN of SCB_CCR) and the previous state is restored.
 *
 * \par Expected results
 * - Two instruction barriers per byte (mask and restore).
 * - FAULTMASK and BFHFNMIGN are clear after the read, or stay set when the application set them before.
 */
void Ut_Flash_Get_Data_EccFault_MaskedForEveryReadAndRestored( void )
{
    flash_DataByte_t readBack[ 4 ];

    UtFlash_Init();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Get_Data( FLASH_PERIPH_1, UT_FLASH_BANK1, readBack, sizeof( readBack ) ) );
    TEST_ASSERT_EQUAL_UINT32( 2u * sizeof( readBack ), CmsisHost_Get_InstrCnt( CMSISHOST_INSTR_ISB ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, __get_FAULTMASK() );
    TEST_ASSERT_BITS_LOW( SCB_CCR_BFHFNMIGN_Msk, SCB->CCR );

    __set_FAULTMASK( 1u );
    SCB->CCR |= SCB_CCR_BFHFNMIGN_Msk;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Get_Data( FLASH_PERIPH_1, UT_FLASH_BANK1, readBack, sizeof( readBack ) ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, __get_FAULTMASK() );
    TEST_ASSERT_BITS_HIGH( SCB_CCR_BFHFNMIGN_Msk, SCB->CCR );

    __set_FAULTMASK( 0u );
}

/**
 * \brief   Flash_Get_Data() validates its parameters and the range.
 *
 * \par Expected results
 * - Not initialized, invalid controller, FLASH_NULL_PTR buffer, size 0 and a range outside of one area are refused.
 */
void Ut_Flash_Get_Data_InvalidParameters_ReturnError( void )
{
    flash_DataByte_t readBack[ 4 ];
    flash_Address_t  lastAddr = UT_FLASH_BANK1 + UT_FLASH_BANK_SIZE - UT_FLASH_OTP_PROGRAM_SIZE;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Get_Data( FLASH_PERIPH_1, UT_FLASH_BANK1, readBack, sizeof( readBack ) ) );

    UtFlash_Init();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Get_Data( FLASH_PERIPH_CNT, UT_FLASH_BANK1, readBack, sizeof( readBack ) ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Get_Data( FLASH_PERIPH_1, UT_FLASH_BANK1, FLASH_NULL_PTR, sizeof( readBack ) ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_Data( FLASH_PERIPH_1, UT_FLASH_BANK1, readBack, 0u ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Get_Data( FLASH_PERIPH_1, UT_FLASH_BANK1 - 1u, readBack, sizeof( readBack ) ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_Data( FLASH_PERIPH_1, lastAddr, readBack, sizeof( readBack ) ) );
}

/**
 * \brief   An uncorrectable ECC error flagged by the read fails Flash_Get_Data() and is latched.
 *
 * \par Expected results
 * - Error, the ECC state holds the detected error.
 */
void Ut_Flash_Get_Data_UncorrectableError_ReturnErrorLatched( void )
{
    flash_DataByte_t readBack[ 4 ];
    flash_EccState_t eccState;

    UtFlash_Init();
    *utFlash_Fr[ 0 ] = UT_FLASH_DBECC;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Get_Data( FLASH_PERIPH_1, UT_FLASH_BANK1, readBack, sizeof( readBack ) ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );
    TEST_ASSERT_BITS_HIGH( FLASH_ERR_ECC_DETECTED, eccState.Error );
}

/**
 * \brief   A corrected ECC error does not fail Flash_Get_Data(), it is latched.
 *
 * \par Expected results
 * - OK, the ECC state holds the corrected error only.
 */
void Ut_Flash_Get_Data_CorrectedError_ReadSucceedsErrorLatched( void )
{
    flash_DataByte_t readBack[ 4 ];
    flash_EccState_t eccState;

    UtFlash_Init();
    *utFlash_Fr[ 0 ] = UT_FLASH_SNECC;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Get_Data( FLASH_PERIPH_1, UT_FLASH_BANK1, readBack, sizeof( readBack ) ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_ECC_CORRECTED, eccState.Error );
}

/**
 * \brief   The blank check of the user flash compares every byte of the range with the erased value.
 *
 * \par Expected results
 * - Erased range: blank; one programmed byte in the range: not blank; the range without it: blank.
 */
void Ut_Flash_Get_BlankState_ErasedAndWritten_ReportsBlank( void )
{
    flash_FlagState_t blankState = FLASH_FLAG_INACTIVE;
    flash_Size_t      size       = 4u * UT_FLASH_WORD_SIZE;

    UtFlash_Init();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Get_BlankState( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, size, &blankState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_ACTIVE, blankState );

    UT_FLASH_BYTE( UT_FLASH_LAST_SECTOR + size - 1u ) = UT_FLASH_PROGRAMMED;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Get_BlankState( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, size, &blankState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_INACTIVE, blankState );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Get_BlankState( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, size - 1u, &blankState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_ACTIVE, blankState );
}

/**
 * \brief   Flash_Get_BlankState() validates its parameters and the range.
 *
 * \par Expected results
 * - Not initialized, invalid controller, FLASH_NULL_PTR pointer, size 0 and a range outside of the areas are refused.
 */
void Ut_Flash_Get_BlankState_InvalidParameters_ReturnError( void )
{
    flash_FlagState_t blankState;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Get_BlankState( FLASH_PERIPH_1, UT_FLASH_BANK1, UT_FLASH_WORD_SIZE, &blankState ) );

    UtFlash_Init();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Get_BlankState( FLASH_PERIPH_CNT, UT_FLASH_BANK1, UT_FLASH_WORD_SIZE, &blankState ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Get_BlankState( FLASH_PERIPH_1, UT_FLASH_BANK1, UT_FLASH_WORD_SIZE, FLASH_NULL_PTR ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_BlankState( FLASH_PERIPH_1, UT_FLASH_BANK1, 0u, &blankState ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Get_BlankState( FLASH_PERIPH_1, UT_FLASH_NO_AREA, UT_FLASH_WORD_SIZE, &blankState ) );
}

/**
 * \brief   A range of the user flash read with an uncorrectable ECC error is not blank and is not written.
 *
 * \par Expected results
 * - Not blank, the error latched with the address of the flash word read; the write is refused with
 *   FLASH_ERR_NOT_ERASED.
 */
void Ut_Flash_Get_BlankState_UncorrectableEcc_NotBlankAndWriteRefused( void )
{
    flash_FlagState_t blankState = FLASH_FLAG_ACTIVE;
    flash_DataByte_t  data[ 32 ];
    flash_Error_t     error = FLASH_ERR_NONE;
    flash_EccState_t  eccState;

    UtFlash_Fill( data, UT_FLASH_WORD_SIZE, UT_FLASH_SEED );
    utFlash_ModelReadFlags = UT_FLASH_DBECC;
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtFlash_HwModel ) );
    UtFlash_Init();
    UtFlash_Unlock();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Get_BlankState( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, UT_FLASH_WORD_SIZE, &blankState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_INACTIVE, blankState );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );
    TEST_ASSERT_BITS_HIGH( FLASH_ERR_ECC_DETECTED, eccState.Error );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_LAST_SECTOR, eccState.Address );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_WriteStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, data, UT_FLASH_WORD_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationError( FLASH_PERIPH_1, &error ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_NOT_ERASED, error );
}

/* ================================== ERASE ================================= */

/**
 * \brief   The erase of a sector of the bank 1 selects the sector in the control register of the bank 1.
 *
 * \par Expected results
 * - The last test sector selected, START set, SER and PG cleared at the end, LOCK set, the operation is idle
 *   without error.
 */
void Ut_Flash_Set_EraseStart_SectorOfBank1_SelectsSectorAndLocks( void )
{
    flash_OperationState_t state = FLASH_STATE_BUSY;
    flash_Error_t          error = FLASH_ERR_TIMEOUT;

    UtFlash_Init();
    UtFlash_Unlock();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE ) );

    TEST_ASSERT_EQUAL_UINT32( utFlash_SectorCnt - 1u, UT_FLASH_SELECTED( 0u ) );
    TEST_ASSERT_BITS_HIGH( FLASH_CR_START | FLASH_CR_LOCK, *utFlash_Cr[ 0 ] );
    TEST_ASSERT_BITS_LOW( FLASH_CR_SER | FLASH_CR_PG, *utFlash_Cr[ 0 ] );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationState( FLASH_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( FLASH_STATE_IDLE, state );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationError( FLASH_PERIPH_1, &error ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_NONE, error );
}

/**
 * \brief   The erase of a sector of the bank 2 uses the control register of the bank 2 (sector number in the bank).
 *
 * \par Expected results
 * - Sector 2 selected in FLASH_CR2, the bank 1 untouched; one bank: ignored.
 */
void Ut_Flash_Set_EraseStart_SectorOfBank2_ControlRegisterOfBank2( void )
{
#if defined(DUAL_BANK)
    flash_Address_t address = UT_FLASH_BANK2 + ( 2u * UT_FLASH_SECTOR_SIZE );

    UtFlash_Init();
    UtFlash_Unlock();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EraseStart( FLASH_PERIPH_1, address, UT_FLASH_SECTOR_SIZE ) );

    TEST_ASSERT_EQUAL_UINT32( 2u, UT_FLASH_SELECTED( 1u ) );
    TEST_ASSERT_BITS_HIGH( FLASH_CR_START | FLASH_CR_LOCK, *utFlash_Cr[ 1 ] );
    TEST_ASSERT_BITS_LOW( FLASH_CR_SER, *utFlash_Cr[ 1 ] );
    TEST_ASSERT_BITS_LOW( FLASH_CR_START | UT_FLASH_SECTOR_MSK, *utFlash_Cr[ 0 ] );
#else
    TEST_IGNORE_MESSAGE( "One bank on this line" );
#endif
}

/**
 * \brief   The erase of more sectors (every test sector) erases them one by one.
 *
 * \par Expected results
 * - The last sector of the range is selected at the end, LOCK set.
 */
void Ut_Flash_Set_EraseStart_MoreSectors_LastSectorSelected( void )
{
    UtFlash_Init();
    UtFlash_Unlock();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_SECTOR( 0u ), UT_FLASH_TEST_SIZE ) );
    TEST_ASSERT_EQUAL_UINT32( utFlash_SectorCnt - 1u, UT_FLASH_SELECTED( 0u ) );
    TEST_ASSERT_BITS_HIGH( FLASH_CR_LOCK, *utFlash_Cr[ 0 ] );
}

/**
 * \brief   A control register that stays locked after the key sequence fails the erase with a protection error.
 *
 * \par Expected results
 * - The keys are written, the erase is not started, FLASH_ERR_PROTECTION.
 */
void Ut_Flash_Set_EraseStart_LockedControlRegister_KeysWrittenProtectionError( void )
{
    flash_Error_t error = FLASH_ERR_NONE;

    UtFlash_Init();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_KEY2, *utFlash_Keyr[ 0 ] );
    TEST_ASSERT_BITS_LOW( FLASH_CR_START | FLASH_CR_SER, *utFlash_Cr[ 0 ] );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationError( FLASH_PERIPH_1, &error ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_PROTECTION, error );
}

/**
 * \brief   The key sequence is written only when the control register is locked (a second sequence would lock it
 *          until the reset, RM0433 Rev 9 4.5.1).
 *
 * \par Expected results
 * - Locked: unlocked by the keys (HW model); unlocked already: no key written.
 */
void Ut_Flash_Set_EraseStart_KeySequence_UnlocksOnlyWhenLocked( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtFlash_HwModel ) );
    UtFlash_Init();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_SECTOR( 0u ), UT_FLASH_SECTOR_SIZE ) );
    TEST_ASSERT_BITS_HIGH( FLASH_CR_LOCK, *utFlash_Cr[ 0 ] );

    *utFlash_Cr[ 0 ]   &= ~FLASH_CR_LOCK;
    *utFlash_Keyr[ 0 ]  = UT_FLASH_KEY1;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_KEY1, *utFlash_Keyr[ 0 ] );
    TEST_ASSERT_EQUAL_UINT32( utFlash_SectorCnt - 1u, UT_FLASH_SELECTED( 0u ) );
}

/**
 * \brief   An invalid erase request is refused before any register is touched.
 *
 * \par Expected results
 * - Not initialized, invalid controller, size 0, address / size not aligned to the sector, range outside of the
 *   areas or over the end of the bank are refused; no key and no control bit written.
 */
void Ut_Flash_Set_EraseStart_InvalidRequest_ReturnErrorRegistersUntouched( void )
{
    flash_Address_t lastSector = UT_FLASH_BANK1 + UT_FLASH_BANK_SIZE - UT_FLASH_SECTOR_SIZE;
    flash_Address_t misaligned = UT_FLASH_LAST_SECTOR + UT_FLASH_WORD_SIZE;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE ) );

    UtFlash_Init();
    UtFlash_Unlock();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_EraseStart( FLASH_PERIPH_CNT, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, 0u ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_EraseStart( FLASH_PERIPH_1, misaligned, UT_FLASH_SECTOR_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE / 2u ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_NO_AREA, UT_FLASH_SECTOR_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, lastSector, 2u * UT_FLASH_SECTOR_SIZE ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, *utFlash_Cr[ 0 ] );
    TEST_ASSERT_EQUAL_HEX32( 0u, *utFlash_Keyr[ 0 ] );
}

/**
 * \brief   A write protection error flag of the bank fails the operation and is cleared.
 *
 * \par Expected results
 * - The operation failed with FLASH_ERR_PROTECTION, the clear register written with the flag, LOCK set.
 */
void Ut_Flash_Set_EraseStart_WriteProtectionFlag_FailedWithProtectionError( void )
{
    flash_OperationState_t state = FLASH_STATE_IDLE;
    flash_Error_t          error = FLASH_ERR_NONE;

    UtFlash_Init();
    UtFlash_Unlock();
    *utFlash_Fr[ 0 ] = UT_FLASH_WRPERR;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationState( FLASH_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( FLASH_STATE_FAILED, state );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationError( FLASH_PERIPH_1, &error ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_PROTECTION, error );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_WRPERR, *utFlash_Fcr[ 0 ] );
    TEST_ASSERT_BITS_HIGH( FLASH_CR_LOCK, *utFlash_Cr[ 0 ] );
}

/**
 * \brief   The programming sequence, strobe and inconsistency error flags are decoded as a sequence error.
 *
 * \par Expected results
 * - FLASH_ERR_SEQUENCE.
 */
void Ut_Flash_Set_EraseStart_StrobeAndInconsistencyFlags_SequenceError( void )
{
    flash_Error_t error = FLASH_ERR_NONE;

    UtFlash_Init();
    UtFlash_Unlock();
    *utFlash_Fr[ 0 ] = UT_FLASH_STRBERR | UT_FLASH_INCERR | UT_FLASH_PGSERR | UT_FLASH_EOP;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationError( FLASH_PERIPH_1, &error ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_SEQUENCE, error );
}

/**
 * \brief   The write / erase error flag (OPERR) is decoded as an operation error.
 *
 * \par Expected results
 * - FLASH_ERR_OPERATION; lines without OPERR: ignored.
 */
void Ut_Flash_Set_EraseStart_OperationErrorFlag_OperationError( void )
{
#if defined(FLASH_SR_OPERR)
    flash_Error_t error = FLASH_ERR_NONE;

    UtFlash_Init();
    UtFlash_Unlock();
    *utFlash_Fr[ 0 ] = FLASH_SR_OPERR;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationError( FLASH_PERIPH_1, &error ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_OPERATION, error );
#else
    TEST_IGNORE_MESSAGE( "No write / erase error flag (OPERR) on this line" );
#endif
}

/**
 * \brief   A bank that stays busy ends the operation with a timeout.
 *
 * \par Expected results
 * - FLASH_ERR_TIMEOUT, the erase is not started, LOCK set.
 */
void Ut_Flash_Set_EraseStart_BusyForever_TimeoutAndLocked( void )
{
    flash_Error_t error = FLASH_ERR_NONE;

    UtFlash_Init();
    UtFlash_Unlock();
    *utFlash_Sr[ 0 ] = UT_FLASH_BSY;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationError( FLASH_PERIPH_1, &error ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_TIMEOUT, error );
    TEST_ASSERT_BITS_HIGH( FLASH_CR_LOCK, *utFlash_Cr[ 0 ] );
    TEST_ASSERT_BITS_LOW( FLASH_CR_START, *utFlash_Cr[ 0 ] );
}

/* ================================== WRITE ================================= */

/**
 * \brief   A write of two flash words programs the memory with the interrupts enabled again at the end.
 *
 * \par Expected results
 * - The memory holds the data, the next byte is erased, PG cleared, LOCK set, idle, PRIMASK clear.
 */
void Ut_Flash_Set_WriteStart_FlashWords_ProgramsMemoryAndLocks( void )
{
    flash_DataByte_t       data[ 64 ];
    flash_OperationState_t state = FLASH_STATE_BUSY;
    flash_Size_t           size  = 2u * UT_FLASH_WORD_SIZE;

    UtFlash_Fill( data, size, UT_FLASH_SEED );
    UtFlash_Init();
    UtFlash_Unlock();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_WriteStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, data, size ) );

    TEST_ASSERT_EQUAL_UINT8_ARRAY( data, UT_FLASH_PTR( UT_FLASH_LAST_SECTOR ), size );
    TEST_ASSERT_EQUAL_HEX8( UT_FLASH_ERASED, UT_FLASH_BYTE( UT_FLASH_LAST_SECTOR + size ) );
    TEST_ASSERT_BITS_LOW( FLASH_CR_PG, *utFlash_Cr[ 0 ] );
    TEST_ASSERT_BITS_HIGH( FLASH_CR_LOCK, *utFlash_Cr[ 0 ] );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationState( FLASH_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( FLASH_STATE_IDLE, state );
    TEST_ASSERT_EQUAL_UINT32( 0u, __get_PRIMASK() );
}

/**
 * \brief   A write to the bank 2 uses the control and status registers of the bank 2 only.
 *
 * \par Expected results
 * - An error flag of the bank 1 does not matter, the memory holds the data, FLASH_CR2 locked; one bank: ignored.
 */
void Ut_Flash_Set_WriteStart_FlashWordOfBank2_ControlRegisterOfBank2( void )
{
#if defined(DUAL_BANK)
    flash_DataByte_t data[ 32 ];
    flash_Address_t  address = UT_FLASH_BANK2 + UT_FLASH_WORD_SIZE;

    UtFlash_Fill( data, UT_FLASH_WORD_SIZE, UT_FLASH_SEED );
    UtFlash_Init();
    UtFlash_Unlock();
    *utFlash_Fr[ 0 ] = UT_FLASH_WRPERR;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_WriteStart( FLASH_PERIPH_1, address, data, UT_FLASH_WORD_SIZE ) );
    TEST_ASSERT_EQUAL_UINT8_ARRAY( data, UT_FLASH_PTR( address ), UT_FLASH_WORD_SIZE );
    TEST_ASSERT_BITS_HIGH( FLASH_CR_LOCK, *utFlash_Cr[ 1 ] );
    TEST_ASSERT_BITS_LOW( FLASH_CR_PG, *utFlash_Cr[ 1 ] | *utFlash_Cr[ 0 ] );
#else
    TEST_IGNORE_MESSAGE( "One bank on this line" );
#endif
}

/**
 * \brief   The words of the flash word are assembled from an unaligned source buffer (little endian).
 *
 * \par Expected results
 * - The first word of the memory = the first four bytes of the source.
 */
void Ut_Flash_Set_WriteStart_UnalignedSource_WordsAssembledLittleEndian( void )
{
    flash_DataByte_t buffer[ 32 + 1 ];
    flash_Address_t  address = UT_FLASH_LAST_SECTOR;
    uint32_t         expected;

    UtFlash_Fill( buffer, sizeof( buffer ), UT_FLASH_SEED );
    UtFlash_Init();
    UtFlash_Unlock();

    expected = (uint32_t)buffer[ 1 ]
             | ( (uint32_t)buffer[ 2 ] << 8u )
             | ( (uint32_t)buffer[ 3 ] << 16u )
             | ( (uint32_t)buffer[ 4 ] << 24u );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Set_WriteStart( FLASH_PERIPH_1, address, &buffer[ 1 ], UT_FLASH_WORD_SIZE ) );
    TEST_ASSERT_EQUAL_HEX32( expected, *(const volatile uint32_t *)(uintptr_t)address );
}

/**
 * \brief   A destination that is not erased is refused before any register is touched.
 *
 * \par Expected results
 * - FLASH_ERR_NOT_ERASED, the memory unchanged, PG not set, no key written.
 */
void Ut_Flash_Set_WriteStart_DestinationNotErased_RefusedMemoryAndRegistersUntouched( void )
{
    flash_DataByte_t data[ 32 ];
    flash_Error_t    error = FLASH_ERR_NONE;

    UtFlash_Fill( data, UT_FLASH_WORD_SIZE, UT_FLASH_SEED );
    UtFlash_Init();
    UtFlash_Unlock();
    UT_FLASH_BYTE( UT_FLASH_LAST_SECTOR + UT_FLASH_WORD_SIZE - 1u ) = UT_FLASH_PROGRAMMED;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_WriteStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, data, UT_FLASH_WORD_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationError( FLASH_PERIPH_1, &error ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_NOT_ERASED, error );
    TEST_ASSERT_EQUAL_HEX8( UT_FLASH_ERASED, UT_FLASH_BYTE( UT_FLASH_LAST_SECTOR ) );
    TEST_ASSERT_BITS_LOW( FLASH_CR_PG, *utFlash_Cr[ 0 ] );
    TEST_ASSERT_EQUAL_HEX32( 0u, *utFlash_Keyr[ 0 ] );
}

/**
 * \brief   An invalid write request is refused.
 *
 * \par Expected results
 * - Address / size not aligned to the flash word, FLASH_NULL_PTR data, invalid controller and a range outside of the
 *   areas are refused, the memory unchanged.
 */
void Ut_Flash_Set_WriteStart_InvalidRequest_ReturnError( void )
{
    flash_DataByte_t data[ 32 ];
    flash_Address_t  address    = UT_FLASH_LAST_SECTOR;
    flash_Address_t  misaligned = address + ( UT_FLASH_WORD_SIZE / 2u );

    UtFlash_Fill( data, sizeof( data ), UT_FLASH_SEED );
    UtFlash_Init();
    UtFlash_Unlock();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_WriteStart( FLASH_PERIPH_1, misaligned, data, UT_FLASH_WORD_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_WriteStart( FLASH_PERIPH_1, address, data, UT_FLASH_WORD_SIZE / 2u ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_WriteStart( FLASH_PERIPH_1, address, FLASH_NULL_PTR, UT_FLASH_WORD_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_WriteStart( FLASH_PERIPH_CNT, address, data, UT_FLASH_WORD_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_WriteStart( FLASH_PERIPH_1, UT_FLASH_NO_AREA, data, UT_FLASH_WORD_SIZE ) );
    TEST_ASSERT_EQUAL_HEX8( UT_FLASH_ERASED, UT_FLASH_BYTE( address ) );
}

/* ============================ ACCESS WINDOWS ============================== */

/**
 * \brief   An access window that is not aligned to the sector or does not lie in one area fails the initialization.
 *
 * \par Expected results
 * - Every invalid window is refused, the module stays inactive.
 */
void Ut_Flash_Init_InvalidWindow_ReturnErrorNotInitialized( void )
{
    flash_Config_t    config;
    flash_FlagState_t state = FLASH_FLAG_ACTIVE;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );
    config.WindowCount = 1u;

    config.Windows[ 0 ].Address = UT_FLASH_LAST_SECTOR + UT_FLASH_WORD_SIZE;
    config.Windows[ 0 ].Size    = UT_FLASH_SECTOR_SIZE;
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );

    config.Windows[ 0 ].Address = UT_FLASH_LAST_SECTOR;
    config.Windows[ 0 ].Size    = UT_FLASH_SECTOR_SIZE + UT_FLASH_WORD_SIZE;
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );

    config.Windows[ 0 ].Address = UT_FLASH_NO_AREA;
    config.Windows[ 0 ].Size    = UT_FLASH_SECTOR_SIZE;
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );

    config.Windows[ 0 ].Address = UT_FLASH_BANK1 + UT_FLASH_BANK_SIZE - UT_FLASH_SECTOR_SIZE;
    config.Windows[ 0 ].Size    = 2u * UT_FLASH_SECTOR_SIZE;
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_PeriphState( FLASH_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_INACTIVE, state );
}

/**
 * \brief   An erase outside of the access window fails with a protection error before any register is touched.
 *
 * \par Expected results
 * - Window = the sector before the last test sector: outside (the last test sector) and partly outside:
 *   FLASH_ERR_PROTECTION, no erase started; inside: erased. One sector in the bank: ignored.
 */
void Ut_Flash_Set_EraseStart_OutsideWindow_ProtectionRegistersUntouched( void )
{
    flash_Error_t   error  = FLASH_ERR_NONE;
    flash_Address_t window = UT_FLASH_LAST_SECTOR - UT_FLASH_SECTOR_SIZE;

    if ( UT_FLASH_WINDOW_TEST_SECTORS > utFlash_SectorCnt )
    {
        TEST_IGNORE_MESSAGE( "One sector in the bank: no sector outside of the access window" );
    }
    else
    {
        /* A sector outside of the window exists */
    }

    UtFlash_Init_Window( window, UT_FLASH_SECTOR_SIZE );
    UtFlash_Unlock();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_EraseStart( FLASH_PERIPH_1,
                                             window,
                                             UT_FLASH_WINDOW_TEST_SECTORS * UT_FLASH_SECTOR_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationError( FLASH_PERIPH_1, &error ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_PROTECTION, error );
    TEST_ASSERT_BITS_LOW( FLASH_CR_START | FLASH_CR_SER, *utFlash_Cr[ 0 ] );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EraseStart( FLASH_PERIPH_1, window, UT_FLASH_SECTOR_SIZE ) );
    TEST_ASSERT_EQUAL_UINT32( utFlash_SectorCnt - UT_FLASH_WINDOW_TEST_SECTORS, UT_FLASH_SELECTED( 0u ) );
}

/**
 * \brief   Without an access window (the default configuration of STM32H7) every erase is refused.
 *
 * \par Expected results
 * - Error, no erase started.
 */
void Ut_Flash_Set_EraseStart_NoWindow_EverythingRefused( void )
{
    flash_Config_t config;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Init( &config ) );
    UtFlash_Unlock();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE ) );
    TEST_ASSERT_BITS_LOW( FLASH_CR_START | FLASH_CR_SER, *utFlash_Cr[ 0 ] );
}

/**
 * \brief   A write outside of the access window fails with a protection error, the memory is not changed.
 *
 * \par Expected results
 * - Window = the sector before the last test sector: outside (the last test sector): FLASH_ERR_PROTECTION, the
 *   memory erased; the last flash word of the window: written. One sector in the bank: ignored.
 */
void Ut_Flash_Set_WriteStart_OutsideWindow_ProtectionMemoryUntouched( void )
{
    flash_DataByte_t data[ 32 ];
    flash_Error_t    error    = FLASH_ERR_NONE;
    flash_Address_t  lastWord = UT_FLASH_LAST_SECTOR - UT_FLASH_WORD_SIZE;

    if ( UT_FLASH_WINDOW_TEST_SECTORS > utFlash_SectorCnt )
    {
        TEST_IGNORE_MESSAGE( "One sector in the bank: no sector outside of the access window" );
    }
    else
    {
        /* A sector outside of the window exists */
    }

    UtFlash_Fill( data, UT_FLASH_WORD_SIZE, UT_FLASH_SEED );
    UtFlash_Init_Window( UT_FLASH_LAST_SECTOR - UT_FLASH_SECTOR_SIZE, UT_FLASH_SECTOR_SIZE );
    UtFlash_Unlock();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_WriteStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, data, UT_FLASH_WORD_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationError( FLASH_PERIPH_1, &error ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_PROTECTION, error );
    TEST_ASSERT_EQUAL_HEX8( UT_FLASH_ERASED, UT_FLASH_BYTE( UT_FLASH_LAST_SECTOR ) );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_WriteStart( FLASH_PERIPH_1, lastWord, data, UT_FLASH_WORD_SIZE ) );
}

/* ========================= POLLING AND INTERRUPT STYLE ===================== */

/**
 * \brief   An erase in the polling style is served by Flash_Task(), one sector per call.
 *
 * \par Expected results
 * - The sectors are selected one by one, the control register unlocked while the operation runs, the operation
 *   callback once at the end, LOCK set, idle; a further call does nothing.
 */
void Ut_Flash_Set_EraseStart_Polling_ServedByTaskOneUnitPerCall( void )
{
    flash_OperationState_t state = FLASH_STATE_IDLE;

    UtFlash_Init_Style( FLASH_STYLE_POLLING, UT_FLASH_SECTOR( 0u ), UT_FLASH_TEST_SIZE );
    UtFlash_Unlock();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_SECTOR( 0u ), UT_FLASH_TEST_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationState( FLASH_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( FLASH_STATE_BUSY, state );
    TEST_ASSERT_EQUAL_UINT32( 0u, UT_FLASH_SELECTED( 0u ) );
    TEST_ASSERT_BITS_LOW( FLASH_CR_LOCK, *utFlash_Cr[ 0 ] );

    for ( uint32_t sectorId = 1u; sectorId < utFlash_SectorCnt; sectorId++ )
    {
        Flash_Task();
        TEST_ASSERT_EQUAL_UINT32( sectorId, UT_FLASH_SELECTED( 0u ) );
    }

    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_OpRecord.CallCnt );

    Flash_Task();

    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_OpRecord.CallCnt );
    TEST_ASSERT_EQUAL( FLASH_PERIPH_1, utFlash_OpRecord.PeriphId );
    TEST_ASSERT_EQUAL( FLASH_OPERATION_ERASE, utFlash_OpRecord.Operation );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_SECTOR( 0u ), utFlash_OpRecord.Address );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_TEST_SIZE, utFlash_OpRecord.Size );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_NONE, utFlash_OpRecord.Error );
    TEST_ASSERT_BITS_HIGH( FLASH_CR_LOCK, *utFlash_Cr[ 0 ] );
    TEST_ASSERT_BITS_LOW( FLASH_CR_SER, *utFlash_Cr[ 0 ] );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationState( FLASH_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( FLASH_STATE_IDLE, state );

    Flash_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_OpRecord.CallCnt );
}

/**
 * \brief   A queued operation (QW flag) is not moved by Flash_Task().
 *
 * \par Expected results
 * - No progress while QW is set (the first sector selected, no callback), after it is cleared the operation ends
 *   after one call per sector.
 */
void Ut_Flash_Set_EraseStart_Polling_ControllerBusy_NoProgressUntilReady( void )
{
    UtFlash_Init_Style( FLASH_STYLE_POLLING, UT_FLASH_SECTOR( 0u ), UT_FLASH_TEST_SIZE );
    UtFlash_Unlock();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_SECTOR( 0u ), UT_FLASH_TEST_SIZE ) );

    *utFlash_Sr[ 0 ] = FLASH_SR_QW;
    Flash_Task();
    Flash_Task();
    TEST_ASSERT_EQUAL_UINT32( 0u, UT_FLASH_SELECTED( 0u ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_OpRecord.CallCnt );

    *utFlash_Sr[ 0 ] = 0u;

    for ( uint32_t sectorId = 0u; sectorId < utFlash_SectorCnt; sectorId++ )
    {
        Flash_Task();
    }

    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_OpRecord.CallCnt );
}

/**
 * \brief   A write in the polling style programs one flash word per call of Flash_Task().
 *
 * \par Expected results
 * - The first flash word at the start, the rest by the task, the callback at the end, PG cleared, LOCK set.
 */
void Ut_Flash_Set_WriteStart_Polling_UnitsProgrammedByTask( void )
{
    flash_DataByte_t data[ 3u * 32u ];
    flash_Size_t     size = 3u * UT_FLASH_WORD_SIZE;

    UtFlash_Fill( data, size, UT_FLASH_SEED );
    UtFlash_Init_Style( FLASH_STYLE_POLLING, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE );
    UtFlash_Unlock();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_WriteStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, data, size ) );
    TEST_ASSERT_EQUAL_UINT8_ARRAY( data, UT_FLASH_PTR( UT_FLASH_LAST_SECTOR ), UT_FLASH_WORD_SIZE );
    TEST_ASSERT_EQUAL_HEX8( UT_FLASH_ERASED, UT_FLASH_BYTE( UT_FLASH_LAST_SECTOR + UT_FLASH_WORD_SIZE ) );
    TEST_ASSERT_BITS_HIGH( FLASH_CR_PG, *utFlash_Cr[ 0 ] );

    Flash_Task();
    Flash_Task();
    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_OpRecord.CallCnt );
    Flash_Task();

    TEST_ASSERT_EQUAL_UINT8_ARRAY( data, UT_FLASH_PTR( UT_FLASH_LAST_SECTOR ), size );
    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_OpRecord.CallCnt );
    TEST_ASSERT_EQUAL( FLASH_OPERATION_WRITE, utFlash_OpRecord.Operation );
    TEST_ASSERT_BITS_LOW( FLASH_CR_PG, *utFlash_Cr[ 0 ] );
    TEST_ASSERT_BITS_HIGH( FLASH_CR_LOCK, *utFlash_Cr[ 0 ] );
}

/**
 * \brief   While an operation runs, other operations and the deinitialization are refused.
 *
 * \par Expected results
 * - Erase, write and Flash_Deinit() refused; the running operation finishes.
 */
void Ut_Flash_Set_EraseStart_Polling_OperationRunning_OtherRequestsRefused( void )
{
    flash_DataByte_t data[ 32 ];

    UtFlash_Fill( data, UT_FLASH_WORD_SIZE, UT_FLASH_SEED );
    UtFlash_Init_Style( FLASH_STYLE_POLLING, UT_FLASH_SECTOR( 0u ), UT_FLASH_TEST_SIZE );
    UtFlash_Unlock();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_SECTOR( 0u ), UT_FLASH_TEST_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_WriteStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, data, UT_FLASH_WORD_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Deinit( FLASH_PERIPH_1 ) );

    for ( uint32_t sectorId = 0u; sectorId < utFlash_SectorCnt; sectorId++ )
    {
        Flash_Task();
    }

    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_OpRecord.CallCnt );
}

/**
 * \brief   An ECC error flagged outside of an operation is reported by the error callback from Flash_Task().
 *
 * \par Expected results
 * - One call with FLASH_ERR_ECC_CORRECTED and the decoded address.
 */
void Ut_Flash_Task_Polling_EccError_ReportedByErrorCallback( void )
{
    flash_Address_t address = UT_FLASH_LAST_SECTOR + ( UT_FLASH_ECC_WORD * UT_FLASH_WORD_SIZE );

    UtFlash_Init_Style( FLASH_STYLE_POLLING, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE );

    *utFlash_Fr[ 0 ] = UT_FLASH_SNECC;
#if defined(FLASH_ISR_EOPF)
    FLASH->ECCSFADDR = address;
#else
    FLASH->ECC_FA1   = ( address - UT_FLASH_BANK1 ) / UT_FLASH_WORD_SIZE;
#endif

    Flash_Task();

    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_ErrorRecord.CallCnt );
    TEST_ASSERT_EQUAL( FLASH_PERIPH_1, utFlash_ErrorRecord.PeriphId );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_ECC_CORRECTED, utFlash_ErrorRecord.Error );
    TEST_ASSERT_EQUAL_HEX32( address, utFlash_ErrorRecord.Address );
}

/**
 * \brief   The interrupt style registers the handler and enables the ECC interrupts of every bank (the enables are
 *          protected by the lock: unlocked by the keys and locked again); the deinitialization disables them.
 *
 * \par Expected results
 * - Handler registered, SNECCERRIE / DBECCERRIE set and LOCK set in every bank; cleared by Flash_Deinit().
 */
void Ut_Flash_Init_Interrupt_HandlerPriorityAndEccInterruptsOfEveryBank( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtFlash_HwModel ) );
    UtFlash_Init_Style( FLASH_STYLE_INTERRUPT, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE );

    TEST_ASSERT_NOT_NULL( utFlash_Isr );

    for ( uint32_t bankId = 0u; bankId < UT_FLASH_BANK_CNT; bankId++ )
    {
        TEST_ASSERT_BITS_HIGH( UT_FLASH_IE_ECC, *utFlash_Ier[ bankId ] );
        TEST_ASSERT_BITS_HIGH( FLASH_CR_LOCK, *utFlash_Cr[ bankId ] );
    }

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_FLASH, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Deinit( FLASH_PERIPH_1 ) );

    for ( uint32_t bankId = 0u; bankId < UT_FLASH_BANK_CNT; bankId++ )
    {
        TEST_ASSERT_BITS_LOW( UT_FLASH_IE_ECC, *utFlash_Ier[ bankId ] );
    }
}

/**
 * \brief   A control register that can not be unlocked fails the interrupt style before the NVIC is touched.
 *
 * \par Expected results
 * - Error, the module inactive, no ECC interrupt enabled, no handler registered.
 */
void Ut_Flash_Init_Interrupt_LockedControlRegister_ReturnErrorNotInitialized( void )
{
    flash_Config_t    config;
    flash_FlagState_t state = FLASH_FLAG_ACTIVE;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );
    config.OperationStyle = FLASH_STYLE_INTERRUPT;
    config.IrqPrio        = UT_FLASH_IRQ_PRIO;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_PeriphState( FLASH_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_INACTIVE, state );
    TEST_ASSERT_BITS_LOW( UT_FLASH_IE_ECC, *utFlash_Ier[ 0 ] );
    TEST_ASSERT_NULL( utFlash_Isr );
}

/**
 * \brief   An NVIC module that refuses the priority fails the interrupt style.
 *
 * \par Expected results
 * - Error, the module inactive.
 */
void Ut_Flash_Init_Interrupt_NvicFails_ReturnErrorNotInitialized( void )
{
    flash_Config_t    config;
    flash_FlagState_t state = FLASH_FLAG_ACTIVE;

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtFlash_HwModel ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );
    config.OperationStyle = FLASH_STYLE_INTERRUPT;
    config.IrqPrio        = UT_FLASH_IRQ_PRIO;

    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_FLASH, UT_FLASH_IRQ_PRIO, NVIC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_PeriphState( FLASH_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_INACTIVE, state );
}

/**
 * \brief   An erase in the interrupt style is served by the interrupt, which ends with a data synchronization
 *          barrier (Rules 3.6).
 *
 * \par Expected results
 * - The operation interrupts enabled while it runs, one sector per interrupt, the callback at the end, the
 *   operation interrupts disabled (the ECC interrupts stay), LOCK set, a DSB executed by the handler.
 */
void Ut_Flash_Set_EraseStart_Interrupt_ServedByInterrupt( void )
{
    flash_OperationState_t state = FLASH_STATE_IDLE;
    uint32_t               dsbCnt;

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtFlash_HwModel ) );
    UtFlash_Init_Style( FLASH_STYLE_INTERRUPT, UT_FLASH_SECTOR( 0u ), UT_FLASH_TEST_SIZE );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_SECTOR( 0u ), UT_FLASH_TEST_SIZE ) );

    TEST_ASSERT_BITS_HIGH( UT_FLASH_IE_OPERATION | UT_FLASH_IE_ECC, *utFlash_Ier[ 0 ] );
    TEST_ASSERT_EQUAL_UINT32( 0u, UT_FLASH_SELECTED( 0u ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationState( FLASH_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( FLASH_STATE_BUSY, state );

    Flash_Task();
    TEST_ASSERT_EQUAL_UINT32( 0u, UT_FLASH_SELECTED( 0u ) );

    for ( uint32_t sectorId = 1u; sectorId < utFlash_SectorCnt; sectorId++ )
    {
        utFlash_Isr();
        TEST_ASSERT_EQUAL_UINT32( sectorId, UT_FLASH_SELECTED( 0u ) );
    }

    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_OpRecord.CallCnt );

    dsbCnt = CmsisHost_Get_InstrCnt( CMSISHOST_INSTR_DSB );
    utFlash_Isr();
    TEST_ASSERT_GREATER_THAN_UINT32( dsbCnt, CmsisHost_Get_InstrCnt( CMSISHOST_INSTR_DSB ) );

    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_OpRecord.CallCnt );
    TEST_ASSERT_EQUAL( FLASH_OPERATION_ERASE, utFlash_OpRecord.Operation );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_NONE, utFlash_OpRecord.Error );
    TEST_ASSERT_BITS_LOW( UT_FLASH_IE_OPERATION, *utFlash_Ier[ 0 ] );
    TEST_ASSERT_BITS_HIGH( UT_FLASH_IE_ECC, *utFlash_Ier[ 0 ] );
    TEST_ASSERT_BITS_HIGH( FLASH_CR_LOCK, *utFlash_Cr[ 0 ] );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationState( FLASH_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( FLASH_STATE_IDLE, state );

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_FLASH, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Deinit( FLASH_PERIPH_1 ) );
}

/**
 * \brief   An error flag of a write in the interrupt style ends the operation in the interrupt.
 *
 * \par Expected results
 * - The callback with FLASH_ERR_SEQUENCE, the flag cleared, PG and the operation interrupts cleared, LOCK set.
 */
void Ut_Flash_Set_WriteStart_Interrupt_ErrorEndsOperationInInterrupt( void )
{
    flash_DataByte_t data[ 64 ];
    flash_Size_t     size = 2u * UT_FLASH_WORD_SIZE;

    UtFlash_Fill( data, size, UT_FLASH_SEED );
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtFlash_HwModel ) );
    UtFlash_Init_Style( FLASH_STYLE_INTERRUPT, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_WriteStart( FLASH_PERIPH_1, UT_FLASH_LAST_SECTOR, data, size ) );

    *utFlash_Fr[ 0 ] = UT_FLASH_PGSERR;
    utFlash_Isr();

    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_OpRecord.CallCnt );
    TEST_ASSERT_EQUAL( FLASH_OPERATION_WRITE, utFlash_OpRecord.Operation );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_SEQUENCE, utFlash_OpRecord.Error );
    TEST_ASSERT_BITS_LOW( UT_FLASH_PGSERR, *utFlash_Fr[ 0 ] );
    TEST_ASSERT_BITS_LOW( FLASH_CR_PG, *utFlash_Cr[ 0 ] );
    TEST_ASSERT_BITS_LOW( UT_FLASH_IE_OPERATION, *utFlash_Ier[ 0 ] );
    TEST_ASSERT_BITS_HIGH( FLASH_CR_LOCK, *utFlash_Cr[ 0 ] );

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_FLASH, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Deinit( FLASH_PERIPH_1 ) );
}

/**
 * \brief   A corrected ECC error raises the flash interrupt: it is reported by the error callback and cleared.
 *
 * \par Expected results
 * - One callback with FLASH_ERR_ECC_CORRECTED, the flag cleared; the next interrupt reports nothing.
 */
void Ut_Flash_Irq_Interrupt_CorrectedEcc_ReportedByErrorCallbackAndCleared( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtFlash_HwModel ) );
    UtFlash_Init_Style( FLASH_STYLE_INTERRUPT, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE );

    *utFlash_Fr[ 0 ] = UT_FLASH_SNECC;
    utFlash_Isr();

    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_ErrorRecord.CallCnt );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_ECC_CORRECTED, utFlash_ErrorRecord.Error );
    TEST_ASSERT_BITS_LOW( UT_FLASH_SNECC, *utFlash_Fr[ 0 ] );

    utFlash_Isr();
    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_ErrorRecord.CallCnt );

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_FLASH, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Deinit( FLASH_PERIPH_1 ) );
}

/**
 * \brief   The deinitialization of the interrupt style deactivates the module also when the NVIC module fails.
 *
 * \par Expected results
 * - Error returned, the module inactive.
 */
void Ut_Flash_Deinit_InterruptNvicFails_ReturnErrorButDeinitialized( void )
{
    flash_FlagState_t state = FLASH_FLAG_ACTIVE;

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtFlash_HwModel ) );
    UtFlash_Init_Style( FLASH_STYLE_INTERRUPT, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE );

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_FLASH, NVIC_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Deinit( FLASH_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_PeriphState( FLASH_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_INACTIVE, state );
}

/* ================================== OTP ==================================== */

/**
 * \brief   A write of blank OTP words programs half words (PG_OTP) and disables the OTP programming at the end.
 *
 * \par Expected results
 * - The half words hold the data (little endian), PG_OTP cleared, the option control register locked again
 *   (STM32H7A3 / H7B0 / H7B3), LOCK set; lines without OTP: ignored.
 */
void Ut_Flash_Set_WriteStart_Otp_BlankWordsProgrammedByHalfWords( void )
{
#if defined(UT_FLASH_HAS_OTP)
    flash_DataByte_t data[ 4 ] = { 0x12u, 0x34u, 0x56u, 0x78u };
    flash_Address_t  address   = UT_FLASH_OTP_ADDR + sizeof( data );

    UtFlash_Init_Window( UT_FLASH_OTP_ADDR, UT_FLASH_OTP_WINDOW );
    UtFlash_Unlock();
    *utFlash_Fr[ 0 ] = UT_FLASH_DBECC;                                      /* blank words flag the double error */

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_WriteStart( FLASH_PERIPH_1, address, data, sizeof( data ) ) );
    TEST_ASSERT_EQUAL_HEX16( 0x3412u, UT_FLASH_HALFWORD( address ) );
    TEST_ASSERT_EQUAL_HEX16( 0x7856u, UT_FLASH_HALFWORD( address + UT_FLASH_OTP_PROGRAM_SIZE ) );
    TEST_ASSERT_BITS_LOW( FLASH_CR_PG, *utFlash_Cr[ 0 ] );
#if defined(FLASH_OPTCR_PG_OTP)
    TEST_ASSERT_BITS_LOW( FLASH_OPTCR_PG_OTP, FLASH->OPTCR );
    TEST_ASSERT_BITS_HIGH( FLASH_OPTCR_OPTLOCK, FLASH->OPTCR );
#else
    TEST_ASSERT_BITS_LOW( FLASH_CR_PG_OTP, FLASH->CR );
#endif
    TEST_ASSERT_BITS_HIGH( FLASH_CR_LOCK, *utFlash_Cr[ 0 ] );
#else
    TEST_IGNORE_MESSAGE( "No OTP area on this line" );
#endif
}

/**
 * \brief   STM32H7A3 / H7B0 / H7B3: the locked option control register is unlocked by the option keys for the OTP
 *          programming and locked again.
 *
 * \par Expected results
 * - The half word programmed, OPTLOCK set and PG_OTP cleared at the end; other lines: ignored.
 */
void Ut_Flash_Set_WriteStart_Otp_OptionKeysWrittenWhenLocked( void )
{
#if defined(FLASH_OPTCR_PG_OTP)
    flash_DataByte_t data[ 2 ] = { 0xAAu, 0x55u };

    utFlash_ModelKeptFlags = UT_FLASH_DBECC;
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtFlash_HwModel ) );
    UtFlash_Init_Window( UT_FLASH_OTP_ADDR, UT_FLASH_OTP_WINDOW );
    FLASH->OPTCR     = FLASH_OPTCR_OPTLOCK;
    *utFlash_Fr[ 0 ] = UT_FLASH_DBECC;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Set_WriteStart( FLASH_PERIPH_1, UT_FLASH_OTP_ADDR, data, sizeof( data ) ) );
    TEST_ASSERT_EQUAL_HEX16( 0x55AAu, UT_FLASH_HALFWORD( UT_FLASH_OTP_ADDR ) );
    TEST_ASSERT_BITS_HIGH( FLASH_OPTCR_OPTLOCK, FLASH->OPTCR );
    TEST_ASSERT_BITS_LOW( FLASH_OPTCR_PG_OTP, FLASH->OPTCR );
#else
    TEST_IGNORE_MESSAGE( "The OTP area is not programmed by the option control register on this line" );
#endif
}

/**
 * \brief   A programmed OTP word (read without the double ECC error, also 0xFFFF) is not written again.
 *
 * \par Expected results
 * - FLASH_ERR_NOT_ERASED; lines without OTP: ignored.
 */
void Ut_Flash_Set_WriteStart_Otp_ProgrammedWord_RefusedNotErased( void )
{
#if defined(UT_FLASH_HAS_OTP)
    flash_DataByte_t data[ 2 ] = { UT_FLASH_ERASED, UT_FLASH_ERASED };
    flash_Error_t    error     = FLASH_ERR_NONE;

    UtFlash_Init_Window( UT_FLASH_OTP_ADDR, UT_FLASH_OTP_WINDOW );
    UtFlash_Unlock();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_WriteStart( FLASH_PERIPH_1, UT_FLASH_OTP_ADDR, data, sizeof( data ) ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationError( FLASH_PERIPH_1, &error ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_NOT_ERASED, error );
#else
    TEST_IGNORE_MESSAGE( "No OTP area on this line" );
#endif
}

/**
 * \brief   The blank check of the OTP area is decided by the double ECC error flag of every half word, not by the
 *          value read.
 *
 * \par Expected results
 * - Flag set for every half word: blank (the flag cleared); no flag: not blank; lines without OTP: ignored.
 */
void Ut_Flash_Get_BlankState_Otp_EccFlagOfEveryHalfWordDecides( void )
{
#if defined(UT_FLASH_HAS_OTP)
    flash_FlagState_t blankState = FLASH_FLAG_INACTIVE;
    flash_Address_t   address    = UT_FLASH_OTP_ADDR;

    UtFlash_Init();
    UT_FLASH_HALFWORD( address ) = 0u;
    *utFlash_Fr[ 0 ]             = UT_FLASH_DBECC;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Get_BlankState( FLASH_PERIPH_1, address + 1u, sizeof( uint32_t ), &blankState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_ACTIVE, blankState );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_DBECC, *utFlash_Fcr[ 0 ] );

    *utFlash_Fr[ 0 ] = 0u;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Get_BlankState( FLASH_PERIPH_1, address, UT_FLASH_OTP_PROGRAM_SIZE, &blankState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_INACTIVE, blankState );
#else
    TEST_IGNORE_MESSAGE( "No OTP area on this line" );
#endif
}

/**
 * \brief   The OTP area can not be erased.
 *
 * \par Expected results
 * - Error, no erase started; lines without OTP: ignored.
 */
void Ut_Flash_Set_EraseStart_Otp_CanNotBeErased( void )
{
#if defined(UT_FLASH_HAS_OTP)
    UtFlash_Init_Window( UT_FLASH_OTP_ADDR, UT_FLASH_OTP_WINDOW );
    UtFlash_Unlock();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_OTP_ADDR, UT_FLASH_OTP_WINDOW ) );
    TEST_ASSERT_BITS_LOW( FLASH_CR_START | FLASH_CR_SER, *utFlash_Cr[ 0 ] );
#else
    TEST_IGNORE_MESSAGE( "No OTP area on this line" );
#endif
}

/**
 * \brief   A byte of the OTP area is read from the half word that holds it (no 8-bit access).
 *
 * \par Expected results
 * - An unaligned range returns the bytes of the half words; lines without OTP: ignored.
 */
void Ut_Flash_Get_Data_Otp_UnalignedRange_BytesFromHalfWords( void )
{
#if defined(UT_FLASH_HAS_OTP)
    flash_DataByte_t readBack[ 3 ];

    UT_FLASH_HALFWORD( UT_FLASH_OTP_ADDR )                             = 0x2211u;
    UT_FLASH_HALFWORD( UT_FLASH_OTP_ADDR + UT_FLASH_OTP_PROGRAM_SIZE ) = 0x4433u;
    UtFlash_Init();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Get_Data( FLASH_PERIPH_1, UT_FLASH_OTP_ADDR + 1u, readBack, sizeof( readBack ) ) );
    TEST_ASSERT_EQUAL_HEX8( 0x22u, readBack[ 0 ] );
    TEST_ASSERT_EQUAL_HEX8( 0x33u, readBack[ 1 ] );
    TEST_ASSERT_EQUAL_HEX8( 0x44u, readBack[ 2 ] );
#else
    TEST_IGNORE_MESSAGE( "No OTP area on this line" );
#endif
}

/* ================================== ECC ==================================== */

/**
 * \brief   Without an ECC flag the ECC state is empty.
 *
 * \par Expected results
 * - No error, address 0.
 */
void Ut_Flash_Get_EccState_NoError_NoneAndAddressZero( void )
{
    flash_EccState_t eccState;

    UtFlash_Init();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_NONE, eccState.Error );
    TEST_ASSERT_EQUAL_HEX32( 0u, eccState.Address );
}

/**
 * \brief   The address of a corrected error of the bank 1 is decoded (FAIL_ECC_ADDR x the size of the flash word +
 *          the address of the bank; STM32H7R / STM32H7S: the system bus address of FLASH_ECCSFADDR).
 *
 * \par Expected results
 * - FLASH_ERR_ECC_CORRECTED with the address of the flash word, the flag cleared.
 */
void Ut_Flash_Get_EccState_CorrectedErrorOfBank1_AddressDecoded( void )
{
    flash_EccState_t eccState;
    flash_Address_t  address = UT_FLASH_BANK1 + ( UT_FLASH_ECC_WORD * UT_FLASH_WORD_SIZE );

    UtFlash_Init();
    *utFlash_Fr[ 0 ] = UT_FLASH_SNECC;
#if defined(FLASH_ISR_EOPF)
    FLASH->ECCSFADDR = address;
#else
    FLASH->ECC_FA1   = UT_FLASH_ECC_WORD;
#endif

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_ECC_CORRECTED, eccState.Error );
    TEST_ASSERT_EQUAL_HEX32( address, eccState.Address );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_SNECC, *utFlash_Fcr[ 0 ] );
}

/**
 * \brief   The address of a detected error of the bank 2 is decoded from the registers of the bank 2.
 *
 * \par Expected results
 * - FLASH_ERR_ECC_DETECTED with the address in the bank 2, the flag of the bank 2 cleared; one bank: ignored.
 */
void Ut_Flash_Get_EccState_DetectedErrorOfBank2_AddressDecoded( void )
{
#if defined(DUAL_BANK)
    flash_EccState_t eccState;

    UtFlash_Init();
    FLASH->SR2     = UT_FLASH_DBECC;
    FLASH->ECC_FA2 = UT_FLASH_ECC_WORD;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_ECC_DETECTED, eccState.Error );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_BANK2 + ( UT_FLASH_ECC_WORD * UT_FLASH_WORD_SIZE ), eccState.Address );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_DBECC, FLASH->CCR2 );
#else
    TEST_IGNORE_MESSAGE( "One bank on this line" );
#endif
}

/**
 * \brief   With a corrected and a detected error flagged the address of the detected error is reported.
 *
 * \par Expected results
 * - Both errors in the mask, the address of the detected one.
 */
void Ut_Flash_Get_EccState_BothErrors_DetectedAddressWins( void )
{
    flash_EccState_t eccState;
    flash_Address_t  expected;

    UtFlash_Init();
#if defined(FLASH_ISR_EOPF)
    FLASH->ISR       = UT_FLASH_SNECC | UT_FLASH_DBECC;
    FLASH->ECCSFADDR = UT_FLASH_SECTOR( 1u );
    FLASH->ECCDFADDR = UT_FLASH_SECTOR( 2u );
    expected         = UT_FLASH_SECTOR( 2u );
#elif defined(DUAL_BANK)
    FLASH->SR1       = UT_FLASH_SNECC;
    FLASH->ECC_FA1   = 1u;
    FLASH->SR2       = UT_FLASH_DBECC;
    FLASH->ECC_FA2   = UT_FLASH_ECC_WORD;
    expected         = UT_FLASH_BANK2 + ( UT_FLASH_ECC_WORD * UT_FLASH_WORD_SIZE );
#else
    FLASH->SR1       = UT_FLASH_SNECC | UT_FLASH_DBECC;
    FLASH->ECC_FA1   = UT_FLASH_ECC_WORD;
    expected         = UT_FLASH_BANK1 + ( UT_FLASH_ECC_WORD * UT_FLASH_WORD_SIZE );
#endif

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_ECC_CORRECTED | FLASH_ERR_ECC_DETECTED, eccState.Error );
    TEST_ASSERT_EQUAL_HEX32( expected, eccState.Address );
}

/**
 * \brief   A latched ECC error stays in the ECC state until Flash_Set_EccStateClear().
 *
 * \par Expected results
 * - Still latched after the flag is gone; cleared (with both flags of the controller) by the clear request.
 */
void Ut_Flash_Get_EccState_ErrorLatchedUntilCleared( void )
{
    flash_EccState_t eccState;

    UtFlash_Init();
    *utFlash_Fr[ 0 ] = UT_FLASH_DBECC;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_ECC_DETECTED, eccState.Error );

    *utFlash_Fr[ 0 ] = 0u;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_ECC_DETECTED, eccState.Error );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EccStateClear( FLASH_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_SNECC | UT_FLASH_DBECC, *utFlash_Fcr[ 0 ] );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_NONE, eccState.Error );
    TEST_ASSERT_EQUAL_HEX32( 0u, eccState.Address );
}

/**
 * \brief   The address of an ECC error of the OTP area is decoded (STM32H7A3 / H7B0 / H7B3: the OTP flag of
 *          FLASH_ECC_FA1R with the 32-bit word in the area; STM32H7R / STM32H7S: the system bus address).
 *
 * \par Expected results
 * - FLASH_ERR_ECC_DETECTED with the address in the OTP area; lines without OTP: ignored.
 */
void Ut_Flash_Get_EccState_OtpError_AddressDecoded( void )
{
#if defined(UT_FLASH_HAS_OTP)
    flash_EccState_t eccState;
    flash_Address_t  address = UT_FLASH_OTP_ADDR + ( UT_FLASH_ECC_WORD * UT_FLASH_ECC_OTP_FACTOR );

    UtFlash_Init();
    *utFlash_Fr[ 0 ] = UT_FLASH_DBECC;
#if defined(FLASH_ISR_EOPF)
    FLASH->ECCDFADDR = address;
#else
    FLASH->ECC_FA1   = FLASH_ECC_FA_OTP_FAIL_ECC | UT_FLASH_ECC_WORD;
#endif

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_ECC_DETECTED, eccState.Error );
    TEST_ASSERT_EQUAL_HEX32( address, eccState.Address );
#else
    TEST_IGNORE_MESSAGE( "No OTP area on this line" );
#endif
}

/**
 * \brief   An ECC error outside of the areas of the module (system flash, read-only area) has the address 0.
 *
 * \par Expected results
 * - FLASH_ERR_ECC_DETECTED with the address 0; lines whose register does not tell the areas apart: ignored.
 */
void Ut_Flash_Get_EccState_ErrorOutsideOfTheAreas_AddressZero( void )
{
#if defined(FLASH_ISR_EOPF) || defined(FLASH_ECC_FA_OTP_FAIL_ECC)
    flash_EccState_t eccState;

    UtFlash_Init();
    *utFlash_Fr[ 0 ] = UT_FLASH_DBECC;
#if defined(FLASH_ISR_EOPF)
    FLASH->ECCDFADDR = UT_FLASH_SYSTEM;
#else
    FLASH->ECC_FA1   = FLASH_ECC_FA_OTP_FAIL_ECC | ( UT_FLASH_OTP_SIZE / UT_FLASH_ECC_OTP_FACTOR );
#endif

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_ECC_DETECTED, eccState.Error );
    TEST_ASSERT_EQUAL_HEX32( 0u, eccState.Address );
#else
    TEST_IGNORE_MESSAGE( "The address register of this line does not tell the areas apart" );
#endif
}

/**
 * \brief   The ECC error of a read of the user flash by Flash_Get_Data() has the address of the flash word of the
 *          first byte read, not the address decoded from the address register of the controller.
 *
 * \par Expected results
 * - Error; FLASH_ERR_ECC_DETECTED with the address of the flash word that holds the first byte of the range.
 */
void Ut_Flash_Get_Data_EccError_AddressOfTheFlashWordRead( void )
{
    flash_DataByte_t readBack[ 4 ];
    flash_EccState_t eccState;
    flash_Address_t  wordAddr = UT_FLASH_LAST_SECTOR + UT_FLASH_WORD_SIZE;

    utFlash_ModelReadFlags = UT_FLASH_DBECC;
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtFlash_HwModel ) );
    UtFlash_Init();
#if defined(FLASH_ISR_EOPF)
    FLASH->ECCDFADDR = UT_FLASH_BANK1;
#else
    FLASH->ECC_FA1   = UT_FLASH_ECC_WORD;
#endif

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Get_Data( FLASH_PERIPH_1, wordAddr + 3u, readBack, sizeof( readBack ) ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );
    TEST_ASSERT_BITS_HIGH( FLASH_ERR_ECC_DETECTED, eccState.Error );
    TEST_ASSERT_EQUAL_HEX32( wordAddr, eccState.Address );
}

/**
 * \brief   The ECC error of a read of the OTP area by Flash_Get_Data() has the address of the 16-bit word of the first
 *          byte read also when the address register reports it without the OTP flag (measured on STM32H7A3).
 *
 * \par Expected results
 * - Error; FLASH_ERR_ECC_DETECTED with the address of the 16-bit word in the OTP area; lines without OTP: ignored.
 */
void Ut_Flash_Get_Data_Otp_EccErrorWithoutOtpFlag_AddressInTheOtpArea( void )
{
#if defined(UT_FLASH_HAS_OTP)
    flash_DataByte_t readBack[ 2 ];
    flash_EccState_t eccState;
    flash_Address_t  wordAddr = UT_FLASH_OTP_ADDR + ( 8u * UT_FLASH_OTP_PROGRAM_SIZE );

    utFlash_ModelReadFlags = UT_FLASH_DBECC;
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtFlash_HwModel ) );
    UtFlash_Init();
#if defined(FLASH_ISR_EOPF)
    FLASH->ECCDFADDR = UT_FLASH_BANK1;
#else
    FLASH->ECC_FA1   = ( 8u * UT_FLASH_OTP_PROGRAM_SIZE ) / UT_FLASH_ECC_OTP_FACTOR;
#endif

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Get_Data( FLASH_PERIPH_1, wordAddr + 1u, readBack, sizeof( readBack ) ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );
    TEST_ASSERT_BITS_HIGH( FLASH_ERR_ECC_DETECTED, eccState.Error );
    TEST_ASSERT_EQUAL_HEX32( wordAddr, eccState.Address );
#else
    TEST_IGNORE_MESSAGE( "No OTP area on this line" );
#endif
}

/**
 * \brief   Flash_Get_EccState() and Flash_Set_EccStateClear() validate their parameters.
 *
 * \par Expected results
 * - Not initialized, invalid controller and FLASH_NULL_PTR pointer are refused.
 */
void Ut_Flash_EccState_InvalidParameters_ReturnError( void )
{
    flash_EccState_t eccState;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_EccStateClear( FLASH_PERIPH_1 ) );

    UtFlash_Init();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_EccState( FLASH_PERIPH_CNT, &eccState ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_EccState( FLASH_PERIPH_1, FLASH_NULL_PTR ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_EccStateClear( FLASH_PERIPH_CNT ) );
}

/**
 * \brief   The fault hook latches and clears a detected ECC error and reports it by the error callback, with the
 *          address of the controller.
 *
 * \note    Device errata (ES0392 "Flash memory BusFault address register may not be valid when an ECC double error
 *          occurs"): the hook takes the address of the flash controller, never the BusFault address register.
 *
 * \par Expected results
 * - The flag cleared, one callback with FLASH_ERR_ECC_DETECTED and the decoded address, the ECC state latched.
 */
void Ut_Flash_Handle_Nmi_DetectedError_LatchedClearedAndCallbackCalled( void )
{
    flash_EccState_t eccState;

    UtFlash_Init_Callbacks();
    SCB->BFAR        = UT_FLASH_SECTOR( 1u );                               /* not valid (ES0392), not used */
    *utFlash_Fr[ 0 ] = UT_FLASH_DBECC;
#if defined(FLASH_ISR_EOPF)
    FLASH->ECCDFADDR = UT_FLASH_SECTOR( 2u );
#else
    FLASH->ECC_FA1   = ( 2u * UT_FLASH_SECTOR_SIZE ) / UT_FLASH_WORD_SIZE;
#endif

    Flash_Handle_Nmi();

    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_DBECC, *utFlash_Fcr[ 0 ] );
    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_ErrorRecord.CallCnt );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_ECC_DETECTED, utFlash_ErrorRecord.Error );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_SECTOR( 2u ), utFlash_ErrorRecord.Address );

    *utFlash_Fr[ 0 ] = 0u;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_ECC_DETECTED, eccState.Error );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_SECTOR( 2u ), eccState.Address );
}

/**
 * \brief   The fault hook ignores a corrected error and reports nothing when the module is not initialized.
 *
 * \par Expected results
 * - No callback, the corrected error flag is not cleared.
 */
void Ut_Flash_Handle_Nmi_NoDetectedErrorOrNotInitialized_NothingHappens( void )
{
    *utFlash_Fr[ 0 ] = UT_FLASH_DBECC;
    Flash_Handle_Nmi();
    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_ErrorRecord.CallCnt );

    *utFlash_Fr[ 0 ]  = UT_FLASH_SNECC;
    UtFlash_Init_Callbacks();
    *utFlash_Fcr[ 0 ] = 0u;

    Flash_Handle_Nmi();

    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_ErrorRecord.CallCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, *utFlash_Fcr[ 0 ] );
}

/* ============================== TRUSTZONE =================================== */

/**
 * \brief   STM32H7 has no TrustZone: the state is inactive with an empty secure watermark of both banks.
 *
 * \par Expected results
 * - FLASH_FUNCTION_INACTIVE, every watermark 0.
 */
void Ut_Flash_Get_TrustZoneState_Device_InactiveAndWatermarkZero( void )
{
    flash_TrustZoneState_t state;

    (void)memset( &state, UT_FLASH_SEED, sizeof( state ) );
    UtFlash_Init();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_TrustZoneState( &state ) );
    TEST_ASSERT_EQUAL( FLASH_FUNCTION_INACTIVE, state.TzState );
    TEST_ASSERT_EQUAL_UINT32( 0u, state.SecureWatermark[ 0 ].StartSector );
    TEST_ASSERT_EQUAL_UINT32( 0u, state.SecureWatermark[ 0 ].EndSector );
    TEST_ASSERT_EQUAL_UINT32( 0u, state.SecureWatermark[ FLASH_TZ_BANK_CNT - 1u ].StartSector );
    TEST_ASSERT_EQUAL_UINT32( 0u, state.SecureWatermark[ FLASH_TZ_BANK_CNT - 1u ].EndSector );
}

/**
 * \brief   Flash_Get_TrustZoneState() validates its parameters.
 *
 * \par Expected results
 * - Not initialized and FLASH_NULL_PTR pointer are refused.
 */
void Ut_Flash_Get_TrustZoneState_InvalidParameters_ReturnError( void )
{
    flash_TrustZoneState_t state;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_TrustZoneState( &state ) );

    UtFlash_Init();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_TrustZoneState( FLASH_NULL_PTR ) );
}

/* ====================== CONFIGURATION OF THE AREAS ======================== */

/**
 * \brief   STM32H7 has no configurable area: the configuration functions return an error, no reset is done.
 *
 * \par Expected results
 * - Flash_Set_AreaSize(), Flash_Get_ConfigState() and Flash_Set_ConfigApply() refused, no system reset (strict
 *   mock).
 */
void Ut_Flash_Configuration_NoConfigurableArea_ReturnError( void )
{
    flash_ConfigState_t configState;

    UtFlash_Init();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_AreaSize( FLASH_PERIPH_1, FLASH_AREA_DATA, UT_FLASH_SECTOR_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_AreaSize( FLASH_PERIPH_1, FLASH_AREA_USER, 0u ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_ConfigState( FLASH_PERIPH_1, &configState ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_ConfigApply( FLASH_PERIPH_1 ) );
}

/**
 * \brief   Flash_Task() does nothing without a running operation and without an ECC error.
 *
 * \par Expected results
 * - No callback.
 */
void Ut_Flash_Task_NothingToServe_NoEffect( void )
{
    Flash_Task();

    UtFlash_Init_Style( FLASH_STYLE_POLLING, UT_FLASH_LAST_SECTOR, UT_FLASH_SECTOR_SIZE );

    Flash_Task();

    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_OpRecord.CallCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_ErrorRecord.CallCnt );
}

/* ========================== LOCAL FUNCTIONS =============================== */

/** Initializes the module with the default configuration and one access window */
static void UtFlash_Init_Window( flash_Address_t address, flash_Size_t size )
{
    flash_Config_t config;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );

    config.WindowCount          = 1u;
    config.Windows[ 0 ].Address = address;
    config.Windows[ 0 ].Size    = size;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Init( &config ) );
}

/** Initializes the module with the default configuration and the access windows of the whole user flash */
static void UtFlash_Init( void )
{
    flash_Config_t config;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );

    config.WindowCount          = UT_FLASH_BANK_CNT;
    config.Windows[ 0 ].Address = UT_FLASH_BANK1;
    config.Windows[ 0 ].Size    = UT_FLASH_BANK_SIZE;
#if defined(DUAL_BANK)
    config.Windows[ 1 ].Address = UT_FLASH_BANK2;
    config.Windows[ 1 ].Size    = UT_FLASH_BANK_SIZE;
#endif

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Init( &config ) );
}

/** Initializes the module in a style with one access window and both callbacks (NVIC calls of the interrupt style) */
static void UtFlash_Init_Style( flash_OperationStyle_t style, flash_Address_t windowAddress, flash_Size_t windowSize )
{
    flash_Config_t config;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );

    config.OperationStyle       = style;
    config.IrqPrio              = UT_FLASH_IRQ_PRIO;
    config.WindowCount          = 1u;
    config.Windows[ 0 ].Address = windowAddress;
    config.Windows[ 0 ].Size    = windowSize;
    config.OperationCallback    = UtFlash_OperationCallback;
    config.ErrorCallback        = UtFlash_ErrorCallback;

    if ( FLASH_STYLE_INTERRUPT == style )
    {
        Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_FLASH, UT_FLASH_IRQ_PRIO, NVIC_REQUEST_OK );
        Nvic_Set_PeriphIrq_Active_ExpectAndReturn( NVIC_PERIPH_IRQ_FLASH, NVIC_REQUEST_OK );
    }
    else
    {
        /* No NVIC call */
    }

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Init( &config ) );
}

/** Initializes the module with the default configuration (no window) and the error callback */
static void UtFlash_Init_Callbacks( void )
{
    flash_Config_t config;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );

    config.ErrorCallback = UtFlash_ErrorCallback;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Init( &config ) );
}

/** Emulates the unlock of the control registers: the key sequence can not clear the LOCK bit of the plain memory */
static void UtFlash_Unlock( void )
{
    for ( uint32_t bankId = 0u; bankId < UT_FLASH_BANK_CNT; bankId++ )
    {
        *utFlash_Cr[ bankId ] &= ~FLASH_CR_LOCK;
    }
}

/** Fills a buffer with a pattern */
static void UtFlash_Fill( flash_DataByte_t * data, uint32_t dataLen, uint8_t seed )
{
    for ( uint32_t byteId = 0u; byteId < dataLen; byteId++ )
    {
        data[ byteId ] = (flash_DataByte_t)( seed + ( 7u * byteId ) );
    }
}

/**
 * HW model of the controller (called by RegMem after every store): the second key of the key register clears the
 * LOCK bit of the bank (OPTLOCK for the option key register), the flag clear register clears the flags it names
 * (write 1 to clear, except \ref utFlash_ModelKeptFlags) and reads 0; the masking of the bus fault for a read
 * (BFHFNMIGN of SCB_CCR set) raises \ref utFlash_ModelReadFlags in the bank 1.
 */
static void UtFlash_HwModel( void )
{
    for ( uint32_t bankId = 0u; bankId < UT_FLASH_BANK_CNT; bankId++ )
    {
        if ( UT_FLASH_KEY2 == *utFlash_Keyr[ bankId ] )
        {
            *utFlash_Keyr[ bankId ]  = 0u;
            *utFlash_Cr[ bankId ]   &= ~FLASH_CR_LOCK;
        }
        else
        {
            /* No unlock */
        }

        if ( 0u != *utFlash_Fcr[ bankId ] )
        {
            *utFlash_Fr[ bankId ]  &= ~( *utFlash_Fcr[ bankId ] & ~utFlash_ModelKeptFlags );
            *utFlash_Fcr[ bankId ]  = 0u;
        }
        else
        {
            /* Nothing to clear */
        }
    }

    if ( 0u != ( SCB->CCR & SCB_CCR_BFHFNMIGN_Msk ) )
    {
        *utFlash_Fr[ 0 ] |= utFlash_ModelReadFlags;             /* the masked read that follows raises the flags */
    }
    else
    {
        /* No masked read */
    }

#if defined(FLASH_OPTCR_PG_OTP)
    if ( UT_FLASH_OPT_KEY2 == FLASH->OPTKEYR )
    {
        FLASH->OPTKEYR  = 0u;
        FLASH->OPTCR   &= ~FLASH_OPTCR_OPTLOCK;
    }
    else
    {
        /* No unlock of the option control register */
    }
#endif
}

/** Handler of the flash interrupt registered in the NVIC module mock */
static nvic_RequestState_t UtFlash_NvicSetHandlerStub( nvic_PeriphIrqList_t irqId,
                                                       const nvic_IsrCallback_t irqHandler,
                                                       int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_EQUAL( NVIC_PERIPH_IRQ_FLASH, irqId );

    utFlash_Isr = irqHandler;

    return ( NVIC_REQUEST_OK );
}

/** End of operation callback of the tests */
static void UtFlash_OperationCallback( flash_PeriphId_t periphId,
                                       flash_OperationType_t operation,
                                       flash_Address_t address,
                                       flash_Size_t size,
                                       flash_Error_t error )
{
    utFlash_OpRecord.CallCnt++;
    utFlash_OpRecord.PeriphId  = periphId;
    utFlash_OpRecord.Operation = operation;
    utFlash_OpRecord.Address   = address;
    utFlash_OpRecord.Size      = size;
    utFlash_OpRecord.Error     = error;
}

/** Error callback of the tests */
static void UtFlash_ErrorCallback( flash_PeriphId_t periphId, flash_Error_t error, flash_Address_t address )
{
    utFlash_ErrorRecord.CallCnt++;
    utFlash_ErrorRecord.PeriphId = periphId;
    utFlash_ErrorRecord.Error    = error;
    utFlash_ErrorRecord.Address  = address;
}
