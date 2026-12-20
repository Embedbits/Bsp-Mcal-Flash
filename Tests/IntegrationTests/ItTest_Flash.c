/**
 * \author Mr.Nobody
 * \file ItTest_Flash.c
 * \ingroup Flash
 * \brief Integration tests of the internal flash memory controller (FLASH) module on target (STM32H7).
 *
 * Flash module runs on the target with real dependent modules (no mocks). Every test case runs after
 * system reset of the target. Target specific code (entry point, initialization, fault handlers) is
 * in ItTarget_Flash.c.
 *
 * The tests of the operations erase and write the last sector of the last bank of the user flash only (the
 * firmware of the tests lies at the start of the flash). The OTP area is never written (irreversible), it is
 * only read: a blank OTP word is read with the uncorrectable ECC error, the module masks the bus fault of the
 * read (a fault is reported by the fault handlers of the test target and fails the test case). The ECC test of the
 * user flash programs flash words of that sector a second time by the controller functions of the module
 * (Flash_Hw.h) to get ECC errors also on the lines without OTP area.
 *
 * \note Device errata ES0478 (STM32H7A3 / H7B0 / H7B3) "Performing a system reset during Flash memory program or
 *       erase operation is not supported": every test case waits for the end of its operations before it ends
 *       (the framework resets the target between the test cases).
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "Flash_Port.h"                     /* Module under test              */
#include "Flash_Hw.h"                       /* Second programming (ECC test)  */
#include "Stm32.h"                          /* Geometry of the flash (CMSIS)  */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Start of the user flash */
#define IT_FLASH_USER_BASE                  ( 0x08000000u )

/** Start of the user flash of the bank 2 */
#define IT_FLASH_BANK2_BASE                 ( 0x08100000u )

/** Size of the test data (two 256-bit / four 128-bit flash words) */
#define IT_FLASH_TEST_SIZE                  ( 64u )

/** Size of one read of the OTP area */
#define IT_FLASH_OTP_READ_SIZE              ( 16u )

/** Size of an OTP word */
#define IT_FLASH_OTP_WORD_SIZE              ( 2u )

/** Value of an erased half word */
#define IT_FLASH_ERASED_HALFWORD            ( 0xFFFFu )

/** Priority of the flash interrupt used by the tests */
#define IT_FLASH_IRQ_PRIO                   ( 5u )

/** Count of the polls of the operation state of the interrupt style (an erase of 128 KB takes seconds) */
#define IT_FLASH_WAIT_CNT_MAX               ( 200000000u )

/** Bits of a byte */
#define IT_FLASH_BITS_PER_BYTE              ( 8u )

/** Bytes of a 32-bit word */
#define IT_FLASH_BYTES_PER_WORD             ( 4u )

/** Count of the flash words programmed twice by the ECC test of the user flash */
#define IT_FLASH_ECC_WORD_CNT               ( 8u )

/** First value of the data pattern of the ECC test */
#define IT_FLASH_ECC_SEED                   ( 0x3Cu )

/** Step of the data pattern of the ECC test */
#define IT_FLASH_ECC_STEP                   ( 7u )

/** Offset of the read of the ECC test in its flash word (not the first byte: the address is the flash word) */
#define IT_FLASH_ECC_READ_OFFSET            ( 5u )

/** Size of a read of the ECC test */
#define IT_FLASH_ECC_READ_SIZE              ( 4u )

#if defined(DUAL_BANK)
/** Count of the banks */
#define IT_FLASH_BANK_CNT                   ( 2u )
#else
/** Count of the banks */
#define IT_FLASH_BANK_CNT                   ( 1u )
#endif /* DUAL_BANK */

#if defined(FLASH_ISR_EOPF)
/** Erase unit of the user flash (8 KB sector of STM32H7R / STM32H7S) */
#define IT_FLASH_SECTOR_SIZE                ( 0x2000u )

/** Program unit of the user flash (128-bit flash word) */
#define IT_FLASH_WORD_SIZE                  ( 16u )
#else
/** Erase unit of the user flash (sector) */
#define IT_FLASH_SECTOR_SIZE                ( (uint32_t)FLASH_SECTOR_SIZE )

/** Program unit of the user flash (flash word) */
#define IT_FLASH_WORD_SIZE                  ( (uint32_t)FLASH_NB_32BITWORD_IN_FLASHWORD * 4u )
#endif /* FLASH_ISR_EOPF */

#if defined(FLASH_OTP_BASE)
/** The line has the OTP area (STM32H7A3 / H7B0 / H7B3) */
#define IT_FLASH_HAS_OTP

/** Address of the OTP area */
#define IT_FLASH_OTP_BASE                   ( (uint32_t)FLASH_OTP_BASE )

/** Size of the OTP area */
#define IT_FLASH_OTP_SIZE                   ( (uint32_t)( FLASH_OTP_END - FLASH_OTP_BASE + 1u ) )
#elif defined(OTP_AREA_BASE)
/** The line has the OTP area (STM32H7R / STM32H7S) */
#define IT_FLASH_HAS_OTP

/** Address of the OTP area */
#define IT_FLASH_OTP_BASE                   ( (uint32_t)OTP_AREA_BASE )

/** Size of the OTP area */
#define IT_FLASH_OTP_SIZE                   ( (uint32_t)OTP_SIZE )
#endif /* FLASH_OTP_BASE */

/* ======================= FORWARD DECLARATIONS ============================= */

static void ItFlash_Get_LastUserArea    ( flash_AreaInfo_t * const lastArea );
static void ItFlash_Fill                ( flash_DataByte_t * const data, uint32_t seed );
static void ItFlash_Program_Again       ( flash_BankId_t bank,
                                          flash_Address_t address,
                                          const flash_DataByte_t * const data,
                                          uint32_t wordId );
static void ItFlash_Wait_Operation      ( void );
static void ItFlash_OperationCallback   ( flash_PeriphId_t periphId,
                                          flash_OperationType_t operation,
                                          flash_Address_t address,
                                          flash_Size_t size,
                                          flash_Error_t error );

/* ========================== LOCAL VARIABLES =============================== */

/** Count of the calls of the operation callback */
static volatile uint32_t itFlash_OpCallCnt = 0u;

/** Error of the last operation reported by the callback */
static volatile flash_Error_t itFlash_OpError = FLASH_ERR_NONE;

/* ============================ TEST FIXTURE ================================ */

void setUp( void )
{
    itFlash_OpCallCnt = 0u;
    itFlash_OpError   = FLASH_ERR_NONE;
}

void tearDown( void )
{
}

/* ============================== TESTS ===================================== */

/**
 * \brief   The list of the areas of the real device has the user flash of every bank and the OTP area.
 *
 * \par Expected results
 * - One user flash area per bank (bank 2 at 0x08100000) with the sector erase unit and the flash word program
 *   unit of the line, the OTP area on the lines that have it.
 */
void It_Flash_Get_AreaInfo_RealDevice_UserBanksAndOtp( void )
{
    flash_AreaId_t   areaCount = 0u;
    flash_AreaId_t   expected  = IT_FLASH_BANK_CNT;
    flash_AreaInfo_t area;

#if defined(IT_FLASH_HAS_OTP)
    expected++;
#endif

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaCount( FLASH_PERIPH_1, &areaCount ) );
    TEST_ASSERT_EQUAL_UINT8( expected, areaCount );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaInfo( FLASH_PERIPH_1, 0u, &area ) );
    TEST_ASSERT_EQUAL( FLASH_AREA_USER, area.Type );
    TEST_ASSERT_EQUAL_HEX32( IT_FLASH_USER_BASE, area.Address );
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( IT_FLASH_SECTOR_SIZE, area.Size );
    TEST_ASSERT_EQUAL_UINT32( IT_FLASH_SECTOR_SIZE, area.EraseSize );
    TEST_ASSERT_EQUAL_UINT32( IT_FLASH_WORD_SIZE, area.ProgramSize );

#if defined(DUAL_BANK)
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaInfo( FLASH_PERIPH_1, 1u, &area ) );
    TEST_ASSERT_EQUAL( FLASH_AREA_USER, area.Type );
    TEST_ASSERT_EQUAL_HEX32( IT_FLASH_BANK2_BASE, area.Address );
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( IT_FLASH_SECTOR_SIZE, area.Size );
#endif

#if defined(IT_FLASH_HAS_OTP)
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaInfo( FLASH_PERIPH_1, IT_FLASH_BANK_CNT, &area ) );
    TEST_ASSERT_EQUAL( FLASH_AREA_OTP, area.Type );
    TEST_ASSERT_EQUAL_HEX32( IT_FLASH_OTP_BASE, area.Address );
    TEST_ASSERT_EQUAL_UINT32( IT_FLASH_OTP_SIZE, area.Size );
#endif
}

/**
 * \brief   Erase, write, read and blank check of the last sector of the user flash in the blocking style.
 *
 * \par Expected results
 * - An erase outside of the window is refused; the sector is blank after the erase; the written data are read
 *   back; a second write is refused (not erased); the sector is blank after the second erase.
 */
void It_Flash_EraseWriteRead_LastUserSector_DataVerified( void )
{
    flash_AreaInfo_t  lastArea;
    flash_Config_t    config;
    flash_Address_t   sectorAddr;
    flash_FlagState_t blankState = FLASH_FLAG_INACTIVE;
    flash_DataByte_t  data[ IT_FLASH_TEST_SIZE ];
    flash_DataByte_t  readBack[ IT_FLASH_TEST_SIZE ];

    ItFlash_Get_LastUserArea( &lastArea );
    ItFlash_Fill( data, 0x5Au );

    sectorAddr = lastArea.Address + lastArea.Size - lastArea.EraseSize;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );
    config.WindowCount          = 1u;
    config.Windows[ 0 ].Address = sectorAddr;
    config.Windows[ 0 ].Size    = lastArea.EraseSize;
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Init( &config ) );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR,
                       Flash_Set_EraseStart( FLASH_PERIPH_1, sectorAddr - lastArea.EraseSize, lastArea.EraseSize ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EraseStart( FLASH_PERIPH_1, sectorAddr, lastArea.EraseSize ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Get_BlankState( FLASH_PERIPH_1, sectorAddr, lastArea.EraseSize, &blankState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_ACTIVE, blankState );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_WriteStart( FLASH_PERIPH_1, sectorAddr, data, IT_FLASH_TEST_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_Data( FLASH_PERIPH_1, sectorAddr, readBack, IT_FLASH_TEST_SIZE ) );
    TEST_ASSERT_EQUAL_UINT8_ARRAY( data, readBack, IT_FLASH_TEST_SIZE );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_WriteStart( FLASH_PERIPH_1, sectorAddr, data, IT_FLASH_TEST_SIZE ) );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EraseStart( FLASH_PERIPH_1, sectorAddr, lastArea.EraseSize ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                       Flash_Get_BlankState( FLASH_PERIPH_1, sectorAddr, lastArea.EraseSize, &blankState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_ACTIVE, blankState );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Deinit( FLASH_PERIPH_1 ) );
}

/**
 * \brief   Erase and write of the last sector of the user flash in the interrupt style: the interrupt enables of the
 *          controller are protected by the lock of the control register (unlocked by the module), the operations
 *          are served by the flash interrupt.
 *
 * \par Expected results
 * - The initialization succeeds, the erase and the write end by the operation callback without an error, the
 *   data are read back, the sector is erased again at the end.
 */
void It_Flash_EraseWrite_InterruptStyle_ServedByInterrupt( void )
{
    flash_AreaInfo_t lastArea;
    flash_Config_t   config;
    flash_Address_t  sectorAddr;
    flash_DataByte_t data[ IT_FLASH_TEST_SIZE ];
    flash_DataByte_t readBack[ IT_FLASH_TEST_SIZE ];

    ItFlash_Get_LastUserArea( &lastArea );
    ItFlash_Fill( data, 0xC3u );

    sectorAddr = lastArea.Address + lastArea.Size - lastArea.EraseSize;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );
    config.OperationStyle       = FLASH_STYLE_INTERRUPT;
    config.IrqPrio              = IT_FLASH_IRQ_PRIO;
    config.WindowCount          = 1u;
    config.Windows[ 0 ].Address = sectorAddr;
    config.Windows[ 0 ].Size    = lastArea.EraseSize;
    config.OperationCallback    = ItFlash_OperationCallback;
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Init( &config ) );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EraseStart( FLASH_PERIPH_1, sectorAddr, lastArea.EraseSize ) );
    ItFlash_Wait_Operation();
    TEST_ASSERT_EQUAL_UINT32( 1u, itFlash_OpCallCnt );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_NONE, itFlash_OpError );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_WriteStart( FLASH_PERIPH_1, sectorAddr, data, IT_FLASH_TEST_SIZE ) );
    ItFlash_Wait_Operation();
    TEST_ASSERT_EQUAL_UINT32( 2u, itFlash_OpCallCnt );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_NONE, itFlash_OpError );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_Data( FLASH_PERIPH_1, sectorAddr, readBack, IT_FLASH_TEST_SIZE ) );
    TEST_ASSERT_EQUAL_UINT8_ARRAY( data, readBack, IT_FLASH_TEST_SIZE );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EraseStart( FLASH_PERIPH_1, sectorAddr, lastArea.EraseSize ) );
    ItFlash_Wait_Operation();
    TEST_ASSERT_EQUAL_UINT32( 3u, itFlash_OpCallCnt );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Deinit( FLASH_PERIPH_1 ) );
}

/**
 * \brief   A read of the whole OTP area does not raise a fault: it ends with the data or with the reported ECC error
 *          (the OTP area is not written by the test).
 *
 * \par Expected results
 * - Every failed read has the detected ECC error latched; no fault; lines without OTP: ignored.
 */
void It_Flash_Otp_Read_NoFaultResultReported( void )
{
#if defined(IT_FLASH_HAS_OTP)
    flash_Config_t       config;
    flash_DataByte_t     data[ IT_FLASH_OTP_READ_SIZE ];
    flash_EccState_t     eccState;
    flash_RequestState_t readState;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Init( &config ) );

    for ( uint32_t offset = 0u; offset < IT_FLASH_OTP_SIZE; offset += IT_FLASH_OTP_READ_SIZE )
    {
        readState = Flash_Get_Data( FLASH_PERIPH_1, IT_FLASH_OTP_BASE + offset, data, IT_FLASH_OTP_READ_SIZE );

        if ( FLASH_REQUEST_OK != readState )
        {
            TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );
            TEST_ASSERT_BITS_HIGH( FLASH_ERR_ECC_DETECTED, eccState.Error );
        }
        else
        {
            /* Programmed words, no ECC error */
        }
    }

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EccStateClear( FLASH_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Deinit( FLASH_PERIPH_1 ) );
#else
    TEST_IGNORE_MESSAGE( "No OTP area on this line" );
#endif
}

/**
 * \brief   The blank check of every OTP word agrees with its read: a blank (virgin) word is read with the
 *          uncorrectable ECC error, a programmed word without it.
 *
 * \par Expected results
 * - Blank state of a word = its read fails; when every word reads 0xFFFF at least one word is blank (a virgin
 *   word that does not flag the ECC error would make the OTP area not writable); lines without OTP: ignored.
 */
void It_Flash_Otp_BlankCheck_SameAsTheReadError( void )
{
#if defined(IT_FLASH_HAS_OTP)
    flash_Config_t       config;
    flash_FlagState_t    blankState;
    flash_FlagState_t    readFailed;
    flash_FlagState_t    allErased = FLASH_FLAG_ACTIVE;
    flash_DataByte_t     word[ IT_FLASH_OTP_WORD_SIZE ];
    flash_RequestState_t readState;
    uint32_t             blankCnt  = 0u;
    uint32_t             value;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Init( &config ) );

    for ( uint32_t offset = 0u; offset < IT_FLASH_OTP_SIZE; offset += IT_FLASH_OTP_WORD_SIZE )
    {
        blankState = FLASH_FLAG_INACTIVE;
        TEST_ASSERT_EQUAL( FLASH_REQUEST_OK,
                           Flash_Get_BlankState( FLASH_PERIPH_1, IT_FLASH_OTP_BASE + offset, IT_FLASH_OTP_WORD_SIZE, &blankState ) );

        readState  = Flash_Get_Data( FLASH_PERIPH_1, IT_FLASH_OTP_BASE + offset, word, IT_FLASH_OTP_WORD_SIZE );
        readFailed = FLASH_FLAG_INACTIVE;
        value      = (uint32_t)word[ 0 ] | ( (uint32_t)word[ 1 ] << IT_FLASH_BITS_PER_BYTE );

        if ( FLASH_REQUEST_OK != readState )
        {
            readFailed = FLASH_FLAG_ACTIVE;
            blankCnt++;
        }
        else if ( IT_FLASH_ERASED_HALFWORD != value )
        {
            allErased = FLASH_FLAG_INACTIVE;
        }
        else
        {
            /* A programmed word with the value 0xFFFF or a virgin word without the ECC error */
        }

        TEST_ASSERT_EQUAL( readFailed, blankState );
    }

    if (    ( 0u == blankCnt )
         && ( FLASH_FLAG_ACTIVE == allErased ) )
    {
        TEST_FAIL_MESSAGE( "Every OTP word reads 0xFFFF without an ECC error: the blank words are not recognized" );
    }
    else
    {
        /* Blank words recognized or the area is programmed */
    }

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EccStateClear( FLASH_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Deinit( FLASH_PERIPH_1 ) );
#else
    TEST_IGNORE_MESSAGE( "No OTP area on this line" );
#endif
}

/**
 * \brief   The uncorrectable ECC error of a read of a blank OTP word reports the address of a word of the read range
 *          (the module takes the address from the read: the address register of STM32H7A3 / H7B0 / H7B3 reports the
 *          error without the OTP flag, it would decode to the bank 1).
 *
 * \par Expected results
 * - Every failed read reports an address inside its range; ignored when no read fails (the area is programmed)
 *   and on lines without OTP.
 */
void It_Flash_Otp_ReadBlankWord_EccAddressInTheReadRange( void )
{
#if defined(IT_FLASH_HAS_OTP)
    flash_Config_t       config;
    flash_DataByte_t     data[ IT_FLASH_OTP_READ_SIZE ];
    flash_EccState_t     eccState;
    flash_RequestState_t readState;
    flash_Address_t      readAddr;
    uint32_t             errorCnt = 0u;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Init( &config ) );

    for ( uint32_t offset = 0u; offset < IT_FLASH_OTP_SIZE; offset += IT_FLASH_OTP_READ_SIZE )
    {
        readAddr = IT_FLASH_OTP_BASE + offset;
        TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EccStateClear( FLASH_PERIPH_1 ) );

        readState = Flash_Get_Data( FLASH_PERIPH_1, readAddr, data, IT_FLASH_OTP_READ_SIZE );

        if ( FLASH_REQUEST_OK != readState )
        {
            TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );
            TEST_ASSERT_BITS_HIGH( FLASH_ERR_ECC_DETECTED, eccState.Error );
            TEST_ASSERT_GREATER_OR_EQUAL_HEX32( readAddr, eccState.Address );
            TEST_ASSERT_LESS_THAN_HEX32( readAddr + IT_FLASH_OTP_READ_SIZE, eccState.Address );
            errorCnt++;
        }
        else
        {
            /* Programmed words, no ECC error */
        }
    }

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EccStateClear( FLASH_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Deinit( FLASH_PERIPH_1 ) );

    if ( 0u == errorCnt )
    {
        TEST_IGNORE_MESSAGE( "No read of the OTP area reports the ECC error (the whole area is programmed)" );
    }
    else
    {
        /* The address of every reported error was checked */
    }
#else
    TEST_IGNORE_MESSAGE( "No OTP area on this line" );
#endif
}

/**
 * \brief   The ECC error of a read of the user flash reports the address of the flash word read, on every line: the
 *          ECC errors are made by a second programming of flash words of the last sector with one or two more bits
 *          cleared (the data and the ECC bits of both programmings are ANDed - the reference manuals forbid it for an
 *          application, the test does it to get ECC errors on the lines without OTP area); the sector is erased at
 *          the end.
 *
 * \par Expected results
 * - At least one read reports an ECC error; every error has the address of the flash word of the read; a read with
 *   an uncorrectable error fails, the other reads succeed.
 */
void It_Flash_EccOfUserFlash_AddressOfTheRead( void )
{
    flash_AreaInfo_t     lastArea;
    flash_Config_t       config;
    flash_Address_t      sectorAddr;
    flash_Address_t      wordAddr;
    flash_DataByte_t     data[ IT_FLASH_ECC_WORD_CNT * IT_FLASH_WORD_SIZE ];
    flash_DataByte_t     readBack[ IT_FLASH_ECC_READ_SIZE ];
    flash_EccState_t     eccState;
    flash_RequestState_t readState;
    uint32_t             errorCnt = 0u;

    ItFlash_Get_LastUserArea( &lastArea );

    for ( uint32_t byteId = 0u; byteId < sizeof( data ); byteId++ )
    {
        data[ byteId ] = (flash_DataByte_t)( IT_FLASH_ECC_SEED + ( IT_FLASH_ECC_STEP * byteId ) );
    }

    sectorAddr = lastArea.Address + lastArea.Size - lastArea.EraseSize;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );
    config.WindowCount          = 1u;
    config.Windows[ 0 ].Address = sectorAddr;
    config.Windows[ 0 ].Size    = lastArea.EraseSize;
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Init( &config ) );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EraseStart( FLASH_PERIPH_1, sectorAddr, lastArea.EraseSize ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_WriteStart( FLASH_PERIPH_1, sectorAddr, data, sizeof( data ) ) );

    for ( uint32_t wordId = 0u; wordId < IT_FLASH_ECC_WORD_CNT; wordId++ )
    {
        ItFlash_Program_Again( lastArea.Bank,
                               sectorAddr + ( wordId * IT_FLASH_WORD_SIZE ),
                               &data[ wordId * IT_FLASH_WORD_SIZE ],
                               wordId );
    }

    for ( uint32_t wordId = 0u; wordId < IT_FLASH_ECC_WORD_CNT; wordId++ )
    {
        wordAddr = sectorAddr + ( wordId * IT_FLASH_WORD_SIZE );
        TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EccStateClear( FLASH_PERIPH_1 ) );

        readState = Flash_Get_Data( FLASH_PERIPH_1, wordAddr + IT_FLASH_ECC_READ_OFFSET, readBack, sizeof( readBack ) );

        TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );

        if ( FLASH_ERR_NONE != eccState.Error )
        {
            TEST_ASSERT_EQUAL_HEX32( wordAddr, eccState.Address );
            errorCnt++;
        }
        else
        {
            /* The second programming made no ECC error in this flash word */
        }

        if ( 0u != ( eccState.Error & FLASH_ERR_ECC_DETECTED ) )
        {
            TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, readState );
        }
        else
        {
            TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, readState );
        }
    }

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EccStateClear( FLASH_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EraseStart( FLASH_PERIPH_1, sectorAddr, lastArea.EraseSize ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Deinit( FLASH_PERIPH_1 ) );

    TEST_ASSERT_GREATER_THAN_UINT32( 0u, errorCnt );
}

/**
 * \brief   The default configuration of the real device is the blocking style without access windows (STM32H7 has
 *          no high-cycle data flash).
 *
 * \par Expected results
 * - Blocking style, no window.
 */
void It_Flash_Get_DefaultConfig_RealDevice_NoWindow( void )
{
    flash_Config_t config;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( FLASH_STYLE_BLOCKING, config.OperationStyle );
    TEST_ASSERT_EQUAL_UINT8( 0u, config.WindowCount );
}

/**
 * \brief   The real device reports TrustZone inactive and refuses the configuration of the areas (no reset).
 *
 * \par Expected results
 * - FLASH_FUNCTION_INACTIVE; Flash_Set_AreaSize(), Flash_Get_ConfigState() and Flash_Set_ConfigApply() refused.
 */
void It_Flash_TrustZoneAndAreaConfiguration_RealDevice_NotAvailable( void )
{
    flash_Config_t         config;
    flash_TrustZoneState_t state;
    flash_ConfigState_t    configState;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Init( &config ) );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_TrustZoneState( &state ) );
    TEST_ASSERT_EQUAL( FLASH_FUNCTION_INACTIVE, state.TzState );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_AreaSize( FLASH_PERIPH_1, FLASH_AREA_DATA, IT_FLASH_SECTOR_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_ConfigState( FLASH_PERIPH_1, &configState ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_ConfigApply( FLASH_PERIPH_1 ) );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Deinit( FLASH_PERIPH_1 ) );
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * Finds the user flash area with the highest address (the end of the last bank).
 *
 * \param lastArea [out]: Description of the area
 */
static void ItFlash_Get_LastUserArea( flash_AreaInfo_t * const lastArea )
{
    flash_AreaId_t   areaCount = 0u;
    flash_AreaInfo_t area;

    lastArea->Type        = FLASH_AREA_USER;
    lastArea->Bank        = 0u;
    lastArea->Address     = 0u;
    lastArea->Size        = 0u;
    lastArea->EraseSize   = 0u;
    lastArea->ProgramSize = 0u;
    lastArea->Endurance   = 0u;
    lastArea->Attributes  = FLASH_AREA_ATTR_NONE;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaCount( FLASH_PERIPH_1, &areaCount ) );

    for ( flash_AreaId_t areaId = 0u; areaId < areaCount; areaId++ )
    {
        TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaInfo( FLASH_PERIPH_1, areaId, &area ) );

        if ( FLASH_AREA_USER != area.Type )
        {
            /* Not a user flash area */
        }
        else if ( lastArea->Address <= area.Address )
        {
            *lastArea = area;
        }
        else
        {
            /* User flash area of a lower address */
        }
    }

    TEST_ASSERT_GREATER_THAN_UINT32( 0u, lastArea->Size );
}

/**
 * Fills the test data with a pattern.
 *
 * \param data [out]: \ref IT_FLASH_TEST_SIZE bytes
 * \param seed: First value of the pattern
 */
static void ItFlash_Fill( flash_DataByte_t * const data, uint32_t seed )
{
    for ( uint32_t byteId = 0u; byteId < IT_FLASH_TEST_SIZE; byteId++ )
    {
        data[ byteId ] = (flash_DataByte_t)( seed + byteId );
    }
}

/**
 * Programs a flash word of the user flash a second time by the controller functions of the module (Flash_Hw.h): the
 * data of the first programming with more bits cleared (the lowest set bits) in one of its 32-bit words - the 32-bit
 * word wordId modulo the words of a flash word, one bit plus one per full round of the flash word.
 *
 * \param bank: Bank of the flash word
 * \param address: Address of the flash word
 * \param data: Data of the first programming (one flash word)
 * \param wordId: Number of the flash word in the ECC test
 */
static void ItFlash_Program_Again( flash_BankId_t bank,
                                   flash_Address_t address,
                                   const flash_DataByte_t * const data,
                                   uint32_t wordId )
{
    uint32_t words[ FLASH_HW_FLASHWORD_WORD_CNT ];
    uint32_t target = wordId % FLASH_HW_FLASHWORD_WORD_CNT;

    for ( uint32_t wordIdx = 0u; wordIdx < FLASH_HW_FLASHWORD_WORD_CNT; wordIdx++ )
    {
        words[ wordIdx ] = 0u;

        for ( uint32_t byteIdx = 0u; byteIdx < IT_FLASH_BYTES_PER_WORD; byteIdx++ )
        {
            words[ wordIdx ] |= (uint32_t)data[ ( wordIdx * IT_FLASH_BYTES_PER_WORD ) + byteIdx ]
                                << ( IT_FLASH_BITS_PER_BYTE * byteIdx );
        }
    }

    for ( uint32_t clearCnt = 0u; clearCnt <= ( wordId / FLASH_HW_FLASHWORD_WORD_CNT ); clearCnt++ )
    {
        words[ target ] &= ( words[ target ] - 1u );                   /* clears the lowest set bit */
    }

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Hw_Unlock( bank ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Hw_Start_Program( bank ) );

    Flash_Hw_Program_FlashWord( address, words );

    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_NONE, Flash_Hw_Wait_Ready( bank ) );

    Flash_Hw_Stop_Program( bank );
    Flash_Hw_Lock( bank );
}

/**
 * Waits until the operation started in the interrupt style is finished (the operation state is not busy).
 */
static void ItFlash_Wait_Operation( void )
{
    flash_OperationState_t state = FLASH_STATE_BUSY;

    for ( uint32_t waitCnt = 0u;
          ( IT_FLASH_WAIT_CNT_MAX > waitCnt ) &&
          ( FLASH_STATE_BUSY     == state   );
          waitCnt++ )
    {
        TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationState( FLASH_PERIPH_1, &state ) );
    }

    TEST_ASSERT_NOT_EQUAL( FLASH_STATE_BUSY, state );
}

/**
 * End of operation callback of the interrupt style (called from the flash interrupt).
 *
 * \param periphId: Controller
 * \param operation: Finished operation
 * \param address: Start address of the operation
 * \param size: Size of the operation in bytes
 * \param error: Error mask of the operation
 */
static void ItFlash_OperationCallback( flash_PeriphId_t periphId,
                                       flash_OperationType_t operation,
                                       flash_Address_t address,
                                       flash_Size_t size,
                                       flash_Error_t error )
{
    (void)periphId;
    (void)operation;
    (void)address;
    (void)size;

    itFlash_OpError = error;
    itFlash_OpCallCnt++;
}
