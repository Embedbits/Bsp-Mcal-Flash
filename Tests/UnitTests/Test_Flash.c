/**
 * \author Mr.Nobody
 * \file Test_Flash.c
 * \ingroup Flash
 * \brief Unit tests of the internal flash memory controller (FLASH) module (STM32C0).
 *
 * All Flash sources are compiled unchanged. The registers of the flash controller are emulated by RegMem, the flash
 * memory (user flash, OTP, flash size word) by Ut_FlashMem.c at the addresses of the MCU, the Rcc and Nvic modules are
 * mocked by CMock (strict: a call without an expectation fails the test).
 *
 * The behaviour of the controller is emulated by one HW model of RegMem, active in every test (\ref UtFlash_HwModel):
 * - FLASH_SR: the flags are write 1 to clear (a reserved bit marks the value written by the model, a value without it
 *   was written by the module), BSY1 / CFGBSY and the error flags are set by the tests.
 * - FLASH_KEYR: the second key clears FLASH_CR.LOCK (unless the test keeps the lock).
 * - FLASH_CR.STRT: the page selected by PNB is erased in the emulated memory at once and STRT is cleared.
 * - Error injection: the error flags of a test are raised at the start of a given page erase or of the programming.
 * A double word write is stored by the module directly in the emulated memory, its end is immediate.
 *
 * The tests run serially (the model is evaluated after every store to the registers). Every test runs on all STM32C0
 * lines (the size of the user flash and the page field width come from the CMSIS device header).
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "RegMem.h"                         /* Register memory emulation      */
#include "Ut_FlashMem.h"                    /* Flash memory emulation         */
#include "Flash_Port.h"                     /* Module under test              */
#include "MockRcc_Port.h"                   /* RCC module mock                */
#include "MockNvic_Port.h"                  /* NVIC module mock               */
#include "Stm32.h"                          /* STM32 registers definition     */
#include <string.h>                         /* Test data handling             */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Expected version of the module */
#define UT_FLASH_VERSION_MAJOR              ( 1u )
#define UT_FLASH_VERSION_MINOR              ( 0u )
#define UT_FLASH_VERSION_PATCH              ( 0u )

/** Value of the mapped flash memory emulation */
#define UT_FLASH_MEM_MAPPED                 ( 1u )

/** Count of the areas (user flash, OTP) and their index */
#define UT_FLASH_AREA_CNT                   ( 2u )
#define UT_FLASH_AREA_ID_USER               ( 0u )
#define UT_FLASH_AREA_ID_OTP                ( 1u )

/** Page (erase unit) of the user flash */
#define UT_FLASH_PAGE_SIZE                  ( 0x800u )

/** Double word (program unit) */
#define UT_FLASH_DWORD_SIZE                 ( 8u )

/** Guaranteed erase cycles of a page */
#define UT_FLASH_ENDURANCE                  ( 10000u )

/** OTP area */
#define UT_FLASH_OTP_ADDR                   ( 0x1FFF7000u )
#define UT_FLASH_OTP_SIZE                   ( 0x400u )

/** Size of the user flash with the erased flash size word (default of the line) */
#define UT_FLASH_USER_SIZE                  ( (uint32_t)FLASH_SIZE_DEFAULT )

/** Count of the pages of the user flash */
#define UT_FLASH_PAGE_CNT                   ( UT_FLASH_USER_SIZE / UT_FLASH_PAGE_SIZE )

/** Count of the pages that FLASH_CR.PNB can select */
#define UT_FLASH_PNB_PAGE_CNT               ( ( FLASH_CR_PNB_Msk >> FLASH_CR_PNB_Pos ) + 1u )

/** Flash size word of a small device (16 KB) and the size above every line */
#define UT_FLASH_SIZE_KB_SMALL              ( 16u )
#define UT_FLASH_SIZE_KB_HUGE               ( 0xFFFEu )
#define UT_FLASH_SIZE_KB_CLEARED            ( 0x0000u )
#define UT_FLASH_KB                         ( 1024u )

/** Access window of the tests: the last pages of the user flash */
#define UT_FLASH_WINDOW_PAGES               ( 4u )
#define UT_FLASH_WINDOW_SIZE                ( UT_FLASH_WINDOW_PAGES * UT_FLASH_PAGE_SIZE )
#define UT_FLASH_WINDOW_ADDR                ( FLASH_BASE + UT_FLASH_USER_SIZE - UT_FLASH_WINDOW_SIZE )
#define UT_FLASH_WINDOW_FIRST_PAGE          ( UT_FLASH_PAGE_CNT - UT_FLASH_WINDOW_PAGES )

/** Count of pages / double words used by the multi-unit tests */
#define UT_FLASH_TWO_UNITS                  ( 2u )
#define UT_FLASH_THREE_UNITS                ( 3u )

/** Reset value of FLASH_CR (LOCK, OPTLOCK) */
#define UT_FLASH_CR_RESET                   ( FLASH_CR_LOCK | FLASH_CR_OPTLOCK )

/** Reserved bit of FLASH_SR that marks the value written by the HW model */
#define UT_FLASH_SR_MODEL_MARK              ( 0x80000000u )

/** Write 1 to clear flags of FLASH_SR */
#define UT_FLASH_SR_W1C                     ( FLASH_SR_EOP     | FLASH_SR_OPERR   | FLASH_SR_PROGERR | \
                                              FLASH_SR_WRPERR  | FLASH_SR_PGAERR  | FLASH_SR_SIZERR  | \
                                              FLASH_SR_PGSERR  | FLASH_SR_MISERR  | FLASH_SR_FASTERR | \
                                              FLASH_SR_RDERR   | FLASH_SR_OPTVERR )

/** Second key of the unlock sequence */
#define UT_FLASH_KEY2                       ( 0xCDEF89ABu )

/** Key register after the model took a key */
#define UT_FLASH_KEY_NONE                   ( 0u )

/** Erase index without an injected error */
#define UT_FLASH_NO_ERROR_UNIT              ( 0xFFFFFFFFu )

/** Count of the erased pages recorded by the model */
#define UT_FLASH_ERASED_PAGES_MAX           ( 8u )

/** Priority of the flash interrupt used by the tests */
#define UT_FLASH_IRQ_PRIO                   ( 2u )

/** Length of the test data and the offsets used by the tests */
#define UT_FLASH_DATA_LEN                   ( 32u )
#define UT_FLASH_SHORT_LEN                  ( 16u )
#define UT_FLASH_ODD_OFFSET                 ( 3u )
#define UT_FLASH_ODD_LEN                    ( 10u )
#define UT_FLASH_HALF_DWORD                 ( 4u )
#define UT_FLASH_SEED                       ( 0x5Au )
#define UT_FLASH_SEED_OTP                   ( 0xA3u )

/** Programmed byte values */
#define UT_FLASH_BYTE_PROGRAMMED            ( 0x00u )
#define UT_FLASH_BYTE_ONE_BIT               ( 0xFEu )

/** Bits of a byte and bytes of a word */
#define UT_FLASH_BITS_PER_BYTE              ( 8u )
#define UT_FLASH_BYTES_PER_WORD             ( 4u )

/** Count of the calls of a callback */
#define UT_FLASH_CALLS_NONE                 ( 0u )
#define UT_FLASH_CALLS_ONCE                 ( 1u )

/** Value of the output preset by a test (must stay unchanged) */
#define UT_FLASH_SENTINEL                   ( 0xA5A5A5A5u )

/* ========================== LOCAL VARIABLES =============================== */

/** Flags of FLASH_SR held by the emulated controller (busy and write 1 to clear flags) */
static uint32_t utFlash_HwFlags;

/** Value of FLASH_SR the model wrote last */
static uint32_t utFlash_SrSeen;

/** The key sequence does not clear the lock */
static flash_FunctionState_t utFlash_LockKept;

/** FLASH_CR.PNB does not take the written value */
static flash_FunctionState_t utFlash_PnbNotKept;

/** FLASH_CR.PG does not take the written value */
static flash_FunctionState_t utFlash_PgNotKept;

/** Count of the second keys written (unlock attempts) */
static uint32_t utFlash_UnlockCnt;

/** Count of the started page erases and the erased pages */
static uint32_t utFlash_EraseCnt;
static uint32_t utFlash_ErasedPages[UT_FLASH_ERASED_PAGES_MAX];

/** Count of the programming starts (rising FLASH_CR.PG) and the last seen state of PG */
static uint32_t utFlash_ProgramCnt;
static uint32_t utFlash_PgPrev;

/** Injected error: flags, page erase index that raises them, raise them at the programming start */
static uint32_t              utFlash_ErrorFlags;
static uint32_t              utFlash_ErrorAtErase;
static flash_FunctionState_t utFlash_ErrorAtProgram;

/** Set BSY1 at the start of a page erase (the erase never finishes) */
static flash_FunctionState_t utFlash_BusyAtErase;

/** Interrupt handler registered by the module */
static nvic_IsrCallback_t utFlash_Isr;

/** Operation callback record */
static uint32_t              utFlash_CbCnt;
static flash_OperationType_t utFlash_CbOperation;
static flash_Address_t       utFlash_CbAddress;
static flash_Size_t          utFlash_CbSize;
static flash_Error_t         utFlash_CbError;

/* ======================= FORWARD DECLARATIONS ============================= */

static void                 UtFlash_HwModel             ( void );
static void                 UtFlash_Set_HwFlags         ( uint32_t flags );
static flash_Config_t       UtFlash_Get_Config          ( flash_OperationStyle_t style,
                                                          flash_Address_t windowAddress,
                                                          flash_Size_t windowSize );
static void                 UtFlash_Init_Config         ( const flash_Config_t * const config );
static void                 UtFlash_Init_Style          ( flash_OperationStyle_t style,
                                                          flash_Address_t windowAddress,
                                                          flash_Size_t windowSize );
static void                 UtFlash_Init_Window         ( void );
static void                 UtFlash_Fill                ( flash_DataByte_t * const data,
                                                          uint32_t dataLen,
                                                          uint8_t seed );
static void                 UtFlash_Fill_Memory         ( flash_Address_t address,
                                                          uint32_t size,
                                                          flash_DataByte_t value );
static flash_OperationState_t UtFlash_Get_State         ( void );
static flash_Error_t        UtFlash_Get_Error           ( void );
static void                 UtFlash_OperationCallback   ( flash_PeriphId_t periphId,
                                                          flash_OperationType_t operation,
                                                          flash_Address_t address,
                                                          flash_Size_t size,
                                                          flash_Error_t error );
static nvic_RequestState_t  UtFlash_NvicSetHandlerStub  ( nvic_PeriphIrqList_t irqId,
                                                          const nvic_IsrCallback_t irqHandler,
                                                          int callCnt );
static void                 UtFlash_Check_Erase         ( flash_Address_t address,
                                                          flash_Size_t size,
                                                          flash_Error_t error );

/* ============================ TEST FIXTURE ================================ */

void setUp( void )
{
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_MEM_MAPPED, UtFlashMem_Reset() );
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Reset() );

    FLASH->CR = UT_FLASH_CR_RESET;

    utFlash_HwFlags        = 0u;
    utFlash_SrSeen         = 0u;
    utFlash_LockKept       = FLASH_FUNCTION_INACTIVE;
    utFlash_PnbNotKept     = FLASH_FUNCTION_INACTIVE;
    utFlash_PgNotKept      = FLASH_FUNCTION_INACTIVE;
    utFlash_UnlockCnt      = 0u;
    utFlash_EraseCnt       = 0u;
    utFlash_ProgramCnt     = 0u;
    utFlash_PgPrev         = 0u;
    utFlash_ErrorFlags     = 0u;
    utFlash_ErrorAtErase   = UT_FLASH_NO_ERROR_UNIT;
    utFlash_ErrorAtProgram = FLASH_FUNCTION_INACTIVE;
    utFlash_BusyAtErase    = FLASH_FUNCTION_INACTIVE;
    utFlash_Isr            = FLASH_NULL_PTR;
    utFlash_CbCnt          = UT_FLASH_CALLS_NONE;
    utFlash_CbOperation    = FLASH_OPERATION_NONE;
    utFlash_CbAddress      = 0u;
    utFlash_CbSize         = 0u;
    utFlash_CbError        = FLASH_ERR_NONE;

    (void)memset( utFlash_ErasedPages, 0, sizeof( utFlash_ErasedPages ) );

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtFlash_HwModel ) );
}


void tearDown( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelInactive() );
}

/* ========================== MODULE AND MEMORY MAP ========================= */

/**
 * \brief The module version is returned with the fields populated.
 * \par Expected results
 * Major / minor / patch fields hold the compiled-in version.
 */
void Ut_Flash_Get_ModuleVersion_ReturnVersion( void )
{
    const flash_ModuleVersion_t version = Flash_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( UT_FLASH_VERSION_MAJOR, version.Major );
    TEST_ASSERT_EQUAL_UINT8( UT_FLASH_VERSION_MINOR, version.Minor );
    TEST_ASSERT_EQUAL_UINT8( UT_FLASH_VERSION_PATCH, version.Patch );
}


/**
 * \brief The device has two areas: the user flash and the OTP area (no data flash), also without the initialization.
 * \par Expected results
 * FLASH_REQUEST_OK, count 2.
 */
void Ut_Flash_Get_AreaCount_UserAndOtp_TwoAreas( void )
{
    flash_AreaId_t areaCount = 0u;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaCount( FLASH_PERIPH_1, &areaCount ) );
    TEST_ASSERT_EQUAL_UINT8( UT_FLASH_AREA_CNT, areaCount );
}


/**
 * \brief The areas with the erased flash size word: the user flash has the default size of the line.
 * \par Expected results
 * - User flash: bank 0 at FLASH_BASE, FLASH_SIZE_DEFAULT bytes, 2 KB pages, double words, 10000 cycles, erase required.
 * - OTP: 1 KB at 0x1FFF7000, no erase, double words, write once.
 */
void Ut_Flash_Get_AreaInfo_SizeWordErased_DefaultSizeOfTheLine( void )
{
    flash_AreaInfo_t areaInfo;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaInfo( FLASH_PERIPH_1, UT_FLASH_AREA_ID_USER, &areaInfo ) );
    TEST_ASSERT_EQUAL( FLASH_AREA_USER, areaInfo.Type );
    TEST_ASSERT_EQUAL_UINT8( 0u, areaInfo.Bank );
    TEST_ASSERT_EQUAL_HEX32( FLASH_BASE, areaInfo.Address );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_USER_SIZE, areaInfo.Size );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_PAGE_SIZE, areaInfo.EraseSize );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_DWORD_SIZE, areaInfo.ProgramSize );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_ENDURANCE, areaInfo.Endurance );
    TEST_ASSERT_EQUAL_HEX32( FLASH_AREA_ATTR_ERASE_REQUIRED, areaInfo.Attributes );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaInfo( FLASH_PERIPH_1, UT_FLASH_AREA_ID_OTP, &areaInfo ) );
    TEST_ASSERT_EQUAL( FLASH_AREA_OTP, areaInfo.Type );
    TEST_ASSERT_EQUAL_UINT8( 0u, areaInfo.Bank );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_OTP_ADDR, areaInfo.Address );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_OTP_SIZE, areaInfo.Size );
    TEST_ASSERT_EQUAL_HEX32( 0u, areaInfo.EraseSize );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_DWORD_SIZE, areaInfo.ProgramSize );
    TEST_ASSERT_EQUAL_UINT32( 0u, areaInfo.Endurance );
    TEST_ASSERT_EQUAL_HEX32( FLASH_AREA_ATTR_WRITE_ONCE, areaInfo.Attributes );
}


/**
 * \brief A programmed flash size word gives the size of the user flash, a cleared word the default size.
 * \par Expected results
 * 16 KB for the word 16, FLASH_SIZE_DEFAULT for the word 0x0000.
 */
void Ut_Flash_Get_AreaInfo_SizeWordProgrammed_UsedForUserSize( void )
{
    flash_AreaInfo_t areaInfo;

    UtFlashMem_Set_SizeKb( UT_FLASH_SIZE_KB_SMALL );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaInfo( FLASH_PERIPH_1, UT_FLASH_AREA_ID_USER, &areaInfo ) );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_SIZE_KB_SMALL * UT_FLASH_KB, areaInfo.Size );

    UtFlashMem_Set_SizeKb( UT_FLASH_SIZE_KB_CLEARED );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaInfo( FLASH_PERIPH_1, UT_FLASH_AREA_ID_USER, &areaInfo ) );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_USER_SIZE, areaInfo.Size );
}


/**
 * \brief A flash size word above the pages that FLASH_CR.PNB can select is limited to them.
 * \par Expected results
 * The size of the user flash is the count of the PNB pages times 2 KB (an erase never selects a wrong page).
 */
void Ut_Flash_Get_AreaInfo_SizeAbovePageField_LimitedToPnbPages( void )
{
    flash_AreaInfo_t areaInfo;

    UtFlashMem_Set_SizeKb( UT_FLASH_SIZE_KB_HUGE );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaInfo( FLASH_PERIPH_1, UT_FLASH_AREA_ID_USER, &areaInfo ) );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_PNB_PAGE_CNT * UT_FLASH_PAGE_SIZE, areaInfo.Size );
}


/**
 * \brief The area count refuses an invalid controller and a FLASH_NULL_PTR pointer.
 * \par Expected results
 * FLASH_REQUEST_ERROR, the output is not written.
 */
void Ut_Flash_Get_AreaCount_InvalidParameters_ReturnError( void )
{
    flash_AreaId_t areaCount = UT_FLASH_AREA_CNT + 1u;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_AreaCount( FLASH_PERIPH_CNT, &areaCount ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_AreaCount( FLASH_PERIPH_1, FLASH_NULL_PTR ) );
    TEST_ASSERT_EQUAL_UINT8( UT_FLASH_AREA_CNT + 1u, areaCount );
}


/**
 * \brief The area description refuses an invalid controller, area and a FLASH_NULL_PTR pointer.
 * \par Expected results
 * FLASH_REQUEST_ERROR for each of them.
 */
void Ut_Flash_Get_AreaInfo_InvalidParameters_ReturnError( void )
{
    flash_AreaInfo_t areaInfo;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_AreaInfo( FLASH_PERIPH_CNT, UT_FLASH_AREA_ID_USER, &areaInfo ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_AreaInfo( FLASH_PERIPH_1, UT_FLASH_AREA_CNT, &areaInfo ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_AreaInfo( FLASH_PERIPH_1, UT_FLASH_AREA_ID_USER, FLASH_NULL_PTR ) );
}

/* ============================ CONFIGURATION =============================== */

/**
 * \brief The default configuration: blocking style, priority 0, no callbacks, no access window.
 * \par Expected results
 * FLASH_REQUEST_OK and the default values; FLASH_NULL_PTR pointer: FLASH_REQUEST_ERROR.
 */
void Ut_Flash_Get_DefaultConfig_BlockingWithoutWindows( void )
{
    flash_Config_t config;

    (void)memset( &config, (int)UT_FLASH_SEED, sizeof( config ) );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( FLASH_PERIPH_1, config.PeriphId );
    TEST_ASSERT_EQUAL( FLASH_STYLE_BLOCKING, config.OperationStyle );
    TEST_ASSERT_EQUAL_UINT8( 0u, config.IrqPrio );
    TEST_ASSERT_EQUAL_UINT8( 0u, config.WindowCount );
    TEST_ASSERT_NULL( config.OperationCallback );
    TEST_ASSERT_NULL( config.ErrorCallback );

    for( uint32_t windowId = 0u; FLASH_WINDOW_MAX > windowId; windowId++ )
    {
        TEST_ASSERT_EQUAL_HEX32( 0u, config.Windows[windowId].Address );
        TEST_ASSERT_EQUAL_HEX32( 0u, config.Windows[windowId].Size );
    }

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_DefaultConfig( FLASH_NULL_PTR ) );
}

/* =========================== INITIALIZATION =============================== */

/**
 * \brief Flash_Init() with the default configuration requests the clock, locks the control register, clears the flags.
 *
 * \details Error flags and the end of operation flag are pending before the initialization, the lock is cleared.
 *
 * \par Expected results
 * Rcc_Set_PeriphActive( RCC_PERIPH_FLASH ) once, FLASH_REQUEST_OK, FLASH_CR.LOCK set, no flag pending, the module is
 * initialized.
 */
void Ut_Flash_Init_DefaultConfig_EnablesClockLocksAndClearsFlags( void )
{
    flash_FlagState_t periphState = FLASH_FLAG_INACTIVE;

    UtFlash_Set_HwFlags( FLASH_SR_EOP | FLASH_SR_WRPERR | FLASH_SR_PGSERR );
    FLASH->CR = 0u;

    UtFlash_Init_Style( FLASH_STYLE_BLOCKING, UT_FLASH_WINDOW_ADDR, UT_FLASH_WINDOW_SIZE );

    TEST_ASSERT_EQUAL_HEX32( FLASH_CR_LOCK, FLASH->CR & FLASH_CR_LOCK );
    TEST_ASSERT_EQUAL_HEX32( 0u, utFlash_HwFlags );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_PeriphState( FLASH_PERIPH_1, &periphState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_ACTIVE, periphState );
}


/**
 * \brief Flash_Init() fails when the flash interface clock can not be enabled.
 * \par Expected results
 * FLASH_REQUEST_ERROR, the module is not initialized, the flags are not cleared.
 */
void Ut_Flash_Init_RccFails_ReturnErrorNotInitialized( void )
{
    flash_Config_t    config      = UtFlash_Get_Config( FLASH_STYLE_BLOCKING,
                                                        UT_FLASH_WINDOW_ADDR,
                                                        UT_FLASH_WINDOW_SIZE );
    flash_FlagState_t periphState = FLASH_FLAG_ACTIVE;

    UtFlash_Set_HwFlags( FLASH_SR_WRPERR );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_FLASH, RCC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_PeriphState( FLASH_PERIPH_1, &periphState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_INACTIVE, periphState );
    TEST_ASSERT_EQUAL_HEX32( FLASH_SR_WRPERR, utFlash_HwFlags );
}


/**
 * \brief Flash_Init() refuses an invalid configuration and a second initialization without the clock request.
 * \par Expected results
 * FLASH_REQUEST_ERROR for FLASH_NULL_PTR, an invalid controller, style and window count and for the second
 * initialization, the Rcc module is called only by the first valid initialization.
 */
void Ut_Flash_Init_InvalidConfig_ReturnErrorWithoutRcc( void )
{
    flash_Config_t config = UtFlash_Get_Config( FLASH_STYLE_BLOCKING, UT_FLASH_WINDOW_ADDR, UT_FLASH_WINDOW_SIZE );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( FLASH_NULL_PTR ) );

    config.PeriphId = FLASH_PERIPH_CNT;
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );
    config.PeriphId = FLASH_PERIPH_1;

    config.OperationStyle = (flash_OperationStyle_t)( FLASH_STYLE_INTERRUPT + 1u );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );
    config.OperationStyle = FLASH_STYLE_BLOCKING;

    config.WindowCount = FLASH_WINDOW_MAX + 1u;
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );
    config.WindowCount = 1u;

    UtFlash_Init_Config( &config );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );
}


/**
 * \brief Flash_Init() refuses an access window that is not inside one area or not aligned to its unit.
 * \par Expected results
 * FLASH_REQUEST_ERROR without the clock request for: size 0, start not aligned to the page, size not a multiple of the
 * page, outside of the user flash, OTP window not aligned to the double word.
 */
void Ut_Flash_Init_InvalidWindow_ReturnErrorWithoutRcc( void )
{
    flash_Config_t config = UtFlash_Get_Config( FLASH_STYLE_BLOCKING, UT_FLASH_WINDOW_ADDR, 0u );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );

    config = UtFlash_Get_Config( FLASH_STYLE_BLOCKING, UT_FLASH_WINDOW_ADDR + UT_FLASH_DWORD_SIZE, UT_FLASH_PAGE_SIZE );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );

    config = UtFlash_Get_Config( FLASH_STYLE_BLOCKING, UT_FLASH_WINDOW_ADDR, UT_FLASH_PAGE_SIZE + UT_FLASH_DWORD_SIZE );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );

    config = UtFlash_Get_Config( FLASH_STYLE_BLOCKING, FLASH_BASE + UT_FLASH_USER_SIZE, UT_FLASH_PAGE_SIZE );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );

    config = UtFlash_Get_Config( FLASH_STYLE_BLOCKING, UT_FLASH_OTP_ADDR + UT_FLASH_HALF_DWORD, UT_FLASH_DWORD_SIZE );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );
}


/**
 * \brief Flash_Init() accepts the windows of the user flash pages and of the OTP double words.
 * \par Expected results
 * FLASH_REQUEST_OK with three windows: user pages, the whole OTP, one OTP double word.
 */
void Ut_Flash_Init_ValidWindows_UserPagesAndOtpAccepted( void )
{
    flash_Config_t config = UtFlash_Get_Config( FLASH_STYLE_BLOCKING, UT_FLASH_WINDOW_ADDR, UT_FLASH_WINDOW_SIZE );

    config.Windows[1].Address = UT_FLASH_OTP_ADDR;
    config.Windows[1].Size    = UT_FLASH_OTP_SIZE;
    config.Windows[UT_FLASH_TWO_UNITS].Address = UT_FLASH_OTP_ADDR + UT_FLASH_DWORD_SIZE;
    config.Windows[UT_FLASH_TWO_UNITS].Size    = UT_FLASH_DWORD_SIZE;
    config.WindowCount        = UT_FLASH_THREE_UNITS;

    UtFlash_Init_Config( &config );
}


/**
 * \brief Flash_Deinit() locks the control register and deinitializes the module, the clock stays enabled.
 * \par Expected results
 * FLASH_REQUEST_OK, FLASH_CR.LOCK set (cleared before), no Rcc call, the module is not initialized.
 */
void Ut_Flash_Deinit_Initialized_LocksAndDeactivates( void )
{
    flash_FlagState_t periphState = FLASH_FLAG_ACTIVE;

    UtFlash_Init_Window();
    FLASH->CR = 0u;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Deinit( FLASH_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_CR_LOCK, FLASH->CR & FLASH_CR_LOCK );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_PeriphState( FLASH_PERIPH_1, &periphState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_INACTIVE, periphState );
}


/**
 * \brief Flash_Deinit() refuses an invalid controller and a module that is not initialized.
 * \par Expected results
 * FLASH_REQUEST_ERROR.
 */
void Ut_Flash_Deinit_InvalidOrNotInitialized_ReturnError( void )
{
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Deinit( FLASH_PERIPH_1 ) );

    UtFlash_Init_Window();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Deinit( FLASH_PERIPH_CNT ) );
}


/**
 * \brief The module state refuses an invalid controller and a FLASH_NULL_PTR pointer, it reads inactive before the
 *        initialization.
 * \par Expected results
 * FLASH_REQUEST_ERROR for the invalid parameters, FLASH_FLAG_INACTIVE before the initialization.
 */
void Ut_Flash_Get_PeriphState_InvalidParameters_ReturnError( void )
{
    flash_FlagState_t periphState = FLASH_FLAG_ACTIVE;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_PeriphState( FLASH_PERIPH_CNT, &periphState ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_PeriphState( FLASH_PERIPH_1, FLASH_NULL_PTR ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_PeriphState( FLASH_PERIPH_1, &periphState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_INACTIVE, periphState );
}

/* ========================== READ AND BLANK CHECK ========================== */

/**
 * \brief Flash_Get_Data() copies bytes of the user flash and of the OTP area at any alignment.
 * \par Expected results
 * FLASH_REQUEST_OK, the buffers equal the preset memory.
 */
void Ut_Flash_Get_Data_UserFlashAndOtp_CopiesBytes( void )
{
    flash_DataByte_t expected[UT_FLASH_ODD_LEN];
    flash_DataByte_t data[UT_FLASH_ODD_LEN];

    UtFlash_Init_Window();

    UtFlash_Fill( expected, UT_FLASH_ODD_LEN, UT_FLASH_SEED );
    (void)memcpy( (void *)(uintptr_t)( UT_FLASH_WINDOW_ADDR + UT_FLASH_ODD_OFFSET ), expected, UT_FLASH_ODD_LEN );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_Data( FLASH_PERIPH_1,
                                                         UT_FLASH_WINDOW_ADDR + UT_FLASH_ODD_OFFSET,
                                                         data,
                                                         UT_FLASH_ODD_LEN ) );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( expected, data, UT_FLASH_ODD_LEN );

    UtFlash_Fill( expected, UT_FLASH_ODD_LEN, UT_FLASH_SEED_OTP );
    (void)memcpy( (void *)(uintptr_t)( UT_FLASH_OTP_ADDR + UT_FLASH_ODD_OFFSET ), expected, UT_FLASH_ODD_LEN );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_Data( FLASH_PERIPH_1,
                                                         UT_FLASH_OTP_ADDR + UT_FLASH_ODD_OFFSET,
                                                         data,
                                                         UT_FLASH_ODD_LEN ) );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( expected, data, UT_FLASH_ODD_LEN );
}


/**
 * \brief Flash_Get_Data() refuses invalid requests.
 * \par Expected results
 * FLASH_REQUEST_ERROR without the initialization, for an invalid controller, FLASH_NULL_PTR, size 0, a range outside of
 * the areas and a range over the end of the user flash.
 */
void Ut_Flash_Get_Data_InvalidParameters_ReturnError( void )
{
    flash_DataByte_t data[UT_FLASH_DWORD_SIZE];

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_Data( FLASH_PERIPH_1, FLASH_BASE, data, UT_FLASH_DWORD_SIZE ) );

    UtFlash_Init_Window();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_Data( FLASH_PERIPH_CNT, FLASH_BASE, data, UT_FLASH_DWORD_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_Data( FLASH_PERIPH_1, FLASH_BASE, FLASH_NULL_PTR, UT_FLASH_DWORD_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_Data( FLASH_PERIPH_1, FLASH_BASE, data, 0u ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_Data( FLASH_PERIPH_1,
                                                            FLASH_BASE + UT_FLASH_USER_SIZE,
                                                            data,
                                                            UT_FLASH_DWORD_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_Data( FLASH_PERIPH_1,
                                                            FLASH_BASE + UT_FLASH_USER_SIZE - UT_FLASH_HALF_DWORD,
                                                            data,
                                                            UT_FLASH_DWORD_SIZE ) );
}


/**
 * \brief Flash_Get_BlankState() reports an erased range and a range with one programmed bit.
 * \par Expected results
 * Erased user range and OTP range: FLASH_FLAG_ACTIVE; the last byte 0xFE / an OTP byte 0x00: FLASH_FLAG_INACTIVE.
 */
void Ut_Flash_Get_BlankState_ErasedAndWritten_ReportsBlank( void )
{
    flash_FlagState_t blankState = FLASH_FLAG_INACTIVE;

    UtFlash_Init_Window();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_BlankState( FLASH_PERIPH_1,
                                                               UT_FLASH_WINDOW_ADDR,
                                                               UT_FLASH_WINDOW_SIZE,
                                                               &blankState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_ACTIVE, blankState );

    UtFlash_Fill_Memory( UT_FLASH_WINDOW_ADDR + UT_FLASH_WINDOW_SIZE - 1u, 1u, UT_FLASH_BYTE_ONE_BIT );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_BlankState( FLASH_PERIPH_1,
                                                               UT_FLASH_WINDOW_ADDR,
                                                               UT_FLASH_WINDOW_SIZE,
                                                               &blankState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_INACTIVE, blankState );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_BlankState( FLASH_PERIPH_1,
                                                               UT_FLASH_OTP_ADDR,
                                                               UT_FLASH_OTP_SIZE,
                                                               &blankState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_ACTIVE, blankState );

    UtFlash_Fill_Memory( UT_FLASH_OTP_ADDR + UT_FLASH_ODD_OFFSET, 1u, UT_FLASH_BYTE_PROGRAMMED );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_BlankState( FLASH_PERIPH_1,
                                                               UT_FLASH_OTP_ADDR,
                                                               UT_FLASH_DWORD_SIZE,
                                                               &blankState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_INACTIVE, blankState );
}


/**
 * \brief Flash_Get_BlankState() refuses invalid requests.
 * \par Expected results
 * FLASH_REQUEST_ERROR without the initialization, for FLASH_NULL_PTR, size 0 and a range outside of the areas.
 */
void Ut_Flash_Get_BlankState_InvalidParameters_ReturnError( void )
{
    flash_FlagState_t blankState = FLASH_FLAG_INACTIVE;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_BlankState( FLASH_PERIPH_1,
                                                                  FLASH_BASE,
                                                                  UT_FLASH_DWORD_SIZE,
                                                                  &blankState ) );

    UtFlash_Init_Window();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_BlankState( FLASH_PERIPH_1,
                                                                  FLASH_BASE,
                                                                  UT_FLASH_DWORD_SIZE,
                                                                  FLASH_NULL_PTR ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_BlankState( FLASH_PERIPH_1, FLASH_BASE, 0u, &blankState ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_BlankState( FLASH_PERIPH_1,
                                                                  FLASH_BASE + UT_FLASH_USER_SIZE,
                                                                  UT_FLASH_DWORD_SIZE,
                                                                  &blankState ) );
}

/* ============================ ERASE (BLOCKING) ============================ */

/**
 * \brief Flash_Set_EraseStart() erases one page: the page is selected, the erase started, the register locked again.
 *
 * \details The page of the window and the next page are programmed before the erase.
 *
 * \par Expected results
 * FLASH_REQUEST_OK, one unlock, one erase of the first window page (memory erased), the next page untouched, PER
 * cleared, LOCK set, state idle without an error.
 */
void Ut_Flash_Set_EraseStart_OnePage_SelectsPageAndLocks( void )
{
    flash_FlagState_t blankState = FLASH_FLAG_INACTIVE;

    UtFlash_Init_Window();
    UtFlash_Fill_Memory( UT_FLASH_WINDOW_ADDR, UT_FLASH_TWO_UNITS * UT_FLASH_PAGE_SIZE, UT_FLASH_BYTE_PROGRAMMED );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EraseStart( FLASH_PERIPH_1,
                                                               UT_FLASH_WINDOW_ADDR,
                                                               UT_FLASH_PAGE_SIZE ) );

    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_UnlockCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_EraseCnt );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_WINDOW_FIRST_PAGE, utFlash_ErasedPages[0] );
    TEST_ASSERT_EQUAL_HEX32( 0u, FLASH->CR & FLASH_CR_PER );
    TEST_ASSERT_EQUAL_HEX32( FLASH_CR_LOCK, FLASH->CR & FLASH_CR_LOCK );
    TEST_ASSERT_EQUAL( FLASH_STATE_IDLE, UtFlash_Get_State() );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_NONE, UtFlash_Get_Error() );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_BlankState( FLASH_PERIPH_1,
                                                               UT_FLASH_WINDOW_ADDR,
                                                               UT_FLASH_PAGE_SIZE,
                                                               &blankState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_ACTIVE, blankState );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_BlankState( FLASH_PERIPH_1,
                                                               UT_FLASH_WINDOW_ADDR + UT_FLASH_PAGE_SIZE,
                                                               UT_FLASH_DWORD_SIZE,
                                                               &blankState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_INACTIVE, blankState );
}


/**
 * \brief Flash_Set_EraseStart() of the whole window erases every page in order, the last one is the last page.
 * \par Expected results
 * FLASH_REQUEST_OK, one unlock, the pages of the window erased in order (the last is the last page of the device).
 */
void Ut_Flash_Set_EraseStart_MorePages_EveryPageErasedInOrder( void )
{
    UtFlash_Init_Window();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EraseStart( FLASH_PERIPH_1,
                                                               UT_FLASH_WINDOW_ADDR,
                                                               UT_FLASH_WINDOW_SIZE ) );

    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_UnlockCnt );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_WINDOW_PAGES, utFlash_EraseCnt );

    for( uint32_t pageIdx = 0u; UT_FLASH_WINDOW_PAGES > pageIdx; pageIdx++ )
    {
        TEST_ASSERT_EQUAL_UINT32( UT_FLASH_WINDOW_FIRST_PAGE + pageIdx, utFlash_ErasedPages[pageIdx] );
    }

    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_PAGE_CNT - 1u, utFlash_ErasedPages[UT_FLASH_WINDOW_PAGES - 1u] );
    TEST_ASSERT_EQUAL( FLASH_STATE_IDLE, UtFlash_Get_State() );
}


/**
 * \brief Flash_Set_EraseStart() reports a control register that the key sequence does not unlock.
 * \par Expected results
 * FLASH_REQUEST_ERROR, the keys were written once, no erase, FLASH_ERR_PROTECTION, state failed, LOCK set.
 */
void Ut_Flash_Set_EraseStart_LockedControlRegister_KeysWrittenProtectionError( void )
{
    UtFlash_Init_Window();
    utFlash_LockKept = FLASH_FUNCTION_ACTIVE;

    UtFlash_Check_Erase( UT_FLASH_WINDOW_ADDR, UT_FLASH_PAGE_SIZE, FLASH_ERR_PROTECTION );

    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_UnlockCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_EraseCnt );
}


/**
 * \brief Flash_Set_EraseStart() refuses invalid requests without touching the registers.
 * \par Expected results
 * FLASH_REQUEST_ERROR without the initialization, for an invalid controller, a start not aligned to the page, a size
 * that is not a multiple of the page, size 0, the OTP area and a range outside of the areas; no unlock, no erase, the
 * state stays idle.
 */
void Ut_Flash_Set_EraseStart_InvalidRequest_ReturnErrorRegistersUntouched( void )
{
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_EraseStart( FLASH_PERIPH_1,
                                                                  UT_FLASH_WINDOW_ADDR,
                                                                  UT_FLASH_PAGE_SIZE ) );

    UtFlash_Init_Window();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_EraseStart( FLASH_PERIPH_CNT,
                                                                  UT_FLASH_WINDOW_ADDR,
                                                                  UT_FLASH_PAGE_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_EraseStart( FLASH_PERIPH_1,
                                                                  UT_FLASH_WINDOW_ADDR + UT_FLASH_DWORD_SIZE,
                                                                  UT_FLASH_PAGE_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_EraseStart( FLASH_PERIPH_1,
                                                                  UT_FLASH_WINDOW_ADDR,
                                                                  UT_FLASH_PAGE_SIZE + UT_FLASH_DWORD_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_WINDOW_ADDR, 0u ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_EraseStart( FLASH_PERIPH_1,
                                                                  UT_FLASH_OTP_ADDR,
                                                                  UT_FLASH_DWORD_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_EraseStart( FLASH_PERIPH_1,
                                                                  FLASH_BASE + UT_FLASH_USER_SIZE,
                                                                  UT_FLASH_PAGE_SIZE ) );

    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_UnlockCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_EraseCnt );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_CR_RESET, FLASH->CR );
    TEST_ASSERT_EQUAL( FLASH_STATE_IDLE, UtFlash_Get_State() );
}


/**
 * \brief The error flags of a page erase are decoded to the error mask of the module.
 *
 * \details Each erase runs with other flags raised by the controller at the start of the erase.
 *
 * \par Expected results
 * FLASH_REQUEST_ERROR and state failed: WRPERR - FLASH_ERR_PROTECTION; PGSERR / PGAERR / SIZERR / MISERR / FASTERR -
 * FLASH_ERR_SEQUENCE; PROGERR - FLASH_ERR_NOT_ERASED; the next erase without a flag succeeds (the flags were cleared).
 */
void Ut_Flash_Set_EraseStart_ErrorFlags_FailedWithDecodedError( void )
{
    UtFlash_Init_Window();

    utFlash_ErrorAtErase = 0u;
    utFlash_ErrorFlags   = FLASH_SR_WRPERR;
    UtFlash_Check_Erase( UT_FLASH_WINDOW_ADDR, UT_FLASH_PAGE_SIZE, FLASH_ERR_PROTECTION );

    utFlash_EraseCnt     = 0u;
    utFlash_ErrorFlags   = FLASH_SR_PGSERR | FLASH_SR_PGAERR | FLASH_SR_SIZERR;
    UtFlash_Check_Erase( UT_FLASH_WINDOW_ADDR, UT_FLASH_PAGE_SIZE, FLASH_ERR_SEQUENCE );

    utFlash_EraseCnt     = 0u;
    utFlash_ErrorFlags   = FLASH_SR_MISERR | FLASH_SR_FASTERR;
    UtFlash_Check_Erase( UT_FLASH_WINDOW_ADDR, UT_FLASH_PAGE_SIZE, FLASH_ERR_SEQUENCE );

    utFlash_EraseCnt     = 0u;
    utFlash_ErrorFlags   = FLASH_SR_PROGERR;
    UtFlash_Check_Erase( UT_FLASH_WINDOW_ADDR, UT_FLASH_PAGE_SIZE, FLASH_ERR_NOT_ERASED );

    utFlash_ErrorAtErase = UT_FLASH_NO_ERROR_UNIT;
    UtFlash_Check_Erase( UT_FLASH_WINDOW_ADDR, UT_FLASH_PAGE_SIZE, FLASH_ERR_NONE );
}


/**
 * \brief A controller that stays busy before or during the erase ends with a timeout.
 * \par Expected results
 * Busy before: FLASH_ERR_TIMEOUT without an erase. Busy during the erase: FLASH_ERR_TIMEOUT after one erase start.
 * LOCK and PER after both.
 */
void Ut_Flash_Set_EraseStart_BusyForever_TimeoutAndLocked( void )
{
    UtFlash_Init_Window();

    UtFlash_Set_HwFlags( FLASH_SR_BSY1 );
    UtFlash_Check_Erase( UT_FLASH_WINDOW_ADDR, UT_FLASH_PAGE_SIZE, FLASH_ERR_TIMEOUT );
    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_EraseCnt );

    UtFlash_Set_HwFlags( 0u );
    utFlash_BusyAtErase = FLASH_FUNCTION_ACTIVE;
    UtFlash_Check_Erase( UT_FLASH_WINDOW_ADDR, UT_FLASH_PAGE_SIZE, FLASH_ERR_TIMEOUT );
    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_EraseCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, FLASH->CR & FLASH_CR_PER );
}


/**
 * \brief The erase is not started when the page selection does not stay in the control register.
 * \par Expected results
 * FLASH_REQUEST_ERROR, FLASH_ERR_SEQUENCE, no erase start, PER cleared, LOCK set.
 */
void Ut_Flash_Set_EraseStart_PageSelectionNotKept_SequenceErrorNotStarted( void )
{
    UtFlash_Init_Window();
    utFlash_PnbNotKept = FLASH_FUNCTION_ACTIVE;

    UtFlash_Check_Erase( UT_FLASH_WINDOW_ADDR + UT_FLASH_PAGE_SIZE, UT_FLASH_PAGE_SIZE, FLASH_ERR_SEQUENCE );

    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_EraseCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, FLASH->CR & FLASH_CR_PER );
}

/* ============================ ACCESS WINDOWS ============================== */

/**
 * \brief An erase outside of the access window is refused with the protection error before any register access.
 * \par Expected results
 * FLASH_REQUEST_ERROR, FLASH_ERR_PROTECTION, state failed, no unlock, no erase.
 */
void Ut_Flash_Set_EraseStart_OutsideWindow_ProtectionRegistersUntouched( void )
{
    UtFlash_Init_Style( FLASH_STYLE_BLOCKING, UT_FLASH_WINDOW_ADDR + UT_FLASH_PAGE_SIZE, UT_FLASH_PAGE_SIZE );

    UtFlash_Check_Erase( UT_FLASH_WINDOW_ADDR, UT_FLASH_PAGE_SIZE, FLASH_ERR_PROTECTION );

    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_UnlockCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_EraseCnt );
}


/**
 * \brief Without an access window every erase and write is refused.
 * \par Expected results
 * FLASH_REQUEST_ERROR and FLASH_ERR_PROTECTION for the erase and the write, no unlock.
 */
void Ut_Flash_Set_EraseStart_NoWindow_EverythingRefused( void )
{
    flash_DataByte_t data[UT_FLASH_DWORD_SIZE];
    flash_Config_t   config;

    UtFlash_Fill( data, UT_FLASH_DWORD_SIZE, UT_FLASH_SEED );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );
    UtFlash_Init_Config( &config );

    UtFlash_Check_Erase( UT_FLASH_WINDOW_ADDR, UT_FLASH_PAGE_SIZE, FLASH_ERR_PROTECTION );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_WriteStart( FLASH_PERIPH_1,
                                                                  UT_FLASH_WINDOW_ADDR,
                                                                  data,
                                                                  UT_FLASH_DWORD_SIZE ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_PROTECTION, UtFlash_Get_Error() );
    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_UnlockCnt );
}


/**
 * \brief A request over two adjacent windows is refused, each window alone is accepted.
 * \par Expected results
 * Two pages over both windows: FLASH_ERR_PROTECTION; one page in each window: FLASH_REQUEST_OK.
 */
void Ut_Flash_Set_EraseStart_AdjacentWindows_RequestOverTwoWindowsRefused( void )
{
    flash_Config_t config = UtFlash_Get_Config( FLASH_STYLE_BLOCKING, UT_FLASH_WINDOW_ADDR, UT_FLASH_PAGE_SIZE );

    config.Windows[1].Address = UT_FLASH_WINDOW_ADDR + UT_FLASH_PAGE_SIZE;
    config.Windows[1].Size    = UT_FLASH_PAGE_SIZE;
    config.WindowCount        = UT_FLASH_TWO_UNITS;
    UtFlash_Init_Config( &config );

    UtFlash_Check_Erase( UT_FLASH_WINDOW_ADDR, UT_FLASH_TWO_UNITS * UT_FLASH_PAGE_SIZE, FLASH_ERR_PROTECTION );
    UtFlash_Check_Erase( UT_FLASH_WINDOW_ADDR, UT_FLASH_PAGE_SIZE, FLASH_ERR_NONE );
    UtFlash_Check_Erase( UT_FLASH_WINDOW_ADDR + UT_FLASH_PAGE_SIZE, UT_FLASH_PAGE_SIZE, FLASH_ERR_NONE );
}

/* ============================ WRITE (BLOCKING) ============================ */

/**
 * \brief Flash_Set_WriteStart() programs double words, the programming bit is cleared and the register locked.
 * \par Expected results
 * FLASH_REQUEST_OK, the memory holds the data, one programming start, one unlock, PG cleared, LOCK set, state idle.
 */
void Ut_Flash_Set_WriteStart_DoubleWords_ProgramsMemoryAndLocks( void )
{
    flash_DataByte_t data[UT_FLASH_DATA_LEN];

    UtFlash_Init_Window();
    UtFlash_Fill( data, UT_FLASH_DATA_LEN, UT_FLASH_SEED );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_WriteStart( FLASH_PERIPH_1,
                                                               UT_FLASH_WINDOW_ADDR,
                                                               data,
                                                               UT_FLASH_DATA_LEN ) );

    TEST_ASSERT_EQUAL_HEX8_ARRAY( data, (const uint8_t *)(uintptr_t)UT_FLASH_WINDOW_ADDR, UT_FLASH_DATA_LEN );
    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_ProgramCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_UnlockCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, FLASH->CR & FLASH_CR_PG );
    TEST_ASSERT_EQUAL_HEX32( FLASH_CR_LOCK, FLASH->CR & FLASH_CR_LOCK );
    TEST_ASSERT_EQUAL( FLASH_STATE_IDLE, UtFlash_Get_State() );
}


/**
 * \brief The words of a double word are assembled little endian from a source at any alignment.
 * \par Expected results
 * The first 32-bit word of the destination is byte 0 | byte 1 << 8 | byte 2 << 16 | byte 3 << 24 of the source, the
 * memory holds the data.
 */
void Ut_Flash_Set_WriteStart_UnalignedSource_WordsAssembledLittleEndian( void )
{
    flash_DataByte_t buffer[UT_FLASH_SHORT_LEN + 1u];
    uint32_t         expectedWord = 0u;

    UtFlash_Init_Window();
    UtFlash_Fill( buffer, UT_FLASH_SHORT_LEN + 1u, UT_FLASH_SEED );

    for( uint32_t byteId = 0u; UT_FLASH_BYTES_PER_WORD > byteId; byteId++ )
    {
        expectedWord |= ( (uint32_t)buffer[1u + byteId] << ( UT_FLASH_BITS_PER_BYTE * byteId ) );
    }

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_WriteStart( FLASH_PERIPH_1,
                                                               UT_FLASH_WINDOW_ADDR,
                                                               &buffer[1],
                                                               UT_FLASH_SHORT_LEN ) );

    TEST_ASSERT_EQUAL_HEX32( expectedWord, *(const volatile uint32_t *)(uintptr_t)UT_FLASH_WINDOW_ADDR );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( &buffer[1], (const uint8_t *)(uintptr_t)UT_FLASH_WINDOW_ADDR, UT_FLASH_SHORT_LEN );
}


/**
 * \brief A write to a destination that is not erased is refused before any register access.
 * \par Expected results
 * FLASH_REQUEST_ERROR, FLASH_ERR_NOT_ERASED, state failed, no unlock, no programming, the memory unchanged.
 */
void Ut_Flash_Set_WriteStart_DestinationNotErased_RefusedMemoryAndRegistersUntouched( void )
{
    flash_DataByte_t data[UT_FLASH_DATA_LEN];

    UtFlash_Init_Window();
    UtFlash_Fill( data, UT_FLASH_DATA_LEN, UT_FLASH_SEED );
    UtFlash_Fill_Memory( UT_FLASH_WINDOW_ADDR + UT_FLASH_DATA_LEN - 1u, 1u, UT_FLASH_BYTE_ONE_BIT );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_WriteStart( FLASH_PERIPH_1,
                                                                  UT_FLASH_WINDOW_ADDR,
                                                                  data,
                                                                  UT_FLASH_DATA_LEN ) );

    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_NOT_ERASED, UtFlash_Get_Error() );
    TEST_ASSERT_EQUAL( FLASH_STATE_FAILED, UtFlash_Get_State() );
    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_UnlockCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_ProgramCnt );
    TEST_ASSERT_EQUAL_HEX8( FLASH_ERASED_VALUE, *(const volatile uint8_t *)(uintptr_t)UT_FLASH_WINDOW_ADDR );
}


/**
 * \brief Flash_Set_WriteStart() refuses invalid requests.
 * \par Expected results
 * FLASH_REQUEST_ERROR for FLASH_NULL_PTR data, a start not aligned to the double word, a size that is not a multiple of
 * it, size 0 and a range outside of the areas; no unlock.
 */
void Ut_Flash_Set_WriteStart_InvalidRequest_ReturnError( void )
{
    flash_DataByte_t data[UT_FLASH_SHORT_LEN];

    UtFlash_Init_Window();
    UtFlash_Fill( data, UT_FLASH_SHORT_LEN, UT_FLASH_SEED );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_WriteStart( FLASH_PERIPH_1,
                                                                  UT_FLASH_WINDOW_ADDR,
                                                                  FLASH_NULL_PTR,
                                                                  UT_FLASH_DWORD_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_WriteStart( FLASH_PERIPH_1,
                                                                  UT_FLASH_WINDOW_ADDR + UT_FLASH_HALF_DWORD,
                                                                  data,
                                                                  UT_FLASH_DWORD_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_WriteStart( FLASH_PERIPH_1,
                                                                  UT_FLASH_WINDOW_ADDR,
                                                                  data,
                                                                  UT_FLASH_DWORD_SIZE + UT_FLASH_HALF_DWORD ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_WriteStart( FLASH_PERIPH_1, UT_FLASH_WINDOW_ADDR, data, 0u ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_WriteStart( FLASH_PERIPH_1,
                                                                  FLASH_BASE + UT_FLASH_USER_SIZE,
                                                                  data,
                                                                  UT_FLASH_DWORD_SIZE ) );

    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_UnlockCnt );
    TEST_ASSERT_EQUAL( FLASH_STATE_IDLE, UtFlash_Get_State() );
}


/**
 * \brief The error flags of the programming are decoded to the error mask of the module.
 * \par Expected results
 * PROGERR raised at the programming start: FLASH_REQUEST_ERROR, FLASH_ERR_NOT_ERASED; WRPERR: FLASH_ERR_PROTECTION;
 * PG cleared and LOCK set after both.
 */
void Ut_Flash_Set_WriteStart_ErrorFlags_FailedWithDecodedError( void )
{
    flash_DataByte_t data[UT_FLASH_DWORD_SIZE];

    UtFlash_Init_Window();
    UtFlash_Fill( data, UT_FLASH_DWORD_SIZE, UT_FLASH_SEED );

    utFlash_ErrorAtProgram = FLASH_FUNCTION_ACTIVE;
    utFlash_ErrorFlags     = FLASH_SR_PROGERR;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_WriteStart( FLASH_PERIPH_1,
                                                                  UT_FLASH_WINDOW_ADDR,
                                                                  data,
                                                                  UT_FLASH_DWORD_SIZE ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_NOT_ERASED, UtFlash_Get_Error() );

    utFlash_ErrorFlags = FLASH_SR_WRPERR;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_WriteStart( FLASH_PERIPH_1,
                                                                  UT_FLASH_WINDOW_ADDR + UT_FLASH_DWORD_SIZE,
                                                                  data,
                                                                  UT_FLASH_DWORD_SIZE ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_PROTECTION, UtFlash_Get_Error() );
    TEST_ASSERT_EQUAL( FLASH_STATE_FAILED, UtFlash_Get_State() );
    TEST_ASSERT_EQUAL_HEX32( 0u, FLASH->CR & FLASH_CR_PG );
    TEST_ASSERT_EQUAL_HEX32( FLASH_CR_LOCK, FLASH->CR & FLASH_CR_LOCK );
}


/**
 * \brief The write is not started when the programming bit does not stay in the control register.
 * \par Expected results
 * FLASH_REQUEST_ERROR, FLASH_ERR_SEQUENCE, the memory unchanged, LOCK set.
 */
void Ut_Flash_Set_WriteStart_ProgramBitNotKept_SequenceErrorMemoryUntouched( void )
{
    flash_DataByte_t data[UT_FLASH_DWORD_SIZE];

    UtFlash_Init_Window();
    UtFlash_Fill( data, UT_FLASH_DWORD_SIZE, UT_FLASH_SEED );
    utFlash_PgNotKept = FLASH_FUNCTION_ACTIVE;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_WriteStart( FLASH_PERIPH_1,
                                                                  UT_FLASH_WINDOW_ADDR,
                                                                  data,
                                                                  UT_FLASH_DWORD_SIZE ) );

    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_SEQUENCE, UtFlash_Get_Error() );
    TEST_ASSERT_EQUAL_HEX8( FLASH_ERASED_VALUE, *(const volatile uint8_t *)(uintptr_t)UT_FLASH_WINDOW_ADDR );
    TEST_ASSERT_EQUAL_HEX32( FLASH_CR_LOCK, FLASH->CR & FLASH_CR_LOCK );
}


/**
 * \brief A write outside of the access window is refused with the protection error, the memory is not touched.
 * \par Expected results
 * FLASH_REQUEST_ERROR, FLASH_ERR_PROTECTION, no unlock, the memory erased.
 */
void Ut_Flash_Set_WriteStart_OutsideWindow_ProtectionMemoryUntouched( void )
{
    flash_DataByte_t data[UT_FLASH_DWORD_SIZE];

    UtFlash_Init_Style( FLASH_STYLE_BLOCKING, UT_FLASH_WINDOW_ADDR + UT_FLASH_PAGE_SIZE, UT_FLASH_PAGE_SIZE );
    UtFlash_Fill( data, UT_FLASH_DWORD_SIZE, UT_FLASH_SEED );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_WriteStart( FLASH_PERIPH_1,
                                                                  UT_FLASH_WINDOW_ADDR,
                                                                  data,
                                                                  UT_FLASH_DWORD_SIZE ) );

    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_PROTECTION, UtFlash_Get_Error() );
    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_UnlockCnt );
    TEST_ASSERT_EQUAL_HEX8( FLASH_ERASED_VALUE, *(const volatile uint8_t *)(uintptr_t)UT_FLASH_WINDOW_ADDR );
}

/* ================================= OTP ==================================== */

/**
 * \brief Double words of the OTP area are programmed once, a second write of them is refused.
 * \par Expected results
 * First write: FLASH_REQUEST_OK, the OTP holds the data. Second write: FLASH_REQUEST_ERROR, FLASH_ERR_NOT_ERASED.
 */
void Ut_Flash_Set_WriteStart_Otp_DoubleWordsProgrammedWriteOnce( void )
{
    flash_DataByte_t data[UT_FLASH_SHORT_LEN];

    UtFlash_Init_Style( FLASH_STYLE_BLOCKING, UT_FLASH_OTP_ADDR, UT_FLASH_OTP_SIZE );
    UtFlash_Fill( data, UT_FLASH_SHORT_LEN, UT_FLASH_SEED_OTP );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_WriteStart( FLASH_PERIPH_1,
                                                               UT_FLASH_OTP_ADDR + UT_FLASH_DWORD_SIZE,
                                                               data,
                                                               UT_FLASH_SHORT_LEN ) );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( data,
                                  (const uint8_t *)(uintptr_t)( UT_FLASH_OTP_ADDR + UT_FLASH_DWORD_SIZE ),
                                  UT_FLASH_SHORT_LEN );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_WriteStart( FLASH_PERIPH_1,
                                                                  UT_FLASH_OTP_ADDR + UT_FLASH_DWORD_SIZE,
                                                                  data,
                                                                  UT_FLASH_DWORD_SIZE ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_NOT_ERASED, UtFlash_Get_Error() );
}


/**
 * \brief The OTP area can not be erased, a write that is not aligned to the double word is refused.
 * \par Expected results
 * FLASH_REQUEST_ERROR for the erase, the start at 4 bytes and the size of 4 bytes; no unlock, no erase.
 */
void Ut_Flash_Set_EraseStart_Otp_NoEraseNoUnalignedWrite( void )
{
    flash_DataByte_t data[UT_FLASH_DWORD_SIZE];

    UtFlash_Init_Style( FLASH_STYLE_BLOCKING, UT_FLASH_OTP_ADDR, UT_FLASH_OTP_SIZE );
    UtFlash_Fill( data, UT_FLASH_DWORD_SIZE, UT_FLASH_SEED_OTP );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_EraseStart( FLASH_PERIPH_1,
                                                                  UT_FLASH_OTP_ADDR,
                                                                  UT_FLASH_OTP_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_WriteStart( FLASH_PERIPH_1,
                                                                  UT_FLASH_OTP_ADDR + UT_FLASH_HALF_DWORD,
                                                                  data,
                                                                  UT_FLASH_DWORD_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_WriteStart( FLASH_PERIPH_1,
                                                                  UT_FLASH_OTP_ADDR,
                                                                  data,
                                                                  UT_FLASH_HALF_DWORD ) );

    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_UnlockCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_EraseCnt );
}

/* ============================= POLLING STYLE ============================== */

/**
 * \brief In the polling style the erase returns after the first page, every Flash_Task() call moves one page.
 * \par Expected results
 * After the start: one erase, busy, no callback. First task: second erase, busy. Second task: idle, one callback with
 * the operation, address, size and no error, LOCK set. A further task does nothing.
 */
void Ut_Flash_Set_EraseStart_Polling_ServedByTaskOneUnitPerCall( void )
{
    const flash_Size_t size = UT_FLASH_TWO_UNITS * UT_FLASH_PAGE_SIZE;

    UtFlash_Init_Style( FLASH_STYLE_POLLING, UT_FLASH_WINDOW_ADDR, UT_FLASH_WINDOW_SIZE );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EraseStart( FLASH_PERIPH_1, UT_FLASH_WINDOW_ADDR, size ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_EraseCnt );
    TEST_ASSERT_EQUAL( FLASH_STATE_BUSY, UtFlash_Get_State() );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_CALLS_NONE, utFlash_CbCnt );

    Flash_Task();
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_TWO_UNITS, utFlash_EraseCnt );
    TEST_ASSERT_EQUAL( FLASH_STATE_BUSY, UtFlash_Get_State() );

    Flash_Task();
    TEST_ASSERT_EQUAL( FLASH_STATE_IDLE, UtFlash_Get_State() );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_CALLS_ONCE, utFlash_CbCnt );
    TEST_ASSERT_EQUAL( FLASH_OPERATION_ERASE, utFlash_CbOperation );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_WINDOW_ADDR, utFlash_CbAddress );
    TEST_ASSERT_EQUAL_HEX32( size, utFlash_CbSize );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_NONE, utFlash_CbError );
    TEST_ASSERT_EQUAL_HEX32( FLASH_CR_LOCK, FLASH->CR & FLASH_CR_LOCK );

    Flash_Task();
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_CALLS_ONCE, utFlash_CbCnt );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_TWO_UNITS, utFlash_EraseCnt );
}


/**
 * \brief Flash_Task() does not move the operation while the controller is busy.
 * \par Expected results
 * Busy: no second erase, state busy. Idle again: the second page is erased by the next task.
 */
void Ut_Flash_Set_EraseStart_Polling_ControllerBusy_NoProgressUntilReady( void )
{
    UtFlash_Init_Style( FLASH_STYLE_POLLING, UT_FLASH_WINDOW_ADDR, UT_FLASH_WINDOW_SIZE );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EraseStart( FLASH_PERIPH_1,
                                                               UT_FLASH_WINDOW_ADDR,
                                                               UT_FLASH_TWO_UNITS * UT_FLASH_PAGE_SIZE ) );

    UtFlash_Set_HwFlags( FLASH_SR_CFGBSY );
    Flash_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_EraseCnt );
    TEST_ASSERT_EQUAL( FLASH_STATE_BUSY, UtFlash_Get_State() );

    UtFlash_Set_HwFlags( 0u );
    Flash_Task();
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_TWO_UNITS, utFlash_EraseCnt );
}


/**
 * \brief An error of the second page ends the operation and is reported by the callback.
 * \par Expected results
 * The second task finishes the operation: state failed, FLASH_ERR_PROTECTION in the callback and in the module.
 */
void Ut_Flash_Set_EraseStart_Polling_ErrorInSecondUnit_FailedAndReported( void )
{
    UtFlash_Init_Style( FLASH_STYLE_POLLING, UT_FLASH_WINDOW_ADDR, UT_FLASH_WINDOW_SIZE );
    utFlash_ErrorAtErase = 1u;
    utFlash_ErrorFlags   = FLASH_SR_WRPERR;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EraseStart( FLASH_PERIPH_1,
                                                               UT_FLASH_WINDOW_ADDR,
                                                               UT_FLASH_THREE_UNITS * UT_FLASH_PAGE_SIZE ) );
    Flash_Task();
    Flash_Task();

    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_TWO_UNITS, utFlash_EraseCnt );
    TEST_ASSERT_EQUAL( FLASH_STATE_FAILED, UtFlash_Get_State() );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_PROTECTION, UtFlash_Get_Error() );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_CALLS_ONCE, utFlash_CbCnt );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_PROTECTION, utFlash_CbError );
}


/**
 * \brief In the polling style a write programs one double word per Flash_Task() call.
 * \par Expected results
 * After the start only the first double word is written; after three tasks the whole data, one callback of the write.
 */
void Ut_Flash_Set_WriteStart_Polling_UnitsProgrammedByTask( void )
{
    const flash_Size_t size = UT_FLASH_THREE_UNITS * UT_FLASH_DWORD_SIZE;
    flash_DataByte_t   data[UT_FLASH_THREE_UNITS * UT_FLASH_DWORD_SIZE];

    UtFlash_Init_Style( FLASH_STYLE_POLLING, UT_FLASH_WINDOW_ADDR, UT_FLASH_WINDOW_SIZE );
    UtFlash_Fill( data, size, UT_FLASH_SEED );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_WriteStart( FLASH_PERIPH_1, UT_FLASH_WINDOW_ADDR, data, size ) );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( data, (const uint8_t *)(uintptr_t)UT_FLASH_WINDOW_ADDR, UT_FLASH_DWORD_SIZE );
    TEST_ASSERT_EQUAL_HEX8( FLASH_ERASED_VALUE,
                            *(const volatile uint8_t *)(uintptr_t)( UT_FLASH_WINDOW_ADDR + UT_FLASH_DWORD_SIZE ) );

    for( uint32_t taskIdx = 0u; UT_FLASH_THREE_UNITS > taskIdx; taskIdx++ )
    {
        Flash_Task();
    }

    TEST_ASSERT_EQUAL_HEX8_ARRAY( data, (const uint8_t *)(uintptr_t)UT_FLASH_WINDOW_ADDR, size );
    TEST_ASSERT_EQUAL( FLASH_STATE_IDLE, UtFlash_Get_State() );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_CALLS_ONCE, utFlash_CbCnt );
    TEST_ASSERT_EQUAL( FLASH_OPERATION_WRITE, utFlash_CbOperation );
}


/**
 * \brief While an operation runs, another erase, write and the deinitialization are refused.
 * \par Expected results
 * FLASH_REQUEST_ERROR for each of them, the running operation continues and finishes.
 */
void Ut_Flash_Set_EraseStart_Polling_OperationRunning_OtherRequestsRefused( void )
{
    flash_DataByte_t data[UT_FLASH_DWORD_SIZE];

    UtFlash_Init_Style( FLASH_STYLE_POLLING, UT_FLASH_WINDOW_ADDR, UT_FLASH_WINDOW_SIZE );
    UtFlash_Fill( data, UT_FLASH_DWORD_SIZE, UT_FLASH_SEED );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EraseStart( FLASH_PERIPH_1,
                                                               UT_FLASH_WINDOW_ADDR,
                                                               UT_FLASH_PAGE_SIZE ) );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_EraseStart( FLASH_PERIPH_1,
                                                                  UT_FLASH_WINDOW_ADDR + UT_FLASH_PAGE_SIZE,
                                                                  UT_FLASH_PAGE_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_WriteStart( FLASH_PERIPH_1,
                                                                  UT_FLASH_WINDOW_ADDR + UT_FLASH_PAGE_SIZE,
                                                                  data,
                                                                  UT_FLASH_DWORD_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Deinit( FLASH_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( FLASH_STATE_BUSY, UtFlash_Get_State() );

    Flash_Task();
    TEST_ASSERT_EQUAL( FLASH_STATE_IDLE, UtFlash_Get_State() );
    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_EraseCnt );
}


/**
 * \brief Flash_Task() does nothing without the initialization and in the blocking style.
 * \par Expected results
 * No unlock, no erase, no callback.
 */
void Ut_Flash_Task_NothingToServe_NoEffect( void )
{
    Flash_Task();

    UtFlash_Init_Window();
    Flash_Task();

    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_UnlockCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_EraseCnt );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_CALLS_NONE, utFlash_CbCnt );
}

/* ============================ INTERRUPT STYLE ============================= */

/**
 * \brief In the interrupt style the initialization registers, prioritizes and enables the flash interrupt.
 * \par Expected results
 * FLASH_REQUEST_OK, a handler registered for NVIC_PERIPH_IRQ_FLASH with the configured priority.
 */
void Ut_Flash_Init_Interrupt_HandlerAndPrioritySet( void )
{
    UtFlash_Init_Style( FLASH_STYLE_INTERRUPT, UT_FLASH_WINDOW_ADDR, UT_FLASH_WINDOW_SIZE );

    TEST_ASSERT_NOT_NULL( utFlash_Isr );
}


/**
 * \brief The initialization fails when the Nvic module refuses the handler, the priority or the enable.
 * \par Expected results
 * FLASH_REQUEST_ERROR for each of them, the module is not initialized (the next initialization is accepted).
 */
void Ut_Flash_Init_Interrupt_NvicFails_ReturnErrorNotInitialized( void )
{
    flash_Config_t    config      = UtFlash_Get_Config( FLASH_STYLE_INTERRUPT,
                                                        UT_FLASH_WINDOW_ADDR,
                                                        UT_FLASH_WINDOW_SIZE );
    flash_FlagState_t periphState = FLASH_FLAG_ACTIVE;

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_FLASH, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Handler_ExpectAndReturn( NVIC_PERIPH_IRQ_FLASH, FLASH_NULL_PTR, NVIC_REQUEST_ERROR );
    Nvic_Set_PeriphIrq_Handler_IgnoreArg_irqHandler();
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_FLASH, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Handler_ExpectAndReturn( NVIC_PERIPH_IRQ_FLASH, FLASH_NULL_PTR, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Handler_IgnoreArg_irqHandler();
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_FLASH, UT_FLASH_IRQ_PRIO, NVIC_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_FLASH, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Handler_ExpectAndReturn( NVIC_PERIPH_IRQ_FLASH, FLASH_NULL_PTR, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Handler_IgnoreArg_irqHandler();
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_FLASH, UT_FLASH_IRQ_PRIO, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( NVIC_PERIPH_IRQ_FLASH, NVIC_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Init( &config ) );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_PeriphState( FLASH_PERIPH_1, &periphState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_INACTIVE, periphState );
}


/**
 * \brief In the interrupt style the operation interrupts are enabled for the time of the erase, the pages are served by
 *        the interrupt.
 * \par Expected results
 * After the start: EOPIE and ERRIE set, one erase. First interrupt: second erase. Second interrupt: idle, one callback,
 * EOPIE / ERRIE cleared, LOCK set.
 */
void Ut_Flash_Set_EraseStart_Interrupt_ServedByInterrupt( void )
{
    UtFlash_Init_Style( FLASH_STYLE_INTERRUPT, UT_FLASH_WINDOW_ADDR, UT_FLASH_WINDOW_SIZE );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EraseStart( FLASH_PERIPH_1,
                                                               UT_FLASH_WINDOW_ADDR,
                                                               UT_FLASH_TWO_UNITS * UT_FLASH_PAGE_SIZE ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_CR_EOPIE | FLASH_CR_ERRIE, FLASH->CR & ( FLASH_CR_EOPIE | FLASH_CR_ERRIE ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utFlash_EraseCnt );

    utFlash_Isr();
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_TWO_UNITS, utFlash_EraseCnt );
    TEST_ASSERT_EQUAL( FLASH_STATE_BUSY, UtFlash_Get_State() );

    utFlash_Isr();
    TEST_ASSERT_EQUAL( FLASH_STATE_IDLE, UtFlash_Get_State() );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_CALLS_ONCE, utFlash_CbCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, FLASH->CR & ( FLASH_CR_EOPIE | FLASH_CR_ERRIE ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_CR_LOCK, FLASH->CR & FLASH_CR_LOCK );
}


/**
 * \brief An error of the programming ends the write in the interrupt.
 * \par Expected results
 * The start succeeds, the interrupt finishes the operation: state failed, FLASH_ERR_NOT_ERASED in the callback.
 */
void Ut_Flash_Set_WriteStart_Interrupt_ErrorEndsOperationInInterrupt( void )
{
    flash_DataByte_t data[UT_FLASH_SHORT_LEN];

    UtFlash_Init_Style( FLASH_STYLE_INTERRUPT, UT_FLASH_WINDOW_ADDR, UT_FLASH_WINDOW_SIZE );
    UtFlash_Fill( data, UT_FLASH_SHORT_LEN, UT_FLASH_SEED );
    utFlash_ErrorAtProgram = FLASH_FUNCTION_ACTIVE;
    utFlash_ErrorFlags     = FLASH_SR_PROGERR;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_WriteStart( FLASH_PERIPH_1,
                                                               UT_FLASH_WINDOW_ADDR,
                                                               data,
                                                               UT_FLASH_SHORT_LEN ) );
    utFlash_Isr();

    TEST_ASSERT_EQUAL( FLASH_STATE_FAILED, UtFlash_Get_State() );
    TEST_ASSERT_EQUAL_UINT32( UT_FLASH_CALLS_ONCE, utFlash_CbCnt );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_NOT_ERASED, utFlash_CbError );
}


/**
 * \brief The deinitialization disables the flash interrupt, a refused disable is reported, the module is deinitialized.
 * \par Expected results
 * FLASH_REQUEST_ERROR, the module is not initialized.
 */
void Ut_Flash_Deinit_InterruptNvicFails_ReturnErrorButDeinitialized( void )
{
    flash_FlagState_t periphState = FLASH_FLAG_ACTIVE;

    UtFlash_Init_Style( FLASH_STYLE_INTERRUPT, UT_FLASH_WINDOW_ADDR, UT_FLASH_WINDOW_SIZE );
    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_FLASH, NVIC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Deinit( FLASH_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_PeriphState( FLASH_PERIPH_1, &periphState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_INACTIVE, periphState );

    UtFlash_Init_Style( FLASH_STYLE_INTERRUPT, UT_FLASH_WINDOW_ADDR, UT_FLASH_WINDOW_SIZE );
    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_FLASH, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Deinit( FLASH_PERIPH_1 ) );
}

/* ============================ STATE GETTERS =============================== */

/**
 * \brief The operation state and error getters refuse invalid requests.
 * \par Expected results
 * FLASH_REQUEST_ERROR without the initialization, for an invalid controller and FLASH_NULL_PTR.
 */
void Ut_Flash_Get_OperationState_InvalidParameters_ReturnError( void )
{
    flash_OperationState_t operationState = FLASH_STATE_IDLE;
    flash_Error_t          operationError = FLASH_ERR_NONE;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_OperationState( FLASH_PERIPH_1, &operationState ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_OperationError( FLASH_PERIPH_1, &operationError ) );

    UtFlash_Init_Window();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_OperationState( FLASH_PERIPH_CNT, &operationState ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_OperationState( FLASH_PERIPH_1, FLASH_NULL_PTR ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_OperationError( FLASH_PERIPH_CNT, &operationError ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_OperationError( FLASH_PERIPH_1, FLASH_NULL_PTR ) );
}

/* ====================== FUNCTIONS WITHOUT HARDWARE ======================== */

/**
 * \brief STM32C0 has no ECC: the ECC functions return an error, the NMI hook does nothing.
 * \par Expected results
 * FLASH_REQUEST_ERROR also after the initialization, the output is not written, the hook does not touch the registers.
 */
void Ut_Flash_EccFunctions_NoEcc_ReturnError( void )
{
    flash_EccState_t eccState = { UT_FLASH_SENTINEL, UT_FLASH_SENTINEL };

    UtFlash_Init_Window();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_SENTINEL, eccState.Error );
    TEST_ASSERT_EQUAL_HEX32( UT_FLASH_SENTINEL, eccState.Address );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_EccStateClear( FLASH_PERIPH_1 ) );

    Flash_Handle_Nmi();
    TEST_ASSERT_EQUAL_UINT32( 0u, utFlash_UnlockCnt );
    TEST_ASSERT_EQUAL( FLASH_STATE_IDLE, UtFlash_Get_State() );
}


/**
 * \brief STM32C0 has no configurable area: the configuration functions return an error.
 * \par Expected results
 * FLASH_REQUEST_ERROR also after the initialization, the configuration state is not written.
 */
void Ut_Flash_Configuration_NoConfigurableArea_ReturnError( void )
{
    flash_ConfigState_t configState = FLASH_CONFIG_PENDING;

    UtFlash_Init_Window();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_AreaSize( FLASH_PERIPH_1, FLASH_AREA_DATA, UT_FLASH_PAGE_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_ConfigState( FLASH_PERIPH_1, &configState ) );
    TEST_ASSERT_EQUAL( FLASH_CONFIG_PENDING, configState );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_ConfigApply( FLASH_PERIPH_1 ) );
}


/**
 * \brief STM32C0 has no TrustZone: the state reads inactive with an empty secure watermark after the initialization.
 * \par Expected results
 * Without the initialization and for FLASH_NULL_PTR: FLASH_REQUEST_ERROR. Initialized: FLASH_REQUEST_OK, inactive, all
 * watermark sectors 0.
 */
void Ut_Flash_Get_TrustZoneState_InactiveAndWatermarkZero( void )
{
    flash_TrustZoneState_t state;

    (void)memset( &state, (int)UT_FLASH_SEED, sizeof( state ) );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_TrustZoneState( &state ) );

    UtFlash_Init_Window();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_TrustZoneState( FLASH_NULL_PTR ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_TrustZoneState( &state ) );
    TEST_ASSERT_EQUAL( FLASH_FUNCTION_INACTIVE, state.TzState );

    for( uint32_t bankId = 0u; FLASH_TZ_BANK_CNT > bankId; bankId++ )
    {
        TEST_ASSERT_EQUAL_UINT32( 0u, state.SecureWatermark[bankId].StartSector );
        TEST_ASSERT_EQUAL_UINT32( 0u, state.SecureWatermark[bankId].EndSector );
    }
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * \brief HW model of the flash controller, evaluated after every store to the registers.
 *
 * FLASH_SR without the model mark was written by the module: its 1s clear the write 1 to clear flags. The second key
 * clears FLASH_CR.LOCK. STRT erases the selected page and raises the injected flags. A rising PG raises the injected
 * flags of the programming. PNB / PG are cleared when the test does not keep them.
 */
static void UtFlash_HwModel( void )
{
    const uint32_t srNow = FLASH->SR;
    uint32_t       crNow = FLASH->CR;

    if( utFlash_SrSeen != srNow )
    {
        utFlash_HwFlags &= ~( srNow & UT_FLASH_SR_W1C );
    }
    else
    {
        /* FLASH_SR was not written */
    }

    if( UT_FLASH_KEY2 == FLASH->KEYR )
    {
        utFlash_UnlockCnt++;
        FLASH->KEYR = UT_FLASH_KEY_NONE;

        if( FLASH_FUNCTION_INACTIVE == utFlash_LockKept )
        {
            crNow &= ~FLASH_CR_LOCK;
        }
        else
        {
            /* The lock stays */
        }
    }
    else
    {
        /* No unlock */
    }

    if( FLASH_FUNCTION_ACTIVE == utFlash_PnbNotKept )
    {
        crNow &= ~FLASH_CR_PNB;
    }
    else
    {
        /* PNB keeps the written value */
    }

    if( FLASH_FUNCTION_ACTIVE == utFlash_PgNotKept )
    {
        crNow &= ~FLASH_CR_PG;
    }
    else
    {
        /* PG keeps the written value */
    }

    if( 0u != ( crNow & FLASH_CR_STRT ) )
    {
        const uint32_t pageId = ( ( crNow & FLASH_CR_PNB ) >> FLASH_CR_PNB_Pos );

        crNow &= ~FLASH_CR_STRT;
        (void)memset( (void *)(uintptr_t)( FLASH_BASE + ( pageId * UT_FLASH_PAGE_SIZE ) ),
                      (int)FLASH_ERASED_VALUE,
                      UT_FLASH_PAGE_SIZE );

        if( UT_FLASH_ERASED_PAGES_MAX > utFlash_EraseCnt )
        {
            utFlash_ErasedPages[utFlash_EraseCnt] = pageId;
        }
        else
        {
            /* Not recorded */
        }

        if( utFlash_ErrorAtErase == utFlash_EraseCnt )
        {
            utFlash_HwFlags |= utFlash_ErrorFlags;
        }
        else
        {
            /* No injected error for this erase */
        }

        if( FLASH_FUNCTION_ACTIVE == utFlash_BusyAtErase )
        {
            utFlash_HwFlags |= FLASH_SR_BSY1;
        }
        else
        {
            /* The erase finishes at once */
        }

        utFlash_EraseCnt++;
    }
    else
    {
        /* No erase start */
    }

    if( ( 0u                    != ( crNow & FLASH_CR_PG ) ) &&
        ( 0u                    == utFlash_PgPrev          ) &&
        ( FLASH_FUNCTION_ACTIVE == utFlash_ErrorAtProgram  )    )
    {
        utFlash_HwFlags |= utFlash_ErrorFlags;
    }
    else
    {
        /* No injected error of the programming */
    }

    if( ( 0u != ( crNow & FLASH_CR_PG ) ) &&
        ( 0u == utFlash_PgPrev          )    )
    {
        utFlash_ProgramCnt++;
    }
    else
    {
        /* No programming start */
    }

    utFlash_PgPrev = ( crNow & FLASH_CR_PG );
    FLASH->CR      = crNow;
    utFlash_SrSeen = ( utFlash_HwFlags | UT_FLASH_SR_MODEL_MARK );
    FLASH->SR      = utFlash_SrSeen;
}


/** \brief Sets the flags held by the emulated controller and lets the model publish them (store to FLASH_ACR) */
static void UtFlash_Set_HwFlags( uint32_t flags )
{
    utFlash_HwFlags = flags;
    FLASH->ACR      = FLASH->ACR;
}


/** \brief Returns a configuration with one access window, the callbacks of the tests and the priority of the tests */
static flash_Config_t UtFlash_Get_Config( flash_OperationStyle_t style,
                                          flash_Address_t windowAddress,
                                          flash_Size_t windowSize )
{
    flash_Config_t config;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &config ) );

    config.OperationStyle     = style;
    config.IrqPrio            = UT_FLASH_IRQ_PRIO;
    config.WindowCount        = 1u;
    config.Windows[0].Address = windowAddress;
    config.Windows[0].Size    = windowSize;
    config.OperationCallback  = UtFlash_OperationCallback;

    return ( config );
}


/** \brief Initializes the module with a configuration (clock and, in the interrupt style, the interrupt expected) */
static void UtFlash_Init_Config( const flash_Config_t * const config )
{
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_FLASH, RCC_REQUEST_OK );

    if( FLASH_STYLE_INTERRUPT == config->OperationStyle )
    {
        Nvic_Set_PeriphIrq_Handler_Stub( UtFlash_NvicSetHandlerStub );
        Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_FLASH, UT_FLASH_IRQ_PRIO, NVIC_REQUEST_OK );
        Nvic_Set_PeriphIrq_Active_ExpectAndReturn( NVIC_PERIPH_IRQ_FLASH, NVIC_REQUEST_OK );
    }
    else
    {
        /* No interrupt */
    }

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Init( config ) );
}


/** \brief Initializes the module in a style with one access window */
static void UtFlash_Init_Style( flash_OperationStyle_t style,
                                flash_Address_t windowAddress,
                                flash_Size_t windowSize )
{
    const flash_Config_t config = UtFlash_Get_Config( style, windowAddress, windowSize );

    UtFlash_Init_Config( &config );
}


/** \brief Initializes the module in the blocking style with the window of the tests */
static void UtFlash_Init_Window( void )
{
    UtFlash_Init_Style( FLASH_STYLE_BLOCKING, UT_FLASH_WINDOW_ADDR, UT_FLASH_WINDOW_SIZE );
}


/** \brief Fills a buffer with a pattern derived from a seed */
static void UtFlash_Fill( flash_DataByte_t * const data,
                          uint32_t dataLen,
                          uint8_t seed )
{
    for( uint32_t byteId = 0u; dataLen > byteId; byteId++ )
    {
        data[byteId] = (flash_DataByte_t)( seed + byteId );
    }
}


/** \brief Fills the emulated flash memory with a value (programmed content) */
static void UtFlash_Fill_Memory( flash_Address_t address,
                                 uint32_t size,
                                 flash_DataByte_t value )
{
    (void)memset( (void *)(uintptr_t)address, (int)value, size );
}


/** \brief Returns the state of the last operation */
static flash_OperationState_t UtFlash_Get_State( void )
{
    flash_OperationState_t operationState = FLASH_STATE_BUSY;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationState( FLASH_PERIPH_1, &operationState ) );

    return ( operationState );
}


/** \brief Returns the error mask of the last operation */
static flash_Error_t UtFlash_Get_Error( void )
{
    flash_Error_t operationError = FLASH_ERR_NONE;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationError( FLASH_PERIPH_1, &operationError ) );

    return ( operationError );
}


/** \brief Operation callback of the tests: records the last call */
static void UtFlash_OperationCallback( flash_PeriphId_t periphId,
                                       flash_OperationType_t operation,
                                       flash_Address_t address,
                                       flash_Size_t size,
                                       flash_Error_t error )
{
    TEST_ASSERT_EQUAL( FLASH_PERIPH_1, periphId );

    utFlash_CbCnt++;
    utFlash_CbOperation = operation;
    utFlash_CbAddress   = address;
    utFlash_CbSize      = size;
    utFlash_CbError     = error;
}


/** \brief Nvic stub: stores the handler the module registers for the flash interrupt */
static nvic_RequestState_t UtFlash_NvicSetHandlerStub( nvic_PeriphIrqList_t irqId,
                                                       const nvic_IsrCallback_t irqHandler,
                                                       int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_EQUAL( NVIC_PERIPH_IRQ_FLASH, irqId );

    utFlash_Isr = irqHandler;

    return ( NVIC_REQUEST_OK );
}


/**
 * \brief Runs a blocking erase and checks its result: the return value, the state and the error of the operation and
 *        the lock of the control register.
 */
static void UtFlash_Check_Erase( flash_Address_t address,
                                 flash_Size_t size,
                                 flash_Error_t error )
{
    flash_RequestState_t   expectedRequest = FLASH_REQUEST_ERROR;
    flash_OperationState_t expectedState   = FLASH_STATE_FAILED;

    if( FLASH_ERR_NONE == error )
    {
        expectedRequest = FLASH_REQUEST_OK;
        expectedState   = FLASH_STATE_IDLE;
    }
    else
    {
        /* The erase fails */
    }

    TEST_ASSERT_EQUAL( expectedRequest, Flash_Set_EraseStart( FLASH_PERIPH_1, address, size ) );
    TEST_ASSERT_EQUAL( expectedState, UtFlash_Get_State() );
    TEST_ASSERT_EQUAL_HEX32( error, UtFlash_Get_Error() );
    TEST_ASSERT_EQUAL_HEX32( FLASH_CR_LOCK, FLASH->CR & FLASH_CR_LOCK );
}
