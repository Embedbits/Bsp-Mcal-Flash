/**
 * \author Mr.Nobody
 * \file ItTest_Flash.c
 * \ingroup Flash
 * \brief Integration tests of the internal flash memory controller (FLASH) module on target (STM32C0).
 *
 * Flash module runs on the target with the real dependent modules (Rcc, Nvic) and the real flash controller. Every test
 * case runs after a system reset of the target. Target specific code (entry point, initialization, fault handlers) is
 * in ItTarget_Flash.c.
 *
 * The tests verify what the unit tests cannot: the flash size word of the real device, the erase and the programming
 * of a page of the real flash in the blocking, polling and interrupt style (the controller sets and clears its busy and
 * error flags, the interrupt is raised), the read of the real OTP area.
 *
 * Used resources:
 * - the last page of the user flash: erased, written and erased again by the tests of the operations. The test fails
 *   before any erase when the firmware image reaches into the page (the image end is taken from the linker symbols).
 * - the OTP area: only read (a write is irreversible).
 * - the FLASH interrupt (tests of the interrupt style).
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "Flash_Port.h"                     /* Module under test              */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Expected version of the module */
#define IT_FLASH_VERSION_MAJOR              ( 1u )
#define IT_FLASH_VERSION_MINOR              ( 0u )
#define IT_FLASH_VERSION_PATCH              ( 0u )

/** Start of the user flash */
#define IT_FLASH_USER_BASE                  ( 0x08000000u )

/** Size of the user flash of the smallest and of the largest STM32C0 device */
#define IT_FLASH_USER_SIZE_MIN              ( 0x4000u )
#define IT_FLASH_USER_SIZE_MAX              ( 0x40000u )

/** Page and double word of the user flash */
#define IT_FLASH_PAGE_SIZE                  ( 0x800u )
#define IT_FLASH_DWORD_SIZE                 ( 8u )

/** OTP area */
#define IT_FLASH_OTP_BASE                   ( 0x1FFF7000u )
#define IT_FLASH_OTP_SIZE                   ( 0x400u )

/** Count of the areas (user flash, OTP) and their index */
#define IT_FLASH_AREA_CNT                   ( 2u )
#define IT_FLASH_AREA_ID_USER               ( 0u )
#define IT_FLASH_AREA_ID_OTP                ( 1u )

/** Size of the test data (eight double words) */
#define IT_FLASH_TEST_SIZE                  ( 64u )

/** First value of the test data pattern */
#define IT_FLASH_TEST_SEED                  ( 0x3Cu )

/** Count of the polls of the state of an operation of the polling and the interrupt style */
#define IT_FLASH_WAIT_CNT                   ( 1000000u )

/** Priority of the flash interrupt used by the tests */
#define IT_FLASH_IRQ_PRIO                   ( 2u )

/** Count of the calls of the operation callback (none, the erase - write - erase of the page) */
#define IT_FLASH_CALLS_NONE                 ( 0u )
#define IT_FLASH_CALLS_PAGE_TEST            ( 3u )

/** Value of the output preset by a test (must stay unchanged) */
#define IT_FLASH_SENTINEL                   ( 0xA5A5A5A5u )

/* ======================= EXTERNAL SYMBOLS ================================= */

/** Linker symbols of the initialized data (load address in the flash and the run addresses) */
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;

/* ========================== LOCAL VARIABLES =============================== */

/** Operation callback record */
static uint32_t      itFlash_CbCnt   = IT_FLASH_CALLS_NONE;
static flash_Error_t itFlash_CbError = FLASH_ERR_NONE;

/* ======================= FORWARD DECLARATIONS ============================= */

static flash_Address_t ItFlash_Get_TestPage         ( void );
static void            ItFlash_Init_Style           ( flash_OperationStyle_t style,
                                                      flash_Address_t pageAddress );
static void            ItFlash_Wait_Done            ( flash_OperationStyle_t style );
static void            ItFlash_Run_EraseWriteRead   ( flash_OperationStyle_t style );
static void            ItFlash_OperationCallback    ( flash_PeriphId_t periphId,
                                                      flash_OperationType_t operation,
                                                      flash_Address_t address,
                                                      flash_Size_t size,
                                                      flash_Error_t error );

/* ============================ TEST FIXTURE ================================ */

void setUp( void )
{
    /* No per-test state */
}


void tearDown( void )
{
    /* Peripheral state is cleared by system reset after the test case */
}

/* ============================== TESTS ===================================== */

/**
 * \brief The module version of the firmware is the compiled-in one.
 * \par Expected results
 * Major / minor / patch fields hold the version of the module.
 */
void It_Flash_Get_ModuleVersion_Call_ReturnsVersion( void )
{
    const flash_ModuleVersion_t version = Flash_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT32( IT_FLASH_VERSION_MAJOR, version.Major );
    TEST_ASSERT_EQUAL_UINT32( IT_FLASH_VERSION_MINOR, version.Minor );
    TEST_ASSERT_EQUAL_UINT32( IT_FLASH_VERSION_PATCH, version.Patch );
}


/**
 * \brief The areas of the real device: the user flash sized by the flash size word and the OTP area.
 * \par Expected results
 * Two areas. User flash at 0x08000000, 2 KB pages, double words, a size of whole pages between 16 KB and 256 KB. OTP at
 * 0x1FFF7000, 1 KB, double words, no erase.
 */
void It_Flash_Get_AreaInfo_RealDevice_UserAndOtp( void )
{
    flash_AreaId_t   areaCount = 0u;
    flash_AreaInfo_t areaInfo;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaCount( FLASH_PERIPH_1, &areaCount ) );
    TEST_ASSERT_EQUAL_UINT8( IT_FLASH_AREA_CNT, areaCount );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaInfo( FLASH_PERIPH_1, IT_FLASH_AREA_ID_USER, &areaInfo ) );
    TEST_ASSERT_EQUAL( FLASH_AREA_USER, areaInfo.Type );
    TEST_ASSERT_EQUAL_HEX32( IT_FLASH_USER_BASE, areaInfo.Address );
    TEST_ASSERT_EQUAL_HEX32( IT_FLASH_PAGE_SIZE, areaInfo.EraseSize );
    TEST_ASSERT_EQUAL_UINT32( IT_FLASH_DWORD_SIZE, areaInfo.ProgramSize );
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( IT_FLASH_USER_SIZE_MIN, areaInfo.Size );
    TEST_ASSERT_LESS_OR_EQUAL_UINT32( IT_FLASH_USER_SIZE_MAX, areaInfo.Size );
    TEST_ASSERT_EQUAL_UINT32( 0u, areaInfo.Size % IT_FLASH_PAGE_SIZE );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaInfo( FLASH_PERIPH_1, IT_FLASH_AREA_ID_OTP, &areaInfo ) );
    TEST_ASSERT_EQUAL( FLASH_AREA_OTP, areaInfo.Type );
    TEST_ASSERT_EQUAL_HEX32( IT_FLASH_OTP_BASE, areaInfo.Address );
    TEST_ASSERT_EQUAL_HEX32( IT_FLASH_OTP_SIZE, areaInfo.Size );
    TEST_ASSERT_EQUAL_UINT32( 0u, areaInfo.EraseSize );
    TEST_ASSERT_EQUAL_UINT32( IT_FLASH_DWORD_SIZE, areaInfo.ProgramSize );
}


/**
 * \brief The default configuration initializes the module on the real device (flash clock from the real RCC).
 * \par Expected results
 * Blocking style without a window; Flash_Init and Flash_Deinit succeed, an erase without a window is refused with
 * FLASH_ERR_PROTECTION.
 */
void It_Flash_Init_DefaultConfig_NoWindowEverythingRefused( void )
{
    flash_Config_t flashConfig;
    flash_Error_t  operationError = FLASH_ERR_NONE;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &flashConfig ) );
    TEST_ASSERT_EQUAL( FLASH_STYLE_BLOCKING, flashConfig.OperationStyle );
    TEST_ASSERT_EQUAL_UINT8( 0u, flashConfig.WindowCount );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Init( &flashConfig ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_EraseStart( FLASH_PERIPH_1,
                                                                  ItFlash_Get_TestPage(),
                                                                  IT_FLASH_PAGE_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationError( FLASH_PERIPH_1, &operationError ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_PROTECTION, operationError );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Deinit( FLASH_PERIPH_1 ) );
}


/**
 * \brief The last page of the user flash is erased, written and read back in the blocking style.
 * \par Expected results
 * Erase: the page is blank. Write: the data reads back, the rest of the page stays blank, a second write of the same
 * double words is refused (FLASH_ERR_NOT_ERASED). The page is erased again at the end.
 */
void It_Flash_EraseWriteRead_LastUserPage_DataVerified( void )
{
    ItFlash_Run_EraseWriteRead( FLASH_STYLE_BLOCKING );
}


/**
 * \brief The erase and the write of the last user page in the polling style are served by Flash_Task().
 * \par Expected results
 * As in the blocking style; the operation callback reports the erase and the write without an error.
 */
void It_Flash_EraseWriteRead_Polling_ServedByTask( void )
{
    ItFlash_Run_EraseWriteRead( FLASH_STYLE_POLLING );
}


/**
 * \brief The erase and the write of the last user page in the interrupt style are served by the flash interrupt.
 * \par Expected results
 * As in the blocking style; the operation callback (called from the interrupt) reports the erase and the write
 * without an error.
 */
void It_Flash_EraseWriteRead_Interrupt_ServedByInterrupt( void )
{
    ItFlash_Run_EraseWriteRead( FLASH_STYLE_INTERRUPT );
}


/**
 * \brief The OTP area of the real device is read and the blank check is consistent with the content (no write).
 * \par Expected results
 * Every double word reads without an error; it is reported blank exactly when all its bytes are 0xFF.
 */
void It_Flash_Otp_ReadBlankCheck_ConsistentWithContent( void )
{
    flash_Config_t flashConfig;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &flashConfig ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Init( &flashConfig ) );

    for( flash_Size_t offset = 0u; IT_FLASH_OTP_SIZE > offset; offset += IT_FLASH_DWORD_SIZE )
    {
        flash_DataByte_t  data[IT_FLASH_DWORD_SIZE];
        flash_FlagState_t blankState    = FLASH_FLAG_INACTIVE;
        flash_FlagState_t expectedBlank = FLASH_FLAG_ACTIVE;

        TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_Data( FLASH_PERIPH_1,
                                                             IT_FLASH_OTP_BASE + offset,
                                                             data,
                                                             IT_FLASH_DWORD_SIZE ) );
        TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_BlankState( FLASH_PERIPH_1,
                                                                   IT_FLASH_OTP_BASE + offset,
                                                                   IT_FLASH_DWORD_SIZE,
                                                                   &blankState ) );

        for( uint32_t byteId = 0u; IT_FLASH_DWORD_SIZE > byteId; byteId++ )
        {
            if( FLASH_ERASED_VALUE != data[byteId] )
            {
                expectedBlank = FLASH_FLAG_INACTIVE;
            }
            else
            {
                /* Erased byte */
            }
        }

        TEST_ASSERT_EQUAL( expectedBlank, blankState );
    }
}


/**
 * \brief The functions without hardware on STM32C0 (ECC, configurable area, TrustZone) in the firmware.
 * \par Expected results
 * ECC and configuration functions: FLASH_REQUEST_ERROR, the outputs are not written; Flash_Handle_Nmi returns;
 * TrustZone: FLASH_REQUEST_OK, inactive.
 */
void It_Flash_NoHardwareFunctions_Call_ReturnErrorOrInactive( void )
{
    flash_Config_t         flashConfig;
    flash_EccState_t       eccState    = { IT_FLASH_SENTINEL, IT_FLASH_SENTINEL };
    flash_ConfigState_t    configState = FLASH_CONFIG_PENDING;
    flash_TrustZoneState_t tzState;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &flashConfig ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Init( &flashConfig ) );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_EccState( FLASH_PERIPH_1, &eccState ) );
    TEST_ASSERT_EQUAL_HEX32( IT_FLASH_SENTINEL, eccState.Error );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_EccStateClear( FLASH_PERIPH_1 ) );
    Flash_Handle_Nmi();

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_AreaSize( FLASH_PERIPH_1, FLASH_AREA_DATA, IT_FLASH_PAGE_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Get_ConfigState( FLASH_PERIPH_1, &configState ) );
    TEST_ASSERT_EQUAL( FLASH_CONFIG_PENDING, configState );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_ConfigApply( FLASH_PERIPH_1 ) );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_TrustZoneState( &tzState ) );
    TEST_ASSERT_EQUAL( FLASH_FUNCTION_INACTIVE, tzState.TzState );
}

/* ========================== LOCAL FUNCTIONS ============================== */

/**
 * \brief Returns the address of the last page of the user flash and checks that the firmware does not reach into it.
 *
 * \return Address of the last page (the test fails when the image of the firmware ends behind its start)
 */
static flash_Address_t ItFlash_Get_TestPage( void )
{
    flash_AreaInfo_t      areaInfo;
    const flash_Address_t dataSize = (flash_Address_t)( (uintptr_t)&_edata - (uintptr_t)&_sdata );
    const flash_Address_t imageEnd = (flash_Address_t)(uintptr_t)&_sidata + dataSize;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_AreaInfo( FLASH_PERIPH_1, IT_FLASH_AREA_ID_USER, &areaInfo ) );

    const flash_Address_t pageAddress = areaInfo.Address + areaInfo.Size - IT_FLASH_PAGE_SIZE;

    TEST_ASSERT_LESS_OR_EQUAL_HEX32_MESSAGE( pageAddress, imageEnd, "The firmware reaches into the test page" );

    return ( pageAddress );
}


/**
 * \brief Initializes the module in a style with the test page as the only access window and the operation callback.
 *
 * \param style: Operation style
 * \param pageAddress: Address of the test page
 */
static void ItFlash_Init_Style( flash_OperationStyle_t style,
                                flash_Address_t pageAddress )
{
    flash_Config_t flashConfig;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_DefaultConfig( &flashConfig ) );

    flashConfig.OperationStyle     = style;
    flashConfig.IrqPrio            = IT_FLASH_IRQ_PRIO;
    flashConfig.WindowCount        = 1u;
    flashConfig.Windows[0].Address = pageAddress;
    flashConfig.Windows[0].Size    = IT_FLASH_PAGE_SIZE;
    flashConfig.OperationCallback  = ItFlash_OperationCallback;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Init( &flashConfig ) );
}


/**
 * \brief Waits (bounded) until the operation is not busy: the polling style calls Flash_Task(), the interrupt style
 *        only polls the state. Returns at once in the blocking style.
 *
 * \param style: Operation style of the module
 */
static void ItFlash_Wait_Done( flash_OperationStyle_t style )
{
    flash_OperationState_t operationState = FLASH_STATE_BUSY;

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationState( FLASH_PERIPH_1, &operationState ) );

    for( uint32_t waitIdx = 0u;
         ( IT_FLASH_WAIT_CNT > waitIdx        ) &&
         ( FLASH_STATE_BUSY  == operationState );
         waitIdx++ )
    {
        if( FLASH_STYLE_POLLING == style )
        {
            Flash_Task();
        }
        else
        {
            /* The interrupt serves the operation */
        }

        TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationState( FLASH_PERIPH_1, &operationState ) );
    }

    TEST_ASSERT_EQUAL( FLASH_STATE_IDLE, operationState );
}


/**
 * \brief Erases the test page, writes and reads back the test data, checks the refused rewrite and erases the page
 *        again, in one style.
 *
 * \param style: Operation style
 */
static void ItFlash_Run_EraseWriteRead( flash_OperationStyle_t style )
{
    const flash_Address_t pageAddress = ItFlash_Get_TestPage();
    flash_DataByte_t      data[IT_FLASH_TEST_SIZE];
    flash_DataByte_t      readBack[IT_FLASH_TEST_SIZE];
    flash_FlagState_t     blankState     = FLASH_FLAG_INACTIVE;
    flash_Error_t         operationError = FLASH_ERR_NONE;

    for( uint32_t byteId = 0u; IT_FLASH_TEST_SIZE > byteId; byteId++ )
    {
        data[byteId] = (flash_DataByte_t)( IT_FLASH_TEST_SEED + byteId );
    }

    ItFlash_Init_Style( style, pageAddress );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EraseStart( FLASH_PERIPH_1, pageAddress, IT_FLASH_PAGE_SIZE ) );
    ItFlash_Wait_Done( style );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_BlankState( FLASH_PERIPH_1,
                                                               pageAddress,
                                                               IT_FLASH_PAGE_SIZE,
                                                               &blankState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_ACTIVE, blankState );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_WriteStart( FLASH_PERIPH_1,
                                                               pageAddress,
                                                               data,
                                                               IT_FLASH_TEST_SIZE ) );
    ItFlash_Wait_Done( style );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_Data( FLASH_PERIPH_1, pageAddress, readBack, IT_FLASH_TEST_SIZE ) );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( data, readBack, IT_FLASH_TEST_SIZE );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_BlankState( FLASH_PERIPH_1,
                                                               pageAddress + IT_FLASH_TEST_SIZE,
                                                               IT_FLASH_PAGE_SIZE - IT_FLASH_TEST_SIZE,
                                                               &blankState ) );
    TEST_ASSERT_EQUAL( FLASH_FLAG_ACTIVE, blankState );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_ERROR, Flash_Set_WriteStart( FLASH_PERIPH_1,
                                                                  pageAddress,
                                                                  data,
                                                                  IT_FLASH_DWORD_SIZE ) );
    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Get_OperationError( FLASH_PERIPH_1, &operationError ) );
    TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_NOT_ERASED, operationError );

    TEST_ASSERT_EQUAL( FLASH_REQUEST_OK, Flash_Set_EraseStart( FLASH_PERIPH_1, pageAddress, IT_FLASH_PAGE_SIZE ) );
    ItFlash_Wait_Done( style );

    if( FLASH_STYLE_BLOCKING != style )
    {
        TEST_ASSERT_EQUAL_UINT32( IT_FLASH_CALLS_PAGE_TEST, itFlash_CbCnt );
        TEST_ASSERT_EQUAL_HEX32( FLASH_ERR_NONE, itFlash_CbError );
    }
    else
    {
        TEST_ASSERT_EQUAL_UINT32( IT_FLASH_CALLS_NONE, itFlash_CbCnt );
    }
}


/** \brief Operation callback of the tests: counts the calls and keeps the last error */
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

    itFlash_CbCnt++;
    itFlash_CbError = error;
}
