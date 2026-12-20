/**
 * \author Mr.Nobody
 * \file Flash.c
 * \ingroup Flash
 * \brief Internal flash memory controller (FLASH) MCAL module common functionality
 *
 * Public interface of the module for STM32H7 and STM32H7R / STM32H7S (the same interface as of the other
 * families, see the README). The memory map (areas) is in Flash_Map.c, the register level functionality in
 * Flash_Hw.c.
 *
 * Implemented: initialization, read (the bus fault of an uncorrectable ECC error is masked), blank check, erase
 * and write of the user flash of every bank, write of the OTP area (the lines that have it), the blocking, polling
 * and interrupt style, ECC state and the state of the operation. The control register of a bank is unlocked only
 * for the time of an operation. STM32H7 has no high-cycle data flash and no TrustZone: the configuration of the
 * areas returns an error, TrustZone is reported inactive.
 *
 * \note The module does no cache maintenance: with the data cache or the instruction cache of the Cortex-M7 enabled
 *       the application invalidates the erased / written range, or makes the range not cacheable (MPU).
 *
 */
/* ============================== INCLUDES ================================== */
#include "Flash.h"                          /* Self include                   */
#include "Flash_Hw.h"                       /* Register level functionality   */
#include "Flash_Port.h"                     /* Own port file include          */
#include "Flash_Types.h"                    /* Module types definitions       */
#include "Nvic_Port.h"                      /* NVIC handler functionality     */
#include "Stm32.h"                          /* STM32 peripheral registers     */
/* ============================= TYPEDEFS =================================== */

/** Operation (erase or write) that is running */
typedef struct
{
    flash_OperationType_t    Type;    /**< Type of the operation                           */
    flash_AreaInfo_t         Area;    /**< Area of the operation                           */
    flash_Address_t          Address; /**< Start address                                   */
    flash_Size_t             Size;    /**< Size in bytes                                   */
    const flash_DataByte_t * Data;    /**< Data of a write (valid until the end)           */
    flash_Size_t             UnitCnt; /**< Count of the erase / program units              */
    flash_Size_t             UnitId;  /**< Unit in progress                                */
}   flash_Operation_t;


/** Context of the module */
typedef struct
{
    flash_FlagState_t      Initialized;    /**< Module is initialized                    */
    flash_Config_t         Config;         /**< Configuration given to \ref Flash_Init   */
    flash_OperationState_t OperationState; /**< State of the last operation              */
    flash_Error_t          OperationError; /**< Error mask of the last operation         */
    flash_EccState_t       Ecc;            /**< ECC errors latched from the controller   */
    flash_Operation_t      Operation;      /**< Operation in progress                    */
}   flash_Context_t;

/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Value of major version of SW module */
#define FLASH_MAJOR_VERSION         ( 1u )

/** Value of minor version of SW module */
#define FLASH_MINOR_VERSION         ( 0u )

/** Value of patch version of SW module */
#define FLASH_PATCH_VERSION         ( 0u )

/** Default priority of the flash interrupt */
#define FLASH_DEFAULT_IRQ_PRIORITY  ( 0u )

/** Number of bits of a byte */
#define FLASH_BITS_PER_BYTE         ( 8u )

/** Number of bytes of a 32-bit word */
#define FLASH_BYTES_PER_WORD        ( 4u )

/** Number of bytes of a 16-bit half word */
#define FLASH_BYTES_PER_HALFWORD    ( 2u )

/* ========================== LOCAL VARIABLES =============================== */

/** Context of the module */
static flash_Context_t flash_Context =
{
    .Initialized    = FLASH_FLAG_INACTIVE,
    .OperationState = FLASH_STATE_IDLE,
    .OperationError = FLASH_ERR_NONE,
    .Ecc            = { FLASH_ERR_NONE, 0u }
};

/* ======================= FORWARD DECLARATIONS ============================= */

static flash_RequestState_t Flash_Check_PeriphId    ( flash_PeriphId_t periphId );
static flash_RequestState_t Flash_Check_Initialized ( flash_PeriphId_t periphId );
static flash_RequestState_t Flash_Check_Request     ( flash_PeriphId_t periphId, flash_Address_t address, flash_Size_t size, flash_OperationType_t operation, flash_AreaInfo_t * const areaInfo );
static flash_RequestState_t Flash_Check_Config      ( const flash_Config_t * const flashConfig );
static flash_RequestState_t Flash_Check_Windows     ( const flash_Config_t * const flashConfig );
static flash_RequestState_t Flash_Check_Access      ( flash_Address_t address, flash_Size_t size );
static flash_FlagState_t    Flash_Is_Blank          ( flash_AreaType_t areaType,
                                                      flash_Address_t address,
                                                      flash_Size_t size );
static flash_FlagState_t    Flash_Is_OtpBlank       ( flash_Address_t address, flash_Size_t size );
static flash_DataByte_t     Flash_Read_Byte         ( flash_AreaType_t areaType, flash_Address_t address );
static flash_Error_t        Flash_Write_Unit        ( const flash_AreaInfo_t * const areaInfo,
                                                      flash_Address_t address,
                                                      const flash_DataByte_t * const data );
static flash_Error_t        Flash_Write_FlashWord   ( flash_Address_t address, const flash_DataByte_t * const data );
static flash_Error_t        Flash_Write_HalfWord    ( flash_Address_t address, const flash_DataByte_t * const data );
static void                 Flash_Set_Result        ( flash_Error_t error );
static flash_Error_t        Flash_Latch_Ecc         ( void );
static void                 Flash_Collect_ReadEcc   ( flash_AreaType_t areaType,
                                                      flash_Address_t address,
                                                      flash_EccState_t * const readEcc );
static void                 Flash_Store_Ecc         ( const flash_EccState_t * const eccState );
static flash_Error_t        Flash_Run_Operation     ( flash_OperationType_t operation, const flash_AreaInfo_t * const areaInfo, flash_Address_t address, const flash_DataByte_t * const data, flash_Size_t size );
static flash_Error_t        Flash_Run_Blocking      ( void );
static flash_Error_t        Flash_Start_Unit        ( void );
static void                 Flash_Service           ( void );
static void                 Flash_Service_Ecc       ( void );
static void                 Flash_Finish            ( flash_Error_t error );
static void                 Flash_Irq_Handler       ( void );
static flash_RequestState_t Flash_Init_Interrupt    ( flash_IrqPrio_t irqPrio );
static flash_RequestState_t Flash_Deinit_Interrupt  ( void );

/* ======================== EXPORTED FUNCTIONS ============================== */

/**
 * \brief Returns the version of the module.
 *
 * \return Module SW version
 */
flash_ModuleVersion_t Flash_Get_ModuleVersion( void )
{
    flash_ModuleVersion_t retVersion;

    retVersion.Major = FLASH_MAJOR_VERSION;
    retVersion.Minor = FLASH_MINOR_VERSION;
    retVersion.Patch = FLASH_PATCH_VERSION;

    return (retVersion);
}


/**
 * \brief Initialization of the module.
 *
 * Locks the control register of every bank and clears the flags. The flash interface clock of STM32H7 is always
 * enabled (the RCC has only its low-power enable FLASHLPEN, no clock enable), the RCC module is not used. In the
 * interrupt style the flash interrupt is registered, prioritized and enabled through the NVIC module and the
 * interrupts of the ECC errors are enabled; in the polling style the module is served by \ref Flash_Task.
 *
 * Every access window of the configuration has to lie inside one area and to be aligned to the
 * erase unit of that area (to the program unit if the area can not be erased). Erase and write are
 * accepted only inside one access window.
 *
 * \param flashConfig [in]: Pointer to the configuration structure
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was
 *         success, otherwise returns \ref FLASH_REQUEST_ERROR (invalid configuration or access
 *         window, the module is already initialized, the interrupt can not be configured).
 */
flash_RequestState_t Flash_Init( const flash_Config_t * const flashConfig )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;

    retState = Flash_Check_Config( flashConfig );

    if ( FLASH_REQUEST_OK == retState )
    {
        retState = Flash_Check_Windows( flashConfig );
    }
    else
    {
        /* Previous step failed */
    }

    if ( ( FLASH_REQUEST_OK == retState ) && ( FLASH_FLAG_INACTIVE != flash_Context.Initialized ) )
    {
        retState = FLASH_REQUEST_ERROR;
    }
    else
    {
        /* No action required */
    }

    if ( FLASH_REQUEST_OK == retState )
    {
        for ( flash_BankId_t bankId = 0u; bankId < FLASH_BANK_CNT; bankId++ )
        {
            Flash_Hw_Lock( bankId );
            Flash_Hw_Clear_Flags( bankId );
        }

        flash_Context.Config         = *flashConfig;
        flash_Context.OperationState = FLASH_STATE_IDLE;
        flash_Context.OperationError = FLASH_ERR_NONE;
        flash_Context.Ecc.Error      = FLASH_ERR_NONE;
        flash_Context.Ecc.Address    = 0u;
        flash_Context.Initialized    = FLASH_FLAG_ACTIVE;

        if ( FLASH_STYLE_INTERRUPT == flashConfig->OperationStyle )
        {
            retState = Flash_Init_Interrupt( flashConfig->IrqPrio );

            if ( FLASH_REQUEST_OK != retState )
            {
                flash_Context.Initialized = FLASH_FLAG_INACTIVE;
            }
            else
            {
                /* No action required */
            }
        }
        else
        {
            /* No action required */
        }
    }
    else
    {
        /* Previous step failed */
    }

    return (retState);
}


/**
 * \brief Deinitialization of the module.
 *
 * Locks the control register of every bank. The flash interface clock stays enabled (the code is executed from
 * the flash, STM32H7 has no clock enable of the interface).
 *
 * \param periphId: Controller
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was
 *         success, otherwise returns \ref FLASH_REQUEST_ERROR (not initialized, operation running).
 */
flash_RequestState_t Flash_Deinit( flash_PeriphId_t periphId )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;

    retState = Flash_Check_Initialized( periphId );

    if ( ( FLASH_REQUEST_OK == retState ) && ( FLASH_STATE_BUSY == flash_Context.OperationState ) )
    {
        retState = FLASH_REQUEST_ERROR;
    }
    else
    {
        /* No action required */
    }

    if ( FLASH_REQUEST_OK == retState )
    {
        if ( FLASH_STYLE_INTERRUPT == flash_Context.Config.OperationStyle )
        {
            retState = Flash_Deinit_Interrupt();
        }
        else
        {
            /* No action required */
        }

        for ( flash_BankId_t bankId = 0u; bankId < FLASH_BANK_CNT; bankId++ )
        {
            Flash_Hw_Lock( bankId );
        }

        flash_Context.Initialized    = FLASH_FLAG_INACTIVE;
        flash_Context.OperationState = FLASH_STATE_IDLE;
        flash_Context.OperationError = FLASH_ERR_NONE;
    }
    else
    {
        /* Previous step failed */
    }

    return (retState);
}


/**
 * \brief Serves the operation started in polling style and reports the ECC errors by the error callback.
 *
 * Does nothing in the other styles. Every call moves a running operation by one erase / program unit
 * when the controller has finished the previous one; the end of the operation is reported by the
 * operation callback.
 *
 * \note Not implemented yet.
 */
void Flash_Task( void )
{
    if (    ( FLASH_FLAG_ACTIVE == flash_Context.Initialized )
         && ( FLASH_STYLE_POLLING == flash_Context.Config.OperationStyle ) )
    {
        Flash_Service();
        Flash_Service_Ecc();
    }
    else
    {
        /* No action required */
    }
}


/**
 * \brief Initialization of the configuration structure to default values.
 *
 * Default configuration: blocking operations, interrupt priority 0, no callbacks, no access window (the
 * default windows are the areas of the high-cycle data flash, which STM32H7 does not have): the application
 * adds the windows it erases and writes, e.g. the Linker region USER_DATA.
 *
 * \param flashConfig [out]: Pointer to the configuration structure
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was
 *         success, otherwise returns \ref FLASH_REQUEST_ERROR.
 */
flash_RequestState_t Flash_Get_DefaultConfig( flash_Config_t * const flashConfig )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;

    if ( FLASH_NULL_PTR != flashConfig )
    {
        flashConfig->PeriphId          = FLASH_PERIPH_1;
        flashConfig->OperationStyle    = FLASH_STYLE_BLOCKING;
        flashConfig->IrqPrio           = FLASH_DEFAULT_IRQ_PRIORITY;
        flashConfig->WindowCount       = 0u;
        flashConfig->OperationCallback = FLASH_NULL_PTR;
        flashConfig->ErrorCallback     = FLASH_NULL_PTR;

        for ( uint8_t windowId = 0u; windowId < FLASH_WINDOW_MAX; windowId++ )
        {
            flashConfig->Windows[ windowId ].Address = 0u;
            flashConfig->Windows[ windowId ].Size    = 0u;
        }

        retState = FLASH_REQUEST_OK;
    }
    else
    {
        /* No configuration structure */
    }

    return (retState);
}


/**
 * \brief Reads the state of the module.
 *
 * \param periphId: Controller
 * \param periphState [out]: \ref FLASH_FLAG_ACTIVE if the module is initialized
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was
 *         success, otherwise returns \ref FLASH_REQUEST_ERROR.
 */
flash_RequestState_t Flash_Get_PeriphState( flash_PeriphId_t periphId, flash_FlagState_t * const periphState )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;

    retState = Flash_Check_PeriphId( periphId );

    if ( ( FLASH_REQUEST_OK == retState ) && ( FLASH_NULL_PTR != periphState ) )
    {
        *periphState = flash_Context.Initialized;
    }
    else
    {
        retState = FLASH_REQUEST_ERROR;
    }

    return (retState);
}


/**
 * \brief Reads the count of the flash areas of the device.
 *
 * The areas are described by \ref Flash_Get_AreaInfo. The list reflects the actual configuration
 * of the device (the high-cycle data flash is in the list only if it is enabled).
 *
 * \param periphId: Controller
 * \param areaCount [out]: Count of the areas
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was
 *         success, otherwise returns \ref FLASH_REQUEST_ERROR.
 */
flash_RequestState_t Flash_Get_AreaCount( flash_PeriphId_t periphId, flash_AreaId_t * const areaCount )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;
    flash_AreaInfo_t     areaList[ FLASH_AREA_CNT_MAX ];

    retState = Flash_Check_PeriphId( periphId );

    if ( ( FLASH_REQUEST_OK == retState ) && ( FLASH_NULL_PTR != areaCount ) )
    {
        *areaCount = Flash_Build_AreaList( areaList );
    }
    else
    {
        retState = FLASH_REQUEST_ERROR;
    }

    return (retState);
}


/**
 * \brief Reads the description of a flash area.
 *
 * \param periphId: Controller
 * \param areaId: Index in the list of the areas (0 .. count - 1)
 * \param areaInfo [out]: Description of the area
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was
 *         success, otherwise returns \ref FLASH_REQUEST_ERROR.
 */
flash_RequestState_t Flash_Get_AreaInfo( flash_PeriphId_t periphId, flash_AreaId_t areaId, flash_AreaInfo_t * const areaInfo )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;
    flash_AreaInfo_t     areaList[ FLASH_AREA_CNT_MAX ];
    flash_AreaId_t       areaCnt;

    retState = Flash_Check_PeriphId( periphId );

    if ( ( FLASH_REQUEST_OK == retState ) && ( FLASH_NULL_PTR != areaInfo ) )
    {
        areaCnt = Flash_Build_AreaList( areaList );

        if ( areaId < areaCnt )
        {
            *areaInfo = areaList[ areaId ];
        }
        else
        {
            retState = FLASH_REQUEST_ERROR;
        }
    }
    else
    {
        retState = FLASH_REQUEST_ERROR;
    }

    return (retState);
}


/**
 * \brief Reads data of the flash with the check of the address and of the ECC.
 *
 * \param periphId: Controller
 * \param address: Address in an area
 * \param data [out]: Buffer for the data
 * \param size: Count of the bytes
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was
 *         success, otherwise returns \ref FLASH_REQUEST_ERROR.
 *
 * \note The range has to lie in one area. A read of a word with an uncorrectable ECC error ends with a bus
 *       error: the bus fault is masked for the time of the read of every byte (\ref Flash_Read_Byte), the error
 *       is reported by \ref FLASH_REQUEST_ERROR and latched in the ECC state (\ref Flash_Get_EccState,
 *       \ref FLASH_ERR_ECC_DETECTED), the content of the buffer is not valid then. A corrected error does not fail
 *       the read (it is latched as \ref FLASH_ERR_ECC_CORRECTED). A blank word of the OTP area is read with the
 *       uncorrectable error (RM0455 Rev 13 4.3.10, RM0477 Rev 10 5.3.9). The latched address is the address of
 *       the flash word (user flash) or of the 16-bit word (OTP area) of the first error of the read, taken from
 *       the byte read (\ref Flash_Collect_ReadEcc), not from the address register of the controller.
 */
flash_RequestState_t Flash_Get_Data( flash_PeriphId_t periphId, flash_Address_t address, flash_DataByte_t * const data, flash_Size_t size )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;
    flash_AreaInfo_t     areaInfo;
    flash_EccState_t     readEcc  = { FLASH_ERR_NONE, 0u };

    retState = Flash_Check_Initialized( periphId );

    if ( ( FLASH_REQUEST_OK == retState ) && ( FLASH_NULL_PTR != data ) )
    {
        retState = Flash_Find_Area( address, size, &areaInfo );
    }
    else
    {
        retState = FLASH_REQUEST_ERROR;
    }

    if ( FLASH_REQUEST_OK == retState )
    {
        (void)Flash_Latch_Ecc();                        /* errors of the past are kept, the flags are free for the read */

        for ( flash_Size_t byteId = 0u; byteId < size; byteId++ )
        {
            data[ byteId ] = Flash_Read_Byte( areaInfo.Type, address + byteId );

            Flash_Collect_ReadEcc( areaInfo.Type, address + byteId, &readEcc );
        }

        Flash_Store_Ecc( &readEcc );

        if ( 0u != ( readEcc.Error & FLASH_ERR_ECC_DETECTED ) )
        {
            retState = FLASH_REQUEST_ERROR;
        }
        else
        {
            /* No uncorrectable error */
        }
    }
    else
    {
        /* Invalid request */
    }

    return (retState);
}


/**
 * \brief Checks that a range of the flash is blank (erased).
 *
 * \param periphId: Controller
 * \param address: Start address of the range
 * \param size: Size of the range in bytes
 * \param blankState [out]: \ref FLASH_FLAG_ACTIVE if the whole range is erased
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was
 *         success, otherwise returns \ref FLASH_REQUEST_ERROR.
 *
 * \note The range has to lie in one area.
 */
flash_RequestState_t Flash_Get_BlankState( flash_PeriphId_t periphId, flash_Address_t address, flash_Size_t size, flash_FlagState_t * const blankState )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;
    flash_AreaInfo_t     areaInfo;

    retState = Flash_Check_Initialized( periphId );

    if ( ( FLASH_REQUEST_OK == retState ) && ( FLASH_NULL_PTR != blankState ) )
    {
        retState = Flash_Find_Area( address, size, &areaInfo );
    }
    else
    {
        retState = FLASH_REQUEST_ERROR;
    }

    if ( ( FLASH_REQUEST_OK == retState ) && ( 0u != ( areaInfo.Attributes & FLASH_AREA_ATTR_PROGRAM_BEFORE_READ ) ) )
    {
        retState = FLASH_REQUEST_ERROR;                 /* an erased location of the area can not be read */
    }
    else
    {
        /* No action required */
    }

    if ( FLASH_REQUEST_OK == retState )
    {
        *blankState = Flash_Is_Blank( areaInfo.Type, address, size );
    }
    else
    {
        /* Invalid request */
    }

    return (retState);
}


/**
 * \brief Starts an erase of whole erase units.
 *
 * \param periphId: Controller
 * \param address: Start address (aligned to the erase unit of the area, inside an access window)
 * \param size: Size in bytes (multiple of the erase unit)
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was
 *         success, otherwise returns \ref FLASH_REQUEST_ERROR.
 *
 * \note User flash and data flash (OTP can not be erased). In the blocking style the function returns when
 *       the operation is finished, in the polling and the interrupt style it returns when the operation is
 *       started and the end is reported by the operation callback (\ref Flash_Task / the interrupt). The
 *       range has to lie
 *       inside one access window, otherwise the request fails with \ref FLASH_ERR_PROTECTION and no
 *       register is touched. The result of the operation is readable by \ref Flash_Get_OperationState and
 *       \ref Flash_Get_OperationError.
 */
flash_RequestState_t Flash_Set_EraseStart( flash_PeriphId_t periphId, flash_Address_t address, flash_Size_t size )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;
    flash_AreaInfo_t     areaInfo;
    flash_Error_t        error;

    retState = Flash_Check_Request( periphId, address, size, FLASH_OPERATION_ERASE, &areaInfo );

    if ( FLASH_REQUEST_OK == retState )
    {
        retState = Flash_Check_Access( address, size );
    }
    else
    {
        /* Previous step failed */
    }

    if ( FLASH_REQUEST_OK == retState )
    {
        error = Flash_Run_Operation( FLASH_OPERATION_ERASE, &areaInfo, address, FLASH_NULL_PTR, size );

        if ( FLASH_ERR_NONE != error )
        {
            retState = FLASH_REQUEST_ERROR;
        }
        else
        {
            /* No action required */
        }
    }
    else
    {
        /* Previous step failed */
    }

    return (retState);
}


/**
 * \brief Starts a write of whole program units.
 *
 * \param periphId: Controller
 * \param address: Start address (aligned to the program unit of the area, inside an access window)
 * \param data [in]: Data to write
 * \param size: Size in bytes (multiple of the program unit)
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was
 *         success, otherwise returns \ref FLASH_REQUEST_ERROR.
 *
 * \note User flash (flash words of 256 or 128 bit) and OTP (16-bit programming, write once: OTP is never erased,
 *       it has to be in an access window of the configuration, the lock of the OTP blocks is not touched, a blank
 *       OTP word is recognized by its uncorrectable ECC error, see \ref Flash_Is_OtpBlank). In the blocking
 *       style the function returns when the operation is finished, in the polling and the interrupt style it
 *       returns when the operation is started and the end is reported by the operation callback (\ref Flash_Task
 *       / the interrupt). The data of a write have to stay valid until the end. The range has to lie inside one
 *       access window, otherwise the request fails with \ref FLASH_ERR_PROTECTION. A destination in the user
 *       flash or in the OTP that is not erased is refused (\ref FLASH_ERR_NOT_ERASED) before any register is
 *       touched.
 */
flash_RequestState_t Flash_Set_WriteStart( flash_PeriphId_t periphId, flash_Address_t address, const flash_DataByte_t * const data, flash_Size_t size )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;
    flash_AreaInfo_t     areaInfo;
    flash_FlagState_t    blankState;
    flash_Error_t        error;

    retState = Flash_Check_Request( periphId, address, size, FLASH_OPERATION_WRITE, &areaInfo );

    if ( ( FLASH_REQUEST_OK == retState ) && ( FLASH_NULL_PTR == data ) )
    {
        retState = FLASH_REQUEST_ERROR;
    }
    else
    {
        /* No action required */
    }

    if ( FLASH_REQUEST_OK == retState )
    {
        retState = Flash_Check_Access( address, size );
    }
    else
    {
        /* Previous step failed */
    }

    if ( FLASH_REQUEST_OK == retState )
    {
        if ( 0u != ( areaInfo.Attributes & FLASH_AREA_ATTR_PROGRAM_BEFORE_READ ) )
        {
            blankState = FLASH_FLAG_ACTIVE;             /* an erased location of the area can not be read: not checked */
        }
        else
        {
            blankState = Flash_Is_Blank( areaInfo.Type, address, size );
        }

        if ( FLASH_FLAG_ACTIVE == blankState )
        {
            error = Flash_Run_Operation( FLASH_OPERATION_WRITE, &areaInfo, address, data, size );
        }
        else
        {
            error = FLASH_ERR_NOT_ERASED;
            Flash_Set_Result( error );
        }

        if ( FLASH_ERR_NONE != error )
        {
            retState = FLASH_REQUEST_ERROR;
        }
        else
        {
            /* No action required */
        }
    }
    else
    {
        /* Previous step failed */
    }

    return (retState);
}


/**
 * \brief Reads the state of the operation.
 *
 * \param periphId: Controller
 * \param operationState [out]: State of the operation
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was
 *         success, otherwise returns \ref FLASH_REQUEST_ERROR.
 *
 * \note Blocking style: the state of the last finished operation (the polling and the interrupt
 *       style follow AB#1038).
 */
flash_RequestState_t Flash_Get_OperationState( flash_PeriphId_t periphId, flash_OperationState_t * const operationState )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;

    retState = Flash_Check_Initialized( periphId );

    if ( ( FLASH_REQUEST_OK == retState ) && ( FLASH_NULL_PTR != operationState ) )
    {
        *operationState = flash_Context.OperationState;
    }
    else
    {
        retState = FLASH_REQUEST_ERROR;
    }

    return (retState);
}


/**
 * \brief Reads the error mask of the last operation.
 *
 * \param periphId: Controller
 * \param operationError [out]: Error mask
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was
 *         success, otherwise returns \ref FLASH_REQUEST_ERROR.
 *
 * \note The mask of the last finished operation, \ref FLASH_ERR_NONE after a successful one.
 */
flash_RequestState_t Flash_Get_OperationError( flash_PeriphId_t periphId, flash_Error_t * const operationError )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;

    retState = Flash_Check_Initialized( periphId );

    if ( ( FLASH_REQUEST_OK == retState ) && ( FLASH_NULL_PTR != operationError ) )
    {
        *operationError = flash_Context.OperationError;
    }
    else
    {
        retState = FLASH_REQUEST_ERROR;
    }

    return (retState);
}


/**
 * \brief Reads the state of the ECC (last error and its address).
 *
 * \param periphId: Controller
 * \param eccState [out]: ECC state
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was
 *         success, otherwise returns \ref FLASH_REQUEST_ERROR.
 *
 * \note The errors flagged by the controller are latched (and the flags cleared) by this function, by
 *       \ref Flash_Get_Data, by \ref Flash_Handle_Nmi and by the flash interrupt; the state is kept
 *       until \ref Flash_Set_EccStateClear. The address is the address of the last detected error
 *       (of the last corrected one if there is no detected error), 0 outside of the areas of the module.
 */
flash_RequestState_t Flash_Get_EccState( flash_PeriphId_t periphId, flash_EccState_t * const eccState )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;

    retState = Flash_Check_Initialized( periphId );

    if ( ( FLASH_REQUEST_OK == retState ) && ( FLASH_NULL_PTR != eccState ) )
    {
        (void)Flash_Latch_Ecc();

        *eccState = flash_Context.Ecc;
    }
    else
    {
        retState = FLASH_REQUEST_ERROR;
    }

    return (retState);
}


/**
 * \brief Clears the state of the ECC.
 *
 * \param periphId: Controller
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was
 *         success, otherwise returns \ref FLASH_REQUEST_ERROR.
 *
 * \note Clears the latched state and the ECC flags of the controller.
 */
flash_RequestState_t Flash_Set_EccStateClear( flash_PeriphId_t periphId )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;

    retState = Flash_Check_Initialized( periphId );

    if ( FLASH_REQUEST_OK == retState )
    {
        Flash_Hw_Clear_Ecc( FLASH_ERR_ECC_CORRECTED | FLASH_ERR_ECC_DETECTED );

        flash_Context.Ecc.Error   = FLASH_ERR_NONE;
        flash_Context.Ecc.Address = 0u;
    }
    else
    {
        /* Previous step failed */
    }

    return (retState);
}


/**
 * \brief Reads the state of TrustZone (TZEN) and the secure watermark of each bank from the option bytes.
 *
 * \param state [out]: State of TrustZone
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was
 *         success, otherwise returns \ref FLASH_REQUEST_ERROR.
 *
 * \note Read-only, no side effect. STM32H7 has no TrustZone: the state is always \ref FLASH_FUNCTION_INACTIVE
 *       with an empty secure watermark (the option bytes are not accessed).
 */
flash_RequestState_t Flash_Get_TrustZoneState( flash_TrustZoneState_t * const state )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;

    retState = Flash_Check_Initialized( FLASH_PERIPH_1 );

    if (    ( FLASH_REQUEST_OK == retState )
         && ( FLASH_NULL_PTR != state )    )
    {
        Flash_Hw_Get_TrustZoneState( state );
    }
    else
    {
        retState = FLASH_REQUEST_ERROR;
    }

    return (retState);
}


/**
 * \brief Hook of the fault handler: handles the uncorrectable ECC error of a read of the flash by the application.
 *
 * Clears the flag of the error, latches the error and its address (\ref Flash_Get_EccState) and calls the error
 * callback of the configuration; it does nothing if no uncorrectable ECC error is flagged.
 *
 * \note STM32H7 does not raise the NMI for the ECC error of the flash: a read of the word ends with a bus error
 *       (BusFault, HardFault if the BusFault is disabled; RM0433 Rev 9 4.7.7, RM0477 Rev 10 5.7.6). The hook can be
 *       called by the fault handler of the application. The address of the fault (BFAR) is not used: ES0392
 *       (STM32H742 / H743 / H750 / H753 revision Y) - the BusFault address may not be valid for a double ECC
 *       error, the address of the controller is valid.
 */
void Flash_Handle_Nmi( void )
{
    flash_Error_t   eccError;
    flash_Address_t eccAddress = 0u;

    eccError = Flash_Hw_Read_Ecc( &eccAddress );

    if ( 0u != ( eccError & FLASH_ERR_ECC_DETECTED ) )
    {
        Flash_Hw_Clear_Ecc( FLASH_ERR_ECC_DETECTED );

        if ( FLASH_FLAG_ACTIVE == flash_Context.Initialized )
        {
            flash_Context.Ecc.Error  |= FLASH_ERR_ECC_DETECTED;
            flash_Context.Ecc.Address = eccAddress;

            if ( FLASH_NULL_PTR != flash_Context.Config.ErrorCallback )
            {
                flash_Context.Config.ErrorCallback( flash_Context.Config.PeriphId, FLASH_ERR_ECC_DETECTED, eccAddress );
            }
            else
            {
                /* No action required */
            }
        }
        else
        {
            /* No action required */
        }
    }
    else
    {
        /* No action required */
    }
}


/**
 * \brief Requests a new size of a configurable area (high-cycle data flash).
 *
 * \param periphId: Controller
 * \param areaType: Type of the area
 * \param size: Requested usable size in bytes
 *
 * \return Always \ref FLASH_REQUEST_ERROR: STM32H7 has no configurable area (no high-cycle data flash).
 */
flash_RequestState_t Flash_Set_AreaSize( flash_PeriphId_t periphId, flash_AreaType_t areaType, flash_Size_t size )
{
    (void)periphId;
    (void)areaType;
    (void)size;

    return (FLASH_REQUEST_ERROR);
}


/**
 * \brief Reads the state of the configuration of the configurable areas.
 *
 * \param periphId: Controller
 * \param configState [out]: Configuration state
 *
 * \return Always \ref FLASH_REQUEST_ERROR: STM32H7 has no configurable area.
 */
flash_RequestState_t Flash_Get_ConfigState( flash_PeriphId_t periphId, flash_ConfigState_t * const configState )
{
    (void)periphId;
    (void)configState;

    return (FLASH_REQUEST_ERROR);
}


/**
 * \brief Applies the new configuration of the configurable areas (reset of the device).
 *
 * \param periphId: Controller
 *
 * \return Always \ref FLASH_REQUEST_ERROR: STM32H7 has no configurable area (no reset is done).
 */
flash_RequestState_t Flash_Set_ConfigApply( flash_PeriphId_t periphId )
{
    (void)periphId;

    return (FLASH_REQUEST_ERROR);
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * \brief Checks the controller identification.
 *
 * \param periphId: Controller
 *
 * \return \ref FLASH_REQUEST_OK if the controller exists, otherwise \ref FLASH_REQUEST_ERROR.
 */
static flash_RequestState_t Flash_Check_PeriphId( flash_PeriphId_t periphId )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;

    if ( FLASH_PERIPH_CNT > periphId )
    {
        retState = FLASH_REQUEST_OK;
    }
    else
    {
        /* No action required */
    }

    return (retState);
}


/**
 * \brief Checks the controller identification and that the module is initialized.
 *
 * \param periphId: Controller
 *
 * \return \ref FLASH_REQUEST_OK if the controller exists and the module is initialized
 */
static flash_RequestState_t Flash_Check_Initialized( flash_PeriphId_t periphId )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;

    retState = Flash_Check_PeriphId( periphId );

    if ( ( FLASH_REQUEST_OK == retState ) && ( FLASH_FLAG_ACTIVE != flash_Context.Initialized ) )
    {
        retState = FLASH_REQUEST_ERROR;
    }
    else
    {
        /* No action required */
    }

    return (retState);
}


/**
 * \brief Checks the configuration given to \ref Flash_Init.
 *
 * \param flashConfig [in]: Configuration
 *
 * \return \ref FLASH_REQUEST_OK if the configuration is valid
 */
static flash_RequestState_t Flash_Check_Config( const flash_Config_t * const flashConfig )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;

    if ( FLASH_NULL_PTR != flashConfig )
    {
        if (    ( FLASH_PERIPH_CNT > flashConfig->PeriphId )
             && ( FLASH_STYLE_INTERRUPT >= flashConfig->OperationStyle )
             && ( FLASH_WINDOW_MAX >= flashConfig->WindowCount ) )
        {
            retState = FLASH_REQUEST_OK;
        }
        else
        {
            /* No action required */
        }
    }
    else
    {
        /* No action required */
    }

    return (retState);
}


/**
 * \brief Checks the access windows of the configuration given to \ref Flash_Init.
 *
 * A window has to lie inside one area and to be aligned (address and size) to the erase unit of the
 * area, to the program unit if the area can not be erased.
 *
 * \param flashConfig [in]: Configuration
 *
 * \return \ref FLASH_REQUEST_OK if all windows are valid
 */
static flash_RequestState_t Flash_Check_Windows( const flash_Config_t * const flashConfig )
{
    flash_RequestState_t retState = FLASH_REQUEST_OK;
    flash_AreaInfo_t     areaInfo;
    flash_Size_t         unitSize;

    for ( uint8_t windowId = 0u;
          ( flashConfig->WindowCount > windowId ) &&
          ( FLASH_REQUEST_OK        == retState );
          windowId++ )
    {
        retState = Flash_Find_Area( flashConfig->Windows[ windowId ].Address, flashConfig->Windows[ windowId ].Size, &areaInfo );

        if ( FLASH_REQUEST_OK == retState )
        {
            unitSize = areaInfo.EraseSize;

            if ( 0u == unitSize )
            {
                unitSize = areaInfo.ProgramSize;
            }
            else
            {
                /* No action required */
            }

            if (    ( 0u == unitSize )
                 || ( 0u != ( ( flashConfig->Windows[ windowId ].Address - areaInfo.Address ) % unitSize ) )
                 || ( 0u != ( flashConfig->Windows[ windowId ].Size % unitSize ) ) )
            {
                retState = FLASH_REQUEST_ERROR;
            }
            else
            {
                /* No action required */
            }
        }
        else
        {
            /* Previous step failed */
        }
    }

    return (retState);
}


/**
 * \brief Checks that a range lies inside one access window.
 *
 * A range outside of the windows is refused: the operation fails with \ref FLASH_ERR_PROTECTION and
 * no register is touched.
 *
 * \param address: Start address of the range
 * \param size: Size of the range in bytes (at least 1)
 *
 * \return \ref FLASH_REQUEST_OK if the whole range lies inside one window
 */
static flash_RequestState_t Flash_Check_Access( flash_Address_t address, flash_Size_t size )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;

    for ( uint8_t windowId = 0u; windowId < flash_Context.Config.WindowCount; windowId++ )
    {
        if (    ( address >= flash_Context.Config.Windows[ windowId ].Address )
             && ( size <= flash_Context.Config.Windows[ windowId ].Size )
             && ( ( address - flash_Context.Config.Windows[ windowId ].Address ) <= ( flash_Context.Config.Windows[ windowId ].Size - size ) ) )
        {
            retState = FLASH_REQUEST_OK;
        }
        else
        {
            /* No action required */
        }
    }

    if ( FLASH_REQUEST_OK != retState )
    {
        Flash_Set_Result( FLASH_ERR_PROTECTION );
    }
    else
    {
        /* No action required */
    }

    return (retState);
}


/**
 * \brief Checks a request of an erase or a write: module state, area, type of the area and alignment.
 *
 * \param periphId: Controller
 * \param address: Start address
 * \param size: Size in bytes
 * \param operation: Erase or write
 * \param areaInfo [out]: Area that contains the range
 *
 * \return \ref FLASH_REQUEST_OK if the request can be executed
 */
static flash_RequestState_t Flash_Check_Request( flash_PeriphId_t periphId, flash_Address_t address, flash_Size_t size, flash_OperationType_t operation, flash_AreaInfo_t * const areaInfo )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;
    flash_Size_t         unitSize = 0u;

    retState = Flash_Check_Initialized( periphId );

    if ( ( FLASH_REQUEST_OK == retState ) && ( FLASH_STATE_BUSY == flash_Context.OperationState ) )
    {
        retState = FLASH_REQUEST_ERROR;
    }
    else
    {
        /* No action required */
    }

    if ( FLASH_REQUEST_OK == retState )
    {
        retState = Flash_Find_Area( address, size, areaInfo );
    }
    else
    {
        /* Previous step failed */
    }

    if ( FLASH_REQUEST_OK == retState )
    {
        if ( FLASH_OPERATION_ERASE == operation )
        {
            unitSize = areaInfo->EraseSize;
        }
        else
        {
            unitSize = areaInfo->ProgramSize;
        }

        if (    ( 0u == unitSize )
             || ( 0u != ( ( address - areaInfo->Address ) % unitSize ) )
             || ( 0u != ( size % unitSize ) ) )
        {
            retState = FLASH_REQUEST_ERROR;
        }
        else
        {
            /* No action required */
        }
    }
    else
    {
        /* Previous step failed */
    }

    return (retState);
}


/**
 * \brief Checks that a range of the memory is erased.
 *
 * User flash: every byte has the erased value and the read flags no uncorrectable ECC error (such an error means
 * that the range is not usable as blank, it is latched in the ECC state). OTP area: see \ref Flash_Is_OtpBlank.
 *
 * \param areaType: Type of the area that contains the range
 * \param address: Start address
 * \param size: Size in bytes
 *
 * \return \ref FLASH_FLAG_ACTIVE if the range is blank
 */
static flash_FlagState_t Flash_Is_Blank( flash_AreaType_t areaType, flash_Address_t address, flash_Size_t size )
{
    flash_FlagState_t isBlank = FLASH_FLAG_ACTIVE;
    flash_DataByte_t  byteValue;
    flash_EccState_t  readEcc = { FLASH_ERR_NONE, 0u };

    (void)Flash_Latch_Ecc();                            /* errors of the past are kept, the flags are free */

    if ( FLASH_AREA_OTP == areaType )
    {
        isBlank = Flash_Is_OtpBlank( address, size );
    }
    else
    {
        for ( flash_Size_t byteId = 0u;
              ( size               > byteId  ) &&
              ( FLASH_FLAG_ACTIVE == isBlank );
              byteId++ )
        {
            byteValue = Flash_Read_Byte( areaType, address + byteId );

            Flash_Collect_ReadEcc( areaType, address + byteId, &readEcc );

            if ( FLASH_ERASED_VALUE != byteValue )
            {
                isBlank = FLASH_FLAG_INACTIVE;
            }
            else
            {
                /* Erased byte */
            }
        }

        Flash_Store_Ecc( &readEcc );

        if ( 0u != ( readEcc.Error & FLASH_ERR_ECC_DETECTED ) )
        {
            isBlank = FLASH_FLAG_INACTIVE;              /* an uncorrectable error: the range is not usable as blank */
        }
        else
        {
            /* No uncorrectable error */
        }
    }

    return (isBlank);
}


/**
 * \brief Checks that a range of the OTP area is blank (no half word of the range is programmed).
 *
 * A blank (virgin) word of the OTP area is read with the uncorrectable ECC error, a programmed word (also 0xFFFF)
 * is read without it (RM0455 Rev 13 4.3.10, RM0477 Rev 10 5.3.9; STM32H5 the same, Bug AB#1192). The value
 * returned by the read with the error is not defined (the bus fault is ignored): the ECC flag of every half word
 * decides. The flag is cleared and not latched in the ECC state.
 *
 * \param address: Start address
 * \param size: Size in bytes (the half words that hold the range are checked)
 *
 * \return \ref FLASH_FLAG_ACTIVE if every half word of the range is blank
 */
static flash_FlagState_t Flash_Is_OtpBlank( flash_Address_t address, flash_Size_t size )
{
    flash_FlagState_t isBlank = FLASH_FLAG_ACTIVE;
    flash_Address_t   endAddr = address + size;
    flash_Address_t   eccAddress;
    flash_Error_t     eccError;

    for ( flash_Address_t wordAddr = address & ~(flash_Address_t)1u;
          ( endAddr            > wordAddr ) &&
          ( FLASH_FLAG_ACTIVE == isBlank  );
          wordAddr += FLASH_BYTES_PER_HALFWORD )
    {
        (void)Flash_Read_Byte( FLASH_AREA_OTP, wordAddr );

        eccError = Flash_Hw_Read_Ecc( &eccAddress );

        if ( 0u != ( eccError & FLASH_ERR_ECC_DETECTED ) )
        {
            Flash_Hw_Clear_Ecc( FLASH_ERR_ECC_DETECTED );   /* virgin word */
        }
        else
        {
            isBlank = FLASH_FLAG_INACTIVE;              /* programmed word */
        }
    }

    return (isBlank);
}


/**
 * \brief Reads one byte of an area with the bus fault of an uncorrectable ECC error masked.
 *
 * The OTP area does not accept an 8-bit access (precise bus fault, Bug AB#1190, measured on STM32H503; RM0455 Rev
 * 13 4.3.14: an 8-bit write is not supported): the byte is taken from the 16-bit word that holds it (little
 * endian). The user flash is read by bytes. The bus fault is masked for the time of the read only
 * (\ref Flash_Hw_Mask_EccFault), the interrupts wait for one read at most.
 *
 * \param areaType: Type of the area that holds the byte
 * \param address: Address of the byte
 *
 * \return Value of the byte (not defined if the read flags the uncorrectable ECC error)
 */
static flash_DataByte_t Flash_Read_Byte( flash_AreaType_t areaType, flash_Address_t address )
{
    flash_DataByte_t value;
    uint16_t         halfWord;
    uint32_t         faultState;

    faultState = Flash_Hw_Mask_EccFault();

    if ( FLASH_AREA_USER == areaType )
    {
        value = *(const volatile flash_DataByte_t *)(uintptr_t)address;

        Flash_Hw_Restore_EccFault( faultState );
    }
    else
    {
        halfWord = *(const volatile uint16_t *)(uintptr_t)( address & ~(flash_Address_t)1u );

        Flash_Hw_Restore_EccFault( faultState );

        if ( 0u != ( address & 1u ) )
        {
            value = (flash_DataByte_t)( halfWord >> FLASH_BITS_PER_BYTE );
        }
        else
        {
            value = (flash_DataByte_t)halfWord;
        }
    }

    return (value);
}


/**
 * \brief Starts an erase or a write and, in the blocking style, runs it to the end.
 *
 * Clears the flags, unlocks the control register of the bank of the area (it is locked again when the operation
 * finishes), enables the programming of the user flash or of the OTP area, the interrupts in the interrupt style
 * and starts the first erase / program unit.
 *
 * \param operation: Erase or write
 * \param areaInfo [in]: Area that contains the range
 * \param address: Start address (aligned to the unit of the area)
 * \param data [in]: Data of a write
 * \param size: Size in bytes (multiple of the unit of the area)
 *
 * \return Error mask of the start (polling and interrupt style) or of the whole operation (blocking style),
 *         \ref FLASH_ERR_NONE if there is no error
 */
static flash_Error_t Flash_Run_Operation( flash_OperationType_t operation, const flash_AreaInfo_t * const areaInfo, flash_Address_t address, const flash_DataByte_t * const data, flash_Size_t size )
{
    flash_Error_t        error;
    flash_RequestState_t hwState;
    flash_Size_t         unitSize;

    if ( FLASH_OPERATION_ERASE == operation )
    {
        unitSize = areaInfo->EraseSize;
    }
    else
    {
        unitSize = areaInfo->ProgramSize;
    }

    flash_Context.Operation.Type    = operation;
    flash_Context.Operation.Area    = *areaInfo;
    flash_Context.Operation.Address = address;
    flash_Context.Operation.Size    = size;
    flash_Context.Operation.Data    = data;
    flash_Context.Operation.UnitCnt = size / unitSize;
    flash_Context.Operation.UnitId  = 0u;

    flash_Context.OperationState = FLASH_STATE_BUSY;
    flash_Context.OperationError = FLASH_ERR_NONE;

    Flash_Hw_Clear_Flags( areaInfo->Bank );
    error = Flash_Hw_Wait_Ready( areaInfo->Bank );

    if ( FLASH_ERR_NONE == error )
    {
        hwState = Flash_Hw_Unlock( areaInfo->Bank );

        if ( FLASH_REQUEST_OK != hwState )
        {
            error = FLASH_ERR_PROTECTION;
        }
        else
        {
            /* No action required */
        }
    }
    else
    {
        /* No action required */
    }

    if ( ( FLASH_ERR_NONE == error ) && ( FLASH_OPERATION_WRITE == operation ) )
    {
        if ( FLASH_AREA_OTP == areaInfo->Type )
        {
            hwState = Flash_Hw_Start_OtpProgram();
        }
        else
        {
            hwState = Flash_Hw_Start_Program( areaInfo->Bank );
        }

        if ( FLASH_REQUEST_OK != hwState )
        {
            error = FLASH_ERR_SEQUENCE;
        }
        else
        {
            /* No action required */
        }
    }
    else
    {
        /* No action required */
    }

    if ( FLASH_ERR_NONE == error )
    {
        if ( FLASH_STYLE_INTERRUPT == flash_Context.Config.OperationStyle )
        {
            Flash_Hw_Set_Interrupts( areaInfo->Bank, FLASH_FUNCTION_ACTIVE );
        }
        else
        {
            /* No action required */
        }

        error = Flash_Start_Unit();
    }
    else
    {
        /* No action required */
    }

    if ( FLASH_ERR_NONE != error )
    {
        Flash_Finish( error );
    }
    else if ( FLASH_STYLE_BLOCKING == flash_Context.Config.OperationStyle )
    {
        error = Flash_Run_Blocking();
    }
    else
    {
        /* started: the operation is served by Flash_Task() or by the interrupt */
    }

    return (error);
}


/**
 * \brief Serves the running operation until it is finished (blocking style).
 *
 * The timeout is counted for every erase / program unit separately.
 *
 * \return Error mask of the operation, \ref FLASH_ERR_NONE if it succeeded
 */
static flash_Error_t Flash_Run_Blocking( void )
{
    flash_TimeoutCnt_t unitStartCnt = 0u;               /* value of the loop counter at the start of the actual unit */
    flash_Size_t       unitId       = flash_Context.Operation.UnitId;

    for ( flash_TimeoutCnt_t serviceCnt = 0u; FLASH_STATE_BUSY == flash_Context.OperationState; serviceCnt++ )
    {
        Flash_Service();

        if ( FLASH_STATE_BUSY == flash_Context.OperationState )
        {
            if ( unitId != flash_Context.Operation.UnitId )
            {
                unitId       = flash_Context.Operation.UnitId;
                unitStartCnt = serviceCnt + 1u;
            }
            else if ( FLASH_HW_BUSY_TIMEOUT_CNT <= ( serviceCnt - unitStartCnt ) )
            {
                Flash_Finish( FLASH_ERR_TIMEOUT );
            }
            else
            {
                /* The unit is running */
            }
        }
        else
        {
            /* No action required */
        }
    }

    return (flash_Context.OperationError);
}


/**
 * \brief Starts the erase / program unit in progress of the running operation.
 *
 * \return Error mask of the start, \ref FLASH_ERR_NONE if the unit was started
 */
static flash_Error_t Flash_Start_Unit( void )
{
    flash_Error_t        error = FLASH_ERR_NONE;
    flash_RequestState_t hwState;
    flash_Size_t         offset;

    if ( FLASH_OPERATION_ERASE == flash_Context.Operation.Type )
    {
        offset  = flash_Context.Operation.UnitId * flash_Context.Operation.Area.EraseSize;
        hwState = Flash_Hw_Start_SectorErase( flash_Context.Operation.Area.Bank,
                                              Flash_Get_SectorId( &flash_Context.Operation.Area, flash_Context.Operation.Address + offset ) );

        if ( FLASH_REQUEST_OK != hwState )
        {
            error = FLASH_ERR_SEQUENCE;
        }
        else
        {
            /* No action required */
        }
    }
    else
    {
        offset = flash_Context.Operation.UnitId * flash_Context.Operation.Area.ProgramSize;
        error  = Flash_Write_Unit( &flash_Context.Operation.Area, flash_Context.Operation.Address + offset, &flash_Context.Operation.Data[ offset ] );
    }

    return (error);
}


/**
 * \brief Moves the running operation: reads the result of the finished unit and starts the next one or finishes.
 *
 * Does nothing if no operation runs or the controller is busy. The operation callback is called when the
 * operation is finished in the polling or the interrupt style.
 */
static void Flash_Service( void )
{
    flash_Error_t         error     = FLASH_ERR_NONE;
    flash_FlagState_t     busyState;
    flash_FlagState_t     finished = FLASH_FLAG_INACTIVE;
    flash_OperationType_t operation = FLASH_OPERATION_NONE;

    if ( FLASH_STATE_BUSY == flash_Context.OperationState )
    {
        busyState = Flash_Hw_Get_BusyState( flash_Context.Operation.Area.Bank );

        if ( FLASH_FLAG_ACTIVE != busyState )
        {
            error     = Flash_Hw_Get_Result( flash_Context.Operation.Area.Bank );
            finished  = FLASH_FLAG_ACTIVE;
            operation = flash_Context.Operation.Type;

            if ( FLASH_ERR_NONE == error )
            {
                flash_Context.Operation.UnitId++;

                if ( flash_Context.Operation.UnitId < flash_Context.Operation.UnitCnt )
                {
                    error = Flash_Start_Unit();

                    if ( FLASH_ERR_NONE == error )
                    {
                        finished = FLASH_FLAG_INACTIVE;
                    }
                    else
                    {
                        /* No action required */
                    }
                }
                else
                {
                    /* No action required */
                }
            }
            else
            {
                /* No action required */
            }

            if ( FLASH_FLAG_ACTIVE == finished )
            {
                Flash_Finish( error );

                if (    ( FLASH_STYLE_BLOCKING != flash_Context.Config.OperationStyle )
                     && ( FLASH_NULL_PTR != flash_Context.Config.OperationCallback ) )
                {
                    flash_Context.Config.OperationCallback( flash_Context.Config.PeriphId, operation, flash_Context.Operation.Address, flash_Context.Operation.Size, error );
                }
                else
                {
                    /* No action required */
                }
            }
            else
            {
                /* No action required */
            }
        }
        else
        {
            /* No action required */
        }
    }
    else
    {
        /* No action required */
    }
}


/**
 * \brief Reads the ECC flags and reports the new errors by the error callback (polling and interrupt style).
 */
static void Flash_Service_Ecc( void )
{
    flash_Error_t eccError;

    eccError = Flash_Latch_Ecc();

    if ( ( FLASH_ERR_NONE != eccError ) && ( FLASH_NULL_PTR != flash_Context.Config.ErrorCallback ) )
    {
        flash_Context.Config.ErrorCallback( flash_Context.Config.PeriphId, eccError, flash_Context.Ecc.Address );
    }
    else
    {
        /* No action required */
    }
}


/**
 * \brief Finishes the running operation: disables the programming / erase request and the interrupts, locks the
 *        control register of the bank and stores the result.
 *
 * \param error: Error mask of the operation
 *
 * \note No cache maintenance (see the file header): the caches of the Cortex-M7 are not enabled by the platform.
 */
static void Flash_Finish( flash_Error_t error )
{
    flash_BankId_t bankId = flash_Context.Operation.Area.Bank;

    Flash_Hw_Stop_SectorErase( bankId );
    Flash_Hw_Stop_Program( bankId );

    if ( FLASH_AREA_OTP == flash_Context.Operation.Area.Type )
    {
        Flash_Hw_Stop_OtpProgram();
    }
    else
    {
        /* User flash: no OTP programming */
    }

    if ( FLASH_STYLE_INTERRUPT == flash_Context.Config.OperationStyle )
    {
        Flash_Hw_Set_Interrupts( bankId, FLASH_FUNCTION_INACTIVE );
    }
    else
    {
        /* No operation interrupts enabled */
    }

    Flash_Hw_Lock( bankId );

    Flash_Set_Result( error );
}


/**
 * \brief Handler of the flash interrupt: serves the running operation and the ECC errors.
 */
static void Flash_Irq_Handler( void )
{
    Flash_Service();
    Flash_Service_Ecc();

    __DSB();                                            /* the flags are cleared before the return from the interrupt */
}


/**
 * \brief Enables the interrupts of the ECC errors, registers, prioritizes and enables the flash interrupt.
 *
 * \param irqPrio: Priority of the interrupt
 *
 * \return \ref FLASH_REQUEST_OK if the control registers were unlocked and the NVIC module accepted the configuration
 */
static flash_RequestState_t Flash_Init_Interrupt( flash_IrqPrio_t irqPrio )
{
    flash_RequestState_t retState;
    nvic_RequestState_t  nvicState = NVIC_REQUEST_ERROR;

    retState = Flash_Hw_Set_EccInterrupt( FLASH_FUNCTION_ACTIVE );     /* first: the NVIC stays untouched if it fails */

    if ( FLASH_REQUEST_OK == retState )
    {
        nvicState = Nvic_Set_PeriphIrq_Handler( NVIC_PERIPH_IRQ_FLASH, Flash_Irq_Handler );
    }
    else
    {
        /* The control registers can not be unlocked */
    }

    if ( NVIC_REQUEST_OK == nvicState )
    {
        nvicState = Nvic_Set_PeriphIrq_Prio( NVIC_PERIPH_IRQ_FLASH, irqPrio );
    }
    else
    {
        /* Not registered */
    }

    if ( NVIC_REQUEST_OK == nvicState )
    {
        nvicState = Nvic_Set_PeriphIrq_Active( NVIC_PERIPH_IRQ_FLASH );
    }
    else
    {
        /* Not prioritized */
    }

    if ( NVIC_REQUEST_OK != nvicState )
    {
        retState = FLASH_REQUEST_ERROR;
    }
    else
    {
        /* The flash interrupt is enabled */
    }

    return (retState);
}


/**
 * \brief Disables the interrupts of the ECC errors and the flash interrupt.
 *
 * \return \ref FLASH_REQUEST_OK if the interrupts were disabled
 */
static flash_RequestState_t Flash_Deinit_Interrupt( void )
{
    flash_RequestState_t retState;
    nvic_RequestState_t  nvicState;

    retState  = Flash_Hw_Set_EccInterrupt( FLASH_FUNCTION_INACTIVE );
    nvicState = Nvic_Set_PeriphIrq_Inactive( NVIC_PERIPH_IRQ_FLASH );

    if ( NVIC_REQUEST_OK != nvicState )
    {
        retState = FLASH_REQUEST_ERROR;
    }
    else
    {
        /* The flash interrupt is disabled */
    }

    return (retState);
}


/**
 * \brief Starts the programming of one program unit of an area (the end is signaled by the status flags).
 *
 * \param areaInfo [in]: Area that contains the unit
 * \param address: Address of the unit
 * \param data [in]: Data of the unit
 *
 * \return Error mask, \ref FLASH_ERR_NONE if the unit was programmed
 */
static flash_Error_t Flash_Write_Unit( const flash_AreaInfo_t * const areaInfo, flash_Address_t address, const flash_DataByte_t * const data )
{
    flash_Error_t error;

    if ( FLASH_AREA_USER != areaInfo->Type )
    {
        error = Flash_Write_HalfWord( address, data );          /* OTP: 16 bit */
    }
    else
    {
        error = Flash_Write_FlashWord( address, data );
    }

    return (error);
}


/**
 * \brief Writes one half word of the OTP area (the programming runs in the controller).
 *
 * \param address: Address of the half word (aligned to 2 bytes)
 * \param data [in]: 2 bytes of data (any alignment, little endian)
 *
 * \return Error mask, \ref FLASH_ERR_NONE if the half word was programmed
 */
static flash_Error_t Flash_Write_HalfWord( flash_Address_t address, const flash_DataByte_t * const data )
{
    flash_Error_t error;
    uint16_t      value;

    value = (uint16_t)( (uint16_t)data[ 0 ] | (uint16_t)( (uint16_t)data[ 1 ] << FLASH_BITS_PER_BYTE ) );

    Flash_Hw_Program_HalfWord( address, value );

    error = FLASH_ERR_NONE;                             /* the end of the programming is signaled by the status flags */

    return (error);
}


/**
 * \brief Writes one flash word (the programming runs in the controller).
 *
 * \param address: Address of the flash word (aligned to \ref FLASH_HW_FLASHWORD_SIZE)
 * \param data [in]: \ref FLASH_HW_FLASHWORD_SIZE bytes of data (any alignment, little endian words)
 *
 * \return Error mask, \ref FLASH_ERR_NONE if the flash word was programmed
 */
static flash_Error_t Flash_Write_FlashWord( flash_Address_t address, const flash_DataByte_t * const data )
{
    flash_Error_t error;
    uint32_t      words[ FLASH_HW_FLASHWORD_WORD_CNT ];

    for ( uint32_t wordId = 0u; wordId < FLASH_HW_FLASHWORD_WORD_CNT; wordId++ )
    {
        words[ wordId ] = 0u;

        for ( uint32_t byteId = 0u; byteId < FLASH_BYTES_PER_WORD; byteId++ )
        {
            words[ wordId ] |= (uint32_t)data[ ( wordId * FLASH_BYTES_PER_WORD ) + byteId ] << ( FLASH_BITS_PER_BYTE * byteId );
        }
    }

    Flash_Hw_Program_FlashWord( address, words );

    error = FLASH_ERR_NONE;                             /* the end of the programming is signaled by the status flags */

    return (error);
}


/**
 * \brief Reads the ECC flags of the controller, adds them to the latched ECC state and clears the flags.
 *
 * \return ECC errors flagged since the last call (\ref FLASH_ERR_NONE if none)
 */
static flash_Error_t Flash_Latch_Ecc( void )
{
    flash_EccState_t eccState = { FLASH_ERR_NONE, 0u };

    eccState.Error = Flash_Hw_Read_Ecc( &eccState.Address );

    if ( FLASH_ERR_NONE != eccState.Error )
    {
        Flash_Hw_Clear_Ecc( eccState.Error );
    }
    else
    {
        /* No ECC error flagged */
    }

    Flash_Store_Ecc( &eccState );

    return (eccState.Error);
}


/**
 * \brief Takes the ECC flags raised by the read of one byte by the module and collects them for the whole read.
 *
 * The address of an error is the address of the ECC unit that holds the byte read (flash word of the user flash,
 * 16-bit word of the OTP area), not the address register of the controller: STM32H7A3 / H7B0 / H7B3 report an error
 * of the OTP area without the OTP flag of FLASH_ECC_FA1R (measured on STM32H7A3: 64 of 64 reads of blank OTP words,
 * RM0455 Rev 13 4.9.23 states the flag is set), the register can not tell it from an error of the first 4 KB of the
 * bank 1. The same on every line, the flags are cleared after every byte. The first uncorrectable error of the read
 * gives the address, a corrected error only while no uncorrectable error is collected.
 *
 * \param areaType: Type of the area that holds the byte
 * \param address: Address of the byte read
 * \param readEcc [in,out]: ECC errors of the read and the address of the error
 */
static void Flash_Collect_ReadEcc( flash_AreaType_t areaType,
                                   flash_Address_t address,
                                   flash_EccState_t * const readEcc )
{
    flash_Error_t   eccError;
    flash_Address_t regAddress  = 0u;                   /* address register of the controller, not used */
    flash_Address_t unitAddress = 0u;

    eccError = Flash_Hw_Read_Ecc( &regAddress );

    if ( FLASH_ERR_NONE != eccError )
    {
        Flash_Hw_Clear_Ecc( eccError );

        if ( FLASH_AREA_OTP == areaType )
        {
            unitAddress = address & ~(flash_Address_t)( FLASH_BYTES_PER_HALFWORD - 1u );
        }
        else
        {
            unitAddress = address & ~(flash_Address_t)( FLASH_HW_FLASHWORD_SIZE - 1u );
        }

        if (    ( 0u != ( eccError & FLASH_ERR_ECC_DETECTED ) )
             && ( 0u == ( readEcc->Error & FLASH_ERR_ECC_DETECTED ) ) )
        {
            readEcc->Address = unitAddress;                 /* first uncorrectable error of the read */
        }
        else if ( FLASH_ERR_NONE == readEcc->Error )
        {
            readEcc->Address = unitAddress;                 /* first corrected error of the read */
        }
        else
        {
            /* The address of an earlier error of the read is kept */
        }

        readEcc->Error |= eccError;
    }
    else
    {
        /* No ECC error flagged by the read of the byte */
    }
}


/**
 * \brief Adds ECC errors to the latched ECC state.
 *
 * The address of an uncorrectable error replaces the latched address, the address of a corrected error is taken
 * only while no uncorrectable error is latched.
 *
 * \param eccState: ECC errors and the address of the error (nothing is stored without an error)
 */
static void Flash_Store_Ecc( const flash_EccState_t * const eccState )
{
    if ( FLASH_ERR_NONE != eccState->Error )
    {
        if (    ( 0u != ( eccState->Error & FLASH_ERR_ECC_DETECTED ) )
             || ( 0u == ( flash_Context.Ecc.Error & FLASH_ERR_ECC_DETECTED ) ) )
        {
            flash_Context.Ecc.Address = eccState->Address;
        }
        else
        {
            /* The address of a latched uncorrectable error is kept */
        }

        flash_Context.Ecc.Error |= eccState->Error;
    }
    else
    {
        /* No ECC error */
    }
}


/**
 * \brief Stores the result of an operation.
 *
 * \param error: Error mask of the finished operation
 */
static void Flash_Set_Result( flash_Error_t error )
{
    flash_Context.OperationError = error;

    if ( FLASH_ERR_NONE == error )
    {
        flash_Context.OperationState = FLASH_STATE_IDLE;
    }
    else
    {
        flash_Context.OperationState = FLASH_STATE_FAILED;
    }
}
