/**
 * \author Mr.Nobody
 * \file Flash.c
 * \ingroup Flash
 * \brief Internal flash memory controller (FLASH) MCAL module common functionality (STM32C0)
 *
 * Public interface of the module for STM32C0 (the same interface as of the other families, see the README). The memory
 * map (areas) is in Flash_Map.c, the register level functionality in Flash_Hw.c.
 *
 * Implemented: initialization (the flash interface clock is requested from the Rcc module), read, blank check, page
 * erase and double word write of the user flash, double word write of the OTP area, the blocking, polling and
 * interrupt style and the state of the operation. The control register is unlocked only for the time of an
 * operation. STM32C0 has no ECC, no high-cycle data flash and no TrustZone: the ECC functions and the configuration
 * of the areas return an error, \ref Flash_Handle_Nmi does nothing, TrustZone is reported inactive.
 *
 * \note STM32C0 has one bank: during an erase or a write every read of the flash (also the fetch of the code and of
 *       the interrupt vectors) stalls until the operation finishes (RM0490 Rev 6 4.3.4). The polling and the interrupt
 *       style return before the end, the code that runs from the flash waits at its next flash access.
 *
 */
/* ============================== INCLUDES ================================== */
#include "Flash.h"                          /* Memory map                     */
#include "Flash_Hw.h"                       /* Register level functionality   */
#include "Flash_Port.h"                     /* Own port file include          */
#include "Flash_Types.h"                    /* Module types definitions       */
#include "Rcc_Port.h"                       /* Flash interface clock          */
#include "Nvic_Port.h"                      /* Flash interrupt                */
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

/** Mask of the byte offset in a 32-bit word */
#define FLASH_WORD_OFFSET_MASK      ( FLASH_BYTES_PER_WORD - 1u )

/** Mask of a byte */
#define FLASH_BYTE_MASK             ( 0xFFu )

/** No access window in the configuration, empty window */
#define FLASH_WINDOW_NONE           ( 0u )

/** Remainder of an aligned address or size */
#define FLASH_ALIGNED               ( 0u )

/** Unit size of an area that does not support the operation */
#define FLASH_UNIT_NONE             ( 0u )

/** Sector number of an empty secure watermark (STM32C0 has no TrustZone) */
#define FLASH_TZ_SECTOR_NONE        ( 0u )

/* ========================== LOCAL VARIABLES =============================== */

/** Context of the module */
static flash_Context_t flash_Context =
{
    .Initialized    = FLASH_FLAG_INACTIVE,
    .OperationState = FLASH_STATE_IDLE,
    .OperationError = FLASH_ERR_NONE,
};

/* ======================= FORWARD DECLARATIONS ============================= */

static flash_RequestState_t Flash_Check_PeriphId    ( flash_PeriphId_t periphId );
static flash_RequestState_t Flash_Check_Initialized ( flash_PeriphId_t periphId );
static flash_RequestState_t Flash_Check_Config      ( const flash_Config_t * const flashConfig );
static flash_RequestState_t Flash_Check_Windows     ( const flash_Config_t * const flashConfig );
static flash_RequestState_t Flash_Check_Alignment   ( const flash_AreaInfo_t * const areaInfo,
                                                      flash_Size_t unitSize,
                                                      flash_Address_t address,
                                                      flash_Size_t size );
static flash_RequestState_t Flash_Check_Access      ( flash_Address_t address,
                                                      flash_Size_t size );
static flash_RequestState_t Flash_Check_Request     ( flash_PeriphId_t periphId,
                                                      flash_Address_t address,
                                                      flash_Size_t size,
                                                      flash_OperationType_t operation,
                                                      flash_AreaInfo_t * const areaInfo );
static flash_Size_t         Flash_Get_UnitSize      ( const flash_AreaInfo_t * const areaInfo,
                                                      flash_OperationType_t operation );
static flash_FlagState_t    Flash_Is_Blank          ( flash_Address_t address,
                                                      flash_Size_t size );
static flash_DataByte_t     Flash_Read_Byte         ( flash_Address_t address );
static flash_Error_t        Flash_Run_Operation     ( flash_OperationType_t operation,
                                                      const flash_AreaInfo_t * const areaInfo,
                                                      flash_Address_t address,
                                                      const flash_DataByte_t * const data,
                                                      flash_Size_t size );
static flash_Error_t        Flash_Run_Blocking      ( void );
static flash_Error_t        Flash_Start_Unit        ( void );
static void                 Flash_Write_DoubleWord  ( flash_Address_t address,
                                                      const flash_DataByte_t * const data );
static void                 Flash_Service           ( void );
static void                 Flash_Finish            ( flash_Error_t error );
static void                 Flash_Set_Result        ( flash_Error_t error );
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

    return ( retVersion );
}


/**
 * \brief Initialization of the module.
 *
 * Checks the configuration and the access windows, requests the flash interface clock from the Rcc module (RCC
 * FLASHEN, enabled after the reset; the module never disables it), locks the control register and clears the flags.
 * In the interrupt style the flash interrupt is registered, prioritized and enabled through the Nvic module; in the
 * polling style the module is served by \ref Flash_Task.
 *
 * Every access window of the configuration has to lie inside one area and to be aligned to the erase unit of that
 * area (to the program unit if the area can not be erased). Erase and write are accepted only inside one access
 * window.
 *
 * \param flashConfig [in]: Pointer to the configuration structure
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was success, otherwise returns
 *         \ref FLASH_REQUEST_ERROR (invalid configuration or access window, the module is already initialized, the
 *         clock or the interrupt can not be configured).
 */
flash_RequestState_t Flash_Init( const flash_Config_t * const flashConfig )
{
    flash_RequestState_t retState = Flash_Check_Config( flashConfig );

    if( FLASH_REQUEST_OK == retState )
    {
        retState = Flash_Check_Windows( flashConfig );
    }
    else
    {
        /* Invalid configuration */
    }

    if( FLASH_REQUEST_OK == retState )
    {
        const rcc_RequestState_t rccState = Rcc_Set_PeriphActive( RCC_PERIPH_FLASH );

        if( RCC_REQUEST_OK == rccState )
        {
            Flash_Hw_Lock();
            Flash_Hw_Clear_Flags();

            flash_Context.Config         = *flashConfig;
            flash_Context.OperationState = FLASH_STATE_IDLE;
            flash_Context.OperationError = FLASH_ERR_NONE;
            flash_Context.Initialized    = FLASH_FLAG_ACTIVE;
        }
        else
        {
            /* The flash interface clock can not be enabled */
            retState = FLASH_REQUEST_ERROR;
        }
    }
    else
    {
        /* Invalid access window or the module is already initialized */
    }

    if( ( FLASH_REQUEST_OK      == retState                    ) &&
        ( FLASH_STYLE_INTERRUPT == flashConfig->OperationStyle )    )
    {
        retState = Flash_Init_Interrupt( flashConfig->IrqPrio );

        if( FLASH_REQUEST_OK != retState )
        {
            flash_Context.Initialized = FLASH_FLAG_INACTIVE;
        }
        else
        {
            /* The flash interrupt is enabled */
        }
    }
    else
    {
        /* Failed earlier or no interrupt style */
    }

    return ( retState );
}


/**
 * \brief Deinitialization of the module.
 *
 * Disables the flash interrupt (interrupt style) and locks the control register. The flash interface clock stays
 * enabled (RCC FLASHEN can be cleared only while the flash is powered down, the code runs from the flash).
 *
 * \param periphId: Controller
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was success, otherwise returns
 *         \ref FLASH_REQUEST_ERROR (not initialized, operation running, the interrupt can not be disabled - the module
 *         is deinitialized then).
 */
flash_RequestState_t Flash_Deinit( flash_PeriphId_t periphId )
{
    flash_RequestState_t retState = Flash_Check_Initialized( periphId );

    if( ( FLASH_REQUEST_OK == retState                     ) &&
        ( FLASH_STATE_BUSY != flash_Context.OperationState )    )
    {
        if( FLASH_STYLE_INTERRUPT == flash_Context.Config.OperationStyle )
        {
            retState = Flash_Deinit_Interrupt();
        }
        else
        {
            /* No interrupt registered */
        }

        Flash_Hw_Lock();

        flash_Context.Initialized    = FLASH_FLAG_INACTIVE;
        flash_Context.OperationState = FLASH_STATE_IDLE;
        flash_Context.OperationError = FLASH_ERR_NONE;
    }
    else
    {
        /* Not initialized or an operation runs */
        retState = FLASH_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Serves the operation started in the polling style.
 *
 * Does nothing in the other styles. Every call moves a running operation by one erase / program unit when the
 * controller has finished the previous one; the end of the operation is reported by the operation callback.
 * STM32C0 has no ECC, no error is reported by the error callback.
 */
void Flash_Task( void )
{
    if( ( FLASH_FLAG_ACTIVE   == flash_Context.Initialized           ) &&
        ( FLASH_STYLE_POLLING == flash_Context.Config.OperationStyle )    )
    {
        Flash_Service();
    }
    else
    {
        /* Not initialized or the operations are not served by the task */
    }
}


/**
 * \brief Initialization of the configuration structure to default values.
 *
 * Default configuration: blocking operations, interrupt priority 0, no callbacks, no access window (STM32C0 has no
 * high-cycle data flash): the application adds the windows it erases and writes, e.g. the Linker region USER_DATA.
 *
 * \param flashConfig [out]: Pointer to the configuration structure
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was success, otherwise returns
 *         \ref FLASH_REQUEST_ERROR.
 */
flash_RequestState_t Flash_Get_DefaultConfig( flash_Config_t * const flashConfig )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;

    if( FLASH_NULL_PTR != flashConfig )
    {
        flashConfig->PeriphId          = FLASH_PERIPH_1;
        flashConfig->OperationStyle    = FLASH_STYLE_BLOCKING;
        flashConfig->IrqPrio           = FLASH_DEFAULT_IRQ_PRIORITY;
        flashConfig->WindowCount       = FLASH_WINDOW_NONE;
        flashConfig->OperationCallback = FLASH_NULL_PTR;
        flashConfig->ErrorCallback     = FLASH_NULL_PTR;

        for( uint32_t windowId = 0u; FLASH_WINDOW_MAX > windowId; windowId++ )
        {
            flashConfig->Windows[windowId].Address = FLASH_WINDOW_NONE;
            flashConfig->Windows[windowId].Size    = FLASH_WINDOW_NONE;
        }

        retState = FLASH_REQUEST_OK;
    }
    else
    {
        /* No configuration structure */
    }

    return ( retState );
}


/**
 * \brief Reads the state of the module.
 *
 * \param periphId: Controller
 * \param periphState [out]: \ref FLASH_FLAG_ACTIVE if the module is initialized
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was success, otherwise returns
 *         \ref FLASH_REQUEST_ERROR.
 */
flash_RequestState_t Flash_Get_PeriphState( flash_PeriphId_t periphId, flash_FlagState_t * const periphState )
{
    flash_RequestState_t retState = Flash_Check_PeriphId( periphId );

    if( ( FLASH_REQUEST_OK == retState    ) &&
        ( FLASH_NULL_PTR   != periphState )    )
    {
        *periphState = flash_Context.Initialized;
    }
    else
    {
        /* Invalid controller or pointer */
        retState = FLASH_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads the count of the flash areas of the device (user flash, OTP).
 *
 * \param periphId: Controller
 * \param areaCount [out]: Count of the areas
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was success, otherwise returns
 *         \ref FLASH_REQUEST_ERROR.
 */
flash_RequestState_t Flash_Get_AreaCount( flash_PeriphId_t periphId, flash_AreaId_t * const areaCount )
{
    flash_RequestState_t retState = Flash_Check_PeriphId( periphId );
    flash_AreaInfo_t     areaList[FLASH_AREA_CNT_MAX];

    if( ( FLASH_REQUEST_OK == retState  ) &&
        ( FLASH_NULL_PTR   != areaCount )    )
    {
        *areaCount = Flash_Map_Build_AreaList( areaList );
    }
    else
    {
        /* Invalid controller or pointer */
        retState = FLASH_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads the description of a flash area.
 *
 * \param periphId: Controller
 * \param areaId: Index in the list of the areas (0 .. count - 1)
 * \param areaInfo [out]: Description of the area
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was success, otherwise returns
 *         \ref FLASH_REQUEST_ERROR.
 */
flash_RequestState_t Flash_Get_AreaInfo( flash_PeriphId_t periphId,
                                         flash_AreaId_t areaId,
                                         flash_AreaInfo_t * const areaInfo )
{
    flash_RequestState_t retState = Flash_Check_PeriphId( periphId );
    flash_AreaInfo_t     areaList[FLASH_AREA_CNT_MAX];

    if( ( FLASH_REQUEST_OK == retState ) &&
        ( FLASH_NULL_PTR   != areaInfo )    )
    {
        const flash_AreaId_t areaCnt = Flash_Map_Build_AreaList( areaList );

        if( areaCnt > areaId )
        {
            *areaInfo = areaList[areaId];
        }
        else
        {
            /* No such area */
            retState = FLASH_REQUEST_ERROR;
        }
    }
    else
    {
        /* Invalid controller or pointer */
        retState = FLASH_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads data of the flash with the check of the address.
 *
 * \param periphId: Controller
 * \param address: Address in an area
 * \param data [out]: Buffer for the data
 * \param size: Count of the bytes
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was success, otherwise returns
 *         \ref FLASH_REQUEST_ERROR.
 *
 * \note The range has to lie in one area. The flash is read by aligned 32-bit words (STM32C0 has no ECC, a read does
 *       not fail).
 */
flash_RequestState_t Flash_Get_Data( flash_PeriphId_t periphId,
                                     flash_Address_t address,
                                     flash_DataByte_t * const data,
                                     flash_Size_t size )
{
    flash_RequestState_t retState = Flash_Check_Initialized( periphId );
    flash_AreaInfo_t     areaInfo;

    if( ( FLASH_REQUEST_OK == retState ) &&
        ( FLASH_NULL_PTR   != data     )    )
    {
        retState = Flash_Map_Find_Area( address,
                                        size,
                                        &areaInfo );
    }
    else
    {
        /* Not initialized or no buffer */
        retState = FLASH_REQUEST_ERROR;
    }

    if( FLASH_REQUEST_OK == retState )
    {
        for( flash_Size_t byteId = 0u; size > byteId; byteId++ )
        {
            data[byteId] = Flash_Read_Byte( address + byteId );
        }
    }
    else
    {
        /* Invalid request */
    }

    return ( retState );
}


/**
 * \brief Checks that a range of the flash is blank (erased).
 *
 * \param periphId: Controller
 * \param address: Start address of the range
 * \param size: Size of the range in bytes
 * \param blankState [out]: \ref FLASH_FLAG_ACTIVE if the whole range is erased
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was success, otherwise returns
 *         \ref FLASH_REQUEST_ERROR.
 *
 * \note The range has to lie in one area. A byte is blank when it reads \ref FLASH_ERASED_VALUE (an OTP double word
 *       that holds a programmed 0 bit can not be written any more, the range of a write is checked whole).
 */
flash_RequestState_t Flash_Get_BlankState( flash_PeriphId_t periphId,
                                           flash_Address_t address,
                                           flash_Size_t size,
                                           flash_FlagState_t * const blankState )
{
    flash_RequestState_t retState = Flash_Check_Initialized( periphId );
    flash_AreaInfo_t     areaInfo;

    if( ( FLASH_REQUEST_OK == retState   ) &&
        ( FLASH_NULL_PTR   != blankState )    )
    {
        retState = Flash_Map_Find_Area( address,
                                        size,
                                        &areaInfo );
    }
    else
    {
        /* Not initialized or no output */
        retState = FLASH_REQUEST_ERROR;
    }

    if( FLASH_REQUEST_OK == retState )
    {
        *blankState = Flash_Is_Blank( address, size );
    }
    else
    {
        /* Invalid request */
    }

    return ( retState );
}


/**
 * \brief Starts an erase of whole pages of the user flash.
 *
 * \param periphId: Controller
 * \param address: Start address (aligned to the page, inside an access window)
 * \param size: Size in bytes (multiple of the page)
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was success, otherwise returns
 *         \ref FLASH_REQUEST_ERROR.
 *
 * \note The OTP area can not be erased. In the blocking style the function returns when the operation is finished,
 *       in the polling and the interrupt style it returns when the operation is started and the end is reported by
 *       the operation callback (\ref Flash_Task / the interrupt). The range has to lie inside one access window,
 *       otherwise the request fails with \ref FLASH_ERR_PROTECTION and no register is touched. The result of the
 *       operation is readable by \ref Flash_Get_OperationState and \ref Flash_Get_OperationError.
 */
flash_RequestState_t Flash_Set_EraseStart( flash_PeriphId_t periphId,
                                           flash_Address_t address,
                                           flash_Size_t size )
{
    flash_AreaInfo_t     areaInfo;
    flash_RequestState_t retState = Flash_Check_Request( periphId,
                                                         address,
                                                         size,
                                                         FLASH_OPERATION_ERASE,
                                                         &areaInfo );

    if( FLASH_REQUEST_OK == retState )
    {
        retState = Flash_Check_Access( address, size );
    }
    else
    {
        /* Invalid request */
    }

    if( FLASH_REQUEST_OK == retState )
    {
        const flash_Error_t error = Flash_Run_Operation( FLASH_OPERATION_ERASE,
                                                         &areaInfo,
                                                         address,
                                                         FLASH_NULL_PTR,
                                                         size );

        if( FLASH_ERR_NONE != error )
        {
            retState = FLASH_REQUEST_ERROR;
        }
        else
        {
            /* Erased (blocking style) or started */
        }
    }
    else
    {
        /* Invalid request or outside of the access windows */
    }

    return ( retState );
}


/**
 * \brief Starts a write of whole double words.
 *
 * \param periphId: Controller
 * \param address: Start address (aligned to the double word, inside an access window)
 * \param data [in]: Data to write
 * \param size: Size in bytes (multiple of the double word)
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was success, otherwise returns
 *         \ref FLASH_REQUEST_ERROR.
 *
 * \note User flash and OTP (write once: it has to be in an access window of the configuration). In the blocking style
 *       the function returns when the operation is finished, in the polling and the interrupt style it returns when
 *       the operation is started and the end is reported by the operation callback (\ref Flash_Task / the interrupt).
 *       The data of a write have to stay valid until the end. The range has to lie inside one access window,
 *       otherwise the request fails with \ref FLASH_ERR_PROTECTION. A destination that is not erased is refused
 *       (\ref FLASH_ERR_NOT_ERASED) before any register is touched.
 */
flash_RequestState_t Flash_Set_WriteStart( flash_PeriphId_t periphId,
                                           flash_Address_t address,
                                           const flash_DataByte_t * const data,
                                           flash_Size_t size )
{
    flash_AreaInfo_t     areaInfo;
    flash_RequestState_t retState = Flash_Check_Request( periphId,
                                                         address,
                                                         size,
                                                         FLASH_OPERATION_WRITE,
                                                         &areaInfo );

    if( ( FLASH_REQUEST_OK == retState ) &&
        ( FLASH_NULL_PTR   != data     )    )
    {
        retState = Flash_Check_Access( address, size );
    }
    else
    {
        /* Invalid request or no data */
        retState = FLASH_REQUEST_ERROR;
    }

    if( FLASH_REQUEST_OK == retState )
    {
        const flash_FlagState_t blankState = Flash_Is_Blank( address, size );
        flash_Error_t           error      = FLASH_ERR_NOT_ERASED;

        if( FLASH_FLAG_ACTIVE == blankState )
        {
            error = Flash_Run_Operation( FLASH_OPERATION_WRITE,
                                         &areaInfo,
                                         address,
                                         data,
                                         size );
        }
        else
        {
            /* The destination is not erased, no register is touched */
            Flash_Set_Result( error );
        }

        if( FLASH_ERR_NONE != error )
        {
            retState = FLASH_REQUEST_ERROR;
        }
        else
        {
            /* Written (blocking style) or started */
        }
    }
    else
    {
        /* Invalid request or outside of the access windows */
    }

    return ( retState );
}


/**
 * \brief Reads the state of the operation.
 *
 * \param periphId: Controller
 * \param operationState [out]: State of the operation
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was success, otherwise returns
 *         \ref FLASH_REQUEST_ERROR.
 */
flash_RequestState_t Flash_Get_OperationState( flash_PeriphId_t periphId,
                                               flash_OperationState_t * const operationState )
{
    flash_RequestState_t retState = Flash_Check_Initialized( periphId );

    if( ( FLASH_REQUEST_OK == retState       ) &&
        ( FLASH_NULL_PTR   != operationState )    )
    {
        *operationState = flash_Context.OperationState;
    }
    else
    {
        /* Not initialized or no output */
        retState = FLASH_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads the error mask of the last operation.
 *
 * \param periphId: Controller
 * \param operationError [out]: Error mask
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was success, otherwise returns
 *         \ref FLASH_REQUEST_ERROR.
 *
 * \note The mask of the last finished operation, \ref FLASH_ERR_NONE after a successful one.
 */
flash_RequestState_t Flash_Get_OperationError( flash_PeriphId_t periphId,
                                               flash_Error_t * const operationError )
{
    flash_RequestState_t retState = Flash_Check_Initialized( periphId );

    if( ( FLASH_REQUEST_OK == retState       ) &&
        ( FLASH_NULL_PTR   != operationError )    )
    {
        *operationError = flash_Context.OperationError;
    }
    else
    {
        /* Not initialized or no output */
        retState = FLASH_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads the state of the ECC, STM32C0 has no ECC.
 *
 * \param periphId: Controller
 * \param eccState [out]: ECC state (not written)
 *
 * \return Always \ref FLASH_REQUEST_ERROR
 */
flash_RequestState_t Flash_Get_EccState( flash_PeriphId_t periphId, flash_EccState_t * const eccState )
{
    (void)periphId;
    (void)eccState;

    return ( FLASH_REQUEST_ERROR );
}


/**
 * \brief Clears the state of the ECC, STM32C0 has no ECC.
 *
 * \param periphId: Controller
 *
 * \return Always \ref FLASH_REQUEST_ERROR
 */
flash_RequestState_t Flash_Set_EccStateClear( flash_PeriphId_t periphId )
{
    (void)periphId;

    return ( FLASH_REQUEST_ERROR );
}


/**
 * \brief Hook of the NMI handler for the uncorrectable ECC error, STM32C0 has no ECC: does nothing.
 */
void Flash_Handle_Nmi( void )
{
    return;
}


/**
 * \brief Reads the state of TrustZone, STM32C0 has no TrustZone.
 *
 * \param state [out]: State of TrustZone: always \ref FLASH_FUNCTION_INACTIVE with an empty secure watermark
 *
 * \return State of request execution. Returns \ref FLASH_REQUEST_OK if request was success, otherwise returns
 *         \ref FLASH_REQUEST_ERROR (not initialized, no output).
 *
 * \note Read-only, no register is read.
 */
flash_RequestState_t Flash_Get_TrustZoneState( flash_TrustZoneState_t * const state )
{
    flash_RequestState_t retState = Flash_Check_Initialized( FLASH_PERIPH_1 );

    if( ( FLASH_REQUEST_OK == retState ) &&
        ( FLASH_NULL_PTR   != state    )    )
    {
        state->TzState = FLASH_FUNCTION_INACTIVE;

        for( uint32_t bankId = 0u; FLASH_TZ_BANK_CNT > bankId; bankId++ )
        {
            state->SecureWatermark[bankId].StartSector = FLASH_TZ_SECTOR_NONE;
            state->SecureWatermark[bankId].EndSector   = FLASH_TZ_SECTOR_NONE;
        }
    }
    else
    {
        /* Not initialized or no output */
        retState = FLASH_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Requests a new size of a configurable area, STM32C0 has no configurable area.
 *
 * \param periphId: Controller
 * \param areaType: Type of the area
 * \param size: Requested usable size in bytes
 *
 * \return Always \ref FLASH_REQUEST_ERROR
 */
flash_RequestState_t Flash_Set_AreaSize( flash_PeriphId_t periphId, flash_AreaType_t areaType, flash_Size_t size )
{
    (void)periphId;
    (void)areaType;
    (void)size;

    return ( FLASH_REQUEST_ERROR );
}


/**
 * \brief Reads the state of the configuration of the configurable areas, STM32C0 has no configurable area.
 *
 * \param periphId: Controller
 * \param configState [out]: Configuration state (not written)
 *
 * \return Always \ref FLASH_REQUEST_ERROR
 */
flash_RequestState_t Flash_Get_ConfigState( flash_PeriphId_t periphId, flash_ConfigState_t * const configState )
{
    (void)periphId;
    (void)configState;

    return ( FLASH_REQUEST_ERROR );
}


/**
 * \brief Applies the new configuration of the configurable areas, STM32C0 has no configurable area (no reset is done).
 *
 * \param periphId: Controller
 *
 * \return Always \ref FLASH_REQUEST_ERROR
 */
flash_RequestState_t Flash_Set_ConfigApply( flash_PeriphId_t periphId )
{
    (void)periphId;

    return ( FLASH_REQUEST_ERROR );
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

    if( FLASH_PERIPH_CNT > periphId )
    {
        retState = FLASH_REQUEST_OK;
    }
    else
    {
        /* No such controller */
    }

    return ( retState );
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
    flash_RequestState_t retState = Flash_Check_PeriphId( periphId );

    if( ( FLASH_REQUEST_OK  == retState                  ) &&
        ( FLASH_FLAG_ACTIVE == flash_Context.Initialized )    )
    {
        retState = FLASH_REQUEST_OK;
    }
    else
    {
        /* Invalid controller or not initialized */
        retState = FLASH_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Checks the configuration given to \ref Flash_Init and that the module is not initialized.
 *
 * \param flashConfig [in]: Configuration
 *
 * \return \ref FLASH_REQUEST_OK if the configuration is valid
 */
static flash_RequestState_t Flash_Check_Config( const flash_Config_t * const flashConfig )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;

    if( ( FLASH_NULL_PTR        != flashConfig                 ) &&
        ( FLASH_FLAG_INACTIVE   == flash_Context.Initialized   ) &&
        ( FLASH_PERIPH_CNT      >  flashConfig->PeriphId       ) &&
        ( FLASH_STYLE_INTERRUPT >= flashConfig->OperationStyle ) &&
        ( FLASH_WINDOW_MAX      >= flashConfig->WindowCount    )    )
    {
        retState = FLASH_REQUEST_OK;
    }
    else
    {
        /* No configuration, already initialized or an invalid member */
    }

    return ( retState );
}


/**
 * \brief Checks the access windows of the configuration given to \ref Flash_Init.
 *
 * A window has to lie inside one area and to be aligned (address and size) to the erase unit of the area, to the
 * program unit if the area can not be erased.
 *
 * \param flashConfig [in]: Checked configuration
 *
 * \return \ref FLASH_REQUEST_OK if all windows are valid
 */
static flash_RequestState_t Flash_Check_Windows( const flash_Config_t * const flashConfig )
{
    flash_RequestState_t retState = FLASH_REQUEST_OK;

    for( uint32_t windowId = 0u;
         ( flashConfig->WindowCount > windowId ) &&
         ( FLASH_REQUEST_OK         == retState );
         windowId++ )
    {
        const flash_Window_t * const window = &flashConfig->Windows[windowId];
        flash_AreaInfo_t             areaInfo;

        retState = Flash_Map_Find_Area( window->Address,
                                        window->Size,
                                        &areaInfo );

        if( FLASH_REQUEST_OK == retState )
        {
            flash_Size_t unitSize = areaInfo.EraseSize;

            if( FLASH_UNIT_NONE == unitSize )
            {
                unitSize = areaInfo.ProgramSize;
            }
            else
            {
                /* The window is aligned to the erase unit */
            }

            retState = Flash_Check_Alignment( &areaInfo,
                                              unitSize,
                                              window->Address,
                                              window->Size );
        }
        else
        {
            /* The window is not inside of one area */
        }
    }

    return ( retState );
}


/**
 * \brief Checks that a range is aligned (start relative to the area and size) to a unit.
 *
 * \param areaInfo [in]: Area of the range
 * \param unitSize: Unit in bytes (0 = the operation is not supported by the area)
 * \param address: Start address of the range
 * \param size: Size of the range in bytes
 *
 * \return \ref FLASH_REQUEST_OK if the range is aligned to the unit
 */
static flash_RequestState_t Flash_Check_Alignment( const flash_AreaInfo_t * const areaInfo,
                                                   flash_Size_t unitSize,
                                                   flash_Address_t address,
                                                   flash_Size_t size )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;

    if( FLASH_UNIT_NONE != unitSize )
    {
        const flash_Size_t addressRest = ( ( address - areaInfo->Address ) % unitSize );
        const flash_Size_t sizeRest    = ( size % unitSize );

        if( ( FLASH_ALIGNED == addressRest ) &&
            ( FLASH_ALIGNED == sizeRest    )    )
        {
            retState = FLASH_REQUEST_OK;
        }
        else
        {
            /* Not aligned to the unit */
        }
    }
    else
    {
        /* The area does not support the operation */
    }

    return ( retState );
}


/**
 * \brief Checks that a range lies inside one access window.
 *
 * A range outside of the windows is refused: the operation fails with \ref FLASH_ERR_PROTECTION and no register is
 * touched.
 *
 * \param address: Start address of the range
 * \param size: Size of the range in bytes (at least 1)
 *
 * \return \ref FLASH_REQUEST_OK if the whole range lies inside one window
 */
static flash_RequestState_t Flash_Check_Access( flash_Address_t address,
                                                flash_Size_t size )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;

    for( uint32_t windowId = 0u; flash_Context.Config.WindowCount > windowId; windowId++ )
    {
        const flash_Window_t * const window = &flash_Context.Config.Windows[windowId];

        if( ( address                       >= window->Address         ) &&
            ( size                          <= window->Size            ) &&
            ( ( address - window->Address ) <= ( window->Size - size ) )    )
        {
            retState = FLASH_REQUEST_OK;
        }
        else
        {
            /* The range is not inside of this window */
        }
    }

    if( FLASH_REQUEST_OK != retState )
    {
        Flash_Set_Result( FLASH_ERR_PROTECTION );
    }
    else
    {
        /* Inside of a window */
    }

    return ( retState );
}


/**
 * \brief Checks a request of an erase or a write: module state, area, unit of the area and alignment.
 *
 * \param periphId: Controller
 * \param address: Start address
 * \param size: Size in bytes
 * \param operation: Erase or write
 * \param areaInfo [out]: Area that contains the range
 *
 * \return \ref FLASH_REQUEST_OK if the request can be executed
 */
static flash_RequestState_t Flash_Check_Request( flash_PeriphId_t periphId,
                                                 flash_Address_t address,
                                                 flash_Size_t size,
                                                 flash_OperationType_t operation,
                                                 flash_AreaInfo_t * const areaInfo )
{
    flash_RequestState_t retState = Flash_Check_Initialized( periphId );

    if( ( FLASH_REQUEST_OK == retState                     ) &&
        ( FLASH_STATE_BUSY != flash_Context.OperationState )    )
    {
        retState = Flash_Map_Find_Area( address,
                                        size,
                                        areaInfo );
    }
    else
    {
        /* Not initialized or an operation runs */
        retState = FLASH_REQUEST_ERROR;
    }

    if( FLASH_REQUEST_OK == retState )
    {
        const flash_Size_t unitSize = Flash_Get_UnitSize( areaInfo, operation );

        retState = Flash_Check_Alignment( areaInfo,
                                          unitSize,
                                          address,
                                          size );
    }
    else
    {
        /* The range is not inside of one area */
    }

    return ( retState );
}


/**
 * \brief Returns the unit of an operation in an area.
 *
 * \param areaInfo [in]: Area
 * \param operation: Erase or write
 *
 * \return Erase unit or program unit in bytes (0 if the area does not support the operation)
 */
static flash_Size_t Flash_Get_UnitSize( const flash_AreaInfo_t * const areaInfo,
                                        flash_OperationType_t operation )
{
    flash_Size_t unitSize = areaInfo->ProgramSize;

    if( FLASH_OPERATION_ERASE == operation )
    {
        unitSize = areaInfo->EraseSize;
    }
    else
    {
        /* Write: program unit */
    }

    return ( unitSize );
}


/**
 * \brief Checks that a range of the memory is erased (every byte has the erased value).
 *
 * \param address: Start address
 * \param size: Size in bytes
 *
 * \return \ref FLASH_FLAG_ACTIVE if the range is blank
 */
static flash_FlagState_t Flash_Is_Blank( flash_Address_t address,
                                         flash_Size_t size )
{
    flash_FlagState_t isBlank = FLASH_FLAG_ACTIVE;

    for( flash_Size_t byteId = 0u;
         ( size              >  byteId  ) &&
         ( FLASH_FLAG_ACTIVE == isBlank );
         byteId++ )
    {
        const flash_DataByte_t byteValue = Flash_Read_Byte( address + byteId );

        if( FLASH_ERASED_VALUE != byteValue )
        {
            isBlank = FLASH_FLAG_INACTIVE;
        }
        else
        {
            /* Erased byte */
        }
    }

    return ( isBlank );
}


/**
 * \brief Reads one byte of the flash from the aligned 32-bit word that holds it (little endian).
 *
 * \param address: Address of the byte
 *
 * \return Value of the byte
 */
static flash_DataByte_t Flash_Read_Byte( flash_Address_t address )
{
    const flash_Address_t wordAddress = ( address & ~(flash_Address_t)FLASH_WORD_OFFSET_MASK );
    const uint32_t        byteShift   = ( ( address & FLASH_WORD_OFFSET_MASK ) * FLASH_BITS_PER_BYTE );
    const uint32_t        wordValue   = *(const volatile uint32_t *)(uintptr_t)wordAddress;

    return ( (flash_DataByte_t)( ( wordValue >> byteShift ) & FLASH_BYTE_MASK ) );
}


/**
 * \brief Starts an erase or a write and, in the blocking style, runs it to the end.
 *
 * Clears the flags, waits until the controller is idle, unlocks the control register (it is locked again when the
 * operation finishes), enables the programming for a write, the interrupts in the interrupt style and starts the first
 * erase / program unit.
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
static flash_Error_t Flash_Run_Operation( flash_OperationType_t operation,
                                          const flash_AreaInfo_t * const areaInfo,
                                          flash_Address_t address,
                                          const flash_DataByte_t * const data,
                                          flash_Size_t size )
{
    const flash_Size_t unitSize = Flash_Get_UnitSize( areaInfo, operation );
    flash_Error_t      error    = FLASH_ERR_NONE;

    flash_Context.Operation.Type    = operation;
    flash_Context.Operation.Area    = *areaInfo;
    flash_Context.Operation.Address = address;
    flash_Context.Operation.Size    = size;
    flash_Context.Operation.Data    = data;
    flash_Context.Operation.UnitCnt = ( size / unitSize );
    flash_Context.Operation.UnitId  = 0u;

    flash_Context.OperationState = FLASH_STATE_BUSY;
    flash_Context.OperationError = FLASH_ERR_NONE;

    Flash_Hw_Clear_Flags();
    error = Flash_Hw_Wait_Idle();

    if( FLASH_ERR_NONE == error )
    {
        const flash_RequestState_t unlockState = Flash_Hw_Unlock();

        if( FLASH_REQUEST_OK != unlockState )
        {
            error = FLASH_ERR_PROTECTION;
        }
        else
        {
            /* The control register is unlocked */
        }
    }
    else
    {
        /* The controller stays busy */
    }

    if( ( FLASH_ERR_NONE        == error     ) &&
        ( FLASH_OPERATION_WRITE == operation )    )
    {
        const flash_RequestState_t programState = Flash_Hw_Start_Program();

        if( FLASH_REQUEST_OK != programState )
        {
            error = FLASH_ERR_SEQUENCE;
        }
        else
        {
            /* The programming is enabled */
        }
    }
    else
    {
        /* Failed earlier or an erase */
    }

    if( FLASH_ERR_NONE == error )
    {
        if( FLASH_STYLE_INTERRUPT == flash_Context.Config.OperationStyle )
        {
            Flash_Hw_Set_Interrupts( FLASH_FUNCTION_ACTIVE );
        }
        else
        {
            /* No operation interrupts */
        }

        error = Flash_Start_Unit();
    }
    else
    {
        /* Failed earlier */
    }

    if( FLASH_ERR_NONE != error )
    {
        Flash_Finish( error );
    }
    else if( FLASH_STYLE_BLOCKING == flash_Context.Config.OperationStyle )
    {
        error = Flash_Run_Blocking();
    }
    else
    {
        /* Started: the operation is served by Flash_Task() or by the interrupt */
    }

    return ( error );
}


/**
 * \brief Serves the running operation until it is finished (blocking style).
 *
 * Every pass waits (bounded, \ref FLASH_HW_BUSY_TIMEOUT_CNT) for the end of the unit in progress, reads its result and
 * starts the next unit or finishes the operation.
 *
 * \return Error mask of the operation, \ref FLASH_ERR_NONE if it succeeded
 */
static flash_Error_t Flash_Run_Blocking( void )
{
    const flash_Size_t unitCnt = flash_Context.Operation.UnitCnt;

    for( flash_Size_t unitIdx = 0u;
         ( unitCnt          >  unitIdx                      ) &&
         ( FLASH_STATE_BUSY == flash_Context.OperationState );
         unitIdx++ )
    {
        const flash_Error_t waitError = Flash_Hw_Wait_Idle();

        if( FLASH_ERR_NONE == waitError )
        {
            Flash_Service();
        }
        else
        {
            /* The unit did not finish in time */
            Flash_Finish( waitError );
        }
    }

    return ( flash_Context.OperationError );
}


/**
 * \brief Starts the erase / program unit in progress of the running operation.
 *
 * \return Error mask of the start, \ref FLASH_ERR_NONE if the unit was started
 */
static flash_Error_t Flash_Start_Unit( void )
{
    const flash_Operation_t * const operation = &flash_Context.Operation;
    flash_Error_t                   error     = FLASH_ERR_NONE;

    if( FLASH_OPERATION_ERASE == operation->Type )
    {
        const flash_Size_t         offset     = ( operation->UnitId * operation->Area.EraseSize );
        const flash_PageId_t       pageId     = Flash_Map_Get_PageId( &operation->Area,
                                                                      operation->Address + offset );
        const flash_RequestState_t eraseState = Flash_Hw_Start_PageErase( pageId );

        if( FLASH_REQUEST_OK != eraseState )
        {
            error = FLASH_ERR_SEQUENCE;
        }
        else
        {
            /* The page erase runs */
        }
    }
    else
    {
        const flash_Size_t offset = ( operation->UnitId * operation->Area.ProgramSize );

        Flash_Write_DoubleWord( operation->Address + offset,
                                &operation->Data[offset] );
    }

    return ( error );
}


/**
 * \brief Writes one double word (the programming runs in the controller, its end is signaled by the status flags).
 *
 * \param address: Address of the double word (aligned to \ref FLASH_HW_DOUBLEWORD_SIZE)
 * \param data [in]: \ref FLASH_HW_DOUBLEWORD_SIZE bytes of data (any alignment, little endian words)
 */
static void Flash_Write_DoubleWord( flash_Address_t address,
                                    const flash_DataByte_t * const data )
{
    uint32_t words[FLASH_HW_DOUBLEWORD_WORD_CNT];

    for( uint32_t wordId = 0u; FLASH_HW_DOUBLEWORD_WORD_CNT > wordId; wordId++ )
    {
        words[wordId] = 0u;

        for( uint32_t byteId = 0u; FLASH_BYTES_PER_WORD > byteId; byteId++ )
        {
            const uint32_t byteValue = (uint32_t)data[( wordId * FLASH_BYTES_PER_WORD ) + byteId];

            words[wordId] |= ( byteValue << ( FLASH_BITS_PER_BYTE * byteId ) );
        }
    }

    Flash_Hw_Program_DoubleWord( address, words );
}


/**
 * \brief Moves the running operation: reads the result of the finished unit and starts the next one or finishes.
 *
 * Does nothing if no operation runs or the controller is busy. The operation callback is called when the operation is
 * finished in the polling or the interrupt style.
 */
static void Flash_Service( void )
{
    const flash_FlagState_t busyState = Flash_Hw_Get_BusyState();

    if( ( FLASH_STATE_BUSY    == flash_Context.OperationState ) &&
        ( FLASH_FLAG_INACTIVE == busyState                    )    )
    {
        flash_Error_t     error    = Flash_Hw_Get_Result();
        flash_FlagState_t finished = FLASH_FLAG_ACTIVE;

        if( FLASH_ERR_NONE == error )
        {
            flash_Context.Operation.UnitId++;

            if( flash_Context.Operation.UnitCnt > flash_Context.Operation.UnitId )
            {
                error = Flash_Start_Unit();

                if( FLASH_ERR_NONE == error )
                {
                    finished = FLASH_FLAG_INACTIVE;
                }
                else
                {
                    /* The next unit could not be started */
                }
            }
            else
            {
                /* The last unit is finished */
            }
        }
        else
        {
            /* The unit failed */
        }

        if( FLASH_FLAG_ACTIVE == finished )
        {
            Flash_Finish( error );

            if( ( FLASH_STYLE_BLOCKING != flash_Context.Config.OperationStyle    ) &&
                ( FLASH_NULL_PTR       != flash_Context.Config.OperationCallback )    )
            {
                flash_Context.Config.OperationCallback( flash_Context.Config.PeriphId,
                                                        flash_Context.Operation.Type,
                                                        flash_Context.Operation.Address,
                                                        flash_Context.Operation.Size,
                                                        error );
            }
            else
            {
                /* Blocking style or no callback */
            }
        }
        else
        {
            /* The next unit runs */
        }
    }
    else
    {
        /* No operation runs or the controller is busy */
    }
}


/**
 * \brief Finishes the running operation: disables the erase / programming request and the interrupts, locks the
 *        control register and stores the result.
 *
 * \param error: Error mask of the operation
 */
static void Flash_Finish( flash_Error_t error )
{
    Flash_Hw_Stop_PageErase();
    Flash_Hw_Stop_Program();

    if( FLASH_STYLE_INTERRUPT == flash_Context.Config.OperationStyle )
    {
        Flash_Hw_Set_Interrupts( FLASH_FUNCTION_INACTIVE );
    }
    else
    {
        /* No operation interrupts enabled */
    }

    Flash_Hw_Lock();

    Flash_Set_Result( error );
}


/**
 * \brief Stores the result of an operation.
 *
 * \param error: Error mask of the finished operation
 */
static void Flash_Set_Result( flash_Error_t error )
{
    flash_Context.OperationError = error;

    if( FLASH_ERR_NONE == error )
    {
        flash_Context.OperationState = FLASH_STATE_IDLE;
    }
    else
    {
        flash_Context.OperationState = FLASH_STATE_FAILED;
    }
}


/**
 * \brief Handler of the flash interrupt: serves the running operation.
 */
static void Flash_Irq_Handler( void )
{
    Flash_Service();
}


/**
 * \brief Registers, prioritizes and enables the flash interrupt.
 *
 * \param irqPrio: Priority of the interrupt
 *
 * \return \ref FLASH_REQUEST_OK if the Nvic module accepted the configuration
 */
static flash_RequestState_t Flash_Init_Interrupt( flash_IrqPrio_t irqPrio )
{
    flash_RequestState_t retState  = FLASH_REQUEST_ERROR;
    nvic_RequestState_t  nvicState = Nvic_Set_PeriphIrq_Handler( NVIC_PERIPH_IRQ_FLASH, Flash_Irq_Handler );

    if( NVIC_REQUEST_OK == nvicState )
    {
        nvicState = Nvic_Set_PeriphIrq_Prio( NVIC_PERIPH_IRQ_FLASH, (nvic_IrqPrio_t)irqPrio );
    }
    else
    {
        /* Not registered */
    }

    if( NVIC_REQUEST_OK == nvicState )
    {
        nvicState = Nvic_Set_PeriphIrq_Active( NVIC_PERIPH_IRQ_FLASH );
    }
    else
    {
        /* Not prioritized */
    }

    if( NVIC_REQUEST_OK == nvicState )
    {
        retState = FLASH_REQUEST_OK;
    }
    else
    {
        /* The flash interrupt is not enabled */
    }

    return ( retState );
}


/**
 * \brief Disables the flash interrupt.
 *
 * \return \ref FLASH_REQUEST_OK if the interrupt was disabled
 */
static flash_RequestState_t Flash_Deinit_Interrupt( void )
{
    flash_RequestState_t      retState  = FLASH_REQUEST_ERROR;
    const nvic_RequestState_t nvicState = Nvic_Set_PeriphIrq_Inactive( NVIC_PERIPH_IRQ_FLASH );

    if( NVIC_REQUEST_OK == nvicState )
    {
        retState = FLASH_REQUEST_OK;
    }
    else
    {
        /* The flash interrupt is not disabled */
    }

    return ( retState );
}
