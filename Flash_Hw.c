/**
 * \author Mr.Nobody
 * \file Flash_Hw.c
 * \ingroup Flash
 * \brief Internal flash memory controller (FLASH) MCAL module register level functionality
 *
 * Unlock / lock of the control register, status and error flags, page erase and double word (64-bit) program of the
 * user flash and of the OTP area of STM32C0 (RM0490 Rev 6 chapter 4).
 *
 * \note Register write verification (read-back): the page selection (PER, PNB) and the PG bit of the control register
 *       are verified. Exceptions: the STRT bit (starts the erase and is cleared by the controller), the key register
 *       (write only, verified by the LOCK bit) and the status register (write 1 to clear, the flags are cleared by the
 *       controller).
 *
 * \note A wrong key sequence locks the control register until the next system reset and raises a HardFault (bus
 *       error): the keys are written only when the register is locked.
 *
 */
/* ============================== INCLUDES ================================== */
#include "Flash_Hw.h"                       /* Self include                   */
#include "Flash_Types.h"                    /* Module types definitions       */
#include "Stm32.h"                          /* STM32 peripheral registers     */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** First key of the control register unlock sequence (RM0490 Rev 6 4.3.4) */
#define FLASH_HW_KEY1                       ( 0x45670123u )

/** Second key of the control register unlock sequence (RM0490 Rev 6 4.3.4) */
#define FLASH_HW_KEY2                       ( 0xCDEF89ABu )

/** Status flags that signal a running operation */
#define FLASH_HW_BUSY_MASK                  ( FLASH_SR_BSY1 | FLASH_SR_CFGBSY )

/** Status flags of a write protection error */
#define FLASH_HW_PROTECTION_MASK            ( FLASH_SR_WRPERR )

/** Status flags of a programming sequence, alignment or size error */
#define FLASH_HW_SEQUENCE_MASK              ( FLASH_SR_PGSERR  | \
                                              FLASH_SR_PGAERR  | \
                                              FLASH_SR_SIZERR  | \
                                              FLASH_SR_MISERR  | \
                                              FLASH_SR_FASTERR )

/** Status flag of a destination that is not erased */
#define FLASH_HW_NOT_ERASED_MASK            ( FLASH_SR_PROGERR )

/** Status flags cleared by the module (write 1 to clear) */
#define FLASH_HW_CLEAR_MASK                 ( FLASH_SR_EOP              | \
                                              FLASH_SR_OPERR            | \
                                              FLASH_SR_RDERR            | \
                                              FLASH_HW_PROTECTION_MASK  | \
                                              FLASH_HW_SEQUENCE_MASK    | \
                                              FLASH_HW_NOT_ERASED_MASK  )

/** Interrupt enable bits of the control register (end of the operation and the errors) */
#define FLASH_HW_INTERRUPT_MASK             ( FLASH_CR_EOPIE | FLASH_CR_ERRIE )

/** Page erase selection of the control register */
#define FLASH_HW_PAGE_ERASE_MASK            ( FLASH_CR_PER | FLASH_CR_PNB )

/** Register value without any bit set */
#define FLASH_HW_BITS_CLEAR                 ( 0u )

/* ======================= FORWARD DECLARATIONS ============================= */

static flash_Error_t    Flash_Hw_Decode_Errors      ( uint32_t status );

/* ======================== EXPORTED FUNCTIONS ============================== */

/**
 * \brief Unlocks the control register of the flash (the key sequence is written only if it is locked).
 *
 * \return \ref FLASH_REQUEST_OK if the control register is unlocked, otherwise \ref FLASH_REQUEST_ERROR.
 */
flash_RequestState_t Flash_Hw_Unlock( void )
{
    flash_RequestState_t retState  = FLASH_REQUEST_OK;
    const uint32_t       lockState = ( FLASH->CR & FLASH_CR_LOCK );

    if( FLASH_HW_BITS_CLEAR != lockState )
    {
        FLASH->KEYR = FLASH_HW_KEY1;
        FLASH->KEYR = FLASH_HW_KEY2;

        const uint32_t lockAfter = ( FLASH->CR & FLASH_CR_LOCK );

        if( FLASH_HW_BITS_CLEAR != lockAfter )
        {
            retState = FLASH_REQUEST_ERROR;
        }
        else
        {
            /* The key sequence unlocked the register */
        }
    }
    else
    {
        /* The register is unlocked, a key write would be a wrong sequence */
    }

    return ( retState );
}


/**
 * \brief Locks the control register of the flash.
 */
void Flash_Hw_Lock( void )
{
    FLASH->CR |= FLASH_CR_LOCK;
}


/**
 * \brief Clears the error and the end of operation flags.
 */
void Flash_Hw_Clear_Flags( void )
{
    FLASH->SR = FLASH_HW_CLEAR_MASK;
}


/**
 * \brief Waits (bounded) until no operation runs.
 *
 * \return \ref FLASH_ERR_NONE when the controller is idle, \ref FLASH_ERR_TIMEOUT if it is still busy after
 *         \ref FLASH_HW_BUSY_TIMEOUT_CNT reads of the status register
 */
flash_Error_t Flash_Hw_Wait_Idle( void )
{
    flash_Error_t     retError  = FLASH_ERR_NONE;
    flash_FlagState_t busyState = Flash_Hw_Get_BusyState();

    for( flash_TimeoutCnt_t waitCnt = 0u;
         ( FLASH_HW_BUSY_TIMEOUT_CNT > waitCnt   ) &&
         ( FLASH_FLAG_ACTIVE         == busyState );
         waitCnt++ )
    {
        busyState = Flash_Hw_Get_BusyState();
    }

    if( FLASH_FLAG_ACTIVE == busyState )
    {
        retError = FLASH_ERR_TIMEOUT;
    }
    else
    {
        /* The controller is idle */
    }

    return ( retError );
}


/**
 * \brief Reads whether an operation is running (BSY1 or CFGBSY).
 *
 * \return \ref FLASH_FLAG_ACTIVE if the controller is busy
 */
flash_FlagState_t Flash_Hw_Get_BusyState( void )
{
    flash_FlagState_t busyState = FLASH_FLAG_INACTIVE;
    const uint32_t    busyBits  = ( FLASH->SR & FLASH_HW_BUSY_MASK );

    if( FLASH_HW_BITS_CLEAR != busyBits )
    {
        busyState = FLASH_FLAG_ACTIVE;
    }
    else
    {
        /* No operation runs */
    }

    return ( busyState );
}


/**
 * \brief Reads the result of a finished operation: decodes the error flags and clears them with the end of operation
 *        flag.
 *
 * The controller shall not be busy (\ref Flash_Hw_Get_BusyState).
 *
 * \return Error mask of the operation, \ref FLASH_ERR_NONE if there is no error
 */
flash_Error_t Flash_Hw_Get_Result( void )
{
    const uint32_t      status   = FLASH->SR;
    const flash_Error_t retError = Flash_Hw_Decode_Errors( status );

    FLASH->SR = ( status & FLASH_HW_CLEAR_MASK );

    return ( retError );
}


/**
 * \brief Enables or disables the flash interrupts of the operations (end of the operation and errors).
 *
 * The control register has to be unlocked.
 *
 * \param interruptState: Enable or disable
 */
void Flash_Hw_Set_Interrupts( flash_FunctionState_t interruptState )
{
    if( FLASH_FUNCTION_ACTIVE == interruptState )
    {
        FLASH->CR |= FLASH_HW_INTERRUPT_MASK;
    }
    else
    {
        FLASH->CR &= ~FLASH_HW_INTERRUPT_MASK;
    }
}


/**
 * \brief Starts the erase of a page of the user flash.
 *
 * The control register has to be unlocked and no operation can run. The end of the erase is signaled by the status
 * flags, the page erase request is cleared by \ref Flash_Hw_Stop_PageErase.
 *
 * \param pageId: Page of the user flash
 *
 * \return \ref FLASH_REQUEST_OK if the page selection was verified by read-back, otherwise \ref FLASH_REQUEST_ERROR
 *         (the erase was not started)
 */
flash_RequestState_t Flash_Hw_Start_PageErase( flash_PageId_t pageId )
{
    flash_RequestState_t retState  = FLASH_REQUEST_ERROR;
    const uint32_t       selection = ( FLASH_CR_PER | ( ( pageId << FLASH_CR_PNB_Pos ) & FLASH_CR_PNB ) );

    FLASH->CR = ( ( FLASH->CR & ~FLASH_HW_PAGE_ERASE_MASK ) | selection );

    const uint32_t readBack = ( FLASH->CR & FLASH_HW_PAGE_ERASE_MASK );

    if( selection == readBack )
    {
        FLASH->CR |= FLASH_CR_STRT;
        retState   = FLASH_REQUEST_OK;
    }
    else
    {
        /* The selection did not take the value, the erase is not started */
        retState = FLASH_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Clears the page erase request.
 *
 * The page number (PNB) stays in the control register.
 */
void Flash_Hw_Stop_PageErase( void )
{
    FLASH->CR &= ~FLASH_CR_PER;
}


/**
 * \brief Enables the programming of the flash (user flash and OTP area).
 *
 * \return \ref FLASH_REQUEST_OK if the programming bit was verified by read-back, otherwise \ref FLASH_REQUEST_ERROR
 */
flash_RequestState_t Flash_Hw_Start_Program( void )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;

    FLASH->CR |= FLASH_CR_PG;

    const uint32_t readBack = ( FLASH->CR & FLASH_CR_PG );

    if( FLASH_HW_BITS_CLEAR != readBack )
    {
        retState = FLASH_REQUEST_OK;
    }
    else
    {
        /* The programming bit did not take the value */
        retState = FLASH_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Writes a double word (64 bit) to the flash, the programming starts after the second word.
 *
 * The programming has to be enabled by \ref Flash_Hw_Start_Program. The two writes are not interrupted (the
 * interrupts are disabled for the time of the writes).
 *
 * \param address: Address of the double word (aligned to 8 bytes)
 * \param words [in]: The two 32-bit words of the double word (first the word of the lower address)
 */
void Flash_Hw_Program_DoubleWord( flash_Address_t address,
                                  const uint32_t * const words )
{
    volatile uint32_t * const destAddr = (volatile uint32_t *)(uintptr_t)address;
    const uint32_t            priMask  = __get_PRIMASK();

    __disable_irq();

    for( uint32_t wordId = 0u; FLASH_HW_DOUBLEWORD_WORD_CNT > wordId; wordId++ )
    {
        destAddr[wordId] = words[wordId];
    }

    __set_PRIMASK( priMask );
}


/**
 * \brief Disables the programming of the flash.
 */
void Flash_Hw_Stop_Program( void )
{
    FLASH->CR &= ~FLASH_CR_PG;
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * \brief Decodes the error flags of the status register to the error mask of the module.
 *
 * \param status: Value of the status register
 *
 * \return Error mask (write protection, sequence, destination not erased)
 */
static flash_Error_t Flash_Hw_Decode_Errors( uint32_t status )
{
    flash_Error_t  retError       = FLASH_ERR_NONE;
    const uint32_t protectionBits = ( status & FLASH_HW_PROTECTION_MASK );
    const uint32_t sequenceBits   = ( status & FLASH_HW_SEQUENCE_MASK );
    const uint32_t notErasedBits  = ( status & FLASH_HW_NOT_ERASED_MASK );

    if( FLASH_HW_BITS_CLEAR != protectionBits )
    {
        retError |= FLASH_ERR_PROTECTION;
    }
    else
    {
        /* No write protection error */
    }

    if( FLASH_HW_BITS_CLEAR != sequenceBits )
    {
        retError |= FLASH_ERR_SEQUENCE;
    }
    else
    {
        /* No sequence, alignment or size error */
    }

    if( FLASH_HW_BITS_CLEAR != notErasedBits )
    {
        retError |= FLASH_ERR_NOT_ERASED;
    }
    else
    {
        /* No programming error */
    }

    return ( retError );
}
