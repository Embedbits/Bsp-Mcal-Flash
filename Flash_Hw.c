/**
 * \author Mr.Nobody
 * \file Flash_Hw.c
 * \ingroup Flash
 * \brief Internal flash memory controller (FLASH) MCAL module register level functionality
 *
 * Unlock / lock of the control register, status and error flags, sector erase and flash word program of the
 * user flash, 16-bit program of the OTP area, ECC flags. Two variants of the controller:
 *  - STM32H742 .. H757, STM32H72x / H73x, STM32H7A3 / H7B0 / H7B3 (RM0433, RM0399, RM0468, RM0455): a set of
 *    registers per bank (FLASH_KEYRx, FLASH_CRx, FLASH_SRx, FLASH_CCRx, FLASH_ECC_FAx), the interrupt enables
 *    in FLASH_CRx, the OTP area (STM32H7A3 / H7B0 / H7B3) programmed by PG_OTP of FLASH_OPTCR;
 *  - STM32H7R / STM32H7S (RM0477): one bank, the flags in FLASH_ISR (cleared by FLASH_ICR), the interrupt
 *    enables in FLASH_IER, the OTP area programmed by PG_OTP of FLASH_CR, the system bus address of an ECC
 *    error in FLASH_ECCSFADDR / FLASH_ECCDFADDR.
 *
 * The bank registers follow the memory map of the banks: with the bank swapping (SWAP_BANK) the registers of the
 * bank 1 control the bank at the address of the bank 1 (RM0433 Rev 9 Table 20), the module is not affected.
 *
 * \note Register write verification (read-back): the sector selection (SNB / SSN) and the PG / PG_OTP / SER bits
 *       are verified. Exceptions: the START bit (starts the operation and is cleared by the controller), the key
 *       registers (write only, verified by the LOCK / OPTLOCK bit) and the flag clear registers (write 1 to clear,
 *       the flags are cleared by the controller).
 *
 * \note Programming parallelism (PSIZE of STM32H742 .. H757 / STM32H72x / H73x) is not changed: the reset value
 *       (64 bits) is used (RM0433 Rev 9 4.3.9, no hardware limitation of the parallelism).
 *
 */
/* ============================== INCLUDES ================================== */
#include "Flash.h"                          /* Count of the banks, bank addresses */
#include "Flash_Hw.h"                       /* Self include                   */
#include "Flash_Types.h"                    /* Module types definitions       */
#include "Stm32.h"                          /* STM32 peripheral registers     */
/* ============================= TYPEDEFS =================================== */

/** Registers of a flash bank */
typedef struct
{
    volatile uint32_t * Keyr; /**< Key register                                                       */
    volatile uint32_t * Cr;   /**< Control register                                                   */
    volatile uint32_t * Sr;   /**< Status register (busy flags)                                       */
    volatile uint32_t * Fr;   /**< Register of the operation and ECC flags (FLASH_SRx / FLASH_ISR)    */
    volatile uint32_t * Fcr;  /**< Flag clear register (FLASH_CCRx / FLASH_ICR)                       */
    volatile uint32_t * Ier;  /**< Register of the interrupt enables (FLASH_CRx / FLASH_IER)          */
    volatile uint32_t * Seca; /**< Address of a corrected ECC error (FLASH_ECC_FAx / FLASH_ECCSFADDR) */
    volatile uint32_t * Deda; /**< Address of a detected ECC error (FLASH_ECC_FAx / FLASH_ECCDFADDR)  */
}   flash_HwBank_t;

/* ========================== SYMBOLIC CONSTANTS ============================ */

/** First key of the control register unlock sequence */
#define FLASH_HW_KEY1                       ( 0x45670123u )

/** Second key of the control register unlock sequence */
#define FLASH_HW_KEY2                       ( 0xCDEF89ABu )

/** First key of the option control register unlock sequence */
#define FLASH_HW_OPT_KEY1                   ( 0x08192A3Bu )

/** Second key of the option control register unlock sequence */
#define FLASH_HW_OPT_KEY2                   ( 0x4C5D6E7Fu )

/** Previous state of the ECC fault masking: FAULTMASK was set */
#define FLASH_HW_FAULT_MASKED               ( 0x01u )

/** Previous state of the ECC fault masking: the data bus faults were ignored (BFHFNMIGN) */
#define FLASH_HW_FAULT_IGNORED              ( 0x02u )

#if defined(FLASH_ISR_EOPF)

/** Status flags that signal a running operation */
#define FLASH_HW_BUSY_MASK                  ( FLASH_SR_BUSY | FLASH_SR_QW | FLASH_SR_WBNE )

/** Flag of the end of the operation */
#define FLASH_HW_FLAG_EOP                   ( FLASH_ISR_EOPF )

/** Flag of the write protection error */
#define FLASH_HW_FLAG_WRPERR                ( FLASH_ISR_WRPERRF )

/** Flags of the programming sequence, strobe and inconsistency errors */
#define FLASH_HW_FLAG_SEQUENCE              ( FLASH_ISR_PGSERRF | FLASH_ISR_STRBERRF | FLASH_ISR_INCERRF )

/** Flag of the write / erase error (no such flag on STM32H7R / STM32H7S) */
#define FLASH_HW_FLAG_OPERATION             ( 0u )

/** Flag of the single (corrected) ECC error */
#define FLASH_HW_FLAG_ECC_CORRECTED         ( FLASH_ISR_SNECCERRF )

/** Flag of the double (detected) ECC error */
#define FLASH_HW_FLAG_ECC_DETECTED          ( FLASH_ISR_DBECCERRF )

/** Interrupt enable bits of the end of the operation and of the errors */
#define FLASH_HW_INTERRUPT_MASK             ( FLASH_IER_EOPIE     | FLASH_IER_WRPERRIE | FLASH_IER_PGSERRIE | \
                                              FLASH_IER_STRBERRIE | FLASH_IER_INCERRIE                        )

/** Interrupt enable bits of the ECC errors */
#define FLASH_HW_ECC_INTERRUPT_MASK         ( FLASH_IER_SNECCERRIE | FLASH_IER_DBECCERRIE )

/** Sector selection field of the control register */
#define FLASH_HW_SECTOR_MASK                ( FLASH_CR_SSN )

/** Position of the sector selection field of the control register */
#define FLASH_HW_SECTOR_POS                 ( FLASH_CR_SSN_Pos )

#if    ( FLASH_ICR_EOPF      != FLASH_ISR_EOPF      ) \
    || ( FLASH_ICR_WRPERRF   != FLASH_ISR_WRPERRF   ) \
    || ( FLASH_ICR_PGSERRF   != FLASH_ISR_PGSERRF   ) \
    || ( FLASH_ICR_STRBERRF  != FLASH_ISR_STRBERRF  ) \
    || ( FLASH_ICR_INCERRF   != FLASH_ISR_INCERRF   ) \
    || ( FLASH_ICR_SNECCERRF != FLASH_ISR_SNECCERRF ) \
    || ( FLASH_ICR_DBECCERRF != FLASH_ISR_DBECCERRF )
#error "Flash_Hw.c: the clear bits of FLASH_ICR are expected at the positions of the flags of FLASH_ISR (RM0477)"
#endif

#else

/** Status flags that signal a running operation */
#define FLASH_HW_BUSY_MASK                  ( FLASH_SR_BSY | FLASH_SR_QW | FLASH_SR_WBNE )

/** Flag of the end of the operation */
#define FLASH_HW_FLAG_EOP                   ( FLASH_SR_EOP )

/** Flag of the write protection error */
#define FLASH_HW_FLAG_WRPERR                ( FLASH_SR_WRPERR )

/** Flags of the programming sequence, strobe and inconsistency errors */
#define FLASH_HW_FLAG_SEQUENCE              ( FLASH_SR_PGSERR | FLASH_SR_STRBERR | FLASH_SR_INCERR )

/** Flag of the single (corrected) ECC error */
#define FLASH_HW_FLAG_ECC_CORRECTED         ( FLASH_SR_SNECCERR )

/** Flag of the double (detected) ECC error */
#define FLASH_HW_FLAG_ECC_DETECTED          ( FLASH_SR_DBECCERR )

/** Interrupt enable bits of the ECC errors */
#define FLASH_HW_ECC_INTERRUPT_MASK         ( FLASH_CR_SNECCERRIE | FLASH_CR_DBECCERRIE )

#if defined(FLASH_SR_OPERR)
/** Flag of the write / erase error (STM32H742 .. H757, STM32H72x / H73x) */
#define FLASH_HW_FLAG_OPERATION             ( FLASH_SR_OPERR )

/** Interrupt enable bits of the end of the operation and of the errors */
#define FLASH_HW_INTERRUPT_MASK             ( FLASH_CR_EOPIE     | FLASH_CR_WRPERRIE | FLASH_CR_PGSERRIE | \
                                              FLASH_CR_STRBERRIE | FLASH_CR_INCERRIE | FLASH_CR_OPERRIE    )

#if ( FLASH_CCR_CLR_OPERR != FLASH_SR_OPERR )
#error "Flash_Hw.c: the clear bit of OPERR is expected at the position of the flag of FLASH_SRx (RM0433)"
#endif
#else
/** Flag of the write / erase error (no such flag on STM32H7A3 / H7B0 / H7B3) */
#define FLASH_HW_FLAG_OPERATION             ( 0u )

/** Interrupt enable bits of the end of the operation and of the errors */
#define FLASH_HW_INTERRUPT_MASK             ( FLASH_CR_EOPIE     | FLASH_CR_WRPERRIE | FLASH_CR_PGSERRIE | \
                                              FLASH_CR_STRBERRIE | FLASH_CR_INCERRIE                       )
#endif /* FLASH_SR_OPERR */

/** Sector selection field of the control register */
#define FLASH_HW_SECTOR_MASK                ( FLASH_CR_SNB )

/** Position of the sector selection field of the control register */
#define FLASH_HW_SECTOR_POS                 ( FLASH_CR_SNB_Pos )

/**
 * Multiplier of the address reported by the ECC for the OTP area (STM32H7A3 / H7B0 / H7B3): RM0455 Rev 13 4.9.23
 * gives no unit of FAIL_ECC_ADDR1 for the read-only / OTP area; measured on STM32H7A3: the field holds the 32-bit
 * word in the OTP area (64 of 64 reads of blank OTP words)
 */
#define FLASH_HW_ECC_OTP_FACTOR             ( 4u )

#if    ( FLASH_CCR_CLR_EOP      != FLASH_SR_EOP      ) \
    || ( FLASH_CCR_CLR_WRPERR   != FLASH_SR_WRPERR   ) \
    || ( FLASH_CCR_CLR_PGSERR   != FLASH_SR_PGSERR   ) \
    || ( FLASH_CCR_CLR_STRBERR  != FLASH_SR_STRBERR  ) \
    || ( FLASH_CCR_CLR_INCERR   != FLASH_SR_INCERR   ) \
    || ( FLASH_CCR_CLR_SNECCERR != FLASH_SR_SNECCERR ) \
    || ( FLASH_CCR_CLR_DBECCERR != FLASH_SR_DBECCERR )
#error "Flash_Hw.c: the clear bits of FLASH_CCRx are expected at the positions of the flags of FLASH_SRx (RM0433)"
#endif

#endif /* FLASH_ISR_EOPF */

/** Flags of a finished operation (the ECC flags are not part of the operation) */
#define FLASH_HW_OPERATION_FLAGS            ( FLASH_HW_FLAG_EOP      | FLASH_HW_FLAG_WRPERR    | \
                                              FLASH_HW_FLAG_SEQUENCE | FLASH_HW_FLAG_OPERATION   )

/* ========================== LOCAL VARIABLES =============================== */

/** Registers of every flash bank */
static const flash_HwBank_t flash_HwBank[ FLASH_BANK_CNT ] =
{
#if defined(FLASH_ISR_EOPF)
    { .Keyr = &FLASH->KEYR,  .Cr  = &FLASH->CR,   .Sr   = &FLASH->SR,        .Fr   = &FLASH->ISR,
      .Fcr  = &FLASH->ICR,   .Ier = &FLASH->IER,  .Seca = &FLASH->ECCSFADDR, .Deda = &FLASH->ECCDFADDR },
#else
    { .Keyr = &FLASH->KEYR1, .Cr  = &FLASH->CR1,  .Sr   = &FLASH->SR1,       .Fr   = &FLASH->SR1,
      .Fcr  = &FLASH->CCR1,  .Ier = &FLASH->CR1,  .Seca = &FLASH->ECC_FA1,   .Deda = &FLASH->ECC_FA1   },
#endif /* FLASH_ISR_EOPF */
#if defined(DUAL_BANK)
    { .Keyr = &FLASH->KEYR2, .Cr  = &FLASH->CR2,  .Sr   = &FLASH->SR2,       .Fr   = &FLASH->SR2,
      .Fcr  = &FLASH->CCR2,  .Ier = &FLASH->CR2,  .Seca = &FLASH->ECC_FA2,   .Deda = &FLASH->ECC_FA2   },
#endif /* DUAL_BANK */
};

/* ======================= FORWARD DECLARATIONS ============================= */

static flash_Error_t    Flash_Hw_Decode_Errors      ( uint32_t flags );
static flash_Address_t  Flash_Hw_Decode_EccAddress  ( flash_BankId_t bankId, uint32_t regValue );

/* ======================== EXPORTED FUNCTIONS ============================== */

/**
 * \brief Unlocks the control register of a bank (the key sequence is written only if it is locked).
 *
 * \param bankId: Flash bank (0 based)
 *
 * \return \ref FLASH_REQUEST_OK if the control register is unlocked, otherwise \ref FLASH_REQUEST_ERROR.
 */
flash_RequestState_t Flash_Hw_Unlock( flash_BankId_t bankId )
{
    flash_RequestState_t retState = FLASH_REQUEST_OK;

    if ( 0u != ( *flash_HwBank[ bankId ].Cr & FLASH_CR_LOCK ) )
    {
        *flash_HwBank[ bankId ].Keyr = FLASH_HW_KEY1;
        *flash_HwBank[ bankId ].Keyr = FLASH_HW_KEY2;

        if ( 0u != ( *flash_HwBank[ bankId ].Cr & FLASH_CR_LOCK ) )
        {
            retState = FLASH_REQUEST_ERROR;
        }
        else
        {
            /* Unlocked by the key sequence */
        }
    }
    else
    {
        /* Unlocked already: a second key sequence would lock the register until the reset (RM0433 Rev 9 4.5.1) */
    }

    return (retState);
}


/**
 * \brief Locks the control register of a bank.
 *
 * \param bankId: Flash bank (0 based)
 */
void Flash_Hw_Lock( flash_BankId_t bankId )
{
    *flash_HwBank[ bankId ].Cr |= FLASH_CR_LOCK;
}


/**
 * \brief Clears the error and the end of operation flags of a bank (the ECC flags are not changed).
 *
 * \param bankId: Flash bank (0 based)
 */
void Flash_Hw_Clear_Flags( flash_BankId_t bankId )
{
    *flash_HwBank[ bankId ].Fcr = FLASH_HW_OPERATION_FLAGS;
}


/**
 * \brief Waits until the running operation of a bank is finished and reads its result.
 *
 * The error flags and the end of operation flag are cleared.
 *
 * \param bankId: Flash bank (0 based)
 *
 * \return Error mask of the operation: \ref FLASH_ERR_NONE, \ref FLASH_ERR_TIMEOUT if the operation
 *         did not finish in \ref FLASH_HW_BUSY_TIMEOUT_CNT iterations, otherwise the decoded error flags
 */
flash_Error_t Flash_Hw_Wait_Ready( flash_BankId_t bankId )
{
    flash_Error_t retError = FLASH_ERR_NONE;
    uint32_t      busy     = *flash_HwBank[ bankId ].Sr & FLASH_HW_BUSY_MASK;

    for ( flash_TimeoutCnt_t timeoutCnt = 0u;
          ( 0u                       != busy       ) &&
          ( FLASH_HW_BUSY_TIMEOUT_CNT > timeoutCnt );
          timeoutCnt++ )
    {
        busy = *flash_HwBank[ bankId ].Sr & FLASH_HW_BUSY_MASK;
    }

    if ( 0u != busy )
    {
        retError = FLASH_ERR_TIMEOUT;
    }
    else
    {
        retError = Flash_Hw_Get_Result( bankId );
    }

    return (retError);
}


/**
 * \brief Reads whether an operation of a bank is running (busy, write queue and write buffer flags).
 *
 * \param bankId: Flash bank (0 based)
 *
 * \return \ref FLASH_FLAG_ACTIVE if the bank is busy
 */
flash_FlagState_t Flash_Hw_Get_BusyState( flash_BankId_t bankId )
{
    flash_FlagState_t busyState = FLASH_FLAG_INACTIVE;

    if ( 0u != ( *flash_HwBank[ bankId ].Sr & FLASH_HW_BUSY_MASK ) )
    {
        busyState = FLASH_FLAG_ACTIVE;
    }
    else
    {
        /* No operation runs */
    }

    return (busyState);
}


/**
 * \brief Reads the result of a finished operation of a bank: decodes the error flags and clears them with the end
 *        of operation flag (the ECC flags stay).
 *
 * The bank shall not be busy (\ref Flash_Hw_Get_BusyState).
 *
 * \param bankId: Flash bank (0 based)
 *
 * \return Error mask of the operation, \ref FLASH_ERR_NONE if there is no error
 */
flash_Error_t Flash_Hw_Get_Result( flash_BankId_t bankId )
{
    flash_Error_t retError;
    uint32_t      flags = *flash_HwBank[ bankId ].Fr & FLASH_HW_OPERATION_FLAGS;

    retError                    = Flash_Hw_Decode_Errors( flags );
    *flash_HwBank[ bankId ].Fcr = flags;                                    /* the clear bits mirror the flags */

    return (retError);
}


/**
 * \brief Enables or disables the interrupts of the operations of a bank (end of the operation and errors).
 *
 * The control register of the bank has to be unlocked.
 *
 * \param bankId: Flash bank (0 based)
 * \param interruptState: Enable or disable
 */
void Flash_Hw_Set_Interrupts( flash_BankId_t bankId, flash_FunctionState_t interruptState )
{
    if ( FLASH_FUNCTION_ACTIVE == interruptState )
    {
        *flash_HwBank[ bankId ].Ier |= FLASH_HW_INTERRUPT_MASK;
    }
    else
    {
        *flash_HwBank[ bankId ].Ier &= ~FLASH_HW_INTERRUPT_MASK;
    }
}


/**
 * \brief Enables or disables the interrupts of the ECC errors (single and double error) of every bank.
 *
 * The interrupt enables are protected by the lock of the control register: the control register of every bank
 * is unlocked for the change and locked again.
 *
 * \param interruptState: Enable or disable
 *
 * \return \ref FLASH_REQUEST_OK if the control registers were unlocked, otherwise \ref FLASH_REQUEST_ERROR
 */
flash_RequestState_t Flash_Hw_Set_EccInterrupt( flash_FunctionState_t interruptState )
{
    flash_RequestState_t retState = FLASH_REQUEST_OK;
    flash_RequestState_t bankState;

    for ( flash_BankId_t bankId = 0u; bankId < FLASH_BANK_CNT; bankId++ )
    {
        bankState = Flash_Hw_Unlock( bankId );

        if ( FLASH_REQUEST_OK != bankState )
        {
            retState = FLASH_REQUEST_ERROR;
        }
        else if ( FLASH_FUNCTION_ACTIVE == interruptState )
        {
            *flash_HwBank[ bankId ].Ier |= FLASH_HW_ECC_INTERRUPT_MASK;
        }
        else
        {
            *flash_HwBank[ bankId ].Ier &= ~FLASH_HW_ECC_INTERRUPT_MASK;
        }

        Flash_Hw_Lock( bankId );
    }

    return (retState);
}


/**
 * \brief Starts the erase of a sector of the user flash.
 *
 * The control register of the bank has to be unlocked and no operation can run. The end of the erase is
 * signaled by the status flags, the sector erase request is cleared by \ref Flash_Hw_Stop_SectorErase.
 *
 * \param bankId: Flash bank (0 based)
 * \param sectorId: Sector in the bank
 *
 * \return \ref FLASH_REQUEST_OK if the sector selection was verified by read-back, otherwise
 *         \ref FLASH_REQUEST_ERROR (the erase was not started)
 */
flash_RequestState_t Flash_Hw_Start_SectorErase( flash_BankId_t bankId, uint32_t sectorId )
{
    flash_RequestState_t retState  = FLASH_REQUEST_ERROR;
    uint32_t             selection = ( sectorId << FLASH_HW_SECTOR_POS ) & FLASH_HW_SECTOR_MASK;
    uint32_t             regValue;

    regValue  = *flash_HwBank[ bankId ].Cr;
    regValue &= ~FLASH_HW_SECTOR_MASK;
    regValue |= FLASH_CR_SER | selection;
    *flash_HwBank[ bankId ].Cr = regValue;

    regValue = *flash_HwBank[ bankId ].Cr;

    if (    ( 0u != ( regValue & FLASH_CR_SER ) )
         && ( selection == ( regValue & FLASH_HW_SECTOR_MASK ) ) )
    {
        *flash_HwBank[ bankId ].Cr |= FLASH_CR_START;
        retState = FLASH_REQUEST_OK;
    }
    else
    {
        /* The selection was not accepted, the erase is not started */
    }

    return (retState);
}


/**
 * \brief Clears the sector erase request of a bank.
 *
 * The selection of the sector stays in the control register.
 *
 * \param bankId: Flash bank (0 based)
 */
void Flash_Hw_Stop_SectorErase( flash_BankId_t bankId )
{
    *flash_HwBank[ bankId ].Cr &= ~FLASH_CR_SER;
}


/**
 * \brief Enables the programming of the user flash of a bank.
 *
 * \param bankId: Flash bank (0 based)
 *
 * \return \ref FLASH_REQUEST_OK if the programming bit was verified by read-back, otherwise
 *         \ref FLASH_REQUEST_ERROR
 */
flash_RequestState_t Flash_Hw_Start_Program( flash_BankId_t bankId )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;

    *flash_HwBank[ bankId ].Cr |= FLASH_CR_PG;

    if ( 0u != ( *flash_HwBank[ bankId ].Cr & FLASH_CR_PG ) )
    {
        retState = FLASH_REQUEST_OK;
    }
    else
    {
        /* The programming is not enabled */
    }

    return (retState);
}


/**
 * \brief Writes a flash word (256 or 128 bit) to the user flash.
 *
 * The programming has to be enabled by \ref Flash_Hw_Start_Program. The writes of the words are not
 * interrupted (interrupts are disabled for the time of the writes), the flash word is programmed when it is
 * complete. The data synchronization barrier makes the writes reach the controller before its status is read
 * (as the ST HAL does).
 *
 * \param address: Address of the flash word (aligned to \ref FLASH_HW_FLASHWORD_SIZE)
 * \param words [in]: The 32-bit words of the flash word
 */
void Flash_Hw_Program_FlashWord( flash_Address_t address, const uint32_t * const words )
{
    volatile uint32_t * destAddr = (volatile uint32_t *)(uintptr_t)address;
    uint32_t            primask  = __get_PRIMASK();

    __disable_irq();

    for ( uint32_t wordId = 0u; wordId < FLASH_HW_FLASHWORD_WORD_CNT; wordId++ )
    {
        destAddr[ wordId ] = words[ wordId ];
    }

    __DSB();
    __set_PRIMASK( primask );
}


/**
 * \brief Disables the programming of the user flash of a bank.
 *
 * \param bankId: Flash bank (0 based)
 */
void Flash_Hw_Stop_Program( flash_BankId_t bankId )
{
    *flash_HwBank[ bankId ].Cr &= ~FLASH_CR_PG;
}


/**
 * \brief Enables the programming of the OTP area.
 *
 * STM32H7A3 / H7B0 / H7B3: the option control register is unlocked (the key sequence only if it is locked) and
 * PG_OTP of FLASH_OPTCR is set; STM32H7R / STM32H7S: PG_OTP of FLASH_CR is set (the control register has to be
 * unlocked). The end of the programming is signaled by the status flags of the bank 1.
 *
 * \return \ref FLASH_REQUEST_OK if the programming bit was verified by read-back, otherwise
 *         \ref FLASH_REQUEST_ERROR (also on the lines without the OTP area)
 */
flash_RequestState_t Flash_Hw_Start_OtpProgram( void )
{
    flash_RequestState_t retState = FLASH_REQUEST_ERROR;

#if defined(FLASH_OPTCR_PG_OTP)
    if ( 0u != ( FLASH->OPTCR & FLASH_OPTCR_OPTLOCK ) )
    {
        FLASH->OPTKEYR = FLASH_HW_OPT_KEY1;
        FLASH->OPTKEYR = FLASH_HW_OPT_KEY2;
    }
    else
    {
        /* Unlocked already */
    }

    FLASH->OPTCR |= FLASH_OPTCR_PG_OTP;

    if ( 0u != ( FLASH->OPTCR & FLASH_OPTCR_PG_OTP ) )
    {
        retState = FLASH_REQUEST_OK;
    }
    else
    {
        /* The option control register stays locked */
    }
#elif defined(FLASH_CR_PG_OTP)
    FLASH->CR |= FLASH_CR_PG_OTP;

    if ( 0u != ( FLASH->CR & FLASH_CR_PG_OTP ) )
    {
        retState = FLASH_REQUEST_OK;
    }
    else
    {
        /* The control register is locked */
    }
#else
    /* No OTP area */
#endif /* FLASH_OPTCR_PG_OTP */

    return (retState);
}


/**
 * \brief Writes a half word (16 bit) to the OTP area.
 *
 * The programming has to be enabled by \ref Flash_Hw_Start_OtpProgram. The data synchronization barrier makes the
 * write reach the controller before its status is read.
 *
 * \param address: Address of the half word (aligned to 2 bytes)
 * \param value: Value to write
 */
void Flash_Hw_Program_HalfWord( flash_Address_t address, uint16_t value )
{
    volatile uint16_t * destAddr = (volatile uint16_t *)(uintptr_t)address;

    *destAddr = value;

    __DSB();
}


/**
 * \brief Disables the programming of the OTP area (STM32H7A3 / H7B0 / H7B3: the option control register is
 *        locked again).
 */
void Flash_Hw_Stop_OtpProgram( void )
{
#if defined(FLASH_OPTCR_PG_OTP)
    FLASH->OPTCR &= ~FLASH_OPTCR_PG_OTP;
    FLASH->OPTCR |= FLASH_OPTCR_OPTLOCK;
#elif defined(FLASH_CR_PG_OTP)
    FLASH->CR &= ~FLASH_CR_PG_OTP;
#else
    /* No OTP area */
    return;
#endif /* FLASH_OPTCR_PG_OTP */
}


/**
 * \brief Reads the ECC flags of every bank and the address of the word with the error.
 *
 * The flags are not cleared. If both a corrected and a detected error are flagged, the address is the
 * address of the detected one. The address of a word outside of the areas of the module (system flash,
 * read-only area) is 0.
 *
 * \param address [out]: Address of the word with the error (0 if there is none)
 *
 * \return Error mask: \ref FLASH_ERR_ECC_CORRECTED and / or \ref FLASH_ERR_ECC_DETECTED
 *
 * \note STM32H742 .. H757 / STM32H72x / H73x / STM32H7A3 / H7B0 / H7B3: one address register per bank holds the
 *       address of the first error of the bank (single or double); an error of the system flash of the bank is
 *       decoded as an address of the user flash (the register does not tell the areas apart, only the OTP flag
 *       of STM32H7A3 / H7B0 / H7B3 would). Measured on STM32H7A3: the OTP flag stays 0 for an error of the OTP
 *       area (64 of 64 reads of blank OTP words, RM0455 Rev 13 4.9.23 states it is set), such an error is decoded
 *       as an address in the first 4 KB of the bank 1. The field counts flash words in the user flash (measured:
 *       x 16 on STM32H7A3, x 32 on STM32H723; RM0455 Rev 13 states x 32). The reads of the module do not use the
 *       address register (the address of the byte read, Flash_Get_Data()). ES0392 (STM32H742 / H743 / H750 / H753
 *       revision Y): the address register may not be updated when a flag is cleared at the same time as a new
 *       error occurs (no workaround).
 */
flash_Error_t Flash_Hw_Read_Ecc( flash_Address_t * const address )
{
    flash_Error_t retError = FLASH_ERR_NONE;
    flash_Error_t bankError;
    uint32_t      flags;

    *address = 0u;

    for ( flash_BankId_t bankId = 0u; bankId < FLASH_BANK_CNT; bankId++ )
    {
        flags     = *flash_HwBank[ bankId ].Fr;
        bankError = FLASH_ERR_NONE;

        if ( 0u != ( flags & FLASH_HW_FLAG_ECC_CORRECTED ) )
        {
            bankError |= FLASH_ERR_ECC_CORRECTED;
        }
        else
        {
            /* No corrected error in the bank */
        }

        if ( 0u != ( flags & FLASH_HW_FLAG_ECC_DETECTED ) )
        {
            bankError |= FLASH_ERR_ECC_DETECTED;
        }
        else
        {
            /* No detected error in the bank */
        }

        if (    ( FLASH_ERR_NONE != bankError )
             && (    ( 0u != ( bankError & FLASH_ERR_ECC_DETECTED ) )
                  || ( 0u == ( retError & FLASH_ERR_ECC_DETECTED ) ) ) )
        {
            if ( 0u != ( bankError & FLASH_ERR_ECC_DETECTED ) )
            {
                *address = Flash_Hw_Decode_EccAddress( bankId, *flash_HwBank[ bankId ].Deda );
            }
            else
            {
                *address = Flash_Hw_Decode_EccAddress( bankId, *flash_HwBank[ bankId ].Seca );
            }
        }
        else
        {
            /* No error in the bank or a detected error of an other bank decides */
        }

        retError |= bankError;
    }

    return (retError);
}


/**
 * \brief Clears the ECC flags of every bank (write 1 to clear).
 *
 * \param eccMask: \ref FLASH_ERR_ECC_CORRECTED and / or \ref FLASH_ERR_ECC_DETECTED
 */
void Flash_Hw_Clear_Ecc( flash_Error_t eccMask )
{
    uint32_t clearMask = 0u;

    if ( 0u != ( eccMask & FLASH_ERR_ECC_CORRECTED ) )
    {
        clearMask |= FLASH_HW_FLAG_ECC_CORRECTED;
    }
    else
    {
        /* The corrected error stays */
    }

    if ( 0u != ( eccMask & FLASH_ERR_ECC_DETECTED ) )
    {
        clearMask |= FLASH_HW_FLAG_ECC_DETECTED;
    }
    else
    {
        /* The detected error stays */
    }

    for ( flash_BankId_t bankId = 0u; bankId < FLASH_BANK_CNT; bankId++ )
    {
        *flash_HwBank[ bankId ].Fcr = clearMask;                            /* the clear bits mirror the flags */
    }
}


/**
 * \brief Masks the bus fault of the uncorrectable ECC error for the read of the flash by the CPU.
 *
 * A read of a word with a double ECC error ends with a bus error (RM0433 Rev 9 4.7.7, RM0477 Rev 10 5.7.6), the
 * flag of the controller is set. The fault is ignored for the time of the read: FAULTMASK is set (the read runs
 * at the priority -1, no interrupt) and the data bus faults of the handlers of the priority -1 are ignored
 * (BFHFNMIGN of SCB_CCR), the read returns an unknown value.
 *
 * \return Previous state of the masking for \ref Flash_Hw_Restore_EccFault
 */
uint32_t Flash_Hw_Mask_EccFault( void )
{
    uint32_t previousState = 0u;
    uint32_t faultMask     = __get_FAULTMASK();

    if ( 0u != faultMask )
    {
        previousState |= FLASH_HW_FAULT_MASKED;
    }
    else
    {
        /* Faults and interrupts are not masked */
    }

    __set_FAULTMASK( 1u );

    if ( 0u != ( SCB->CCR & SCB_CCR_BFHFNMIGN_Msk ) )
    {
        previousState |= FLASH_HW_FAULT_IGNORED;
    }
    else
    {
        SCB->CCR |= SCB_CCR_BFHFNMIGN_Msk;
    }

    __DSB();
    __ISB();

    return (previousState);
}


/**
 * \brief Restores the masking of the bus fault of the uncorrectable ECC error.
 *
 * \param previousState: Value returned by \ref Flash_Hw_Mask_EccFault
 */
void Flash_Hw_Restore_EccFault( uint32_t previousState )
{
    if ( 0u == ( previousState & FLASH_HW_FAULT_IGNORED ) )
    {
        SCB->CCR &= ~SCB_CCR_BFHFNMIGN_Msk;
    }
    else
    {
        /* The data bus faults were ignored before */
    }

    __DSB();
    __ISB();

    if ( 0u == ( previousState & FLASH_HW_FAULT_MASKED ) )
    {
        __set_FAULTMASK( 0u );
    }
    else
    {
        /* FAULTMASK was set before */
    }
}


/**
 * \brief Reads the state of TrustZone.
 *
 * \param state [out]: State of TrustZone
 *
 * \note STM32H7 has no TrustZone (the secure access mode of STM32H753 / H7B0 / H7B3 is not TrustZone): the state
 *       is always \ref FLASH_FUNCTION_INACTIVE with an empty secure watermark, the option bytes are not accessed.
 */
void Flash_Hw_Get_TrustZoneState( flash_TrustZoneState_t * const state )
{
    state->TzState = FLASH_FUNCTION_INACTIVE;

    for ( uint32_t bankId = 0u; bankId < FLASH_TZ_BANK_CNT; bankId++ )
    {
        state->SecureWatermark[ bankId ].StartSector = 0u;
        state->SecureWatermark[ bankId ].EndSector   = 0u;
    }
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * \brief Decodes the error flags of a bank to the error mask of the module.
 *
 * \param flags: Flags of the finished operation
 *
 * \return Error mask (write protection, sequence, operation)
 */
static flash_Error_t Flash_Hw_Decode_Errors( uint32_t flags )
{
    flash_Error_t retError = FLASH_ERR_NONE;

    if ( 0u != ( flags & FLASH_HW_FLAG_WRPERR ) )
    {
        retError |= FLASH_ERR_PROTECTION;
    }
    else
    {
        /* No write protection error */
    }

    if ( 0u != ( flags & FLASH_HW_FLAG_SEQUENCE ) )
    {
        retError |= FLASH_ERR_SEQUENCE;
    }
    else
    {
        /* No sequence error */
    }

    if ( 0u != ( flags & FLASH_HW_FLAG_OPERATION ) )
    {
        retError |= FLASH_ERR_OPERATION;
    }
    else
    {
        /* No write / erase error */
    }

    return (retError);
}


/**
 * \brief Decodes the address of the word with an ECC error.
 *
 * STM32H7R / STM32H7S: the register holds the system bus address, it is checked against the user flash and the
 * OTP area. Other lines: the address of the flash word in the bank (FAIL_ECC_ADDR x the size of the flash word +
 * the address of the bank, RM0433 Rev 9 4.9.23: x 32; RM0455 Rev 13 4.9.23 states x 32 as well, but the 16-bit
 * field addresses the 1 MB bank of STM32H7A3 / H7B3 by the 128-bit flash words - measured x 16), the OTP flag of
 * STM32H7A3 / H7B0 / H7B3 selects the OTP area (an address of the read-only area decodes to 0; the flag is not set
 * for an error of a blank OTP word, see \ref Flash_Hw_Read_Ecc).
 *
 * \param bankId: Flash bank (0 based)
 * \param regValue: Value of the ECC address register of the bank
 *
 * \return Address of the word, 0 if it is outside of the areas of the module
 */
static flash_Address_t Flash_Hw_Decode_EccAddress( flash_BankId_t bankId, uint32_t regValue )
{
    flash_Address_t address = 0u;

#if defined(FLASH_ISR_EOPF)
    (void)bankId;

    if (    ( regValue >= (flash_Address_t)FLASH_BASE )
         && ( regValue < ( (flash_Address_t)FLASH_BASE + (flash_Size_t)FLASH_SIZE ) ) )
    {
        address = regValue;
    }
    else if (    ( regValue >= FLASH_OTP_ADDRESS )
              && ( regValue < ( FLASH_OTP_ADDRESS + FLASH_OTP_AREA_SIZE ) ) )
    {
        address = regValue;
    }
    else
    {
        address = 0u;                                                       /* system flash or read-only area */
    }
#else
    uint32_t addrReg = regValue & FLASH_ECC_FA_FAIL_ECC_ADDR;

#if defined(FLASH_ECC_FA_OTP_FAIL_ECC)
    if ( 0u != ( regValue & FLASH_ECC_FA_OTP_FAIL_ECC ) )
    {
        if ( ( addrReg * FLASH_HW_ECC_OTP_FACTOR ) < FLASH_OTP_AREA_SIZE )
        {
            address = FLASH_OTP_ADDRESS + ( addrReg * FLASH_HW_ECC_OTP_FACTOR );
        }
        else
        {
            address = 0u;                                       /* read-only area, not an area of the module */
        }
    }
    else
#endif /* FLASH_ECC_FA_OTP_FAIL_ECC */
    {
        address = Flash_Get_BankAddress( bankId ) + ( addrReg * FLASH_HW_FLASHWORD_SIZE );
    }
#endif /* FLASH_ISR_EOPF */

    return (address);
}
