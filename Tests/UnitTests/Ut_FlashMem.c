/**
 * \author Mr.Nobody
 * \file Ut_FlashMem.c
 * \ingroup Flash
 * \brief Emulation of the STM32C0 flash memory in the host memory for unit tests.
 *
 * Maps the user flash (UTFLASHMEM_USER_SIZE bytes at UTFLASHMEM_USER_BASE) and the information block
 * (UTFLASHMEM_INFO_SIZE bytes at UTFLASHMEM_INFO_BASE) of the host memory before main() is executed (like the register
 * memory emulation of the unit testing framework does for the peripherals).
 */

/* ============================= INCLUDES =================================== */
#include "Ut_FlashMem.h"                    /* Self include                   */
#include "Flash_Types.h"                    /* FLASH_NULL_PTR                 */
#include <string.h>                         /* memset                         */
#include <stdint.h>                         /* uintptr_t                      */

#if defined(_WIN32)
#include <windows.h>                        /* VirtualAlloc                   */
#else
#include <sys/mman.h>                       /* mmap                           */
#endif
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Address of the flash size word of the engineering bytes (16 bits, size in KB, RM0490 FLASHSIZE_BASE) */
#define UTFLASHMEM_SIZE_REG_ADDR            ( 0x1FFF75A0u )

/** Value of the erased memory */
#define UTFLASHMEM_ERASED                   ( 0xFFu )

/** Value of a mapped region */
#define UTFLASHMEM_MAPPED                   ( 1u )

/** Value of a region that is not mapped */
#define UTFLASHMEM_NOT_MAPPED               ( 0u )

#if !defined(_WIN32) && \
    !defined(MAP_FIXED_NOREPLACE)
#if defined(__APPLE__)
/** macOS has no such flag: the address is only a hint, the mapped address is checked */
#define MAP_FIXED_NOREPLACE                 ( 0 )
#else
/** Linux headers older than 4.17: the flag is only a hint then, the mapped address is checked */
#define MAP_FIXED_NOREPLACE                 ( 0x100000 )
#endif /* __APPLE__ */
#endif

/* ========================== LOCAL VARIABLES =============================== */

/** Non-zero if both regions are mapped at the required addresses */
static uint32_t utFlashMem_Mapped = UTFLASHMEM_NOT_MAPPED;

/* ======================= FORWARD DECLARATIONS ============================= */

static void     utFlashMem_AutoInit ( void ) __attribute__((constructor));
static uint32_t utFlashMem_Map      ( uintptr_t address, uint32_t size );

/* ======================== EXPORTED FUNCTIONS ============================== */

uint32_t UtFlashMem_Reset( void )
{
    if( UTFLASHMEM_NOT_MAPPED != utFlashMem_Mapped )
    {
        (void)memset( (void *)(uintptr_t)UTFLASHMEM_USER_BASE, (int)UTFLASHMEM_ERASED, UTFLASHMEM_USER_SIZE );
        (void)memset( (void *)(uintptr_t)UTFLASHMEM_INFO_BASE, (int)UTFLASHMEM_ERASED, UTFLASHMEM_INFO_SIZE );
    }
    else
    {
        /* Nothing is mapped */
    }

    return ( utFlashMem_Mapped );
}


void UtFlashMem_Set_SizeKb( uint16_t sizeKb )
{
    if( UTFLASHMEM_NOT_MAPPED != utFlashMem_Mapped )
    {
        *(volatile uint16_t *)(uintptr_t)UTFLASHMEM_SIZE_REG_ADDR = sizeKb;
    }
    else
    {
        /* Nothing is mapped */
    }
}

/* ========================== LOCAL FUNCTIONS =============================== */

static void utFlashMem_AutoInit( void )
{
    const uint32_t userMapped = utFlashMem_Map( UTFLASHMEM_USER_BASE, UTFLASHMEM_USER_SIZE );
    const uint32_t infoMapped = utFlashMem_Map( UTFLASHMEM_INFO_BASE, UTFLASHMEM_INFO_SIZE );

    if( ( UTFLASHMEM_MAPPED == userMapped ) &&
        ( UTFLASHMEM_MAPPED == infoMapped )    )
    {
        utFlashMem_Mapped = UTFLASHMEM_MAPPED;
        (void)UtFlashMem_Reset();
    }
    else
    {
        /* The tests fail in setUp() */
    }
}


static uint32_t utFlashMem_Map( uintptr_t address, uint32_t size )
{
    void * const reqAddr  = (void *)address;
    uint32_t     retState = UTFLASHMEM_NOT_MAPPED;
    void *       mapAddr  = FLASH_NULL_PTR;

#if defined(_WIN32)
    mapAddr = VirtualAlloc( reqAddr, size, MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE );
#else
    mapAddr = mmap( reqAddr,
                    size,
                    PROT_READ | PROT_WRITE,
                    MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE | MAP_FIXED_NOREPLACE,
                    -1,
                    0 );

    if( MAP_FAILED == mapAddr )
    {
        mapAddr = FLASH_NULL_PTR;
    }
    else
    {
        /* Mapped, the address is checked below */
    }
#endif

    if( mapAddr == reqAddr )
    {
        retState = UTFLASHMEM_MAPPED;
    }
    else
    {
        /* Not mapped at the required address */
    }

    return ( retState );
}
