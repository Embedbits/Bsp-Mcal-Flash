/**
 * \author Mr.Nobody
 * \file Ut_FlashMem.c
 * \ingroup Flash
 * \brief Emulation of the STM32H7 flash memory in the host memory for unit tests.
 *
 * Maps UTFLASHMEM_SIZE bytes of the host memory at UTFLASHMEM_BASE and UTFLASHMEM_SYSTEM_SIZE bytes at
 * UTFLASHMEM_SYSTEM_BASE (the flash size register of STM32H742 .. H757, STM32H72x / H73x at 0x1FF1E880) before
 * main() is executed (like the register memory emulation of the unit testing framework does for the
 * peripherals). The file does not include the CMSIS device header: windows.h defines names of it (ERROR).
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

/** Value of the erased memory */
#define UTFLASHMEM_ERASED                   ( 0xFFu )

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

/** Non-zero if the memory is mapped at the required addresses */
static uint32_t utFlashMem_Mapped = 0u;

/* ======================= FORWARD DECLARATIONS ============================= */

static void     utFlashMem_AutoInit ( void ) __attribute__((constructor));
static uint32_t utFlashMem_Map      ( uintptr_t address, uint32_t size );

/* ======================== EXPORTED FUNCTIONS ============================== */

uint32_t UtFlashMem_Reset( void )
{
    if ( 0u != utFlashMem_Mapped )
    {
        (void)memset( (void *)(uintptr_t)UTFLASHMEM_BASE, (int)UTFLASHMEM_ERASED, UTFLASHMEM_SIZE );
        (void)memset( (void *)(uintptr_t)UTFLASHMEM_SYSTEM_BASE, (int)UTFLASHMEM_ERASED, UTFLASHMEM_SYSTEM_SIZE );
    }

    return (utFlashMem_Mapped);
}


void UtFlashMem_Set_SizeKb( uintptr_t regAddress, uint16_t sizeKb )
{
    if ( 0u != utFlashMem_Mapped )
    {
        *(volatile uint16_t *)regAddress = sizeKb;
    }
}

/* ========================== LOCAL FUNCTIONS =============================== */

static void utFlashMem_AutoInit( void )
{
    utFlashMem_Mapped = utFlashMem_Map( UTFLASHMEM_BASE, UTFLASHMEM_SIZE );

    if ( 0u == utFlashMem_Map( UTFLASHMEM_SYSTEM_BASE, UTFLASHMEM_SYSTEM_SIZE ) )
    {
        utFlashMem_Mapped = 0u;
    }
}


static uint32_t utFlashMem_Map( uintptr_t address, uint32_t size )
{
    void *   reqAddr = (void *)address;
    void *   mapAddr;
    uint32_t mapped  = 0u;

#if defined(_WIN32)
    mapAddr = VirtualAlloc( reqAddr, size, MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE );
#else
    mapAddr = mmap( reqAddr, size, PROT_READ | PROT_WRITE,
                    MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE | MAP_FIXED_NOREPLACE, -1, 0 );

    if ( MAP_FAILED == mapAddr )
    {
        mapAddr = FLASH_NULL_PTR;
    }
#endif

    if ( mapAddr == reqAddr )
    {
        mapped = 1u;
        (void)memset( reqAddr, (int)UTFLASHMEM_ERASED, size );
    }

    return (mapped);
}
