# Flash Peripheral Driver - STM32H7

Flash MCAL module for the **STM32H7** family: erase, program and read of the internal flash by the application at run
time, primarily for **runtime data**. No STM32H7 line has a high-cycle data flash: the data live in the user flash
reserved by the linker (region `USER_DATA`), the lines with an OTP area offer it as the area `FLASH_AREA_OTP`.

The public interface (`Flash_Port.h`, `Flash_Types.h`) is the same as in all other families. The concept, the
interface specification, the usage and the comparison of the families are in the README of the master branch of the
repository (landing page); this README describes what is specific to STM32H7.

> **Status: functionality complete, tested** (user story AB#1073, branch `Dev/STM32H7`). All functions of the
> interface are implemented (blocking, polling and interrupt style), the unit tests pass on 7 lines and the
> integration tests on NUCLEO-H7A3ZI-Q, NUCLEO-H723ZG and NUCLEO-H755ZI-Q, see
> [Implementation status](#implementation-status).

---

## Supported lines

| Line | Banks | Sector (erase unit) | Flash word (program unit) | OTP area | Reference manual |
|---|---|---|---|---|---|
| STM32H742, H743, H753, H745, H755, H747, H757 | 2 (bank 2 at `0x08100000`) | 128 KB | 32 B (256 bit) | none | RM0433, RM0399 |
| STM32H750 | 1 | 128 KB | 32 B | none | RM0433 |
| STM32H723, H725, H730, H733, H735 | 1 | 128 KB | 32 B | none | RM0468 |
| STM32H7A3, H7B3 | 2 (bank 2 at `0x08100000`) | 8 KB | 16 B (128 bit) | 1 KB at `0x08FFF000` | RM0455 |
| STM32H7B0 | 1 | 8 KB | 16 B | 1 KB at `0x08FFF000` | RM0455 |
| STM32H7R3, H7R7, H7S3, H7S7 | 1 (64 KB) | 8 KB | 16 B | 1 KB at `0x08FFF000` | RM0477 |

The size of the user flash is read from the flash size register; the other differences are handled by the
preprocessor conditions of the ST CMSIS device headers. Two variants of the controller: a set of registers per bank
(`FLASH_KEYRx`, `FLASH_CRx`, `FLASH_SRx`, `FLASH_CCRx`, `FLASH_ECC_FAx`) on all lines except STM32H7R / STM32H7S, which
have one bank with `FLASH_ISR` / `FLASH_ICR` / `FLASH_IER` and the system bus address of an ECC error in
`FLASH_ECCSFADDR` / `FLASH_ECCDFADDR`. The Cortex-M4 of the dual-core lines uses the same module (the registers are
common).

---

## Areas of the device

| Order | Area | Address | Size | Erase unit | Program unit |
|---|---|---|---|---|---|
| 0 | `USER` bank 1 | `0x08000000` | bank size | sector | flash word |
| 1 | `USER` bank 2 (two-bank lines) | `0x08100000` | bank size | sector | flash word |
| last | `OTP` (STM32H7A3 / H7B0 / H7B3, STM32H7R / H7S) | `0x08FFF000` | 1 KB | - (write once) | 2 B (16 bit) |

- No area is configurable: `Flash_Set_AreaSize`, `Flash_Get_ConfigState` and `Flash_Set_ConfigApply` return
  `FLASH_REQUEST_ERROR`.
- STM32H7 has no TrustZone: `Flash_Get_TrustZoneState` always reports `FLASH_FUNCTION_INACTIVE` (no register is read).
- The default configuration has **no access window** (the windows of the other families are the areas of the
  high-cycle data flash): the application adds the windows it erases and writes, e.g. the region `USER_DATA`.
- The bank swapping (`SWAP_BANK`) is not touched by the module; the registers of the bank 1 control the bank at the
  address of the bank 1 (RM0433 Rev 9 Table 20). ES0392 advises not to enable it, see [Errata](#errata).

---

## Linker integration

The Linker module (`Bsp/Linker`) reserves the end of the user flash for runtime data: CMake variable
`USER_DATA_SIZE` (a multiple of the sector: 128 KB, resp. 8 KB on STM32H7A3 / H7B / H7R / H7S), region `USER_DATA`,
symbols `_user_data_flash_start` / `_user_data_flash_end`. The access window of the application is that region (see
the usage in the README of the master branch). The bounds of the region as in the other families (start, length, end)
are Task AB#1078 of the Linker module.

---

## ECC

The user flash has an ECC of every flash word, the OTP area of every 16-bit word. A corrected single error sets
`SNECCERR`, an uncorrectable double error sets `DBECCERR` and the read of the word ends with a **bus error**
(BusFault, HardFault when the BusFault is disabled; RM0433 Rev 9 4.7.7, RM0477 Rev 10 5.7.6) - STM32H7 has no NMI of
the flash ECC.

- **Read.** `Flash_Get_Data` and the blank check mask the bus fault for the read of every byte (`FAULTMASK` and
  `BFHFNMIGN` of `SCB_CCR`, the interrupts wait for one read at most) and report the uncorrectable error as
  `FLASH_REQUEST_ERROR` (the buffer is not valid); a corrected error does not fail the read. A range with an
  uncorrectable error is never reported as blank (the write is refused).
- **Address of an error of a read of the module.** The module takes the ECC flags after every byte it reads and
  latches the address of the flash word (user flash) or of the 16-bit word (OTP area) that holds the byte - the first
  uncorrectable error of the read, a corrected one only without an uncorrectable one. The same on every line, the
  address register of the controller is not used for these reads, because it can not tell the areas apart (below).
  Verified on hardware: OTP of STM32H7A3 64 of 64 reads; the integration test `It_Flash_EccOfUserFlash_AddressOfTheRead`
  makes ECC errors in the user flash by a second programming of flash words of the last sector (forbidden for an
  application, used by the test only) and checks the address of every error - passes on STM32H7A3, H723 and H755.
- **Blank OTP word.** A read of an OTP word that was never programmed reports `DBECCERR` and returns all 1s **without**
  a bus error (RM0455 Rev 13 4.3.10; measured on STM32H7A3: no BusFault in 64 of 64 reads). The blank check of the OTP
  area is decided by this flag of every 16-bit word, the flag is cleared and not latched.
- **Errors outside of the reads of the module** (the ECC interrupt in the interrupt style, `Flash_Task` in the polling
  style, `Flash_Get_EccState`, the fault hook) are latched with the address decoded from the address register of the
  controller: STM32H7R / H7S - the system bus address; other lines - the flash word in the bank
  (`FAIL_ECC_ADDR` x the flash word, measured: x 16 on STM32H7A3, x 32 on STM32H723; RM0455 Rev 13 states x 32).
  **Limitation of STM32H7A3 / H7B0 / H7B3:** the controller reports an error of the OTP area without the
  `OTP_FAIL_ECC` flag (measured: 64 of 64, RM0455 Rev 13 4.9.23 states it is set), so such an error is reported with
  an address in the first 4 KB of the bank 1. An error of the system flash is decoded as an address of the user flash
  on all lines except STM32H7R / H7S (the register does not tell the areas apart).
- **Fault hook.** `Flash_Handle_Nmi()` (name of the common interface) is the hook for the BusFault / HardFault handler
  of the application: it clears the flag of the uncorrectable error, latches it and calls the error callback. The
  BusFault address register (`BFAR`) is not used: it is valid only for an uncorrectable error of a read of the user
  flash by the CPU (measured), there is none for a corrected error, a read of a blank OTP word or a DMA read, and
  ES0392 2.2.6 says it may be wrong.
- **Interrupt style.** The interrupts of both ECC errors (`SNECCERRIE`, `DBECCERRIE` of every bank, `FLASH_IER` on
  STM32H7R / H7S) are enabled and reported by the error callback from the flash interrupt; in the polling style
  `Flash_Task()` does it.

---

## OTP

The OTP area is written by 16 bits and only once (STM32H7A3 / H7B0 / H7B3: `PG_OTP` of `FLASH_OPTCR`, unlocked by the
option keys and locked again; STM32H7R / H7S: `PG_OTP` of `FLASH_CR`). It is never erased, a destination that is not
blank is refused (`FLASH_ERR_NOT_ERASED`; a programmed word reads without the ECC error, also when it holds `0xFFFF`)
and the area has to be given as an **access window** of the configuration (not in the default configuration, the OTP
can not be written by accident). The lock of the OTP blocks is not touched. A byte is read from the 16-bit word that
holds it (the OTP area does not accept 8-bit accesses). The write is irreversible - it is tested by the unit tests
only, the integration tests read the area.

---

## Errata

| Erratum | Lines | Handling in the module |
|---|---|---|
| ES0392 2.2.6 "Flash memory BusFault address register may not be valid when an ECC double error occurs" | STM32H742 / H743 / H750 / H753 | The BusFault address is never used (reads of the module: address of the read; fault hook: address register of the controller) |
| ES0392 "Flash ECC address register may not be updated" (two consecutive errors, the flag cleared at the same time; no workaround) | STM32H742 / H743 / H750 / H753 | The reads of the module do not use the address register; the errors outside of them can be reported with a stale address |
| ES0392 "Flash memory bank swapping may impact embedded flash memory interface behavior" (do not enable the swapping) | STM32H742 / H743 / H750 / H753 | The module never enables `SWAP_BANK` |
| ES0478 2.2.1 "Performing a system reset during Flash memory program or erase operation is not supported" | STM32H7A3 / H7B0 / H7B3 | The application must not reset the device while an operation runs (`Flash_Get_OperationState`); the integration tests wait for the end of every operation |

Measured deviations from RM0455 (STM32H7A3, not in ES0478): the `OTP_FAIL_ECC` flag is not set for an error of the OTP
area, and `FAIL_ECC_ADDR` counts 16-byte flash words (RM0455 Rev 13: x 32).

---

## Implementation status

| Function | Status | Task |
|---|---|---|
| Branch, module skeleton, `Flash_Get_ModuleVersion`, `Flash_Get_DefaultConfig`, `Flash_Get_AreaCount`, `Flash_Get_AreaInfo` (memory map of all lines) | done | AB#1074 |
| `Flash_Init`, `Flash_Deinit`, `Flash_Get_PeriphState`, `Flash_Get_Data`, `Flash_Get_BlankState`, `Flash_Set_EraseStart`, `Flash_Set_WriteStart` (user flash, OTP), lock of the controller | done | AB#1075 |
| `Flash_Get_OperationState`, `Flash_Get_OperationError`, `Flash_Task`, `Flash_Get_EccState`, `Flash_Set_EccStateClear`, `Flash_Handle_Nmi`, polling / interrupt style, callbacks, ECC protected read with the address of the read | done | AB#1076 |
| Access windows (`Flash_Init` check, erase / write check) | done | AB#1077 |
| `Flash_Set_AreaSize`, `Flash_Get_ConfigState`, `Flash_Set_ConfigApply`, `Flash_Get_TrustZoneState` | not available on STM32H7 (error / inactive) | AB#1074 |
| Unit tests | 76 tests on STM32H723, H743, H755, H7A3, H7B3, H7R3, H7S7: memory map, default configuration, initialization, access windows, read, blank check, erase, write, OTP, ECC (address of the read), polling and interrupt style | AB#1079 |
| Integration tests | 9 tests; 3 rounds each: NUCLEO-H7A3ZI-Q 9 of 9, NUCLEO-H723ZG and NUCLEO-H755ZI-Q 6 + 3 ignored (no OTP); STM32H7S3 build only (no board) | AB#1080 |

---

## Repository layout (branch `Dev/STM32H7`)

| Path | Content |
|---|---|
| `Flash_Port.h`, `Flash_Types.h` | Public interface (identical in all families) |
| `Flash.c`, `Flash_Map.c`, `Flash.h` | Implementation (module functions, memory map) |
| `Flash_Hw.c`, `Flash_Hw.h` | Register level functionality (both variants of the controller) |
| `CMakeLists.txt` | Library `Flash_Lib` of the EmBi platform |
| `Tests/UnitTests` | Unit tests (Unity + RegMem); the flash memory is emulated at the MCU addresses by `Ut_FlashMem.c` |
| `Tests/IntegrationTests` | Integration tests on the target (probe-rs) |

---

## License

This project is licensed under the **Creative Commons Attribution-NonCommercial 4.0 International (CC BY-NC 4.0)**.

You are free to use, modify, and share this work for **non-commercial purposes**, provided appropriate credit is given.

See [LICENSE.md](LICENSE.md) for full terms or visit [creativecommons.org/licenses/by-nc/4.0](https://creativecommons.org/licenses/by-nc/4.0/).

---

## Authors

- **Mr.Nobody** - [embedbits.com](https://embedbits.com)

Contributions are welcome! Please open a pull request.
