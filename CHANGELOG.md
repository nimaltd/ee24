# Changelog

The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project follows [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [4.0.0] - 2026-09-29

### Changed

- **Every public name changed**, to match the other NimaLTD libraries. Code
  written for version 3 will not compile until it is updated:

  | Was | Is now |
  |---|---|
  | `ee24.h`, `ee24.c` at the top of the repository | `src/ee24.h`, `src/ee24.c` |
  | `NimaLTD.I-CUBE-EE24_conf.h` | `src/ee24_config.h`, and the RTOS in `osal_config.h`, from [osal](https://github.com/nimaltd/osal) |
  | `EE24_HandleTypeDef` | `ee24_t` |
  | `EE24_Init(&h, &hi2c1, address)` | `ee24_init(&h, &hi2c1, address, size_kbit, wp_port, wp_pin)` |
  | `EE24_Read(...)`, `EE24_Write(...)` | `ee24_read(...)`, `ee24_write(...)`, without the timeout |
  | `EE24_SIZE` in the config | the `size_kbit` argument of `ee24_init()` |
  | `EE24_USE_WP_PIN` in the config | the `wp_port` and `wp_pin` arguments, `NULL` and `0` when not wired |
  | `EE24_RTOS` | `OSAL_RTOS` |
  | `EE24_RTOS_DISABLE` | `OSAL_RTOS_NONE` |

- **Every function returns `ee24_err_t` instead of `bool`**, and success is
  `EE24_ERR_NONE`, which is 0. So `if (EE24_Read(...))` becomes
  `if (ee24_read(...) == EE24_ERR_NONE)`. A plain rename to
  `if (ee24_read(...))` still compiles and means the opposite, so check every
  call.
- The chip size is given to `ee24_init()` rather than set once in the config,
  so one project can use two different sizes.
- `ee24.h` includes `main.h` instead of `i2c.h`, so CubeMX no longer has to
  generate a separate `.c` and `.h` file per peripheral.
- A write no longer waits a fixed 10 ms after every page. It asks the chip
  again, every millisecond with an RTOS and at once without one, and carries
  on as soon as the chip has stored the page, which is how the datasheets say
  to do it. Writes are usually about twice as fast.
- **Calls that wait and calls that do not, always both there.**
  `ee24_read()` and `ee24_write()` return once done, as in version 3.
  `ee24_read_nb()` and `ee24_write_nb()` start a read or a write as a job and
  return at once, by polling as well as by DMA, and `ee24_process()` moves it
  on: `EE24_ERR_BUSY` while it runs, then how it ended. By polling a job reads
  at most `EE24_POLL_CHUNK` bytes per call, 32 as shipped, as long as writing a
  page takes. An `EE24_MODE` line in a configuration file from before does
  nothing now, and can go.
- **No timeout argument.** The times are set once in `ee24_config.h`, for each
  step: `EE24_TIMEOUT_MUTEX_MS` for the mutex, `EE24_TIMEOUT_TRANSFER_MS` for
  every 256 bytes a transfer carries, so a long read gets time for its size,
  and `EE24_TIMEOUT_PAGE_MS` for the chip to store each page.
- `ee24_write()` takes a pointer to `const` data.
- The RTOS is reached through [osal](https://github.com/nimaltd/osal), which the installer
  puts in with ee24, and it is set once in `osal_config.h` for every library
  that uses osal. With an RTOS, every call has to come from a thread once the
  RTOS runs, `ee24_init()` included. It needs osal 1.3.0 or newer: a wait
  for the chip calls `osal_pause()`, a tick's sleep with an RTOS
  and none without, and a read by polling calls `osal_yield()` between its
  pieces, so the threads of the same priority get a turn.
- With DMA and an RTOS, `ee24_irq()` in the HAL's I2C callbacks ends a read when
  the DMA does, and not at the next tick.
- Installed with [stm32-installer](https://github.com/nimaltd/stm32-installer)
  rather than the STM32CubeMX pack.
- Licence changed from GPLv2 or commercial to Apache-2.0.
- **The `CMakeLists.txt` at the top is for your project only**, an INTERFACE
  target like the one libnima writes, so `add_subdirectory()` and one
  `target_link_libraries()` are enough. Delete the
  `target_link_libraries(ee24 PRIVATE stm32cubemx)` line the README asked for
  before. The host tests moved to a CMake project of their own, in `test/`.
- **What the handle holds is in groups**: the chip's size and its page's in `info`, and
  what the library keeps for itself in `priv`.

### Added

- A real mutex per chip with an RTOS: CMSIS-RTOS v1 and v2 for FreeRTOS, and
  ThreadX, through osal. A thread finding another using the chip waits for
  it, and a call that waits sleeps between steps, so other threads run. With
  no RTOS it does not sleep, since nothing else could run meanwhile.
- DMA, set with `EE24_TRANSFER` in `ee24_config.h`. A DMA transfer that takes longer than its time ends the job
  with `EE24_ERR_TIMEOUT`, and the I2C is set up again so the next call can
  use it.
- `ee24_read_nb()`, `ee24_write_nb()` and `ee24_process()`, to run a read or a
  write as a job from a state machine.
- Error values that say what went wrong: `EE24_ERR_INVALID`, `EE24_ERR_RANGE`,
  `EE24_ERR_I2C`, `EE24_ERR_TIMEOUT`, `EE24_ERR_MUTEX` and `EE24_ERR_BUSY`.
- An address for each way the A0, A1 and A2 pins can be wired, from
  `EE24_ADDRESS_A0` to `EE24_ADDRESS_A0_A1_A2`, beside `EE24_ADDRESS_DEFAULT`.
- Host unit tests, run against a model of the chip with
  `python test/run_tests.py`.
- CMake build, and an `installer.yml` for installing with stm32-installer 1.9.0
  or newer, from
  GitHub or from a downloaded zip.
- `ee24_version.h`, with `EE24_VERSION` for `#if` and `EE24_VERSION_STRING` to print.
  The version is written once, in `libnima.yml`, and the files carry no
  `@version` line.

### Fixed

- `ee24_init()` sleeps through osal between two questions, when the chip does not
  answer at once. It asked 15 ms long with no pause, and no other thread ran.
- `EE24_Init()` never cleared the lock flag. A handle declared as a local
  variable could start out locked, and the first read or write then waited for
  ever.
- The lock was not a lock. Two threads could both see it free and both take it,
  and a call from an interrupt while the main loop held it never returned.
- With `EE24_RTOS_CMSIS_V1` or `V2`, `ee24.c` included `freertos.h`, which does
  not exist on a case sensitive file system such as Linux or macOS. The file is
  `FreeRTOS.h`, and it is no longer included directly.
- A read of a whole 24C512 in one call failed. 64 KB is one more than the HAL
  can count in a transfer, so it was handed a length of 0 and refused.
- A read or write past the end of the chip wrapped round to its start, and a
  write there overwrote whatever was stored at the beginning. It is now refused
  with `EE24_ERR_RANGE` before anything is sent.
- A read on a 24C04, 24C08 or 24C16 could run from one 256 byte block into the
  next in one transfer, relying on the chip to follow. Reads now stop at every
  block and address the next one properly.
- Reading or writing 0 bytes returned failure. It now succeeds and sends
  nothing.
- On a 24C04, 24C08 or 24C16 given an address with A0, A1 or A2 set where the
  chip puts its block number, every block was sent to the same wrong one: with
  A0 on a 24C04, bytes 0 to 255 were read from and written to 256 to 511.
  `ee24_init()` now ignores those pins, as the chip does.
- A `_nb` call refused with `EE24_ERR_BUSY` no longer changes what
  `ee24_process()` reports: the job that runs, or has just ended, keeps its own
  result.
- A transfer the HAL refused because the bus was busy is `EE24_ERR_I2C`. It
  could be reported as `EE24_ERR_TIMEOUT`, from an error the transfer before
  had left in the HAL.
- `ee24_read()` and `ee24_write()` keep the mutex until they have their result,
  and `ee24_process()` tells how its own job ended. The mutex was given back
  first, and another thread using the chip right then could hide a failed write,
  or have its own job moved on by the wrong thread and the mutex never given back.
- `ee24_init()` waits for a chip that still stores a page. After an MCU reset in
  the middle of a write it could report `EE24_ERR_I2C`, as if none were there.

