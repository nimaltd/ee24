/**
 * @file        ee24.c
 * @brief       Driver for 24xx I2C EEPROMs, 24C01 to 24C512, on the STM32 HAL.
 *
 * @author      Nima Askari (NimaLTD)
 * @website     https://nimaltd.com
 * @email       nima.askari@gmail.com
 * @github      https://www.github.com/nimaltd
 * @linkedin    https://www.linkedin.com/in/nimaltd
 * @youtube     https://www.youtube.com/@nimaltd
 * @instagram   https://instagram.com/github.nimaltd
 *
 * @copyright   (c) 2026 Nima Askari (NimaLTD)
 *              SPDX-License-Identifier: Apache-2.0
 *              See LICENSE.md in the project root for the full license text.
 */

/*
 * ****************************************************************************************************
 * Includes
 * ****************************************************************************************************
*/

#include "ee24.h"

/*
 * ****************************************************************************************************
 * Macros
 * ****************************************************************************************************
*/

/* How hard ee24_init() tries to find the chip. */
#define EE24_INIT_TRIALS        2U
#define EE24_INIT_TIMEOUT_MS    100U

/* How long it keeps asking. An MCU reset leaves the chip storing its last
   page, and it answers nobody until it has: 10 ms at most, plus half again. */
#define EE24_INIT_STORE_MS      15U

/* EE24_TIMEOUT_TRANSFER_MS is for every this many bytes a transfer carries. */
#define EE24_TRANSFER_UNIT      256U

/* The HAL counts a transfer in a uint16_t, so a 24C512, 64 KB, cannot be read
   in one. Reads are split at every 32 KB instead. */
#define EE24_READ_LIMIT         0x8000U

/* One address byte reaches 256 bytes. Chips from 24C04 to 24C16 take the rest
   in the I2C address, so one transfer must not cross from one block to the next. */
#define EE24_BLOCK_SIZE         256U

#if (EE24_MODE == EE24_MODE_NON_BLOCKING)
/* What a job is doing. By polling a page goes out inside the call, so sending
   one is a step of its own only with DMA. */
#define EE24_JOB_IDLE           0U
#define EE24_JOB_READ           1U  /* Data coming in, by polling or DMA. */
#define EE24_JOB_STORE          3U  /* The chip storing a page.           */
#if (EE24_TRANSFER == EE24_TRANSFER_DMA)
#define EE24_JOB_SEND           2U  /* DMA sending a page.                */
#endif
#endif

/*
 * ****************************************************************************************************
 * Types
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief Where one transfer goes, in the form the HAL takes it.
 */
typedef struct
{
    uint16_t dev_address; /**< I2C address, with any block bits added.    */
    uint16_t mem_address; /**< Address inside the chip, or inside a block. */
    uint16_t mem_size;    /**< I2C_MEMADD_SIZE_8BIT or _16BIT.            */

} ee24_target_t;

/*
 * ****************************************************************************************************
 * Private function prototypes
 * ****************************************************************************************************
*/

static uint32_t      ee24_size_bytes(uint16_t size_kbit);
static uint8_t       ee24_page_size(uint16_t size_kbit);
static uint16_t      ee24_read_size(uint16_t size_kbit);
static uint8_t       ee24_block_bits(uint16_t size_kbit);
#if (EE24_MODE == EE24_MODE_BLOCKING)
#if (EE24_TRANSFER == EE24_TRANSFER_DMA)
static ee24_err_t    ee24_until_moved(ee24_t *handle, uint32_t len);
#endif
static ee24_err_t    ee24_until_stored(ee24_t *handle, uint32_t address);
#else
static ee24_err_t    ee24_job_send(ee24_t *handle);
#if (EE24_TRANSFER == EE24_TRANSFER_DMA)
static ee24_err_t    ee24_job_receive(ee24_t *handle);
static ee24_err_t    ee24_job_moved(ee24_t *handle);
#else
static ee24_err_t    ee24_job_read(ee24_t *handle);
#endif
static ee24_err_t    ee24_job_stored(ee24_t *handle);
static bool          ee24_job_advance(ee24_t *handle, uint32_t step);
static void          ee24_job_end(ee24_t *handle, ee24_err_t err);
static ee24_err_t    ee24_wait_started(ee24_t *handle, ee24_err_t err);
#endif
static ee24_err_t    ee24_check(const ee24_t *handle, uint32_t address, size_t len);
static ee24_err_t    ee24_lock(ee24_t *handle);
static ee24_err_t    ee24_send(ee24_t *handle, uint32_t address, uint8_t *data, uint32_t len);
static ee24_err_t    ee24_receive(ee24_t *handle, uint32_t address, uint8_t *data, uint32_t len);
#if (EE24_TRANSFER == EE24_TRANSFER_DMA)
static ee24_err_t    ee24_moved(ee24_t *handle, uint32_t start, uint32_t len);
#endif
static ee24_err_t    ee24_stored(ee24_t *handle, uint32_t address, uint32_t start);
static uint32_t      ee24_chunk(uint32_t address, size_t left, uint32_t boundary);
static ee24_target_t ee24_target(const ee24_t *handle, uint32_t address);
static uint32_t      ee24_transfer_time(uint32_t bytes);
static uint32_t      ee24_remaining(uint32_t start, uint32_t timeout_ms);
static ee24_err_t    ee24_i2c_error(const ee24_t *handle, HAL_StatusTypeDef status);
static void          ee24_write_protect(const ee24_t *handle, GPIO_PinState state);

/*
 * ****************************************************************************************************
 * Public function implementations
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief Set up a handle for one chip and check that the chip answers.
 *
 * @param[out] handle       Handle to set up.
 * @param[in]  hi2c         I2C bus the chip is on.
 * @param[in]  dev_address  I2C address in the 8 bit HAL form.
 * @param[in]  size_kbit    Size from the part name, 256 for a 24C256.
 * @param[in]  wp_port      Write protect port, or NULL when WP is not wired.
 * @param[in]  wp_pin       Write protect pin.
 * @return EE24_ERR_NONE, EE24_ERR_INVALID, EE24_ERR_I2C or EE24_ERR_MUTEX.
 */
ee24_err_t ee24_init(ee24_t *handle, I2C_HandleTypeDef *hi2c, uint8_t dev_address,
                     uint16_t size_kbit, GPIO_TypeDef *wp_port, uint16_t wp_pin)
{
    ee24_err_t        err    = EE24_ERR_INVALID;
    uint32_t          size   = ee24_size_bytes(size_kbit);
    uint32_t          start  = 0U;
    HAL_StatusTypeDef status = HAL_ERROR;

    assert_param(handle != NULL);
    assert_param(hi2c != NULL);

    /* Runs once. A step that fails breaks out to the one return at the end. A
       NULL pointer is the caller's bug, left to assert_param above. */
    do
    {
        /* A size of 0 marks the handle as not set up, and read and write
           refuse it. It stays 0 until every step below has worked, so a
           handle whose setup failed half way is never used. */
        handle->info.size = 0U;

#if (EE24_MODE == EE24_MODE_NON_BLOCKING)
        /* No job runs on a new handle. Left as it was, a handle full of
           rubbish would refuse every call as busy. */
        handle->priv.job_state  = EE24_JOB_IDLE;
        handle->priv.job_result = EE24_ERR_NONE;
#endif

        /* A size that is not a 24xx part is refused here, before anything is
           sent to the bus. */
        if (size == 0U)
        {
            break;
        }

        handle->priv.hi2c    = hi2c;
        handle->priv.wp_port = wp_port;
        handle->priv.wp_pin  = wp_pin;

        /* Everything that depends only on the chip is worked out once, here,
           so a read or a write only has to look it up. The size comes last of
           all, below. */
        handle->info.page_size = ee24_page_size(size_kbit);
        handle->priv.read_size = ee24_read_size(size_kbit);

        /* From 24C32 up the memory address goes out as two bytes, below that
           as one. */
        handle->priv.mem_size = (size_kbit >= 32U) ? (uint16_t)I2C_MEMADD_SIZE_16BIT
                                                   : (uint16_t)I2C_MEMADD_SIZE_8BIT;

        /* A 24C04 to 24C16 ignores the address pins its block number takes,
           so they are cleared here. Left set, a chip with A0 tied high would
           have its first block read from its second. */
        handle->priv.dev_address = (uint8_t)(dev_address & (uint8_t)~ee24_block_bits(size_kbit));

        /* Protected from the start. A write releases it only while it runs. */
        ee24_write_protect(handle, GPIO_PIN_SET);

        /* Does a chip answer at this address? Most do at once. */
        start  = HAL_GetTick();
        status = HAL_I2C_IsDeviceReady(hi2c, handle->priv.dev_address, EE24_INIT_TRIALS,
                                       EE24_INIT_TIMEOUT_MS);

        while ((status != HAL_OK) && (ee24_remaining(start, EE24_INIT_STORE_MS) > 0U))
        {
            osal_pause();
            status = HAL_I2C_IsDeviceReady(hi2c, handle->priv.dev_address, EE24_INIT_TRIALS,
                                           EE24_INIT_TIMEOUT_MS);
        }

        if (status != HAL_OK)
        {
            err = EE24_ERR_I2C;
            break;
        }

        /* The mutex comes last, so a chip that did not answer leaves no mutex
           behind, and calling init again makes only one. Without an RTOS osal
           makes nothing, and with one it most often fails for a heap that is
           too small. */
        if (osal_mutex_create(&handle->priv.mutex) != OSAL_ERR_NONE)
        {
            err = EE24_ERR_MUTEX;
            break;
        }

        /* Only now may a read or a write use it. */
        handle->info.size = size;
        err               = EE24_ERR_NONE;
    }
    while (false);

    return err;
}

#if (EE24_MODE == EE24_MODE_BLOCKING)

/*****************************************************************************************************/
/**
 * @brief Read len bytes starting at address, and return once they are in. Not from an interrupt.
 *
 * Each piece runs to the end of a block on a 24C04 to 24C16, or 32 KB, so a
 * read takes as few transfers as it can. With DMA and an RTOS, other threads
 * run while the DMA brings a piece in.
 *
 * @param[in,out] handle   Handle from ee24_init().
 * @param[in]     address  First byte to read.
 * @param[out]    data     Where the bytes go. With DMA, in memory the DMA can reach.
 * @param[in]     len      Bytes to read, up to the end of the chip.
 * @return EE24_ERR_NONE once every byte is in, or the EE24_ERR_ value that says what went wrong.
 */
ee24_err_t ee24_read(ee24_t *handle, uint32_t address, uint8_t *data, size_t len)
{
    ee24_err_t err  = EE24_ERR_NONE;
    size_t     done = 0U;

    assert_param(handle != NULL);
    assert_param(data != NULL);

    err = ee24_check(handle, address, len);

    /* Nothing goes to the bus for 0 bytes, which succeeds, and nothing takes
       the mutex either. */
    if ((err == EE24_ERR_NONE) && (len > 0U))
    {
        err = ee24_lock(handle);

        if (err == EE24_ERR_NONE)
        {
            /* In pieces: 24C04 to 24C16 put each 256 byte block at its own I2C
               address, and the HAL cannot count a whole 24C512 at once. */
            while ((err == EE24_ERR_NONE) && (done < len))
            {
                uint32_t at   = address + (uint32_t)done;
                uint32_t step = ee24_chunk(at, len - done, handle->priv.read_size);

                err = ee24_receive(handle, at, &data[done], step);

#if (EE24_TRANSFER == EE24_TRANSFER_DMA)
                if (err == EE24_ERR_NONE)
                {
                    err = ee24_until_moved(handle, step);
                }
#else
                /* The CPU moved that piece itself. Threads of the same
                   priority get a turn before the next. */
                if ((err == EE24_ERR_NONE) && ((done + step) < len))
                {
                    osal_yield();
                }
#endif

                done += step;
            }

            osal_mutex_unlock(&handle->priv.mutex);
        }
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Write len bytes starting at address, and return once stored. Not from an interrupt.
 *
 * A page at a time, each sent once the chip has stored the one before. With an
 * RTOS other threads run while the chip stores a page. Without one it asks the
 * chip again at once, and sends the next page as soon as it can.
 *
 * @param[in,out] handle   Handle from ee24_init().
 * @param[in]     address  First byte to write.
 * @param[in]     data     The bytes to write. With DMA, in memory the DMA can reach.
 * @param[in]     len      Bytes to write, up to the end of the chip.
 * @return EE24_ERR_NONE once every page is stored, or the EE24_ERR_ value that
 *         says what went wrong. After an error, the pages before the failing one are written.
 */
ee24_err_t ee24_write(ee24_t *handle, uint32_t address, const uint8_t *data, size_t len)
{
    ee24_err_t err  = EE24_ERR_NONE;
    size_t     done = 0U;

    assert_param(handle != NULL);
    assert_param(data != NULL);

    err = ee24_check(handle, address, len);

    /* Nothing goes to the bus for 0 bytes, which succeeds, and nothing takes
       the mutex either. */
    if ((err == EE24_ERR_NONE) && (len > 0U))
    {
        err = ee24_lock(handle);

        if (err == EE24_ERR_NONE)
        {
            /* Write protect is off only until the write ends, well or not. */
            ee24_write_protect(handle, GPIO_PIN_RESET);

            /* A page at a time: sent more than a page, the chip wraps round
               inside it and overwrites what it has just been given. The HAL
               takes a pointer to non-const, but sending only reads through
               it, so casting the const away is safe. */
            while ((err == EE24_ERR_NONE) && (done < len))
            {
                uint32_t at   = address + (uint32_t)done;
                uint32_t step = ee24_chunk(at, len - done, handle->info.page_size);

                err = ee24_send(handle, at, (uint8_t *)&data[done], step);

#if (EE24_TRANSFER == EE24_TRANSFER_DMA)
                if (err == EE24_ERR_NONE)
                {
                    err = ee24_until_moved(handle, step);
                }
#endif

                if (err == EE24_ERR_NONE)
                {
                    err = ee24_until_stored(handle, at);
                }

                done += step;
            }

            ee24_write_protect(handle, GPIO_PIN_SET);
            osal_mutex_unlock(&handle->priv.mutex);
        }
    }

    return err;
}

#else

/*****************************************************************************************************/
/**
 * @brief Read len bytes starting at address, and return once they are in. Not from an interrupt.
 *
 * ee24_read_nb(), then ee24_process() until the job has ended, in one call,
 * for code with nothing else to do meanwhile.
 *
 * @param[in,out] handle   Handle from ee24_init().
 * @param[in]     address  First byte to read.
 * @param[out]    data     Where the bytes go. With DMA, in memory the DMA can reach.
 * @param[in]     len      Bytes to read, up to the end of the chip.
 * @return EE24_ERR_NONE once every byte is in, or the EE24_ERR_ value that says what went wrong.
 */
ee24_err_t ee24_read(ee24_t *handle, uint32_t address, uint8_t *data, size_t len)
{
    ee24_err_t err = EE24_ERR_NONE;

    assert_param(handle != NULL);
    assert_param(data != NULL);

    err = ee24_check(handle, address, len);

    if ((err == EE24_ERR_NONE) && (len > 0U))
    {
        /* Held until the result is read. Given back when the job ends, another
           thread could start its own job in between, and this call would
           then move that one on and report how it went. */
        err = ee24_lock(handle);

        if (err == EE24_ERR_NONE)
        {
            err = ee24_wait_started(handle, ee24_read_nb(handle, address, data, len));
            osal_mutex_unlock(&handle->priv.mutex);
        }
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Write len bytes starting at address, and return once stored. Not from an interrupt.
 *
 * ee24_write_nb(), then ee24_process() until the job has ended, in one call,
 * for code with nothing else to do meanwhile.
 *
 * @param[in,out] handle   Handle from ee24_init().
 * @param[in]     address  First byte to write.
 * @param[in]     data     The bytes to write. With DMA, in memory the DMA can reach.
 * @param[in]     len      Bytes to write, up to the end of the chip.
 * @return EE24_ERR_NONE once every page is stored, or the EE24_ERR_ value that
 *         says what went wrong. After an error, the pages before the failing one are written.
 */
ee24_err_t ee24_write(ee24_t *handle, uint32_t address, const uint8_t *data, size_t len)
{
    ee24_err_t err = EE24_ERR_NONE;

    assert_param(handle != NULL);
    assert_param(data != NULL);

    err = ee24_check(handle, address, len);

    if ((err == EE24_ERR_NONE) && (len > 0U))
    {
        /* Held until the result is read. Given back when the job ends, another
           thread could start its own job in between, and this call would
           then move that one on and report how it went. */
        err = ee24_lock(handle);

        if (err == EE24_ERR_NONE)
        {
            err = ee24_wait_started(handle, ee24_write_nb(handle, address, data, len));
            osal_mutex_unlock(&handle->priv.mutex);
        }
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Start reading len bytes starting at address, and return at once. Not from an interrupt.
 *
 * A job: by polling it reads the first piece, up to EE24_POLL_CHUNK bytes, and
 * ee24_process() reads each of the others, so no call keeps the caller long.
 * With DMA it returns once the first piece has started. ee24_process() says
 * when the last is in. Until then the buffer must stay where it is.
 *
 * @param[in,out] handle   Handle from ee24_init().
 * @param[in]     address  First byte to read.
 * @param[out]    data     Where the bytes go. With DMA, in memory the DMA can reach.
 * @param[in]     len      Bytes to read, up to the end of the chip.
 * @return EE24_ERR_NONE once started, or the EE24_ERR_ value that says what went wrong.
 */
ee24_err_t ee24_read_nb(ee24_t *handle, uint32_t address, uint8_t *data, size_t len)
{
    ee24_err_t err = EE24_ERR_NONE;

    assert_param(handle != NULL);
    assert_param(data != NULL);

    err = ee24_check(handle, address, len);

    /* Nothing goes to the bus for 0 bytes, which succeeds, and nothing takes
       the mutex either. */
    if ((err == EE24_ERR_NONE) && (len > 0U))
    {
        err = ee24_lock(handle);

        if (err == EE24_ERR_NONE)
        {
            /* The mutex is held until the job ends. */
            handle->priv.job_state   = EE24_JOB_READ;
            handle->priv.job_data    = data;
            handle->priv.job_left    = len;
            handle->priv.job_address = address;

#if (EE24_TRANSFER == EE24_TRANSFER_DMA)
            /* The DMA brings each piece in, and ee24_process() starts the next. */
            err = ee24_job_receive(handle);
            err = (err == EE24_ERR_NONE) ? EE24_ERR_BUSY : err;
#else
            /* The first piece now. A read that fits in one is done here. */
            err = ee24_job_read(handle);
#endif

            /* Still running means it started well. Anything else has ended the
               job, well or not. */
            if (err == EE24_ERR_BUSY)
            {
                err = EE24_ERR_NONE;
            }
            else
            {
                ee24_job_end(handle, err);
            }
        }
    }

    /* What ee24_process() reports. A job started here puts its own result
       over this when it ends. A call refused as busy leaves it alone: the job that
       runs, or has just ended, is another call's, and so is its result. */
    if (err != EE24_ERR_BUSY)
    {
        handle->priv.job_result = err;
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Start writing len bytes starting at address, and return at once. Not from an interrupt.
 *
 * A job: it returns once the first page has started, and ee24_process() sends
 * each of the others once the chip has stored the one before. ee24_process()
 * says when the last is stored. Until then the buffer must stay as it is.
 *
 * @param[in,out] handle   Handle from ee24_init().
 * @param[in]     address  First byte to write.
 * @param[in]     data     The bytes to write. With DMA, in memory the DMA can reach.
 * @param[in]     len      Bytes to write, up to the end of the chip.
 * @return EE24_ERR_NONE once started, or the EE24_ERR_ value that says what
 *         went wrong. After an error, the pages before the failing one are written.
 */
ee24_err_t ee24_write_nb(ee24_t *handle, uint32_t address, const uint8_t *data, size_t len)
{
    ee24_err_t err = EE24_ERR_NONE;

    assert_param(handle != NULL);
    assert_param(data != NULL);

    err = ee24_check(handle, address, len);

    /* Nothing goes to the bus for 0 bytes, which succeeds, and nothing takes
       the mutex either. */
    if ((err == EE24_ERR_NONE) && (len > 0U))
    {
        err = ee24_lock(handle);

        if (err == EE24_ERR_NONE)
        {
            /* The mutex is held, and write protect off, until the job ends. The
               HAL takes a pointer to non-const, but sending only reads through
               it, so casting the const away is safe. */
            ee24_write_protect(handle, GPIO_PIN_RESET);

            handle->priv.job_data    = (uint8_t *)data;
            handle->priv.job_left    = len;
            handle->priv.job_address = address;
            err                      = ee24_job_send(handle);

            if (err != EE24_ERR_NONE)
            {
                ee24_job_end(handle, err);
            }
        }
    }

    /* What ee24_process() reports. A job started here puts its own result
       over this when it ends. A call refused as busy leaves it alone: the job that
       runs, or has just ended, is another call's, and so is its result. */
    if (err != EE24_ERR_BUSY)
    {
        handle->priv.job_result = err;
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Move the running job one step, and say how it goes. Not from an interrupt.
 *
 * A job is a read or a write. Each call moves it one step: it reads the next
 * piece by polling, or asks the chip, or the HAL with DMA, whether the piece
 * under way has finished, and if it has, starts the next page or piece. Call
 * it from the thread that started the job, which holds the mutex until the job
 * ends.
 *
 * @param[in,out] handle  Handle from ee24_init().
 * @return EE24_ERR_BUSY while the job runs, then how it ended: EE24_ERR_NONE when it worked.
 *         Asked again, it says the same until the next job.
 */
ee24_err_t ee24_process(ee24_t *handle)
{
    ee24_err_t err = EE24_ERR_NONE;

    assert_param(handle != NULL);

    if (handle->priv.job_state == EE24_JOB_STORE)
    {
        /* The chip is storing a page: ask it once whether it has finished. */
        err = ee24_job_stored(handle);
    }
#if (EE24_TRANSFER == EE24_TRANSFER_DMA)
    else if (handle->priv.job_state != EE24_JOB_IDLE)
    {
        /* Data is moving: ask the HAL once whether the DMA has finished. */
        err = ee24_job_moved(handle);
    }
#else
    else if (handle->priv.job_state == EE24_JOB_READ)
    {
        /* A read: the next piece, now. */
        err = ee24_job_read(handle);
    }
#endif
    else
    {
        /* Nothing runs. */
    }

    /* Ended, well or not: the chip and the mutex are given back, and how it
       ended is kept for the next question. */
    if ((err != EE24_ERR_BUSY) && (handle->priv.job_state != EE24_JOB_IDLE))
    {
        ee24_job_end(handle, err);
    }

    return (err == EE24_ERR_BUSY) ? EE24_ERR_BUSY : handle->priv.job_result;
}

#endif /* EE24_MODE == EE24_MODE_BLOCKING */

/*
 * ****************************************************************************************************
 * Private function implementations
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief Size of the chip in bytes, or 0 for a size that does not exist.
 *
 * @param[in] size_kbit  Size in kilobits.
 * @return Bytes, or 0.
 */
static uint32_t ee24_size_bytes(uint16_t size_kbit)
{
    uint32_t bytes = 0U;

    /* Only the ten sizes a 24xx part comes in, so a mistyped one such as 250
       is refused by ee24_init() rather than used. A kilobit is 128 bytes. */
    switch (size_kbit)
    {
        case 1U:
        case 2U:
        case 4U:
        case 8U:
        case 16U:
        case 32U:
        case 64U:
        case 128U:
        case 256U:
        case 512U:
            bytes = (uint32_t)size_kbit * 128U;
            break;

        default:
            /* Not a 24xx size. */
            break;
    }

    return bytes;
}

/*****************************************************************************************************/
/**
 * @brief How many bytes one write may carry without wrapping inside a page.
 *
 * @param[in] size_kbit  Size in kilobits, already checked.
 * @return Page size in bytes.
 */
static uint8_t ee24_page_size(uint16_t size_kbit)
{
    uint8_t page = 32U;

    if (size_kbit <= 2U)
    {
        /* 24C01 and 24C02. Some makers use 16, but 8 is safe on all of them. */
        page = 8U;
    }
    else if (size_kbit <= 16U)
    {
        /* 24C04 to 24C16. */
        page = 16U;
    }
    else
    {
        /* 32 bytes from 24C32 up. From 24C128 the real page is 64 or 128,
           whole multiples of 32, so 32 is safe there too, only slower. */
    }

    return page;
}

/*****************************************************************************************************/
/**
 * @brief How many bytes one read may carry, as a boundary it must not cross.
 *
 * @param[in] size_kbit  Size in kilobits, already checked.
 * @return The boundary in bytes.
 */
static uint16_t ee24_read_size(uint16_t size_kbit)
{
    /* The HAL counts a transfer in 16 bits, so a 24C512, 64 KB, is read in
       two halves. Every smaller chip fits in one. */
    uint16_t limit = EE24_READ_LIMIT;

    /* 24C04 to 24C16 put each 256 byte block at its own I2C address, so a
       read must stop at the end of a block. */
    if ((size_kbit >= 4U) && (size_kbit <= 16U))
    {
        limit = EE24_BLOCK_SIZE;
    }

    return limit;
}

/*****************************************************************************************************/
/**
 * @brief The address pins a chip ignores, because its block number goes there instead.
 *
 * @param[in] size_kbit  Size in kilobits, already checked.
 * @return The bits of the 8 bit I2C address the chip uses for its block number.
 */
static uint8_t ee24_block_bits(uint16_t size_kbit)
{
    uint8_t bits = 0U;

    /* One address byte reaches 256 bytes, so 24C04 to 24C16 answer at one I2C
       address per 256 byte block, the block number sitting where A0 to A2
       would be. Bit 1 is A0, bit 2 A1 and bit 3 A2. */
    switch (size_kbit)
    {
        case 4U:
            /* Two blocks, in place of A0. */
            bits = 0x02U;
            break;

        case 8U:
            /* Four blocks, in place of A0 and A1. */
            bits = 0x06U;
            break;

        case 16U:
            /* Eight blocks, in place of all three. */
            bits = 0x0EU;
            break;

        default:
            /* One block, or a two byte memory address: every pin counts. */
            break;
    }

    return bits;
}

#if (EE24_MODE == EE24_MODE_BLOCKING)

#if (EE24_TRANSFER == EE24_TRANSFER_DMA)

/*****************************************************************************************************/
/**
 * @brief Wait until the DMA transfer just started has finished.
 *
 * @param[in,out] handle  Handle of the chip.
 * @param[in]     len     Bytes it carries, which give it its time.
 * @return EE24_ERR_NONE, or the EE24_ERR_ value that says what went wrong.
 */
static ee24_err_t ee24_until_moved(ee24_t *handle, uint32_t len)
{
    uint32_t   start = HAL_GetTick();
    ee24_err_t err   = EE24_ERR_BUSY;

    /* Asked after a sleep, not before: the transfer has only just started. */
    while (err == EE24_ERR_BUSY)
    {
        osal_pause();
        err = ee24_moved(handle, start, len);
    }

    return err;
}

#endif

/*****************************************************************************************************/
/**
 * @brief Wait until the chip has stored the page just sent.
 *
 * @param[in,out] handle   Handle of the chip.
 * @param[in]     address  Where the page went.
 * @return EE24_ERR_NONE, or EE24_ERR_TIMEOUT.
 */
static ee24_err_t ee24_until_stored(ee24_t *handle, uint32_t address)
{
    uint32_t   start = HAL_GetTick();
    ee24_err_t err   = EE24_ERR_BUSY;

    /* Asked after a sleep, not before: the chip has only just begun. */
    while (err == EE24_ERR_BUSY)
    {
        osal_pause();
        err = ee24_stored(handle, address, start);
    }

    return err;
}

#else

/*****************************************************************************************************/
/**
 * @brief Send the page under way of a write job, by polling or DMA.
 *
 * @param[in,out] handle  Handle of the chip, with a write job under way.
 * @return EE24_ERR_NONE once sent, or the EE24_ERR_ value that says what went wrong.
 */
static ee24_err_t ee24_job_send(ee24_t *handle)
{
    ee24_err_t err = EE24_ERR_NONE;

    err = ee24_send(handle, handle->priv.job_address, handle->priv.job_data,
                    ee24_chunk(handle->priv.job_address, handle->priv.job_left,
                               handle->info.page_size));

#if (EE24_TRANSFER == EE24_TRANSFER_DMA)
    /* The DMA sends the page, and ee24_process() sees it go. */
    handle->priv.job_state = EE24_JOB_SEND;
#else
    /* The page is out, and the chip stores it now. */
    handle->priv.job_state = EE24_JOB_STORE;
#endif

    handle->priv.job_start = HAL_GetTick();

    return err;
}

#if (EE24_TRANSFER == EE24_TRANSFER_DMA)

/*****************************************************************************************************/
/**
 * @brief Start the DMA on the piece under way of a read job.
 *
 * @param[in,out] handle  Handle of the chip, with a read job under way.
 * @return EE24_ERR_NONE once started, or the EE24_ERR_ value that says what went wrong.
 */
static ee24_err_t ee24_job_receive(ee24_t *handle)
{
    handle->priv.job_start = HAL_GetTick();

    /* To the end of the block, or 32 KB, or less when that is all there is.
       Each piece is a transfer of its own, with its own address. */
    return ee24_receive(handle, handle->priv.job_address, handle->priv.job_data,
                        ee24_chunk(handle->priv.job_address, handle->priv.job_left,
                                   handle->priv.read_size));
}

/*****************************************************************************************************/
/**
 * @brief Ask the HAL once whether the DMA has finished, and go on when it has.
 *
 * @param[in,out] handle  Handle of the chip, with data moving.
 * @return EE24_ERR_BUSY while the job runs, EE24_ERR_NONE when a read is done,
 *         or what went wrong.
 */
static ee24_err_t ee24_job_moved(ee24_t *handle)
{
    bool       read = (handle->priv.job_state == EE24_JOB_READ);
    uint32_t   step = ee24_chunk(handle->priv.job_address, handle->priv.job_left,
                                 read ? handle->priv.read_size : handle->info.page_size);
    ee24_err_t err  = ee24_moved(handle, handle->priv.job_start, step);

    if ((err == EE24_ERR_NONE) && read)
    {
        /* A piece of a read is in: on to the next, if there is one. */
        if (ee24_job_advance(handle, step))
        {
            err = ee24_job_receive(handle);
            err = (err == EE24_ERR_NONE) ? EE24_ERR_BUSY : err;
        }
    }
    else if (err == EE24_ERR_NONE)
    {
        /* The page is out. The chip stores it now, and its time starts. */
        handle->priv.job_state = EE24_JOB_STORE;
        handle->priv.job_start = HAL_GetTick();
        err                    = EE24_ERR_BUSY;
    }
    else
    {
        /* Still moving, or failed. */
    }

    return err;
}

#else

/*****************************************************************************************************/
/**
 * @brief Read the piece under way of a read job by polling, and say whether more remain.
 *
 * @param[in,out] handle  Handle of the chip, with a read job under way.
 * @return EE24_ERR_BUSY while pieces remain, EE24_ERR_NONE once the last is in,
 *         or what went wrong.
 */
static ee24_err_t ee24_job_read(ee24_t *handle)
{
    uint32_t   step = ee24_chunk(handle->priv.job_address, handle->priv.job_left,
                                 handle->priv.read_size);
    ee24_err_t err  = EE24_ERR_NONE;

    /* To the end of the block or 32 KB, and no more than EE24_POLL_CHUNK, so
       no single call keeps the caller longer than that takes. */
    if (step > EE24_POLL_CHUNK)
    {
        step = EE24_POLL_CHUNK;
    }

    err = ee24_receive(handle, handle->priv.job_address, handle->priv.job_data, step);

    if ((err == EE24_ERR_NONE) && ee24_job_advance(handle, step))
    {
        err = EE24_ERR_BUSY;
    }

    return err;
}

#endif /* EE24_TRANSFER == EE24_TRANSFER_DMA */

/*****************************************************************************************************/
/**
 * @brief Ask the chip once whether it has stored the page, and send the next one if so.
 *
 * @param[in,out] handle  Handle of the chip, storing a page.
 * @return EE24_ERR_BUSY while the job runs, EE24_ERR_NONE when it is done, or
 *         what went wrong.
 */
static ee24_err_t ee24_job_stored(ee24_t *handle)
{
    ee24_err_t err = ee24_stored(handle, handle->priv.job_address, handle->priv.job_start);

    /* Stored: on to the next page, if there is one. */
    if ((err == EE24_ERR_NONE) &&
        ee24_job_advance(handle, ee24_chunk(handle->priv.job_address, handle->priv.job_left,
                                            handle->info.page_size)))
    {
        err = ee24_job_send(handle);
        err = (err == EE24_ERR_NONE) ? EE24_ERR_BUSY : err;
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Move a job past the piece just done, and say whether any is left.
 *
 * @param[in,out] handle  Handle of the chip, with a job under way.
 * @param[in]     step    Bytes in the piece just done.
 * @return true while bytes remain.
 */
static bool ee24_job_advance(ee24_t *handle, uint32_t step)
{
    handle->priv.job_data     = &handle->priv.job_data[step];
    handle->priv.job_address += step;
    handle->priv.job_left    -= step;

    return (handle->priv.job_left > 0U);
}

/*****************************************************************************************************/
/**
 * @brief End a job: protect the chip again, give the mutex back, and keep how it ended.
 *
 * @param[in,out] handle  Handle of the chip.
 * @param[in]     err     How the job ended.
 */
static void ee24_job_end(ee24_t *handle, ee24_err_t err)
{
    /* A write lifted write protect for the job, so it goes back on every way
       out, errors included. A read never touched it. */
    if (handle->priv.job_state != EE24_JOB_READ)
    {
        ee24_write_protect(handle, GPIO_PIN_SET);
    }

    handle->priv.job_state  = EE24_JOB_IDLE;
    handle->priv.job_result = err;
    osal_mutex_unlock(&handle->priv.mutex);
}

/*****************************************************************************************************/
/**
 * @brief Wait for the job a call has just started, or pass on why it did not start.
 *
 * @param[in,out] handle  Handle from ee24_init().
 * @param[in]     err     What the call that starts the job returned.
 * @return How the job ended, or err when none started.
 */
static ee24_err_t ee24_wait_started(ee24_t *handle, ee24_err_t err)
{
    ee24_err_t result = err;

    /* Only a call that started a job has one to wait for. One refused because
       a job was already running started nothing, and waiting would finish that
       job and report how it ended, as if it were this one. */
    if (result == EE24_ERR_NONE)
    {
        result = ee24_process(handle);

        while (result == EE24_ERR_BUSY)
        {
#if (EE24_TRANSFER == EE24_TRANSFER_POLLING)
            /* A read by polling moves a piece with every step and waits for
               nothing, so a pause would only slow it down. A yield gives the
               threads of the same priority a turn between pieces instead. */
            if (handle->priv.job_state == EE24_JOB_READ)
            {
                osal_yield();
            }
            else
#endif
            {
                /* The chip or the DMA has the job. With an RTOS a tick's
                   sleep, so every other thread runs, and without one none. */
                osal_pause();
            }

            result = ee24_process(handle);
        }
    }

    return result;
}

#endif /* EE24_MODE == EE24_MODE_BLOCKING */

/*****************************************************************************************************/
/**
 * @brief Check a handle and a range before anything is sent.
 *
 * @param[in] handle   Handle of the chip.
 * @param[in] address  First byte of the transfer.
 * @param[in] len      Length of the transfer.
 * @return EE24_ERR_NONE, EE24_ERR_INVALID, EE24_ERR_BUSY or EE24_ERR_RANGE.
 */
static ee24_err_t ee24_check(const ee24_t *handle, uint32_t address, size_t len)
{
    ee24_err_t err = EE24_ERR_NONE;

    if (handle->info.size == 0U)
    {
        /* A handle ee24_init() did not accept. A NULL pointer is the caller's
           bug, left to assert_param. */
        err = EE24_ERR_INVALID;
    }
#if (EE24_MODE == EE24_MODE_NON_BLOCKING)
    else if (handle->priv.job_state != EE24_JOB_IDLE)
    {
        /* One job at a time. ee24_process() says when the last has ended. */
        err = EE24_ERR_BUSY;
    }
#endif
    else if ((address > handle->info.size) || (len > (size_t)(handle->info.size - address)))
    {
        /* Past the end of the chip. Written as a subtraction, because address
           + len can wrap past zero and then look small enough. Sent anyway,
           the chip would wrap round and overwrite its own start. */
        err = EE24_ERR_RANGE;
    }
    else
    {
        /* In range. */
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Take the chip from the other threads.
 *
 * @param[in,out] handle  Handle of the chip.
 * @return EE24_ERR_NONE, EE24_ERR_TIMEOUT or EE24_ERR_MUTEX.
 */
static ee24_err_t ee24_lock(ee24_t *handle)
{
    /* Without an RTOS osal takes nothing and this always succeeds. */
    osal_err_t lock = osal_mutex_lock(&handle->priv.mutex, EE24_TIMEOUT_MUTEX_MS);
    ee24_err_t err  = EE24_ERR_NONE;

    if (lock == OSAL_ERR_TIMEOUT)
    {
        /* Another thread kept the chip for the whole wait. */
        err = EE24_ERR_TIMEOUT;
    }
    else if (lock != OSAL_ERR_NONE)
    {
        /* Refused outright, such as from an interrupt. */
        err = EE24_ERR_MUTEX;
    }
    else
    {
        /* Taken. */
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Send one page, by polling, or start it by DMA.
 *
 * @param[in,out] handle   Handle of the chip.
 * @param[in]     address  Where the page goes.
 * @param[in]     data     The bytes.
 * @param[in]     len      Bytes, no more than to the end of the page.
 * @return EE24_ERR_NONE once sent or started, or the EE24_ERR_ value that says what went wrong.
 */
static ee24_err_t ee24_send(ee24_t *handle, uint32_t address, uint8_t *data, uint32_t len)
{
    ee24_target_t     target = ee24_target(handle, address);
    HAL_StatusTypeDef status = HAL_OK;

#if (EE24_TRANSFER == EE24_TRANSFER_DMA)
    /* ee24_moved() sees it go, within the time its size gets. */
    status = HAL_I2C_Mem_Write_DMA(handle->priv.hi2c, target.dev_address, target.mem_address,
                                   target.mem_size, data, (uint16_t)len);
#else
    /* The HAL keeps to the time its size gets by itself. */
    status = HAL_I2C_Mem_Write(handle->priv.hi2c, target.dev_address, target.mem_address,
                               target.mem_size, data, (uint16_t)len, ee24_transfer_time(len));
#endif

    return ee24_i2c_error(handle, status);
}

/*****************************************************************************************************/
/**
 * @brief Read one piece, by polling, or start it by DMA.
 *
 * @param[in,out] handle   Handle of the chip.
 * @param[in]     address  Where the piece starts.
 * @param[out]    data     Where the bytes go.
 * @param[in]     len      Bytes, no more than to the end of the block, or 32 KB.
 * @return EE24_ERR_NONE once read or started, or the EE24_ERR_ value that says what went wrong.
 */
static ee24_err_t ee24_receive(ee24_t *handle, uint32_t address, uint8_t *data, uint32_t len)
{
    ee24_target_t     target = ee24_target(handle, address);
    HAL_StatusTypeDef status = HAL_OK;

#if (EE24_TRANSFER == EE24_TRANSFER_DMA)
    /* ee24_moved() sees it arrive, within the time its size gets. */
    status = HAL_I2C_Mem_Read_DMA(handle->priv.hi2c, target.dev_address, target.mem_address,
                                  target.mem_size, data, (uint16_t)len);
#else
    /* The HAL keeps to the time its size gets by itself. */
    status = HAL_I2C_Mem_Read(handle->priv.hi2c, target.dev_address, target.mem_address,
                              target.mem_size, data, (uint16_t)len, ee24_transfer_time(len));
#endif

    return ee24_i2c_error(handle, status);
}

#if (EE24_TRANSFER == EE24_TRANSFER_DMA)

/*****************************************************************************************************/
/**
 * @brief Ask the HAL once whether a DMA transfer has finished.
 *
 * @param[in,out] handle  Handle of the chip.
 * @param[in]     start   HAL_GetTick() when it started.
 * @param[in]     len     Bytes it carries, which give it its time.
 * @return EE24_ERR_BUSY while it moves, EE24_ERR_NONE when it has finished
 *         well, EE24_ERR_I2C or EE24_ERR_TIMEOUT.
 */
static ee24_err_t ee24_moved(ee24_t *handle, uint32_t start, uint32_t len)
{
    ee24_err_t err = EE24_ERR_NONE;

    if (HAL_I2C_GetState(handle->priv.hi2c) != HAL_I2C_STATE_READY)
    {
        err = EE24_ERR_BUSY;

        if (ee24_remaining(start, ee24_transfer_time(len)) == 0U)
        {
            /* Stuck: the bus held low, or the DMA or the I2C interrupt not
               running. The HAL has no way to stop a memory transfer part way,
               so the I2C is set up again from scratch, which CubeMX's
               HAL_I2C_MspInit() does with its DMA. Left as it is, the HAL
               would refuse every later transfer as busy. */
            (void)HAL_I2C_DeInit(handle->priv.hi2c);
            (void)HAL_I2C_Init(handle->priv.hi2c);
            err = EE24_ERR_TIMEOUT;
        }
    }
    else if (HAL_I2C_GetError(handle->priv.hi2c) != HAL_I2C_ERROR_NONE)
    {
        /* Finished is not the same as finished well: no acknowledge, or a
           DMA error. */
        err = EE24_ERR_I2C;
    }
    else
    {
        /* Finished well. */
    }

    return err;
}

#endif /* EE24_TRANSFER == EE24_TRANSFER_DMA */

/*****************************************************************************************************/
/**
 * @brief Ask the chip once whether it has stored the page sent last.
 *
 * @param[in,out] handle   Handle of the chip.
 * @param[in]     address  Where the page went.
 * @param[in]     start    HAL_GetTick() when the chip began storing it.
 * @return EE24_ERR_NONE once stored, EE24_ERR_BUSY while storing, or EE24_ERR_TIMEOUT.
 */
static ee24_err_t ee24_stored(ee24_t *handle, uint32_t address, uint32_t start)
{
    ee24_target_t target = ee24_target(handle, address);
    ee24_err_t    err    = EE24_ERR_NONE;

    /* A chip busy storing a page does not acknowledge its address, so an
       answer means it has finished. This is the method the datasheets give,
       and it is usually well under the 5 to 10 ms a fixed wait would have to
       allow. The question is one byte long. */
    if (HAL_I2C_IsDeviceReady(handle->priv.hi2c, target.dev_address, 1U, ee24_transfer_time(1U))
        != HAL_OK)
    {
        /* Still storing, or long past what any chip needs. */
        err = (ee24_remaining(start, EE24_TIMEOUT_PAGE_MS) == 0U) ? EE24_ERR_TIMEOUT
                                                                  : EE24_ERR_BUSY;
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief How much of what is left fits before the next boundary.
 *
 * @param[in] address   Where this piece starts.
 * @param[in] left      Bytes still to go.
 * @param[in] boundary  Page or block size.
 * @return Bytes for this piece.
 */
static uint32_t ee24_chunk(uint32_t address, size_t left, uint32_t boundary)
{
    /* From here to the next boundary, so the first piece of a transfer that
       starts inside a page only fills the rest of that page. */
    uint32_t room  = boundary - (address % boundary);
    uint32_t chunk = room;

    /* Or less, when that is all there is left. */
    if (left < (size_t)room)
    {
        chunk = (uint32_t)left;
    }

    return chunk;
}

/*****************************************************************************************************/
/**
 * @brief Work out the I2C address and memory address for one transfer.
 *
 * @param[in] handle   Handle of the chip.
 * @param[in] address  Memory address, already checked.
 * @return What the HAL needs to reach that address.
 */
static ee24_target_t ee24_target(const ee24_t *handle, uint32_t address)
{
    ee24_target_t target;

    /* Only the address changes from one piece to the next. What depends on
       the chip alone was worked out by ee24_init(). */
    target.mem_size = handle->priv.mem_size;

    if (handle->priv.mem_size == (uint16_t)I2C_MEMADD_SIZE_16BIT)
    {
        /* Two address bytes reach the whole chip, at one I2C address. */
        target.dev_address = handle->priv.dev_address;
        target.mem_address = (uint16_t)address;
    }
    else
    {
        /* One byte reaches 256 bytes. 24C04 to 24C16 take the higher bits in
           the I2C address, where A0 to A2 would be: bit 8 of the memory
           address lands in bit 1 of the 8 bit I2C address, and so on up.
           ee24_init() cleared those bits, so an OR puts them in. On a 24C01 or
           24C02 they are always 0. */
        target.dev_address = (uint16_t)(handle->priv.dev_address | ((address >> 7U) & 0x0EU));
        target.mem_address = (uint16_t)(address & 0xFFU);
    }

    return target;
}

/*****************************************************************************************************/
/**
 * @brief The time a transfer of this many bytes may take.
 *
 * @param[in] bytes  Bytes the transfer carries.
 * @return Milliseconds, or HAL_MAX_DELAY to wait for ever.
 */
static uint32_t ee24_transfer_time(uint32_t bytes)
{
    uint32_t time = HAL_MAX_DELAY;

#if EE24_TIMEOUT_TRANSFER_MS != HAL_MAX_DELAY
    /* The setting is for every 256 bytes, rounded up, so a page gets it once
       and a 32 KB read 128 times. */
    time = ((bytes + (EE24_TRANSFER_UNIT - 1U)) / EE24_TRANSFER_UNIT) * EE24_TIMEOUT_TRANSFER_MS;
#else
    /* For ever stays for ever. Multiplied, it would wrap round to a short time. */
    (void)bytes;
#endif

    return time;
}

/*****************************************************************************************************/
/**
 * @brief Milliseconds left of a timeout.
 *
 * @param[in] start       HAL_GetTick() when the step began.
 * @param[in] timeout_ms  The time the step may take.
 * @return Milliseconds left, or 0 once it has run out.
 */
static uint32_t ee24_remaining(uint32_t start, uint32_t timeout_ms)
{
    /* A subtraction, which stays right when the tick wraps after 49 days. */
    uint32_t elapsed = HAL_GetTick() - start;
    uint32_t left    = 0U;

    if (timeout_ms == HAL_MAX_DELAY)
    {
        /* For ever never runs out. */
        left = HAL_MAX_DELAY;
    }
    else if (elapsed < timeout_ms)
    {
        left = timeout_ms - elapsed;
    }
    else
    {
        /* Run out. */
    }

    return left;
}

/*****************************************************************************************************/
/**
 * @brief Turn what the HAL returned into an ee24 error.
 *
 * @param[in] handle  Handle of the chip.
 * @param[in] status  What the HAL returned.
 * @return EE24_ERR_NONE, EE24_ERR_TIMEOUT or EE24_ERR_I2C.
 */
static ee24_err_t ee24_i2c_error(const ee24_t *handle, HAL_StatusTypeDef status)
{
    ee24_err_t err = EE24_ERR_NONE;

    if (status == HAL_BUSY)
    {
        /* Refused before it began, the bus busy with something else. The HAL
           leaves its error code as the transfer before left it, which could
           still say timeout, so it is not asked. */
        err = EE24_ERR_I2C;
    }
    else if (status != HAL_OK)
    {
        /* A transfer that ran out of time comes back as HAL_ERROR on some
           families and HAL_TIMEOUT on others, but the HAL notes it in the
           error code on all of them. */
        err = ((HAL_I2C_GetError(handle->priv.hi2c) & HAL_I2C_ERROR_TIMEOUT) != 0U) ? EE24_ERR_TIMEOUT
                                                                                    : EE24_ERR_I2C;
    }
    else
    {
        /* Done, or started. */
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Drive the write protect pin, when there is one.
 *
 * @param[in] handle  Handle of the chip.
 * @param[in] state   GPIO_PIN_SET protects the chip, GPIO_PIN_RESET allows writes.
 */
static void ee24_write_protect(const ee24_t *handle, GPIO_PinState state)
{
    /* NULL means WP is not wired to the MCU, so there is nothing to drive. */
    if (handle->priv.wp_port != NULL)
    {
        HAL_GPIO_WritePin(handle->priv.wp_port, handle->priv.wp_pin, state);
    }
}
