// Copyright 2024 EPFL
// Solderpad Hardware License, Version 2.1, see LICENSE.md for details.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.1
//
// File: example_dma_benchmark.c
// Author: Kinan Al-Falakh
// Description: Benchmark comparing CPU vs DMA memory copy (memcpy) performance
//              across different transfer sizes. Measures cycle counts to identify
//              the crossover point where DMA outperforms CPU-based copying.


#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>

#include "dma.h"
#include "dma_sdk.h"
#include "core_v_mini_mcu.h"
#include "x-heep.h"
#include "csr.h"

/* By default, printfs are activated for FPGA and disabled for simulation. */
#define PRINTF_IN_FPGA  1
#define PRINTF_IN_SIM   0

#if TARGET_SIM && PRINTF_IN_SIM
        #define PRINTF(fmt, ...)    printf(fmt, ## __VA_ARGS__)
#elif PRINTF_IN_FPGA && !TARGET_SIM
    #define PRINTF(fmt, ...)    printf(fmt, ## __VA_ARGS__)
#else
    #define PRINTF(...)
#endif


/**
 * Set up the buffers and ensure they
 * are aligned to a word size (4 bytes).
*/
#define MAX_BUF_WORDS 4096
#define MAX_BUF_BYTES (MAX_BUF_WORDS * 4)
static uint8_t src_buf[MAX_BUF_BYTES] __attribute__((aligned(4)));
static uint8_t dst_buf[MAX_BUF_BYTES] __attribute__((aligned(4)));

/** Transfer sizes we will benchmark (in bytes) */
#define NUM_SIZES 8
static const uint32_t test_sizes_bytes[NUM_SIZES] = {16, 64, 128, 256, 512, 1024, 4096, 16384};

/**
 * Cycle counter helpers.
 * We use the MCYCLE CSR which counts clock cycles while the CPU is active.
 * Clear the inhibit bit to make sure it's running, then reset to 0.
 */
static inline void cycle_counter_init(void)
{
    CSR_CLEAR_BITS(CSR_REG_MCOUNTINHIBIT, 0x1);
    CSR_WRITE(CSR_REG_MCYCLE, 0);
}

static inline uint32_t cycle_counter_read(void)
{
    uint32_t cycles;
    CSR_READ(CSR_REG_MCYCLE, &cycles);
    return cycles;
}

/***
 * DMA interrupt handler. Expected by the DMA driver.
 * We don't use it here because we poll with dma_is_ready()
 * instead of waiting for an interrupt.
 */
void dma_intr_handler_trans_done(uint8_t channel)
{

}

/**
 * CPU copy benchmark.
 * Copies size_bytes from src to dst using a word-by-word loop.
 * Uses volatile pointers so the compiler doesn't optimize out the copy.
 * noinline keeps this separate from main() so cycle counts are accurate.
 */
static uint32_t __attribute__((noinline)) bench_cpu_copy(uint8_t *dst, const uint8_t *src, uint32_t size_bytes)
{
    volatile uint32_t *dst32 = (volatile uint32_t *)dst;
    volatile uint32_t *src32 = (volatile uint32_t *)src;
    uint32_t n_words = size_bytes / 4;

    cycle_counter_init();

    for (uint32_t i = 0; i < n_words; i++)
    {
        dst32[i] = src32[i];
    }

    return cycle_counter_read();
}

/**
 * DMA copy benchmark.
 * Uses dma_copy() from the SDK which configures the DMA registers,
 * starts the transfer, and blocks (WFI) until it's done.
 * Size is in data units (words), not bytes.
 */
static uint32_t __attribute__((noinline)) bench_dma_copy(uint8_t *dst, const uint8_t *src, uint32_t size_bytes)
{
    uint32_t n_words = size_bytes / 4;

    cycle_counter_init();

    dma_copy((uint32_t)dst, (uint32_t)src, n_words, 0,
             DMA_DATA_TYPE_WORD, DMA_DATA_TYPE_WORD, 0);

    return cycle_counter_read();
}

/** Byte-by-byte comparison. Returns number of mismatches. */
static uint32_t verify_buffers(const uint8_t *a, const uint8_t *b, uint32_t size)
{
    uint32_t errors = 0;
    for (uint32_t i = 0; i < size; i++)
    {
        if (a[i] != b[i])
        {
            errors++;
        }
    }
    return errors;
}


int main(void)
{
    uint32_t cpu_cycles, dma_cycles;
    uint32_t errors;
    uint32_t sz;
    uint32_t speedup_x100;
    uint32_t i;
    int s;

    errors = 0;

    dma_sdk_init();

    PRINTF("\n\r");
    PRINTF("\n\r");
    PRINTF("   X-HEEP DMA Benchmark\n\r");
    PRINTF("\n\r");

    /* Fill source with a known pattern for verification */
    for (i = 0; i < MAX_BUF_BYTES; i++)
    {
        src_buf[i] = (uint8_t)(i & 0xFF);
    }

    /**
     * For each transfer size:
     *   1. Clear dst, run CPU copy, verify, record cycles
     *   2. Clear dst, run DMA copy, verify, record cycles
     *   3. Print comparison
     *
     * For small sizes the CPU wins (DMA has setup overhead).
     * For larger sizes the DMA wins (moves data at bus speed).
     */

    PRINTF("\n\r--- CPU vs DMA Linear Copy (32-bit words) ----------\n\r");
    PRINTF("  Size(B) |  CPU(cyc) |  DMA(cyc) | Speedup\n\r");
    PRINTF("  --------|-----------|-----------|--------\n\r");

    for (s = 0; s < NUM_SIZES; s++)
    {
        sz = test_sizes_bytes[s];

        /* CPU benchmark */
        for (i = 0; i < sz; i++)
            dst_buf[i] = 0;

        cpu_cycles = bench_cpu_copy(dst_buf, src_buf, sz);

        errors = verify_buffers(src_buf, dst_buf, sz);
        if (errors)
        {
            PRINTF("  CPU VERIFY FAIL: %d errors at size %d\n\r", errors, sz);
            return EXIT_FAILURE;
        }

        /* DMA benchmark */
        for (i = 0; i < sz; i++)
            dst_buf[i] = 0;

        dma_cycles = bench_dma_copy(dst_buf, src_buf, sz);

        errors = verify_buffers(src_buf, dst_buf, sz);
        if (errors)
        {
            PRINTF("  DMA VERIFY FAIL: %d errors at size %d\n\r", errors, sz);
            return EXIT_FAILURE;
        }

        /* Integer-only speedup (no FPU on this core) */
        speedup_x100 = (cpu_cycles * 100) / dma_cycles;
        PRINTF("  %5d   | %7d   | %7d   | %d.%02dx\n\r",
               sz, cpu_cycles, dma_cycles,
               speedup_x100 / 100, speedup_x100 % 100);
    }

    PRINTF("\n\r");
    PRINTF("   Benchmark complete - 0 errors\n\r");
    PRINTF("\n\r");

    return EXIT_SUCCESS;
}