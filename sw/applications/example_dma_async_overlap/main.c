// Copyright 2024 EPFL
// Solderpad Hardware License, Version 2.1, see LICENSE.md for details.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.1
//
// File: example_dma_async_overlap.c
// Author: Kinan Al-Falakh
// Description: Tests whether launching a DMA transfer asynchronously and
//              doing CPU work in parallel is faster than doing them one
//              after the other. Uses the RV Timer for wall-clock measurement
//              since MCYCLE stops counting during WFI sleep. This test is 
//              somewhat also meant to verify the expected level of contention 
//              that happens in the system bus between DMA and the CPU.

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>

#include "dma.h"
#include "dma_sdk.h"
#include "core_v_mini_mcu.h"
#include "x-heep.h"
#include "csr.h"
#include "timer_sdk.h"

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

/** DMA transfer size (16 KB) */
#define BUF_WORDS 4096
#define BUF_BYTES (BUF_WORDS * 4)

/** Size of the vectors for the dot product workload */
#define COMPUTE_SIZE 256

static uint32_t dma_src[BUF_WORDS] __attribute__((aligned(4)));
static uint32_t dma_dst[BUF_WORDS] __attribute__((aligned(4)));

static int32_t vec_a[COMPUTE_SIZE] __attribute__((aligned(4)));
static int32_t vec_b[COMPUTE_SIZE] __attribute__((aligned(4)));


/***
 * DMA interrupt handler. Expected by the DMA driver.
 * Left empty because we poll with dma_is_ready() instead.
 */
void dma_intr_handler_trans_done(uint8_t channel)
{

}

/**
 * Memory-bound workload: dot product.
 * Loads from two arrays every iteration so it
 * competes with DMA for bus access.
 */
static int32_t __attribute__((noinline)) cpu_dot_product(const int32_t *a, const int32_t *b, uint32_t n)
{
    int32_t acc = 0;
    for (uint32_t i = 0; i < n; i++)
    {
        acc += a[i] * b[i];
    }
    return acc;
}

/**
 * Compute-bound workload: pure register arithmetic.
 * No memory loads, so in theory it shouldn't compete
 * with DMA for the bus. (But instruction fetches still do.)
 */
static int32_t __attribute__((noinline)) cpu_compute_only(uint32_t n)
{
    int32_t acc = 1;
    for (uint32_t i = 1; i <= n; i++)
    {
        acc = acc * 3 + i;
        acc ^= (acc >> 5);
    }
    return acc;
}


int main(void)
{
    uint32_t errors;
    int32_t result_seq, result_ovlp;
    uint32_t dma_only, cpu_mem, cpu_reg;
    uint32_t seq_mem, ovlp_mem;
    uint32_t seq_reg, ovlp_reg;
    volatile int32_t d1, d2;
    volatile int32_t res_seq_b, res_ovlp_b;
    uint32_t i;

    errors = 0;

    dma_sdk_init();

    /**
     * Use the RV Timer instead of MCYCLE for timing.
     * MCYCLE only counts while the CPU is awake, so it misses
     * the time spent sleeping during blocking dma_copy() (WFI).
     * The RV Timer runs independently of the CPU state.
     */
    timer_cycles_init();

    PRINTF("\n\r");
    PRINTF("\n\r");
    PRINTF("   DMA Async Overlap Benchmark\n\r");
    PRINTF("\n\r");

    /* Set up test data */
    for (i = 0; i < BUF_WORDS; i++)
    {
        dma_src[i] = i;
        dma_dst[i] = 0;
    }
    for (i = 0; i < COMPUTE_SIZE; i++)
    {
        vec_a[i] = (int32_t)(i + 1);
        vec_b[i] = (int32_t)(COMPUTE_SIZE - i);
    }

    /**  Measure each component on its own */

    for (i = 0; i < BUF_WORDS; i++)
        dma_dst[i] = 0;
    timer_start();
    dma_copy((uint32_t)dma_dst, (uint32_t)dma_src, BUF_WORDS, 0,
             DMA_DATA_TYPE_WORD, DMA_DATA_TYPE_WORD, 0);
    dma_only = timer_stop();

    timer_start();
    d1 = cpu_dot_product(vec_a, vec_b, COMPUTE_SIZE);
    cpu_mem = timer_stop();
    (void)d1;

    timer_start();
    d2 = cpu_compute_only(COMPUTE_SIZE);
    cpu_reg = timer_stop();
    (void)d2;

    /**
     * Test A: memory-bound CPU work (dot product).
     * Both CPU and DMA hit the memory bus, so they stall each other.
     */
    PRINTF("\n\r--- Test A: Memory-bound CPU work (dot product) ----\n\r");

    /* Sequential: DMA copy blocks, then CPU computes */
    for (i = 0; i < BUF_WORDS; i++)
        dma_dst[i] = 0;
    timer_start();
    dma_copy((uint32_t)dma_dst, (uint32_t)dma_src, BUF_WORDS, 0,
             DMA_DATA_TYPE_WORD, DMA_DATA_TYPE_WORD, 0);
    result_seq = cpu_dot_product(vec_a, vec_b, COMPUTE_SIZE);
    seq_mem = timer_stop();

    for (i = 0; i < BUF_WORDS; i++)
    {
        if (dma_dst[i] != dma_src[i])
            errors++;
    }
    if (errors)
    {
        PRINTF("  VERIFY FAIL: %d errors\n\r", errors);
        return EXIT_FAILURE;
    }

    /* Overlapped: launch DMA async, compute while it runs, then spin and sync */
    for (i = 0; i < BUF_WORDS; i++)
        dma_dst[i] = 0;
    timer_start();
    dma_copy_async((uint32_t)dma_dst, (uint32_t)dma_src, BUF_WORDS, 0,
                   DMA_DATA_TYPE_WORD, DMA_DATA_TYPE_WORD, 0);

    result_ovlp = cpu_dot_product(vec_a, vec_b, COMPUTE_SIZE);

    while (!dma_is_ready(0))
    {

    }
    ovlp_mem = timer_stop();

    errors = 0;
    for (i = 0; i < BUF_WORDS; i++)
    {
        if (dma_dst[i] != dma_src[i])
            errors++;
    }
    if (errors || result_seq != result_ovlp)
    {
        PRINTF("  VERIFY FAIL\n\r");
        return EXIT_FAILURE;
    }

    PRINTF("  Sequential: %d cycles\n\r", seq_mem);
    PRINTF("  Overlapped: %d cycles\n\r", ovlp_mem);
    if (ovlp_mem < seq_mem)
        PRINTF("  Saved:      %d cycles (%d%%)\n\r", seq_mem - ovlp_mem, ((seq_mem - ovlp_mem) * 100) / seq_mem);
    else
        PRINTF("  Contention: %d extra cycles (bus conflict)\n\r", ovlp_mem - seq_mem);

    /**
     * Test B: compute-bound CPU work (register arithmetic only).
     * No data loads, but instruction fetches still share the bus
     * with DMA, so contention can still happen.
     */
    PRINTF("\n\r--- Test B: Compute-bound CPU work (registers only) -\n\r");

    /* Sequential */
    for (i = 0; i < BUF_WORDS; i++)
        dma_dst[i] = 0;
    timer_start();
    dma_copy((uint32_t)dma_dst, (uint32_t)dma_src, BUF_WORDS, 0,
             DMA_DATA_TYPE_WORD, DMA_DATA_TYPE_WORD, 0);
    res_seq_b = cpu_compute_only(COMPUTE_SIZE);
    seq_reg = timer_stop();

    errors = 0;
    for (i = 0; i < BUF_WORDS; i++)
    {
        if (dma_dst[i] != dma_src[i])
            errors++;
    }
    if (errors)
    {
        PRINTF("  VERIFY FAIL: %d errors\n\r", errors);
        return EXIT_FAILURE;
    }

    /* Overlapped */
    for (i = 0; i < BUF_WORDS; i++)
        dma_dst[i] = 0;
    timer_start();
    dma_copy_async((uint32_t)dma_dst, (uint32_t)dma_src, BUF_WORDS, 0,
                   DMA_DATA_TYPE_WORD, DMA_DATA_TYPE_WORD, 0);
    res_ovlp_b = cpu_compute_only(COMPUTE_SIZE);
    while (!dma_is_ready(0))
    {
    }
    ovlp_reg = timer_stop();

    errors = 0;
    for (i = 0; i < BUF_WORDS; i++)
    {
        if (dma_dst[i] != dma_src[i])
            errors++;
    }
    if (errors || res_seq_b != res_ovlp_b)
    {
        PRINTF("  VERIFY FAIL\n\r");
        return EXIT_FAILURE;
    }

    PRINTF("  Sequential: %d cycles\n\r", seq_reg);
    PRINTF("  Overlapped: %d cycles\n\r", ovlp_reg);
    if (ovlp_reg < seq_reg)
        PRINTF("  Saved:      %d cycles (%d%%)\n\r", seq_reg - ovlp_reg, ((seq_reg - ovlp_reg) * 100) / seq_reg);
    else
        PRINTF("  Contention: %d extra cycles\n\r", ovlp_reg - seq_reg);

    /* Summary */
    PRINTF("\n\r--- Component Timings ------------------------------\n\r");
    PRINTF("  DMA copy alone:         %d cycles\n\r", dma_only);
    PRINTF("  Dot product alone:      %d cycles (memory-bound)\n\r", cpu_mem);
    PRINTF("  Pure compute alone:     %d cycles (register-only)\n\r", cpu_reg);

    PRINTF("\n\r");
    PRINTF("   Benchmark complete - 0 errors\n\r");
    PRINTF("\n\r");

    return EXIT_SUCCESS;
}
