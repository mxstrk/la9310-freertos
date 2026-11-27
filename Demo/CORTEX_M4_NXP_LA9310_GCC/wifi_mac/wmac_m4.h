/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * la9310-wifi: the Cortex-M4 as the Wi-Fi module's MAC CPU (la9310-wifi docs/M4_MAC_BRINGUP.md).
 * Compiled only with -DLA9310_WIFI_MAC (CMake / env LA9310_WIFI_MAC=ON); without it nothing of this exists and the
 * image is byte-identical to the stock masked build (398d7283 with LA9310_HOST_OWNS_MBOX0=ON).
 *
 * Shared memory: M4 TCMU 0x20001000..0x2000EFFF (56 KB, unused by the stock image; host view BAR2 0x1f000000 + off).
 * No access to VSPA DMEM from here, ever (the AXI-slave hazard, la9310-wifi docs/SILICON_PRIMS_BG.md).
 */
#ifndef WMAC_M4_H
#define WMAC_M4_H

#include <stdint.h>

#define WMAC_TCMU_BASE      0x20001000u
#define WMAC_CB_OFF         0x000u      /* control / status block, 64 words, M4 -> host */
#define WMAC_CMD_OFF        0x100u      /* host -> M4 command block, 16 words */
#define WMAC_RES_OFF        0x200u      /* results of the last command, 64 words */
#define WMAC_BUF_OFF        0x1000u     /* 0x20002000..0x2000EFFF: probe buffers (52 KB) */
#define WMAC_BUF_SIZE       0xD000u

#define WMAC_MAGIC          0x434D344Du /* "M4MC" */
#define WMAC_VERSION        1u

/* control block words */
enum {
    CB_MAGIC = 0, CB_VERSION, CB_HEARTBEAT, CB_TICKS, CB_CYC, CB_DWT_CTRL, CB_IDLE_ACC, CB_IDLE_LAST,
    CB_IDLE_CALLS, CB_BUSY_GAPS, CB_MAX_GAP, CB_GAP_THR, CB_HEAP_FREE, CB_HEAP_MIN, CB_STACK_HWM, CB_CMD_ACK,
    CB_CMD_STATUS, CB_MB1_ISR, CB_MB1_ACK_ISR, CB_MB1_MSB, CB_MB1_LSB, CB_CLK_SEQ, CB_CLK_CYC, CB_CLK_TICKS,
    CB_SYST_RVR, CB_BUILD, CB_CMD_BUSY, CB_MSI_ACKS, CB_TICK_SAMPLES, CB_TIMER, CB_PROF = 32, /* 8 x (tcb, count, name) */
    CB_WORDS = 64
};

/* commands: cmd word = opcode | seq << 8 (seq != 0); args in CMD words 1..15 */
enum {
    WM_NOP = 0,
    WM_CLOCK = 1,   /* a1 ticks: publish CYCCNT under a seqlock in a tight loop */
    WM_MBOX = 2,    /* a1 n, a2 msb, a3 lsb, a4 timeout cycles: M4 -> VSPA mailbox 1 -> VSPA reply on mailbox 1 */
    WM_HOSTWR = 3,  /* a1 EP address, a2 bytes per burst (x32), a3 bursts, a4 seed: CPU stores (posted PCIe writes) */
    WM_EDMA = 4,    /* a1 src, a2 dst, a3 bytes, a4 reps (0 = until a6 ticks), a5 gap cycles, a6 ticks, a7 size code (0: driver, 4 B; n: 2^n B per access) */
    WM_MSI = 5,     /* a1 n, a2 gap cycles, a3 timeout cycles, a4 force the enable bit (test): IRQ-mux event IRQ_EVT_VSPA_BIT -> host -> clear */
    WM_FILL = 6,    /* a1 TCMU address, a2 words, a3 seed: pattern fill (local) */
    WM_SUM = 7,     /* a1 address, a2 words: sum + xor (any address the M4 may read; never VSPA DMEM) */
    WM_RESET = 8,   /* clear idle / gap statistics */
    WM_SHARE = 10,  /* a1 ticks: spin-loop iterations per tick at priority 1, at the top priority, with IRQs off */
    WM_SHADOW = 9,  /* S2: a1 record log in TCMU, a2 rec_mask, a3 EP record ring, a4 EP descriptor ring (head word at +0,
                       descriptors at +0x40), a5 ticks, a6 flags (bit 0 forward records, bit 1 descriptors) */
};

void vWmacInit( void );
void vWmacMbox1Isr( uint32_t msb, uint32_t lsb );   /* from AviHndleMboxInterrupt */
void vWmacMbox1AckIsr( void );

#endif
