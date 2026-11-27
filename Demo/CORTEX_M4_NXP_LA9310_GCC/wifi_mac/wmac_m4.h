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
    WM_SHARE = 10,
    WM_MSIV = 11,   /* a1 n, a2 vector (6 / 7 only), a3 gap cycles: raise the dedicated PCIe MSI vector n times (off-air
                       test of the host handler path; no ack exists for a plain MSI) */  /* a1 ticks: spin-loop iterations per tick at priority 1, at the top priority, with IRQs off */
    WM_SHADOW = 9,  /* S2: a1 record log in TCMU, a2 rec_mask, a3 EP record ring, a4 EP descriptor ring (head word at +0,
                       descriptors at +0x40), a5 ticks, a6 flags (bit 0 forward records, bit 1 descriptors) */
};

/* ---- RX MAC path (wmac_rx.c, la9310-wifi docs/M4_RX_PATH.md) ---- */
#define WMAC_RXC_OFF        0x300u      /* host -> M4 RX configuration, 32 words (0x20001300) */
#define WMAC_RXS_OFF        0x380u      /* M4 -> host RX status / counters, 32 words (0x20001380) */
#define WMAC_REC_TCMU       0x20001400u /* the VSPA's record log in TCMU (up to 32 x 64 B) */
#define WMAC_PSDU_TCMU      0x20002000u /* M3: the VSPA's PSDU log in TCMU (16 x 2 KB with rec_mask 15; probe area) */
#define WMAC_RXC_MAGIC      0x5852344Du /* "M4RX" */
#define WMAC_RXS_MAGIC      0x5352344Du /* "M4RS" */
#define WMAC_RX_VERSION     1u
#define WMAC_RX_PRIORITY    ( tskIDLE_PRIORITY + 2 )
#define WMAC_IRQ_EVT_BIT    6u          /* new IRQ-mux event bit (IRQ_EVT_LAST_BIT's number): the RX descriptor MSI */
#define WMAC_IRQ_EVTS       7u          /* event count in irq_evt_cfg of the ON build (stock: IRQ_EVT_LAST_BIT = 6) */
#define WMAC_RING_DESC      0x40u       /* descriptors at ring + 0x40 (head word at ring + 0) */
#define WMAC_DESC_MAGIC     0x4D44u

enum {  /* RXC words (host writes all, then RXC_GEN last) */
    RXC_MAGIC = 0, RXC_GEN, RXC_FLAGS, RXC_TCMU_REC, RXC_VMASK, RXC_WIN_EP, RXC_SB_OFF, RXC_HREC_OFF, RXC_HMASK,
    RXC_RING_OFF, RXC_TCMU_PSDU, RXC_TSLOT, RXC_HPSDU_OFF, RXC_HSLOT, RXC_EVT_BIT, RXC_STUCK_CYC, RXC_WORDS = 32
};
#define WMAC_RXF_ENABLE     1u          /* run (0: stop) */
#define WMAC_RXF_MSI        2u          /* one IRQ-mux MSI per batch */
#define WMAC_RXF_PSDU       4u          /* M3: PSDU log in TCMU, the M4 copies FCS-ok PSDUs by eDMA */
#define WMAC_RXF_FLUSH      8u          /* M3: a non-posted read after each PSDU eDMA (ordering experiment) */
#define WMAC_RXF_REC        16u         /* forward the record itself to the host's record log */
#define WMAC_RXF_PSDU_ALL   32u         /* M3: copy every PSDU, also those with a bad VSPA FCS verdict */
#define WMAC_RXF_MSI_VEC    64u         /* MSI: raise the dedicated PCIe MSI vector RXC_EVT_BIT (6 = MSI_IRQ_UNUSED_2)
                                         * directly instead of the IRQ-mux event: la9310shiva's mux handler runs
                                         * nested virqs from a forced IRQ thread, which hangs the PREEMPT_RT host */

enum {  /* RXS words */
    RXS_MAGIC = 0, RXS_VERSION, RXS_GEN_ACK, RXS_STATUS, RXS_ON, RXS_K, RXS_D, RXS_VHEAD, RXS_FORWARDED, RXS_LOST,
    RXS_LAPS, RXS_STUCK, RXS_RESTARTS, RXS_BATCHES, RXS_MAX_BATCH, RXS_MSI, RXS_MSI_DEFER, RXS_MSI_OFF, RXS_PSDU_DMA,
    RXS_DMA_ERR, RXS_LAST_ES, RXS_TOOLONG, RXS_CYC_MAX, RXS_CYC_SUM, RXS_SB_READS, RXS_IDLE_WAKES, RXS_TICK_WAKES,
    RXS_EMPTY_WAKES, RXS_LOOPS, RXS_PARTIAL, RXS_WORDS = 32
};

/* descriptor (docs/HT_M4_MAC.md 4.3): 0 magic | d << 16, 1 VSPA record index k, 2 window offset of the PSDU (0: none),
 * 3 length (14 b) | index in the A-MPDU << 14 (6 b) | MPDU count << 20 (6 b) | kind << 26 (4 b), 4 verdict,
 * 5 sequence control | TID << 16 | valid bit 31 (M3 only), 6 BA (0), 7 M4 SysTick-cycle timestamp */
#define WMAC_DK_RECORD      0u
#define WMAC_DK_MPDU        1u
#define WMAC_DV_FCS_OK      ( 1u << 0 )
#define WMAC_DV_FIRST       ( 1u << 3 )
#define WMAC_DV_LAST        ( 1u << 4 )
#define WMAC_DV_DSSS        ( 1u << 8 )
#define WMAC_DV_PSDU_M4     ( 1u << 9 )
#define WMAC_DV_STATUS_SHIFT 12
#define WMAC_DSC_VALID      ( 1u << 31 )

void vWmacInit( void );
void vWmacRxInit( void );
void vWmacRxIdle( uint32_t now );   /* from the idle hook */
uint32_t ulWmacCyc( void );         /* SysTick core-cycle time base (no DWT CYCCNT on this M4) */
void vWmacMbox1Isr( uint32_t msb, uint32_t lsb );   /* from AviHndleMboxInterrupt */
void vWmacMbox1AckIsr( void );

#endif
