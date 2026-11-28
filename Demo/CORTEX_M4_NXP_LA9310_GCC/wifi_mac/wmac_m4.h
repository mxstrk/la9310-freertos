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
#define WMAC_BUF_OFF        0x1000u     /* 0x20002000..0x2000AFFF: probe buffers (36 KB; the heap is above, M4_LOADER.md) */
#define WMAC_BUF_SIZE       0x9000u
#define WMAC_HEAP_TCMU      0x2000B000u /* .wmac_heap (la9310_host_pcie_mode_wifimac.ld): 16 KB, never a probe target */
#define WMAC_HEAP_END       0x2000F000u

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
    /* loader / supervisor (wmac_ld.c, la9310-wifi docs/M4_LOADER.md); the loader descriptor LDD is the host's */
    WM_LD_PARK = 12,    /* park the station (DONE_SWRESET on mailbox 1); answer (0, 1) expected */
    WM_LD_ABORT = 13,   /* (parked) abort every DMA channel, clear the DMA status words, abort the IPPU */
    WM_LD_LOAD = 14,    /* (parked) DMA the LDD sections into DMEM, zero .bss (LD_F_BSS), write the start words */
    WM_LD_WAKE = 15,    /* wake the parked core with the LDD wake word on mailbox 1 (answer = its boot reply) */
    WM_LD_CHECK = 16,   /* start check: the status block's nw (host DDR window, read over PCIe) must move */
    WM_LD_CYCLE = 17,   /* a1 cycles: park, abort, load, wake, check, dwell; a2 flags (LC_*); log at WMAC_LD_LOG */
    WM_LD_SUP = 18,     /* supervisor: a1 ticks, a2 stall ticks: nw stalled -> park + reload + restart (counted) */
    WM_LD_PEEK = 19,    /* (parked only) a1 DMEM byte address, a2 words, a3 TCMU destination: copy for the host */
    WM_TXT = 20,        /* TX turnaround: a1 attempts, a2 gap cycles, a3 opcode word (0x4B000000 kick / 0x0A000000 ping),
                           a4 reply timeout cycles; runs in the TX task (priority WMAC_TX_PRIORITY) */
    WM_TXSELF = 21,     /* TX manager self-test: a1 case count; PHY header words of the cases into WMAC_TXM_OUT */
    WM_TXSTEP = 23,     /* a1 steps of the TX manager (TXM block: magic "M4TM", ring, SB and TXC addresses; TM_FLAGS bit 0
                           = no kick): the host may emulate the VSPA side in TCMU */
    WM_SBLAT = 22,      /* a1 TCMU address of a status-block word that the VSPA rewrites (nw), a2 ticks: the idle hook
                           logs (cycle, word) at each change into the probe buffer (notice latency) */
    WM_LD_RESTART = 24, /* one start / restart of the station: park, abort, load (image + start parameters), wake, check
                           (la9310-wifi docs/PH2B.md: the one-shot lifecycle's only way to start, stop and restart) */
};

/* ---- loader (wmac_ld.c, docs/M4_LOADER.md) ---- */
#define WMAC_LDD_OFF        0xC00u      /* 0x20001C00 host -> M4 loader descriptor, 64 words */
#define WMAC_LDS_OFF        0xD00u      /* 0x20001D00 M4 -> host loader status, 64 words */
#define WMAC_TXM_OFF        0xE00u      /* 0x20001E00 TX manager control / status, 128 words (wmac_tx.c) */
#define WMAC_LD_LOG         0x20009000u /* cycle log, 128 x 32 B (probe-buffer area) */
#define WMAC_LD_LOG_N       128u
#define WMAC_TXM_OUT        0x20008000u /* WM_TXSELF output, 4 KB */
#define WMAC_SBL_BUF        0x20002000u /* WM_SBLAT log: pairs (cycle, word), up to 3072 */
#define WMAC_SBL_MAX        3072u
#define WMAC_VSPA_DMEM      0x20400000u /* VCPU DMEM (IPPU DMEM at + 0x4000) as the M4 sees it: ONLY while parked */
#define WMAC_LDD_MAGIC      0x444C344Du /* "M4LD" */
#define WMAC_LDS_MAGIC      0x534C344Du /* "M4LS" */
#define WMAC_LD_VERSION     1u
#define WMAC_LD_SECS        4u

enum {  /* LDD words (the post-link tool tools/m4ld/m4ld_post.py writes them; host -> M4) */
    LD_MAGIC = 0, LD_VERSION, LD_NSEC, LD_FLAGS,
    LD_SEC = 4,         /* 4 x { DMEM byte address, EP source address, bytes (16-B multiple), xfr_ctrl mode (0: DMEM) } */
    LD_BSS0 = 20, LD_BSS1, LD_PROBE, LD_TAG, LD_NPAR,
    LD_PAR = 25,        /* 8 x { control-block word index, value } written after the load (start parameters) */
    LD_WIN_EP = 41, LD_SB_OFF, LD_CHK_CYC, LD_DWELL_TK, LD_PARK_CYC, LD_WAKE_CYC, LD_ABORT_MASK, LD_CHAN,
    LD_WAKE_MSB, LD_NW_MIN, LD_SETTLE_CYC, LD_IMG_ID,
    LD_IMG_N = 53,      /* the station's DMEM image (la9310-wifi docs/LDIMG.md): number of {DMEM byte address, value} pairs ... */
    LD_IMG_EP,          /* ... and their EP address (host DDR, next to the blob); written after the .bss clear */
    LD_SUP_TRY,         /* supervisor: restarts tried per stall before it gives up (0: 3; la9310-wifi docs/PH2B.md) */
    LD_WORDS = 64
};
#define WMAC_LD_IMG_MAX     64u         /* image store pairs at most (a -DWSTA_LDIMG=1 station has 5: its RX input words) */
#define WMAC_LD_DMEM_BYTES  0x8000u     /* VCPU + IPPU DMEM as the M4 addresses it from WMAC_VSPA_DMEM */
#define LD_F_BSS            1u          /* zero .bss by M4 stores while parked (plan item A5) */
#define LD_F_VERIFY         2u          /* read the tag word back from DMEM after the load (parked) */
#define LD_F_NOLOAD         4u          /* WM_LD_CYCLE: no DMA reload (park + wake only: the vendor's restart) */
#define LD_F_NOABORT        8u          /* WM_LD_CYCLE: no M4 DMA abort */
#define LD_F_STOPWEDGE      16u         /* WM_LD_CYCLE: stop at the first wedge */
#define LD_F_1SHOT          0x100u      /* a one-shot station (la9310-wifi docs/PH2B.md, tag 0x57530022): RUN / TX are start
                                         * parameters (LD_PAR ctrl must have RUN), every mailbox word parks it (no ping,
                                         * no kick: WM_MBOX / WM_TXT refused), its park leaves the DMA channels running:
                                         * the abort is mandatory before the load; restart = park + abort + load + wake */

enum {  /* LDS words (M4 -> host) */
    LS_MAGIC = 0, LS_VERSION, LS_PARKED, LS_LAST_OP, LS_LAST_ERR, LS_PARKS, LS_WAKES, LS_LOADS, LS_CYCLES, LS_OK,
    LS_W_PARK, LS_W_ABORT, LS_W_DMA, LS_W_WAKE, LS_W_START, LS_PARK_CYC, LS_PARK_MSB, LS_PARK_LSB, LS_GO0, LS_FIFO0,
    LS_COMP0, LS_GO1, LS_DMA_CYC, LS_DMA_ERR, LS_BSS_CYC, LS_WAKE_CYC, LS_WAKE_MSB, LS_WAKE_LSB, LS_NW_CYC, LS_NW0,
    LS_NW1, LS_SB_READS,
    LS_ST_PARK = 32, LS_ST_WAKE = 37, LS_ST_NW = 42, LS_ST_LOAD = 47,   /* stats: n, min, max, sum lo, sum hi */
    LS_IPPU0 = 52, LS_XFRERR0, LS_STATUS0, LS_VERIFY, LS_RESTARTS, LS_SUP_STALLS, LS_SUP_POLLS, LS_TAG_SEEN,
    LS_ABORT_CYC, LS_PARAMS, LS_IMG,
    LS_RST,             /* the last WM_LD_RESTART / supervisor restart: LR_* bits | tries << 8 | supervisor give-ups << 16 */
    LS_WORDS = 64
};
/* cycle log entry, 8 words: 0 cycle | result bits << 16 (LR_*), 1 park cycles, 2 wake cycles (to the boot reply),
 * 3 cycles from the wake word to the first nw change, 4 dma_go_stat at the park, 5 dma_fifo_stat at the park,
 * 6 nw advance over the dwell, 7 load cycles (DMA + .bss + start words) */
#define LR_PARK             ( 1u << 0 )
#define LR_ABORT            ( 1u << 1 )
#define LR_LOAD             ( 1u << 2 )
#define LR_WAKE             ( 1u << 3 )
#define LR_START            ( 1u << 4 )
#define LR_RUN              ( 1u << 5 )   /* nw advanced by >= LD_NW_MIN over the dwell */

/* ---- TX manager (wmac_tx.c) ---- */
#define WMAC_TX_PRIORITY    ( tskIDLE_PRIORITY + 2 )   /* the MAC task priority (= the RX path's) */

extern volatile uint32_t ulWmacMb1Cyc, ulWmacMb1Seen, ulWmacMb1Msb, ulWmacMb1Lsb;
uint32_t ulWmacLdCmd( uint32_t op );    /* WM_LD_* (from the command task) */
uint32_t ulWmacLdOneShot( void );       /* 1: the staged station is a one-shot image (LD_F_1SHOT): no mailbox words but the loader's */
uint32_t ulWmacTxCmd( uint32_t op );    /* WM_TXT / WM_TXSELF / WM_SBLAT (from the command task) */
void vWmacTxInit( void );
void vWmacTxMbox1Isr( uint32_t msb, uint32_t lsb, uint32_t now );
void vWmacTxIdle( uint32_t now );
void vWmacTxRestart( void );            /* the loader, before every wake of a station: TXC SEQ 0 (wmac_txm.h) */
void vWmacTxWake( void );               /* the loader, after the wake: the TX task re-issues the attempt in work */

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
    RXC_RING_OFF, RXC_TCMU_PSDU, RXC_TSLOT, RXC_HPSDU_OFF, RXC_HSLOT, RXC_EVT_BIT, RXC_STUCK_CYC,
    RXC_PSHIFT,         /* (WMAC_RXF_AMPDU only) the VSPA's PSDU slot shift s = its config word 16: TCMU slot of key q =
                         * ((q << s) & vmask) * tslot, up to tslot << s octets (la9310-wifi docs/ST2_VSPA.md 6.3) */
    RXC_WORDS = 32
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
#define WMAC_RXF_AMPDU      128u        /* HT stage 2 (la9310-wifi docs/ST2_HOST.md; needs WMAC_RXF_PSDU): walk the VSPA's
                                         * verdict words of an A-MPDU record, one descriptor + one eDMA per MPDU; PSDU
                                         * slots of tslot << RXC_PSHIFT; host PSDU slot = descriptor index & hmask */
#define WMAC_RXF_HTAIL      256u        /* the host writes its consumed descriptor index at ring + 4: the M4 never
                                         * overwrites a descriptor (or its PSDU slot) the host has not taken (dropped and
                                         * counted instead) */

enum {  /* RXS words */
    RXS_MAGIC = 0, RXS_VERSION, RXS_GEN_ACK, RXS_STATUS, RXS_ON, RXS_K, RXS_D, RXS_VHEAD, RXS_FORWARDED, RXS_LOST,
    RXS_LAPS, RXS_STUCK, RXS_RESTARTS, RXS_BATCHES, RXS_MAX_BATCH, RXS_MSI, RXS_MSI_DEFER, RXS_MSI_OFF, RXS_PSDU_DMA,
    RXS_DMA_ERR, RXS_LAST_ES, RXS_TOOLONG, RXS_CYC_MAX, RXS_CYC_SUM, RXS_SB_READS, RXS_IDLE_WAKES, RXS_TICK_WAKES,
    RXS_EMPTY_WAKES, RXS_LOOPS, RXS_PARTIAL, RXS_WORDS = 32
};

/* A-MPDU counters (WMAC_RXF_AMPDU; M4 -> host), 16 words at 0x200011C0 (free space behind the command block); its
 * magic tells the host that this M4 image has the stage-2 RX path */
#define WMAC_RXS2_OFF       0x1C0u
#define WMAC_RXS2_MAGIC     0x3252344Du /* "M4R2" */
enum {
    RX2_MAGIC = 0, RX2_AMPDUS, RX2_MPDUS, RX2_MPDU_OK, RX2_MPDU_BAD, RX2_TRUNC, RX2_OVER, RX2_RING_FULL, RX2_TAIL_READS,
    RX2_TOOLONG, RX2_EMPTY, RX2_MAX_MPDUS, RX2_CYC_MAX, RX2_OWN_READS, RX2_BA, RX2_COPIED, RX2_WORDS = 16
};

/* descriptor (docs/HT_M4_MAC.md 4.3): 0 magic | d << 16, 1 VSPA record index k, 2 window offset of the PSDU (0: none),
 * 3 length (14 b) | index in the A-MPDU << 14 (6 b) | MPDU count << 20 (6 b) | kind << 26 (4 b), 4 verdict,
 * 5 sequence control | TID << 16 | valid bit 31 (M3 only), 6 BA (0), 7 M4 SysTick-cycle timestamp */
#define WMAC_DK_RECORD      0u
#define WMAC_DK_MPDU        1u
#define WMAC_DV_FCS_OK      ( 1u << 0 )
#define WMAC_DV_TRUNC       ( 1u << 2 )   /* A-MPDU: the MPDU runs past the PSDU (bad) */
#define WMAC_DV_FIRST       ( 1u << 3 )
#define WMAC_DV_LAST        ( 1u << 4 )
#define WMAC_DV_AMPDU       ( 1u << 5 )   /* an MPDU of an A-MPDU (record word 7 != the residue); word 6 = the record's SIG */
#define WMAC_DV_BA          ( 1u << 6 )   /* the VSPA's Block Ack covered it: record status bit 8 and QoS data to us */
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
