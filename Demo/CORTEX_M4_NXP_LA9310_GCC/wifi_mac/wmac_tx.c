/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * la9310-wifi: the M4 TX manager (la9310-wifi docs/PH3.md = VSPA_2KB_PLAN.md phase 3, docs/M4_LOADER.md 5-6, owner
 * decisions 1 and 2 of 2026-11-27) and its measurements.
 *
 * Split: the M4 owns the TX queue, the backoff draw (LFSR & CW), CW doubling, the retry decision and the PHY header
 * words (wmac_txphy.c) of own frames and of the station's responses (ACK / CTS / BA: the stage block's M4 part); the
 * VSPA keeps CCA, DIFS, the slot countdown, the PHY, ACK / CTS / BA and the ACK wait. One TX command per ATTEMPT behind
 * the config words in the window (wmac_txm.h); the kick is HOST_VCPU_FLAGS1 bit 0 (the one-shot station parks on any
 * mailbox word); the VSPA answers each attempt in its status block (word 12 = result | SEQ << 8, word 15 = level,
 * st_head + 1). The core is wmac_txm.c (host-tested, test/test_wmac_txm.py); here: the TXM block, the TX task woken
 * from the idle hook on a status-block or request change (never per tick: the ping-latency suspicion of M4_LOADER 6),
 * the restart hook, WM_TXSTEP single steps, and the measurements WM_TXT / WM_TXSELF / WM_SBLAT.
 *
 * Needs a station image built with make M4TX=1 (tag 0x57530023 / 0x57530223). With any other image TMF_RUN stays clear.
 */
#ifdef LA9310_WIFI_MAC

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "common.h"
#include "immap.h"
#include "la9310_main.h"
#include "la9310_avi.h"
#include "../drivers/avi/la9310_avi_ds.h"
#include "wmac_m4.h"
#include "wmac_txphy.h"
#include "wmac_txm.h"

#define CMD                 ( ( volatile uint32_t * ) ( WMAC_TCMU_BASE + WMAC_CMD_OFF ) )
#define RES                 ( ( volatile uint32_t * ) ( WMAC_TCMU_BASE + WMAC_RES_OFF ) )
#define TXM                 ( ( volatile uint32_t * ) ( WMAC_TCMU_BASE + WMAC_TXM_OFF ) )
#define VR                  ( ( struct vspa_regs * ) VSPA_BASE_ADDR )

/* the TX manager's core: wmac_txm.c (pure C, host-tested: test/test_wmac_txm.py); this file is its FreeRTOS / hardware
 * side: the TXM control block (host <-> M4), the kick, the TX task, the idle-hook wake, the measurements */
#define WSTA_PSDU_MAX       WMAC_TXM_PSDU_MAX
#define KICK_MSB            0x4B000000u     /* (WM_TXT only: the old mailbox kick of the r2k draft, a two-way probe) */

extern struct avi_hndlr * pAviHndlr;

/* TXM block words (host <-> M4, TCMU WMAC_TXM_OFF) */
enum {
    TM_MAGIC = 0,       /* host: 0x4D54344D "M4TM" */
    TM_GEN,             /* host: + 1 after a change of the words below -> the M4 takes them */
    TM_FLAGS,           /* host: TMF_* */
    TM_RING,            /* host: request ring (TCMU address; RQ_WORDS per entry) */
    TM_RMASK,           /* host: entries - 1 */
    TM_HEAD,            /* host: requests posted (free running) */
    TM_TAIL,            /* M4: requests taken */
    TM_WIN,             /* host: the station's window as the M4 addresses it (TXC at + 0x68, status block at + 0x100) */
    TM_STG,             /* host: the ACK stage block in the window (M4 address); 0 = none */
    TM_SLOT,            /* host: slot samples OFDM | DSSS << 16 (0: 180 / 400) */
    TM_LFSR,            /* M4: the backoff LFSR (host: its seed before RUN) */
    TM_ATTEMPTS, TM_ACKED, TM_NOACK, TM_CCA, TM_DROPPED, TM_RETRIES, TM_BAD,
    TM_STAT_HEAD,       /* M4: status entries written */
    TM_STAT,            /* host: status ring (ST_WORDS per entry; M4 address) */
    TM_SMASK,           /* host: entries - 1 */
    TM_SEED,            /* host: the responses' OFDM scrambler seed (the stage block's word 0) */
    TM_KICKS, TM_STALE, TM_STEPS, TM_GEN_SEEN, TM_STAGED,
    TM_NEXT,            /* M4: the request index the host posts next = tail + the request in work (one word: a
                         * re-attaching host aligns TM_HEAD to it, la9310-wifi docs/PH3_HOST.md 4.3) */
    TM_CAPS,            /* M4: TMC_* (what this M4 publishes; 0 = an M4 older than TM_NEXT) */
    TM_RESTARTS,        /* M4: station restarts seen by the TX manager (the wake sequence) */
    /* (TMF_ATX, la9310-wifi docs/AMPDU_TX.md) */
    TM_ATXDBG = 30,     /* M4: BA records refused | answer-record waits << 16 */
    TM_ASM0 = 32,       /* host: the two A-MPDU assembly buffers (window byte offsets, 64-octet aligned) */
    TM_ASM1,
    TM_ASMSZ,           /* host: their octets */
    TM_BA = 36,         /* host: per TID 2 words: on | buf << 8 | ssn << 16; max A-MPDU octets | max subframes << 24 */
    TM_BAR_GAIN = 52,   /* host: the OFDM 24 Mbit/s gain words (the BlockAckReq), 3 words */
    TM_BAGEN = 55,      /* host: + 1 after a change of TM_BA / TM_BAR_GAIN */
    TM_AMPDUS = 56, TM_AMPDU_MPDUS, TM_BA_OK, TM_BA_NONE, TM_BARS, TM_BAR_OK, TM_MPDU_RETRY, TM_MPDU_DROP,
    /* (ATX2, la9310-wifi docs/W32_ATX2.md; words 64.. are free in the ATX mode: its ring is at 0x2000A000) PPDUs with a
     * prebuilt part, MPDUs out of it, MPDUs put in front of it, parts rebuilt, octets copied while a PPDU was on air /
     * between an answer and the kick, probe PPDUs, MPDU tries at the second rate */
    TM_PB_PPDUS = 64, TM_PB_MPDUS, TM_PB_FRONT, TM_PB_REBUILD, TM_CPY_PRE, TM_CPY_GAP, TM_SOLOS, TM_FALLBACKS,
    TM_GAIN_TAB = 72,   /* host (ATX2): OFDM gain words per HT modulation, BPSK / QPSK / 16-QAM / 64-QAM x 3 (72..83) */
    TM_SOLO_ACKS = 84,  /* M4 (ATX3, la9310-wifi docs/W34_RC3.md): probe solos answered by the AP's ACK */
    TM_BEHIND,          /* M4 (ATX3): MPDUs behind a BA's SSN, taken as delivered */
    TM_TOT_LEN = 86,    /* M4 (ATX3): per MCS 0..7 the running MPDU transmissions in A-MPDUs (86..93) and the acked
                         * ones (94..101) that minstrel_ht's report counts; the host reports their growth each poll */
    TM_TOT_ACK = 94,
    TM_WORDS = 128
};
#define TMF_NOKICK          1u      /* host emulation of the VSPA side (WM_TXSTEP tests): no kick */
#define TMF_RUN             2u      /* the TX task serves the ring */
#define TMF_AMPDU           4u      /* the station image has the Block Ack (STA_AMPDU=1): its blocks too */
#define TM_MAGIC_V          0x4D54344Du
#define TMC_NEXT            1u      /* TM_NEXT is published */
#define TMF_ATX             8u      /* the station image streams own PSDUs and takes a BA (make STA_ATX=1): the ATX mode */
#define TMC_ATX             2u      /* this M4 has the ATX mode (A-MPDU TX) */
#define TMF_NOPB            16u     /* (ATX2) host: no prebuild (A/B) */
#define TMF_NOATX3          32u     /* (ATX3) host: the ATX2 answer rules (A/B, la9310-wifi docs/W34_RC3.md) */
#define TMC_ATX2            4u      /* (ATX2) the prebuild, the two-rate chain (RQ_RATE) and TF_SOLO probes */
#define TMC_ATX3            8u      /* (ATX3) solo ACKs, MPDUs behind a BA SSN delivered, BA-less tries counted by the BAR */

static WmacTxm T;
static WmacTxmIo IO;
static WmacAtxIo AIO;
#ifdef WMAC_HOST_SHIM
#include <string.h>
#else
#include "la9310_edmaAPI.h"
#include "../drivers/edma/la9310_edma.h"
static pvEdmaHandle xTxEdma;
#endif

/* (ATX) window -> window copy of an MPDU into the assembly buffer: one eDMA transfer with 32-B accesses (both ends in
 * host DDR over PCIe; la9310-wifi docs/AMPDU_TX.md 4) */
static void vAtxCopy( const WmacTxmIo * io, uint32_t dst, uint32_t src, uint32_t bytes )
{
#ifdef WMAC_HOST_SHIM
    memmove( ( uint8_t * ) io->win + dst, ( const uint8_t * ) io->win + src, bytes );
#else
    uint32_t i, base = ( uint32_t ) io->win;

    if( xTxEdma )
    {
        edma_tcd_t * tcd = ( edma_tcd_t * ) ( ( edma_channel_info_t * ) xTxEdma )->tcd_addr;
        uint32_t c0 = ulWmacCyc();

        tcd->edma_tcd_saddr = base + src;
        tcd->edma_tcd_attr_soff = ( 5u << 24 ) | ( 5u << 16 ) | 32u;
        tcd->edma_tcd_nbytes = bytes;
        tcd->edma_tcd_slast = 0;
        tcd->edma_tcd_daddr = base + dst;
        tcd->edma_tcd_citer_elink_doff = EDMA_TCD_CITER_ELINKYES_CITER | 32u;
        tcd->edma_tcd_dlastsga = 0;
        dmb();
        tcd->edma_tcd_biter_elink_csr = EDMA_TCD_BITER_ELINKYES_BITER | EDMA_TCD_CSR_START;
        while( !( tcd->edma_tcd_biter_elink_csr & EDMA_TCD_CSR_DONE ) && !IN_32( ( uint32_t * ) EDMA_ERR_REG ) &&
               ( ulWmacCyc() - c0 ) < 3200000u )
        {
        }
        if( ( tcd->edma_tcd_biter_elink_csr & EDMA_TCD_CSR_DONE ) && !IN_32( ( uint32_t * ) EDMA_ERR_REG ) )
        {
            ( void ) io->win[ ( dst + bytes - 4u ) / 4u ];      /* non-posted read behind the posted writes */
            return;
        }
        OUT_32( EDMA_ERR_REG, 0xFFFFFFFFu );
    }
    for( i = 0; i < bytes / 4u; i++ )   /* (no channel / an error: CPU copy, 5 MB/s) */
    {
        io->win[ ( dst / 4u ) + i ] = io->win[ ( src / 4u ) + i ];
    }
#endif
}

/* (ATX) the VSPA's record k: from the M4 RX path's BA note (records in TCMU, wmac_rx.c) or from the host's record log */
int iWmacRxBa( uint32_t k, uint32_t * w ) __attribute__( ( weak ) );
static int iAtxRec( const WmacTxmIo * io, uint32_t k, uint32_t * w )
{
    uint32_t i, base, mask;
    int r = iWmacRxBa ? iWmacRxBa( k, w ) : -2;

    if( r != -2 )
    {
        return r;
    }
    if( ( int32_t ) ( io->win[ WMAC_SB_WIN_OFF / 4u + 2u ] - k ) <= 0 )
    {
        return 0;                       /* (rec_head: not mirrored yet) */
    }
    base = io->win[ 17 ];               /* config words rec_base, rec_mask (la9310-wifi host/kdrv/lak_core.h) */
    mask = io->win[ 19 ];
    for( i = 0; i < 16u; i++ )
    {
        w[ i ] = io->win[ ( base + 64u * ( k & mask ) ) / 4u + i ];
    }
    return 1;
}
static WmacTxmWake xWake;
static volatile uint32_t ulTxRun, ulTxRst, ulTxAgain;
void vWmacRxPoke( void ) __attribute__( ( weak ) );
static TaskHandle_t xTxTask;

static void vKick( void )   /* HOST_VCPU_FLAGS1 bit 0: the next segment refreshes config + TXC (WSP_M4KICK) */
{
    if( TXM[ TM_FLAGS ] & TMF_NOKICK )
    {
        return;
    }
    OUT_32( &VR->host_vcpu_flags1, 1u );
}

static void vPublish( void )
{
    TXM[ TM_TAIL ] = T.tail;
    TXM[ TM_LFSR ] = T.lfsr;
    TXM[ TM_ATTEMPTS ] = T.attempts;
    TXM[ TM_ACKED ] = T.acked;
    TXM[ TM_NOACK ] = T.noack;
    TXM[ TM_CCA ] = T.cca;
    TXM[ TM_DROPPED ] = T.dropped;
    TXM[ TM_RETRIES ] = T.retries;
    TXM[ TM_BAD ] = T.bad;
    TXM[ TM_STAT_HEAD ] = T.stat_head;
    TXM[ TM_KICKS ] = T.kicks;
    TXM[ TM_STALE ] = T.stale;
    TXM[ TM_NEXT ] = ulWmacTxmNext( &T );
    TXM[ TM_RESTARTS ] = ulTxRst;
    if( IO.atx )
    {
        TXM[ TM_AMPDUS ] = T.a.ampdus;
        TXM[ TM_AMPDU_MPDUS ] = T.a.mpdus;
        TXM[ TM_BA_OK ] = T.a.ba_ok;
        TXM[ TM_BA_NONE ] = T.a.ba_none;
        TXM[ TM_BARS ] = T.a.bars;
        TXM[ TM_BAR_OK ] = T.a.bar_ok;
        TXM[ TM_MPDU_RETRY ] = T.a.mpdu_retry;
        TXM[ TM_MPDU_DROP ] = T.a.mpdu_drop;
        TXM[ TM_ATXDBG ] = ( T.a.ba_bad & 0xFFFFu ) | T.a.waits << 16;
        TXM[ TM_PB_PPDUS ] = T.a.pb_ppdus;
        TXM[ TM_PB_MPDUS ] = T.a.pb_mpdus;
        TXM[ TM_PB_FRONT ] = T.a.pb_front;
        TXM[ TM_PB_REBUILD ] = T.a.pb_rebuild;
        TXM[ TM_CPY_PRE ] = T.a.cpy_pre;
        TXM[ TM_CPY_GAP ] = T.a.cpy_gap;
        TXM[ TM_SOLOS ] = T.a.solos;
        TXM[ TM_FALLBACKS ] = T.a.fallbacks;
        TXM[ TM_SOLO_ACKS ] = T.a.solo_acks;
        TXM[ TM_BEHIND ] = T.a.behind;
        {
            uint32_t m;

            for( m = 0; m < 8u; m++ )
            {
                TXM[ TM_TOT_LEN + m ] = T.a.tot_len[ m ];
                TXM[ TM_TOT_ACK + m ] = T.a.tot_ack[ m ];
            }
        }
    }
}

/* the host's configuration (TM_GEN moved): io, the stage block's M4 part */
static void vTakeConfig( void )
{
    IO.ring = ( volatile uint32_t * ) TXM[ TM_RING ];
    IO.rmask = TXM[ TM_RMASK ];
    IO.win = ( volatile uint32_t * ) TXM[ TM_WIN ];
    IO.stat = ( volatile uint32_t * ) TXM[ TM_STAT ];
    IO.smask = TXM[ TM_SMASK ];
    IO.slot_ofdm = TXM[ TM_SLOT ] & 0xFFFFu;
    IO.slot_dsss = TXM[ TM_SLOT ] >> 16;
    IO.atx = 0;
    if( ( TXM[ TM_FLAGS ] & TMF_ATX ) && IO.win && TXM[ TM_ASMSZ ] >= 2048u && IO.rmask < WMAC_ATX_RING_MAX )
    {   /* the ATX mode (la9310-wifi docs/AMPDU_TX.md): A-MPDUs, the PSDU stream, the Retry bit in place */
        AIO.asm_off[ 0 ] = TXM[ TM_ASM0 ];
        AIO.asm_off[ 1 ] = TXM[ TM_ASM1 ];
        AIO.asm_size = TXM[ TM_ASMSZ ];
        AIO.ba = TXM + TM_BA;
        AIO.copy = vAtxCopy;
        AIO.rec = iAtxRec;
        AIO.noatx3 = ( TXM[ TM_FLAGS ] & TMF_NOATX3 ) != 0;
        AIO.gain = TXM + TM_GAIN_TAB;
#ifndef WMAC_HOST_SHIM
        if( !xTxEdma )
        {
            xTxEdma = pEdmaAllocChannel( NULL, NULL );
        }
#endif
        IO.atx = &AIO;
    }
    if( TXM[ TM_STG ] )
    {
        TXM[ TM_STAGED ] = ulWmacTxmStage( ( volatile uint32_t * ) TXM[ TM_STG ], TXM[ TM_SEED ],
                                           ( TXM[ TM_FLAGS ] & TMF_AMPDU ) != 0 );
    }
    if( !T.busy && TXM[ TM_LFSR ] )
    {
        T.lfsr = TXM[ TM_LFSR ];        /* (the host's seed; the M4 publishes the running state there) */
    }
    TXM[ TM_GEN_SEEN ] = TXM[ TM_GEN ];
}

static void vWmacTxStep( void )
{
    if( TXM[ TM_MAGIC ] != TM_MAGIC_V )
    {
        return;
    }
    if( TXM[ TM_GEN ] != TXM[ TM_GEN_SEEN ] )
    {
        vTakeConfig();
    }
    if( !IO.win )
    {
        return;
    }
    TXM[ TM_STEPS ]++;
    {
        uint32_t r = ulWmacTxmStep( &T, &IO, TXM[ TM_HEAD ] ), n = 0, c0;

        while( r == 2 && n++ < 8u )
        {   /* (ATX) the answer's record is mirrored right behind the status block: a few us */
            c0 = ulWmacCyc();
            while( ( ulWmacCyc() - c0 ) < 320u )
            {
            }
            r = ulWmacTxmStep( &T, &IO, TXM[ TM_HEAD ] );
        }
        if( r == 1 )
        {
            vKick();
        }
        if( r != 2 && IO.atx && !( TXM[ TM_FLAGS ] & TMF_NOPB ) )
        {   /* (ATX2) the next A-MPDU's new MPDUs while this PPDU is on air, one at a time (the RX task, same
             * priority, gets the CPU between two copies); it stops when the answer is there */
            while( ulWmacAtxPre( &T, &IO, 1 ) )
            {
                taskYIELD();
            }
        }
        ulTxAgain = r == 2;     /* (the RX task has not taken it: the task lets it run, then steps again) */
    }
    vPublish();
}

/* the loader's (re)start hook (wmac_ld.c, before the wake): TXC SEQ 0, the attempt in work goes out again after it */
void vWmacTxRestart( void )
{
    if( IO.win )
    {
        vWmacTxmReset( &T, &IO );
    }
    ulTxRst++;
}

/* the loader, after the wake: the TX task re-issues the attempt in work now, not on its 2-tick timeout (st_head of the
 * restarted image may not have moved; la9310-wifi docs/PH3_HOST.md 4.1). The restart sequence in the idle hook's wake
 * covers a notify that comes before the task waits. */
void vWmacTxWake( void )
{
    if( ulTxRun && xTxTask )
    {
        xTaskNotifyGive( xTxTask );
    }
}

/* ---- WM_TXT: the M4's share of the TX turnaround, under load, at the MAC task's priority ----
 * Loop: kick (a3 word on mailbox 1) -> the VSPA's answer -> AVI ISR (stamp, notify) -> this task wakes -> builds the
 * next attempt (PHY header words of a rotating rate / length set + backoff draw, into a TCMU TXC block) -> waits a2
 * cycles -> kicks again. RES: 0..4 kick -> answer, 5..9 answer -> task running, 10..14 build, 15..19 answer -> next
 * kick ready (= the M4's turnaround), 20 timeouts, 21 answers with an unexpected word, 24..31 histogram of the
 * turnaround, 32..39 histogram of kick -> answer, 40 last answer msb, 41 lsb */
static volatile uint32_t ulTxWait, ulTxAnsCyc;
static volatile uint32_t ulTxCmdDone, ulTxCmdRes;

void vWmacTxMbox1Isr( uint32_t msb, uint32_t lsb, uint32_t now )
{
    BaseType_t hp = pdFALSE;

    ( void ) msb;
    ( void ) lsb;
    if( ulTxWait && xTxTask )
    {
        ulTxWait = 0;
        ulTxAnsCyc = now;
        vTaskNotifyGiveFromISR( xTxTask, &hp );
        portYIELD_FROM_ISR( hp );
    }
}

static void vS( uint32_t base, uint32_t v )
{
    uint32_t lo;

    if( RES[ base ] == 0 || v < RES[ base + 1 ] )
    {
        RES[ base + 1 ] = v;
    }
    if( v > RES[ base + 2 ] )
    {
        RES[ base + 2 ] = v;
    }
    lo = RES[ base + 3 ] + v;
    if( lo < RES[ base + 3 ] )
    {
        RES[ base + 4 ]++;
    }
    RES[ base + 3 ] = lo;
    RES[ base ]++;
}

static void vH( uint32_t base, uint32_t v )     /* < 512, 1k, 2k, 4k, 8k, 16k, 32k, >= 32k cycles */
{
    uint32_t b = 0, lim = 512;

    while( b < 7 && v >= lim )
    {
        b++;
        lim <<= 1;
    }
    RES[ base + b ]++;
}

static const uint32_t ulTxtRate[ 10 ] = { 0xB, 0xF, 0xA, 0xE, 0x9, 0xD, 0x8, 0xC, 1, 2 };
static const uint32_t ulTxtLen[ 4 ] = { 14, 100, 1000, 1540 };

static void vTxt( void )
{
    uint32_t n = CMD[ 1 ], gap = CMD[ 2 ], msb = CMD[ 3 ] ? CMD[ 3 ] : KICK_MSB, tmo = CMD[ 4 ] ? CMD[ 4 ] : 3200000u;
    uint32_t i, t_kick, t_ans, t_run, t_done, lfsr = 0xACE1u, seq = 1;
    volatile uint32_t * c = ( volatile uint32_t * ) ( WMAC_TXM_OUT + 0x800u );  /* scratch TXC */
    uint32_t rq[ RQ_WORDS ];
    struct avi_mbox m;

    for( i = 0; i < RQ_WORDS; i++ )
    {
        rq[ i ] = 0;
    }
    rq[ RQ_MAGIC ] = RQ_MAGIC_V;
    rq[ RQ_RLIM ] = 7;
    rq[ RQ_CW ] = 15u | 1023u << 16;
    rq[ RQ_OFF0 ] = 0x1000;
    rq[ RQ_OFF1 ] = 0x1800;
    if( pAviHndlr )
    {
        while( pdPASS == xQueueReceive( pAviHndlr->VspaToCm4QMbox1, &m, 0 ) )
        {
        }
    }
    ulTaskNotifyTake( pdTRUE, 0 );
    for( i = 0; i < n; i++ )
    {
        ulTxWait = 1;
        t_kick = ulWmacCyc();
        OUT_32( &VR->host_out_1_msb, msb );
        dmb();
        OUT_32( &VR->host_out_1_lsb, seq );
        if( !ulTaskNotifyTake( pdTRUE, 1 + tmo / 245760u ) )
        {
            ulTxWait = 0;
            RES[ 20 ]++;
            vTaskDelay( 1 );
            continue;
        }
        t_run = ulWmacCyc();
        t_ans = ulTxAnsCyc;
        if( ( msb >> 24 ) == 0x0A ? ( ulWmacMb1Lsb != 1u ) : ( ulWmacMb1Msb != 0 || ulWmacMb1Lsb != 0 ) )
        {   /* ping: (tag, 1); any other opcode of today's image: (0, 0) */
            RES[ 21 ]++;
        }
        RES[ 40 ] = ulWmacMb1Msb;
        RES[ 41 ] = ulWmacMb1Lsb;
        /* the next attempt: a real build (rotating rate / length / retry) */
        {
            uint32_t r = ulTxtRate[ i % 10 ];

            rq[ RQ_FLAGS ] = ( r < 3 ) ? TF_DSSS | TF_NEED_ACK : TF_NEED_ACK;
            rq[ RQ_RATE ] = r;
            rq[ RQ_LEN ] = ulTxtLen[ ( i / 10 ) & 3 ];
            rq[ RQ_SEED ] = ( i * 37u ) & 0x7Fu;
            seq++;
            {
                static WmacTxm x;
                WmacTxmIo io = { 0, 0, c - WMAC_TXC_WIN_OFF / 4u, 0, 0, 0, 0 };

                for( uint32_t k = 0; k < RQ_WORDS; k++ )
                {
                    x.rq[ k ] = rq[ k ];
                }
                x.att = i & 1u;
                x.cw = 15u << ( i & 3 );
                x.lfsr = lfsr;
                ( void ) ulWmacTxmBuild( &x, &io );
                lfsr = x.lfsr;
            }
        }
        t_done = ulWmacCyc();
        vS( 0, t_ans - t_kick );
        vH( 32, t_ans - t_kick );
        vS( 5, t_run - t_ans );
        vS( 10, t_done - t_run );
        vS( 15, t_done - t_ans );
        vH( 24, t_done - t_ans );
        if( gap >= 245760u )
        {
            vTaskDelay( gap / 245760u );
        }
        else
        {
            while( ( ulWmacCyc() - t_done ) < gap )
            {
            }
        }
        if( ( i & 255 ) == 255 && gap < 245760u )
        {
            vTaskDelay( 1 );    /* let priority 1 (the command task, the console) run between batches */
        }
    }
    if( pAviHndlr )
    {
        while( pdPASS == xQueueReceive( pAviHndlr->VspaToCm4QMbox1, &m, 0 ) )
        {
        }
    }
}

/* WM_TXSELF: the parameter blocks of a1 cases (rate set x lengths 1..) into WMAC_TXM_OUT for a host compare:
 * per case 16 words: rate, flags, octets, n, blk[0..6], plcp[0..5] -> words 0..3, 4..10, 11..15 (+ plcp[5] = blk[5]) */
static uint32_t ulTxSelf( void )
{
    volatile uint32_t * o = ( volatile uint32_t * ) WMAC_TXM_OUT;
    uint32_t n = CMD[ 1 ] > 128 ? 128 : CMD[ 1 ], i, k, blk[ 8 ], plcp[ 6 ], r, len, sh, v;

    for( i = 0; i < n; i++ )
    {
        r = ulTxtRate[ i % 10 ];
        sh = ( r == 2 ) && ( i & 16 );
        len = 1u + ( ( i * 97u ) % 1600u );
        for( k = 0; k < 8; k++ )
        {
            blk[ k ] = 0;
        }
        for( k = 0; k < 6; k++ )
        {
            plcp[ k ] = 0;
        }
        v = ( r < 3 ) ? ulWtpDsss( r, sh, len, blk, plcp ) : ulWtpOfdm( r, len, i & 0x7F, blk );
        o[ 16 * i + 0 ] = r;
        o[ 16 * i + 1 ] = sh;
        o[ 16 * i + 2 ] = len;
        o[ 16 * i + 3 ] = v;
        for( k = 0; k < 7; k++ )
        {
            o[ 16 * i + 4 + k ] = blk[ k ];
        }
        for( k = 0; k < 5; k++ )
        {
            o[ 16 * i + 11 + k ] = plcp[ k ];
        }
    }
    RES[ 0 ] = n;
    return 0;
}

/* ---- WM_SBLAT: the M4's notice latency for a VSPA status-block write into TCMU (idle hook) ---- */
static volatile uint32_t * volatile pSbl;
static volatile uint32_t ulSblLast, ulSblN;

void vWmacTxIdle( uint32_t now )
{
    volatile uint32_t * p = pSbl;
    uint32_t v;

    /* the TX manager's wake: a new answer in the status block (st_head), a new request, a new host generation or a
     * station restart; one compare each (wmac_txm.c ulWmacTxmWake: no input can cancel another) */
    if( ulTxRun && IO.win && xTxTask )
    {
        if( ulWmacTxmWake( &xWake, IO.win[ WMAC_SB_WIN_OFF / 4u + SB_ST_HEAD ], TXM[ TM_HEAD ], TXM[ TM_GEN ], ulTxRst ) )
        {
            xTaskNotifyGive( xTxTask );
        }
    }
    if( !p )
    {
        return;
    }
    v = *p;
    if( v != ulSblLast )
    {
        ulSblLast = v;
        if( ulSblN < WMAC_SBL_MAX )
        {
            volatile uint32_t * b = ( volatile uint32_t * ) WMAC_SBL_BUF;

            b[ 2 * ulSblN ] = now;
            b[ 2 * ulSblN + 1 ] = v;
            ulSblN++;
        }
    }
}

static uint32_t ulSbLat( void )
{
    TickType_t t0;

    if( CMD[ 1 ] < WMAC_TCMU_BASE || CMD[ 1 ] >= WMAC_HEAP_TCMU || ( CMD[ 1 ] & 3 ) )
    {
        return 1;
    }
    ulSblN = 0;
    ulSblLast = *( volatile uint32_t * ) CMD[ 1 ];
    dmb();
    pSbl = ( volatile uint32_t * ) CMD[ 1 ];
    t0 = xTaskGetTickCount();
    while( ( xTaskGetTickCount() - t0 ) < CMD[ 2 ] && ulSblN < WMAC_SBL_MAX )
    {
        vTaskDelay( 1 );
    }
    pSbl = 0;
    RES[ 0 ] = ulSblN;
    return 0;
}

static volatile uint32_t ulTxtReq;

static void vTxTask( void * pv )
{
    ( void ) pv;
    for( ;; )
    {
        ( void ) ulTaskNotifyTake( pdTRUE, ulTxRun ? 2u : portMAX_DELAY );     /* (2 ticks: a lost wake costs 1.5 ms) */
        if( ulTxtReq )
        {
            ulTxtReq = 0;
            vTxt();
            ulTxCmdRes = 0;
            dmb();
            ulTxCmdDone = 1;
            continue;
        }
        ulTxRun = ( TXM[ TM_FLAGS ] & TMF_RUN ) != 0;
        if( ulTxRun )
        {
            vWmacTxStep();
            if( ulTxAgain )
            {   /* (ATX) the BA's record is the RX task's next one: wake it, give it the CPU, step again */
                ulTxAgain = 0;
                if( vWmacRxPoke )
                {
                    vWmacRxPoke();
                }
                xTaskNotifyGive( xTxTask );
                vTaskDelay( 0 );
            }
        }
    }
}

uint32_t ulWmacTxCmd( uint32_t op )
{
    switch( op )
    {
        case WM_TXT:
            if( !xTxTask || ulTxRun )
            {
                return 2;
            }
            ulTxCmdDone = 0;
            ulTxtReq = 1;
            xTaskNotifyGive( xTxTask );
            while( !ulTxCmdDone )
            {
                vTaskDelay( 1 );
            }
            return ulTxCmdRes;
        case WM_TXSELF: return ulTxSelf();
        case WM_SBLAT: return ulSbLat();
        case WM_TXSTEP:     /* a1 single steps of the TX manager on the TXM block's window (TMF_NOKICK: the host plays
                             * the VSPA in TCMU); with TMF_RUN set it only (re)starts the task's service */
            if( TXM[ TM_MAGIC ] != TM_MAGIC_V || !TXM[ TM_WIN ] )
            {
                return 1;
            }
            if( TXM[ TM_FLAGS ] & TMF_RUN )
            {
                ulTxRun = 1;
                xTaskNotifyGive( xTxTask );
                return 0;
            }
            {
                uint32_t i;

                for( i = 0; i < ( CMD[ 1 ] ? CMD[ 1 ] : 1u ); i++ )
                {
                    vWmacTxStep();
                }
                RES[ 0 ] = T.busy | T.att << 8;
                RES[ 1 ] = T.seq;
                RES[ 2 ] = T.cw;
                RES[ 3 ] = T.lfsr;
            }
            return 0;
        default: return 0xFF;
    }
}

void vWmacTxInit( void )
{
    int i;

    for( i = 0; i < TM_WORDS; i++ )
    {
        TXM[ i ] = 0;
    }
    vWmacTxmInit( &T, 0xACE1u );
    TXM[ TM_CAPS ] = TMC_NEXT | TMC_ATX | TMC_ATX2 | TMC_ATX3;
    if( xTaskCreate( vTxTask, "wmtx", configMINIMAL_STACK_SIZE * 2, NULL, WMAC_TX_PRIORITY, &xTxTask ) != pdPASS )
    {
        xTxTask = 0;
    }
}

#endif /* LA9310_WIFI_MAC */
