/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * la9310-wifi: the M4 TX manager (draft) and its measurements (la9310-wifi docs/M4_LOADER.md 5-6, VSPA_2KB_PLAN.md 7
 * "TX manager (M5)", owner decisions 1 and 2 of 2026-11-27).
 *
 * Split: the M4 owns the TX queue, the backoff draw (LFSR & CW), CW doubling, the retry decision and the PHY header
 * words (wmac_txphy.c); the VSPA keeps CCA, the slot countdown, the PHY, ACK / CTS and the ACK wait. One TX command
 * per ATTEMPT (the WMAC_M4TX draft of kernels/wifi_mac/src/wmac.sx): the M4 writes it next to the config words that the
 * VSPA refreshes every 16 segments (102 us) and kicks the refresh with mailbox-1 opcode 0x4B (WMAC_M4KICK draft); the
 * VSPA answers the attempt in its status block (word 12 = result | SEQ << 8, word 15 = level, st_head + 1).
 *
 * The VSPA side of this interface exists only as linked drafts (r2k_merge); today's image answers 0x4B with (0, 0).
 * So the TX manager below is compiled, unit-tested on the host (tools/m4ld/test_txphy.py) and driven by WM_TXT with
 * today's image only as far as the mailbox round trip goes: WM_TXT measures the M4's share of the TX turnaround
 * under load (VSPA answer -> ISR -> MAC task -> next attempt built -> kick).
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

#define CMD                 ( ( volatile uint32_t * ) ( WMAC_TCMU_BASE + WMAC_CMD_OFF ) )
#define RES                 ( ( volatile uint32_t * ) ( WMAC_TCMU_BASE + WMAC_RES_OFF ) )
#define TXM                 ( ( volatile uint32_t * ) ( WMAC_TCMU_BASE + WMAC_TXM_OFF ) )
#define VR                  ( ( struct vspa_regs * ) VSPA_BASE_ADDR )

/* ---- the TX command (TXC, 32 words; the VSPA's wmac_rq with -DWMAC_M4TX -DWTF_M4PAR) ---- */
enum {
    TXC_MAGIC = 0,      /* 0x51525854 "TXRQ" */
    TXC_SEQ = 1,        /* attempt sequence (M4, free running, != 0): the VSPA takes a command once per new SEQ */
    TXC_FLAGS = 2,      /* TF_NEED_ACK 1, TF_DSSS 2, TF_CCA 4 */
    TXC_REM = 3,        /* backoff in samples (B x slot), drawn by the M4 */
    TXC_OFF0 = 8,       /* window byte offset of THIS attempt's PSDU (first copy, or the Retry-bit copy) */
    TXC_N0 = 9,         /* (WMAC_M4TXJ) the PSDU job's bytes | WJ_DESC: 8-byte multiple incl. PLCP room + zero pad */
    TXC_GAIN = 12,      /* 12..14: OFDM gain words w1..w3 (kernels/wifi_tx doc 2.1) */
    TXC_PAR = 16,       /* 16..22: the parameter block (wmac_txphy.h: 7 OFDM / 6 DSSS words) */
    TXC_WORDS = 32
};
#define TXC_MAGIC_V         0x51525854u
#define TF_NEED_ACK         1u
#define TF_DSSS             2u
#define TF_CCA              4u
#define WJ_DESC             0x40000u
#define WSTA_PSDU_MAX       1940u
#define SB_ST_HEAD          1u
#define SB_TXRES            12u
#define SB_TXLVL            15u
#define S_ACKED             1u
#define S_NOACK             2u
#define S_CCA_TO            3u
#define S_DROPPED           4u
#define KICK_MSB            0x4B000000u

extern struct avi_hndlr * pAviHndlr;

/* ---- host -> M4 TX request (16 words in a TCMU ring; the PSDU copies stay in the host's TX slot) ---- */
enum {
    RQ_MAGIC = 0,       /* 0x51545834 "4TXQ" | nothing else */
    RQ_FLAGS,           /* TF_* | short preamble << 8 */
    RQ_RATE,            /* OFDM: the PLCP RATE code; DSSS: 1 / 2 */
    RQ_LEN,             /* PSDU octets incl. FCS */
    RQ_OFF0, RQ_OFF1,   /* window byte offsets of the PSDU (first) and its Retry-bit copy (0 = none) */
    RQ_RLIM,            /* transmissions allowed */
    RQ_CW,              /* CWmin | CWmax << 16 (2^k - 1) */
    RQ_SEED,            /* OFDM scrambler seed (7 bits) */
    RQ_COOKIE,
    RQ_GAIN,            /* 10..12 OFDM gain words */
    RQ_WORDS = 16
};
#define RQ_MAGIC_V          0x51545834u

/* TXM block words (host <-> M4) */
enum {
    TM_MAGIC = 0, TM_GEN, TM_FLAGS, TM_RING, TM_RMASK, TM_HEAD, TM_TAIL, TM_CMD, TM_SB, TM_SLOT, TM_LFSR,
    TM_ATTEMPTS, TM_ACKED, TM_NOACK, TM_CCA, TM_DROPPED, TM_RETRIES, TM_BAD, TM_STAT_HEAD, TM_STAT,
    TM_WORDS = 128
};

/* the TX manager's state (one request in work; the VSPA has at most one attempt) */
static struct
{
    uint32_t rq[ RQ_WORDS ];
    uint32_t busy, att, cw, seq, sth, lfsr;
} T;

static uint32_t ulSlotSamples( uint32_t flags )
{
    return ( flags & TF_DSSS ) ? 400u : 180u;   /* 20 us long slot / 9 us (20 MSps samples), IFS_DSSS / IFS_ERP */
}

/* build the attempt's command into c[] (TXC_WORDS); returns 0 or an error */
static uint32_t ulTxBuild( const uint32_t * rq, uint32_t att, uint32_t cw, uint32_t seq, uint32_t * lfsr,
                           volatile uint32_t * c )
{
    uint32_t blk[ 8 ], plcp[ WTP_PLCP_WORDS ], n, i, fl = rq[ RQ_FLAGS ] & 7u, b, nb;

    for( i = 0; i < 8; i++ )
    {
        blk[ i ] = 0;
    }
    if( fl & TF_DSSS )
    {
        n = ulWtpDsss( rq[ RQ_RATE ], ( rq[ RQ_FLAGS ] >> 8 ) & 1u, rq[ RQ_LEN ], blk, plcp );
        nb = ( 4u * WTP_PLCP_WORDS + rq[ RQ_LEN ] + 7u ) & ~7u;
    }
    else
    {
        n = ulWtpOfdm( rq[ RQ_RATE ], rq[ RQ_LEN ], rq[ RQ_SEED ], blk );
        nb = ( rq[ RQ_LEN ] + 4u * 9u + 7u ) & ~7u;     /* + the 9 zero words the FECU reads behind the PSDU */
    }
    if( !n || rq[ RQ_LEN ] > WSTA_PSDU_MAX )
    {
        return 1;
    }
    *lfsr = ulWtpLfsr( *lfsr );
    b = ( *lfsr & cw ) * ulSlotSamples( fl );           /* B = LFSR & CW, REM = B x slot (wmac.sx backoff) */
    c[ TXC_FLAGS ] = fl;
    c[ TXC_REM ] = b;
    c[ TXC_OFF0 ] = ( att && rq[ RQ_OFF1 ] ) ? rq[ RQ_OFF1 ] : rq[ RQ_OFF0 ];
    c[ TXC_N0 ] = nb | WJ_DESC;
    for( i = 0; i < 3; i++ )
    {
        c[ TXC_GAIN + i ] = rq[ RQ_GAIN + i ];
    }
    for( i = 0; i < 7; i++ )
    {
        c[ TXC_PAR + i ] = blk[ i ];
    }
    c[ TXC_MAGIC ] = TXC_MAGIC_V;
    dmb();
    c[ TXC_SEQ ] = seq;     /* last: a new SEQ is the VSPA's "take it" */
    return 0;
}

static void vKick( uint32_t seq )   /* mailbox-1 opcode 0x4B: refresh the config + TX command at the next segment */
{
    if( TXM[ TM_FLAGS ] & 1u )
    {
        return;     /* host emulation of the VSPA side (WM_TXSTEP tests): no kick */
    }
    OUT_32( &VR->host_out_1_msb, KICK_MSB );
    dmb();
    OUT_32( &VR->host_out_1_lsb, seq );
}

/* The TX manager's step (draft; needs the VSPA's WMAC_M4TX image): called by the MAC task after every status-block
 * change and every new request. sb = the status block (TCMU in the target layout), c = the TXC block. */
static void vWmacTxStep( volatile uint32_t * sb, volatile uint32_t * c )
{
    volatile uint32_t * ring = ( volatile uint32_t * ) TXM[ TM_RING ];
    uint32_t res, i;

    if( T.busy && sb[ SB_ST_HEAD ] != T.sth )
    {
        T.sth = sb[ SB_ST_HEAD ];
        res = sb[ SB_TXRES ];
        if( ( res >> 8 ) == ( T.seq & 0xFFFFFFu ) )     /* this attempt's answer */
        {
            res &= 0xFF;
            TXM[ TM_ATTEMPTS ]++;
            if( res == S_NOACK && T.att + 1u < T.rq[ RQ_RLIM ] )
            {
                T.att++;
                TXM[ TM_RETRIES ]++;
                T.cw = 2u * T.cw + 1u;                  /* CW = min(2 CW + 1, CWmax) */
                if( T.cw > ( T.rq[ RQ_CW ] >> 16 ) )
                {
                    T.cw = T.rq[ RQ_CW ] >> 16;
                }
                T.seq++;
                if( ulTxBuild( T.rq, T.att, T.cw, T.seq, &T.lfsr, c ) == 0 )
                {
                    vKick( T.seq );
                    return;
                }
                res = S_DROPPED;
            }
            /* final: one status per request (cookie | result | attempts) into the status ring */
            {
                volatile uint32_t * st = ( volatile uint32_t * ) TXM[ TM_STAT ];
                uint32_t h = TXM[ TM_STAT_HEAD ];

                if( st )
                {
                    st[ 2 * ( h & 15u ) ] = T.rq[ RQ_COOKIE ];
                    st[ 2 * ( h & 15u ) + 1 ] = res | ( T.att + 1u ) << 8 | sb[ SB_TXLVL ] << 16;
                    dmb();
                }
                TXM[ TM_STAT_HEAD ] = h + 1u;
            }
            TXM[ res == S_ACKED ? TM_ACKED : res == S_NOACK ? TM_NOACK : res == S_CCA_TO ? TM_CCA : TM_DROPPED ]++;
            T.busy = 0;
            TXM[ TM_TAIL ]++;
        }
    }
    if( !T.busy && ring && TXM[ TM_HEAD ] != TXM[ TM_TAIL ] )
    {
        volatile uint32_t * q = ring + RQ_WORDS * ( TXM[ TM_TAIL ] & TXM[ TM_RMASK ] );

        for( i = 0; i < RQ_WORDS; i++ )
        {
            T.rq[ i ] = q[ i ];
        }
        if( T.rq[ RQ_MAGIC ] != RQ_MAGIC_V || T.rq[ RQ_RLIM ] == 0 )
        {
            TXM[ TM_BAD ]++;
            TXM[ TM_TAIL ]++;
            return;
        }
        T.att = 0;
        T.cw = T.rq[ RQ_CW ] & 0xFFFFu;
        T.seq++;
        if( ulTxBuild( T.rq, 0, T.cw, T.seq, &T.lfsr, c ) )
        {
            TXM[ TM_BAD ]++;
            TXM[ TM_TAIL ]++;
            return;
        }
        T.sth = sb[ SB_ST_HEAD ];
        T.busy = 1;
        vKick( T.seq );
    }
}

/* ---- WM_TXT: the M4's share of the TX turnaround, under load, at the MAC task's priority ----
 * Loop: kick (a3 word on mailbox 1) -> the VSPA's answer -> AVI ISR (stamp, notify) -> this task wakes -> builds the
 * next attempt (PHY header words of a rotating rate / length set + backoff draw, into a TCMU TXC block) -> waits a2
 * cycles -> kicks again. RES: 0..4 kick -> answer, 5..9 answer -> task running, 10..14 build, 15..19 answer -> next
 * kick ready (= the M4's turnaround), 20 timeouts, 21 answers with an unexpected word, 24..31 histogram of the
 * turnaround, 32..39 histogram of kick -> answer, 40 last answer msb, 41 lsb */
static TaskHandle_t xTxTask;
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
            ( void ) ulTxBuild( rq, i & 1u, 15u << ( i & 3 ), seq, &lfsr, c );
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

static void vTxTask( void * pv )
{
    ( void ) pv;
    for( ;; )
    {
        ulTaskNotifyTake( pdTRUE, portMAX_DELAY );
        vTxt();
        ulTxCmdRes = 0;
        dmb();
        ulTxCmdDone = 1;
    }
}

uint32_t ulWmacTxCmd( uint32_t op )
{
    switch( op )
    {
        case WM_TXT:
            if( !xTxTask )
            {
                return 2;
            }
            ulTxCmdDone = 0;
            xTaskNotifyGive( xTxTask );
            while( !ulTxCmdDone )
            {
                vTaskDelay( 1 );
            }
            return ulTxCmdRes;
        case WM_TXSELF: return ulTxSelf();
        case WM_SBLAT: return ulSbLat();
        case WM_TXSTEP:     /* one TX manager step against TXM[TM_SB] / TXM[TM_CMD] (TCMU), a1 times */
            if( TXM[ TM_MAGIC ] != 0x4D54344Du || !TXM[ TM_SB ] || !TXM[ TM_CMD ] )
            {
                return 1;
            }
            {
                uint32_t i;

                for( i = 0; i < ( CMD[ 1 ] ? CMD[ 1 ] : 1u ); i++ )
                {
                    vWmacTxStep( ( volatile uint32_t * ) TXM[ TM_SB ], ( volatile uint32_t * ) TXM[ TM_CMD ] );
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
    T.lfsr = 0xACE1u;
    if( xTaskCreate( vTxTask, "wmtx", configMINIMAL_STACK_SIZE * 2, NULL, WMAC_TX_PRIORITY, &xTxTask ) != pdPASS )
    {
        xTxTask = 0;
    }
}

#endif /* LA9310_WIFI_MAC */
