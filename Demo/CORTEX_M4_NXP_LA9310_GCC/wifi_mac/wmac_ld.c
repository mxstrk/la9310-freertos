/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * la9310-wifi: the M4 as the station image's loader and supervisor (la9310-wifi docs/M4_LOADER.md, VSPA_2KB_PLAN.md 7).
 *
 * The VSPA's program memory is loaded once by the vendor path (la9310shiva at boot, or the host's runtime load) and is
 * never rewritten. What this file reloads is the station's DATA memory: the .vdram / .idram images that the post-link
 * tool (la9310-wifi tools/m4ld/m4ld_post.py) extracted from the .eld and staged in host DDR, plus the start words of
 * the control block. Life cycle of one start:
 *
 *   park    M4 -> VSPA mailbox 1 0x10000000 (DONE_SWRESET); the image answers (0, 1) on mailbox 1 and executes `done`
 *           with its entry at _start;
 *   abort   every DMA channel aborted, the DMA status words cleared, the IPPU aborted (what main's dmac_reset and the
 *           host's runtime load do; here before the reload, with whatever the image left queued);
 *   load    the VSPA's own DMA engine, programmed by the M4 on channel LD_CHAN (7: the host loader's channel, see
 *           read_probe.py LOAD_CHAN), pulls each section from its EP address into DMEM; .bss is zeroed by M4 stores
 *           (LD_F_BSS), then the image's store pairs (LD_IMG_N / LD_IMG_EP) and the start words are written by M4
 *           stores - the core is parked, nothing else masters DMEM. A -DWSTA_LDIMG=1 station (la9310-wifi
 *           docs/LDIMG.md) has no init code: its start state is this image, the post-link tool's blob with the image
 *           words patched in plus the pairs of the words that live in .bss (m4ld_post.py image --target board);
 *   wake    any mailbox word starts the core at _start (crt0, main); the image's boot handshake answers the wake word
 *           (ping 0x0A -> (tag, 1)) on mailbox 1;
 *   check   the status block in host DDR (window + 0x80, the VSPA's mirror: read by the M4 over PCIe, never VSPA DMEM
 *           while it runs) must show a moving rx index (nw) within LD_CHK_CYC.
 *
 * One-shot station (LD_F_1SHOT, la9310-wifi docs/PH2B.md, VSPA_2KB_PLAN.md A1 / N / M / S, image tag 0x57530022): the
 * start parameters (LD_PAR: ctrl = RUN | IQSWAP | RX | TX, rx_index, tx_lead, seed, ddr_base, tx_dc) are the ONLY way the
 * station learns what to run -- it arms TX and then the RX stream once, at its start; it has no run-time on / off. Every
 * mailbox word after its boot answer parks it (no ping, no kick: WM_MBOX and WM_TXT are refused); its park switches only
 * the AXIQ FIFOs off, so the abort is mandatory before the load (ulLoad refuses otherwise). A stop, a new start
 * parameter and a stall recovery are all one restart: park + abort + load + wake + check (WM_LD_RESTART, ~0.4 ms on
 * silicon, docs/M4_LOADER.md 3). The vendor load path leaves such an image holding (RUN clear): the first restart starts it.
 *
 * Hazard rule (docs/SILICON_PRIMS_BG.md 2): the M4 touches VSPA DMEM only between its own park answer and its own wake
 * word (ulParked). Every other access in this file is a VSPA IP register (CCSR) or host memory.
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

#define CMD                 ( ( volatile uint32_t * ) ( WMAC_TCMU_BASE + WMAC_CMD_OFF ) )
#define LDD                 ( ( volatile uint32_t * ) ( WMAC_TCMU_BASE + WMAC_LDD_OFF ) )
#define LDS                 ( ( volatile uint32_t * ) ( WMAC_TCMU_BASE + WMAC_LDS_OFF ) )
#define LOG                 ( ( volatile uint32_t * ) WMAC_LD_LOG )
#define VR                  ( ( struct vspa_regs * ) VSPA_BASE_ADDR )
#define DMEM( a )           ( *( volatile uint32_t * ) ( WMAC_VSPA_DMEM + ( a ) ) )

#define PARK_MSB            0x10000000u
#define SB_NW               3u
#define IPPURC_ABORT        ( 1u << 29 )

extern struct avi_hndlr * pAviHndlr;

static volatile uint32_t ulParked;  /* 1 from our park answer to our wake word: the only time DMEM is ours */
static volatile uint32_t ulAborted; /* 1 once the DMA channels were aborted since our park answer */

uint32_t ulWmacLdOneShot( void )
{
    return ( LDD[ LD_MAGIC ] == WMAC_LDD_MAGIC && ( LDD[ LD_FLAGS ] & LD_F_1SHOT ) ) ? 1u : 0u;
}

static void vSt( uint32_t base, uint32_t v )   /* LDS[base]: n, min, max, sum lo, sum hi */
{
    uint32_t lo;

    if( LDS[ base ] == 0 || v < LDS[ base + 1 ] )
    {
        LDS[ base + 1 ] = v;
    }
    if( v > LDS[ base + 2 ] )
    {
        LDS[ base + 2 ] = v;
    }
    lo = LDS[ base + 3 ] + v;
    if( lo < LDS[ base + 3 ] )
    {
        LDS[ base + 4 ]++;
    }
    LDS[ base + 3 ] = lo;
    LDS[ base ]++;
}

/* one word to the VSPA on mailbox 1, wait for its answer (the AVI ISR stamps it). 0 = answered. */
static int iMb1( uint32_t msb, uint32_t lsb, uint32_t tmo, uint32_t * lat )
{
    struct avi_mbox m;
    uint32_t s0, t0;

    if( pAviHndlr )
    {
        while( pdPASS == xQueueReceive( pAviHndlr->VspaToCm4QMbox1, &m, 0 ) )
        {
        }
    }
    s0 = ulWmacMb1Seen;
    t0 = ulWmacCyc();
    OUT_32( &VR->host_out_1_msb, msb );
    dmb();
    OUT_32( &VR->host_out_1_lsb, lsb );
    while( ulWmacMb1Seen == s0 && ( ulWmacCyc() - t0 ) < tmo )
    {
    }
    if( ulWmacMb1Seen == s0 )
    {
        return -1;
    }
    *lat = ulWmacMb1Cyc - t0;
    return 0;
}

static uint32_t ulPark( void )
{
    uint32_t lat = 0, k;

    if( ulParked )
    {
        return 0;   /* parked by us already: another word would wake it at _start (la9310-wifi W26_LD_BOARD) */
    }
    LDS[ LS_STATUS0 ] = IN_32( &VR->vspa_status );
    for( k = 0; ; k++ )
    {
        if( iMb1( PARK_MSB, 0, LDD[ LD_PARK_CYC ] ? LDD[ LD_PARK_CYC ] : 3200000u, &lat ) )
        {
            LDS[ LS_W_PARK ]++;
            return 1;
        }
        LDS[ LS_PARK_CYC ] = lat;
        LDS[ LS_PARK_MSB ] = ulWmacMb1Msb;
        LDS[ LS_PARK_LSB ] = ulWmacMb1Lsb;
        if( ulWmacMb1Msb == 0 && ulWmacMb1Lsb == 1 )
        {
            break;
        }
        /* (tag, 1) is the boot answer of a park-only image: the core had been parked by someone else (a host
           DONE_SWRESET, la9310shiva) and our word woke it at _start. It runs (or holds) now: the next word parks it. */
        if( k == 0 && ulWmacMb1Msb == LDD[ LD_TAG ] && ulWmacMb1Lsb == 1 )
        {
            continue;
        }
        LDS[ LS_W_PARK ]++;
        return 2;   /* not the park answer: the core runs on */
    }
    {
        uint32_t t0 = ulWmacCyc(), w = LDD[ LD_SETTLE_CYC ] ? LDD[ LD_SETTLE_CYC ] : 3200u;

        while( ( ulWmacCyc() - t0 ) < w )   /* the answer is posted a few ops before `done` */
        {
        }
    }
    ulParked = 1;
    ulAborted = 0;
    LDS[ LS_PARKED ] = 1;
    LDS[ LS_PARKS ]++;
    vSt( LS_ST_PARK, lat );
    return 0;
}

static uint32_t ulAbort( void )
{
    uint32_t m = LDD[ LD_ABORT_MASK ] ? LDD[ LD_ABORT_MASK ] : 0xFFFFFFFFu, t0 = ulWmacCyc(), go;

    if( !ulParked )
    {
        return 0x10;
    }
    LDS[ LS_GO0 ] = IN_32( &VR->dma_go_stat );
    LDS[ LS_FIFO0 ] = IN_32( &VR->dma_fifo_stat );
    LDS[ LS_COMP0 ] = IN_32( &VR->dma_comp_stat );
    LDS[ LS_XFRERR0 ] = IN_32( &VR->dma_xfrerr_stat ) | ( IN_32( &VR->dma_cfgerr_stat ) << 16 );
    LDS[ LS_IPPU0 ] = IN_32( &VR->ippustatus );
    OUT_32( &VR->ippurc, IPPURC_ABORT );            /* self-clearing; no effect on an idle IPPU */
    OUT_32( &VR->dma_stat_abort, m );               /* main's dmac_reset(), on every channel */
    OUT_32( &VR->dma_comp_stat, m );
    OUT_32( &VR->dma_go_stat, m );
    OUT_32( &VR->dma_xfrerr_stat, m );
    OUT_32( &VR->dma_cfgerr_stat, m );
    OUT_32( &VR->dma_xrun_stat, m );
    do
    {
        go = IN_32( &VR->dma_go_stat );
    } while( go && ( ulWmacCyc() - t0 ) < 320000u );
    LDS[ LS_GO1 ] = go;
    LDS[ LS_ABORT_CYC ] = ulWmacCyc() - t0;
    if( go )
    {
        LDS[ LS_W_ABORT ]++;
        return 1;
    }
    ulAborted = 1;
    return 0;
}

/* one VSPA DMA transfer EP -> DMEM, programmed by the M4 (as read_probe.py dma_load does from the host) */
static uint32_t ulDma( uint32_t dst, uint32_t src, uint32_t n, uint32_t mode )
{
    uint32_t ch = LDD[ LD_CHAN ] & 15u, bit = 1u << ch, t0, xe, ce;

    OUT_32( &VR->dma_comp_stat, bit );
    OUT_32( &VR->dma_xfrerr_stat, bit );
    OUT_32( &VR->dma_cfgerr_stat, bit );
    OUT_32( &VR->dma_dmem_pram_addr, dst );
    OUT_32( &VR->dma_axi_address, src );
    OUT_32( &VR->dma_axi_byte_cnt, n );
    dmb();
    OUT_32( &VR->dma_xfr_ctrl, mode | ch );
    t0 = ulWmacCyc();
    while( !( IN_32( &VR->dma_comp_stat ) & bit ) )
    {
        if( ( ulWmacCyc() - t0 ) > 64000000u )  /* 0.2 s */
        {
            return 0xFFFFu;
        }
    }
    xe = IN_32( &VR->dma_xfrerr_stat ) & bit;
    ce = IN_32( &VR->dma_cfgerr_stat ) & bit;
    OUT_32( &VR->dma_comp_stat, bit );
    return ( xe ? 1u : 0u ) | ( ce ? 2u : 0u );
}

static uint32_t ulLoad( uint32_t flags )
{
    uint32_t i, n = LDD[ LD_NSEC ], t0 = ulWmacCyc(), e = 0, a;

    if( !ulParked )
    {
        return 0x10;
    }
    if( LDD[ LD_MAGIC ] != WMAC_LDD_MAGIC || LDD[ LD_VERSION ] != WMAC_LD_VERSION || n > WMAC_LD_SECS )
    {
        return 0x20;
    }
    if( flags & LD_F_1SHOT )
    {
        uint32_t run = 0;

        if( !ulAborted )
        {
            return 0x11;    /* the one-shot park leaves the channels running: abort first */
        }
        if( ( flags & LD_F_NOLOAD ) || !( flags & LD_F_BSS ) )
        {
            return 0x50;    /* its start state is the image: always the full load with the .bss clear */
        }
        for( i = 0; i < LDD[ LD_NPAR ] && i < 8; i++ )
        {
            if( LDD[ LD_PAR + 2 * i ] == 13u && ( LDD[ LD_PAR + 2 * i + 1 ] & 1u ) )
            {
                run = 1;    /* control-block word 13 (ctrl) with RUN */
            }
        }
        if( !run )
        {
            return 0x51;    /* without RUN the image holds: not a start */
        }
    }
    if( !( flags & LD_F_NOLOAD ) )
    {
        for( i = 0; i < n; i++ )
        {
            volatile uint32_t * s = &LDD[ LD_SEC + 4 * i ];

            if( s[ 3 ] != 0 || ( s[ 2 ] & 15u ) || ( s[ 0 ] & 15u ) )
            {
                return 0x30;    /* DMEM only (PRAM is never rewritten), 16-B aligned and sized */
            }
            e = ulDma( s[ 0 ], s[ 1 ], s[ 2 ], 0 );
            if( e )
            {
                LDS[ LS_DMA_ERR ] = e | ( i << 16 );
                LDS[ LS_W_DMA ]++;
                return 1;
            }
        }
        LDS[ LS_DMA_CYC ] = ulWmacCyc() - t0;
    }
    if( flags & LD_F_BSS )
    {
        uint32_t b0 = ulWmacCyc();

        for( a = LDD[ LD_BSS0 ] & ~3u; a < LDD[ LD_BSS1 ]; a += 4 )
        {
            DMEM( a ) = 0;
        }
        LDS[ LS_BSS_CYC ] = ulWmacCyc() - b0;
    }
    if( LDD[ LD_IMG_N ] )   /* the station's DMEM image: the words in .bss, after its clear */
    {
        if( !( flags & LD_F_BSS ) || LDD[ LD_IMG_N ] > WMAC_LD_IMG_MAX )
        {
            return 0x40;
        }
        for( i = 0; i < LDD[ LD_IMG_N ]; i++ )
        {
            volatile uint32_t * t = ( volatile uint32_t * ) ( LDD[ LD_IMG_EP ] + 8u * i );

            a = t[ 0 ];
            if( ( a & 3u ) || a >= WMAC_LD_DMEM_BYTES )
            {
                return 0x41;
            }
            DMEM( a ) = t[ 1 ];
        }
    }
    LDS[ LS_IMG ] = LDD[ LD_IMG_N ];
    for( i = 0; i < LDD[ LD_NPAR ] && i < 8; i++ )
    {
        DMEM( LDD[ LD_PROBE ] + 4u * LDD[ LD_PAR + 2 * i ] ) = LDD[ LD_PAR + 2 * i + 1 ];
    }
    LDS[ LS_PARAMS ] = i;
    if( flags & LD_F_VERIFY )
    {
        LDS[ LS_VERIFY ] = DMEM( LDD[ LD_PROBE ] + 4u );   /* control-block word 1 = the build tag */
    }
    LDS[ LS_LOADS ]++;
    vSt( LS_ST_LOAD, ulWmacCyc() - t0 );
    return 0;
}

static uint32_t ulWake( uint32_t * lat )
{
    uint32_t msb = LDD[ LD_WAKE_MSB ] ? LDD[ LD_WAKE_MSB ] : 0x0A000000u;

    if( !ulParked )
    {
        return 0x10;
    }
    ulParked = 0;       /* from the wake word on the core owns its DMEM again */
    LDS[ LS_PARKED ] = 0;
    if( iMb1( msb, 0, LDD[ LD_WAKE_CYC ] ? LDD[ LD_WAKE_CYC ] : 3200000u, lat ) )
    {
        LDS[ LS_W_WAKE ]++;
        return 1;
    }
    LDS[ LS_WAKE_CYC ] = *lat;
    LDS[ LS_WAKE_MSB ] = ulWmacMb1Msb;
    LDS[ LS_WAKE_LSB ] = ulWmacMb1Lsb;
    LDS[ LS_TAG_SEEN ] = ulWmacMb1Msb;
    LDS[ LS_WAKES ]++;
    vSt( LS_ST_WAKE, *lat );
    if( ( msb >> 24 ) == 0x0A && ( ulWmacMb1Msb != LDD[ LD_TAG ] || ulWmacMb1Lsb != 1 ) )
    {
        LDS[ LS_W_WAKE ]++;
        return 2;       /* answered, but not with the expected image's tag */
    }
    return 0;
}

static inline uint32_t ulNw( void )     /* the status block's rx index in host DDR (one non-posted PCIe read) */
{
    LDS[ LS_SB_READS ]++;
    return *( volatile uint32_t * ) ( LDD[ LD_WIN_EP ] + LDD[ LD_SB_OFF ] + 4u * SB_NW );
}

/* nw must change within LD_CHK_CYC of t_wake (the wake word's time); returns cycles from t_wake, 0 = never */
static uint32_t ulCheck( uint32_t t_wake, uint32_t nw0 )
{
    uint32_t tmo = LDD[ LD_CHK_CYC ] ? LDD[ LD_CHK_CYC ] : 320000000u, t, nw;

    LDS[ LS_NW0 ] = nw0;
    for( ;; )
    {
        nw = ulNw();
        t = ulWmacCyc() - t_wake;
        if( nw != nw0 )
        {
            LDS[ LS_NW1 ] = nw;
            LDS[ LS_NW_CYC ] = t;
            vSt( LS_ST_NW, t );
            return t ? t : 1;
        }
        if( t > tmo )
        {
            LDS[ LS_W_START ]++;
            return 0;
        }
        if( t > 3200000u )
        {
            vTaskDelay( 1 );    /* past 10 ms: poll once per tick */
        }
        else
        {
            uint32_t g = ulWmacCyc();

            while( ( ulWmacCyc() - g ) < 3200u )     /* 10 us */
            {
            }
        }
    }
}

/* one full restart: park, abort, load, wake, check. Returns the LR_* bits; e[0..7] = the log entry's words 1..7 */
static uint32_t ulRestart( uint32_t flags, uint32_t * e )
{
    uint32_t r = 0, lat = 0, t0, nw0, tw;

    nw0 = ulNw();
    t0 = ulWmacCyc();
    if( ulPark() )
    {
        return r;
    }
    r |= LR_PARK;
    e[ 0 ] = LDS[ LS_PARK_CYC ];
    e[ 3 ] = LDS[ LS_GO0 ];
    e[ 4 ] = LDS[ LS_FIFO0 ];
    if( flags & LD_F_1SHOT )
    {
        flags &= ~( LD_F_NOABORT | LD_F_NOLOAD );   /* restart = park + abort + load + wake */
    }
    if( !( flags & LD_F_NOABORT ) )
    {
        if( ulAbort() == 0 )
        {
            r |= LR_ABORT;
        }
        e[ 3 ] = LDS[ LS_GO0 ];
        e[ 4 ] = LDS[ LS_FIFO0 ];
    }
    else
    {
        e[ 3 ] = IN_32( &VR->dma_go_stat );
        e[ 4 ] = IN_32( &VR->dma_fifo_stat );
        r |= LR_ABORT;
    }
    t0 = ulWmacCyc();
    if( ulLoad( flags ) == 0 )
    {
        r |= LR_LOAD;
    }
    e[ 6 ] = ulWmacCyc() - t0;
    vWmacTxRestart();   /* (la9310-wifi docs/PH3.md) TXC SEQ 0 before the wake: the new image's last-taken SEQ is 0 */
    tw = ulWmacCyc();
    if( ulWake( &lat ) == 0 )
    {
        r |= LR_WAKE;
    }
    e[ 1 ] = lat;
    vWmacTxWake();      /* (la9310-wifi docs/PH3_HOST.md 4.1) re-issue now, not on the TX task's 2-tick timeout */
    if( LDS[ LS_PARKED ] == 0 && ( r & LR_WAKE ) )
    {
        e[ 2 ] = ulCheck( tw, nw0 );
        if( e[ 2 ] )
        {
            r |= LR_START;
        }
    }
    return r;
}

/* a restart with retries (a one-shot start can wedge: docs/M4_LOADER.md 3): up to LD_SUP_TRY tries (default 3) while
 * the core parks; LS_RST = the last result | tries << 8 (the supervisor's give-ups in bits 16.. are kept) */
static uint32_t ulRestartTry( uint32_t flags, uint32_t * e )
{
    uint32_t n = LDD[ LD_SUP_TRY ] ? LDD[ LD_SUP_TRY ] : 3u, k, r = 0;

    for( k = 1; k <= n; k++ )
    {
        r = ulRestart( flags, e );
        if( ( r & LR_START ) || !( r & LR_PARK ) )
        {
            break;      /* started, or a core that does not park (nothing more to try from here) */
        }
    }
    if( k > n )
    {
        k = n;
    }
    LDS[ LS_RST ] = ( LDS[ LS_RST ] & 0xFFFF0000u ) | r | ( k << 8 );
    return r;
}

static uint32_t ulCycle( void )
{
    uint32_t n = CMD[ 1 ], fl = CMD[ 2 ] | LDD[ LD_FLAGS ], i, r, e[ 7 ], nw0, nw1, bad = 0;

    for( i = 0; i < n; i++ )
    {
        volatile uint32_t * L = LOG + 8u * ( i % WMAC_LD_LOG_N );
        int k;

        for( k = 0; k < 7; k++ )
        {
            e[ k ] = 0;
        }
        r = ulRestart( fl, e );
        nw0 = ulNw();
        vTaskDelay( LDD[ LD_DWELL_TK ] ? LDD[ LD_DWELL_TK ] : 1302u );     /* ~1 s at 0.768 ms per tick */
        nw1 = ulNw();
        if( ( nw1 - nw0 ) >= LDD[ LD_NW_MIN ] && ( r & LR_START ) )
        {
            r |= LR_RUN;
        }
        L[ 1 ] = e[ 0 ];
        L[ 2 ] = e[ 1 ];
        L[ 3 ] = e[ 2 ];
        L[ 4 ] = e[ 3 ];
        L[ 5 ] = e[ 4 ];
        L[ 6 ] = nw1 - nw0;
        L[ 7 ] = e[ 6 ];
        dmb();
        L[ 0 ] = i | ( r << 16 ) | 0x80000000u;
        LDS[ LS_CYCLES ]++;
        if( ( r & ( LR_PARK | LR_ABORT | LR_LOAD | LR_WAKE | LR_START | LR_RUN ) ) ==
            ( LR_PARK | LR_ABORT | LR_LOAD | LR_WAKE | LR_START | LR_RUN ) )
        {
            LDS[ LS_OK ]++;
        }
        else
        {
            bad++;
            if( !( r & LR_PARK ) || ( fl & LD_F_STOPWEDGE ) )
            {
                break;      /* a core that does not park cannot be restarted from here */
            }
        }
    }
    return bad ? 1 : 0;
}

/* supervisor: the status block's nw must move; a stall of a2 ticks -> one restart (counted).
 * Test hook (la9310-wifi docs/W27_ST2_BOARD.md): a3 != 0 parks the core from the M4 every a3 ticks, at most a4 times
 * (a forced stall without a host mailbox word); a5 := the parks done. */
static uint32_t ulSup( void )
{
    TickType_t t0 = xTaskGetTickCount();
    uint32_t ticks = CMD[ 1 ], stall = CMD[ 2 ] ? CMD[ 2 ] : 13u, last = ulNw(), still = 0, nw, e[ 7 ];
    uint32_t iper = CMD[ 3 ], in = CMD[ 4 ], ij = 0;

    CMD[ 5 ] = 0;
    while( ( xTaskGetTickCount() - t0 ) < ticks )
    {
        vTaskDelay( 1 );
        if( iper && ij < in && ( xTaskGetTickCount() - t0 ) >= iper * ( ij + 1u ) )
        {
            ij++;
            CMD[ 5 ] = ij | ( ulPark() << 16 );
        }
        nw = ulNw();
        LDS[ LS_SUP_POLLS ]++;
        if( nw != last )
        {
            last = nw;
            still = 0;
            continue;
        }
        if( ++still < stall )
        {
            continue;
        }
        LDS[ LS_SUP_STALLS ]++;
        if( ( ulRestartTry( LDD[ LD_FLAGS ], e ) & LR_START ) == 0 )
        {
            LDS[ LS_RST ] += 1u << 16;     /* given up: the station stays parked (or stalled) */
            return 1;
        }
        LDS[ LS_RESTARTS ]++;
        last = ulNw();
        still = 0;
    }
    return 0;
}

static uint32_t ulPeek( void )
{
    uint32_t a = CMD[ 1 ], n = CMD[ 2 ], i;
    volatile uint32_t * d = ( volatile uint32_t * ) CMD[ 3 ];

    if( !ulParked || ( a & 3 ) || n > 0x2000u || CMD[ 3 ] < WMAC_TCMU_BASE + WMAC_BUF_OFF ||
        CMD[ 3 ] + 4u * n > WMAC_TCMU_BASE + WMAC_BUF_OFF + WMAC_BUF_SIZE )
    {
        return 1;
    }
    for( i = 0; i < n; i++ )
    {
        d[ i ] = DMEM( a + 4u * i );
    }
    return 0;
}

uint32_t ulWmacLdCmd( uint32_t op )
{
    uint32_t r = 0xFF, lat = 0, tw;

    if( LDS[ LS_MAGIC ] != WMAC_LDS_MAGIC )
    {
        int i;

        for( i = 0; i < LS_WORDS; i++ )
        {
            LDS[ i ] = 0;
        }
        LDS[ LS_VERSION ] = WMAC_LD_VERSION;
        LDS[ LS_MAGIC ] = WMAC_LDS_MAGIC;
    }
    LDS[ LS_LAST_OP ] = op;
    if( op != WM_LD_PARK && op != WM_LD_ABORT && op != WM_LD_PEEK &&
        ( LDD[ LD_MAGIC ] != WMAC_LDD_MAGIC || LDD[ LD_WIN_EP ] == 0 ) )
    {
        /* nothing staged (la9310-wifi W27_ST2_BOARD): ulNw() would read the status block at M4 address 0x8C,
           a bus access that never completes on this M4 (seen on silicon: the M4 wedged in WM_LD_RESTART) */
        LDS[ LS_LAST_ERR ] = 0xFE;
        return 0xFE;
    }
    switch( op )
    {
        case WM_LD_PARK: r = ulPark(); break;
        case WM_LD_ABORT: r = ulAbort(); break;
        case WM_LD_LOAD: r = ulLoad( CMD[ 1 ] | LDD[ LD_FLAGS ] ); break;
        case WM_LD_WAKE:
            tw = ulWmacCyc();
            r = ulWake( &lat );
            if( r == 0 && CMD[ 1 ] )
            {
                r = ulCheck( tw, CMD[ 2 ] ) ? 0 : 3;    /* a1 = 1: also the start check against nw a2 */
            }
            break;
        case WM_LD_CHECK: r = ulCheck( ulWmacCyc(), ulNw() ) ? 0 : 1; break;
        case WM_LD_CYCLE: r = ulCycle(); break;
        case WM_LD_SUP: r = ulSup(); break;
        case WM_LD_PEEK: r = ulPeek(); break;
        case WM_LD_RESTART:
        {
            uint32_t e[ 7 ], x;

            x = ulRestartTry( CMD[ 1 ] | LDD[ LD_FLAGS ], e );
            r = ( x & LR_START ) ? 0 : ( 0x80 | x );
            break;
        }
        default: break;
    }
    LDS[ LS_LAST_ERR ] = r;
    return r;
}

#endif /* LA9310_WIFI_MAC */
