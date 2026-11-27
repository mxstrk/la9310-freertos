/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * la9310-wifi: Cortex-M4 MAC CPU, bring-up stage (probes P1..P5 of la9310-wifi docs/M4_MAC_BRINGUP.md).
 *
 * One low-priority task polls a command block in TCMU (host BAR2 writes) once per tick and runs one probe at a time.
 * The idle hook keeps an idle-cycle account (DWT CYCCNT) so that the host can read the M4's load. Everything the
 * host reads lives in TCMU: no host read of TCML stats, no VSPA DMEM access from either side.
 */
#ifdef LA9310_WIFI_MAC

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "common.h"
#include "immap.h"
#include "la9310_main.h"
#include "la9310_irq.h"
#include "la9310_edmaAPI.h"
#include "la9310_avi.h"
#include "../drivers/avi/la9310_avi_ds.h"
#include "wmac_m4.h"

#define REG32( a )          ( *( volatile uint32_t * ) ( a ) )
#define DEMCR               REG32( 0xE000EDFCu )
#define DWT_CTRL            REG32( 0xE0001000u )
#define DWT_CYCCNT          REG32( 0xE0001004u )
#define SYST_RVR            REG32( 0xE000E014u )
#define SYST_CVR            REG32( 0xE000E018u )
#define ICSR                REG32( 0xE000ED04u )
#define ICSR_PENDSTSET      ( 1u << 26 )

#define CB                  ( ( volatile uint32_t * ) ( WMAC_TCMU_BASE + WMAC_CB_OFF ) )
#define CMD                 ( ( volatile uint32_t * ) ( WMAC_TCMU_BASE + WMAC_CMD_OFF ) )
#define RES                 ( ( volatile uint32_t * ) ( WMAC_TCMU_BASE + WMAC_RES_OFF ) )

#define GAP_THR_DEFAULT     400u        /* idle-hook gaps above this many cycles count as busy time */

extern struct la9310_info * pLa9310Info;
extern struct avi_hndlr * pAviHndlr;

volatile uint32_t ulWmacMb1Cyc, ulWmacMb1Seen, ulWmacMb1Msb, ulWmacMb1Lsb;
static volatile uint32_t ulMb1AckCyc, ulMb1AckSeen;
#define ulMb1Cyc ulWmacMb1Cyc
#define ulMb1Seen ulWmacMb1Seen

/* The FreeRTOS heap of the ON build (configAPPLICATION_ALLOCATED_HEAP): 16 KB in M4 TCMU 0x2000B000, section
 * .wmac_heap of la9310_host_pcie_mode_wifimac.ld (docs/M4_LOADER.md: the 24 KB it held in TCML hold wifi_mac/ code) */
uint8_t ucHeap[ configTOTAL_HEAP_SIZE ] __attribute__( ( section( ".wmac_heap" ), aligned( 8 ) ) );
static uint32_t ulIdlePrev;
static pvEdmaHandle xEdma;

/* The LA9310's M4 has no DWT cycle counter (DWT_CTRL.NOCYCCNT = 1, read on .124). Time base instead: the SysTick,
 * which FreeRTOS clocks from the core (CLKSOURCE = 1) with reload configCPU_CLOCK_HZ / 1000 - 1: core cycles =
 * tick count x (RVR + 1) + (RVR - CVR). A tick that is pending but not yet counted (IRQs masked) is added. Wraps at
 * 2^32 cycles like a CYCCNT would. */
static inline uint32_t cyc( void )
{
    uint32_t t1, t2, c, pend, rvr = SYST_RVR;

    do
    {
        t1 = xTaskGetTickCountFromISR();
        c = SYST_CVR;
        pend = ICSR & ICSR_PENDSTSET;
        t2 = xTaskGetTickCountFromISR();
    } while( t1 != t2 );
    if( pend && c > ( rvr >> 1 ) )
    {
        t1++;
    }
    return t1 * ( rvr + 1 ) + ( rvr - c );
}

uint32_t ulWmacCyc( void )
{
    return cyc();
}

extern void * volatile pxCurrentTCB;
/* tick hook (SysTick ISR, lowest priority: it only ever interrupts task context): count which task was running */
void vApplicationTickHook( void )
{
    void * t = pxCurrentTCB;
    int i;

    CB[ CB_TICK_SAMPLES ]++;
    for( i = 0; i < 8; i++ )
    {
        volatile uint32_t * e = &CB[ CB_PROF + 3 * i ];

        if( e[ 0 ] == ( uint32_t ) t )
        {
            e[ 1 ]++;
            return;
        }
        if( e[ 0 ] == 0 )
        {
            e[ 0 ] = ( uint32_t ) t;
            e[ 1 ] = 1;
            return;
        }
    }
}

/* ---- idle account: the idle task calls this in its loop; short gaps are idle time, long gaps were stolen ---- */
void vApplicationIdleHook( void )
{
    uint32_t now = cyc();
    uint32_t gap = now - ulIdlePrev;

    ulIdlePrev = now;
    if( gap <= CB[ CB_GAP_THR ] )
    {
        CB[ CB_IDLE_ACC ] += gap;
    }
    else
    {
        CB[ CB_BUSY_GAPS ]++;
        if( gap > CB[ CB_MAX_GAP ] )
        {
            CB[ CB_MAX_GAP ] = gap;
        }
    }
    CB[ CB_IDLE_LAST ] = now;
    CB[ CB_IDLE_CALLS ]++;
    vWmacRxIdle( now );
    vWmacTxIdle( now );
}

/* ---- mailbox 1 hooks, called from AviHndleMboxInterrupt (ISR context) ---- */
void vWmacMbox1Isr( uint32_t msb, uint32_t lsb )
{
    uint32_t now = cyc();

    ulWmacMb1Msb = msb;
    ulWmacMb1Lsb = lsb;
    ulMb1Cyc = now;
    dmb();
    ulMb1Seen++;
    CB[ CB_MB1_ISR ]++;
    CB[ CB_MB1_MSB ] = msb;
    CB[ CB_MB1_LSB ] = lsb;
    vWmacTxMbox1Isr( msb, lsb, now );
}

void vWmacMbox1AckIsr( void )
{
    ulMb1AckCyc = cyc();
    ulMb1AckSeen++;
    CB[ CB_MB1_ACK_ISR ]++;
}

static void vResClear( void )
{
    int i;

    for( i = 0; i < 64; i++ )
    {
        RES[ i ] = 0;
    }
}

static void vStat( uint32_t v, uint32_t base )   /* RES[base]: n, +1 min, +2 max, +3 sum (lo), +4 sum (hi) */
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

static void vHist( uint32_t v, uint32_t base )   /* 8 buckets: < 256, 512, 1k, 2k, 4k, 8k, 16k, >= 16k cycles */
{
    uint32_t b = 0, lim = 256;

    while( b < 7 && v >= lim )
    {
        b++;
        lim <<= 1;
    }
    RES[ base + b ]++;
}

/* P1: CYCCNT under a seqlock, as fast as the loop goes, for a1 ticks (the host pairs it with its own clock) */
static uint32_t ulCmdClock( void )
{
    TickType_t t0 = xTaskGetTickCount();
    uint32_t n = CMD[ 1 ];

    while( ( xTaskGetTickCount() - t0 ) < n )
    {
        CB[ CB_CLK_SEQ ]++;         /* odd: being written */
        dmb();
        CB[ CB_CLK_CYC ] = cyc();
        CB[ CB_CLK_TICKS ] = xTaskGetTickCount();
        dmb();
        CB[ CB_CLK_SEQ ]++;         /* even: consistent */
    }
    return 0;
}

/* P2: mailbox 1 round trip M4 -> VSPA -> M4. RES: 0..4 reply latency stats, 5..9 VSPA-read (ack) stats,
 * 10 timeouts, 11/12 first reply msb/lsb, 13 replies with another msb, 16..23 reply histogram */
static uint32_t ulCmdMbox( void )
{
    struct vspa_regs * r = ( struct vspa_regs * ) VSPA_BASE_ADDR;
    uint32_t n = CMD[ 1 ], msb = CMD[ 2 ], lsb = CMD[ 3 ], tmo = CMD[ 4 ];
    uint32_t i, t0, s0, a0, d;
    struct avi_mbox m;

    if( !pAviHndlr || !tmo )
    {
        return 1;
    }
    for( i = 0; i < n; i++ )
    {
        while( pdPASS == xQueueReceive( pAviHndlr->VspaToCm4QMbox1, &m, 0 ) )
        {
        }
        s0 = ulMb1Seen;
        a0 = ulMb1AckSeen;
        t0 = cyc();
        OUT_32( &r->host_out_1_msb, msb );
        dmb();
        OUT_32( &r->host_out_1_lsb, lsb );
        while( ulMb1Seen == s0 && ( cyc() - t0 ) < tmo )
        {
        }
        if( ulMb1Seen == s0 )
        {
            RES[ 10 ]++;
            vTaskDelay( 1 );
            continue;
        }
        d = ulMb1Cyc - t0;
        vStat( d, 0 );
        vHist( d, 16 );
        if( ulMb1AckSeen != a0 )
        {
            vStat( ulMb1AckCyc - t0, 5 );
        }
        if( i == 0 )
        {
            RES[ 11 ] = CB[ CB_MB1_MSB ];
            RES[ 12 ] = CB[ CB_MB1_LSB ];
        }
        else if( CB[ CB_MB1_MSB ] != RES[ 11 ] )
        {
            RES[ 13 ]++;
        }
        if( ( i & 63 ) == 63 )
        {
            vTaskDelay( 1 );    /* let the RFIC / RTC tasks run between batches */
        }
    }
    while( pdPASS == xQueueReceive( pAviHndlr->VspaToCm4QMbox1, &m, 0 ) )
    {
    }
    return 0;
}

static inline uint32_t ulPat( uint32_t seed, uint32_t i )
{
    uint32_t x = seed ^ ( i * 0x9E3779B9u );

    x ^= x >> 15;
    x *= 0x85EBCA6Bu;
    x ^= x >> 13;
    return x;
}

/* P4a: CPU stores to an EP (PCIe outbound) address. RES: 0 cycles for all bursts (posted), 1 cycles of the final
 * read-back (non-posted: flushes the writes), 2 word sum, 3 read-back value, 4 expected */
static uint32_t ulCmdHostWr( void )
{
    volatile uint32_t * p = ( volatile uint32_t * ) CMD[ 1 ];
    uint32_t bytes = CMD[ 2 ] & ~31u, bursts = CMD[ 3 ], seed = CMD[ 4 ];
    uint32_t words = bytes / 4, i, b, k = 0, sum = 0, t0, t1, v;

    if( !words || !bursts || ( CMD[ 1 ] & 3 ) )
    {
        return 1;
    }
    t0 = cyc();
    for( b = 0; b < bursts; b++ )
    {
        for( i = 0; i < words; i += 8 )
        {
            uint32_t w0 = ulPat( seed, k ), w1 = ulPat( seed, k + 1 ), w2 = ulPat( seed, k + 2 ), w3 = ulPat( seed, k + 3 );
            uint32_t w4 = ulPat( seed, k + 4 ), w5 = ulPat( seed, k + 5 ), w6 = ulPat( seed, k + 6 ), w7 = ulPat( seed, k + 7 );
            volatile uint32_t * q = p + ( k % words );
            q[ 0 ] = w0; q[ 1 ] = w1; q[ 2 ] = w2; q[ 3 ] = w3;
            q[ 4 ] = w4; q[ 5 ] = w5; q[ 6 ] = w6; q[ 7 ] = w7;
            sum += w0 + w1 + w2 + w3 + w4 + w5 + w6 + w7;
            k += 8;
        }
    }
    t1 = cyc();
    v = p[ ( k - 1 ) % words ];
    RES[ 1 ] = cyc() - t1;
    RES[ 0 ] = t1 - t0;
    RES[ 2 ] = sum;
    RES[ 3 ] = v;
    RES[ 4 ] = ulPat( seed, k - 1 );
    RES[ 5 ] = k;
    return 0;
}

/* P4b / P5: eDMA a1 -> a2, a3 bytes, a4 transfers (0: as many as fit in a6 ticks), a5 idle cycles between them.
 * RES: 0..4 per-transfer cycle stats, 5 errors, 6 busy refusals, 7 last ES, 8 transfers, 9 ticks used */
static uint32_t ulCmdEdma( void )
{
    uint32_t src = CMD[ 1 ], dst = CMD[ 2 ], bytes = CMD[ 3 ], reps = CMD[ 4 ], gap = CMD[ 5 ], ticks = CMD[ 6 ];
    TickType_t tk0 = xTaskGetTickCount();
    uint32_t n = 0, t0, rc;
    edma_tcd_t * tcd;

    if( !xEdma )
    {
        xEdma = pEdmaAllocChannel( NULL, NULL );
        if( !xEdma )
        {
            return 2;
        }
    }
    tcd = ( edma_tcd_t * ) ( ( edma_channel_info_t * ) xEdma )->tcd_addr;
    RES[ 10 ] = ( ( edma_channel_info_t * ) xEdma )->channel_id;
    for( ;; )
    {
        if( reps ? ( n >= reps ) : ( ( xTaskGetTickCount() - tk0 ) >= ticks ) )
        {
            break;
        }
        t0 = cyc();
        if( CMD[ 7 ] )
        {
            /* own TCD with SSIZE = DSIZE = 2^code bytes per read / write (the driver's iEdmaXferReq uses 4 B: one
             * non-posted PCIe read per word when the source is host memory) */
            uint32_t code = CMD[ 7 ], al = ( 1u << code ) - 1;

            if( ( src | dst | bytes ) & al )
            {
                RES[ 6 ]++;
                RES[ 11 ] = 0xA11;
                break;
            }
            tcd->edma_tcd_saddr = src;
            tcd->edma_tcd_attr_soff = ( code << 24 ) | ( code << 16 ) | ( 1u << code );
            tcd->edma_tcd_nbytes = bytes;
            tcd->edma_tcd_slast = 0;
            tcd->edma_tcd_daddr = dst;
            tcd->edma_tcd_citer_elink_doff = EDMA_TCD_CITER_ELINKYES_CITER | ( 1u << code );
            tcd->edma_tcd_dlastsga = 0;
            dmb();
            tcd->edma_tcd_biter_elink_csr = EDMA_TCD_BITER_ELINKYES_BITER | EDMA_TCD_CSR_START;
            rc = SUCCESS;
        }
        else
        {
            rc = iEdmaXferReq( src, dst, bytes, xEdma );
        }
        if( rc != SUCCESS )
        {
            RES[ 6 ]++;
            RES[ 11 ] = rc;
            break;
        }
        while( !( tcd->edma_tcd_biter_elink_csr & EDMA_TCD_CSR_DONE ) && !IN_32( ( uint32_t * ) EDMA_ERR_REG ) )
        {
            if( ( cyc() - t0 ) > 245760000u )
            {
                break;
            }
        }
        if( IN_32( ( uint32_t * ) EDMA_ERR_REG ) || !( tcd->edma_tcd_biter_elink_csr & EDMA_TCD_CSR_DONE ) )
        {
            RES[ 5 ]++;
            RES[ 7 ] = IN_32( ( uint32_t * ) EDMA_ES_REG );
            OUT_32( EDMA_ERR_REG, 0xFFFFFFFFu );
            break;
        }
        vStat( cyc() - t0, 0 );
        n++;
        if( gap )
        {
            uint32_t g0 = cyc();

            if( gap >= 245760u )
            {
                vTaskDelay( gap / 245760u );    /* >= 1 ms: give the CPU away */
            }
            else
            {
                while( ( cyc() - g0 ) < gap )
                {
                }
            }
        }
        if( ( n & 255 ) == 0 && !gap )
        {
            vTaskDelay( 1 );
        }
    }
    RES[ 8 ] = n;
    RES[ 9 ] = xTaskGetTickCount() - tk0;
    return 0;
}

/* P4c: IRQ-mux MSI round trip: raise IRQ_EVT_VSPA_BIT, wait until the host's clear (MSG unit IRQ) drops the status
 * bit. RES: 0..4 round-trip cycle stats, 5 timeouts, 6 refused (event not enabled by the host / already pending),
 * 8..15 histogram, 16 irq_evt_en seen, 17 msi tx count delta */
static uint32_t ulCmdMsi( void )
{
    struct irq_evt_regs * e = &pLa9310Info->pHif->irq_evt_regs;
    uint32_t n = CMD[ 1 ], gap = CMD[ 2 ], tmo = CMD[ 3 ], bit = 1u << IRQ_EVT_VSPA_BIT;
    uint32_t i, t0, msi0 = pLa9310Info->stats->irq_mux_tx_msi_cnt;

    uint32_t en0 = e->irq_evt_en;

    RES[ 16 ] = en0;
    if( CMD[ 4 ] )
    {
        e->irq_evt_en = en0 | bit;   /* test only: what the host's la9310_set_imask() would do on enable_irq() */
    }
    if( !( e->irq_evt_en & bit ) || !tmo )
    {
        return 3;
    }
    for( i = 0; i < n; i++ )
    {
        if( e->irq_evt_status & bit )
        {
            RES[ 6 ]++;
            vTaskDelay( 1 );
            continue;
        }
        t0 = cyc();
        iLa9310RaiseIrqEvt( pLa9310Info, IRQ_EVT_VSPA_BIT );
        while( ( e->irq_evt_status & bit ) && ( cyc() - t0 ) < tmo )
        {
        }
        if( e->irq_evt_status & bit )
        {
            RES[ 5 ]++;
            vTaskDelay( 10 );
            continue;
        }
        vStat( cyc() - t0, 0 );
        vHist( cyc() - t0, 8 );
        if( gap >= 245760u )
        {
            vTaskDelay( gap / 245760u );
        }
        else
        {
            uint32_t g0 = cyc();

            while( ( cyc() - g0 ) < gap )
            {
            }
        }
    }
    RES[ 17 ] = pLa9310Info->stats->irq_mux_tx_msi_cnt - msi0;
    if( CMD[ 4 ] )
    {
        e->irq_evt_en = en0;
    }
    CB[ CB_MSI_ACKS ] += RES[ 0 ];
    return 0;
}

/* CPU share: spin iterations per tick at priority 1 (what a priority-1 task gets), at the top priority (only ISRs and
 * the RFIC core task, same priority, can take time away) and with IRQs off for 1 tick (raw speed). RES: 0 iter at
 * prio 1, 1 ticks, 2 iter at top, 3 ticks, 4 iter with IRQs off, 5 cycles of that window */
static uint32_t ulSpin( uint32_t ticks )
{
    TickType_t t0 = xTaskGetTickCount();
    volatile uint32_t n = 0;

    while( xTaskGetTickCount() == t0 )
    {
    }
    t0 = xTaskGetTickCount();
    while( ( xTaskGetTickCount() - t0 ) < ticks )
    {
        n++;
    }
    return n;
}

static uint32_t ulCmdShare( void )
{
    uint32_t ticks = CMD[ 1 ] ? CMD[ 1 ] : 1000, n = 0, c0, rvr = SYST_RVR;
    volatile uint32_t k = 0;
    UBaseType_t p = uxTaskPriorityGet( NULL );

    RES[ 0 ] = ulSpin( ticks );
    RES[ 1 ] = ticks;
    vTaskPrioritySet( NULL, configMAX_PRIORITIES - 1 );
    RES[ 2 ] = ulSpin( ticks );
    RES[ 3 ] = ticks;
    vTaskPrioritySet( NULL, p );
    /* raw: same loop shape, IRQs off, timed by SysTick CVR over (most of) one reload period */
    disable_irq();
    c0 = SYST_CVR;
    while( c0 < ( rvr >> 2 ) )
    {
        c0 = SYST_CVR;
    }
    while( SYST_CVR > ( rvr >> 3 ) && SYST_CVR <= c0 )
    {
        k++;
        n = SYST_CVR;
    }
    enable_irq();
    RES[ 4 ] = k;
    RES[ 5 ] = c0 - n;
    return 0;
}

/* WM_MSIV: RES 0 raised, 1 refused (vector not 6 / 7) */
static uint32_t ulCmdMsiVec( void )
{
    uint32_t n = CMD[ 1 ], v = CMD[ 2 ], gap = CMD[ 3 ], i;

    if( v < 6 || v > 7 || n > 100000 )
    {
        RES[ 1 ] = 1;
        return 1;
    }
    for( i = 0; i < n; i++ )
    {
        uint32_t g0 = cyc();

        vRaiseMsi( pLa9310Info, ( enum la9310_msi_id ) v );
        RES[ 0 ]++;
        if( gap >= 245760u )
        {
            vTaskDelay( gap / 245760u );
        }
        else
        {
            while( ( cyc() - g0 ) < gap )
            {
            }
        }
    }
    return 0;
}

static uint32_t ulCmdFill( void )
{
    volatile uint32_t * p = ( volatile uint32_t * ) CMD[ 1 ];
    uint32_t i, n = CMD[ 2 ], seed = CMD[ 3 ], sum = 0;

    if( CMD[ 1 ] < WMAC_HEAP_END && CMD[ 1 ] + 4u * n > WMAC_HEAP_TCMU )
    {
        return 1;   /* the heap lives in TCMU in this build: never a fill target */
    }
    for( i = 0; i < n; i++ )
    {
        p[ i ] = ulPat( seed, i );
        sum += p[ i ];
    }
    RES[ 0 ] = sum;
    return 0;
}

static uint32_t ulCmdSum( void )
{
    volatile uint32_t * p = ( volatile uint32_t * ) CMD[ 1 ];
    uint32_t i, n = CMD[ 2 ], sum = 0, x = 0, t0 = cyc();

    for( i = 0; i < n; i++ )
    {
        uint32_t v = p[ i ];
        sum += v;
        x ^= v;
    }
    RES[ 0 ] = sum;
    RES[ 1 ] = x;
    RES[ 2 ] = cyc() - t0;
    return 0;
}

/* S2 shadow walker: the VSPA's record log is redirected into TCMU (config word rec_base = TCMU - ddr_base, mod 2^32).
 * A slot holds a new record when any of its 16 words differs from the poison 0xA5A5A5A5 (the host poisons the whole
 * log before RX on; the M4 re-poisons every slot it took). Records in order k = 0, 1, ...: slot k & mask.
 * Per record: copy to the host's record ring (posted writes), one 32-B descriptor, then the head word (k + 1) - in
 * that order on the same PCIe path, so the host never sees a head before its data.
 * RES: 0 records, 1 most per poll, 2 polls, 3 cycles max per record, 4 cycles sum (lo), 5 DSSS records */
#define POISON 0xA5A5A5A5u
static uint32_t ulCmdShadow( void )
{
    volatile uint32_t * rec = ( volatile uint32_t * ) CMD[ 1 ];
    uint32_t mask = CMD[ 2 ], ticks = CMD[ 5 ], fl = CMD[ 6 ];
    volatile uint32_t * hrec = ( volatile uint32_t * ) CMD[ 3 ];
    volatile uint32_t * hd = ( volatile uint32_t * ) CMD[ 4 ];
    TickType_t tk0 = xTaskGetTickCount();
    uint32_t k = 0, i, n, t0, d, w[ 16 ];

    if( ( CMD[ 1 ] & 63 ) || mask > 255 || ( ( mask + 1 ) & mask ) )
    {
        return 1;
    }
    while( ( xTaskGetTickCount() - tk0 ) < ticks )
    {
        RES[ 2 ]++;
        n = 0;
        for( ;; )
        {
            volatile uint32_t * s = rec + 16 * ( k & mask );
            uint32_t any = 0;

            for( i = 0; i < 16; i++ )
            {
                any |= s[ i ] ^ POISON;
            }
            if( !any )
            {
                break;
            }
            t0 = cyc();
            while( ( cyc() - t0 ) < 200u )      /* let a 64-B DMA that is still landing finish */
            {
            }
            for( i = 0; i < 16; i++ )
            {
                w[ i ] = s[ i ];
                s[ i ] = POISON;
            }
            if( fl & 1 )
            {
                volatile uint32_t * q = hrec + 16 * ( k & mask );

                for( i = 0; i < 16; i++ )
                {
                    q[ i ] = w[ i ];
                }
            }
            if( fl & 2 )
            {
                volatile uint32_t * q = hd + 16 + 8 * ( k & 31 );
                uint32_t dsss = ( w[ 3 ] == 0x1000u ), seq = dsss ? w[ 4 ] : w[ 0 ];

                q[ 0 ] = 0x4D44u | ( k << 16 );
                q[ 1 ] = k;
                q[ 2 ] = ( 2 * seq + dsss ) & mask;   /* PSDU slot (la9310-wifi vspa_rings.psdu_slot) */
                q[ 3 ] = dsss;
                q[ 4 ] = w[ 0 ];
                q[ 5 ] = w[ 3 ];
                q[ 6 ] = w[ 8 ];
                q[ 7 ] = cyc();
                RES[ 5 ] += dsss;
            }
            k++;
            dmb();
            hd[ 0 ] = k;
            d = cyc() - t0;
            if( d > RES[ 3 ] )
            {
                RES[ 3 ] = d;
            }
            RES[ 4 ] += d;
            n++;
        }
        RES[ 0 ] = k;
        if( n > RES[ 1 ] )
        {
            RES[ 1 ] = n;
        }
        vTaskDelay( 1 );
    }
    return 0;
}

static void vWmacTask( void * pv )
{
    uint32_t last = 0, c, st;

    ( void ) pv;
    for( ;; )
    {
        CB[ CB_HEARTBEAT ]++;
        CB[ CB_TICKS ] = xTaskGetTickCount();
        CB[ CB_CYC ] = cyc();
        CB[ CB_HEAP_FREE ] = xPortGetFreeHeapSize();
        CB[ CB_STACK_HWM ] = uxTaskGetStackHighWaterMark( NULL );
        CB[ CB_SYST_RVR ] = SYST_RVR;
        CB[ CB_TIMER ] = cyc();
        {
            int i;

            for( i = 0; i < 8; i++ )
            {
                volatile uint32_t * e = &CB[ CB_PROF + 3 * i ];

                if( e[ 0 ] && !e[ 2 ] )
                {
                    const char * nm = pcTaskGetName( ( TaskHandle_t ) e[ 0 ] );

                    e[ 2 ] = ( uint32_t ) nm[ 0 ] | ( ( uint32_t ) nm[ 1 ] << 8 ) | ( ( uint32_t ) nm[ 2 ] << 16 ) |
                             ( ( uint32_t ) nm[ 3 ] << 24 );
                }
            }
        }
        c = CMD[ 0 ];
        if( ( c >> 8 ) != 0 && c != last )
        {
            last = c;
            CB[ CB_CMD_BUSY ] = c;
            vResClear();
            switch( c & 0xFF )
            {
                case WM_CLOCK: st = ulCmdClock(); break;
                case WM_MBOX: st = ulWmacLdOneShot() ? 0xE1 : ulCmdMbox(); break;   /* (a one-shot station: any word parks it) */
                case WM_HOSTWR: st = ulCmdHostWr(); break;
                case WM_EDMA: st = ulCmdEdma(); break;
                case WM_MSI: st = ulCmdMsi(); break;
                case WM_FILL: st = ulCmdFill(); break;
                case WM_SUM: st = ulCmdSum(); break;
                case WM_SHADOW: st = ulCmdShadow(); break;
                case WM_SHARE: st = ulCmdShare(); break;
                case WM_MSIV: st = ulCmdMsiVec(); break;
                case WM_LD_PARK: case WM_LD_ABORT: case WM_LD_LOAD: case WM_LD_WAKE: case WM_LD_CHECK:
                case WM_LD_CYCLE: case WM_LD_SUP: case WM_LD_PEEK: case WM_LD_RESTART:
                    st = ulWmacLdCmd( c & 0xFF );
                    break;
                case WM_TXT:
                    st = ulWmacLdOneShot() ? 0xE1 : ulWmacTxCmd( c & 0xFF );    /* (kick / ping words park a one-shot station) */
                    break;
                case WM_TXSELF: case WM_SBLAT: case WM_TXSTEP:
                    st = ulWmacTxCmd( c & 0xFF );
                    break;
                case WM_RESET:
                    CB[ CB_IDLE_ACC ] = 0; CB[ CB_BUSY_GAPS ] = 0; CB[ CB_MAX_GAP ] = 0; CB[ CB_IDLE_CALLS ] = 0;
                    if( CMD[ 1 ] )
                    {
                        CB[ CB_GAP_THR ] = CMD[ 1 ];
                    }
                    st = 0;
                    break;
                default: st = 0xFF; break;
            }
            CB[ CB_CMD_STATUS ] = st;
            dmb();
            CB[ CB_CMD_ACK ] = c;
            CB[ CB_CMD_BUSY ] = 0;
            if( CB[ CB_HEAP_FREE ] < CB[ CB_HEAP_MIN ] )
            {
                CB[ CB_HEAP_MIN ] = CB[ CB_HEAP_FREE ];
            }
        }
        vTaskDelay( 1 );
    }
}

void vWmacInit( void )
{
    int i;

    DEMCR |= ( 1u << 24 );          /* TRCENA: only to read DWT_CTRL (NOCYCCNT is set on the LA9310) */
    for( i = 0; i < CB_WORDS; i++ )
    {
        CB[ i ] = 0;
    }
    for( i = 0; i < 16; i++ )
    {
        CMD[ i ] = 0;
    }
    vResClear();
    CB[ CB_VERSION ] = WMAC_VERSION;
    CB[ CB_GAP_THR ] = GAP_THR_DEFAULT;
    CB[ CB_DWT_CTRL ] = DWT_CTRL;
    CB[ CB_SYST_RVR ] = SYST_RVR;
    CB[ CB_HEAP_FREE ] = xPortGetFreeHeapSize();
    CB[ CB_HEAP_MIN ] = CB[ CB_HEAP_FREE ];
    CB[ CB_BUILD ] = configCPU_CLOCK_HZ;
    ulIdlePrev = cyc();
    if( xTaskCreate( vWmacTask, "wmac", configMINIMAL_STACK_SIZE * 2, NULL, tskIDLE_PRIORITY + 1, NULL ) != pdPASS )
    {
        CB[ CB_CMD_STATUS ] = 0xDEAD;
        return;
    }
    vWmacRxInit();
    vWmacTxInit();
    dmb();
    CB[ CB_MAGIC ] = WMAC_MAGIC;
}

#endif /* LA9310_WIFI_MAC */
