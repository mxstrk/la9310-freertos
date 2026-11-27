/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * la9310-wifi: the M4 RX MAC path (la9310-wifi docs/M4_RX_PATH.md, steps M1 + M3 of docs/M4_MAC_BRINGUP.md 7).
 *
 * The VSPA station image writes its RX records (and, with M3, its PSDU log) into M4 TCMU instead of host DDR: the
 * host only changes the config words rec_base / psdu_base / rec_mask (TCMU - ddr_base, mod 2^32); 0 VSPA bytes.
 * This task turns every VSPA record into one 32-B RX descriptor in a host-DDR ring (docs/HT_M4_MAC.md 4.3), forwards
 * the record unchanged into the host's record log and (M3) the PSDU by eDMA with 32-B accesses into the host's PSDU
 * log, writes the ring head word last (posted writes, same PCIe path: the host never sees a head before its data)
 * and raises one IRQ-mux MSI per batch on its own event bit (WMAC_IRQ_EVT_BIT, not IRQ_EVT_VSPA_BIT).
 *
 * Record k of the VSPA is valid once the VSPA's status block (host DDR, rec_head) says rec_head > k (HOST_MAC.md 4);
 * the poison 0xA5A5A5A5 of a taken slot is the "the 64-B DMA has landed" check. Wake-ups: the idle hook peeks the
 * TCMU slot of record k (local, a few cycles) and notifies the task (priority 2); otherwise the task wakes once per
 * RTOS tick (0.768 ms at DCS 160 MHz) to re-read rec_head (lap / restart / stuck detection) and to retry a deferred
 * MSI. The host owns the configuration: it writes RXC (TCMU 0x20001300) and bumps the generation word; the task
 * acknowledges in RXS (0x20001380).
 */
#ifdef LA9310_WIFI_MAC

#include "FreeRTOS.h"
#include "task.h"
#include "common.h"
#include "immap.h"
#include "la9310_main.h"
#include "la9310_irq.h"
#include "la9310_edmaAPI.h"
#include "../drivers/edma/la9310_edma.h"
#include "wmac_m4.h"

#define RXC                 ( ( volatile uint32_t * ) ( WMAC_TCMU_BASE + WMAC_RXC_OFF ) )
#define RXS                 ( ( volatile uint32_t * ) ( WMAC_TCMU_BASE + WMAC_RXS_OFF ) )
#define POISON              0xA5A5A5A5u
#define DSSS_MARK           0x1000u
#define WRX_FCS_OK          0x100u
#define WDS_CCK             2u
#define WDS_DECODED         3u
#define BATCH_MAX           32u
#define BACKOFF_CYC         6400u       /* 20 us at 320 MHz: idle-hook wake-ups paused after a wake-up; doubled (up to
                                         * one tick) while wake-ups find nothing to take (a stale slot, RX off) */
#define BACKOFF_MAX         245760u

extern struct la9310_info * pLa9310Info;

static TaskHandle_t xRxTask;
static pvEdmaHandle xRxEdma;
static volatile uint32_t ulRxOn;
static volatile uint32_t * volatile pNextSlot;
static volatile uint32_t ulBackoffUntil;
static volatile uint32_t ulBackoffCyc = BACKOFF_CYC;
static volatile uint32_t ulMsiOwed;

static struct
{
    uint32_t gen, flags, tcmu_rec, vmask, win_ep, sb_off, hrec_off, hmask, ring_off, tcmu_psdu, tslot, hpsdu_off,
             hslot, evt_bit, stuck_cyc;
} C;
static uint32_t ulK, ulD, ulSigD, ulStuckK, ulStuckT;

static inline volatile uint32_t * pxSlot( uint32_t k )
{
    return ( volatile uint32_t * ) ( C.tcmu_rec + 64u * ( k & C.vmask ) );
}

static inline volatile uint32_t * pxEp( uint32_t off )   /* window offset -> M4 view of host DDR (PCIe outbound) */
{
    return ( volatile uint32_t * ) ( C.win_ep + off );
}

static inline int iPoisoned( volatile uint32_t * s )
{
    uint32_t i, any = 0;

    for( i = 0; i < 16; i++ )
    {
        any |= s[ i ] ^ POISON;
    }
    return any == 0;
}

/* idle hook (wmac_m4.c vApplicationIdleHook): wake the task when record k has landed or an MSI is owed */
void vWmacRxIdle( uint32_t now )
{
    volatile uint32_t * s = pNextSlot;

    if( !ulRxOn || !s || ( int32_t ) ( now - ulBackoffUntil ) < 0 )
    {
        return;
    }
    if( !iPoisoned( s ) ||
        ( ulMsiOwed && !( C.flags & WMAC_RXF_MSI_VEC ) && !( pLa9310Info->pHif->irq_evt_regs.irq_evt_status & ( 1u << C.evt_bit ) ) ) )
    {
        RXS[ RXS_IDLE_WAKES ]++;
        ulBackoffUntil = now + ulBackoffCyc;    /* at most one wake-up per backoff period from here */
        xTaskNotifyGive( xRxTask );
    }
}

/* one eDMA transfer with 32-B reads and writes (P4: 185 MB/s TCMU -> host); 0 = done */
static uint32_t ulEdma32( uint32_t src, uint32_t dst, uint32_t bytes )
{
    edma_tcd_t * tcd = ( edma_tcd_t * ) ( ( edma_channel_info_t * ) xRxEdma )->tcd_addr;
    uint32_t t0 = ulWmacCyc();

    tcd->edma_tcd_saddr = src;
    tcd->edma_tcd_attr_soff = ( 5u << 24 ) | ( 5u << 16 ) | 32u;
    tcd->edma_tcd_nbytes = bytes;
    tcd->edma_tcd_slast = 0;
    tcd->edma_tcd_daddr = dst;
    tcd->edma_tcd_citer_elink_doff = EDMA_TCD_CITER_ELINKYES_CITER | 32u;
    tcd->edma_tcd_dlastsga = 0;
    dmb();
    tcd->edma_tcd_biter_elink_csr = EDMA_TCD_BITER_ELINKYES_BITER | EDMA_TCD_CSR_START;
    while( !( tcd->edma_tcd_biter_elink_csr & EDMA_TCD_CSR_DONE ) && !IN_32( ( uint32_t * ) EDMA_ERR_REG ) )
    {
        if( ( ulWmacCyc() - t0 ) > 3200000u )   /* 10 ms */
        {
            break;
        }
    }
    if( IN_32( ( uint32_t * ) EDMA_ERR_REG ) || !( tcd->edma_tcd_biter_elink_csr & EDMA_TCD_CSR_DONE ) )
    {
        RXS[ RXS_DMA_ERR ]++;
        RXS[ RXS_LAST_ES ] = IN_32( ( uint32_t * ) EDMA_ES_REG );
        OUT_32( EDMA_ERR_REG, 0xFFFFFFFFu );
        return 1;
    }
    return 0;
}

/* record k (16 words in w) -> host record log, PSDU (M3), descriptor d */
static void vForward( uint32_t k, const uint32_t * w )
{
    uint32_t hk = k & C.hmask, i, dsss = ( w[ 3 ] == DSSS_MARK ), seq, status, len, fcs, kind, vq, off = 0;
    uint32_t verdict, sc = 0;
    volatile uint32_t * q;

    if( dsss )
    {
        uint32_t fst = w[ 5 ] & 0xFFFFu;

        seq = w[ 4 ];
        status = fst == WDS_DECODED ? 0 : fst == WDS_CCK ? 1 : 3;
        len = fst == WDS_DECODED ? ( w[ 8 ] & 0xFFFFu ) : 0;
        fcs = fst == WDS_DECODED && ( w[ 8 ] >> 16 );
    }
    else
    {
        seq = w[ 0 ];
        status = w[ 3 ] & 0xFu;
        len = ( w[ 2 ] >> 5 ) & 0xFFFu;
        fcs = ( w[ 3 ] & WRX_FCS_OK ) != 0;
    }
    kind = ( status == 0 && len ) ? WMAC_DK_MPDU : WMAC_DK_RECORD;
    vq = ( 2u * seq + dsss ) & C.vmask;          /* the VSPA's PSDU slot (vspa_rings.psdu_slot) */
    verdict = ( fcs ? WMAC_DV_FCS_OK : 0 ) | WMAC_DV_FIRST | WMAC_DV_LAST | ( dsss ? WMAC_DV_DSSS : 0 ) |
              ( ( status & 0xFu ) << WMAC_DV_STATUS_SHIFT );
    if( kind == WMAC_DK_MPDU )
    {
        if( C.flags & WMAC_RXF_PSDU )
        {
            /* M3: the PSDU sits in TCMU slot vq; copy it to the host's PSDU slot hk (32-B rounded) before the
             * descriptor. Only a record the VSPA verdict says FCS-ok is worth the copy; the rest are announced */
            if( len > C.tslot || len > C.hslot )
            {
                RXS[ RXS_TOOLONG ]++;
            }
            else if( fcs || ( C.flags & WMAC_RXF_PSDU_ALL ) )
            {
                uint32_t src = C.tcmu_psdu + vq * C.tslot;

                off = C.hpsdu_off + hk * C.hslot;
                if( len >= 24 )
                {
                    const volatile uint8_t * p = ( const volatile uint8_t * ) src;

                    sc = ( uint32_t ) p[ 22 ] | ( ( uint32_t ) p[ 23 ] << 8 ) | WMAC_DSC_VALID;
                    if( ( p[ 0 ] & 0x0Cu ) == 0x08u && ( p[ 0 ] & 0x80u ) && len >= 26 )   /* QoS data: TID */
                    {
                        uint32_t qo = ( ( p[ 1 ] & 3u ) == 3u ) ? 30u : 24u;

                        if( len >= qo + 2 )
                        {
                            sc |= ( uint32_t ) ( p[ qo ] & 0x0Fu ) << 16;
                        }
                    }
                }
                if( ulEdma32( src, C.win_ep + off, ( len + 31u ) & ~31u ) == 0 )
                {
                    verdict |= WMAC_DV_PSDU_M4;
                    RXS[ RXS_PSDU_DMA ]++;
                    if( C.flags & WMAC_RXF_FLUSH )
                    {
                        ( void ) *pxEp( off );      /* non-posted read behind the eDMA's posted writes */
                    }
                }
                else
                {
                    off = 0;
                }
            }
        }
        else
        {
            off = C.hpsdu_off + vq * C.hslot;       /* M1: the VSPA itself wrote it into the host's slot vq */
        }
    }
    if( C.flags & WMAC_RXF_REC )
    {
        q = pxEp( C.hrec_off + 64u * hk );
        for( i = 0; i < 16; i++ )
        {
            q[ i ] = w[ i ];
        }
    }
    q = pxEp( C.ring_off + WMAC_RING_DESC + 32u * ( ulD & C.hmask ) );
    q[ 0 ] = WMAC_DESC_MAGIC | ( ulD << 16 );
    q[ 1 ] = k;
    q[ 2 ] = off;
    q[ 3 ] = ( len & 0x3FFFu ) | ( 1u << 20 ) | ( kind << 26 );    /* index 0, count 1: one MPDU per PPDU (legacy) */
    q[ 4 ] = verdict;
    q[ 5 ] = sc;
    q[ 6 ] = 0;
    q[ 7 ] = ulWmacCyc();
    ulD++;
}

static void vMsi( void )
{
    struct irq_evt_regs * e = &pLa9310Info->pHif->irq_evt_regs;
    uint32_t bit = 1u << C.evt_bit;

    if( !( C.flags & WMAC_RXF_MSI ) || ulSigD == ulD )
    {
        ulMsiOwed = 0;
        return;
    }
    if( C.flags & WMAC_RXF_MSI_VEC )
    {
        vRaiseMsi( pLa9310Info, ( enum la9310_msi_id ) C.evt_bit );   /* edge, no host ack: one per batch */
        RXS[ RXS_MSI ]++;
        ulMsiOwed = 0;
        ulSigD = ulD;
        return;
    }
    if( !( e->irq_evt_en & bit ) )
    {
        RXS[ RXS_MSI_OFF ]++;       /* the host has not enabled (or has masked) the event: it polls */
        ulMsiOwed = 0;
        ulSigD = ulD;
        return;
    }
    if( e->irq_evt_status & bit )
    {
        RXS[ RXS_MSI_DEFER ]++;     /* the last one not cleared yet: retry from the idle hook / next tick */
        ulMsiOwed = 1;
        return;
    }
    iLa9310RaiseIrqEvt( pLa9310Info, ( la9310_irq_evt_bits_t ) C.evt_bit );
    RXS[ RXS_MSI ]++;
    ulMsiOwed = 0;
    ulSigD = ulD;
}

static uint32_t ulService( void )
{
    uint32_t nrec = C.vmask + 1, h, n = 0, t0 = ulWmacCyc(), w[ 16 ], i;
    int32_t lag;

    h = *pxEp( C.sb_off + 8 );          /* status block word 2: rec_head (non-posted read, ~1.2 us) */
    RXS[ RXS_SB_READS ]++;
    RXS[ RXS_VHEAD ] = h;
    lag = ( int32_t ) ( h - ulK );
    if( lag < 0 )
    {
        /* the VSPA restarted (RX off / on: its counters start at 0 again) */
        RXS[ RXS_RESTARTS ]++;
        ulK = h <= nrec ? 0 : h - nrec + 2;
        ulStuckK = ~0u;
    }
    else if( ( uint32_t ) lag > nrec )
    {
        /* a whole TCMU log lap behind (or attached to a running station): skip to the oldest slot that is safe */
        RXS[ RXS_LAPS ]++;
        RXS[ RXS_LOST ] += ( uint32_t ) lag - nrec + 2;
        ulK = h - nrec + 2;
        ulStuckK = ~0u;
    }
    while( ( int32_t ) ( h - ulK ) > 0 && n < BATCH_MAX )
    {
        volatile uint32_t * s = pxSlot( ulK );

        if( iPoisoned( s ) )
        {
            /* announced, not in TCMU: still landing, or lost (its slot re-poisoned / never written). A later slot
             * that has landed proves this one lost; otherwise give it stuck_cyc */
            uint32_t j, now = ulWmacCyc();

            for( j = ulK + 1; ( int32_t ) ( h - j ) > 0; j++ )
            {
                if( !iPoisoned( pxSlot( j ) ) )
                {
                    break;
                }
            }
            if( ( int32_t ) ( h - j ) > 0 )
            {
                RXS[ RXS_STUCK ] += j - ulK;
                ulK = j;
                ulStuckK = ~0u;
                continue;
            }
            if( ulStuckK != ulK )
            {
                ulStuckK = ulK;
                ulStuckT = now;
            }
            else if( now - ulStuckT > C.stuck_cyc )
            {
                RXS[ RXS_STUCK ] += h - ulK;
                ulK = h;
                ulStuckK = ~0u;
            }
            break;
        }
        for( i = 0; i < 16; i++ )
        {
            w[ i ] = s[ i ];
        }
        for( i = 0; i < 16; i++ )
        {
            if( w[ i ] == POISON )      /* a 64-B DMA caught half way (never seen so far): once more */
            {
                uint32_t c0 = ulWmacCyc();

                RXS[ RXS_PARTIAL ]++;
                while( ( ulWmacCyc() - c0 ) < 200u )
                {
                }
                for( i = 0; i < 16; i++ )
                {
                    w[ i ] = s[ i ];
                }
                break;
            }
        }
        for( i = 0; i < 16; i++ )
        {
            s[ i ] = POISON;
        }
        vForward( ulK, w );
        ulK++;
        n++;
    }
    pNextSlot = pxSlot( ulK );
    RXS[ RXS_K ] = ulK;
    if( n )
    {
        dmb();
        *pxEp( C.ring_off ) = ulD;      /* the head word last (posted, after the data it announces) */
        RXS[ RXS_D ] = ulD;
        RXS[ RXS_BATCHES ]++;
        RXS[ RXS_FORWARDED ] += n;
        if( n > RXS[ RXS_MAX_BATCH ] )
        {
            RXS[ RXS_MAX_BATCH ] = n;
        }
        t0 = ulWmacCyc() - t0;
        RXS[ RXS_CYC_SUM ] += t0;
        if( t0 > RXS[ RXS_CYC_MAX ] )
        {
            RXS[ RXS_CYC_MAX ] = t0;
        }
    }
    vMsi();
    return n;
}

/* host -> M4: a new generation in RXC = (re)start with that configuration, or stop (flag enable off) */
static void vTakeConfig( void )
{
    uint32_t g = RXC[ RXC_GEN ], i, st = 0, nrec;

    if( RXC[ RXC_MAGIC ] != WMAC_RXC_MAGIC || g == C.gen )
    {
        return;
    }
    ulRxOn = 0;
    pNextSlot = 0;
    C.gen = g;
    C.flags = RXC[ RXC_FLAGS ];
    C.tcmu_rec = RXC[ RXC_TCMU_REC ];
    C.vmask = RXC[ RXC_VMASK ];
    C.win_ep = RXC[ RXC_WIN_EP ];
    C.sb_off = RXC[ RXC_SB_OFF ];
    C.hrec_off = RXC[ RXC_HREC_OFF ];
    C.hmask = RXC[ RXC_HMASK ];
    C.ring_off = RXC[ RXC_RING_OFF ];
    C.tcmu_psdu = RXC[ RXC_TCMU_PSDU ];
    C.tslot = RXC[ RXC_TSLOT ];
    C.hpsdu_off = RXC[ RXC_HPSDU_OFF ];
    C.hslot = RXC[ RXC_HSLOT ];
    C.evt_bit = RXC[ RXC_EVT_BIT ];
    C.stuck_cyc = RXC[ RXC_STUCK_CYC ] ? RXC[ RXC_STUCK_CYC ] : 320000u;
    nrec = C.vmask + 1;
    if( ( nrec & C.vmask ) || nrec > 32 || ( ( C.hmask + 1 ) & C.hmask ) || C.hmask > 255 ||
        ( C.tcmu_rec & 63 ) || C.tcmu_rec < WMAC_TCMU_BASE || C.tcmu_rec + 64 * nrec > 0x2000F000u )
    {
        st = 1;
    }
    if( ( C.flags & WMAC_RXF_PSDU ) &&
        ( ( C.tcmu_psdu & 31 ) || ( C.tslot & 31 ) || ( C.hslot & 31 ) || ( C.hpsdu_off & 31 ) ||
          C.tcmu_psdu < WMAC_TCMU_BASE || C.tcmu_psdu + C.tslot * nrec > 0x2000F000u ) )
    {
        st = 2;
    }
    if( ( C.flags & WMAC_RXF_MSI_VEC ) ? ( C.evt_bit < 6 || C.evt_bit > 7 ) : ( C.evt_bit != WMAC_IRQ_EVT_BIT ) )
    {
        st = 3;
    }
    if( !st && ( C.flags & WMAC_RXF_PSDU ) && !xRxEdma )
    {
        xRxEdma = pEdmaAllocChannel( NULL, NULL );
        if( !xRxEdma )
        {
            st = 4;
        }
    }
    for( i = RXS_K; i < RXS_WORDS; i++ )
    {
        RXS[ i ] = 0;
    }
    if( !st && ( C.flags & WMAC_RXF_ENABLE ) )
    {
        for( i = 0; i < 16 * nrec; i++ )
        {
            ( ( volatile uint32_t * ) C.tcmu_rec )[ i ] = POISON;
        }
        ulD = ulSigD = 0;
        ulMsiOwed = 0;
        ulStuckK = ~0u;
        *pxEp( C.ring_off ) = 0;
        ulK = *pxEp( C.sb_off + 8 );    /* nothing old is taken */
        pNextSlot = pxSlot( ulK );
        RXS[ RXS_K ] = ulK;
        dmb();
        ulRxOn = 1;
    }
    RXS[ RXS_STATUS ] = st;
    RXS[ RXS_ON ] = ulRxOn;
    dmb();
    RXS[ RXS_GEN_ACK ] = g;
}

static void vRxTask( void * pv )
{
    ( void ) pv;
    for( ;; )
    {
        uint32_t woke = ulTaskNotifyTake( pdTRUE, 1 );

        RXS[ RXS_LOOPS ]++;
        if( !woke )
        {
            RXS[ RXS_TICK_WAKES ]++;
        }
        vTakeConfig();
        if( ulRxOn )
        {
            uint32_t n = ulService();

            if( woke && !n )
            {
                RXS[ RXS_EMPTY_WAKES ]++;
                ulBackoffCyc = ulBackoffCyc >= BACKOFF_MAX / 2 ? BACKOFF_MAX : 2 * ulBackoffCyc;
            }
            else if( n )
            {
                ulBackoffCyc = BACKOFF_CYC;
            }
        }
    }
}

void vWmacRxInit( void )
{
    int i;

    for( i = 0; i < RXS_WORDS; i++ )
    {
        RXS[ i ] = 0;
    }
    RXC[ RXC_MAGIC ] = 0;
    C.gen = 0;
    RXS[ RXS_VERSION ] = WMAC_RX_VERSION;
    if( xTaskCreate( vRxTask, "wmrx", configMINIMAL_STACK_SIZE * 2, NULL, WMAC_RX_PRIORITY, &xRxTask ) != pdPASS )
    {
        RXS[ RXS_STATUS ] = 0xDEAD;
        return;
    }
    dmb();
    RXS[ RXS_MAGIC ] = WMAC_RXS_MAGIC;
}

#endif /* LA9310_WIFI_MAC */
