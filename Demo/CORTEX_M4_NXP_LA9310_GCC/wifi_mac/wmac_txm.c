/* SPDX-License-Identifier: BSD-3-Clause */
/* la9310-wifi: the M4 TX manager's core (see wmac_txm.h). Compiled into the ON build (wmac_tx.c) and by the host test. */
#include "wmac_txm.h"
#include "wmac_txphy.h"

#define W32( p, i )         ( ( p )[ ( i ) ] )

static void vBarrier( void )
{
    __sync_synchronize();   /* dmb on the M4 */
}

void vWmacTxmInit( WmacTxm * t, uint32_t lfsr )
{
    uint32_t i;
    uint32_t * p = ( uint32_t * ) t;

    for( i = 0; i < sizeof( *t ) / 4u; i++ )
    {
        p[ i ] = 0;
    }
    t->lfsr = lfsr ? lfsr : 0xACE1u;
}

/* the attempt t->att of the request in t->rq into the TXC; 0 or 1 (bad request) */
uint32_t ulWmacTxmBuild( WmacTxm * t, const WmacTxmIo * io )
{
    volatile uint32_t * c = io->win + WMAC_TXC_WIN_OFF / 4u;
    const uint32_t * rq = t->rq;
    uint32_t blk[ 12 ], plcp[ WTP_PLCP_WORDS ], n, i, fl = rq[ RQ_FLAGS ] & 7u, nb, off, slot, k;

    for( i = 0; i < 12; i++ )
    {
        blk[ i ] = 0;
    }
    if( rq[ RQ_LEN ] > ( ( io->atx && ( rq[ RQ_FLAGS ] & RQF_AGGBIT ) ) ? WMAC_TXM_AMPDU_MAX : WMAC_TXM_PSDU_MAX ) ||
        ( rq[ RQ_OFF0 ] & 31u ) || ( rq[ RQ_OFF1 ] & 31u ) ||
        rq[ RQ_OFF0 ] < WMAC_TXM_ROOM || ( rq[ RQ_OFF1 ] && rq[ RQ_OFF1 ] < WMAC_TXM_ROOM ) )
    {
        return 1;
    }
    if( rq[ RQ_FLAGS ] & TF_HT )
    {   /* HT-mixed (docs/HT_TX.md): the HT block, OFDM job and slot; the VSPA's flags stay OFDM */
        n = ( fl & TF_DSSS ) ? 0u : ulWtpHt( rq[ RQ_RATE ], rq[ RQ_LEN ], rq[ RQ_SEED ], ( rq[ RQ_FLAGS ] >> 9 ) & 1u, blk );
        nb = ( WMAC_TXM_ROOM + rq[ RQ_LEN ] + 4u * 9u + 7u ) & ~7u;
        slot = io->slot_ofdm ? io->slot_ofdm : 180u;
    }
    else if( fl & TF_DSSS )
    {
        n = ulWtpDsss( rq[ RQ_RATE ], ( rq[ RQ_FLAGS ] >> 8 ) & 1u, rq[ RQ_LEN ], blk, plcp );
        nb = ( WMAC_TXM_ROOM + rq[ RQ_LEN ] + 7u ) & ~7u;
        slot = io->slot_dsss ? io->slot_dsss : 400u;
    }
    else
    {
        n = ulWtpOfdm( rq[ RQ_RATE ], rq[ RQ_LEN ], rq[ RQ_SEED ], blk );
        nb = ( WMAC_TXM_ROOM + rq[ RQ_LEN ] + 4u * 9u + 7u ) & ~7u;     /* + the 9 zero words the FECU reads */
        slot = io->slot_ofdm ? io->slot_ofdm : 180u;
    }
    if( !n )
    {
        return 1;
    }
    off = ( t->att && rq[ RQ_OFF1 ] ) ? rq[ RQ_OFF1 ] : rq[ RQ_OFF0 ];
    if( fl & TF_DSSS )
    {   /* the PLCP words in front of THIS attempt's copy (SYNC x 4, SFD | SIGNAL, LENGTH | CRC-16) */
        for( k = 0; k < WTP_PLCP_WORDS; k++ )
        {
            W32( io->win, ( off - 24u ) / 4u + k ) = plcp[ k ];
        }
    }
    t->lfsr = ulWtpLfsr( t->lfsr );
    c[ TXC_FLAGS ] = fl;
    c[ TXC_REM ] = ( t->lfsr & t->cw ) * slot;      /* B = LFSR & CW, REM = B x slot (the VSPA MAC's own rule) */
    c[ TXC_OFF0 ] = off - WMAC_TXM_ROOM;
    c[ TXC_N0 ] = nb | WJ_DESC;
    if( io->atx )
    {   /* the PSDU stream (make STA_ATX=1): the first job <= 1088 octets, the VSPA refills from octet 1024 on */
        uint32_t ofdm = !( fl & TF_DSSS ) || ( rq[ RQ_FLAGS ] & TF_HT );

        c[ TXC_N0 ] = ( ( ofdm && nb > WMAC_ATX_FIRST ) ? WMAC_ATX_FIRST : nb ) | WJ_DESC;
        c[ TXC_LEFT ] = ( ofdm && nb > 1024u ) ? nb - 1024u : 0u;
        c[ TXC_SRC ] = off - WMAC_TXM_ROOM + 1024u;
    }
    for( i = 0; i < 3; i++ )
    {
        c[ TXC_GAIN + i ] = ( fl & TF_DSSS ) ? 0u : rq[ RQ_GAIN + i ];
    }
    for( i = 0; i < WTP_HT_WORDS; i++ )
    {
        c[ TXC_PAR + i ] = blk[ i ];        /* (OFDM / DSSS: words 7..10 zero) */
    }
    vBarrier();
    t->seq = ( t->seq + 1u ) & 0xFFFFFFu;           /* (the answer carries 24 bits of it) */
    if( !t->seq )
    {
        t->seq = 1;                                 /* 0 = "no command" (the image's start value) */
    }
    c[ TXC_SEQ ] = t->seq;                          /* last: a new SEQ is the VSPA's "take it" */
    t->attempts++;
    return 0;
}

static void vFinish( WmacTxm * t, const WmacTxmIo * io, uint32_t res, uint32_t level, uint32_t nw )
{
    if( io->stat )
    {
        volatile uint32_t * e = io->stat + ST_WORDS * ( t->stat_head & io->smask );

        e[ 0 ] = t->rq[ RQ_COOKIE ];
        e[ 1 ] = res | ( t->att + 1u ) << 8;
        e[ 2 ] = level;
        e[ 3 ] = nw;
        vBarrier();
    }
    t->stat_head++;
    if( res == S_ACKED )
    {
        t->acked++;
    }
    else if( res == S_NOACK )
    {
        t->noack++;
    }
    else if( res == S_CCA_TO )
    {
        t->cca++;
    }
    else
    {
        t->dropped++;
    }
    t->busy = 0;
    t->tail++;
}

void vWmacTxmReset( WmacTxm * t, const WmacTxmIo * io )
{
    if( io->atx )
    {
        vWmacAtxReset( t, io );
        return;
    }
    io->win[ WMAC_TXC_WIN_OFF / 4u + TXC_SEQ ] = 0;
    vBarrier();
    t->sth = 0;                 /* the restarted image's st_head */
    t->reissue = t->busy;
}

uint32_t ulWmacTxmStep( WmacTxm * t, const WmacTxmIo * io, uint32_t host_head )
{
    volatile const uint32_t * sb = io->win + WMAC_SB_WIN_OFF / 4u;
    uint32_t i;

    if( io->atx )
    {
        return ulWmacAtxStep( t, io, host_head );
    }
    if( t->busy && t->reissue )
    {   /* after a restart: the same attempt again under a new SEQ (the backoff is drawn again) */
        t->reissue = 0;
        t->sth = sb[ SB_ST_HEAD ];
        if( ulWmacTxmBuild( t, io ) == 0 )
        {
            t->kicks++;
            return 1;
        }
        vFinish( t, io, S_DROPPED, 0, sb[ SB_NW ] );
    }
    if( t->busy && sb[ SB_ST_HEAD ] != t->sth )
    {
        uint32_t res = sb[ SB_TXRES ];

        t->sth = sb[ SB_ST_HEAD ];
        if( ( res >> 8 ) != t->seq )
        {
            t->stale++;                         /* not this attempt's answer (a restart in between): wait */
        }
        else
        {
            res &= 0xFFu;
            if( res == S_NOACK && t->att + 1u < t->rq[ RQ_RLIM ] )
            {
                t->att++;
                t->retries++;
                t->cw = 2u * t->cw + 1u;        /* CW = min(2 CW + 1, CWmax) */
                if( t->cw > ( t->rq[ RQ_CW ] >> 16 ) )
                {
                    t->cw = t->rq[ RQ_CW ] >> 16;
                }
                if( ulWmacTxmBuild( t, io ) == 0 )
                {
                    t->kicks++;
                    return 1;
                }
                res = S_DROPPED;
            }
            vFinish( t, io, res, sb[ SB_TXLVL ], sb[ SB_NW ] );
        }
    }
    /* signed: a host head BEHIND the tail (a re-attach that read a stale index) is "nothing posted", never a lap of
     * stale entries */
    while( !t->busy && io->ring && ( int32_t ) ( host_head - t->tail ) > 0 )
    {
        volatile uint32_t * q = io->ring + RQ_WORDS * ( t->tail & io->rmask );

        for( i = 0; i < RQ_WORDS; i++ )
        {
            t->rq[ i ] = q[ i ];
        }
        if( t->rq[ RQ_MAGIC ] != RQ_MAGIC_V || t->rq[ RQ_RLIM ] == 0 )
        {
            t->bad++;
            t->att = 0;
            vFinish( t, io, S_DROPPED, 0, sb[ SB_NW ] );
            t->dropped--;
            continue;
        }
        t->att = 0;
        t->cw = t->rq[ RQ_CW ] & 0xFFFFu;
        t->sth = sb[ SB_ST_HEAD ];
        if( ulWmacTxmBuild( t, io ) )
        {
            t->bad++;
            vFinish( t, io, S_DROPPED, 0, sb[ SB_NW ] );
            t->dropped--;
            continue;
        }
        t->busy = 1;
        t->kicks++;
        return 1;
    }
    return 0;
}

uint32_t ulWmacTxmStage( volatile uint32_t * stg, uint32_t seed7, uint32_t ampdu )
{
    static const uint32_t rate[ 3 ] = { 0xBu, 0xAu, 0x9u };     /* 6, 12, 24 Mbit/s */
    uint32_t blk[ 8 ], plcp[ WTP_PLCP_WORDS ], i, k, n = 0, len;

    ( void ) ulWtpDsss( 1, 0, 14, blk, plcp );
    for( k = 0; k < WTP_PLCP_WORDS; k++ )
    {
        stg[ 10 + k ] = plcp[ k ];
    }
    for( k = 0; k < WTP_DSSS_WORDS; k++ )
    {
        stg[ 32 + n++ ] = blk[ k ];
    }
    for( len = 14; len <= ( ampdu ? 32u : 14u ); len += 18 )
    {
        for( i = 0; i < 3; i++ )
        {
            ( void ) ulWtpOfdm( rate[ i ], len, seed7, blk );
            for( k = 0; k < WTP_OFDM_WORDS; k++ )
            {
                stg[ 32 + n++ ] = blk[ k ];
            }
        }
    }
    vBarrier();
    return n;
}

uint32_t ulWmacTxmWake( WmacTxmWake * w, uint32_t sth, uint32_t head, uint32_t gen, uint32_t rst )
{
    uint32_t r = ( sth != w->v[ 0 ] ) | ( head != w->v[ 1 ] ) | ( gen != w->v[ 2 ] ) | ( rst != w->v[ 3 ] );

    w->v[ 0 ] = sth;
    w->v[ 1 ] = head;
    w->v[ 2 ] = gen;
    w->v[ 3 ] = rst;
    return r;
}
