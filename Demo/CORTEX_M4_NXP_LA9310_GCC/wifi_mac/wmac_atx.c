/* SPDX-License-Identifier: BSD-3-Clause */
/* la9310-wifi: HT TX A-MPDUs, the TX manager's ATX mode (see wmac_atx.h; la9310-wifi docs/AMPDU_TX.md). Pure C. */
#include "wmac_txm.h"
#include "wmac_txphy.h"

#define W32( p, i )         ( ( p )[ ( i ) ] )
#define SB_ANSREC           0u          /* status-block word 0: the answer's record (the VSPA's, make STA_ATX=1) */
#define SB_REC_HEAD         2u
#define FC_RETRY            0x0800u
#define NULL_DELIM          0x4E140000u /* length 0: CRC-8 0x14, signature 0x4E (octets 00 00 14 4E) */

static void vBarrier( void )
{
    __sync_synchronize();
}

/* the reflected CRC-32 (0xEDB88320) by nibbles */
static const uint32_t ulNib[ 16 ] = {
    0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu, 0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
    0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu, 0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu
};

static uint32_t ulReg( uint32_t r, uint32_t b )
{
    r ^= b & 0xFFu;
    r = ( r >> 4 ) ^ ulNib[ r & 15u ];
    return ( r >> 4 ) ^ ulNib[ r & 15u ];
}

uint32_t ulWmacAtxCrc( const uint8_t * p, uint32_t n )
{
    uint32_t r = 0xFFFFFFFFu, i;

    for( i = 0; i < n; i++ )
    {
        r = ulReg( r, p[ i ] );
    }
    return ~r;
}

uint32_t ulWmacAtxRetryFcs( uint32_t len )
{
    /* CRC-32 is affine: FCS(M ^ D) = FCS(M) ^ R(D), R the register run from 0 over D = the Retry bit alone */
    uint32_t r = 0, i;

    if( len < 6u )
    {
        return 0;
    }
    r = ulReg( r, 0 );
    r = ulReg( r, FC_RETRY >> 8 );
    for( i = 2; i < len - 4u; i++ )
    {
        r = ( r >> 4 ) ^ ulNib[ r & 15u ];
        r = ( r >> 4 ) ^ ulNib[ r & 15u ];
    }
    return r;
}

uint32_t ulWmacAtxDelim( uint32_t len )
{
    uint32_t v = ( len & 0xFFFu ) << 4, c = 0xFFu, i, fb, o = 0;

    for( i = 0; i < 16u; i++ )
    {
        fb = ( ( v >> i ) & 1u ) ^ ( c >> 7 );
        c = ( ( c << 1 ) & 0xFFu ) ^ ( fb ? 0x07u : 0u );
    }
    c ^= 0xFFu;
    for( i = 0; i < 8u; i++ )
    {
        o |= ( ( c >> ( 7u - i ) ) & 1u ) << i;     /* sent c7 first */
    }
    return v | o << 16 | 0x4Eu << 24;
}

static volatile uint32_t * pxRq( const WmacTxmIo * io, uint32_t i )
{
    return io->ring + RQ_WORDS * ( i & io->rmask );
}

static void vPut8( const WmacTxmIo * io, uint32_t off, uint32_t v )
{
    ( ( volatile uint8_t * ) io->win )[ off ] = ( uint8_t ) v;
}

static void vPutFcs( const WmacTxmIo * io, uint32_t off, uint32_t fcs )
{
    uint32_t i;

    for( i = 0; i < 4u; i++ )
    {
        vPut8( io, off + i, fcs >> ( 8u * i ) );
    }
}

/* the TID's WinStart: the oldest SN still pending (ring order = SN order of the TID), else the next one */
static uint32_t ulWs( const WmacTxm * t, const WmacTxmIo * io, uint32_t tid )
{
    const WmacAtx * a = &t->a;
    uint32_t i;

    for( i = t->tail; i != a->scan; i++ )
    {
        uint32_t k = i & io->rmask;
        volatile uint32_t * q = pxRq( io, i );

        if( a->st[ k ] != AS_DONE && ( q[ RQ_FLAGS ] & TF_AGG ) && ( ( q[ RQ_SNT ] >> 12 ) & 15u ) == tid )
        {
            return q[ RQ_SNT ] & 0xFFFu;
        }
    }
    return ( a->ses[ tid ].last_sn + 1u ) & 0xFFFu;
}

static void vStatus( WmacTxm * t, const WmacTxmIo * io, uint32_t i )
{
    WmacAtx * a = &t->a;
    uint32_t k = i & io->rmask, res = a->res[ k ];

    if( io->stat )
    {
        volatile uint32_t * e = io->stat + ST_WORDS * ( t->stat_head & io->smask );

        e[ 0 ] = pxRq( io, i )[ RQ_COOKIE ];
        e[ 1 ] = res | ( uint32_t ) a->tries[ k ] << 8 |
                 ( a->car[ k ] ? ( uint32_t ) a->plen[ k ] << 16 | ( uint32_t ) a->pack[ k ] << 24 : 0u );
        e[ 2 ] = a->level;
        e[ 3 ] = a->nw;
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
    a->st[ k ] = AS_FREE;
}

static void vDone( WmacAtx * a, uint32_t k, uint32_t res )
{
    a->st[ k ] = AS_DONE;
    a->res[ k ] = ( uint8_t ) res;
}

/* the BA (ssn, bitmap) over the MPDUs sent of TID tid (tries > 0, not done): acked ones done, the others pending or
 * given up (tries spent: done NOACK, the window must move: a BAR); the PPDU's counts on its first MPDU */
static void vApplyBa( WmacTxm * t, const WmacTxmIo * io, uint32_t tid, uint32_t ssn, uint32_t lo, uint32_t hi,
                      uint32_t have )
{
    WmacAtx * a = &t->a;
    uint32_t j, nack = 0;

    for( j = 0; j < a->n; j++ )
    {
        uint32_t i = a->cur[ j ], k = i & io->rmask, d = ( ( pxRq( io, i )[ RQ_SNT ] & 0xFFFu ) - ssn ) & 0xFFFu;
        uint32_t ok = have && d < 64u && ( ( d < 32u ? lo >> d : hi >> ( d - 32u ) ) & 1u );

        if( ok )
        {
            vDone( a, k, S_ACKED );
            nack++;
        }
        else if( a->tries[ k ] >= pxRq( io, i )[ RQ_RLIM ] )
        {
            vDone( a, k, S_NOACK );
            a->mpdu_drop++;
            a->ses[ tid ].bar = 1;          /* the recipient's window must move past it */
        }
        else
        {
            a->st[ k ] = AS_PEND;
            a->mpdu_retry++;
        }
    }
    if( a->n )
    {   /* the counts of the A-MPDU (or, after a BAR, of the MPDUs its BA spoke for) on its first MPDU */
        for( j = 0; j < a->n; j++ )
        {
            uint32_t k = a->cur[ j ] & io->rmask;

            a->plen[ k ] = ( uint8_t ) a->n;
            a->pack[ k ] = ( uint8_t ) nack;
            a->car[ k ] = j == 0;
        }
    }
}

/* the BlockAckReq of tid (SSN = its WinStart) into assembly buffer abuf; -> its PSDU's window offset */
static uint32_t ulBar( WmacTxm * t, const WmacTxmIo * io, uint32_t tid )
{
    const WmacAtxIo * x = io->atx;
    uint32_t off = x->asm_off[ t->a.abuf ] + WMAC_TXM_ROOM, w[ 6 ], i;
    uint32_t ra0 = t->a.ses[ tid ].ra0, ra1 = t->a.ses[ tid ].ra1;
    uint8_t b[ 20 ];

    w[ 0 ] = 0x0084u;                                       /* FC BlockAckReq, Duration 0 */
    w[ 1 ] = ra0;
    w[ 2 ] = ra1 | ( W32( io->win, 4u ) & 0xFFFFu ) << 16;             /* TA: the station (config words 4, 5) */
    w[ 3 ] = W32( io->win, 4u ) >> 16 | ( W32( io->win, 5u ) & 0xFFFFu ) << 16;
    w[ 4 ] = ( tid << 12 | 4u ) | ulWs( t, io, tid ) << 20;  /* BAR control: compressed, TID; SSC = SSN << 4 */
    for( i = 0; i < 20u; i++ )
    {
        b[ i ] = ( uint8_t ) ( w[ i >> 2 ] >> ( 8u * ( i & 3u ) ) );
    }
    w[ 5 ] = ulWmacAtxCrc( b, 20 );
    for( i = 0; i < 6u; i++ )
    {
        W32( io->win, off / 4u + i ) = w[ i ];
    }
    for( i = 0; i < 9u; i++ )
    {
        W32( io->win, off / 4u + 6u + i ) = 0;
    }
    vBarrier();
    return off;
}

/* the A-MPDU of a->cur[0..n) into assembly buffer abuf: -> its PSDU octets */
static uint32_t ulAssemble( WmacTxm * t, const WmacTxmIo * io )
{
    WmacAtx * a = &t->a;
    const WmacAtxIo * x = io->atx;
    uint32_t p = x->asm_off[ a->abuf ] + WMAC_TXM_ROOM, pos = 0, j, end = 0;

    for( j = 0; j < a->n; j++ )
    {
        volatile uint32_t * q = pxRq( io, a->cur[ j ] );
        uint32_t k = a->cur[ j ] & io->rmask, len = q[ RQ_LEN ], b = ( pos + 4u + 31u ) & ~31u, fcs = q[ RQ_FCS ];

        while( pos + 4u < b )
        {
            W32( io->win, ( p + pos ) / 4u ) = NULL_DELIM;
            pos += 4u;
        }
        W32( io->win, ( p + pos ) / 4u ) = ulWmacAtxDelim( len );
        vBarrier();
        x->copy( io, p + b, q[ RQ_OFF0 ], ( len + 31u ) & ~31u );
        if( a->tries[ k ] )
        {   /* a retransmission: the Retry bit and its FCS */
            W32( io->win, ( p + b ) / 4u ) = q[ RQ_W0 ] | FC_RETRY;
            fcs ^= ulWmacAtxRetryFcs( len );
        }
        vPutFcs( io, p + b + len - 4u, fcs );
        end = b + len;
        pos = end;
        while( pos & 3u )
        {
            vPut8( io, p + pos, 0 );
            pos++;
        }
    }
    for( j = 0; j < 9u; j++ )
    {
        W32( io->win, ( p + pos ) / 4u + j ) = 0;       /* the bit stage's tail / pad words */
    }
    vBarrier();
    return end;
}

/* the octets an A-MPDU of the first n of cur occupies with one more MPDU of len octets appended */
static uint32_t ulGrow( uint32_t total, uint32_t len )
{
    uint32_t b = ( ( ( total + 3u ) & ~3u ) + 4u + 31u ) & ~31u;

    return b + len;
}

static void vTakeSessions( WmacTxm * t, const WmacTxmIo * io )
{
    WmacAtx * a = &t->a;
    uint32_t i;

    for( i = 0; i < WMAC_ATX_TIDS; i++ )
    {
        uint32_t w0 = io->atx->ba[ 2u * i ], w1 = io->atx->ba[ 2u * i + 1u ];
        WmacAtxSes * s = &a->ses[ i ];

        if( ( w0 & WMAC_ATX_BA_ON ) && !s->on )
        {
            s->last_sn = ( ( w0 >> 16 ) - 1u ) & 0xFFFu;
            s->bar = 0;
        }
        s->on = w0 & WMAC_ATX_BA_ON;
        s->buf = ( w0 >> 8 ) & 0xFFu;
        if( s->buf == 0 || s->buf > 64u )
        {
            s->buf = 64u;
        }
        s->max_len = w1 & 0xFFFFFFu;
        s->max_sub = w1 >> 24;
        if( s->max_sub == 0 || s->max_sub > WMAC_ATX_SUB_MAX )
        {
            s->max_sub = WMAC_ATX_SUB_MAX;
        }
    }
}

/* a request copied into t->rq for ulWmacTxmBuild */
static void vRqCopy( WmacTxm * t, const WmacTxmIo * io, uint32_t i )
{
    volatile uint32_t * q = pxRq( io, i );
    uint32_t w;

    for( w = 0; w < RQ_WORDS; w++ )
    {
        t->rq[ w ] = q[ w ];
    }
}

static uint32_t ulSend( WmacTxm * t, const WmacTxmIo * io )
{
    if( ulWmacTxmBuild( t, io ) )
    {
        return 0;
    }
    t->busy = 1;
    t->kicks++;
    return 1;
}

/* the BlockAckReq of tid (SSN = its WinStart); its BA speaks for the MPDUs sent before that are still pending */
static uint32_t ulSendBar( WmacTxm * t, const WmacTxmIo * io, uint32_t tid )
{
    WmacAtx * a = &t->a;
    const WmacAtxIo * x = io->atx;
    uint32_t i, k, w;

    a->kind = AK_BAR;
    a->tid = tid;
    a->n = 0;
    for( i = t->tail; i != a->scan && a->n < WMAC_ATX_SUB_MAX; i++ )
    {
        volatile uint32_t * r = pxRq( io, i );

        k = i & io->rmask;
        if( a->st[ k ] == AS_PEND && a->tries[ k ] && ( r[ RQ_FLAGS ] & TF_AGG ) && ( ( r[ RQ_SNT ] >> 12 ) & 15u ) == tid )
        {
            a->cur[ a->n++ ] = i;
        }
    }
    a->abuf ^= 1u;
    for( w = 0; w < RQ_WORDS; w++ )
    {
        t->rq[ w ] = 0;
    }
    t->rq[ RQ_MAGIC ] = RQ_MAGIC_V;
    t->rq[ RQ_FLAGS ] = TF_NEED_ACK | TF_CCA;
    t->rq[ RQ_RATE ] = 0x9u;                    /* OFDM 24 Mbit/s (a mandatory rate) */
    t->rq[ RQ_LEN ] = 24u;
    t->rq[ RQ_OFF0 ] = ulBar( t, io, tid );
    t->rq[ RQ_RLIM ] = WMAC_ATX_BAR_RLIM;
    t->rq[ RQ_CW ] = a->ses[ tid ].rq;
    t->rq[ RQ_SEED ] = 0x5Du;
    for( w = 0; w < 3u; w++ )
    {
        t->rq[ RQ_GAIN + w ] = x->ba[ 2u * WMAC_ATX_TIDS + w ];      /* the host's OFDM 24 gain words */
    }
    t->att = 0;
    t->cw = a->ses[ tid ].rq & 0xFFFFu;
    a->bars++;
    if( !ulSend( t, io ) )
    {
        a->kind = AK_NONE;
        a->ses[ tid ].bar = 0;
        return 0;
    }
    return 1;
}

/* pick and send the next PPDU: a BAR due, an A-MPDU of the oldest aggregatable MPDU's TID, or the oldest frame alone */
static uint32_t ulNext( WmacTxm * t, const WmacTxmIo * io )
{
    WmacAtx * a = &t->a;
    const WmacAtxIo * x = io->atx;
    uint32_t i, k, e0 = ~0u, tid, mcs, ws, total = 0, ndbps, lim;
    volatile uint32_t * q;
    static const uint16_t nd[ 8 ] = { 26, 52, 78, 104, 156, 208, 234, 260 };

    for( tid = 0; tid < WMAC_ATX_TIDS; tid++ )
    {
        if( a->ses[ tid ].on && a->ses[ tid ].bar )
        {
            return ulSendBar( t, io, tid );     /* a BlockAckReq first (no BA came, or MPDUs were given up) */
        }
    }
    for( i = t->tail; i != a->scan; i++ )
    {
        k = i & io->rmask;
        if( a->st[ k ] == AS_NEW || a->st[ k ] == AS_PEND )
        {
            e0 = i;
            break;
        }
    }
    if( e0 == ~0u )
    {
        return 0;
    }
    q = pxRq( io, e0 );
    tid = ( q[ RQ_SNT ] >> 12 ) & 15u;
    if( !( q[ RQ_FLAGS ] & TF_AGG ) || tid >= WMAC_ATX_TIDS || !a->ses[ tid ].on )
    {   /* alone (legacy, management, EAPOL, an HT frame outside a session): the PH3 rules; from the second
         * transmission on the Retry bit set in place and the FCS corrected (no second copy) */
        k = e0 & io->rmask;
        vRqCopy( t, io, e0 );
        t->rq[ RQ_FLAGS ] &= ~( TF_AGG | RQF_AGGBIT );
        t->att = a->tries[ k ];
        if( t->att && !t->rq[ RQ_OFF1 ] && !a->patched[ k ] )
        {
            W32( io->win, t->rq[ RQ_OFF0 ] / 4u ) = t->rq[ RQ_W0 ] | FC_RETRY;
            vPutFcs( io, t->rq[ RQ_OFF0 ] + t->rq[ RQ_LEN ] - 4u, t->rq[ RQ_FCS ] ^ ulWmacAtxRetryFcs( t->rq[ RQ_LEN ] ) );
            vBarrier();
            a->patched[ k ] = 1;
        }
        if( !t->att )
        {
            t->cw = t->rq[ RQ_CW ] & 0xFFFFu;
        }
        a->kind = AK_SINGLE;
        a->n = 1;
        a->cur[ 0 ] = e0;
        a->st[ k ] = AS_INFL;
        a->tries[ k ]++;
        if( !ulSend( t, io ) )
        {
            vDone( a, k, S_DROPPED );
            t->bad++;
            t->dropped--;
            a->kind = AK_NONE;
        }
        return t->busy;
    }
    mcs = q[ RQ_RATE ] & 7u;
    ws = ulWs( t, io, tid );
    ndbps = nd[ mcs ];
    lim = ( WMAC_ATX_NSYM_MAX * ndbps - 22u ) / 8u;     /* the PPDU time */
    if( a->ses[ tid ].max_len && a->ses[ tid ].max_len < lim )
    {
        lim = a->ses[ tid ].max_len;
    }
    if( x->asm_size - WMAC_TXM_ROOM - 4u * 9u - 64u < lim )
    {
        lim = x->asm_size - WMAC_TXM_ROOM - 4u * 9u - 64u;  /* (the copies' 32-octet rounding behind the end) */
    }
    a->kind = AK_AMPDU;
    a->tid = tid;
    a->mcs = mcs;
    a->n = 0;
    a->ses[ tid ].ra0 = W32( io->win, q[ RQ_OFF0 ] / 4u + 1u );                /* the recipient: its A1 (for a BAR) */
    a->ses[ tid ].ra1 = W32( io->win, q[ RQ_OFF0 ] / 4u + 2u ) & 0xFFFFu;
    a->ses[ tid ].rq = q[ RQ_CW ];
    for( i = e0; i != a->scan && a->n < a->ses[ tid ].max_sub; i++ )
    {
        volatile uint32_t * r = pxRq( io, i );
        uint32_t nt;

        k = i & io->rmask;
        if( ( a->st[ k ] != AS_NEW && a->st[ k ] != AS_PEND ) || !( r[ RQ_FLAGS ] & TF_AGG ) ||
            ( ( r[ RQ_SNT ] >> 12 ) & 15u ) != tid || ( r[ RQ_RATE ] & 7u ) != mcs ||
            ( ( ( r[ RQ_SNT ] & 0xFFFu ) - ws ) & 0xFFFu ) >= a->ses[ tid ].buf )
        {
            continue;
        }
        nt = ulGrow( total, r[ RQ_LEN ] );
        if( a->n && nt > lim )
        {
            break;
        }
        total = nt;
        a->cur[ a->n++ ] = i;
    }
    vRqCopy( t, io, e0 );
    a->abuf ^= 1u;
    t->rq[ RQ_LEN ] = ulAssemble( t, io );
    t->rq[ RQ_FLAGS ] = ( t->rq[ RQ_FLAGS ] & ~TF_AGG ) | RQF_AGGBIT | TF_NEED_ACK;
    t->rq[ RQ_OFF0 ] = x->asm_off[ a->abuf ] + WMAC_TXM_ROOM;
    t->rq[ RQ_OFF1 ] = 0;
    t->rq[ RQ_RLIM ] = 1;
    t->att = 0;
    t->cw = a->ses[ tid ].cw ? a->ses[ tid ].cw : ( t->rq[ RQ_CW ] & 0xFFFFu );
    for( i = 0; i < a->n; i++ )
    {
        k = a->cur[ i ] & io->rmask;
        a->st[ k ] = AS_INFL;
        a->tries[ k ]++;
        {   /* the highest SN sent (modulo 4096): the WinStart behind it when nothing is pending */
            uint32_t sn = pxRq( io, a->cur[ i ] )[ RQ_SNT ] & 0xFFFu;

            if( ( ( sn - a->ses[ tid ].last_sn ) & 0xFFFu ) < 2048u )
            {
                a->ses[ tid ].last_sn = sn;
            }
        }
    }
    a->ampdus++;
    a->mpdus += a->n;
    if( !ulSend( t, io ) )
    {
        for( i = 0; i < a->n; i++ )
        {
            vDone( a, a->cur[ i ] & io->rmask, S_DROPPED );
        }
        t->bad++;
        a->kind = AK_NONE;
        return 0;
    }
    return 1;
}

/* the answer of the PPDU in flight (res, the record of its answer): 1 = handled, 0 = its record is not there yet */
static uint32_t ulAnswer( WmacTxm * t, const WmacTxmIo * io, uint32_t res, uint32_t rec )
{
    WmacAtx * a = &t->a;
    uint32_t w[ 16 ], j, k, have = 0, lo = 0, hi = 0, ssn = 0;

    if( a->kind == AK_SINGLE )
    {
        k = a->cur[ 0 ] & io->rmask;
        if( res == S_NOACK && a->tries[ k ] < pxRq( io, a->cur[ 0 ] )[ RQ_RLIM ] )
        {
            t->retries++;
            t->cw = 2u * t->cw + 1u;
            if( t->cw > ( pxRq( io, a->cur[ 0 ] )[ RQ_CW ] >> 16 ) )
            {
                t->cw = pxRq( io, a->cur[ 0 ] )[ RQ_CW ] >> 16;
            }
            a->st[ k ] = AS_PEND;           /* (the next step sends it again: the Retry bit in place) */
        }
        else
        {
            vDone( a, k, res );
        }
        return 1;
    }
    if( res == S_ACKED )
    {
        int r = io->atx->rec ? io->atx->rec( io, rec, w ) : -1;

        if( r == 0 )
        {
            return 0;
        }
        if( r > 0 && ( w[ 3 ] & 0x100u ) && ( w[ 8 ] & 0xFFu ) == 0x94u && w[ 9 ] == W32( io->win, 4u ) &&
            ( w[ 10 ] & 0xFFFFu ) == ( W32( io->win, 5u ) & 0xFFFFu ) && ( w[ 12 ] & 4u ) &&
            ( ( w[ 12 ] >> 12 ) & 15u ) == a->tid )
        {   /* the AP's compressed Block Ack */
            have = 1;
            ssn = ( w[ 12 ] >> 20 ) & 0xFFFu;
            lo = w[ 13 ];
            hi = w[ 14 ];
            a->ba_ok++;
        }
        else if( r > 0 && ( w[ 8 ] & 0xFFu ) == 0xD4u && a->kind == AK_AMPDU && a->n == 1 )
        {   /* an ACK for a one-MPDU A-MPDU */
            have = 1;
            ssn = pxRq( io, a->cur[ 0 ] )[ RQ_SNT ] & 0xFFFu;
            lo = 1;
            a->ba_ok++;
        }
        else
        {
            a->ba_bad++;
        }
    }
    if( a->kind == AK_BAR )
    {
        if( !have && res == S_NOACK && t->att + 1u < WMAC_ATX_BAR_RLIM )
        {   /* the BAR once more */
            t->att++;
            t->retries++;
            t->cw = 2u * t->cw + 1u;
            if( ulWmacTxmBuild( t, io ) == 0 )
            {
                t->busy = 1;
                t->kicks++;
                return 2;
            }
        }
        a->ses[ a->tid ].bar = 0;
        if( have )
        {
            a->bar_ok++;
        }
        vApplyBa( t, io, a->tid, ssn, lo, hi, have );
        return 1;
    }
    /* the A-MPDU */
    if( !have )
    {
        a->ba_none++;
        a->ses[ a->tid ].bar = 1;           /* no Block Ack: ask with a BlockAckReq first */
        a->ses[ a->tid ].cw = 2u * ( a->ses[ a->tid ].cw ? a->ses[ a->tid ].cw : ( t->rq[ RQ_CW ] & 0xFFFFu ) ) + 1u;
        if( a->ses[ a->tid ].cw > ( t->rq[ RQ_CW ] >> 16 ) )
        {
            a->ses[ a->tid ].cw = t->rq[ RQ_CW ] >> 16;
        }
        for( j = 0; j < a->n; j++ )
        {
            a->st[ a->cur[ j ] & io->rmask ] = AS_PEND;
        }
        return 1;
    }
    a->ses[ a->tid ].cw = 0;
    vApplyBa( t, io, a->tid, ssn, lo, hi, 1 );
    return 1;
}

void vWmacAtxReset( WmacTxm * t, const WmacTxmIo * io )
{
    WmacAtx * a = &t->a;
    uint32_t j;

    io->win[ WMAC_TXC_WIN_OFF / 4u + TXC_SEQ ] = 0;
    io->win[ WMAC_TXC_WIN_OFF / 4u + TXC_LEFT ] = 0;    /* (the restarted image must not refill from a stale stream) */
    vBarrier();
    t->sth = 0;
    if( t->busy )
    {   /* the PPDU in work goes out again after the start */
        for( j = 0; j < a->n; j++ )
        {
            uint32_t k = a->cur[ j ] & io->rmask;

            if( a->st[ k ] == AS_INFL )
            {
                a->st[ k ] = AS_PEND;
                if( a->tries[ k ] )
                {
                    a->tries[ k ]--;
                }
            }
        }
        if( a->kind == AK_BAR )
        {
            a->ses[ a->tid ].bar = 1;
        }
        t->busy = 0;
        a->kind = AK_NONE;
        a->wait = 0;
    }
}

uint32_t ulWmacAtxStep( WmacTxm * t, const WmacTxmIo * io, uint32_t host_head )
{
    WmacAtx * a = &t->a;
    volatile const uint32_t * sb = io->win + WMAC_SB_WIN_OFF / 4u;
    uint32_t kick = 0, r;

    if( !a->scan )
    {
        a->scan = t->tail;              /* (first ATX step: the ring position so far) */
    }
    if( io->atx->ba[ 2u * WMAC_ATX_TIDS + 3u ] != a->bagen )
    {
        a->bagen = io->atx->ba[ 2u * WMAC_ATX_TIDS + 3u ];
        vTakeSessions( t, io );
    }
    /* intake: the host's new requests (validated once; bad ones complete as dropped in order) */
    while( ( int32_t ) ( host_head - a->scan ) > 0 && ( a->scan - t->tail ) <= io->rmask &&
           ( a->scan - t->tail ) < WMAC_ATX_RING_MAX )
    {
        volatile uint32_t * q = pxRq( io, a->scan );
        uint32_t k = a->scan & io->rmask;

        a->tries[ k ] = 0;
        a->car[ k ] = 0;
        a->patched[ k ] = 0;
        if( q[ RQ_MAGIC ] != RQ_MAGIC_V || q[ RQ_RLIM ] == 0 || q[ RQ_LEN ] > WMAC_TXM_PSDU_MAX || q[ RQ_LEN ] < 6u ||
            ( q[ RQ_OFF0 ] & 31u ) || q[ RQ_OFF0 ] < WMAC_TXM_ROOM ||
            ( ( q[ RQ_FLAGS ] & TF_AGG ) && !( q[ RQ_FLAGS ] & TF_HT ) ) )
        {
            t->bad++;
            vDone( a, k, S_DROPPED );
            t->dropped--;
        }
        else
        {
            a->st[ k ] = AS_NEW;
        }
        a->scan++;
    }
    /* the answer of the PPDU in flight */
    if( t->busy && ( a->wait || sb[ SB_ST_HEAD ] != t->sth ) )
    {
        uint32_t res = sb[ SB_TXRES ];

        if( !a->wait )
        {
            t->sth = sb[ SB_ST_HEAD ];
            if( ( res >> 8 ) != t->seq )
            {
                t->stale++;
                res = 0;
            }
            else
            {
                a->ans_res = res & 0xFFu;
                a->ans_rec = sb[ SB_ANSREC ];
                a->level = sb[ SB_TXLVL ];
                a->nw = sb[ SB_NW ];
            }
        }
        if( a->wait || res )
        {
            t->busy = 0;
            r = ulAnswer( t, io, a->ans_res, a->ans_rec );
            if( r == 0 )
            {   /* the answer's record has not landed: again soon (it is mirrored right behind the status block) */
                t->busy = 1;
                a->wait = 1;
                a->waits++;
                return 2;
            }
            a->wait = 0;
            if( r == 2 )
            {
                return 1;                   /* (a BAR retry is on its way) */
            }
            a->kind = AK_NONE;
            io->win[ WMAC_TXC_WIN_OFF / 4u + TXC_LEFT ] = 0;
        }
    }
    /* statuses in request order */
    while( t->tail != a->scan && a->st[ t->tail & io->rmask ] == AS_DONE )
    {
        vStatus( t, io, t->tail );
        t->tail++;
    }
    if( !t->busy )
    {
        kick = ulNext( t, io );
        while( t->tail != a->scan && a->st[ t->tail & io->rmask ] == AS_DONE )
        {
            vStatus( t, io, t->tail );
            t->tail++;
        }
    }
    return kick;
}
