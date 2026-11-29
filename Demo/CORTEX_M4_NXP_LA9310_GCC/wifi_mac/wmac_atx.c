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

static uint32_t ulTidOf( volatile const uint32_t * q )
{
    return ( q[ RQ_SNT ] >> 12 ) & 15u;
}

/* (ATX2) the MCS of try number `tries` (0 = the first) of an aggregatable MPDU: n0 tries at MCS0, then MCS1 */
static uint32_t ulEff( volatile const uint32_t * q, uint32_t tries )
{
    uint32_t r = q[ RQ_RATE ], n0 = RQR_N0( r );

    return ( n0 && tries >= n0 ) ? RQR_MCS1( r ) : r & 7u;
}

/* (ATX2) try number `tries` of a rate-control probe goes out alone (its probe rate), not in an A-MPDU */
static uint32_t ulSoloTry( volatile const uint32_t * q, uint32_t tries )
{
    uint32_t n0 = RQR_N0( q[ RQ_RATE ] );

    return ( q[ RQ_FLAGS ] & TF_SOLO ) && ( n0 == 0 || tries < n0 );
}

/* where the next MPDU of an A-MPDU goes (its delimiter 4 octets before) behind `total` octets: 32-octet aligned */
static uint32_t ulNextPos( uint32_t total )
{
    return ( ( ( total + 3u ) & ~3u ) + 4u + 31u ) & ~31u;
}

/* the octets an A-MPDU of `total` octets occupies with one more MPDU of len octets appended */
static uint32_t ulGrow( uint32_t total, uint32_t len )
{
    return ulNextPos( total ) + len;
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

        if( a->st[ k ] != AS_DONE && ( q[ RQ_FLAGS ] & TF_AGG ) && ulTidOf( q ) == tid )
        {
            return q[ RQ_SNT ] & 0xFFFu;
        }
    }
    return ( a->ses[ tid ].last_sn + 1u ) & 0xFFFu;
}

/* ring entry i is a member of the A-MPDU group (tid, mcs) with WinStart ws: aggregatable, its next try at mcs, not a
 * probe's solo try, inside the recipient's window */
static uint32_t ulMember( const WmacTxm * t, const WmacTxmIo * io, uint32_t i, uint32_t tid, uint32_t mcs, uint32_t ws )
{
    volatile uint32_t * r = pxRq( io, i );
    uint32_t tr = t->a.tries[ i & io->rmask ];

    return ( r[ RQ_FLAGS ] & TF_AGG ) && ulTidOf( r ) == tid && !ulSoloTry( r, tr ) && ulEff( r, tr ) == mcs &&
           ( ( ( r[ RQ_SNT ] & 0xFFFu ) - ws ) & 0xFFFu ) < t->a.ses[ tid ].buf;
}

/* the PPDU-time / peer limit of an A-MPDU of TID tid at mcs in `room` octets */
static uint32_t ulLim( const WmacTxm * t, uint32_t tid, uint32_t mcs, uint32_t room )
{
    static const uint16_t nd[ 8 ] = { 26, 52, 78, 104, 156, 208, 234, 260 };
    uint32_t lim = ( WMAC_ATX_NSYM_MAX * nd[ mcs & 7u ] - 22u ) / 8u;     /* the PPDU time */

    if( t->a.ses[ tid ].max_len && t->a.ses[ tid ].max_len < lim )
    {
        lim = t->a.ses[ tid ].max_len;
    }
    return room < lim ? room : lim;
}

/* an assembly buffer's room from its start (the copies' 32-octet rounding and the 9 tail words behind the end) */
static uint32_t ulRoom( const WmacAtxIo * x )
{
    return x->asm_size - WMAC_TXM_ROOM - 4u * 9u - 64u;
}

/* the two assembly buffers lie back to back (buffer 1 right behind buffer 0): its front room reaches into buffer 0 */
static uint32_t ulAdjacent( const WmacAtxIo * x )
{
    return x->asm_off[ 1 ] == x->asm_off[ 0 ] + x->asm_size;
}

static void vCopy( WmacTxm * t, const WmacTxmIo * io, uint32_t dst, uint32_t src, uint32_t n, uint32_t pre )
{
    io->atx->copy( io, dst, src, n );
    if( pre )
    {
        t->a.cpy_pre += n;
    }
    else
    {
        t->a.cpy_gap += n;
    }
}

static void vNulls( const WmacTxmIo * io, uint32_t p, uint32_t from, uint32_t to )
{
    while( from & 3u )
    {
        vPut8( io, p + from, 0 );
        from++;
    }
    for( ; from < to; from += 4u )
    {
        W32( io->win, ( p + from ) / 4u ) = NULL_DELIM;
    }
}

/* ring entry i as the next subframe of the A-MPDU at window offset p behind `pos` octets: null delimiters so that the
 * MPDU starts 32-octet aligned, its delimiter, the MPDU by eDMA, the Retry bit and its FCS on a retransmission;
 * -> the new end (octets behind p) */
static uint32_t ulPutSub( WmacTxm * t, const WmacTxmIo * io, uint32_t p, uint32_t pos, uint32_t i, uint32_t pre )
{
    volatile uint32_t * q = pxRq( io, i );
    uint32_t k = i & io->rmask, len = q[ RQ_LEN ], b = ulNextPos( pos ), fcs = q[ RQ_FCS ];

    vNulls( io, p, pos, b - 4u );
    W32( io->win, ( p + b - 4u ) / 4u ) = ulWmacAtxDelim( len );
    vBarrier();
    vCopy( t, io, p + b, q[ RQ_OFF0 ], ( len + 31u ) & ~31u, pre );
    if( t->a.tries[ k ] )
    {   /* a retransmission: the Retry bit and its FCS */
        W32( io->win, ( p + b ) / 4u ) = q[ RQ_W0 ] | FC_RETRY;
        fcs ^= ulWmacAtxRetryFcs( len );
    }
    vPutFcs( io, p + b + len - 4u, fcs );
    return b + len;
}

/* the end of an A-MPDU at p: zero pad octets, then the 9 zero words of the bit stage's tail */
static void vTail( const WmacTxmIo * io, uint32_t p, uint32_t end )
{
    uint32_t j;

    while( end & 3u )
    {
        vPut8( io, p + end, 0 );
        end++;
    }
    for( j = 0; j < 9u; j++ )
    {
        W32( io->win, ( p + end ) / 4u + j ) = 0;
    }
    vBarrier();
}

/* the A-MPDU of a->cur[0..n) at window offset p: -> its PSDU octets */
static uint32_t ulAssemble( WmacTxm * t, const WmacTxmIo * io, uint32_t p )
{
    WmacAtx * a = &t->a;
    uint32_t pos = 0, j;

    for( j = 0; j < a->n; j++ )
    {
        pos = ulPutSub( t, io, p, pos, a->cur[ j ], 0 );
    }
    vTail( io, p, pos );
    return pos;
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

/* (ATX2) the prebuilt part back to new MPDUs (a session change, a restart, no room in front of it) */
static void vPbDrop( WmacTxm * t, const WmacTxmIo * io )
{
    WmacAtx * a = &t->a;
    uint32_t i;

    for( i = t->tail; i != a->scan; i++ )
    {
        if( a->st[ i & io->rmask ] == AS_PB )
        {
            a->st[ i & io->rmask ] = AS_NEW;
        }
    }
    a->pb_n = 0;
    a->pb_tot = 0;
}

static uint32_t ulMin255( uint32_t v )
{
    return v > 255u ? 255u : v;
}

/* the BA (ssn, bitmap) over a->cur (the MPDUs of the PPDU, or the pending ones a BAR's BA speaks for): acked ones
 * done, the others pending or given up (tries spent: done NOACK, the window must move: a BAR). The minstrel_ht report
 * (ATX2): every A-MPDU's MPDUs and acked ones go into the per-MCS sums (a BAR's BA adds only its acks: the MPDUs were
 * counted with their PPDU); the first MPDU of cur that completes now at an MCS with a sum carries it; a probe's solo
 * tries are its own report */
static void vApplyBa( WmacTxm * t, const WmacTxmIo * io, uint32_t tid, uint32_t ssn, uint32_t lo, uint32_t hi,
                      uint32_t have )
{
    WmacAtx * a = &t->a;
    uint32_t j;

    for( j = 0; j < a->n; j++ )
    {
        uint32_t i = a->cur[ j ], k = i & io->rmask;
        volatile uint32_t * q = pxRq( io, i );
        uint32_t d = ( ( q[ RQ_SNT ] & 0xFFFu ) - ssn ) & 0xFFFu, tr = a->tries[ k ] ? a->tries[ k ] - 1u : 0u;
        uint32_t ok = have && d < 64u && ( ( d < 32u ? lo >> d : hi >> ( d - 32u ) ) & 1u ), m = ulEff( q, tr ), cnt;

        if( have && d >= 2048u && !io->atx->noatx3 )
        {   /* (ATX3, la9310-wifi docs/W34_RC3.md) behind the BA's SSN (the recipient's WinStartR): it has passed this
             * SN, which it does only after receiving it (we send inside our window and move it by a BAR only after
             * giving up): delivered. Sending it again cannot deliver anything (the recipient drops it as old), and
             * every such try counted as a loss at its MCS (W33: 6 % of the FRITZ!Box's BAs start behind an MPDU of
             * the A-MPDU they answer, harness: 11 % of all MPDU transmissions) */
            ok = 1;
            a->behind++;
        }

        /* (ATX3) a try of a PPDU without BA (unc) counts with the BAR's BA (one transmission, acked or not); without
         * that answer (no BA to the BAR, or the MPDU went out again first) it is not counted at all: our missed BA is
         * not the MCS's loss (W33: BA direct 0.62 -> MCS 4's report ~0.66 against ~0.8 delivered) */
        cnt = a->kind != AK_BAR ? 1u : ( a->unc[ k ] && have );
        a->unc[ k ] = 0;
        if( ulSoloTry( q, tr ) )
        {
            if( a->kind != AK_BAR )
            {   /* a probe's own report: its solo tries (minstrel_ht's sample attempts) and whether one was acked */
                a->plen[ k ] = ( uint8_t ) ulMin255( a->plen[ k ] + 1u );
                a->pack[ k ] = ( uint8_t ) ok;
                a->car[ k ] = 1;
            }
            else if( ok )
            {
                a->pack[ k ] = 1;
            }
        }
        else
        {
            if( cnt && a->acc_len[ m ] < 0xFFFFu )
            {
                a->acc_len[ m ]++;
            }
            if( ok && a->acc_ack[ m ] < a->acc_len[ m ] )
            {
                a->acc_ack[ m ]++;
            }
            a->tot_len[ m ] += cnt;         /* (ATX3: the running sums the host reports per poll, TXM 86..101) */
            a->tot_ack[ m ] += ok;
        }
        if( ok )
        {
            vDone( a, k, S_ACKED );
        }
        else if( a->tries[ k ] >= q[ RQ_RLIM ] )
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
    for( j = 0; j < a->n; j++ )
    {   /* the carriers: the first MPDU completed now at an MCS with a sum (not a probe: it has its own) */
        uint32_t i = a->cur[ j ], k = i & io->rmask, m;
        volatile uint32_t * q = pxRq( io, i );

        if( a->st[ k ] != AS_DONE || ( q[ RQ_FLAGS ] & TF_SOLO ) )
        {
            continue;
        }
        m = ulEff( q, a->tries[ k ] - 1u );
        if( a->acc_len[ m ] )
        {
            a->car[ k ] = 1;
            a->plen[ k ] = ( uint8_t ) ulMin255( a->acc_len[ m ] );
            a->pack[ k ] = ( uint8_t ) ( a->acc_ack[ m ] < a->plen[ k ] ? a->acc_ack[ m ] : a->plen[ k ] );
            a->acc_len[ m ] = ( uint16_t ) ( a->acc_len[ m ] - a->plen[ k ] );
            a->acc_ack[ m ] = ( uint16_t ) ( a->acc_ack[ m ] - a->pack[ k ] );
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
    t->a.if_s = off;
    return off;
}

static void vTakeSessions( WmacTxm * t, const WmacTxmIo * io )
{
    WmacAtx * a = &t->a;
    uint32_t i;

    vPbDrop( t, io );                   /* (ATX2: the prebuilt part was framed for the old parameters) */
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

/* (ATX2) the gain words of the PPDU's MCS from the host's table (else the request's, of its MCS0) */
static void vGainFor( WmacTxm * t, const WmacTxmIo * io, uint32_t mcs )
{
    static const uint8_t mod[ 8 ] = { 0, 1, 1, 2, 2, 3, 3, 3 };
    volatile const uint32_t * g = io->atx->gain;
    uint32_t w;

    if( g && g[ 0 ] )
    {
        for( w = 0; w < 3u; w++ )
        {
            t->rq[ RQ_GAIN + w ] = g[ 3u * mod[ mcs & 7u ] + w ];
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

/* the buffer for a PPDU assembled now: not the one holding the prebuilt part, else not the last one */
static uint32_t ulFreeBuf( const WmacAtx * a )
{
    return a->pb_n ? a->pb_buf ^ 1u : a->abuf ^ 1u;
}

/* the BlockAckReq of tid (SSN = its WinStart); its BA speaks for the MPDUs sent before that are still pending */
static uint32_t ulSendBar( WmacTxm * t, const WmacTxmIo * io, uint32_t tid )
{
    WmacAtx * a = &t->a;
    const WmacAtxIo * x = io->atx;
    uint32_t i, k, w;

    a->kind = AK_BAR;
    a->tid = tid;
    a->solo = 0;
    a->n = 0;
    for( i = t->tail; i != a->scan && a->n < WMAC_ATX_SUB_MAX; i++ )
    {
        volatile uint32_t * r = pxRq( io, i );

        k = i & io->rmask;
        if( a->st[ k ] == AS_PEND && a->tries[ k ] && ( r[ RQ_FLAGS ] & TF_AGG ) && ulTidOf( r ) == tid )
        {
            a->cur[ a->n++ ] = i;
        }
    }
    a->abuf = ulFreeBuf( a );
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

/* the Retry bit of attempt > 0 of a frame sent from its slot, set in place, the FCS corrected (no second copy) */
static void vRetryInPlace( WmacTxm * t, const WmacTxmIo * io, uint32_t k )
{
    if( t->a.tries[ k ] && !t->rq[ RQ_OFF1 ] && !t->a.patched[ k ] )
    {
        W32( io->win, t->rq[ RQ_OFF0 ] / 4u ) = t->rq[ RQ_W0 ] | FC_RETRY;
        vPutFcs( io, t->rq[ RQ_OFF0 ] + t->rq[ RQ_LEN ] - 4u, t->rq[ RQ_FCS ] ^ ulWmacAtxRetryFcs( t->rq[ RQ_LEN ] ) );
        vBarrier();
        t->a.patched[ k ] = 1;
    }
}

/* the session's recipient (for a BAR) and its request's CW from the MPDU q */
static void vSesFrom( WmacTxm * t, const WmacTxmIo * io, uint32_t tid, volatile const uint32_t * q )
{
    WmacAtxSes * s = &t->a.ses[ tid ];

    s->ra0 = W32( io->win, q[ RQ_OFF0 ] / 4u + 1u );                /* the recipient: its A1 */
    s->ra1 = W32( io->win, q[ RQ_OFF0 ] / 4u + 2u ) & 0xFFFFu;
    s->rq = q[ RQ_CW ];
}

/* a->cur[0..n) in flight: tries, the highest SN sent; then the PPDU in t->rq out */
static uint32_t ulGo( WmacTxm * t, const WmacTxmIo * io, uint32_t tid )
{
    WmacAtx * a = &t->a;
    uint32_t i, k;

    for( i = 0; i < a->n; i++ )
    {
        uint32_t sn = pxRq( io, a->cur[ i ] )[ RQ_SNT ] & 0xFFFu;

        k = a->cur[ i ] & io->rmask;
        if( RQR_N0( pxRq( io, a->cur[ i ] )[ RQ_RATE ] ) && a->tries[ k ] >= RQR_N0( pxRq( io, a->cur[ i ] )[ RQ_RATE ] ) )
        {
            a->fallbacks++;                 /* (a try at the second rate) */
        }
        a->st[ k ] = AS_INFL;
        a->tries[ k ]++;
        if( ( ( sn - a->ses[ tid ].last_sn ) & 0xFFFu ) < 2048u )
        {   /* the highest SN sent (modulo 4096): the WinStart behind it when nothing is pending */
            a->ses[ tid ].last_sn = sn;
        }
    }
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

/* the A-MPDU request words: the first MPDU's request, the aggregation bit, the assembled PSDU at p */
static void vAmpduRq( WmacTxm * t, const WmacTxmIo * io, uint32_t e0, uint32_t p, uint32_t len, uint32_t tid,
                      uint32_t mcs )
{
    WmacAtx * a = &t->a;

    vRqCopy( t, io, e0 );
    t->rq[ RQ_FLAGS ] = ( t->rq[ RQ_FLAGS ] & ~( TF_AGG | TF_SOLO ) ) | RQF_AGGBIT | TF_NEED_ACK;
    t->rq[ RQ_RATE ] = mcs;
    vGainFor( t, io, mcs );
    t->rq[ RQ_LEN ] = len;
    t->rq[ RQ_OFF0 ] = p;
    t->rq[ RQ_OFF1 ] = 0;
    t->rq[ RQ_RLIM ] = 1;
    t->att = 0;
    t->cw = a->ses[ tid ].cw ? a->ses[ tid ].cw : ( t->rq[ RQ_CW ] & 0xFFFFu );
    a->kind = AK_AMPDU;
    a->solo = 0;
    a->tid = tid;
    a->mcs = mcs;
    a->if_s = p;
    a->ampdus++;
    a->mpdus += a->n;
}

/* (ATX2) the A-MPDU of group (tid, mcs) with the prebuilt part: the group's pending MPDUs (holes) copied in front of
 * it, its tail trimmed to the limits. 1 = sent, 0 = refused; 2 = no room in front (the part is dropped: assemble
 * anew); 3 = the front alone fills the PPDU (the part stays for the next one) */
static uint32_t ulSendMerged( WmacTxm * t, const WmacTxmIo * io, uint32_t e0, uint32_t tid, uint32_t mcs, uint32_t ws )
{
    WmacAtx * a = &t->a;
    const WmacAtxIo * x = io->atx;
    uint32_t i, k, total = 0, nf, P, S, lo, lim = ulLim( t, tid, mcs, 0xFFFFFFFFu ), end = 0, keep = 0, pos, j;

    a->n = 0;
    for( i = e0; i != a->scan && a->n < a->ses[ tid ].max_sub; i++ )
    {
        uint32_t nt;

        k = i & io->rmask;
        if( a->st[ k ] != AS_PEND || !ulMember( t, io, i, tid, mcs, ws ) )
        {
            continue;
        }
        nt = ulGrow( total, pxRq( io, i )[ RQ_LEN ] );
        if( a->n && nt > lim )
        {
            break;
        }
        total = nt;
        a->cur[ a->n++ ] = i;
    }
    nf = a->n;
    P = nf ? ulNextPos( total ) - 32u : 0u;         /* the prebuilt part's place behind the front (octets) */
    lo = x->asm_off[ a->pb_buf ] + WMAC_TXM_ROOM;
    if( a->pb_buf == 1u && ulAdjacent( x ) )
    {
        lo = x->asm_off[ 0 ] + WMAC_TXM_ROOM;       /* (buffer 0 is free now: the front may reach into it) */
    }
    if( a->pb_p < lo + P )
    {
        vPbDrop( t, io );
        a->pb_rebuild++;
        a->n = 0;
        return 2;
    }
    S = a->pb_p - P;
    for( i = t->tail; i != a->scan; i++ )
    {   /* the prebuilt MPDUs that fit behind the front (count first: nothing changes when none does) */
        k = i & io->rmask;
        if( a->st[ k ] == AS_PB && nf + keep < a->ses[ tid ].max_sub && P + a->pbend[ k ] <= lim )
        {
            keep++;
        }
    }
    if( !keep )
    {   /* (the front alone fills the PPDU: the part stays for the next one) */
        a->n = 0;
        return 3;
    }
    for( i = t->tail; i != a->scan; i++ )
    {
        k = i & io->rmask;
        if( a->st[ k ] != AS_PB )
        {
            continue;
        }
        if( a->n < nf + keep )
        {
            a->cur[ a->n++ ] = i;
            end = a->pbend[ k ];
        }
        else
        {
            a->st[ k ] = AS_NEW;                    /* (trimmed: the next prebuild takes it again) */
        }
    }
    pos = 0;
    for( j = 0; j < nf; j++ )
    {
        pos = ulPutSub( t, io, S, pos, a->cur[ j ], 0 );
    }
    if( nf )
    {   /* nulls up to the prebuilt part's first delimiter, and that delimiter again (the last copy's rounding may
         * have reached it) */
        vNulls( io, S, pos, P + 28u );
        W32( io->win, ( S + P + 28u ) / 4u ) = ulWmacAtxDelim( pxRq( io, a->cur[ nf ] )[ RQ_LEN ] );
    }
    vTail( io, S, P + end );
    a->pb_ppdus++;
    a->pb_mpdus += keep;
    a->pb_front += nf;
    a->abuf = a->pb_buf;
    a->pb_n = 0;
    a->pb_tot = 0;
    vAmpduRq( t, io, a->cur[ 0 ], S, P + end, tid, mcs );
    return ulGo( t, io, tid );
}

/* pick and send the next PPDU: a BAR due, an A-MPDU of the oldest aggregatable MPDU's group (with the prebuilt part
 * when it is that group's), a probe's solo try, or the oldest frame alone */
static uint32_t ulNext( WmacTxm * t, const WmacTxmIo * io )
{
    WmacAtx * a = &t->a;
    const WmacAtxIo * x = io->atx;
    uint32_t i, k, e0 = ~0u, tid, mcs, ws, total = 0, lim, p, buf;
    volatile uint32_t * q;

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
        if( a->st[ k ] == AS_NEW || a->st[ k ] == AS_PEND || a->st[ k ] == AS_PB )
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
    k = e0 & io->rmask;
    tid = ulTidOf( q );
    if( !( q[ RQ_FLAGS ] & TF_AGG ) || tid >= WMAC_ATX_TIDS || !a->ses[ tid ].on )
    {   /* alone (legacy, management, EAPOL, an HT frame outside a session): the PH3 rules; from the second
         * transmission on the Retry bit set in place and the FCS corrected (no second copy) */
        vRqCopy( t, io, e0 );
        t->rq[ RQ_FLAGS ] &= ~( TF_AGG | TF_SOLO | RQF_AGGBIT );
        if( q[ RQ_FLAGS ] & TF_AGG )
        {
            t->rq[ RQ_RATE ] = ulEff( q, a->tries[ k ] );
            vGainFor( t, io, t->rq[ RQ_RATE ] );
        }
        t->att = a->tries[ k ];
        vRetryInPlace( t, io, k );
        if( !t->att )
        {
            t->cw = t->rq[ RQ_CW ] & 0xFFFFu;
        }
        a->kind = AK_SINGLE;
        a->solo = 0;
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
    vSesFrom( t, io, tid, q );
    if( ulSoloTry( q, a->tries[ k ] ) )
    {   /* (ATX2) a rate-control probe: one MPDU, no aggregation, from its slot (the Retry bit in place), at its
         * probe rate; its answer is an ACK (or a BA) like a one-MPDU A-MPDU's */
        vRqCopy( t, io, e0 );
        t->rq[ RQ_FLAGS ] = ( t->rq[ RQ_FLAGS ] & ~( TF_AGG | TF_SOLO | RQF_AGGBIT ) ) | TF_NEED_ACK;
        t->rq[ RQ_RATE ] = ulEff( q, a->tries[ k ] );
        vGainFor( t, io, t->rq[ RQ_RATE ] );
        t->rq[ RQ_RLIM ] = 1;
        t->att = 0;
        vRetryInPlace( t, io, k );
        t->cw = a->ses[ tid ].cw ? a->ses[ tid ].cw : ( t->rq[ RQ_CW ] & 0xFFFFu );
        a->kind = AK_AMPDU;
        a->solo = 1;
        a->tid = tid;
        a->mcs = t->rq[ RQ_RATE ];
        a->n = 1;
        a->cur[ 0 ] = e0;
        a->solos++;
        return ulGo( t, io, tid );
    }
    mcs = ulEff( q, a->tries[ k ] );
    ws = ulWs( t, io, tid );
    if( a->pb_n && a->pb_tid == tid && a->pb_mcs == mcs )
    {
        uint32_t r = ulSendMerged( t, io, e0, tid, mcs, ws );

        if( r < 2u )
        {
            return r;
        }
    }
    buf = ulFreeBuf( a );
    p = x->asm_off[ buf ] + WMAC_TXM_ROOM;
    lim = ulLim( t, tid, mcs, ulRoom( x ) );
    a->n = 0;
    for( i = e0; i != a->scan && a->n < a->ses[ tid ].max_sub; i++ )
    {
        uint32_t nt;

        k = i & io->rmask;
        if( ( a->st[ k ] != AS_NEW && a->st[ k ] != AS_PEND ) || !ulMember( t, io, i, tid, mcs, ws ) )
        {
            continue;
        }
        nt = ulGrow( total, pxRq( io, i )[ RQ_LEN ] );
        if( a->n && nt > lim )
        {
            break;
        }
        total = nt;
        a->cur[ a->n++ ] = i;
    }
    if( !a->n )
    {
        return 0;
    }
    a->abuf = buf;
    total = ulAssemble( t, io, p );
    vAmpduRq( t, io, a->cur[ 0 ], p, total, tid, mcs );
    return ulGo( t, io, tid );
}

/* (ATX2) prebuild: the next A-MPDU's new MPDUs into the free assembly buffer while a PPDU is on air (the TX task calls
 * it right after the kick and on every wake while the PPDU is out); between two MPDU copies it stops as soon as the
 * VSPA's answer is there; at most max MPDUs per call (the TX task yields between them). -> MPDUs added */
uint32_t ulWmacAtxPre( WmacTxm * t, const WmacTxmIo * io, uint32_t max )
{
    WmacAtx * a = &t->a;
    const WmacAtxIo * x = io->atx;
    volatile const uint32_t * sb = io->win + WMAC_SB_WIN_OFF / 4u;
    uint32_t i, k, n = 0, ws, tid;
    volatile uint32_t * q;

    if( !x || !t->busy || a->wait || !a->scan || t->sth != sb[ SB_ST_HEAD ] )
    {
        return 0;
    }
    if( !a->pb_n )
    {   /* a new part: the group of the oldest new aggregatable MPDU */
        uint32_t hi, room, lim, rsv = 0;

        for( i = t->tail; i != a->scan; i++ )
        {
            q = pxRq( io, i );
            tid = ulTidOf( q );
            if( a->st[ i & io->rmask ] == AS_NEW && ( q[ RQ_FLAGS ] & TF_AGG ) && tid < WMAC_ATX_TIDS &&
                a->ses[ tid ].on && !ulSoloTry( q, 0 ) )
            {
                break;
            }
        }
        if( i == a->scan )
        {
            return 0;
        }
        a->pb_tid = tid;
        a->pb_mcs = ulEff( q, 0 );
        a->pb_buf = a->abuf ^ 1u;
        hi = x->asm_off[ a->pb_buf ] + x->asm_size;
        if( a->pb_buf == 0 && ulAdjacent( x ) && a->if_s < x->asm_off[ 1 ] && a->if_s >= x->asm_off[ 0 ] )
        {
            hi = a->if_s - WMAC_TXM_ROOM;   /* (the PPDU on air begins in buffer 0's tail: its front part) */
        }
        if( hi < x->asm_off[ a->pb_buf ] + WMAC_TXM_ROOM + 4u * 9u + 64u + 64u )
        {
            return 0;
        }
        room = hi - x->asm_off[ a->pb_buf ] - WMAC_TXM_ROOM - 4u * 9u - 64u;
        lim = ulLim( t, tid, a->pb_mcs, room );
        if( !( a->pb_buf == 1u && ulAdjacent( x ) ) )
        {
            rsv = ( room - lim ) & ~31u;    /* (room the limit leaves: in front, for holes) */
        }
        a->pb_p = x->asm_off[ a->pb_buf ] + WMAC_TXM_ROOM + rsv;
        a->pb_lim = lim;
        a->pb_tot = 0;
    }
    ws = ulWs( t, io, a->pb_tid );
    for( i = t->tail; i != a->scan && a->pb_n < a->ses[ a->pb_tid ].max_sub && n < max; i++ )
    {
        k = i & io->rmask;
        q = pxRq( io, i );
        if( a->st[ k ] != AS_NEW || !ulMember( t, io, i, a->pb_tid, a->pb_mcs, ws ) )
        {
            continue;
        }
        if( sb[ SB_ST_HEAD ] != t->sth || ulGrow( a->pb_tot, q[ RQ_LEN ] ) > a->pb_lim )
        {
            break;                          /* the answer is there / the part is full */
        }
        a->pb_tot = ulPutSub( t, io, a->pb_p, a->pb_tot, i, 1 );
        a->pbend[ k ] = ( uint16_t ) a->pb_tot;
        a->st[ k ] = AS_PB;
        a->pb_n++;
        n++;
    }
    vBarrier();
    return n;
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

        if( r == 0 && ( !a->solo || io->atx->noatx3 ) )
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
        {   /* an ACK for a one-MPDU A-MPDU (or a probe's solo MPDU) */
            have = 1;
            ssn = pxRq( io, a->cur[ 0 ] )[ RQ_SNT ] & 0xFFFu;
            lo = 1;
            a->ba_ok++;
        }
        else if( a->solo && !io->atx->noatx3 )
        {   /* (ATX3, la9310-wifi docs/W34_RC3.md) a probe's solo MPDU answered: the VSPA's ACK-wait took an ACK (or a
             * Block Ack) to us, but the M4 RX task notes only Block Acks (wmac_rx.c iWmacRxBa: -1 for an ACK's record,
             * 0 until it is forwarded), so no record says more: it is the ACK, at once (no wait for the record).
             * Before (W33 on silicon): every acked probe counted as unanswered (ba_bad), minstrel_ht saw 0 % at each
             * probe rate and kept max_tp at MCS 0 */
            have = 1;
            ssn = pxRq( io, a->cur[ 0 ] )[ RQ_SNT ] & 0xFFFu;
            lo = 1;
            a->ba_ok++;
            a->solo_acks++;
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
    /* the A-MPDU (or a probe's solo MPDU) */
    if( !have )
    {
        uint32_t cwmax = pxRq( io, a->cur[ 0 ] )[ RQ_CW ] >> 16;

        a->ses[ a->tid ].cw = 2u * ( a->ses[ a->tid ].cw ? a->ses[ a->tid ].cw : ( t->rq[ RQ_CW ] & 0xFFFFu ) ) + 1u;
        if( a->ses[ a->tid ].cw > cwmax )
        {
            a->ses[ a->tid ].cw = cwmax;
        }
        if( a->solo )
        {   /* (ATX2) a probe not acked: its next try (the fallback rate: an A-MPDU member) tells; no BAR */
            vApplyBa( t, io, a->tid, 0, 0, 0, 0 );
            return 1;
        }
        a->ba_none++;
        a->ses[ a->tid ].bar = 1;           /* no Block Ack: ask with a BlockAckReq first */
        for( j = 0; j < a->n; j++ )
        {
            uint32_t i = a->cur[ j ];
            volatile uint32_t * q = pxRq( io, i );

            k = i & io->rmask;
            a->st[ k ] = AS_PEND;
            if( !ulSoloTry( q, a->tries[ k ] - 1u ) )
            {
                if( !io->atx->noatx3 )
                {
                    a->unc[ k ] = 1;        /* (ATX3: sent; the BAR's BA counts it, vApplyBa) */
                }
                else if( a->acc_len[ ulEff( q, a->tries[ k ] - 1u ) ] < 0xFFFFu )
                {
                    a->acc_len[ ulEff( q, a->tries[ k ] - 1u ) ]++;     /* (ATX2: counted as sent at once) */
                    a->tot_len[ ulEff( q, a->tries[ k ] - 1u ) ]++;
                }
            }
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
    vPbDrop( t, io );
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
        a->plen[ k ] = 0;
        a->pack[ k ] = 0;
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
        a->unc[ k ] = 0;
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
