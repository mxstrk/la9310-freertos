/* SPDX-License-Identifier: BSD-3-Clause */
/* la9310-wifi: PHY header words of an own frame (see wmac_txphy.h). Compiled into the ON build and by the host test. */
#include "wmac_txphy.h"

/* kernels/wifi_tx_fecu/include/wtf_tab.h (python/gen_wtf_tab.py): 8 rate words, 16 L-SIG rows of 2 words */
static const uint32_t ulWtfTab[ 40 ] =
{
    0xC01D903Du, 0x600D5029u, 0x300D5015u, 0x180D5003u, 0xD89DD03Du, 0x909DD029u,
    0x489DD015u, 0x249DD003u, 0x64B69B09u, 0x000090D0u, 0x2DB68B40u, 0x0000B450u,
    0x6DB29912u, 0x00009442u, 0x6CB60D82u, 0x000090D2u, 0x64DA2912u, 0x0000B4C2u,
    0x369A0D92u, 0x0000B0D0u, 0xA6932D90u, 0x0000B444u, 0xA4DB2D12u, 0x00009160u,
    0x36DB0D80u, 0x0000D860u, 0xB6D32924u, 0x00009844u, 0xB4DA0004u, 0x00009164u,
    0x36904800u, 0x0000D964u, 0xA4024924u, 0x0000D944u, 0x00820024u, 0x0000D160u,
    0x20904020u, 0x0000D849u, 0x24004124u, 0x00009201u
};

uint32_t ulWtpOfdm( uint32_t rate_code, uint32_t octets, uint32_t seed7, uint32_t * blk )
{
    uint32_t rw, ndbps, nbpsc, nbits, nsym, npad, sig, v0 = 0, v1 = 0, i;

    if( !( rate_code & 8u ) || octets == 0 || octets > 4095u )
    {
        return 0;
    }
    rw = ulWtfTab[ rate_code & 7u ];
    ndbps = rw >> 24;
    nbpsc = ( rw >> 1 ) & 7u;
    nbits = 8u * octets + 22u;                  /* SERVICE + PSDU + tail */
    nsym = ( nbits + ndbps - 1u ) / ndbps;
    npad = nsym * ndbps - nbits;
    sig = ( rate_code & 15u ) | ( octets << 4 );     /* RATE | LENGTH << 4: the L-SIG rows are linear in its bits */
    for( i = 0; i < 16; i++ )
    {
        if( sig & ( 1u << i ) )
        {
            v0 ^= ulWtfTab[ 8 + 2 * i ];
            v1 ^= ulWtfTab[ 9 + 2 * i ];
        }
    }
    blk[ 0 ] = rw;
    blk[ 1 ] = ( 48u * nbpsc ) << 16 | ndbps;
    blk[ 2 ] = npad | nsym << 16;
    blk[ 3 ] = 1u << 24 | nbpsc << 16 | ( nsym + 5u );
    blk[ 4 ] = v0;
    blk[ 5 ] = v1;
    blk[ 6 ] = ( seed7 & 0x7Fu ) | ( ( rw >> 13 ) & 7u ) << 24;
    return nsym;
}

static void vLsig( uint32_t sig, uint32_t * v )
{
    uint32_t i;

    v[ 0 ] = v[ 1 ] = 0;
    for( i = 0; i < 16; i++ )
    {
        if( sig & ( 1u << i ) )
        {
            v[ 0 ] ^= ulWtfTab[ 8 + 2 * i ];
            v[ 1 ] ^= ulWtfTab[ 9 + 2 * i ];
        }
    }
}

/* HT MCS 0..7: N_BPSC | modulation code << 4 | puncturing period << 8 | N_DBPS << 16 */
static const uint32_t ulHtMcs[ 8 ] =
{
    1u | 0u << 4 | 2u << 8 | 26u << 16, 2u | 1u << 4 | 2u << 8 | 52u << 16, 2u | 1u << 4 | 6u << 8 | 78u << 16,
    4u | 2u << 4 | 2u << 8 | 104u << 16, 4u | 2u << 4 | 6u << 8 | 156u << 16, 6u | 3u << 4 | 4u << 8 | 208u << 16,
    6u | 3u << 4 | 6u << 8 | 234u << 16, 6u | 3u << 4 | 10u << 8 | 260u << 16
};

/* the 48 HT-SIG bits (bit i at bit i % 32 of word i / 32) -> the two carrier vectors: BCC 1/2 from state 0 (A then B
 * per bit), each 48-bit half through the legacy BPSK interleaver (coded bit k -> position 3 (k mod 16) + k / 16) */
static void vHtsig( const uint32_t * b, uint32_t * out )
{
    uint32_t i, st = 0, r, a, c, k, half, pos;

    for( i = 0; i < 4; i++ )
    {
        out[ i ] = 0;
    }
    for( i = 0; i < 48; i++ )
    {
        r = ( ( ( b[ i >> 5 ] >> ( i & 31u ) ) & 1u ) << 6 ) | st;
        a = ( uint32_t ) __builtin_parity( r & 0133u );
        c = ( uint32_t ) __builtin_parity( r & 0171u );
        st = r >> 1;
        for( k = 2 * i; k < 2 * i + 2; k++ )
        {
            half = k / 48u;
            pos = 3u * ( ( k % 48u ) % 16u ) + ( k % 48u ) / 16u;
            out[ 2 * half + ( pos >> 5 ) ] |= ( k & 1u ? c : a ) << ( pos & 31u );
        }
    }
}

uint32_t ulWtpHt( uint32_t mcs, uint32_t octets, uint32_t seed7, uint32_t flags, uint32_t * blk )
{
    uint32_t m, nbpsc, mod, plen, ndbps, nbits, nsym, npad, b[ 2 ], i, crc, fb;

    if( mcs > 7u || octets == 0 || octets > 65535u )   /* (A-MPDUs: the 16-bit HT LENGTH, la9310-wifi docs/AMPDU_TX.md) */
    {
        return 0;
    }
    m = ulHtMcs[ mcs ];
    nbpsc = m & 15u;
    mod = ( m >> 4 ) & 15u;
    plen = ( m >> 8 ) & 15u;
    ndbps = m >> 16;
    nbits = 8u * octets + 22u;
    nsym = ( nbits + ndbps - 1u ) / ndbps;
    if( 3u * nsym + 9u > 4095u )
    {
        return 0;               /* the spoofed L-SIG LENGTH: TXTIME <= 5.484 ms (aPPDUMaxTime) */
    }
    npad = nsym * ndbps - nbits;
    blk[ 0 ] = 1u | nbpsc << 1 | mod << 4 | 1u << 8 | 1u << 12 | 1u << 16;
    blk[ 1 ] = ( 52u * nbpsc ) << 16 | ndbps;
    blk[ 2 ] = npad | nsym << 16;
    blk[ 3 ] = 1u << 24 | WTP_HT_W0 | nbpsc << 16 | ( nsym + 9u );
    vLsig( 0xBu | ( 3u * nsym + 9u ) << 4, blk + 4 );   /* 6 Mbit/s, the spoofed LENGTH: TXTIME = 36 + 4 N_SYM us */
    blk[ 6 ] = ( seed7 & 0x7Fu ) | plen << 24;
    /* HT-SIG1: MCS (7), CBW 20 (0), HT LENGTH (16); HT-SIG2: smoothing 1, not sounding 1, reserved 1, aggregation,
     * STBC 0 (2), FEC 0 (BCC), short GI 0, N_ESS 0 (2), CRC-8 (8, c7 first), tail (6) */
    b[ 0 ] = mcs | octets << 8 | 1u << 24 | 1u << 25 | 1u << 26 | ( flags & WTP_HT_AGG ) << 27;
    b[ 1 ] = 0;
    crc = 0xFFu;
    for( i = 0; i < 34; i++ )
    {
        fb = ( ( b[ i >> 5 ] >> ( i & 31u ) ) ^ ( crc >> 7 ) ) & 1u;
        crc = ( ( crc << 1 ) & 0xFFu ) ^ ( fb ? 0x07u : 0u );
    }
    crc ^= 0xFFu;
    for( i = 0; i < 8; i++ )
    {
        uint32_t bit = 34u + i;
        b[ bit >> 5 ] |= ( ( crc >> ( 7u - i ) ) & 1u ) << ( bit & 31u );
    }
    vHtsig( b, blk + 7 );
    return nsym;
}

uint32_t ulWtpDsss( uint32_t rate, uint32_t is_short, uint32_t octets, uint32_t * blk, uint32_t * plcp )
{
    uint32_t len, h, r, crc, i, lng, nsym, one = rate == 1 ? ( 1u << 30 ) : 0u;

    if( ( rate != 1 && rate != 2 ) || ( is_short && rate != 2 ) || octets == 0 || octets > 4095u )
    {
        return 0;
    }
    lng = !is_short;
    len = ( 8u * octets ) >> ( rate - 1u );     /* LENGTH in microseconds */
    h = rate * 10u | len << 16;                 /* SIGNAL | SERVICE (0) << 8 | LENGTH << 16 */
    r = h ^ 0xFFFFu;                            /* CRC-16 CCITT, bit-reflected, preset ones, over 32 bits */
    for( i = 0; i < 32; i++ )
    {
        r = ( r & 1u ) ? ( ( r >> 1 ) ^ 0x8408u ) : ( r >> 1 );
    }
    crc = ~r & 0xFFFFu;
    nsym = len + ( lng ? 192u : 96u );
    blk[ 0 ] = 0u - ( ( lng ? 192u : 72u ) + one );
    blk[ 1 ] = ( lng ? 0u : 0u - 48u ) + one;
    blk[ 2 ] = lng ? 0x1Bu : 0x6Cu;
    blk[ 3 ] = ( nsym + 15u ) >> 4;
    blk[ 4 ] = 1u << 24 | ( nsym >> 2 );
    blk[ 5 ] = len | crc << 16;
    for( i = 0; i < 4; i++ )
    {
        plcp[ i ] = lng ? 0xFFFFFFFFu : 0u;     /* SYNC: ones (long), zeros (short) */
    }
    plcp[ 4 ] = ( lng ? 0xF3A0u : 0x05CFu ) | ( rate * 10u ) << 16;    /* SFD | SIGNAL << 16 */
    plcp[ 5 ] = blk[ 5 ];
    return nsym >> 2;
}
