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
    blk[ 6 ] = seed7 & 0x7Fu;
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
