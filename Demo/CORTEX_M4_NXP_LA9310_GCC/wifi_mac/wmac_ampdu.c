/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * la9310-wifi: the M4's walk over a stage-2 A-MPDU PSDU (wmac_ampdu.h; la9310-wifi docs/ST2_VSPA.md 6.1). The walk
 * reproduces the VSPA's exactly:
 *
 *   off = 0; prev = None
 *   while off + 4 <= LENGTH:
 *       v = u32(off)
 *       if prev: prev.ok = (v >> 12) & 1; emit(prev); prev = None
 *       L = v & 0xFFF
 *       if L == 0: off += 4; continue
 *       prev = MPDU(off + 4, L)
 *       off += 4 + ((L + 3) & ~3)
 *   if prev: prev.ok = record.w7 & 1; emit(prev)
 *
 * plus one guard the VSPA's stream implies: an MPDU whose L runs past LENGTH never ended (the VSPA's last verdict is
 * the MPDU before it): it is reported truncated and bad, word 7 is not its verdict.
 */
#ifdef LA9310_WIFI_MAC

#include "wmac_ampdu.h"

uint32_t ulWmacAmpWalk( const volatile uint32_t * psdu, uint32_t length, uint32_t last_ok, uint32_t * ent,
                        uint32_t max )
{
    uint32_t off = 0, n = 0, pend = 0, pi = 0;

    while( off + 4u <= length )
    {
        uint32_t v = psdu[ off >> 2 ], l, at;

        if( pend )
        {
            if( pi < max )
            {
                ent[ pi ] |= ( ( v >> 12 ) & 1u ) ? WMAC_AE_OK : 0u;
            }
            pend = 0;
        }
        l = v & 0xFFFu;
        if( !l )
        {
            off += 4u;
            continue;
        }
        at = off + 4u;
        if( n < max )
        {
            ent[ n ] = at | ( l << 13 ) | ( at + l > length ? WMAC_AE_TRUNC : 0u );
        }
        if( at + l > length )
        {
            n++;
            break;          /* truncated: no verdict follows */
        }
        pi = n++;
        pend = 1;
        off = at + ( ( l + 3u ) & ~3u );
    }
    if( pend && pi < max && last_ok )
    {
        ent[ pi ] |= WMAC_AE_OK;
    }
    return n;
}

uint32_t ulWmacMpduSc( const volatile uint8_t * m, uint32_t len )
{
    uint32_t sc;

    if( len < 24u )
    {
        return 0;
    }
    sc = ( uint32_t ) m[ 22 ] | ( ( uint32_t ) m[ 23 ] << 8 ) | ( 1u << 31 );
    if( ( m[ 0 ] & 0x8Cu ) == 0x88u )   /* QoS data: TID from the QoS control field */
    {
        uint32_t qo = ( ( m[ 1 ] & 3u ) == 3u ) ? 30u : 24u;

        if( len >= qo + 2u )
        {
            sc |= ( uint32_t ) ( m[ qo ] & 0x0Fu ) << 16;
        }
    }
    return sc;
}

uint32_t ulWmacMpduQosToUs( const volatile uint8_t * m, uint32_t len, uint32_t own0, uint32_t own1 )
{
    uint32_t a0, a1;

    if( len < 26u || ( m[ 0 ] & 0x8Cu ) != 0x88u )
    {
        return 0;
    }
    a0 = ( uint32_t ) m[ 4 ] | ( ( uint32_t ) m[ 5 ] << 8 ) | ( ( uint32_t ) m[ 6 ] << 16 ) | ( ( uint32_t ) m[ 7 ] << 24 );
    a1 = ( uint32_t ) m[ 8 ] | ( ( uint32_t ) m[ 9 ] << 8 );
    return a0 == own0 && a1 == ( own1 & 0xFFFFu );
}

#endif /* LA9310_WIFI_MAC */
