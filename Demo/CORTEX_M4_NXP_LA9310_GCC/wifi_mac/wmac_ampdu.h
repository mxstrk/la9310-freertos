/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * la9310-wifi: the M4's walk over a stage-2 A-MPDU PSDU (la9310-wifi docs/ST2_VSPA.md 6, docs/ST2_HOST.md).
 *
 * The stage-2 VSPA image (tag 0x57530222) de-aggregates in real time and leaves the PSDU in its TCMU slot with every
 * 4-octet word where a delimiter was expected REPLACED by a verdict word V: bits 11..0 L = the length of the MPDU
 * that starts right behind V (0: no MPDU starts here, skip 4 octets), bit 12 P = the FCS verdict of the MPDU that
 * ended right in front of V; bits 31..13 are 0. The last MPDU's verdict is the record's word 7 (0 / 1); a plain PSDU
 * has the residue constant DEBB20E3 there. This file only reads those words: no CRC, no delimiter check, no FCS (the
 * VSPA did them). Pure C, no RTOS: also compiled on the host by wifi_mac/test/ (synthetic TCMU images).
 */
#ifndef WMAC_AMPDU_H
#define WMAC_AMPDU_H

#include <stdint.h>

#define WMAC_AMP_RESIDUE    0xDEBB20E3u /* record word 7 of a plain PSDU (the CRC-32 residue constant) */
#define WMAC_AMP_DSSS_MARK  0x1000u     /* record word 3 of a raw DSSS record */
#define WMAC_AMP_MAX        63u         /* MPDUs per A-MPDU in the descriptors (6-bit index / count fields) */

/* one walk entry: bits 12..0 the MPDU's first octet in the PSDU, 24..13 L (incl. FCS), 25 FCS ok, 26 truncated (the
 * MPDU runs past the PSDU's LENGTH: never complete, reported bad) */
#define WMAC_AE_OFF( e )    ( ( e ) & 0x1FFFu )
#define WMAC_AE_LEN( e )    ( ( ( e ) >> 13 ) & 0xFFFu )
#define WMAC_AE_OK          ( 1u << 25 )
#define WMAC_AE_TRUNC       ( 1u << 26 )

/* the record (16 words) is a decoded A-MPDU: OFDM, HT (SIG bit 31), status 0, word 7 a verdict, not the residue */
static inline int iWmacRecIsAmpdu( const uint32_t * w )
{
    return w[ 3 ] != WMAC_AMP_DSSS_MARK && ( w[ 2 ] >> 31 ) && ( w[ 3 ] & 0xFu ) == 0 && w[ 7 ] != WMAC_AMP_RESIDUE;
}

/* the PSDU length of an OFDM record: HT LENGTH (16 bits) or the L-SIG's (12 bits) */
static inline uint32_t ulWmacRecLen( const uint32_t * w )
{
    return ( w[ 2 ] >> 31 ) ? ( ( w[ 2 ] >> 5 ) & 0xFFFFu ) : ( ( w[ 2 ] >> 5 ) & 0xFFFu );
}

/* walk the verdict words of the PSDU at psdu (word aligned, length octets; last_ok = record word 7 & 1).
 * Stores up to max entries into ent, returns the number of MPDUs found (may exceed max: those are not stored). */
uint32_t ulWmacAmpWalk( const volatile uint32_t * psdu, uint32_t length, uint32_t last_ok, uint32_t * ent,
                        uint32_t max );

/* descriptor word 5 of an MPDU of len octets at m: sequence control | TID << 16 (QoS data) | valid << 31 */
uint32_t ulWmacMpduSc( const volatile uint8_t * m, uint32_t len );

/* 1: QoS data (FC & 0x8C = 0x88) with A1 = own (own0 = octets 0..3, own1 = octets 4..5, little endian) */
uint32_t ulWmacMpduQosToUs( const volatile uint8_t * m, uint32_t len, uint32_t own0, uint32_t own1 );

#endif
