/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * la9310-wifi: PHY header words of an own frame, computed by the M4 outside the SIFS path (owner decision 1,
 * VSPA_2KB_PLAN.md 8; la9310-wifi docs/M4_LOADER.md 6). A C port of the VSPA's kernels/wifi_tx_fecu/src/wtf.sx
 * _wtf_frame_begin / _wtf_dsss_begin parameter computation (and of python/wtf_model.py): the result is the parameter
 * block that the WTF_M4PAR draft of wtf.sx reads instead of computing it. Pure C (no FreeRTOS, no hardware): the host
 * test tools/m4ld/test_txphy.py compiles this file with the host gcc and checks it against the model.
 */
#ifndef WMAC_TXPHY_H
#define WMAC_TXPHY_H

#include <stdint.h>

/* OFDM parameter block (WTF_M4PAR, 7 words): 0 rate word (wtf_tab row RATE & 7), 1 SIZES (N_CBPS << 16 | N_DBPS),
 * 2 N_PAD | N_SYM << 16, 3 w0 (1 << 24 | N_BPSC << 16 | N_SYM + 5), 4..5 L-SIG carrier vector, 6 scrambler seed */
#define WTP_OFDM_WORDS  7
/* DSSS parameter block (WTF_M4PAR, 6 words): 0 D of the first bit, 1 DQPSK start relative to 16 psdu, 2 scrambler
 * seed, 3 code words, 4 w0 (1 << 24 | nslots), 5 PLCP word LENGTH | CRC-16 << 16; plus the 6 PLCP headroom words in
 * front of the PSDU (SYNC x 4, SFD | SIGNAL << 16, LENGTH | CRC << 16) */
#define WTP_DSSS_WORDS  6
#define WTP_PLCP_WORDS  6

/* rate code = the 4-bit PLCP RATE (WTF_RATE_*: 0xB 6, 0xF 9, 0xA 12, 0xE 18, 0x9 24, 0xD 36, 0x8 48, 0xC 54);
 * octets = PSDU incl. FCS (1..4095); seed7 = the scrambler seed. Returns N_SYM (0: bad arguments). */
uint32_t ulWtpOfdm( uint32_t rate_code, uint32_t octets, uint32_t seed7, uint32_t * blk );
/* rate 1 / 2 (Mbit/s), short preamble (2 Mbit/s only), octets: returns nslots (0: bad arguments) */
uint32_t ulWtpDsss( uint32_t rate, uint32_t is_short, uint32_t octets, uint32_t * blk, uint32_t * plcp );
/* 16-bit Galois LFSR of kernels/wifi_mac (WMAC_LFSR_POLY 0xB400): next state */
static inline uint32_t ulWtpLfsr( uint32_t s )
{
    return ( s & 1u ) ? ( ( s >> 1 ) ^ 0xB400u ) : ( s >> 1 );
}

#endif
