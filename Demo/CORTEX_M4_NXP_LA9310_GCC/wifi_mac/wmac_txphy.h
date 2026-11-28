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
 * 2 N_PAD | N_SYM << 16, 3 w0 (1 << 24 | N_BPSC << 16 | N_SYM + 5), 4..5 L-SIG carrier vector, 6 scrambler seed |
 * the puncturing period << 24 (2 / 4 / 6; the HT TX image -DWSTA_HTTX=1 writes BCC_CONFIG from it, older images mask
 * it out of SC_CONFIG) */
#define WTP_OFDM_WORDS  7
/* HT-mixed parameter block (la9310-wifi docs/HT_TX.md, the -DWSTA_HTTX=1 image; 11 words): words 0..6 as OFDM with the
 * HT row (rate word: 1 | N_BPSC << 1 | modulation << 4 | channel type 1 << 8 | 1 << 12 | 1 << 16; SIZES 52 N_BPSC <<
 * 16 | N_DBPS; w0 1 << 24 | 1 << 20 (HT) | N_BPSC << 16 | N_SYM + 9; the spoofed L-SIG: 6 Mbit/s, LENGTH 3 N_SYM + 9;
 * the period 2 / 4 / 6 / 10 in word 6), 7..8 HT-SIG1, 9..10 HT-SIG2 carrier vectors (BCC 1/2, the legacy interleaver;
 * the slot engine rotates them: QBPSK) */
#define WTP_HT_WORDS    11
#define WTP_HT_W0       ( 1u << 20 )
#define WTP_HT_AGG      1u          /* flags: the HT-SIG aggregation bit */
/* DSSS parameter block (WTF_M4PAR, 6 words): 0 D of the first bit, 1 DQPSK start relative to 16 psdu, 2 scrambler
 * seed, 3 code words, 4 w0 (1 << 24 | nslots), 5 PLCP word LENGTH | CRC-16 << 16; plus the 6 PLCP headroom words in
 * front of the PSDU (SYNC x 4, SFD | SIGNAL << 16, LENGTH | CRC << 16) */
#define WTP_DSSS_WORDS  6
#define WTP_PLCP_WORDS  6

/* rate code = the 4-bit PLCP RATE (WTF_RATE_*: 0xB 6, 0xF 9, 0xA 12, 0xE 18, 0x9 24, 0xD 36, 0x8 48, 0xC 54);
 * octets = PSDU incl. FCS (1..4095); seed7 = the scrambler seed. Returns N_SYM (0: bad arguments). */
uint32_t ulWtpOfdm( uint32_t rate_code, uint32_t octets, uint32_t seed7, uint32_t * blk );
/* mcs 0..7 (20 MHz, one stream, long GI, BCC), octets = PSDU incl. FCS (1..4095), seed7, flags WTP_HT_AGG: returns
 * N_SYM (0: bad arguments) */
uint32_t ulWtpHt( uint32_t mcs, uint32_t octets, uint32_t seed7, uint32_t flags, uint32_t * blk );
/* rate 1 / 2 (Mbit/s), short preamble (2 Mbit/s only), octets: returns nslots (0: bad arguments) */
uint32_t ulWtpDsss( uint32_t rate, uint32_t is_short, uint32_t octets, uint32_t * blk, uint32_t * plcp );
/* 16-bit Galois LFSR of kernels/wifi_mac (WMAC_LFSR_POLY 0xB400): next state */
static inline uint32_t ulWtpLfsr( uint32_t s )
{
    return ( s & 1u ) ? ( ( s >> 1 ) ^ 0xB400u ) : ( s >> 1 );
}

#endif
