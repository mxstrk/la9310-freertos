/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * la9310-wifi: HT TX A-MPDUs on the M4 (la9310-wifi docs/AMPDU_TX.md; the TX manager's ATX mode, wmac_txm.c).
 *
 * Split (the module = the LA9310: VSPA + this M4): the host posts MPDUs (QoS data of a TID with a TX block-ack session,
 * MPDU + FCS in its window slot, TF_AGG | TF_HT) into the M4's request ring like any frame; mac80211 negotiates the
 * session (ADDBA, ampdu_action) and hands its parameters over in the TXM block. The M4 aggregates the ring's MPDUs per
 * TID (same MCS, inside the 64-MPDU window from WinStart, up to the peer's subframes / A-MPDU length and the PPDU time),
 * frames the A-MPDU in an assembly buffer of the window (null delimiters so that every MPDU starts 32-octet aligned for
 * the eDMA, the delimiter with its CRC-8, the MPDU copied by eDMA, padding, 9 zero words behind), sets the Retry bit of
 * a retransmitted MPDU and corrects its FCS (CRC-32 linearity: the FCS of the Retry-bit change, no data read), sends
 * it as one HT PPDU (the VSPA streams the PSDU, make STA_ATX=1), takes the AP's compressed Block Ack from the answer's
 * record (status-block word 0: the record index; the VSPA accepts a BA as the answer), marks each MPDU acked or due for
 * a retry, retransmits the missing ones in the next A-MPDU, sends a BlockAckReq (built here, FCS here) when no BA came
 * or MPDUs were given up, and reports one status per MPDU in request order (attempts, the A-MPDU's length / acked count
 * on the first MPDU of each PPDU for minstrel_ht).
 *
 * ATX2 (la9310-wifi docs/W32_ATX2.md): (1) the next A-MPDU's new MPDUs are prebuilt into the free assembly buffer while
 * a PPDU is on air (ulWmacAtxPre, called by the TX task right after the kick); at the answer the holes and late MPDUs
 * of the same group are copied in front of the prebuilt part (into the free buffer's tail when the buffers are
 * adjacent) or, when there is no room in front, the prebuilt part is dropped and the A-MPDU assembled anew; (2) a
 * per-MPDU two-rate chain from the host's rate control (RQ_RATE: MCS0 | MCS1 << 8 | n0 << 12: n0 tries at MCS0, the
 * rest at MCS1; aggregation groups by the MCS of the MPDU's next try); (3) TF_SOLO: a rate-control probe goes out as a
 * PPDU of its own (no aggregation, from its slot) while it is at its probe rate, then falls back to MCS1 like any
 * MPDU; (4) the minstrel_ht report: every PPDU's MPDUs / acked (a BAR's BA adds its acks) per MCS, carried by the
 * first MPDU that completes at that MCS (never lost with the MPDUs that stay pending); a probe carries its own probe
 * tries.
 *
 * Pure C (no RTOS, no hardware): the window, the copy and the record lookup come in through WmacAtxIo; also compiled by
 * test/test_wmac_atx.py on the host.
 */
#ifndef WMAC_ATX_H
#define WMAC_ATX_H

#include <stdint.h>

#define TF_AGG              32u     /* request flag: an MPDU of a TX block-ack session (needs TF_HT): aggregatable */
#define TF_SOLO             64u     /* (ATX2, with TF_AGG) a rate-control probe: alone while at MCS0 (its n0 tries) */
#define RQR_MCS1( r )       ( ( ( r ) >> 8 ) & 7u )     /* (ATX2) RQ_RATE of an aggregatable MPDU: the second rate */
#define RQR_N0( r )         ( ( ( r ) >> 12 ) & 15u )   /* tries at MCS0 (RQ_RATE & 7) before MCS1; 0 = all at MCS0 */
#define RQF_AGGBIT          ( 1u << 9 )
enum { RQ_W0 = 13, RQ_FCS = 14, RQ_SNT = 15 };      /* (ATX) MPDU word 0 (FC | Duration), its FCS, SN | TID << 12 */

#define WMAC_ATX_RING_MAX   32u     /* request ring entries the ATX mode keeps state for (rmask <= 31) */
#define WMAC_ATX_SUB_MAX    32u     /* MPDUs per A-MPDU */
#define WMAC_ATX_FIRST      1088u   /* the VSPA's first PSDU job (its ring halves + guard, kernels/wifi_sta ATX_D0) */
#define WMAC_ATX_TIDS       8u
#define WMAC_ATX_BAR_RLIM   2u      /* BlockAckReq transmissions */
#define WMAC_ATX_NSYM_MAX   1362u   /* the spoofed L-SIG LENGTH 3 N_SYM + 9 <= 4095 */

/* per-ring-entry state */
enum { AS_FREE = 0, AS_NEW, AS_PEND, AS_INFL, AS_DONE, AS_PB };      /* AS_PB: in the prebuilt part (ATX2) */
/* the PPDU in flight */
enum { AK_NONE = 0, AK_SINGLE, AK_AMPDU, AK_BAR };

/* TXM session words (the host's, per TID: 2 words) */
#define WMAC_ATX_BA_ON      1u      /* word 0: on | buf << 8 | ssn << 16; word 1: max A-MPDU octets | max subframes << 24 */

typedef struct WmacTxmIo WmacTxmIo;

typedef struct WmacAtxIo
{
    uint32_t asm_off[ 2 ];          /* window byte offsets of the two assembly buffers (64-octet aligned) */
    uint32_t asm_size;              /* their octets */
    volatile const uint32_t * ba;   /* the host's session words (WMAC_ATX_TIDS x 2) */
    uint32_t noatx3;                /* (ATX3, la9310-wifi docs/W34_RC3.md) host TMF_NOATX3: the ATX2 answers (A/B) */
    uint32_t rsvd1;                 /* (the station's address is read from the window's config words 4, 5) */
    /* window -> window copy: both offsets 32-octet aligned, bytes a multiple of 32; returns when it has landed */
    void ( * copy )( const WmacTxmIo * io, uint32_t dst_off, uint32_t src_off, uint32_t bytes );
    /* the VSPA's record k (16 words): 1 = w filled, 0 = not yet there, -1 = gone */
    int ( * rec )( const WmacTxmIo * io, uint32_t k, uint32_t * w );
    /* (ATX2) the host's OFDM gain words per HT modulation (BPSK, QPSK, 16-QAM, 64-QAM: 4 x 3 words; NULL or word 0 = 0:
     * none): an A-MPDU / probe at an MCS other than its first MPDU's request MCS0 takes its modulation's gains */
    volatile const uint32_t * gain;
} WmacAtxIo;

typedef struct
{
    uint32_t on, buf, max_len, max_sub, bar, last_sn, cw, ra0, ra1, rq;     /* ra: the recipient (its MPDUs' A1); rq:
                                                                             * a request of the TID (CW, seed) */
} WmacAtxSes;

typedef struct
{
    uint8_t st[ WMAC_ATX_RING_MAX ], tries[ WMAC_ATX_RING_MAX ], res[ WMAC_ATX_RING_MAX ];
    uint8_t plen[ WMAC_ATX_RING_MAX ], pack[ WMAC_ATX_RING_MAX ], car[ WMAC_ATX_RING_MAX ], patched[ WMAC_ATX_RING_MAX ];
    uint8_t unc[ WMAC_ATX_RING_MAX ];   /* (ATX3) its last try went in a PPDU without a BA: counted for minstrel_ht only
                                         * when a BAR's BA tells (la9310-wifi docs/W34_RC3.md) */
    WmacAtxSes ses[ WMAC_ATX_TIDS ];
    uint32_t scan;                  /* requests read (free running) */
    uint32_t kind, tid, n, cur[ WMAC_ATX_SUB_MAX ], abuf, mcs, wait, ans_res, ans_rec, level, nw, bagen;
    uint32_t ampdus, mpdus, ba_ok, ba_none, bars, bar_ok, mpdu_retry, mpdu_drop, ba_bad, waits;
    /* (ATX2) the prebuilt part: its buffer, group, PSDU start p (window offset: its first MPDU at p + 32), MPDUs */
    uint32_t pb_n, pb_buf, pb_tid, pb_mcs, pb_p, pb_lim, pb_tot, if_s, solo;
    uint16_t pbend[ WMAC_ATX_RING_MAX ];    /* an AS_PB entry's end (octets behind p) */
    uint16_t acc_len[ 8 ], acc_ack[ 8 ];    /* MPDU transmissions / acked per MCS not yet reported */
    /* (ATX2 counters) PPDUs with a prebuilt part, MPDUs out of it, MPDUs put in front of it, parts rebuilt, octets
     * copied while a PPDU was on air / between an answer and the kick, probe PPDUs, MPDU tries at MCS1 */
    uint32_t pb_ppdus, pb_mpdus, pb_front, pb_rebuild, cpy_pre, cpy_gap, solos, fallbacks;
    uint32_t solo_acks, behind;         /* (ATX3) probe solos answered (the VSPA's ACK, no BA record); MPDUs behind a
                                         * BA's SSN taken as delivered */
    uint32_t tot_len[ 8 ], tot_ack[ 8 ]; /* (ATX3) running per-MCS sums of acc_len / acc_ack (TXM 86..101) */
} WmacAtx;

/* the FCS change of setting the Retry bit (FC octet 1 bit 3) of an MPDU of len octets incl. its FCS */
uint32_t ulWmacAtxRetryFcs( uint32_t len );
/* CRC-32 (the FCS) of n octets */
uint32_t ulWmacAtxCrc( const uint8_t * p, uint32_t n );
/* the HT delimiter of an MPDU of len octets (0: a null delimiter) as the little-endian word in the PSDU */
uint32_t ulWmacAtxDelim( uint32_t len );

#endif
