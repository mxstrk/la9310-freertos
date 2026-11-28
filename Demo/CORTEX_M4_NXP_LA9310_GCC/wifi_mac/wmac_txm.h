/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * la9310-wifi: the M4 TX manager's core (la9310-wifi docs/PH3.md, VSPA_2KB_PLAN.md phase 3, owner decisions 1 and 2
 * of 2026-11-27). Pure C (no FreeRTOS, no hardware; every memory comes in through WmacTxmIo): wmac_tx.c runs it in the
 * TX task, test/test_wmac_txm.py on the host against a model of the VSPA side.
 *
 * Split: the M4 owns the TX queue, the backoff draw (the VSPA MAC's 16-bit Galois LFSR 0xB400 & CW, x slot), CW
 * doubling, the retry decision (the Retry-bit copy from attempt 1 on) and the PHY header words (wmac_txphy.c: OFDM
 * rate word, SIZES, N_PAD | N_SYM, w0, L-SIG carrier vector, seed; DSSS bit addresses, seed, code words, w0, LENGTH |
 * CRC-16 and the six PLCP words in front of the PSDU). The VSPA (an image built with make M4TX=1: WMAC_M4TX, WMAC_M4TXJ,
 * WTF_M4PAR, WSP_M4KICK) keeps CCA, DIFS, the slot countdown, the PHY, ACK / CTS / BA and the ACK wait.
 *
 * The TX command (TXC, 32 words) lies in the station's window right behind the 26 config words (window byte 0x68):
 * the VSPA's config refresh loads both in one job (232 B) and takes a command once per new SEQ. SEQ is word 31, the
 * last one: the DMA writes ascending, so a new SEQ means the whole command has landed; the M4 writes it last. The kick
 * is bit 0 of HOST_VCPU_FLAGS1 (VSPA + 0x20): the next segment refreshes (no mailbox word: the one-shot station parks on
 * any). The answer: the status block (window byte 0x100) word 12 = result | SEQ << 8, word 15 = the ACK level, word 1
 * (st_head) + 1 per attempt.
 */
#ifndef WMAC_TXM_H
#define WMAC_TXM_H

#include <stdint.h>
#include "wmac_atx.h"

/* TXC words (the VSPA's _wmac_rq = _wmac_cfg + 26 words with -DWMAC_M4TX) */
enum {
    TXC_FLAGS = 2,      /* TF_NEED_ACK 1, TF_DSSS 2, TF_CCA 4 */
    TXC_REM = 3,        /* backoff in 20 MSps samples (B x slot) */
    TXC_OFF0 = 8,       /* window byte offset of the PSDU job: this attempt's PSDU - 32 (DSSS: PLCP words in its last 24) */
    TXC_N0 = 9,         /* the job's bytes | WJ_DESC: 8-byte multiple, 32 + PSDU (+ 9 zero words for OFDM) */
    TXC_GAIN = 12,      /* 12..14: OFDM gain words w1..w3 */
    TXC_PAR = 16,       /* 16..26: the parameter block (wmac_txphy.h; OFDM / DSSS 16..22, HT 16..26) */
    TXC_SEQ = 31,       /* last word: != the last taken = take it */
    TXC_WORDS = 32
};
#define WMAC_TXC_WIN_OFF    0x68u       /* TXC: window byte offset (behind the 26 config words) */
#define WMAC_SB_WIN_OFF     0x100u      /* the VSPA's status block with -DWMAC_M4TX (WSTA_SB_OFF) */
#define WMAC_TXM_ROOM       32u         /* octets in front of the PSDU that the job brings (DSSS: its PLCP in the last 24) */
#define WMAC_TXM_PSDU_MAX   1940u       /* kernels/wifi_sta WSTA_PSDU_MAX */
#define WMAC_TXM_AMPDU_MAX  65535u      /* (ATX) an A-MPDU: the 16-bit HT LENGTH (and the PPDU time: wmac_txphy.c) */
#define TXC_LEFT            27u         /* (ATX) the PSDU stream's octets behind the first 1024 (0: none) */
#define TXC_SRC             28u         /* (ATX) the window offset of stream octet 1024 */

/* host -> M4 request (16 words in a ring; the PSDU copies stay in the host's TX slot in the window, each with >= 32
 * octets of room in front of it and, for OFDM, 9 zero words behind it) */
enum {
    RQ_MAGIC = 0,       /* 0x51545834 "4TXQ" */
    RQ_FLAGS,           /* TF_* | short preamble << 8 | HT aggregation bit << 9 */
    RQ_RATE,            /* OFDM: the PLCP RATE code; DSSS: 1 / 2; TF_HT: the MCS 0..7 (la9310-wifi docs/HT_TX.md) */
    RQ_LEN,             /* PSDU octets incl. FCS */
    RQ_OFF0, RQ_OFF1,   /* window byte offsets of the PSDU (first) and its Retry-bit copy (0 = none); 32-byte aligned */
    RQ_RLIM,            /* transmissions allowed */
    RQ_CW,              /* CWmin | CWmax << 16 (2^k - 1) */
    RQ_SEED,            /* OFDM scrambler seed (7 bits) */
    RQ_COOKIE,
    RQ_GAIN,            /* 10..12 OFDM gain words */
    RQ_WORDS = 16
};
#define RQ_MAGIC_V          0x51545834u
#define TF_NEED_ACK         1u
#define TF_DSSS             2u
#define TF_CCA              4u
#define TF_HT               16u     /* an HT-mixed own frame (MCS in RQ_RATE; needs the -DWSTA_HTTX=1 station image) */
#define WJ_DESC             0x40000u
#define SB_ST_HEAD          1u
#define SB_NW               3u
#define SB_TXRES            12u
#define SB_TXLVL            15u
#define S_ACKED             1u
#define S_NOACK             2u
#define S_CCA_TO            3u
#define S_DROPPED           4u
/* M4 -> host status entry (4 words): cookie, result | attempts << 8, ACK level (the VSPA's word), rx index */
#define ST_WORDS            4u

struct WmacTxmIo
{
    volatile uint32_t * ring;           /* request ring: RQ_WORDS per entry, rmask + 1 entries */
    uint32_t rmask;
    volatile uint32_t * win;            /* the station's window (config, TXC, status block, TX slots) as the M4 sees it */
    volatile uint32_t * stat;           /* status ring: ST_WORDS per entry, smask + 1 entries */
    uint32_t smask;
    uint32_t slot_ofdm, slot_dsss;      /* backoff slot in samples (0: 180 / 400, IFS_ERP / IFS_DSSS) */
    const WmacAtxIo * atx;              /* NULL: one request after the other (PH3); else the ATX mode (wmac_atx.h, a
                                         * station image built with make STA_ATX=1, la9310-wifi docs/AMPDU_TX.md) */
};

typedef struct
{
    uint32_t rq[ RQ_WORDS ];
    uint32_t busy, att, cw, seq, sth, lfsr, reissue;
    uint32_t tail, stat_head;           /* requests taken / statuses written (free running) */
    uint32_t attempts, acked, noack, cca, dropped, retries, bad, kicks, stale;
    WmacAtx a;                          /* (ATX mode) */
} WmacTxm;

void vWmacTxmInit( WmacTxm * t, uint32_t lfsr );
/* before every (re)start of the station: TXC SEQ = 0 (the VSPA's last-taken SEQ restarts at 0 with its image), the
 * attempt in work is issued again after the start (a new SEQ; the VSPA lost it) */
void vWmacTxmReset( WmacTxm * t, const WmacTxmIo * io );
/* one step: after a status-block change or a new request (host_head = requests posted, free running). 1 = kick */
uint32_t ulWmacTxmStep( WmacTxm * t, const WmacTxmIo * io, uint32_t host_head );
/* the stage block's M4 part (window: the host's ACK stage block, config word 20): the DSSS response's PLCP words
 * (words 10..15) and the response parameter blocks (words 32..: DSSS 1 Mbit/s 14 octets, OFDM 6 / 12 / 24 ACK / CTS
 * 14 octets, with ampdu the Block Acks 32 octets; la9310-wifi kernels/wifi_sta/include/wsta_layout.h WSTA_X_DPAR..).
 * Returns the words written behind word 32 (27 / 48). */
/* build attempt t->att of the request in t->rq into the TXC (and the DSSS PLCP words into the window); 0 or 1 (bad) */
uint32_t ulWmacTxmBuild( WmacTxm * t, const WmacTxmIo * io );
uint32_t ulWmacTxmStage( volatile uint32_t * stg, uint32_t seed7, uint32_t ampdu );

/* the request index the host posts next: requests taken + the one in work. One word, so a host that re-attaches while
 * a request is in work (ctl reinit, reload) aligns its head behind that request instead of onto it (la9310-wifi
 * docs/PH3_HOST.md 4.3). It does not move when the request in work finishes (tail + 1, busy 0), only when the M4 takes
 * a new one, so a host that reads it with TX quiet on its side reads a stable value. */
static inline uint32_t ulWmacTxmNext( const WmacTxm * t )
{
    return t->a.scan ? t->a.scan : t->tail + t->busy;   /* (ATX: the requests read) */
}
/* (ATX mode) one step; called by ulWmacTxmStep when io->atx. 1 = kick, 2 = call again soon (an answer's record) */
uint32_t ulWmacAtxStep( WmacTxm * t, const WmacTxmIo * io, uint32_t host_head );
void vWmacAtxReset( WmacTxm * t, const WmacTxmIo * io );
/* (ATX2) prebuild the next A-MPDU's new MPDUs into the free assembly buffer while a PPDU is on air: after the kick
 * and on every wake while busy (la9310-wifi docs/W32_ATX2.md); at most max MPDUs. -> MPDUs added */
uint32_t ulWmacAtxPre( WmacTxm * t, const WmacTxmIo * io, uint32_t max );

/* the TX task's wake from the idle hook (la9310-wifi docs/PH3_HOST.md 4.1, 4.2): one compare per input (st_head, the
 * host's head, its generation, the restart sequence), so two inputs that change in the same idle interval cannot
 * cancel (the old XOR word could) and a restart wakes the task even when st_head did not move. 1 = wake */
typedef struct
{
    uint32_t v[ 4 ];
} WmacTxmWake;
uint32_t ulWmacTxmWake( WmacTxmWake * w, uint32_t sth, uint32_t head, uint32_t gen, uint32_t rst );

#endif
