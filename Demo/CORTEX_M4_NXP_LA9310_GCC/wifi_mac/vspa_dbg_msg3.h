/* SPDX-License-Identifier: BSD-3-Clause */
/* la9310-wifi: VSPA debug proxy in the MSG3 interrupt (protocol v1 of 6g4all/la9310_debug); see vspa_dbg_msg3.c. */
#ifndef VSPA_DBG_MSG3_H
#define VSPA_DBG_MSG3_H

#include <stdint.h>

#define VSPA_DBG2_SCRATCH_PTR   31u          /* DCFG ulScratchrw[] index: SCRATCHRW32 (CCSR 0x1E0027C) */
#define VSPA_DBG2_MAGIC         0x47424456u  /* "VDBG" */
#define VSPA_DBG2_VERSION       1u
#define VSPA_DBG2_MAX_WORDS     256u

#define VSPA_DBG2_OP_READ       1u           /* VSPA debug block */
#define VSPA_DBG2_OP_WRITE      2u
#define VSPA_DBG2_OP_M4_READ    3u           /* M4 address space */
#define VSPA_DBG2_OP_M4_WRITE   4u
#define VSPA_DBG2_FLAG_FIXED    ( 1u << 8 )

#define VSPA_DBG2_ERR_OP        1u
#define VSPA_DBG2_ERR_OFFSET    2u
#define VSPA_DBG2_ERR_COUNT     3u
#define VSPA_DBG2_ERR_BUS       4u

struct vspa_dbg_proxy
{
    uint32_t magic;     /* VSPA_DBG2_MAGIC */
    uint32_t version;
    uint32_t self;      /* address of this struct */
    uint32_t max_words; /* capacity of data[] */
    uint32_t cmd;       /* bits[7:0] op, bit[8] fixed, bits[31:24] tag */
    uint32_t offset;    /* byte offset in the 4 KB debug block, or the M4 address (ops 3 / 4) */
    uint32_t count;     /* words, 1..max_words */
    uint32_t status;    /* written last: bits[31:24] tag, bits[7:0] error */
    uint32_t data[ VSPA_DBG2_MAX_WORDS ];
};

void vVspaDbgProxyInit( volatile uint32_t * pulScratch );
void vVspaDbgProxy( void );

#endif
