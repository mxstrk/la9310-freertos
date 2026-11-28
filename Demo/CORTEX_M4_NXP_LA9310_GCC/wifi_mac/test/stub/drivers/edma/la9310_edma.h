/* SPDX-License-Identifier: BSD-3-Clause */
/* host-test stub of drivers/edma/la9310_edma.h: the TCD layout and the bits wmac_rx.c uses (same values) */
#ifndef STUB_LA9310_EDMA_H
#define STUB_LA9310_EDMA_H
#include <stdint.h>
#define EDMA_BASE_ADDR                   0x2000FF00u   /* the test's fake register page (inside its TCMU mapping) */
#define EDMA_ES_REG                      ( EDMA_BASE_ADDR + 0x04 )
#define EDMA_ERR_REG                     ( EDMA_BASE_ADDR + 0x2c )
#define EDMA_TCD_CITER_ELINKYES_CITER    0x00010000
#define EDMA_TCD_BITER_ELINKYES_BITER    0x00010000
#define EDMA_TCD_CSR_START               ( 1 << 0 )
#define EDMA_TCD_CSR_DONE                ( 1 << 7 )
typedef struct edma_tcd
{
    uint32_t edma_tcd_saddr;
    uint32_t edma_tcd_attr_soff;
    uint32_t edma_tcd_nbytes;
    uint32_t edma_tcd_slast;
    uint32_t edma_tcd_daddr;
    uint32_t edma_tcd_citer_elink_doff;
    uint32_t edma_tcd_dlastsga;
    uint32_t edma_tcd_biter_elink_csr;
} edma_tcd_t;
typedef struct edma_channel_info
{
    uint32_t tcd_addr;
} edma_channel_info_t;
#endif
