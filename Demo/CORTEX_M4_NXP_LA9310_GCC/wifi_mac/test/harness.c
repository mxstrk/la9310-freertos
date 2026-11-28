/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * Host harness for the M4 RX path (wifi_mac/wmac_rx.c + wmac_ampdu.c, the real sources, compiled for the host by
 * test_wmac_rx.py): the M4's TCMU (0x20000000, 64 KB) and the host window as the M4 sees it (EP 0xB0001000, 128 KB)
 * are mapped at their own addresses, so every pointer of the firmware is the firmware's. The eDMA is a stub that
 * copies on the first poll of the error register and checks the 32-B alignment of both ends (P4: 32-B accesses).
 */
#define _GNU_SOURCE
#include <stdint.h>
#include <string.h>
#include <sys/mman.h>

#include "FreeRTOS.h"
#include "common.h"
#include "la9310_main.h"
#include "la9310_irq.h"
#include "la9310_edmaAPI.h"
#include "drivers/edma/la9310_edma.h"

static struct la9310_hif xHif;
static struct la9310_info xInfo = { &xHif };
struct la9310_info * pLa9310Info = &xInfo;

static uint32_t ulCyc, ulMsis, ulDmaN, ulDmaBad, ulDmaBytes, ulDmaFailAt = ~0u, ulDmaErr;

uint32_t ulWmacCyc( void )
{
    return ulCyc += 64;
}

int iLa9310RaiseIrqEvt( struct la9310_info * p, la9310_irq_evt_bits_t b )
{
    ( void ) p;
    ( void ) b;
    ulMsis++;
    return 0;
}

void vRaiseMsi( struct la9310_info * p, enum la9310_msi_id m )
{
    ( void ) p;
    ( void ) m;
    ulMsis++;
}

#define TCD_ADDR 0x2000FE00u

pvEdmaHandle pEdmaAllocChannel( void * a, void * b )
{
    static edma_channel_info_t ch = { TCD_ADDR };

    ( void ) a;
    ( void ) b;
    return &ch;
}

uint32_t h_in32( uintptr_t a )
{
    edma_tcd_t * t = ( edma_tcd_t * ) ( uintptr_t ) TCD_ADDR;

    if( a == EDMA_ERR_REG && ulDmaErr )
    {
        return 1;       /* sticky until the firmware clears it (OUT_32 of the error register) */
    }
    if( a == EDMA_ES_REG )
    {
        return 0x80000001u;
    }
    if( a == EDMA_ERR_REG && ( t->edma_tcd_biter_elink_csr & EDMA_TCD_CSR_START ) &&
        !( t->edma_tcd_biter_elink_csr & EDMA_TCD_CSR_DONE ) )
    {
        uint32_t s = t->edma_tcd_saddr, d = t->edma_tcd_daddr, n = t->edma_tcd_nbytes;

        if( ulDmaN++ == ulDmaFailAt )
        {
            ulDmaErr = 1;   /* an eDMA error (the test's injection) */
            return 1;
        }
        if( ( s & 31 ) || ( d & 31 ) || ( n & 31 ) || t->edma_tcd_attr_soff != ( ( 5u << 24 ) | ( 5u << 16 ) | 32u ) )
        {
            ulDmaBad++;
        }
        memcpy( ( void * ) ( uintptr_t ) d, ( const void * ) ( uintptr_t ) s, n );
        ulDmaBytes += n;
        t->edma_tcd_biter_elink_csr |= EDMA_TCD_CSR_DONE;
    }
    return 0;
}

void h_out32( uintptr_t a, uint32_t v )
{
    if( a == EDMA_ERR_REG && v )
    {
        ulDmaErr = 0;
    }
}

/* the firmware under test (statics included) */
#include "wmac_rx.c"
#include "wmac_ampdu.c"

int h_init( void )
{
    void * t = mmap( ( void * ) 0x20000000u, 0x10000, PROT_READ | PROT_WRITE,
                     MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0 );
    void * w = mmap( ( void * ) 0xB0000000u, 0x22000, PROT_READ | PROT_WRITE,
                     MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0 );

    if( t != ( void * ) 0x20000000u || w != ( void * ) 0xB0000000u )
    {
        return -1;
    }
    vWmacRxInit();
    return 0;
}

/* RXC words 0..16 from the test, generation bumped, vTakeConfig; -> RXS status */
uint32_t h_config( const uint32_t * words, uint32_t n )
{
    uint32_t i;

    for( i = 0; i < n && i < RXC_WORDS; i++ )
    {
        if( i != RXC_GEN )
        {
            RXC[ i ] = words[ i ];
        }
    }
    RXC[ RXC_GEN ] = RXC[ RXC_GEN ] + 1;
    vTakeConfig();
    return RXS[ RXS_STATUS ] | ( RXS[ RXS_ON ] << 8 );
}

uint32_t h_service( void )
{
    return ulService();
}

void h_dma_fail_at( uint32_t n )
{
    ulDmaFailAt = n;
    ulDmaN = 0;
}

uint32_t h_stat( int i )
{
    switch( i )
    {
        case 0: return ulMsis;
        case 1: return ulDmaN;
        case 2: return ulDmaBad;
        case 3: return ulDmaBytes;
        case 4: return ulD;
        case 5: return ulK;
    }
    return 0;
}

/* the pure walk, for direct tests */
uint32_t h_walk( uint32_t psdu_addr, uint32_t length, uint32_t last_ok, uint32_t * ent, uint32_t max )
{
    return ulWmacAmpWalk( ( const volatile uint32_t * ) ( uintptr_t ) psdu_addr, length, last_ok, ent, max );
}
