/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * la9310-wifi: the 6G-for-all la9310_debug VSPA debug proxy (protocol v1, "VDBG"), ported onto the RFNM M4.
 *
 * Source: https://git.6g-for-all.de/6g4all/la9310_debug firmware/vspa-dbg-m4.patch (1b9578f, LimeSDR-Micro_FW),
 * docs/architecture.md "Self-hosted proxy". The host (selfhosted.py / vdbg.py / profile.py of that repo, with the
 * RFNM sysfs-BAR patch of la9310-wifi tools/vdbg/) finds the request struct through DCFG SCRATCHRW32, writes a
 * request over BAR1 (TCML) and rings MSIIR of message unit 3 (CCSR 0x1FC0010). The M4 serves it in the MSG3
 * interrupt, so the proxy answers while any FreeRTOS task (the MAC task, the console spin) is busy or stuck, and it
 * does not use the HIF sw-cmd descriptor or MBOX0.
 *
 * Differences from the Lime patch:
 *  - a request runs only when its tag differs from the status tag (the RFNM host driver's IPC ioctl may raise
 *    message unit 3 too; a stray doorbell then does nothing);
 *  - ops 3 / 4 (M4 memory read / write: TCML, TCMU, CCSR, private peripheral bus, error 4 on a bus error) as in the
 *    upstream monitor firmware, so the host can read the M4's fault registers and task state without a probe;
 *    ops 5 / 6 (debug monitor) answer error 1 "bad op": this image has no monitor.
 *
 * Compiled only with LA9310_WIFI_MAC (the OFF image stays 398d7283 byte for byte).
 */
#ifdef LA9310_WIFI_MAC

#include <stdint.h>
#include "io.h"
#include "vspa_dbg_msg3.h"

#define VSPA_DBG_BASE    0xE0046000u
#define VSPA_DBG_SPAN    0x1000u

#define SCB_CCR          0xE000ED14u
#define SCB_CFSR         0xE000ED28u
#define CCR_BFHFNMIGN    ( 1u << 8 )
#define CFSR_BFSR_MASK   0x0000BF00u

/* 64-byte aligned: data[] starts on a 32-byte boundary for the host's block reads */
static volatile struct vspa_dbg_proxy proxy __attribute__( ( aligned( 64 ) ) );
volatile uint32_t ulVdbgRequests;      /* requests served (for m4 inspection) */

void vVspaDbgProxyInit( volatile uint32_t * pulScratch )
{
    proxy.version = VSPA_DBG2_VERSION;
    proxy.self = ( uint32_t ) &proxy;
    proxy.max_words = VSPA_DBG2_MAX_WORDS;
    proxy.cmd = 0;
    proxy.status = 0;
    proxy.magic = VSPA_DBG2_MAGIC;
    __asm volatile ( "dsb" ::: "memory" );
    pulScratch[ VSPA_DBG2_SCRATCH_PTR ] = ( uint32_t ) &proxy;
}

static int lM4Range( uint32_t a, uint32_t span )
{
    static const uint32_t r[][ 2 ] =
    {
        { 0x1F800000u, 0x20000u   },  /* TCML */
        { 0x20000000u, 0x10000u   },  /* TCMU */
        { 0x40000000u, 0x4000000u },  /* CCSR */
        { 0xE0000000u, 0x100000u  },  /* private peripheral bus (SCB, NVIC, DWT, FPB, VSPA debug, CTIs) */
    };
    uint32_t i;

    for( i = 0; i < sizeof( r ) / sizeof( r[ 0 ] ); i++ )
    {
        if( a >= r[ i ][ 0 ] && a - r[ i ][ 0 ] < r[ i ][ 1 ] && span <= r[ i ][ 1 ] - ( a - r[ i ][ 0 ] ) )
        {
            return 1;
        }
    }

    return 0;
}

static uint32_t ulM4Access( uint32_t op, uint32_t addr, uint32_t count )
{
    uint32_t i, err = 0, ccr;

    if( ( addr & 3u ) || !lM4Range( addr, count * 4u ) )
    {
        return VSPA_DBG2_ERR_OFFSET;
    }

    /* FAULTMASK (priority -1) + CCR.BFHFNMIGN: a bus error on a hole ends the request instead of faulting the M4 */
    __asm volatile ( "cpsid f" ::: "memory" );
    ccr = IN_32( SCB_CCR );
    OUT_32( SCB_CCR, ccr | CCR_BFHFNMIGN );
    __asm volatile ( "dsb\n isb" ::: "memory" );
    OUT_32( SCB_CFSR, CFSR_BFSR_MASK );           /* write-1-to-clear the bus-fault status */

    for( i = 0; i < count; i++, addr += 4u )
    {
        if( op == VSPA_DBG2_OP_M4_READ )
        {
            proxy.data[ i ] = IN_32( addr );
        }
        else
        {
            OUT_32( addr, proxy.data[ i ] );
        }

        __asm volatile ( "dsb" ::: "memory" );

        if( IN_32( SCB_CFSR ) & CFSR_BFSR_MASK )
        {
            OUT_32( SCB_CFSR, CFSR_BFSR_MASK );
            err = VSPA_DBG2_ERR_BUS;
            break;
        }
    }

    OUT_32( SCB_CCR, ccr );
    __asm volatile ( "dsb\n isb" ::: "memory" );
    __asm volatile ( "cpsie f" ::: "memory" );
    return err;
}

static uint32_t ulExecute( void )
{
    const uint32_t op = proxy.cmd & 0xFFu;
    const uint32_t fixed = proxy.cmd & VSPA_DBG2_FLAG_FIXED;
    const uint32_t count = proxy.count;
    const uint32_t offset = proxy.offset;
    uint32_t span, addr, i;

    if( count == 0 || count > VSPA_DBG2_MAX_WORDS )
    {
        return VSPA_DBG2_ERR_COUNT;
    }

    if( op == VSPA_DBG2_OP_M4_READ || op == VSPA_DBG2_OP_M4_WRITE )
    {
        return ulM4Access( op, offset, count );
    }

    if( op != VSPA_DBG2_OP_READ && op != VSPA_DBG2_OP_WRITE )
    {
        return VSPA_DBG2_ERR_OP;
    }

    span = fixed ? 4u : count * 4u;

    if( ( offset & 3u ) || offset >= VSPA_DBG_SPAN || span > VSPA_DBG_SPAN - offset )
    {
        return VSPA_DBG2_ERR_OFFSET;
    }

    addr = VSPA_DBG_BASE + offset;

    for( i = 0; i < count; i++ )
    {
        if( op == VSPA_DBG2_OP_READ )
        {
            proxy.data[ i ] = IN_32( addr );
        }
        else
        {
            OUT_32( addr, proxy.data[ i ] );
        }

        if( !fixed )
        {
            addr += 4u;
        }
    }

    return 0;
}

void vVspaDbgProxy( void )
{
    const uint32_t tag = proxy.cmd & 0xFF000000u;
    uint32_t error;

    if( tag == ( proxy.status & 0xFF000000u ) )
    {
        return;     /* served already (or a doorbell from another user of message unit 3) */
    }

    error = ulExecute();
    ulVdbgRequests++;
    __asm volatile ( "dsb" ::: "memory" );
    proxy.status = tag | error;
}

#endif /* LA9310_WIFI_MAC */
