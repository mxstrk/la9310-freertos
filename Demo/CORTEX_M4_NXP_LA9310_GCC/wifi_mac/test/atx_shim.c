/* SPDX-License-Identifier: BSD-3-Clause */
/* Host shim for test_wmac_atx.py: the TX manager's ATX mode (wmac_atx.c + wmac_txm.c + wmac_txphy.c, the firmware
 * sources) on static buffers: a 32-entry request ring, a 128 KB window (config, TXC at 0x68, status block at 0x100, the
 * MPDU slots, two assembly buffers), a 32-entry status ring, the TXM session words, a record table the test fills. */
#include <stdint.h>
#include <string.h>
#include "wmac_txm.h"
#include "wmac_txphy.h"
#include "wmac_atx.h"

static uint32_t ring[ 32 * RQ_WORDS ], win[ 0x8000 ], stat[ 32 * ST_WORDS ], ba[ 2 * WMAC_ATX_TIDS + 4 ];
static uint32_t rec[ 64 * 16 ], rec_ok[ 64 ];
static uint32_t copies, copied, gain[ 12 ], mis32, ok64;
static WmacTxm T;

static void vCopy( const WmacTxmIo * io, uint32_t dst, uint32_t src, uint32_t bytes )
{
    memmove( ( uint8_t * ) io->win + dst, ( const uint8_t * ) io->win + src, bytes );
    copies++;
    copied += bytes;
    mis32 += ( ( dst | src | bytes ) & 31u ) != 0;     /* (the eDMA's 32-B accesses: both ends and the size) */
    ok64 += ( ( dst | src | bytes ) & 63u ) == 0;      /* (copies a 64-B access could take, la9310-wifi W32_ATX2 2) */
}

static int iRec( const WmacTxmIo * io, uint32_t k, uint32_t * w )
{
    ( void ) io;
    if( !rec_ok[ k & 63u ] )
    {
        return 0;
    }
    if( rec_ok[ k & 63u ] == 2u )   /* (ATX3) gone: the M4 RX task's BA note for a record that is no Block Ack (-1) */
    {
        return -1;
    }
    memcpy( w, &rec[ 16u * ( k & 63u ) ], 64 );
    return 1;
}

static WmacAtxIo AIO = { { 0x10000u, 0x13000u }, 0x3000u, ba, 0, 0, vCopy, iRec, gain };
static WmacTxmIo IO = { ring, 31, win, stat, 31, 0, 0, &AIO };

uint32_t * h_ring( void ) { return ring; }
uint32_t * h_win( void ) { return win; }
uint32_t * h_stat( void ) { return stat; }
uint32_t * h_ba( void ) { return ba; }
uint32_t * h_rec( void ) { return rec; }
uint32_t * h_rec_ok( void ) { return rec_ok; }
uint32_t * h_t( void ) { return ( uint32_t * ) &T; }
uint32_t h_copies( void ) { return copies; }
void h_init( uint32_t lfsr, uint32_t own0, uint32_t own1, uint32_t rmask )
{
    vWmacTxmInit( &T, lfsr );
    win[ 4 ] = own0;            /* the window's config words 4, 5: the station's address */
    win[ 5 ] = own1;
    IO.rmask = rmask;
    copies = copied = mis32 = ok64 = 0;
    memset( gain, 0, sizeof( gain ) );
}
void h_reset( void ) { vWmacTxmReset( &T, &IO ); }
uint32_t h_step( uint32_t head ) { return ulWmacTxmStep( &T, &IO, head ); }
uint32_t h_crc( const uint8_t * p, uint32_t n ) { return ulWmacAtxCrc( p, n ); }
uint32_t h_retry_fcs( uint32_t n ) { return ulWmacAtxRetryFcs( n ); }
uint32_t h_delim( uint32_t n ) { return ulWmacAtxDelim( n ); }
uint32_t h_ht( uint32_t m, uint32_t n, uint32_t s, uint32_t f, uint32_t * b ) { return ulWtpHt( m, n, s, f, b ); }
uint32_t h_ofdm( uint32_t r, uint32_t n, uint32_t s, uint32_t * b ) { return ulWtpOfdm( r, n, s, b ); }
/* the ATX counters: ampdus, mpdus, ba_ok, ba_none, bars, bar_ok, mpdu_retry, mpdu_drop, ba_bad, waits */
uint32_t h_cnt( uint32_t i )
{
    const uint32_t * c = &T.a.ampdus;
    return c[ i ];
}
uint32_t h_tail( void ) { return T.tail; }
uint32_t h_stat_head( void ) { return T.stat_head; }
uint32_t h_busy( void ) { return T.busy; }
/* (ATX2) the prebuild (at most max MPDUs); h_x: 0..7 pb_ppdus, pb_mpdus, pb_front, pb_rebuild, cpy_pre, cpy_gap, solos,
 * fallbacks; 8 pb_n; 9 solo_acks, 10 behind (ATX3); 16 + m acc_len[m]; 24 + m acc_ack[m] */
uint32_t h_pre( uint32_t max ) { return ulWmacAtxPre( &T, &IO, max ); }
uint32_t h_x( uint32_t i )
{
    const uint32_t * c = &T.a.pb_ppdus;

    if( i < 8u )
    {
        return c[ i ];
    }
    if( i == 8u )
    {
        return T.a.pb_n;
    }
    if( i == 9u || i == 10u )       /* (ATX3) solo_acks, behind */
    {
        return i == 9u ? T.a.solo_acks : T.a.behind;
    }
    if( i >= 16u && i < 24u )
    {
        return T.a.acc_len[ i - 16u ];
    }
    return i >= 24u && i < 32u ? T.a.acc_ack[ i - 24u ] : 0u;
}
uint32_t h_copied( void ) { return copied; }
uint32_t * h_gain( void ) { return gain; }
uint32_t h_mis32( void ) { return mis32; }
uint32_t h_ok64( void ) { return ok64; }
