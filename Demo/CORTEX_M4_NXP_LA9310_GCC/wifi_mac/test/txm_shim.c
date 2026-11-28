/* SPDX-License-Identifier: BSD-3-Clause */
/* Host shim for test_wmac_txm.py: the M4 TX manager's core (wmac_txm.c + wmac_txphy.c, the firmware sources) on
 * static buffers: a 4-entry request ring, a 64 KB window (config, TXC at 0x68, status block at 0x100, TX slots),
 * an 8-entry status ring. */
#include <stdint.h>
#include "wmac_txm.h"
#include "wmac_txphy.h"

static uint32_t ring[ 4 * RQ_WORDS ], win[ 0x4000 ], stat[ 8 * ST_WORDS ];
static WmacTxm T;
static WmacTxmIo IO = { ring, 3, win, stat, 7, 0, 0, 0 };

uint32_t * h_ring( void ) { return ring; }
uint32_t * h_win( void ) { return win; }
uint32_t * h_stat( void ) { return stat; }
uint32_t * h_t( void ) { return ( uint32_t * ) &T; }
uint32_t h_t_words( void ) { return sizeof( T ) / 4u; }
void h_init( uint32_t lfsr ) { vWmacTxmInit( &T, lfsr ); }
void h_reset( void ) { vWmacTxmReset( &T, &IO ); }
uint32_t h_step( uint32_t head ) { return ulWmacTxmStep( &T, &IO, head ); }
uint32_t h_stage( uint32_t off, uint32_t seed, uint32_t ampdu ) { return ulWmacTxmStage( win + off / 4u, seed, ampdu ); }
uint32_t h_ofdm( uint32_t r, uint32_t n, uint32_t s, uint32_t * b ) { return ulWtpOfdm( r, n, s, b ); }
uint32_t h_dsss( uint32_t r, uint32_t sh, uint32_t n, uint32_t * b, uint32_t * p ) { return ulWtpDsss( r, sh, n, b, p ); }
uint32_t h_next( void ) { return ulWmacTxmNext( &T ); }
static WmacTxmWake W;
uint32_t h_wake( uint32_t sth, uint32_t head, uint32_t gen, uint32_t rst ) { return ulWmacTxmWake( &W, sth, head, gen, rst ); }
uint32_t h_ht( uint32_t m, uint32_t n, uint32_t s, uint32_t f, uint32_t * b ) { return ulWtpHt( m, n, s, f, b ); }
