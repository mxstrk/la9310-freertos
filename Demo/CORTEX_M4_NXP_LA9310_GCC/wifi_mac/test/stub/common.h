/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef STUB_COMMON_H
#define STUB_COMMON_H
#include <stdint.h>
uint32_t h_in32( uintptr_t a );
void h_out32( uintptr_t a, uint32_t v );
#define dmb() __sync_synchronize()
#define IN_32( a ) h_in32( ( uintptr_t ) ( a ) )
#define OUT_32( a, v ) h_out32( ( uintptr_t ) ( a ), ( v ) )
#endif
