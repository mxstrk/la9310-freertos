/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef STUB_TASK_H
#define STUB_TASK_H
#define xTaskNotifyGive( t ) ( ( void ) ( t ) )
#define ulTaskNotifyTake( c, t ) ( ( uint32_t ) 0 )
#define xTaskCreate( f, n, s, a, p, h ) ( ( void ) ( f ), pdPASS )
#endif
