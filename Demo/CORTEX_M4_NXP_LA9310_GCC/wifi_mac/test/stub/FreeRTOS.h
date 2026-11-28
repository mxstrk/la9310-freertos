/* SPDX-License-Identifier: BSD-3-Clause */
/* host-test stub (wifi_mac/test): just enough of FreeRTOS for wmac_rx.c */
#ifndef STUB_FREERTOS_H
#define STUB_FREERTOS_H
#include <stdint.h>
#include <stddef.h>
typedef void * TaskHandle_t;
#define pdTRUE 1
#define pdPASS 1
#define tskIDLE_PRIORITY 0
#define configMINIMAL_STACK_SIZE 128
#endif
