/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef STUB_LA9310_MAIN_H
#define STUB_LA9310_MAIN_H
#include <stdint.h>
struct irq_evt_regs { uint32_t irq_evt_status, irq_evt_en; };
struct la9310_hif { struct irq_evt_regs irq_evt_regs; };
struct la9310_info { struct la9310_hif * pHif; };
#endif
