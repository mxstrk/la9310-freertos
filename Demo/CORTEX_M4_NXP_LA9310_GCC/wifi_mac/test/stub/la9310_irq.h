/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef STUB_LA9310_IRQ_H
#define STUB_LA9310_IRQ_H
typedef int la9310_irq_evt_bits_t;
enum la9310_msi_id { LA9310_MSI_STUB = 0 };
int iLa9310RaiseIrqEvt( struct la9310_info * p, la9310_irq_evt_bits_t b );
void vRaiseMsi( struct la9310_info * p, enum la9310_msi_id m );
#endif
