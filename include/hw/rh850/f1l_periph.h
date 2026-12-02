/*
 * Renesas RH850/F1L Minimal Board Peripherals (PORT, RSCAN0, RIIC0, ADCA0,
 * TAUD0/TAUB0/TAUJ0, WDTA0)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_RH850_F1L_PERIPH_H
#define HW_RH850_F1L_PERIPH_H

#include "hw/core/sysbus.h"
#include "qom/object.h"
#include "qemu/main-loop.h"
#include "qemu/timer.h"

#define TYPE_RH850_F1L_PORT   "rh850-f1l-port"
#define TYPE_RH850_F1L_PERIPH "rh850-f1l-periph"

OBJECT_DECLARE_SIMPLE_TYPE(RH850F1LPortState, RH850_F1L_PORT)
OBJECT_DECLARE_SIMPLE_TYPE(RH850F1LPeriphState, RH850_F1L_PERIPH)

#define RH850_F1L_PORT_BASE   0xffc10000u
#define RH850_F1L_PORT_SIZE   0x5000u
#define RH850_F1L_PORT_GROUPS 32

#define RH850_F1L_RSCAN0_BASE 0xffd00000u
#define RH850_F1L_RSCAN0_SIZE 0x2000u
#define RH850_F1L_RIIC0_BASE  0xffca0000u
#define RH850_F1L_RIIC0_SIZE  0x100u
#define RH850_F1L_ADCA0_BASE  0xfff20000u
#define RH850_F1L_ADCA0_SIZE  0x500u
#define RH850_F1L_TAUD0_BASE  0xffe20000u
#define RH850_F1L_TAUD0_SIZE  0x1000u
#define RH850_F1L_TAUB0_BASE  0xffe30000u
#define RH850_F1L_TAUB0_SIZE  0x1000u
#define RH850_F1L_TAUJ0_BASE  0xffe50000u
#define RH850_F1L_TAUJ0_SIZE  0x2000u
#define RH850_F1L_WDTA0_BASE  0xffed0000u
#define RH850_F1L_WDTA0_SIZE  0x100u
#define RH850_F1L_RLIN3_BASE  0xffcf0000u
#define RH850_F1L_RLIN3_SIZE  0x400u

#define RH850_F1L_INTP9_IRQ       141
#define RH850_F1L_RSCAN_RXF_IRQ   15
#define RH850_F1L_RIIC0_EE_IRQ    68
#define RH850_F1L_RIIC0_RI_IRQ    69
#define RH850_F1L_RIIC0_TI_IRQ    70
#define RH850_F1L_RIIC0_TE_IRQ    71

typedef struct RH850F1LCanFrame {
    uint32_t id;
    uint32_t ptr;
    uint32_t df0;
    uint32_t df1;
} RH850F1LCanFrame;

#define RH850_F1L_RSCAN_FIFO_DEPTH 16

struct RH850F1LPortState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq intp9_irq;
    qemu_irq srq_out;
    qemu_irq rev_out;

    uint16_t regs[RH850_F1L_PORT_SIZE / 2];
    uint16_t input_mask[RH850_F1L_PORT_GROUPS];
    uint16_t input_val[RH850_F1L_PORT_GROUPS];
    bool last_srq_level;
    bool last_rev_level;
    bool last_cs_level;
};

struct RH850F1LPeriphState {
    SysBusDevice parent_obj;

    MemoryRegion rscan_mmio;
    MemoryRegion riic_mmio;
    MemoryRegion adca_mmio;
    MemoryRegion taud_mmio;
    MemoryRegion taub_mmio;
    MemoryRegion tauj_mmio;
    MemoryRegion wdta_mmio;
    MemoryRegion rlin_mmio;

    qemu_irq rscan_rxf_irq;
    qemu_irq riic_ee_irq;
    qemu_irq riic_ri_irq;
    qemu_irq riic_ti_irq;
    qemu_irq riic_te_irq;

    /* RSCAN0 */
    uint32_t rscan_regs[RH850_F1L_RSCAN0_SIZE / 4];
    RH850F1LCanFrame rscan_fifo[RH850_F1L_RSCAN_FIFO_DEPTH];
    uint32_t rscan_fifo_head;
    uint32_t rscan_fifo_count;

    /* RIIC0 */
    uint32_t riic_regs[RH850_F1L_RIIC0_SIZE / 4];
    QEMUBH *riic_bh;
    bool riic_awaiting_addr;
    bool riic_read_mode;
    uint8_t riic_pending_irq_mask; /* bit0=EE, bit1=RI, bit2=TI, bit3=TE */

    /* ADCA0, TAU, WDTA0 */
    uint32_t adca_regs[RH850_F1L_ADCA0_SIZE / 4];
    uint16_t taud_regs[RH850_F1L_TAUD0_SIZE / 2];
    uint16_t taub_regs[RH850_F1L_TAUB0_SIZE / 2];
    uint32_t tauj_regs[RH850_F1L_TAUJ0_SIZE / 4];
    uint32_t wdta_regs[RH850_F1L_WDTA0_SIZE / 4];
    uint8_t rlin_regs[RH850_F1L_RLIN3_SIZE];
};

void rh850_f1l_port_set_input(DeviceState *dev, int group, int bit, bool level);
bool rh850_f1l_rscan_inject_frame(DeviceState *dev, uint32_t can_id,
                                  const uint8_t *data, uint8_t dlc);

#endif /* HW_RH850_F1L_PERIPH_H */
