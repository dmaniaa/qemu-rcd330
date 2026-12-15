/*
 * Renesas RH850/F1L CSIH3 SPI Slave + DMAC + VipBridgeMsg Socket Bridge
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_RH850_F1L_CSIH_DMAC_H
#define HW_RH850_F1L_CSIH_DMAC_H

#include "chardev/char-fe.h"
#include "hw/core/sysbus.h"
#include "hw/misc/rcd330_vip_bridge.h"
#include "qom/object.h"
#include "qemu/timer.h"

#define TYPE_RH850_F1L_CSIH_DMAC "rh850-f1l-csih-dmac"
OBJECT_DECLARE_SIMPLE_TYPE(RH850F1LCsihDmacState, RH850_F1L_CSIH_DMAC)

#define RH850_F1L_CSIH3_CTL_BASE   0xffd86000u
#define RH850_F1L_CSIH3_CTL_SIZE   0x100u
#define RH850_F1L_CSIH3_DATA_BASE  0xffd87000u
#define RH850_F1L_CSIH3_DATA_SIZE  0x100u
#define RH850_F1L_DMAC_BASE        0xffff8300u
#define RH850_F1L_DMAC_SIZE        0x200u
#define RH850_F1L_DMAC_DTFR_BASE   0xffff8b00u
#define RH850_F1L_DMAC_DTFR_SIZE   0x100u

#define RH850_F1L_DMAC_NUM_CH      8
#define RH850_F1L_DMAC_CH0_OFF     0x14u
#define RH850_F1L_DMAC_CH_STRIDE   0x30u

typedef struct RH850F1LDmacCh {
    uint32_t dsa;
    uint32_t dda;
    uint16_t dtc;
    uint16_t dtct;
    uint8_t  dcen;
    uint16_t dtfr;
} RH850F1LDmacCh;

struct RH850F1LCsihDmacState {
    SysBusDevice parent_obj;

    MemoryRegion csih_ctl_mmio;
    MemoryRegion csih_data_mmio;
    MemoryRegion dmac_mmio;
    MemoryRegion dtfr_mmio;

    CharFrontend chr;
    DeviceState *port;
    DeviceState *periph;

    uint32_t csih_ctl_regs[RH850_F1L_CSIH3_CTL_SIZE / 4];
    uint32_t csih_data_regs[RH850_F1L_CSIH3_DATA_SIZE / 4];
    uint8_t  tx_byte0;
    bool     tx_byte0_valid;
    uint8_t  rx0h;

    uint32_t dmor;
    uint32_t dmactl;
    RH850F1LDmacCh ch[RH850_F1L_DMAC_NUM_CH];

    uint8_t rx_buf[sizeof(VipBridgeHdr) + VIP_BRIDGE_MAX_PAYLOAD];
    size_t  rx_len;
    /* Hold short CAN bursts without blocking SPI on the shared socket. */
    uint8_t pending_can[320][5 + 8];
    unsigned pending_head;
    unsigned pending_count;
    QEMUTimer can_retry;
    bool    last_srq_level;
    bool    last_rev_level;
};

void rh850_f1l_csih_dmac_set_targets(DeviceState *dev, DeviceState *port,
                                     DeviceState *periph);
void rh850_f1l_csih_send_can_tx(DeviceState *dev, uint32_t can_id,
                                const uint8_t *data, uint8_t dlc);

#endif /* HW_RH850_F1L_CSIH_DMAC_H */
