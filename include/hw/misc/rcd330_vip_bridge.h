/*
 * Shared wire protocol for the dual-QEMU RCD 330 VIP bridge (ARM <-> RH850)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_RCD330_VIP_BRIDGE_H
#define HW_MISC_RCD330_VIP_BRIDGE_H

#include "qemu/compiler.h"
#include <stdint.h>

#define VIP_BRIDGE_MAGIC        0x56495042u /* "VIPB" */
#define VIP_BRIDGE_MAX_PAYLOAD  1024u

#define VIP_BRIDGE_FLAG_AUTO_LEN 0x01u /* Expand SPI burst to max(len, vip_hdr_len) */

enum VipBridgeType {
    VIP_BRIDGE_SPI_REQ   = 1, /* ARM -> RH850: full-duplex CS burst (MOSI) */
    VIP_BRIDGE_SPI_RESP  = 2, /* RH850 -> ARM: full-duplex CS burst (MISO) */
    VIP_BRIDGE_GPIO_SRQ  = 3, /* RH850 -> ARM: payload[0] = P10_15 (0=active, 1=idle) */
    VIP_BRIDGE_GPIO_REV  = 4, /* RH850 -> ARM: payload[0] = REV (0=rev, 1=fwd) */
    VIP_BRIDGE_CAN_RX    = 5, /* Host/ARM -> RH850: LE u32 can_id + u8 dlc + data */
    VIP_BRIDGE_ADC_SET   = 6, /* Host/ARM -> RH850: u8 ch + LE u16 counts */
    VIP_BRIDGE_GPIO_IN   = 7, /* Host/ARM -> RH850: u8 group + u8 bit + u8 level */
    VIP_BRIDGE_VOL_STEP  = 8, /* Host/ARM -> RH850: int8_t steps (+CW/-CCW) */
    VIP_BRIDGE_TUNER_SET = 9, /* Host/ARM -> RH850: virtual SAF775x tuner state */
    VIP_BRIDGE_UART_RX   = 10, /* Host/ARM -> RH850: u8 ch + RLIN3 RX bytes */
    VIP_BRIDGE_CAN_TX    = 11, /* RH850 -> Host/ARM: LE u32 can_id + u8 dlc + data */
};

typedef struct QEMU_PACKED VipBridgeHdr {
    uint32_t magic;   /* LE VIP_BRIDGE_MAGIC */
    uint8_t  type;    /* enum VipBridgeType */
    uint8_t  flags;
    uint16_t len;     /* LE payload length (0..VIP_BRIDGE_MAX_PAYLOAD) */
} VipBridgeHdr;

#endif /* HW_MISC_RCD330_VIP_BRIDGE_H */
