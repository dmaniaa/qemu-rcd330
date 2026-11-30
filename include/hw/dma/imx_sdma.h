/*
 * Freescale i.MX6 Smart Direct Memory Access (SDMA) controller
 *
 * Copyright (c) 2026 RCD 330 Emulator Project
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#ifndef HW_DMA_IMX_SDMA_H
#define HW_DMA_IMX_SDMA_H

#include "hw/core/sysbus.h"
#include "qom/object.h"
#include "qemu/timer.h"

#define TYPE_IMX_SDMA "imx.sdma"
OBJECT_DECLARE_SIMPLE_TYPE(IMXSDMAState, IMX_SDMA)

#define IMX_SDMA_NUM_CHANNELS 32
#define IMX_SDMA_NUM_EVENTS   48

typedef struct IMXSDMAChannel {
    IMXSDMAState *sdma;
    int ch;

    uint16_t script_pc;
    uint32_t event_mask0;
    uint32_t event_mask1;
    uint32_t shp_addr;
    uint32_t per_addr;
    uint32_t watermark;

    bool pending;
    bool rx_wait_armed;
    QEMUTimer rx_idle_timer;
} IMXSDMAChannel;

struct IMXSDMAState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUBH *bh;

    uint32_t mc0ptr;
    uint32_t intr;
    uint32_t statstop;
    uint32_t hstart;
    uint32_t evtovr;
    uint32_t dspovr;
    uint32_t hostovr;
    uint32_t evtpend;
    uint32_t intrmask;
    uint32_t evterr;
    uint32_t config;
    uint32_t chn0addr;
    uint32_t chnpri[IMX_SDMA_NUM_CHANNELS];
    uint32_t chnenbl[IMX_SDMA_NUM_EVENTS];

    IMXSDMAChannel chan[IMX_SDMA_NUM_CHANNELS];
};

#endif /* HW_DMA_IMX_SDMA_H */
