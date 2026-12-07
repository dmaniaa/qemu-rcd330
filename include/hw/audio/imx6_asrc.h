/*
 * Freescale i.MX6 Asynchronous Sample Rate Converter (ASRC) - minimal model
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#ifndef HW_AUDIO_IMX6_ASRC_H
#define HW_AUDIO_IMX6_ASRC_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_IMX6_ASRC "imx6.asrc"
OBJECT_DECLARE_SIMPLE_TYPE(IMX6ASRCState, IMX6_ASRC)

#define IMX6_ASRC_MMIO_SIZE 0x4000
/* Register file covers ASRCTR (0x00) .. ASRMCR1C (0xe8). */
#define IMX6_ASRC_NUM_REGS  (0xec / 4)

struct IMX6ASRCState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;

    uint32_t regs[IMX6_ASRC_NUM_REGS];
};

#endif /* HW_AUDIO_IMX6_ASRC_H */
