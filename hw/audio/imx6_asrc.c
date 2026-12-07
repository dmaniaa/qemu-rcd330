/*
 * Freescale i.MX6 Asynchronous Sample Rate Converter (ASRC) - minimal model
 *
 * Enough of the ASRC for the Linux 3.0.35 Freescale BSP mxc_asrc driver
 * (drivers/mxc/asrc/mxc_asrc.c) and the asrc_esai / asrc_ssi ALSA DAI links
 * to come up and stream:
 *
 *  - asrc_start_conv() sets ASRCTR.ASREx (bit 1 + pair) and then spins with
 *    IRQs masked until ASRCFG.INIRQx (bit 21 + pair) reports that the pair
 *    finished initialisation.  Real hardware sets INIRQx a few cycles after
 *    the enable; here it is set synchronously so the spin exits at once.
 *  - The data FIFOs (ASRDIx write / ASRDOx read) are sinks/sources of
 *    silence.  Sample data reaches the ASRC only through SDMA, and the SDMA
 *    model completes the ASRC/ESAI buffer descriptors without moving data.
 *  - ASRSTR reports every input FIFO below its threshold (AIDEx) and no
 *    error/overload flags, so status readers never see a stalled pair.
 *
 * No sample-rate conversion, FIFO levels, DMA requests or interrupts are
 * modelled; the IRQ line is wired but never raised.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#include "qemu/osdep.h"
#include "hw/audio/imx6_asrc.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "qemu/log.h"
#include "qemu/module.h"

#define ASRC_ASRCTR   0x00
#define ASRC_ASRCFG   0x10
#define ASRC_ASRSTR   0x20
#define ASRC_ASRDIA   0x60
#define ASRC_ASRDOA   0x64
#define ASRC_ASRDIB   0x68
#define ASRC_ASRDOB   0x6c
#define ASRC_ASRDIC   0x70
#define ASRC_ASRDOC   0x74

#define ASRC_NUM_PAIRS        3
#define ASRCTR_ASRE_SHIFT     1   /* ASREA/B/C: bits 1..3 */
#define ASRCFG_INIRQ_SHIFT    21  /* INIRQA/B/C: bits 21..23 (read-only) */
#define ASRCFG_INIRQ_MASK     (0x7u << ASRCFG_INIRQ_SHIFT)
#define ASRSTR_AIDE_MASK      0x7u /* AIDEA/B/C: input FIFO below threshold */

static void imx6_asrc_update_inirq(IMX6ASRCState *s)
{
    uint32_t enabled = (s->regs[ASRC_ASRCTR / 4] >> ASRCTR_ASRE_SHIFT) &
                       ((1u << ASRC_NUM_PAIRS) - 1);

    s->regs[ASRC_ASRCFG / 4] &= ~ASRCFG_INIRQ_MASK;
    s->regs[ASRC_ASRCFG / 4] |= enabled << ASRCFG_INIRQ_SHIFT;
}

static uint64_t imx6_asrc_read(void *opaque, hwaddr offset, unsigned size)
{
    IMX6ASRCState *s = IMX6_ASRC(opaque);

    switch (offset) {
    case ASRC_ASRSTR:
        return ASRSTR_AIDE_MASK;
    case ASRC_ASRDOA:
    case ASRC_ASRDOB:
    case ASRC_ASRDOC:
        return 0;
    default:
        break;
    }

    if (offset >= IMX6_ASRC_NUM_REGS * 4) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: read from unknown offset 0x%" HWADDR_PRIx "\n",
                      TYPE_IMX6_ASRC, offset);
        return 0;
    }
    return s->regs[offset / 4];
}

static void imx6_asrc_write(void *opaque, hwaddr offset, uint64_t val,
                            unsigned size)
{
    IMX6ASRCState *s = IMX6_ASRC(opaque);
    uint32_t v = (uint32_t)val;

    switch (offset) {
    case ASRC_ASRCTR:
        s->regs[ASRC_ASRCTR / 4] = v;
        imx6_asrc_update_inirq(s);
        return;
    case ASRC_ASRCFG:
        s->regs[ASRC_ASRCFG / 4] = (v & ~ASRCFG_INIRQ_MASK) |
                                   (s->regs[ASRC_ASRCFG / 4] &
                                    ASRCFG_INIRQ_MASK);
        return;
    case ASRC_ASRSTR:
        /* Status flags are write-1-to-clear; none are ever raised here. */
        return;
    case ASRC_ASRDIA:
    case ASRC_ASRDIB:
    case ASRC_ASRDIC:
        /* Input FIFO data (prefill zeros, PIO samples) is discarded. */
        return;
    default:
        break;
    }

    if (offset >= IMX6_ASRC_NUM_REGS * 4) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: write 0x%08x to unknown offset 0x%" HWADDR_PRIx
                      "\n", TYPE_IMX6_ASRC, v, offset);
        return;
    }
    s->regs[offset / 4] = v;
}

static const MemoryRegionOps imx6_asrc_ops = {
    .read = imx6_asrc_read,
    .write = imx6_asrc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void imx6_asrc_reset(DeviceState *dev)
{
    IMX6ASRCState *s = IMX6_ASRC(dev);

    memset(s->regs, 0, sizeof(s->regs));
}

static void imx6_asrc_init(Object *obj)
{
    IMX6ASRCState *s = IMX6_ASRC(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &imx6_asrc_ops, s, TYPE_IMX6_ASRC,
                          IMX6_ASRC_MMIO_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
}

static const VMStateDescription vmstate_imx6_asrc = {
    .name = TYPE_IMX6_ASRC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, IMX6ASRCState, IMX6_ASRC_NUM_REGS),
        VMSTATE_END_OF_LIST()
    },
};

static void imx6_asrc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, imx6_asrc_reset);
    dc->vmsd = &vmstate_imx6_asrc;
    dc->desc = "i.MX6 Asynchronous Sample Rate Converter (minimal)";
}

static const TypeInfo imx6_asrc_info = {
    .name = TYPE_IMX6_ASRC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IMX6ASRCState),
    .instance_init = imx6_asrc_init,
    .class_init = imx6_asrc_class_init,
};

static void imx6_asrc_register_types(void)
{
    type_register_static(&imx6_asrc_info);
}

type_init(imx6_asrc_register_types)
