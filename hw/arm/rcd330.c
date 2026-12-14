/*
 * VW / Visteon RCD 330 (6RD 035 187 B/C/E/F) i.MX6 System Emulation.
 *
 * Based on Freescale i.MX6 (Visteon Eagle board, MACH_TYPE 4400 / 0x1130).
 *
 * This code is licensed under the GPL, version 2 or later.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "chardev/char.h"
#include "hw/arm/fsl-imx6.h"
#include "hw/audio/imx6_asrc.h"
#include "hw/arm/boot.h"
#include "hw/core/boards.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/i2c/i2c.h"
#include "hw/misc/rcd330_alps_bt.h"
#include "hw/misc/unimp.h"
#include "hw/sd/sd.h"
#include "hw/ssi/ssi.h"
#include "migration/vmstate.h"
#include "system/blockdev.h"
#include "system/system.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "system/qtest.h"

#define MACH_TYPE_MX6Q_EAGLE 4400

extern MemoryRegion *rcd330_vip_mmio(DeviceState *dev);

typedef struct {
    MemoryRegion iomem;
    uint32_t regs[0x8000 / 4];
} MxsStubState;

static uint64_t mxs_stub_read(void *opaque, hwaddr offset, unsigned size)
{
    MxsStubState *s = opaque;
    uint32_t idx = offset >> 2;
    if (idx < ARRAY_SIZE(s->regs)) {
        return s->regs[idx];
    }
    return 0;
}

static void mxs_stub_write(void *opaque, hwaddr offset, uint64_t val,
                           unsigned size)
{
    MxsStubState *s = opaque;
    uint32_t base = offset & ~0xf;
    uint32_t idx = base >> 2;
    if (idx >= ARRAY_SIZE(s->regs)) {
        return;
    }
    switch (offset & 0xf) {
    case 0x0: /* CTRL */
        s->regs[idx] = (uint32_t)val;
        break;
    case 0x4: /* SET */
        s->regs[idx] |= (uint32_t)val;
        break;
    case 0x8: /* CLR */
        s->regs[idx] &= ~(uint32_t)val;
        break;
    case 0xc: /* TOG */
        s->regs[idx] ^= (uint32_t)val;
        break;
    }
    /* Mirror SFTRST (bit 31) to CLKGATE (bit 30) so __mxs_reset_block passes */
    if ((offset & 0xfff) == 0 || (offset & 0xfff) == 4 ||
        (offset & 0xfff) == 8 || (offset & 0xfff) == 0xc) {
        if (s->regs[idx] & (1u << 31)) {
            s->regs[idx] |= (1u << 30);
        } else {
            s->regs[idx] &= ~(1u << 30);
        }
    }
}

static const MemoryRegionOps mxs_stub_ops = {
    .read = mxs_stub_read,
    .write = mxs_stub_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
};

typedef struct {
    MemoryRegion iomem;
    uint32_t regs[0x4000 / 4];
} VivanteStubState;

static uint64_t vivante_stub_read(void *opaque, hwaddr offset, unsigned size)
{
    VivanteStubState *s = opaque;
    if (offset == 0x0000) {
        return s->regs[0] | 0x30000; /* AQHiClockControl: clocks/idle ready */
    }
    if (offset == 0x0004) {
        return 0x7fffffff; /* AQHiIdle: all GPU engines idle */
    }
    uint32_t idx = offset >> 2;
    if (idx < ARRAY_SIZE(s->regs)) {
        return s->regs[idx];
    }
    return 0;
}

static void vivante_stub_write(void *opaque, hwaddr offset, uint64_t val,
                               unsigned size)
{
    VivanteStubState *s = opaque;
    uint32_t idx = offset >> 2;
    if (idx < ARRAY_SIZE(s->regs)) {
        if (offset == 0x0000) {
            val &= ~(1u << 12); /* auto-clear SOFT_RESET */
        }
        s->regs[idx] = (uint32_t)val;
    }
}

static const MemoryRegionOps vivante_stub_ops = {
    .read = vivante_stub_read,
    .write = vivante_stub_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
};

static void map_vivante_stub(const char *name, hwaddr addr)
{
    VivanteStubState *vs = g_new0(VivanteStubState, 1);
    memory_region_init_io(&vs->iomem, NULL, &vivante_stub_ops, vs, name, 0x4000);
    memory_region_add_subregion(get_system_memory(), addr, &vs->iomem);
}

#define TYPE_ADV7182_STUB "rcd330-adv7182"
OBJECT_DECLARE_SIMPLE_TYPE(Adv7182StubState, ADV7182_STUB)

struct Adv7182StubState {
    I2CSlave parent_obj;
    uint8_t regs[256];
    uint8_t reg_ptr;
    bool have_reg;
};

static int adv7182_stub_event(I2CSlave *i2c, enum i2c_event event)
{
    Adv7182StubState *s = ADV7182_STUB(i2c);
    if (event == I2C_START_SEND) {
        s->have_reg = false;
    }
    return 0;
}

static uint8_t adv7182_stub_rx(I2CSlave *i2c)
{
    Adv7182StubState *s = ADV7182_STUB(i2c);
    return s->regs[s->reg_ptr++];
}

static int adv7182_stub_tx(I2CSlave *i2c, uint8_t data)
{
    Adv7182StubState *s = ADV7182_STUB(i2c);
    if (!s->have_reg) {
        s->reg_ptr = data;
        s->have_reg = true;
    } else {
        s->regs[s->reg_ptr++] = data;
    }
    return 0;
}

static void adv7182_stub_reset(DeviceState *dev)
{
    Adv7182StubState *s = ADV7182_STUB(dev);
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[0x10] = 0x05; /* Status 1: In lock, NTSC */
    s->regs[0x11] = 0x40; /* Ident: ADV7182 */
    s->have_reg = false;
}

static const VMStateDescription vmstate_adv7182 = {
    .name = TYPE_ADV7182_STUB,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, Adv7182StubState),
        VMSTATE_UINT8_ARRAY(regs, Adv7182StubState, 256),
        VMSTATE_UINT8(reg_ptr, Adv7182StubState),
        VMSTATE_BOOL(have_reg, Adv7182StubState),
        VMSTATE_END_OF_LIST()
    }
};

static void adv7182_stub_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    device_class_set_legacy_reset(dc, adv7182_stub_reset);
    dc->vmsd = &vmstate_adv7182;
    k->event = adv7182_stub_event;
    k->recv = adv7182_stub_rx;
    k->send = adv7182_stub_tx;
}

static const TypeInfo adv7182_stub_info = {
    .name = TYPE_ADV7182_STUB,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(Adv7182StubState),
    .class_init = adv7182_stub_class_init,
};

struct Rcd330MachineState {
    MachineState parent_obj;

    FslIMX6State soc;
    CanBusState *canbus[FSL_IMX6_NUM_CANS];
    struct arm_boot_info bootinfo;
};

#define TYPE_RCD330_MACHINE MACHINE_TYPE_NAME("rcd330")
OBJECT_DECLARE_SIMPLE_TYPE(Rcd330MachineState, RCD330_MACHINE)

static void rcd330_write_secondary(ARMCPU *cpu,
                                   const struct arm_boot_info *info)
{
}

static void rcd330_reset_secondary(ARMCPU *cpu,
                                   const struct arm_boot_info *info)
{
}

static void rcd330_attach_sd_card(DriveInfo *dinfo, DeviceState *usdhc_dev)
{
    if (!dinfo) {
        return;
    }
    DeviceState *card = qdev_new(TYPE_SD_CARD);
    qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(dinfo),
                            &error_fatal);
    qdev_realize_and_unref(card, qdev_get_child_bus(usdhc_dev, "sd-bus"),
                           &error_fatal);
}

static void rcd330_init(MachineState *machine)
{
    Rcd330MachineState *s = RCD330_MACHINE(machine);

    if (machine->ram_size > FSL_IMX6_MMDC_SIZE) {
        error_report("RAM size " RAM_ADDR_FMT " above max supported (%08x)",
                     machine->ram_size, FSL_IMX6_MMDC_SIZE);
        exit(1);
    }

    object_initialize_child(OBJECT(machine), "soc", &s->soc, TYPE_FSL_IMX6);
    object_property_set_int(OBJECT(&s->soc), "fec-phy-num", 6, &error_fatal);
    object_property_set_uint(OBJECT(&s->soc.ccm), "digprog", 0x00610000,
                             &error_fatal);

    for (int i = 0; i < FSL_IMX6_NUM_CANS; i++) {
        g_autofree char *bus_name = g_strdup_printf("canbus%d", i);

        object_property_set_link(OBJECT(&s->soc), bus_name,
                                 OBJECT(s->canbus[i]), &error_fatal);
    }

    Chardev *alps_bt_chr = NULL;
    if (!serial_hd(4)) {
        alps_bt_chr = qemu_chardev_new("rcd330-alps-bt",
                                       TYPE_CHARDEV_RCD330_ALPS_BT,
                                       NULL, NULL, &error_fatal);
        qdev_prop_set_chr(DEVICE(&s->soc.uart[4]), "chardev", alps_bt_chr);
    }

    sysbus_realize(SYS_BUS_DEVICE(&s->soc), &error_fatal);

    memory_region_add_subregion(get_system_memory(), FSL_IMX6_MMDC_ADDR,
                                machine->ram);

    /* Map i.MX6 IPU1 Display Controller (/dev/fb0 800x480) */
    {
        DeviceState *ipu = qdev_new("imx6.ipu");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(ipu), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(ipu), 0, FSL_IMX6_IPU_1_ADDR);
        DeviceState *gic = DEVICE(&s->soc.a9mpcore.gic);
        sysbus_connect_irq(SYS_BUS_DEVICE(ipu), 0,
                           qdev_get_gpio_in(gic, FSL_IMX6_IPU1_ERROR_IRQ));
        sysbus_connect_irq(SYS_BUS_DEVICE(ipu), 1,
                           qdev_get_gpio_in(gic, FSL_IMX6_IPU1_SYNC_IRQ));
    }

    /*
     * i.MX6 ASRC (0x02034000, IRQ 50).  Without it mxc_asrc's
     * asrc_start_conv() spins forever on ASRCFG.INIRQx with IRQs masked as
     * soon as opt/media's media_player opens hw:0,2 (asrc_esai).
     */
    {
        DeviceState *asrc = qdev_new(TYPE_IMX6_ASRC);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(asrc), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(asrc), 0, FSL_IMX6_ASRC_ADDR);
        sysbus_connect_irq(SYS_BUS_DEVICE(asrc), 0,
                           qdev_get_gpio_in(DEVICE(&s->soc.a9mpcore.gic),
                                            FSL_IMX6_ASRC_IRQ));
    }

    /*
     * Stub Vivante GC880 / GC320 / GC355 GPU MMIO regions so galcore in
     * Linux 3.0.35 probes cleanly without bus faults or idle-poll delays.
     */
    map_vivante_stub("vivante-gpu3d", 0x00130000);
    map_vivante_stub("vivante-gpu2d", 0x00134000);
    map_vivante_stub("vivante-openvg", 0x02204000);

    MxsStubState *mxs_stub = g_new0(MxsStubState, 1);
    memory_region_init_io(&mxs_stub->iomem, OBJECT(machine), &mxs_stub_ops,
                          mxs_stub, "rcd330-mxs-stub", 0x6000);
    memory_region_add_subregion(get_system_memory(), 0x00112000,
                                &mxs_stub->iomem);

    /*
     * fsl-imx6 already maps native TYPE_IMX_USBPHY at 0x020c9000 (USBPHY1)
     * and 0x020ca000 (USBPHY2), handling 5606_skoda/opt/launch.sh memtool
     * writes to USBPHY1_TX_CLR (+0x18) and USBPHY1_TX_SET (+0x14).
     * Map only the reserved 0x1000 gap at 0x020cb000..0x020cbfff before SNVS.
     */
    MxsStubState *usbphy_rsvd = g_new0(MxsStubState, 1);
    memory_region_init_io(&usbphy_rsvd->iomem, OBJECT(machine), &mxs_stub_ops,
                          usbphy_rsvd, "rcd330-usbphy-rsvd", 0x1000);
    memory_region_add_subregion(get_system_memory(), 0x020cb000,
                                &usbphy_rsvd->iomem);

    /* Attach ADV7182 RVC decoder stub at 0x20/0x21 on I2C1..3 */
    for (int i = 0; i < FSL_IMX6_NUM_I2CS; i++) {
        I2CBus *i2c = I2C_BUS(QLIST_FIRST(&DEVICE(&s->soc.i2c[i])->child_bus));
        if (i2c) {
            i2c_slave_create_simple(i2c, TYPE_ADV7182_STUB, 0x20);
            i2c_slave_create_simple(i2c, TYPE_ADV7182_STUB, 0x21);
        }
    }

    /*
     * Visteon Eagle uses I2C4 (0x021f8000, IRQ 67 -> GIC SPI 35 -> i2c-3)
     * for ADV7182 (0x21) and Atmel maXTouch (0x4b).
     */
    {
        DeviceState *i2c4 = qdev_new(TYPE_IMX_I2C);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(i2c4), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(i2c4), 0, 0x021f8000);
        sysbus_connect_irq(SYS_BUS_DEVICE(i2c4), 0,
                           qdev_get_gpio_in(DEVICE(&s->soc.a9mpcore.gic), 35));
        I2CBus *bus4 = I2C_BUS(QLIST_FIRST(&i2c4->child_bus));
        if (bus4) {
            i2c_slave_create_simple(bus4, TYPE_ADV7182_STUB, 0x20);
            i2c_slave_create_simple(bus4, TYPE_ADV7182_STUB, 0x21);
            I2CSlave *mxt = i2c_slave_create_simple(bus4, "atmel.mxt", 0x4b);
            qdev_connect_gpio_out_named(DEVICE(mxt), "irq", 0,
                                        qdev_get_gpio_in(DEVICE(&s->soc.gpio[0]), 27));
        }
    }

    /* Attach Renesas RH850 VIP MCU to eCSPI2 (spi2 -> /dev/spidev1.0) */
    {
        Object *spi_dev = object_resolve_path_component(OBJECT(&s->soc), "spi2");
        if (spi_dev) {
            SSIBus *spi_bus = (SSIBus *)qdev_get_child_bus(DEVICE(spi_dev), "spi");
            if (spi_bus) {
                DeviceState *vip = qdev_new("rcd330-vip");
                qdev_realize_and_unref(vip, BUS(spi_bus), &error_fatal);
                if (alps_bt_chr) {
                    rcd330_vip_set_alps_bt(vip, alps_bt_chr);
                }
                qdev_connect_gpio_out_named(
                    vip, "srq", 0,
                    qdev_get_gpio_in(DEVICE(&s->soc.gpio[1]), 8));
                qdev_connect_gpio_out_named(
                    vip, "knob-a", 0,
                    qdev_get_gpio_in(DEVICE(&s->soc.gpio[2]), 24));
                qdev_connect_gpio_out_named(
                    vip, "knob-b", 0,
                    qdev_get_gpio_in(DEVICE(&s->soc.gpio[2]), 25));
                qdev_connect_gpio_out_named(
                    vip, "rev-gpio", 0,
                    qdev_get_gpio_in(DEVICE(&s->soc.gpio[1]), 12));
                memory_region_add_subregion(get_system_memory(), 0x021fc000,
                                            rcd330_vip_mmio(vip));
            }
        }
    }

    /* Attach -sd drive (index=0) to uSDHC1 (sdhci-esdhc-imx.0 -> mmcblk0 on Visteon Eagle) */
    rcd330_attach_sd_card(drive_get(IF_SD, 0, 0), DEVICE(&s->soc.usdhc[0]));

    /* Attach optional second SD drive (index=1) to uSDHC2 (mmcblk1) for persistent /pss */
    rcd330_attach_sd_card(drive_get(IF_SD, 0, 1), DEVICE(&s->soc.usdhc[1]));

    s->bootinfo.loader_start = FSL_IMX6_MMDC_ADDR;
    s->bootinfo.board_id = MACH_TYPE_MX6Q_EAGLE;
    s->bootinfo.ram_size = machine->ram_size;
    s->bootinfo.secure_boot = true;
    s->bootinfo.write_secondary_boot = rcd330_write_secondary;
    s->bootinfo.secondary_cpu_reset_hook = rcd330_reset_secondary;

    if (!qtest_enabled()) {
        arm_load_kernel(&s->soc.cpu[0], machine, &s->bootinfo);
    }
}

static void rcd330_machine_instance_init(Object *obj)
{
    Rcd330MachineState *s = RCD330_MACHINE(obj);

    object_property_add_link(obj, "canbus0", TYPE_CAN_BUS,
                             (Object **)&s->canbus[0],
                             object_property_allow_set_link,
                             0);
    object_property_add_link(obj, "canbus1", TYPE_CAN_BUS,
                             (Object **)&s->canbus[1],
                             object_property_allow_set_link,
                             0);
}

static void rcd330_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "VW RCD 330 Headunit (i.MX6 Eagle Board)";
    mc->init = rcd330_init;
    /* i.MX6DL (digprog 0x00610000) is dual-core Cortex-A9 */
    mc->max_cpus = 2;
    mc->default_cpus = 1;
    mc->ignore_memory_transaction_failures = true;
    mc->default_ram_size = 512 * MiB;
    mc->default_ram_id = "rcd330.ram";
}

static const TypeInfo rcd330_machine_typeinfo = {
    .name          = TYPE_RCD330_MACHINE,
    .parent        = TYPE_MACHINE,
    .class_init    = rcd330_machine_class_init,
    .instance_init = rcd330_machine_instance_init,
    .instance_size = sizeof(Rcd330MachineState),
    .abstract      = false,
};

static void rcd330_machine_register_types(void)
{
    type_register_static(&adv7182_stub_info);
    type_register_static(&rcd330_machine_typeinfo);
}

type_init(rcd330_machine_register_types)
