/*
 * Renesas RH850/F1L (R7F7010253) machine model for VW RCD 330 VIP
 *
 * Memory map:
 *   0x00000000 .. 0x000FFFFF  1 MiB Code Flash (ROM)
 *   0xFEDE8000 .. 0xFEE07FFF  128 KiB RAM (96 KiB Local + 32 KiB Retention)
 *   0xFF200000 .. 0xFF207FFF  32 KiB Data Flash (initialized to 0xFF)
 *   0xFFEC0000 .. 0xFFEC003F  OSTM0 (EIINT channel 76)
 *   0xFFF80000 .. 0xFFF8BFFF  Clock / Reset / Standby minimal stub
 *   0xFFFF9000 .. 0xFFFF927F  INTC1 (channels 0..31)
 *   0xFFFFA000 .. 0xFFFFBFFF  INTC2 (channels 32..287)
 *   0xFF000000 .. 0xFFFFFFFF  Unimplemented peripheral catch-all (-d unimp)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "elf.h"
#include "hw/core/boards.h"
#include "hw/core/loader.h"
#include "hw/core/qdev-clock.h"
#include "hw/intc/rh850_intc.h"
#include "hw/misc/unimp.h"
#include "hw/rh850/f1l_csih_dmac.h"
#include "hw/rh850/f1l_faci.h"
#include "hw/rh850/f1l_periph.h"
#include "hw/timer/renesas_ostm.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "system/system.h"
#include "target/rh850/cpu.h"

#define TYPE_RH850_F1L_MACHINE MACHINE_TYPE_NAME("rh850-f1l")
OBJECT_DECLARE_SIMPLE_TYPE(RH850F1LMachineState, RH850_F1L_MACHINE)

#define RH850_F1L_CFLASH_BASE   0x00000000u
#define RH850_F1L_CFLASH_SIZE   (1 * MiB)
#define RH850_F1L_RAM_BASE      0xfede8000u
#define RH850_F1L_RAM_SIZE      (128 * KiB)
#define RH850_F1L_DFLASH_BASE   0xff200000u
#define RH850_F1L_DFLASH_SIZE   (32 * KiB)
#define RH850_F1L_PBUS_BASE     0xff000000u
#define RH850_F1L_PBUS_SIZE     0x01000000u

#define RH850_F1L_OSTM0_BASE    0xffec0000u
#define RH850_F1L_OSTM0_IRQ     76
#define RH850_F1L_CLK_HZ        40000000u

#define RH850_F1L_CLK_BASE      0xfff80000u
#define RH850_F1L_CLK_SIZE      0x0000c000u

#define RH850_F1L_INTC1_BASE    0xffff9000u
#define RH850_F1L_INTC2_BASE    0xffffa000u
#define RH850_F1L_INTC2_SIZE    0x2000u
#define RH850_F1L_INTC_NCH      288

struct RH850F1LMachineState {
    MachineState parent_obj;

    RH850CPU cpu;
    RH850INTCState intc;
    RenesasOSTMState ostm0;
    RH850F1LFaciState faci;
    RH850F1LPortState port;
    RH850F1LPeriphState periph;
    RH850F1LCsihDmacState csih_dmac;
    Clock *clk;
    char *dflash_file;

    MemoryRegion cflash;
    MemoryRegion ram;
    MemoryRegion dflash;
    MemoryRegion clk_mmio;
    MemoryRegion intc2_alias;

    uint32_t cksc_awo_ctl[16];
    uint32_t cksc_ctl[64];
    uint32_t mosc_en;
    uint32_t pll_en;
};

static uint64_t rh850_f1l_clk_read(void *opaque, hwaddr addr, unsigned size)
{
    RH850F1LMachineState *s = opaque;

    switch (addr) {
    case 0x0004: /* PROTS0 */
    case 0x8004: /* PROTS1 */
        return 0;
    case 0x1104: /* MOSCS: bit 2 = MainOSC active */
        return s->mosc_en ? 0x04 : 0x00;
    case 0x9004: /* PLLS: bit 2 = PLL locked */
        return s->pll_en ? 0x04 : 0x00;
    default:
        if (addr >= 0x2000 && addr < 0x3000 &&
            ((addr & 0xff) == 0x00 || (addr & 0xff) == 0x08)) {
            unsigned idx = (addr - 0x2000) >> 8;
            if (idx < ARRAY_SIZE(s->cksc_awo_ctl)) {
                return s->cksc_awo_ctl[idx];
            }
        }
        if (addr >= 0xa000 && addr < 0xc000 &&
            ((addr & 0xff) == 0x00 || (addr & 0xff) == 0x08)) {
            unsigned idx = (addr - 0xa000) >> 8;
            if (idx < ARRAY_SIZE(s->cksc_ctl)) {
                return s->cksc_ctl[idx];
            }
        }
        return 0;
    }
}

static void rh850_f1l_clk_write(void *opaque, hwaddr addr, uint64_t val,
                                unsigned size)
{
    RH850F1LMachineState *s = opaque;

    switch (addr) {
    case 0x1100: /* MOSCE */
        if (val == 1) {
            s->mosc_en = 1;
        } else if (val == 2) {
            s->mosc_en = 0;
        }
        break;
    case 0x9000: /* PLLE */
        if (val == 1) {
            s->pll_en = 1;
        } else if (val == 2) {
            s->pll_en = 0;
        }
        break;
    default:
        if (addr >= 0x2000 && addr < 0x3000 && (addr & 0xff) == 0x00) {
            unsigned idx = (addr - 0x2000) >> 8;
            if (idx < ARRAY_SIZE(s->cksc_awo_ctl)) {
                s->cksc_awo_ctl[idx] = val;
            }
        } else if (addr >= 0xa000 && addr < 0xc000 && (addr & 0xff) == 0x00) {
            unsigned idx = (addr - 0xa000) >> 8;
            if (idx < ARRAY_SIZE(s->cksc_ctl)) {
                s->cksc_ctl[idx] = val;
            }
        }
        break;
    }
}

static const MemoryRegionOps rh850_f1l_clk_ops = {
    .read = rh850_f1l_clk_read,
    .write = rh850_f1l_clk_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static uint64_t rh850_f1l_cflash_read(void *opaque, hwaddr addr, unsigned size)
{
    return 0;
}

static void rh850_f1l_cflash_write(void *opaque, hwaddr addr, uint64_t val,
                                   unsigned size)
{
    qemu_log_mask(LOG_GUEST_ERROR,
                  "rh850-f1l: write of %u bytes to code flash at 0x%08"
                  HWADDR_PRIx " ignored\n", size, addr);
}

static const MemoryRegionOps rh850_f1l_cflash_ops = {
    .read = rh850_f1l_cflash_read,
    .write = rh850_f1l_cflash_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

#define RH850_F1L_STOCK_TRAILER_SIZE  12u
#define RH850_F1L_SIGNED_TRAILER_SIZE 768u /* 3x 256-byte RSA-2048 signatures */
#define RH850_F1L_MAX_IMAGE_FILE      (16 * MiB)

static void rh850_f1l_load_image(const char *filename)
{
    struct stat st;
    g_autofree char *buf = NULL;
    gsize len = 0;
    GError *gerr = NULL;

    if (stat(filename, &st) != 0) {
        error_report("could not stat image '%s': %s", filename,
                     strerror(errno));
        exit(1);
    }
    if (st.st_size == 0) {
        error_report("image '%s' is empty (0 bytes)", filename);
        exit(1);
    }
    if ((uint64_t)st.st_size > RH850_F1L_MAX_IMAGE_FILE) {
        error_report("image '%s' is too large (%" PRId64 " bytes, max %" PRIu64 ")",
                     filename, (int64_t)st.st_size,
                     (uint64_t)RH850_F1L_MAX_IMAGE_FILE);
        exit(1);
    }

    if (!g_file_get_contents(filename, &buf, &len, &gerr)) {
        error_report("could not read image '%s': %s", filename, gerr->message);
        g_error_free(gerr);
        exit(1);
    }

    if (len >= 4 && memcmp(buf, ELFMAG, SELFMAG) == 0) {
        ssize_t size = load_elf(filename, NULL, NULL, NULL, NULL, NULL, NULL,
                                NULL, ELFDATA2LSB, EM_V800, 0, 0);
        if (size < 0) {
            error_report("could not load ELF '%s': %s", filename,
                         load_elf_strerror(size));
            exit(1);
        }
        return;
    }

    if (len > RH850_F1L_CFLASH_SIZE) {
        /* Stock vipImage.bin is 1 MiB + 12 B (unsigned) or 768 B (signed) */
        if (len != RH850_F1L_CFLASH_SIZE + RH850_F1L_STOCK_TRAILER_SIZE &&
            len != RH850_F1L_CFLASH_SIZE + RH850_F1L_SIGNED_TRAILER_SIZE) {
            warn_report("rh850-f1l: raw image '%s' (%zu bytes) exceeds 1 MiB "
                        "Code Flash; truncating to %" PRIu64 " bytes",
                        filename, (size_t)len, (uint64_t)RH850_F1L_CFLASH_SIZE);
        }
        len = RH850_F1L_CFLASH_SIZE;
    }
    rom_add_blob_fixed("rh850-f1l.cflash", buf, len, RH850_F1L_CFLASH_BASE);
}

static void f1l_can_tx_forward(void *opaque, uint32_t can_id,
                               const uint8_t *data, uint8_t dlc)
{
    rh850_f1l_csih_send_can_tx(DEVICE(opaque), can_id, data, dlc);
}

static void rh850_f1l_init(MachineState *machine)
{
    RH850F1LMachineState *s = RH850_F1L_MACHINE(machine);
    MemoryRegion *sysmem = get_system_memory();
    SysBusDevice *intc_sbd;
    SysBusDevice *ostm_sbd;
    int i;

    object_initialize_child(OBJECT(machine), "cpu", &s->cpu,
                            machine->cpu_type);
    qdev_realize(DEVICE(&s->cpu), NULL, &error_fatal);
    qemu_register_resettable(OBJECT(&s->cpu));

    /* Code Flash (1 MiB at 0x00000000, erased = 0xFF) */
    memory_region_init_rom_device(&s->cflash, NULL, &rh850_f1l_cflash_ops,
                                  s, "rh850-f1l.cflash", RH850_F1L_CFLASH_SIZE,
                                  &error_fatal);
    memset(memory_region_get_ram_ptr(&s->cflash), 0xff, RH850_F1L_CFLASH_SIZE);
    memory_region_add_subregion(sysmem, RH850_F1L_CFLASH_BASE, &s->cflash);

    /* Local + Retention RAM (128 KiB contiguous: 0xFEDE8000..0xFEE07FFF) */
    memory_region_init_ram(&s->ram, NULL, "rh850-f1l.ram",
                           RH850_F1L_RAM_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, RH850_F1L_RAM_BASE, &s->ram);

    /* Unimplemented MMIO catch-all underneath explicit peripheral regions */
    create_unimplemented_device("rh850-f1l.pbus", RH850_F1L_PBUS_BASE,
                                RH850_F1L_PBUS_SIZE);

    /* Data Flash (32 KiB at 0xFF200000, erased = 0xFF) */
    memory_region_init_ram(&s->dflash, NULL, "rh850-f1l.dflash",
                           RH850_F1L_DFLASH_SIZE, &error_fatal);
    memset(memory_region_get_ram_ptr(&s->dflash), 0xff, RH850_F1L_DFLASH_SIZE);
    memory_region_add_subregion_overlap(sysmem, RH850_F1L_DFLASH_BASE,
                                        &s->dflash, 1);

    /* FACI DataFlash controller (0xFFA10000, 0xFFA12000, 0xFFA20000, 0xFFC62C00) */
    {
        SysBusDevice *faci_sbd;
        object_initialize_child(OBJECT(machine), "faci", &s->faci,
                                TYPE_RH850_F1L_FACI);
        faci_sbd = SYS_BUS_DEVICE(&s->faci);
        sysbus_realize(faci_sbd, &error_fatal);
        rh850_f1l_faci_set_dflash(DEVICE(&s->faci),
                                  memory_region_get_ram_ptr(&s->dflash),
                                  RH850_F1L_DFLASH_SIZE, s->dflash_file);
        memory_region_add_subregion_overlap(sysmem, RH850_F1L_FACI_CTRL_BASE,
                                            sysbus_mmio_get_region(faci_sbd, 0), 1);
        memory_region_add_subregion_overlap(sysmem, RH850_F1L_FACI_FCURAM_BASE,
                                            sysbus_mmio_get_region(faci_sbd, 1), 1);
        memory_region_add_subregion_overlap(sysmem, RH850_F1L_FACI_CMD_BASE,
                                            sysbus_mmio_get_region(faci_sbd, 2), 1);
        memory_region_add_subregion_overlap(sysmem, RH850_F1L_FACI_ECC_BASE,
                                            sysbus_mmio_get_region(faci_sbd, 3), 1);
        memory_region_add_subregion_overlap(sysmem, RH850_F1L_FACI_BFL_BASE,
                                            sysbus_mmio_get_region(faci_sbd, 4), 1);
        memory_region_add_subregion_overlap(sysmem, RH850_F1L_BFLASH_BASE,
                                            sysbus_mmio_get_region(faci_sbd, 5), 2);
        memory_region_add_subregion_overlap(sysmem, RH850_F1L_FACI_PRD_BASE,
                                            sysbus_mmio_get_region(faci_sbd, 6), 1);
    }

    /* Clock / Reset / Standby minimal stub (0xFFF80000..0xFFF8BFFF) */
    memory_region_init_io(&s->clk_mmio, NULL, &rh850_f1l_clk_ops, s,
                          "rh850-f1l.clk", RH850_F1L_CLK_SIZE);
    memory_region_add_subregion_overlap(sysmem, RH850_F1L_CLK_BASE,
                                        &s->clk_mmio, 1);

    /* Interrupt Controller (INTC1 @ 0xFFFF9000, INTC2 @ 0xFFFFA000) */
    object_initialize_child(OBJECT(machine), "intc", &s->intc, TYPE_RH850_INTC);
    qdev_prop_set_uint32(DEVICE(&s->intc), "num-channels", RH850_F1L_INTC_NCH);
    qdev_prop_set_uint8(DEVICE(&s->intc), "prio-bits", 4);
    qdev_prop_set_bit(DEVICE(&s->intc), "u2c-level-table", false);
    qdev_prop_set_uint32(DEVICE(&s->intc), "intc2-imr-offset", 0x400);
    intc_sbd = SYS_BUS_DEVICE(&s->intc);
    sysbus_realize(intc_sbd, &error_fatal);
    memory_region_add_subregion_overlap(sysmem, RH850_F1L_INTC1_BASE,
                                        sysbus_mmio_get_region(intc_sbd, 0), 1);
    memory_region_init_alias(&s->intc2_alias, OBJECT(s), "rh850-f1l.intc2",
                             sysbus_mmio_get_region(intc_sbd, 1), 0,
                             RH850_F1L_INTC2_SIZE);
    memory_region_add_subregion_overlap(sysmem, RH850_F1L_INTC2_BASE,
                                        &s->intc2_alias, 1);
    for (i = 0; i < RH850_INTC_OUT_NUM; i++) {
        sysbus_connect_irq(intc_sbd, i, qdev_get_gpio_in(DEVICE(&s->cpu), i));
    }
    for (i = 0; i < RH850_INTC_ACK_NUM; i++) {
        qdev_connect_gpio_out_named(DEVICE(&s->cpu), "intc-ack", i,
                                    qdev_get_gpio_in_named(DEVICE(intc_sbd),
                                                           "ack", i));
    }

    /* OSTM0 (0xFFEC0000, EIINT channel 76) */
    s->clk = clock_new(OBJECT(s), "clk-ostm");
    clock_set_hz(s->clk, RH850_F1L_CLK_HZ);
    object_initialize_child(OBJECT(machine), "ostm0", &s->ostm0,
                            TYPE_RENESAS_OSTM);
    qdev_prop_set_bit(DEVICE(&s->ostm0), "has-ie", false);
    qdev_connect_clock_in(DEVICE(&s->ostm0), "clk", s->clk);
    ostm_sbd = SYS_BUS_DEVICE(&s->ostm0);
    sysbus_realize(ostm_sbd, &error_fatal);
    memory_region_add_subregion_overlap(sysmem, RH850_F1L_OSTM0_BASE,
                                        sysbus_mmio_get_region(ostm_sbd, 0), 1);
    sysbus_connect_irq(ostm_sbd, 0,
                       qdev_get_gpio_in(DEVICE(&s->intc), RH850_F1L_OSTM0_IRQ));

    /* PORT (0xFFC10000, INTP9 -> EIINT ch 141) */
    {
        SysBusDevice *port_sbd;
        object_initialize_child(OBJECT(machine), "port", &s->port,
                                TYPE_RH850_F1L_PORT);
        port_sbd = SYS_BUS_DEVICE(&s->port);
        sysbus_realize(port_sbd, &error_fatal);
        memory_region_add_subregion_overlap(sysmem, RH850_F1L_PORT_BASE,
                                            sysbus_mmio_get_region(port_sbd, 0), 1);
        sysbus_connect_irq(port_sbd, 0,
                           qdev_get_gpio_in(DEVICE(&s->intc),
                                            RH850_F1L_INTP9_IRQ));
        sysbus_connect_irq(port_sbd, 1,
                           qdev_get_gpio_in(DEVICE(&s->intc),
                                            RH850_F1L_INTP_PWR_IRQ));
        sysbus_connect_irq(port_sbd, 2,
                           qdev_get_gpio_in(DEVICE(&s->intc),
                                            RH850_F1L_INTP_KL30_IRQ));
        sysbus_connect_irq(port_sbd, 3,
                           qdev_get_gpio_in(DEVICE(&s->intc),
                                            RH850_F1L_INTP_VOLA_IRQ));
        sysbus_connect_irq(port_sbd, 4,
                           qdev_get_gpio_in(DEVICE(&s->intc),
                                            RH850_F1L_INTP_VOLB_IRQ));
    }

    /* Minimal Board Peripherals (RSCAN0, RIIC0, ADCA0, TAU, WDTA0) */
    {
        SysBusDevice *periph_sbd;
        object_initialize_child(OBJECT(machine), "periph", &s->periph,
                                TYPE_RH850_F1L_PERIPH);
        periph_sbd = SYS_BUS_DEVICE(&s->periph);
        sysbus_realize(periph_sbd, &error_fatal);
        memory_region_add_subregion_overlap(sysmem, RH850_F1L_RSCAN0_BASE,
                                            sysbus_mmio_get_region(periph_sbd, 0), 1);
        memory_region_add_subregion_overlap(sysmem, RH850_F1L_RIIC0_BASE,
                                            sysbus_mmio_get_region(periph_sbd, 1), 1);
        memory_region_add_subregion_overlap(sysmem, RH850_F1L_ADCA0_BASE,
                                            sysbus_mmio_get_region(periph_sbd, 2), 1);
        memory_region_add_subregion_overlap(sysmem, RH850_F1L_TAUD0_BASE,
                                            sysbus_mmio_get_region(periph_sbd, 3), 1);
        memory_region_add_subregion_overlap(sysmem, RH850_F1L_TAUB0_BASE,
                                            sysbus_mmio_get_region(periph_sbd, 4), 1);
        memory_region_add_subregion_overlap(sysmem, RH850_F1L_TAUJ0_BASE,
                                            sysbus_mmio_get_region(periph_sbd, 5), 1);
        memory_region_add_subregion_overlap(sysmem, RH850_F1L_WDTA0_BASE,
                                            sysbus_mmio_get_region(periph_sbd, 6), 1);
        memory_region_add_subregion_overlap(sysmem, RH850_F1L_RLIN3_BASE,
                                            sysbus_mmio_get_region(periph_sbd, 7), 1);
        sysbus_connect_irq(periph_sbd, 0,
                           qdev_get_gpio_in(DEVICE(&s->intc),
                                            RH850_F1L_RSCAN_RXF_IRQ));
        sysbus_connect_irq(periph_sbd, 1,
                           qdev_get_gpio_in(DEVICE(&s->intc),
                                            RH850_F1L_RIIC0_EE_IRQ));
        sysbus_connect_irq(periph_sbd, 2,
                           qdev_get_gpio_in(DEVICE(&s->intc),
                                            RH850_F1L_RIIC0_RI_IRQ));
        sysbus_connect_irq(periph_sbd, 3,
                           qdev_get_gpio_in(DEVICE(&s->intc),
                                            RH850_F1L_RIIC0_TI_IRQ));
        sysbus_connect_irq(periph_sbd, 4,
                           qdev_get_gpio_in(DEVICE(&s->intc),
                                            RH850_F1L_RIIC0_TE_IRQ));
        sysbus_connect_irq(periph_sbd, 5,
                           qdev_get_gpio_in(DEVICE(&s->intc),
                                            RH850_F1L_RLIN30_RX_IRQ));
        sysbus_connect_irq(periph_sbd, 6,
                           qdev_get_gpio_in(DEVICE(&s->intc),
                                            RH850_F1L_RSCAN_TX_IRQ));
    }

    /* CSIH3 SPI Slave + DMAC + VipBridgeMsg socket bridge */
    {
        SysBusDevice *cd_sbd;
        object_initialize_child(OBJECT(machine), "csih-dmac", &s->csih_dmac,
                                TYPE_RH850_F1L_CSIH_DMAC);
        cd_sbd = SYS_BUS_DEVICE(&s->csih_dmac);
        sysbus_realize(cd_sbd, &error_fatal);
        rh850_f1l_csih_dmac_set_targets(DEVICE(&s->csih_dmac),
                                        DEVICE(&s->port),
                                        DEVICE(&s->periph));
        memory_region_add_subregion_overlap(sysmem, RH850_F1L_CSIH3_CTL_BASE,
                                            sysbus_mmio_get_region(cd_sbd, 0), 1);
        memory_region_add_subregion_overlap(sysmem, RH850_F1L_CSIH3_DATA_BASE,
                                            sysbus_mmio_get_region(cd_sbd, 1), 1);
        memory_region_add_subregion_overlap(sysmem, RH850_F1L_DMAC_BASE,
                                            sysbus_mmio_get_region(cd_sbd, 2), 1);
        memory_region_add_subregion_overlap(sysmem, RH850_F1L_DMAC_DTFR_BASE,
                                            sysbus_mmio_get_region(cd_sbd, 3), 1);
        qdev_connect_gpio_out_named(DEVICE(&s->port), "srq", 0,
                                    qdev_get_gpio_in_named(DEVICE(&s->csih_dmac),
                                                           "srq", 0));
        qdev_connect_gpio_out_named(DEVICE(&s->port), "rev", 0,
                                    qdev_get_gpio_in_named(DEVICE(&s->csih_dmac),
                                                           "rev", 0));
        rh850_f1l_rscan_set_tx_cb(DEVICE(&s->periph), f1l_can_tx_forward,
                                  DEVICE(&s->csih_dmac));
    }

    if (machine->kernel_filename) {
        rh850_f1l_load_image(machine->kernel_filename);
    }
}

static char *rh850_f1l_get_dflash_file(Object *obj, Error **errp)
{
    return g_strdup(RH850_F1L_MACHINE(obj)->dflash_file);
}

static void rh850_f1l_set_dflash_file(Object *obj, const char *value,
                                      Error **errp)
{
    RH850F1LMachineState *s = RH850_F1L_MACHINE(obj);
    g_free(s->dflash_file);
    s->dflash_file = g_strdup(value);
}

static void rh850_f1l_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    static const char * const valid_cpu_types[] = {
        TYPE_RH850_G4KH_CPU,
        NULL
    };

    mc->desc = "Renesas RH850/F1L (R7F7010253, VW RCD 330 VIP)";
    mc->init = rh850_f1l_init;
    mc->default_cpu_type = TYPE_RH850_G4KH_CPU;
    mc->valid_cpu_types = valid_cpu_types;

    object_class_property_add_str(oc, "dflash-file",
                                  rh850_f1l_get_dflash_file,
                                  rh850_f1l_set_dflash_file);
    object_class_property_set_description(oc, "dflash-file",
                                          "Optional 32 KiB DataFlash backing file");
}

static void rh850_f1l_finalize(Object *obj)
{
    RH850F1LMachineState *s = RH850_F1L_MACHINE(obj);
    g_free(s->dflash_file);
}

static const TypeInfo rh850_f1l_types[] = {
    {
        .name          = TYPE_RH850_F1L_MACHINE,
        .parent        = TYPE_MACHINE,
        .instance_size = sizeof(RH850F1LMachineState),
        .instance_finalize = rh850_f1l_finalize,
        .class_init    = rh850_f1l_class_init,
    },
};

DEFINE_TYPES(rh850_f1l_types)
