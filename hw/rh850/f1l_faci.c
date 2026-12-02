/*
 * Renesas RH850/F1L FACI DataFlash Controller
 *
 * Implements the FACI registers (0xFFA10000), FCU RAM (0xFFA12000),
 * command issue area (0xFFA20000), and ECC/mode registers (0xFFA00000)
 * backing the 32 KiB DataFlash at 0xFF200000.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "migration/vmstate.h"
#include "hw/rh850/f1l_faci.h"

#define FACI_FASTAT     0x10
#define FACI_FSADDR     0x30
#define FACI_FEADDR     0x34
#define FACI_FCURAME    0x54
#define FACI_FSTATR     0x80
#define FACI_FENTRYR    0x84
#define FACI_FBCSTAT    0xd4
#define FACI_FPSADDR    0xd8
#define FACI_FPCKAR     0xe4

#define FSTATR_FRDY     (1u << 15)

static void faci_flush_dflash(RH850F1LFaciState *s)
{
    GError *gerr = NULL;

    if (!s->dflash_path || !s->dflash_buf || s->dflash_size == 0) {
        return;
    }
    if (!g_file_set_contents(s->dflash_path, (const char *)s->dflash_buf,
                             s->dflash_size, &gerr)) {
        error_report("rh850-f1l-faci: failed to persist DataFlash '%s': %s",
                     s->dflash_path, gerr ? gerr->message : "unknown error");
        g_clear_error(&gerr);
    }
}

static uint32_t faci_dflash_offset(RH850F1LFaciState *s, uint32_t addr)
{
    if (s->dflash_size == 0) {
        return 0;
    }
    /* FDL passes either 0x0000..0x7FFF or 0xFF200000..0xFF207FFF */
    return addr & (uint32_t)(s->dflash_size - 1);
}

static void faci_exec_blank_check(RH850F1LFaciState *s)
{
    uint32_t start = faci_dflash_offset(s, s->fsaddr) & ~3u;
    uint32_t end = faci_dflash_offset(s, s->feaddr) | 3u;
    uint32_t i;

    if (!s->dflash_buf || end < start || end >= s->dflash_size) {
        s->fbcstat = 0;
        return;
    }
    for (i = start; i <= end; i++) {
        if (s->dflash_buf[i] != 0xff) {
            s->fbcstat = 1;
            s->fpsaddr = i & ~3u;
            return;
        }
    }
    s->fbcstat = 0;
    s->fpsaddr = 0;
}

static void faci_exec_erase(RH850F1LFaciState *s)
{
    uint32_t start = faci_dflash_offset(s, s->fsaddr) & ~63u;
    uint32_t end = faci_dflash_offset(s, s->feaddr) | 63u;

    if (!s->dflash_buf || end < start || end >= s->dflash_size) {
        return;
    }
    memset(s->dflash_buf + start, 0xff, (end - start) + 1);
    faci_flush_dflash(s);
}

static void faci_exec_program(RH850F1LFaciState *s)
{
    uint32_t off = faci_dflash_offset(s, s->fsaddr);
    uint32_t nbytes = (uint32_t)s->prog_words_idx * 2;
    uint32_t i;

    if (!s->dflash_buf || off + nbytes > s->dflash_size) {
        return;
    }
    for (i = 0; i < s->prog_words_idx; i++) {
        s->dflash_buf[off + i * 2] = s->prog_buf[i] & 0xff;
        s->dflash_buf[off + i * 2 + 1] = (s->prog_buf[i] >> 8) & 0xff;
    }
    faci_flush_dflash(s);
}

static uint64_t faci_ctrl_read(void *opaque, hwaddr addr, unsigned size)
{
    RH850F1LFaciState *s = opaque;

    switch (addr) {
    case FACI_FASTAT:
        return s->fastat;
    case FACI_FSADDR:
        return s->fsaddr;
    case FACI_FEADDR:
        return s->feaddr;
    case FACI_FCURAME:
        return s->fcurame;
    case FACI_FSTATR:
        return s->fstatr | FSTATR_FRDY;
    case FACI_FENTRYR:
        return s->fentryr;
    case FACI_FBCSTAT:
        return s->fbcstat;
    case FACI_FPSADDR:
        return s->fpsaddr;
    case FACI_FPCKAR:
        return s->fpckar;
    default:
        return 0;
    }
}

static void faci_ctrl_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned size)
{
    RH850F1LFaciState *s = opaque;

    switch (addr) {
    case FACI_FASTAT:
        s->fastat = val & 0xff;
        break;
    case FACI_FSADDR:
        s->fsaddr = (uint32_t)val & ~3u;
        break;
    case FACI_FEADDR:
        s->feaddr = (uint32_t)val & ~3u;
        break;
    case FACI_FCURAME:
        if ((val & 0xff00) == 0xc400) {
            s->fcurame = val & 0x0003;
        }
        break;
    case FACI_FENTRYR:
        if ((val & 0xff00) == 0xaa00) {
            s->fentryr = val & 0x0081;
        }
        break;
    case FACI_FPCKAR:
        if ((val & 0xff00) == 0x1e00) {
            s->fpckar = val & 0x00ff;
        }
        break;
    default:
        break;
    }
}

static const MemoryRegionOps faci_ctrl_ops = {
    .read = faci_ctrl_read,
    .write = faci_ctrl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static uint64_t faci_cmd_read(void *opaque, hwaddr addr, unsigned size)
{
    return 0;
}

static void faci_cmd_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    RH850F1LFaciState *s = opaque;
    uint8_t cmd = val & 0xff;

    /* Program data words phase */
    if (s->pending_cmd == 0xe8) {
        if (!s->prog_count_set) {
            /* Second write after 0xE8 is word count (0..16) */
            s->prog_words_left = MIN((uint16_t)(val & 0xff),
                                     (uint16_t)ARRAY_SIZE(s->prog_buf));
            s->prog_count_set = true;
            return;
        }
        if (s->prog_words_left > 0) {
            if (s->prog_words_idx < ARRAY_SIZE(s->prog_buf)) {
                s->prog_buf[s->prog_words_idx++] = (uint16_t)val;
            }
            s->prog_words_left--;
            return;
        }
        if (cmd == 0xd0 && s->prog_words_idx > 0) {
            faci_exec_program(s);
        }
        s->pending_cmd = 0;
        s->prog_count_set = false;
        s->prog_words_idx = 0;
        s->prog_words_left = 0;
        return;
    }

    if (cmd == 0xd0) {
        if (s->pending_cmd == 0x71) {
            faci_exec_blank_check(s);
        } else if (s->pending_cmd == 0x20) {
            faci_exec_erase(s);
        }
        s->pending_cmd = 0;
        return;
    }

    switch (cmd) {
    case 0x50: /* Status Clear */
        s->fastat = 0;
        s->fstatr = FSTATR_FRDY;
        s->pending_cmd = 0;
        s->prog_count_set = false;
        break;
    case 0xb3: /* Forced Stop */
        s->pending_cmd = 0;
        s->prog_count_set = false;
        s->prog_words_left = 0;
        s->prog_words_idx = 0;
        s->fstatr = FSTATR_FRDY;
        break;
    case 0x71: /* Blank Check */
    case 0x20: /* Block Erase */
    case 0xe8: /* Program */
        s->pending_cmd = cmd;
        s->prog_count_set = false;
        s->prog_words_left = 0;
        s->prog_words_idx = 0;
        break;
    default:
        break;
    }
}

static const MemoryRegionOps faci_cmd_ops = {
    .read = faci_cmd_read,
    .write = faci_cmd_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static uint64_t faci_ecc_read(void *opaque, hwaddr addr, unsigned size)
{
    return 0;
}

static void faci_ecc_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
}

static const MemoryRegionOps faci_ecc_ops = {
    .read = faci_ecc_read,
    .write = faci_ecc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static uint64_t faci_bfl_read(void *opaque, hwaddr addr, unsigned size)
{
    RH850F1LFaciState *s = opaque;

    switch (addr) {
    case 0x0008: /* BFLSEL (0xFFC59008) */
        return s->bflsel;
    case 0x1010: /* 0xFFC5A010 */
        return s->bfl_cfg;
    default:
        return 0;
    }
}

static void faci_bfl_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    RH850F1LFaciState *s = opaque;

    switch (addr) {
    case 0x0008: /* BFLSEL: 1 = overlay Extra Area / FCU ROM at 0x00010000 */
        s->bflsel = val & 1;
        memory_region_set_enabled(&s->bflash_rom, s->bflsel != 0);
        break;
    case 0x1010:
        s->bfl_cfg = val & 0xff;
        break;
    default:
        break;
    }
}

static const MemoryRegionOps faci_bfl_ops = {
    .read = faci_bfl_read,
    .write = faci_bfl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

void rh850_f1l_faci_set_dflash(DeviceState *dev, uint8_t *buf, size_t size,
                               const char *backing_path)
{
    RH850F1LFaciState *s = RH850_F1L_FACI(dev);

    s->dflash_buf = buf;
    s->dflash_size = size;
    g_free(s->dflash_path);
    s->dflash_path = g_strdup(backing_path);

    if (s->dflash_path && g_file_test(s->dflash_path, G_FILE_TEST_EXISTS)) {
        g_autofree char *data = NULL;
        gsize len = 0;
        if (g_file_get_contents(s->dflash_path, &data, &len, NULL)) {
            memcpy(s->dflash_buf, data, MIN(len, s->dflash_size));
        }
    }
}

static void faci_reset_hold(Object *obj, ResetType type)
{
    RH850F1LFaciState *s = RH850_F1L_FACI(obj);

    s->fastat = 0;
    s->bflsel = 0;
    s->bfl_cfg = 0;
    memory_region_set_enabled(&s->bflash_rom, false);
    s->fsaddr = 0;
    s->feaddr = 0;
    s->fcurame = 0;
    s->fpckar = 0;
    s->fstatr = FSTATR_FRDY;
    s->fentryr = 0;
    s->fbcstat = 0;
    s->fpsaddr = 0;
    s->pending_cmd = 0;
    s->prog_words_left = 0;
    s->prog_words_idx = 0;
}

static void faci_realize(DeviceState *dev, Error **errp)
{
    RH850F1LFaciState *s = RH850_F1L_FACI(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    memory_region_init_io(&s->mmio_ctrl, OBJECT(s), &faci_ctrl_ops, s,
                          "rh850-f1l.faci.ctrl", RH850_F1L_FACI_CTRL_SIZE);
    memory_region_init_ram(&s->mmio_fcuram, OBJECT(s),
                           "rh850-f1l.faci.fcuram",
                           RH850_F1L_FACI_FCURAM_SIZE, errp);
    if (*errp) {
        return;
    }
    memory_region_init_io(&s->mmio_cmd, OBJECT(s), &faci_cmd_ops, s,
                          "rh850-f1l.faci.cmd", RH850_F1L_FACI_CMD_SIZE);
    memory_region_init_io(&s->mmio_ecc, OBJECT(s), &faci_ecc_ops, s,
                          "rh850-f1l.faci.ecc", RH850_F1L_FACI_ECC_SIZE);
    memory_region_init_io(&s->mmio_bfl, OBJECT(s), &faci_bfl_ops, s,
                          "rh850-f1l.faci.bfl", RH850_F1L_FACI_BFL_SIZE);
    memory_region_init_ram(&s->bflash_rom, OBJECT(s),
                           "rh850-f1l.faci.bflash",
                           RH850_F1L_BFLASH_SIZE, errp);
    if (*errp) {
        return;
    }
    memory_region_init_ram(&s->prd_rom, OBJECT(s),
                           "rh850-f1l.faci.prd",
                           RH850_F1L_FACI_PRD_SIZE, errp);
    if (*errp) {
        return;
    }
    {
        uint8_t *bf = memory_region_get_ram_ptr(&s->bflash_rom);
        uint8_t *prd = memory_region_get_ram_ptr(&s->prd_rom);
        memset(bf, 0, RH850_F1L_BFLASH_SIZE);
        memset(prd, 0, RH850_F1L_FACI_PRD_SIZE);
        /*
         * R7F7010253 Extra Area parameters read by FDL (0x61cbc / 0x61ce0):
         *   +0x0218: version byte 1 (< 4) -> selects 0xFFC62C00 ECC base
         *   +0x0234: max CPU freq (120 MHz), +0x0238: min CPU freq (4 MHz)
         *   +0x0264: freq divider = 1, +0x0274: FCU clock = 40 MHz
         *   +0x0270: permanent PRDNAME base 0xFFCD0000 (+200 = 32 KiB DataFlash)
         */
        stl_le_p(bf + 0x0218, 0x00000100u);
        stl_le_p(bf + 0x0234, 120000000u);
        stl_le_p(bf + 0x0238, 4000000u);
        stl_le_p(bf + 0x0264, 0x00000001u);
        stl_le_p(bf + 0x0270, RH850_F1L_FACI_PRD_BASE);
        stl_le_p(bf + 0x0274, 40000000u);
        stl_le_p(bf + 0x7ff8, 0x00000010u);
        stl_le_p(bf + 0x7ffc, 0x00000000u);
        stl_le_p(prd + 200, 32u);
    }
    memory_region_set_enabled(&s->bflash_rom, false);

    sysbus_init_mmio(sbd, &s->mmio_ctrl);
    sysbus_init_mmio(sbd, &s->mmio_fcuram);
    sysbus_init_mmio(sbd, &s->mmio_cmd);
    sysbus_init_mmio(sbd, &s->mmio_ecc);
    sysbus_init_mmio(sbd, &s->mmio_bfl);
    sysbus_init_mmio(sbd, &s->bflash_rom);
    sysbus_init_mmio(sbd, &s->prd_rom);
}

static int faci_post_load(void *opaque, int version_id)
{
    RH850F1LFaciState *s = opaque;
    memory_region_set_enabled(&s->bflash_rom, s->bflsel != 0);
    return 0;
}

static const VMStateDescription vmstate_f1l_faci = {
    .name = TYPE_RH850_F1L_FACI,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = faci_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(fastat, RH850F1LFaciState),
        VMSTATE_UINT8(bflsel, RH850F1LFaciState),
        VMSTATE_UINT8(bfl_cfg, RH850F1LFaciState),
        VMSTATE_UINT32(fsaddr, RH850F1LFaciState),
        VMSTATE_UINT32(feaddr, RH850F1LFaciState),
        VMSTATE_UINT16(fcurame, RH850F1LFaciState),
        VMSTATE_UINT16(fpckar, RH850F1LFaciState),
        VMSTATE_UINT32(fstatr, RH850F1LFaciState),
        VMSTATE_UINT16(fentryr, RH850F1LFaciState),
        VMSTATE_UINT32(fbcstat, RH850F1LFaciState),
        VMSTATE_UINT32(fpsaddr, RH850F1LFaciState),
        VMSTATE_UINT8(pending_cmd, RH850F1LFaciState),
        VMSTATE_BOOL(prog_count_set, RH850F1LFaciState),
        VMSTATE_UINT16(prog_words_left, RH850F1LFaciState),
        VMSTATE_UINT16(prog_words_idx, RH850F1LFaciState),
        VMSTATE_UINT16_ARRAY(prog_buf, RH850F1LFaciState, 16),
        VMSTATE_END_OF_LIST()
    }
};

static void faci_finalize(Object *obj)
{
    RH850F1LFaciState *s = RH850_F1L_FACI(obj);

    g_free(s->dflash_path);
}

static void faci_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = faci_realize;
    dc->vmsd = &vmstate_f1l_faci;
    rc->phases.hold = faci_reset_hold;
}

static const TypeInfo rh850_f1l_faci_info = {
    .name = TYPE_RH850_F1L_FACI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(RH850F1LFaciState),
    .instance_finalize = faci_finalize,
    .class_init = faci_class_init,
};

static void rh850_f1l_faci_register_types(void)
{
    type_register_static(&rh850_f1l_faci_info);
}

type_init(rh850_f1l_faci_register_types)
