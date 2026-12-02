/*
 * Renesas RH850/F1L Minimal Board Peripherals (PORT, RSCAN0, RIIC0, ADCA0,
 * TAUD0/TAUB0/TAUJ0, WDTA0)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hw/core/irq.h"
#include "migration/vmstate.h"
#include "hw/rh850/f1l_periph.h"

/* =========================================================================
 * PORT (0xFFC10000, 0x5000 bytes)
 *   Pn   = 0x0000 + 4*n   (output latch)
 *   PSRn = 0x0100 + 4*n   (32-bit masked set/reset: upper16=mask, lower16=val)
 *   PPRn = 0x0200 + 4*n   (pin read)
 *   PMn  = 0x0300 + 4*n   (mode: 1=input, 0=output)
 *   PMCn = 0x0400 + 4*n   (port mode control)
 *   PNOTn= 0x0700 + 4*n   (output invert)
 * ========================================================================= */

static void port_check_srq(RH850F1LPortState *s)
{
    uint16_t p10 = s->regs[0x0028 / 2];
    bool level = (p10 & (1u << 15)) != 0;
    if (level != s->last_srq_level) {
        s->last_srq_level = level;
        qemu_set_irq(s->srq_out, level ? 1 : 0);
    }
}

static void port_check_rev(RH850F1LPortState *s)
{
    /* P9_3 (0xFFC10024 bit 3): active-LOW reverse gear output to i.MX6 gpio44 */
    uint16_t p9 = s->regs[0x0024 / 2];
    bool level = (p9 & (1u << 3)) != 0;
    if (level != s->last_rev_level) {
        s->last_rev_level = level;
        qemu_set_irq(s->rev_out, level ? 1 : 0);
    }
}

static uint16_t port_read_ppr(RH850F1LPortState *s, int group)
{
    uint16_t p = s->regs[(0x0000 + group * 4) / 2];
    uint16_t ppr = s->regs[(0x0200 + group * 4) / 2];
    uint16_t pm = s->regs[(0x0300 + group * 4) / 2];

    /* Output pins reflect Pn; input pins reflect PPRn / external inputs */
    uint16_t val = (p & ~pm) | (ppr & pm);
    if (group >= 0 && group < RH850_F1L_PORT_GROUPS) {
        uint16_t mask = s->input_mask[group];
        val = (val & ~mask) | (s->input_val[group] & mask);
    }
    return val;
}

static uint64_t f1l_port_read(void *opaque, hwaddr addr, unsigned size)
{
    RH850F1LPortState *s = opaque;

    if (addr >= RH850_F1L_PORT_SIZE) {
        return 0;
    }

    /* PPRn read synthesis */
    if (addr >= 0x0200 && addr < 0x0280) {
        int group = (addr - 0x0200) / 4;
        uint16_t v = port_read_ppr(s, group);
        unsigned off = addr & 3;
        if (off >= 2) {
            return 0;
        }
        if (size == 1) {
            return (v >> (off * 8)) & 0xffu;
        }
        return v;
    }

    if (size == 1) {
        uint16_t w = s->regs[addr >> 1];
        return (addr & 1) ? ((w >> 8) & 0xff) : (w & 0xff);
    }
    if (size == 2) {
        return s->regs[addr >> 1];
    }
    if (size == 4 && addr + 2 < RH850_F1L_PORT_SIZE) {
        return (uint32_t)s->regs[addr >> 1] |
               ((uint32_t)s->regs[(addr >> 1) + 1] << 16);
    }
    return 0;
}

static void f1l_port_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    RH850F1LPortState *s = opaque;

    if (addr >= RH850_F1L_PORT_SIZE) {
        return;
    }

    /* PSRn: 32-bit masked write to Pn */
    if (addr >= 0x0100 && addr < 0x0180 && (addr & 3) == 0 && size == 4) {
        int group = (addr - 0x0100) / 4;
        uint16_t mask = (val >> 16) & 0xffff;
        uint16_t bits = val & 0xffff;
        uint16_t *p = &s->regs[(group * 4) / 2];
        *p = (*p & ~mask) | (bits & mask);
        if (group == 9) {
            port_check_rev(s);
        } else if (group == 10) {
            port_check_srq(s);
        }
        return;
    }

    /* PNOTn: toggle bits in Pn */
    if (addr >= 0x0700 && addr < 0x0780 && (addr & 3) == 0) {
        int group = (addr - 0x0700) / 4;
        s->regs[(group * 4) / 2] ^= (uint16_t)val;
        if (group == 9) {
            port_check_rev(s);
        } else if (group == 10) {
            port_check_srq(s);
        }
        return;
    }

    if (size == 1) {
        uint16_t w = s->regs[addr >> 1];
        if (addr & 1) {
            w = (w & 0x00ff) | ((val & 0xff) << 8);
        } else {
            w = (w & 0xff00) | (val & 0xff);
        }
        s->regs[addr >> 1] = w;
    } else if (size == 2) {
        s->regs[addr >> 1] = (uint16_t)val;
    } else if (size == 4 && addr + 2 < RH850_F1L_PORT_SIZE) {
        s->regs[addr >> 1] = (uint16_t)(val & 0xffff);
        s->regs[(addr >> 1) + 1] = (uint16_t)((val >> 16) & 0xffff);
    }

    if (addr >= 0x0024 && addr < 0x0028) {
        port_check_rev(s);
    } else if (addr >= 0x0028 && addr < 0x002c) {
        port_check_srq(s);
    }
}

static const MemoryRegionOps f1l_port_ops = {
    .read = f1l_port_read,
    .write = f1l_port_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

void rh850_f1l_port_set_input(DeviceState *dev, int group, int bit, bool level)
{
    RH850F1LPortState *s = RH850_F1L_PORT(dev);
    uint16_t mask;

    if (group < 0 || group >= RH850_F1L_PORT_GROUPS || bit < 0 || bit >= 16) {
        return;
    }

    mask = (uint16_t)(1u << bit);
    s->input_mask[group] |= mask;
    if (level) {
        s->input_val[group] |= mask;
        s->regs[(0x0200 + group * 4) / 2] |= mask;
    } else {
        s->input_val[group] &= ~mask;
        s->regs[(0x0200 + group * 4) / 2] &= ~mask;
    }

    /* P10_14 rising edge triggers INTP9 (EIINT ch 141) */
    if (group == 10 && bit == 14) {
        bool prev = s->last_cs_level;
        s->last_cs_level = level;
        if (!prev && level) {
            qemu_irq_pulse(s->intp9_irq);
        }
    }
}

static void f1l_port_reset_hold(Object *obj, ResetType type)
{
    RH850F1LPortState *s = RH850_F1L_PORT(obj);
    int i;

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->input_mask, 0, sizeof(s->input_mask));
    memset(s->input_val, 0, sizeof(s->input_val));

    /* All ports default to input (PMn = 0xFFFF) */
    for (i = 0; i < RH850_F1L_PORT_GROUPS; i++) {
        s->regs[(0x0300 + i * 4) / 2] = 0xffff;
    }

    /* P8_0 (KL30 power-good) HIGH, P9_3 (REV) HIGH (forward), P10_15/14 HIGH */
    s->regs[0x0220 / 2] = (1u << 0);
    s->input_mask[8] = (1u << 0);
    s->input_val[8] = (1u << 0);
    s->regs[0x0024 / 2] = (1u << 3);
    s->regs[0x0224 / 2] = (1u << 3);
    s->regs[0x0028 / 2] = (1u << 15);
    s->regs[0x0228 / 2] = (1u << 14) | (1u << 15);
    s->input_mask[10] = (1u << 14);
    s->input_val[10] = (1u << 14);
    s->last_srq_level = true;
    s->last_rev_level = true;
    s->last_cs_level = true;
}

static void f1l_port_realize(DeviceState *dev, Error **errp)
{
    RH850F1LPortState *s = RH850_F1L_PORT(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    memory_region_init_io(&s->mmio, OBJECT(s), &f1l_port_ops, s,
                          TYPE_RH850_F1L_PORT, RH850_F1L_PORT_SIZE);
    sysbus_init_mmio(sbd, &s->mmio);
    sysbus_init_irq(sbd, &s->intp9_irq);
    qdev_init_gpio_out_named(dev, &s->srq_out, "srq", 1);
    qdev_init_gpio_out_named(dev, &s->rev_out, "rev", 1);
}

static const VMStateDescription vmstate_f1l_port = {
    .name = TYPE_RH850_F1L_PORT,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16_ARRAY(regs, RH850F1LPortState, RH850_F1L_PORT_SIZE / 2),
        VMSTATE_UINT16_ARRAY(input_mask, RH850F1LPortState,
                             RH850_F1L_PORT_GROUPS),
        VMSTATE_UINT16_ARRAY(input_val, RH850F1LPortState,
                             RH850_F1L_PORT_GROUPS),
        VMSTATE_BOOL(last_srq_level, RH850F1LPortState),
        VMSTATE_BOOL(last_rev_level, RH850F1LPortState),
        VMSTATE_BOOL(last_cs_level, RH850F1LPortState),
        VMSTATE_END_OF_LIST()
    }
};

static void f1l_port_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = f1l_port_realize;
    dc->vmsd = &vmstate_f1l_port;
    rc->phases.hold = f1l_port_reset_hold;
}

/* =========================================================================
 * RSCAN0 (0xFFD00000, 0x2000 bytes)
 * ========================================================================= */

static void rscan_update_fifo0_status(RH850F1LPeriphState *s)
{
    uint32_t rfsts = s->rscan_regs[0x00d8 / 4];

    rfsts &= ~(0x0000ff01u);
    if (s->rscan_fifo_count == 0) {
        rfsts |= 0x00000001u; /* RFEMP = 1 */
        s->rscan_regs[0x0238 / 4] |= 0x00000001u; /* FESTS bit 0 = empty */
    } else {
        rfsts |= (s->rscan_fifo_count & 0xffu) << 8;
        s->rscan_regs[0x0238 / 4] &= ~0x00000001u;
    }
    s->rscan_regs[0x00d8 / 4] = rfsts;
}

bool rh850_f1l_rscan_inject_frame(DeviceState *dev, uint32_t can_id,
                                  const uint8_t *data, uint8_t dlc)
{
    RH850F1LPeriphState *s = RH850_F1L_PERIPH(dev);
    uint32_t tail;
    uint8_t buf[8] = { 0 };
    RH850F1LCanFrame *f;

    if (s->rscan_fifo_count >= RH850_F1L_RSCAN_FIFO_DEPTH) {
        return false;
    }
    if (dlc > 8) {
        dlc = 8;
    }
    if (data && dlc > 0) {
        memcpy(buf, data, dlc);
    }

    tail = (s->rscan_fifo_head + s->rscan_fifo_count) %
           RH850_F1L_RSCAN_FIFO_DEPTH;
    f = &s->rscan_fifo[tail];
    f->id = can_id & 0x1fffffffu;
    if (can_id > 0x7ffu) {
        f->id |= (1u << 31); /* IDE = extended ID */
    }
    f->ptr = ((uint32_t)dlc << 28);
    f->df0 = (uint32_t)buf[0] | ((uint32_t)buf[1] << 8) |
             ((uint32_t)buf[2] << 16) | ((uint32_t)buf[3] << 24);
    f->df1 = (uint32_t)buf[4] | ((uint32_t)buf[5] << 8) |
             ((uint32_t)buf[6] << 16) | ((uint32_t)buf[7] << 24);

    s->rscan_fifo_count++;
    s->rscan_regs[0x00d8 / 4] |= (1u << 3); /* RFIF = 1 */
    rscan_update_fifo0_status(s);
    qemu_irq_pulse(s->rscan_rxf_irq);
    return true;
}

static uint64_t f1l_rscan_read(void *opaque, hwaddr addr, unsigned size)
{
    RH850F1LPeriphState *s = opaque;
    uint32_t word_off = addr & ~3u;
    uint32_t val;

    if (word_off >= RH850_F1L_RSCAN0_SIZE) {
        return 0;
    }

    /* RX FIFO 0 message buffer at 0x0E00..0x0E0F */
    if (word_off >= 0x0e00 && word_off < 0x0e10) {
        if (s->rscan_fifo_count == 0) {
            val = 0;
        } else {
            const RH850F1LCanFrame *f = &s->rscan_fifo[s->rscan_fifo_head];
            switch (word_off) {
            case 0x0e00: val = f->id;  break;
            case 0x0e04: val = f->ptr; break;
            case 0x0e08: val = f->df0; break;
            case 0x0e0c: val = f->df1; break;
            default:     val = 0;      break;
            }
        }
    } else {
        val = s->rscan_regs[word_off / 4];
    }

    if (size == 1) {
        return (val >> ((addr & 3) * 8)) & 0xffu;
    }
    if (size == 2) {
        return (val >> ((addr & 2) * 8)) & 0xffffu;
    }
    return val;
}

static void f1l_rscan_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned size)
{
    RH850F1LPeriphState *s = opaque;
    uint32_t word_off = addr & ~3u;
    uint32_t cur, merged;

    if (word_off >= RH850_F1L_RSCAN0_SIZE) {
        return;
    }

    cur = s->rscan_regs[word_off / 4];
    if (size == 1) {
        unsigned shift = (addr & 3) * 8;
        merged = (cur & ~(0xffu << shift)) | (((uint32_t)val & 0xffu) << shift);
    } else if (size == 2) {
        unsigned shift = (addr & 2) * 8;
        merged = (cur & ~(0xffffu << shift)) |
                 (((uint32_t)val & 0xffffu) << shift);
    } else {
        merged = (uint32_t)val;
    }
    s->rscan_regs[word_off / 4] = merged;

    /* GCTR (+0x88) -> GSTS (+0x8C): mirror GSLPR (bit 2) and GMDC[1:0] */
    if (word_off == 0x0088) {
        uint32_t gsts = 0;
        if (merged & (1u << 2)) {
            gsts |= (1u << 2); /* GSLPSTS */
        }
        if ((merged & 3u) == 1u) {
            gsts |= (1u << 0); /* GRSTSTS */
        } else if ((merged & 3u) == 2u) {
            gsts |= (1u << 1); /* GHLTSTS */
        }
        /* GRAMINIT (bit 3) is always 0 */
        s->rscan_regs[0x008c / 4] = gsts;
        return;
    }

    /* CmCTR (+0x04 + 0x10*m, m=0..5) -> CmSTS (+0x08 + 0x10*m) */
    if (word_off < 0x0060 && (word_off & 0x0f) == 0x04) {
        uint32_t csts = 0;
        if (merged & (1u << 2)) {
            csts |= (1u << 2); /* CSLPSTS */
        }
        if ((merged & 3u) == 1u) {
            csts |= (1u << 0); /* CRSTSTS */
        } else if ((merged & 3u) == 2u) {
            csts |= (1u << 1); /* CHLTSTS */
        }
        /* Clear COMSTS/RECSTS/TRMSTS/BOSTS so mode transition succeeds */
        s->rscan_regs[(word_off + 4) / 4] = csts;
        return;
    }

    /* RFPCTR0 (+0xF8): writing 0xFF pops RX FIFO 0 */
    if (word_off == 0x00f8 && (merged & 0xffu) == 0xffu) {
        if (s->rscan_fifo_count > 0) {
            s->rscan_fifo_head = (s->rscan_fifo_head + 1) %
                                 RH850_F1L_RSCAN_FIFO_DEPTH;
            s->rscan_fifo_count--;
        }
        rscan_update_fifo0_status(s);
        return;
    }

    /* RFSTS0 (+0xD8): firmware clears RFIF (bit 3) by writing 0 to it */
    if (word_off == 0x00d8) {
        rscan_update_fifo0_status(s);
    }
}

static const MemoryRegionOps f1l_rscan_ops = {
    .read = f1l_rscan_read,
    .write = f1l_rscan_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

/* =========================================================================
 * RIIC0 (0xFFCA0000, 0x100 bytes)
 * Minimal SAF775x I2C master ACK responder
 * ========================================================================= */

#define RIIC_ICCR1  0x00
#define RIIC_ICCR2  0x04
#define RIIC_ICMR3  0x10
#define RIIC_ICIER  0x1c
#define RIIC_ICSR1  0x20
#define RIIC_ICSR2  0x24
#define RIIC_ICDRT  0x3c
#define RIIC_ICDRR  0x40

#define RIIC_ICCR2_ST    (1u << 1)
#define RIIC_ICCR2_RS    (1u << 2)
#define RIIC_ICCR2_SP    (1u << 3)
#define RIIC_ICCR2_BBSY  (1u << 7)

#define RIIC_ICSR2_START (1u << 2)
#define RIIC_ICSR2_STOP  (1u << 3)
#define RIIC_ICSR2_RDRF  (1u << 5)
#define RIIC_ICSR2_TEND  (1u << 6)
#define RIIC_ICSR2_TDRE  (1u << 7)

static void f1l_riic_bh(void *opaque)
{
    RH850F1LPeriphState *s = opaque;
    uint8_t pending = s->riic_pending_irq_mask;
    uint32_t icier = s->riic_regs[RIIC_ICIER / 4];

    s->riic_pending_irq_mask = 0;

    if ((pending & 0x01) && (icier & 0x1f)) {
        qemu_irq_pulse(s->riic_ee_irq);
    }
    if ((pending & 0x02) && (icier & (1u << 5))) {
        qemu_irq_pulse(s->riic_ri_irq);
    }
    if ((pending & 0x04) && (icier & (1u << 7))) {
        qemu_irq_pulse(s->riic_ti_irq);
    }
    if ((pending & 0x08) && (icier & (1u << 6))) {
        qemu_irq_pulse(s->riic_te_irq);
    }
}

static void f1l_riic_schedule_irq(RH850F1LPeriphState *s, uint8_t mask)
{
    s->riic_pending_irq_mask |= mask;
    qemu_bh_schedule(s->riic_bh);
}

static uint64_t f1l_riic_read(void *opaque, hwaddr addr, unsigned size)
{
    RH850F1LPeriphState *s = opaque;
    uint32_t word_off = addr & ~3u;
    uint32_t val;

    if (word_off >= RH850_F1L_RIIC0_SIZE) {
        return 0;
    }

    if (word_off == RIIC_ICDRR) {
        /* Clear RDRF on read; if still in read mode & bus busy, queue next byte */
        s->riic_regs[RIIC_ICSR2 / 4] &= ~RIIC_ICSR2_RDRF;
        if (s->riic_read_mode &&
            (s->riic_regs[RIIC_ICCR2 / 4] & RIIC_ICCR2_BBSY)) {
            s->riic_regs[RIIC_ICSR2 / 4] |= RIIC_ICSR2_RDRF;
            f1l_riic_schedule_irq(s, 0x02); /* RI */
        }
        return 0x00;
    }

    val = s->riic_regs[word_off / 4];
    if (size == 1) {
        return (val >> ((addr & 3) * 8)) & 0xffu;
    }
    if (size == 2) {
        return (val >> ((addr & 2) * 8)) & 0xffffu;
    }
    return val;
}

static void f1l_riic_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    RH850F1LPeriphState *s = opaque;
    uint32_t word_off = addr & ~3u;
    uint32_t v = (uint32_t)val;

    if (word_off >= RH850_F1L_RIIC0_SIZE) {
        return;
    }

    switch (word_off) {
    case RIIC_ICCR1:
        /* Clear IICRST (bit 6) if released; store value */
        s->riic_regs[RIIC_ICCR1 / 4] = v;
        if (v & (1u << 6)) {
            s->riic_regs[RIIC_ICCR2 / 4] &= ~RIIC_ICCR2_BBSY;
            s->riic_regs[RIIC_ICSR2 / 4] = RIIC_ICSR2_TDRE;
            s->riic_awaiting_addr = false;
            s->riic_read_mode = false;
        }
        break;

    case RIIC_ICCR2:
        if (v & (RIIC_ICCR2_ST | RIIC_ICCR2_RS)) {
            s->riic_regs[RIIC_ICCR2 / 4] =
                (v & ~(RIIC_ICCR2_ST | RIIC_ICCR2_RS)) | RIIC_ICCR2_BBSY;
            s->riic_regs[RIIC_ICSR2 / 4] |= RIIC_ICSR2_START | RIIC_ICSR2_TDRE;
            s->riic_awaiting_addr = true;
            s->riic_read_mode = false;
            f1l_riic_schedule_irq(s, 0x04); /* TI */
        } else if (v & RIIC_ICCR2_SP) {
            s->riic_regs[RIIC_ICCR2 / 4] =
                v & ~(RIIC_ICCR2_SP | RIIC_ICCR2_BBSY);
            s->riic_regs[RIIC_ICSR2 / 4] =
                (s->riic_regs[RIIC_ICSR2 / 4] &
                 ~(RIIC_ICSR2_TDRE | RIIC_ICSR2_TEND | RIIC_ICSR2_RDRF)) |
                RIIC_ICSR2_STOP;
            s->riic_awaiting_addr = false;
            s->riic_read_mode = false;
            f1l_riic_schedule_irq(s, 0x01); /* EE (STOP) */
        } else {
            s->riic_regs[RIIC_ICCR2 / 4] = v;
        }
        break;

    case RIIC_ICSR2:
        /* Status bits are clear-on-0 write */
        s->riic_regs[RIIC_ICSR2 / 4] &= v;
        break;

    case RIIC_ICDRT:
        s->riic_regs[RIIC_ICDRT / 4] = v & 0xffu;
        if (s->riic_awaiting_addr) {
            s->riic_awaiting_addr = false;
            if (v & 1u) {
                /* Master Read address -> immediate ACK + RX byte ready */
                s->riic_read_mode = true;
                s->riic_regs[RIIC_ICSR2 / 4] |= RIIC_ICSR2_RDRF;
                f1l_riic_schedule_irq(s, 0x02); /* RI */
                break;
            }
        }
        /* Master Write byte -> immediate ACK + TDRE/TEND */
        s->riic_regs[RIIC_ICSR2 / 4] |= RIIC_ICSR2_TDRE | RIIC_ICSR2_TEND;
        f1l_riic_schedule_irq(s, 0x04 | 0x08); /* TI + TE */
        break;

    default:
        s->riic_regs[word_off / 4] = v;
        break;
    }
}

static const MemoryRegionOps f1l_riic_ops = {
    .read = f1l_riic_read,
    .write = f1l_riic_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

/* =========================================================================
 * ADCA0 (0xFFF20000, 0x500 bytes)
 * ========================================================================= */

static void f1l_adca_populate_results(RH850F1LPeriphState *s)
{
    int i;
    /* 16-bit data registers DR00..DR15 at +0x100..+0x11E (two per 32-bit word) */
    for (i = 0; i < 4; i++) {
        /* Channels 0..7: nominal 12.6V battery reading ((0x08DA * 0x58F2) >> 12 = 12600 mV) */
        s->adca_regs[(0x100 + i * 4) / 4] = 0x08da08dau;
    }
    for (i = 4; i < 8; i++) {
        /* Channels 8..15: nominal mic/aux reading (0x0200) */
        s->adca_regs[(0x100 + i * 4) / 4] = 0x02000200u;
    }
    /* Clear scan group status busy bits (SGSTR @ +0x308) */
    s->adca_regs[0x308 / 4] = 0;
}

static uint64_t f1l_adca_read(void *opaque, hwaddr addr, unsigned size)
{
    RH850F1LPeriphState *s = opaque;
    uint32_t word_off = addr & ~3u;
    uint32_t val;

    if (word_off >= RH850_F1L_ADCA0_SIZE) {
        return 0;
    }
    val = s->adca_regs[word_off / 4];
    if (size == 1) {
        return (val >> ((addr & 3) * 8)) & 0xffu;
    }
    if (size == 2) {
        return (val >> ((addr & 2) * 8)) & 0xffffu;
    }
    return val;
}

static void f1l_adca_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    RH850F1LPeriphState *s = opaque;
    uint32_t word_off = addr & ~3u;
    uint32_t cur;

    if (word_off >= RH850_F1L_ADCA0_SIZE) {
        return;
    }

    cur = s->adca_regs[word_off / 4];
    if (size == 1) {
        unsigned shift = (addr & 3) * 8;
        s->adca_regs[word_off / 4] =
            (cur & ~(0xffu << shift)) | (((uint32_t)val & 0xffu) << shift);
    } else if (size == 2) {
        unsigned shift = (addr & 2) * 8;
        s->adca_regs[word_off / 4] =
            (cur & ~(0xffffu << shift)) | (((uint32_t)val & 0xffffu) << shift);
    } else {
        s->adca_regs[word_off / 4] = (uint32_t)val;
    }

    /* SGSTCR1 (+0x440), SGSTCR2 (+0x480), SGSTCR3 (+0x4C0) triggers */
    if (word_off == 0x440 || word_off == 0x480 || word_off == 0x4c0) {
        f1l_adca_populate_results(s);
    }
}

static const MemoryRegionOps f1l_adca_ops = {
    .read = f1l_adca_read,
    .write = f1l_adca_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

/* =========================================================================
 * Generic writable register banks for TAUD0, TAUB0, TAUJ0, WDTA0
 * ========================================================================= */

static uint64_t f1l_tau16_read(void *opaque, hwaddr addr, unsigned size)
{
    uint16_t *regs = opaque;
    if (addr >= RH850_F1L_TAUD0_SIZE) {
        return 0;
    }
    if (size == 1) {
        uint16_t w = regs[addr >> 1];
        return (addr & 1) ? ((w >> 8) & 0xff) : (w & 0xff);
    }
    if (size == 2) {
        return regs[addr >> 1];
    }
    if (size == 4 && addr + 2 < RH850_F1L_TAUD0_SIZE) {
        return (uint32_t)regs[addr >> 1] | ((uint32_t)regs[(addr >> 1) + 1] << 16);
    }
    return 0;
}

static void f1l_tau16_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned size)
{
    uint16_t *regs = opaque;
    if (addr >= RH850_F1L_TAUD0_SIZE) {
        return;
    }
    if (size == 1) {
        uint16_t w = regs[addr >> 1];
        if (addr & 1) {
            w = (w & 0x00ff) | ((val & 0xff) << 8);
        } else {
            w = (w & 0xff00) | (val & 0xff);
        }
        regs[addr >> 1] = w;
    } else if (size == 2) {
        regs[addr >> 1] = (uint16_t)val;
    } else if (size == 4 && addr + 2 < RH850_F1L_TAUD0_SIZE) {
        regs[addr >> 1] = (uint16_t)(val & 0xffff);
        regs[(addr >> 1) + 1] = (uint16_t)((val >> 16) & 0xffff);
    }
}

static const MemoryRegionOps f1l_tau16_ops = {
    .read = f1l_tau16_read,
    .write = f1l_tau16_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static uint64_t f1l_tauj_read(void *opaque, hwaddr addr, unsigned size)
{
    RH850F1LPeriphState *s = opaque;
    uint32_t word_off = addr & ~3u;
    if (word_off >= RH850_F1L_TAUJ0_SIZE) {
        return 0;
    }
    uint32_t val = s->tauj_regs[word_off / 4];
    if (size == 1) {
        return (val >> ((addr & 3) * 8)) & 0xffu;
    }
    if (size == 2) {
        return (val >> ((addr & 2) * 8)) & 0xffffu;
    }
    return val;
}

static void f1l_tauj_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    RH850F1LPeriphState *s = opaque;
    uint32_t word_off = addr & ~3u;
    uint32_t cur;

    if (word_off >= RH850_F1L_TAUJ0_SIZE) {
        return;
    }
    cur = s->tauj_regs[word_off / 4];
    if (size == 1) {
        unsigned shift = (addr & 3) * 8;
        s->tauj_regs[word_off / 4] =
            (cur & ~(0xffu << shift)) | (((uint32_t)val & 0xffu) << shift);
    } else if (size == 2) {
        unsigned shift = (addr & 2) * 8;
        s->tauj_regs[word_off / 4] =
            (cur & ~(0xffffu << shift)) | (((uint32_t)val & 0xffffu) << shift);
    } else {
        s->tauj_regs[word_off / 4] = (uint32_t)val;
    }
}

static const MemoryRegionOps f1l_tauj_ops = {
    .read = f1l_tauj_read,
    .write = f1l_tauj_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static uint64_t f1l_wdta_read(void *opaque, hwaddr addr, unsigned size)
{
    RH850F1LPeriphState *s = opaque;
    uint32_t word_off = addr & ~3u;
    if (word_off >= RH850_F1L_WDTA0_SIZE) {
        return 0;
    }
    return s->wdta_regs[word_off / 4];
}

static void f1l_wdta_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    RH850F1LPeriphState *s = opaque;
    uint32_t word_off = addr & ~3u;
    uint32_t cur;

    if (word_off >= RH850_F1L_WDTA0_SIZE) {
        return;
    }
    cur = s->wdta_regs[word_off / 4];
    if (size == 1) {
        unsigned shift = (addr & 3) * 8;
        s->wdta_regs[word_off / 4] =
            (cur & ~(0xffu << shift)) | (((uint32_t)val & 0xffu) << shift);
    } else if (size == 2) {
        unsigned shift = (addr & 2) * 8;
        s->wdta_regs[word_off / 4] =
            (cur & ~(0xffffu << shift)) | (((uint32_t)val & 0xffffu) << shift);
    } else {
        s->wdta_regs[word_off / 4] = (uint32_t)val;
    }
}

static const MemoryRegionOps f1l_wdta_ops = {
    .read = f1l_wdta_read,
    .write = f1l_wdta_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

/* =========================================================================
 * RLIN3 (0xFFCF0000, 0x400 bytes, channels at +0x40 stride)
 *   +0x0E LCUC -> +0x11 LMST bit 0 mirrors LCUC bit 0
 * ========================================================================= */

static uint64_t f1l_rlin_read(void *opaque, hwaddr addr, unsigned size)
{
    RH850F1LPeriphState *s = opaque;
    uint32_t val = 0;
    unsigned i;

    for (i = 0; i < size && addr + i < RH850_F1L_RLIN3_SIZE; i++) {
        val |= (uint32_t)s->rlin_regs[addr + i] << (i * 8);
    }
    return val;
}

static void f1l_rlin_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    RH850F1LPeriphState *s = opaque;
    unsigned i;

    for (i = 0; i < size && addr + i < RH850_F1L_RLIN3_SIZE; i++) {
        hwaddr a = addr + i;
        uint8_t b = (uint8_t)((val >> (i * 8)) & 0xffu);
        s->rlin_regs[a] = b;
        if ((a & 0x3fu) == 0x0eu) {
            /* LCUC -> LMST (+0x11) mirrors OM0 (bit 0) */
            hwaddr base = a & ~0x3fu;
            s->rlin_regs[base + 0x11] =
                (s->rlin_regs[base + 0x11] & ~0x01u) | (b & 0x01u);
        }
    }
}

static const MemoryRegionOps f1l_rlin_ops = {
    .read = f1l_rlin_read,
    .write = f1l_rlin_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

static void f1l_periph_reset_hold(Object *obj, ResetType type)
{
    RH850F1LPeriphState *s = RH850_F1L_PERIPH(obj);
    int i;

    memset(s->rscan_regs, 0, sizeof(s->rscan_regs));
    memset(s->rscan_fifo, 0, sizeof(s->rscan_fifo));
    s->rscan_fifo_head = 0;
    s->rscan_fifo_count = 0;

    /* RSCAN0 reset defaults: Stop + Reset mode (0x05), all FIFOs empty */
    s->rscan_regs[0x0088 / 4] = 0x05; /* GCTR */
    s->rscan_regs[0x008c / 4] = 0x05; /* GSTS */
    for (i = 0; i < 6; i++) {
        s->rscan_regs[(0x0004 + i * 0x10) / 4] = 0x05; /* CmCTR */
        s->rscan_regs[(0x0008 + i * 0x10) / 4] = 0x05; /* CmSTS */
    }
    s->rscan_regs[0x0238 / 4] = 0xffffffffu; /* FESTS: all FIFOs empty */
    for (i = 0; i < 8; i++) {
        s->rscan_regs[(0x00d8 + i * 4) / 4] = 0x01; /* RFSTS[i]: RFEMP=1 */
    }

    /* RIIC0 reset defaults */
    memset(s->riic_regs, 0, sizeof(s->riic_regs));
    s->riic_regs[RIIC_ICSR2 / 4] = RIIC_ICSR2_TDRE;
    s->riic_awaiting_addr = false;
    s->riic_read_mode = false;
    s->riic_pending_irq_mask = 0;

    /* ADCA0, TAU, WDTA0 */
    memset(s->adca_regs, 0, sizeof(s->adca_regs));
    f1l_adca_populate_results(s);
    memset(s->taud_regs, 0, sizeof(s->taud_regs));
    memset(s->taub_regs, 0, sizeof(s->taub_regs));
    memset(s->tauj_regs, 0, sizeof(s->tauj_regs));
    memset(s->wdta_regs, 0, sizeof(s->wdta_regs));
    memset(s->rlin_regs, 0, sizeof(s->rlin_regs));
}

static void f1l_periph_realize(DeviceState *dev, Error **errp)
{
    RH850F1LPeriphState *s = RH850_F1L_PERIPH(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    s->riic_bh = qemu_bh_new(f1l_riic_bh, s);

    memory_region_init_io(&s->rscan_mmio, OBJECT(s), &f1l_rscan_ops, s,
                          "rh850-f1l.rscan0", RH850_F1L_RSCAN0_SIZE);
    memory_region_init_io(&s->riic_mmio, OBJECT(s), &f1l_riic_ops, s,
                          "rh850-f1l.riic0", RH850_F1L_RIIC0_SIZE);
    memory_region_init_io(&s->adca_mmio, OBJECT(s), &f1l_adca_ops, s,
                          "rh850-f1l.adca0", RH850_F1L_ADCA0_SIZE);
    memory_region_init_io(&s->taud_mmio, OBJECT(s), &f1l_tau16_ops,
                          s->taud_regs, "rh850-f1l.taud0",
                          RH850_F1L_TAUD0_SIZE);
    memory_region_init_io(&s->taub_mmio, OBJECT(s), &f1l_tau16_ops,
                          s->taub_regs, "rh850-f1l.taub0",
                          RH850_F1L_TAUB0_SIZE);
    memory_region_init_io(&s->tauj_mmio, OBJECT(s), &f1l_tauj_ops, s,
                          "rh850-f1l.tauj0", RH850_F1L_TAUJ0_SIZE);
    memory_region_init_io(&s->wdta_mmio, OBJECT(s), &f1l_wdta_ops, s,
                          "rh850-f1l.wdta0", RH850_F1L_WDTA0_SIZE);
    memory_region_init_io(&s->rlin_mmio, OBJECT(s), &f1l_rlin_ops, s,
                          "rh850-f1l.rlin3", RH850_F1L_RLIN3_SIZE);

    sysbus_init_mmio(sbd, &s->rscan_mmio); /* 0 */
    sysbus_init_mmio(sbd, &s->riic_mmio);  /* 1 */
    sysbus_init_mmio(sbd, &s->adca_mmio);  /* 2 */
    sysbus_init_mmio(sbd, &s->taud_mmio);  /* 3 */
    sysbus_init_mmio(sbd, &s->taub_mmio);  /* 4 */
    sysbus_init_mmio(sbd, &s->tauj_mmio);  /* 5 */
    sysbus_init_mmio(sbd, &s->wdta_mmio);  /* 6 */
    sysbus_init_mmio(sbd, &s->rlin_mmio);  /* 7 */

    sysbus_init_irq(sbd, &s->rscan_rxf_irq); /* 0 -> ch 15 */
    sysbus_init_irq(sbd, &s->riic_ee_irq);   /* 1 -> ch 68 */
    sysbus_init_irq(sbd, &s->riic_ri_irq);   /* 2 -> ch 69 */
    sysbus_init_irq(sbd, &s->riic_ti_irq);   /* 3 -> ch 70 */
    sysbus_init_irq(sbd, &s->riic_te_irq);   /* 4 -> ch 71 */
}

static int f1l_periph_post_load(void *opaque, int version_id)
{
    RH850F1LPeriphState *s = opaque;

    s->rscan_fifo_head %= RH850_F1L_RSCAN_FIFO_DEPTH;
    if (s->rscan_fifo_count > RH850_F1L_RSCAN_FIFO_DEPTH) {
        s->rscan_fifo_count = RH850_F1L_RSCAN_FIFO_DEPTH;
    }
    if (s->riic_pending_irq_mask != 0 && s->riic_bh) {
        qemu_bh_schedule(s->riic_bh);
    }
    return 0;
}

static const VMStateDescription vmstate_f1l_can_frame = {
    .name = TYPE_RH850_F1L_PERIPH "/can-frame",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(id, RH850F1LCanFrame),
        VMSTATE_UINT32(ptr, RH850F1LCanFrame),
        VMSTATE_UINT32(df0, RH850F1LCanFrame),
        VMSTATE_UINT32(df1, RH850F1LCanFrame),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_f1l_periph = {
    .name = TYPE_RH850_F1L_PERIPH,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = f1l_periph_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(rscan_regs, RH850F1LPeriphState,
                             RH850_F1L_RSCAN0_SIZE / 4),
        VMSTATE_STRUCT_ARRAY(rscan_fifo, RH850F1LPeriphState,
                             RH850_F1L_RSCAN_FIFO_DEPTH, 1,
                             vmstate_f1l_can_frame, RH850F1LCanFrame),
        VMSTATE_UINT32(rscan_fifo_head, RH850F1LPeriphState),
        VMSTATE_UINT32(rscan_fifo_count, RH850F1LPeriphState),
        VMSTATE_UINT32_ARRAY(riic_regs, RH850F1LPeriphState,
                             RH850_F1L_RIIC0_SIZE / 4),
        VMSTATE_BOOL(riic_awaiting_addr, RH850F1LPeriphState),
        VMSTATE_BOOL(riic_read_mode, RH850F1LPeriphState),
        VMSTATE_UINT8(riic_pending_irq_mask, RH850F1LPeriphState),
        VMSTATE_UINT32_ARRAY(adca_regs, RH850F1LPeriphState,
                             RH850_F1L_ADCA0_SIZE / 4),
        VMSTATE_UINT16_ARRAY(taud_regs, RH850F1LPeriphState,
                             RH850_F1L_TAUD0_SIZE / 2),
        VMSTATE_UINT16_ARRAY(taub_regs, RH850F1LPeriphState,
                             RH850_F1L_TAUB0_SIZE / 2),
        VMSTATE_UINT32_ARRAY(tauj_regs, RH850F1LPeriphState,
                             RH850_F1L_TAUJ0_SIZE / 4),
        VMSTATE_UINT32_ARRAY(wdta_regs, RH850F1LPeriphState,
                             RH850_F1L_WDTA0_SIZE / 4),
        VMSTATE_UINT8_ARRAY(rlin_regs, RH850F1LPeriphState,
                            RH850_F1L_RLIN3_SIZE),
        VMSTATE_END_OF_LIST()
    }
};

static void f1l_periph_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = f1l_periph_realize;
    dc->vmsd = &vmstate_f1l_periph;
    rc->phases.hold = f1l_periph_reset_hold;
}

static const TypeInfo f1l_periph_types[] = {
    {
        .name          = TYPE_RH850_F1L_PORT,
        .parent        = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(RH850F1LPortState),
        .class_init    = f1l_port_class_init,
    },
    {
        .name          = TYPE_RH850_F1L_PERIPH,
        .parent        = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(RH850F1LPeriphState),
        .class_init    = f1l_periph_class_init,
    },
};

DEFINE_TYPES(f1l_periph_types)
