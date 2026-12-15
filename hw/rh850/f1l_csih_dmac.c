/*
 * Renesas RH850/F1L CSIH3 SPI Slave + DMAC + VipBridgeMsg Socket Bridge
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "migration/vmstate.h"
#include "hw/rh850/f1l_csih_dmac.h"
#include "hw/rh850/f1l_periph.h"
#include "system/address-spaces.h"

#define DTFR_CSIH3_TX   0x8029u
#define DTFR_CSIH3_RX   0x802au

/* =========================================================================
 * Bridge Wire Protocol Helpers
 * ========================================================================= */

static void bridge_send(RH850F1LCsihDmacState *s, uint8_t type, uint8_t flags,
                        const uint8_t *payload, uint16_t len)
{
    uint8_t frame[sizeof(VipBridgeHdr) + VIP_BRIDGE_MAX_PAYLOAD];
    VipBridgeHdr hdr;

    if (!qemu_chr_fe_backend_open(&s->chr) ||
        len > VIP_BRIDGE_MAX_PAYLOAD) {
        return;
    }

    hdr.magic = cpu_to_le32(VIP_BRIDGE_MAGIC);
    hdr.type = type;
    hdr.flags = flags;
    hdr.len = cpu_to_le16(len);

    memcpy(frame, &hdr, sizeof(hdr));
    if (len > 0 && payload) {
        memcpy(frame + sizeof(hdr), payload, len);
    }
    qemu_chr_fe_write_all(&s->chr, frame, sizeof(hdr) + len);
}

static RH850F1LDmacCh *dmac_find_active(RH850F1LCsihDmacState *s, uint16_t dtfr)
{
    int i;
    for (i = 0; i < RH850_F1L_DMAC_NUM_CH; i++) {
        RH850F1LDmacCh *c = &s->ch[i];
        if ((c->dtfr & 0x80ffu) == dtfr && (c->dcen & 1u) && c->dtc > 0) {
            return c;
        }
    }
    return NULL;
}

static void bridge_handle_spi_req(RH850F1LCsihDmacState *s, uint8_t flags,
                                  const uint8_t *mosi, uint16_t len)
{
    uint8_t miso[VIP_BRIDGE_MAX_PAYLOAD];
    RH850F1LDmacCh *tx_ch = dmac_find_active(s, DTFR_CSIH3_TX);
    RH850F1LDmacCh *rx_ch = dmac_find_active(s, DTFR_CSIH3_RX);
    uint16_t burst_len = len;
    uint16_t i;

    if ((flags & VIP_BRIDGE_FLAG_AUTO_LEN) && s->tx_byte0_valid) {
        uint8_t b1 = 0;
        if (tx_ch && (tx_ch->dcen & 1u) && tx_ch->dtc > 0) {
            address_space_read(&address_space_memory, tx_ch->dsa,
                               MEMTXATTRS_UNSPECIFIED, &b1, 1);
        }
        uint16_t vip_len = ((uint16_t)(s->tx_byte0 & 0x0fu) << 8) | b1;
        if (vip_len >= 2 && vip_len <= VIP_BRIDGE_MAX_PAYLOAD &&
            vip_len > burst_len) {
            burst_len = vip_len;
        }
    }
    if (burst_len > VIP_BRIDGE_MAX_PAYLOAD) {
        burst_len = VIP_BRIDGE_MAX_PAYLOAD;
    }

    /* Assert SPI CS LOW (P10_14 = 0) */
    if (s->port) {
        rh850_f1l_port_set_input(s->port, 10, 14, false);
    }

    for (i = 0; i < burst_len; i++) {
        uint8_t in_b = (i < len) ? mosi[i] : 0x00;
        uint8_t out_b = 0x00;

        /* MISO byte: byte 0 comes from primed CSIH3TX0H, rest from DMAC TX */
        if (i == 0 && s->tx_byte0_valid) {
            out_b = s->tx_byte0;
            s->tx_byte0_valid = false;
        } else if (tx_ch && (tx_ch->dcen & 1u) && tx_ch->dtc > 0) {
            address_space_read(&address_space_memory, tx_ch->dsa,
                               MEMTXATTRS_UNSPECIFIED, &out_b, 1);
            tx_ch->dsa++;
            tx_ch->dtc--;
            if (tx_ch->dtc == 0) {
                tx_ch->dcen = (tx_ch->dcen & ~1u) | 0x80u;
            }
        }
        miso[i] = out_b;

        /* MOSI byte: store in CSIH3RX0H and drain via DMAC RX */
        s->rx0h = in_b;
        if (rx_ch && (rx_ch->dcen & 1u) && rx_ch->dtc > 0) {
            address_space_write(&address_space_memory, rx_ch->dda,
                                MEMTXATTRS_UNSPECIFIED, &in_b, 1);
            rx_ch->dda++;
            rx_ch->dtc--;
            if (rx_ch->dtc == 0) {
                rx_ch->dcen = (rx_ch->dcen & ~1u) | 0x80u;
            }
        }
    }

    /* Deassert SPI CS HIGH (P10_14 = 1 -> rising edge fires INTP9 ch 141) */
    if (s->port) {
        rh850_f1l_port_set_input(s->port, 10, 14, true);
    }

    bridge_send(s, VIP_BRIDGE_SPI_RESP, 0, miso, burst_len);
}

static void bridge_drain_can(void *opaque)
{
    RH850F1LCsihDmacState *s = opaque;
    const uint8_t *p = s->pending_can[s->pending_head];

    /* Serialize bursts like a CAN bus. Leave the head queued on FIFO full. */
    if (rh850_f1l_rscan_inject_frame(s->periph, ldl_le_p(p), p + 5, p[4])) {
        s->pending_head = (s->pending_head + 1) % ARRAY_SIZE(s->pending_can);
        s->pending_count--;
    }
    if (s->pending_count) {
        timer_mod(&s->can_retry, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 1);
    }
}

static void bridge_handle_can_rx(RH850F1LCsihDmacState *s,
                                 const uint8_t *payload, uint16_t len)
{
    unsigned tail;

    if (!s->periph || len < 5 || payload[4] > 8 || len < 5 + payload[4]) {
        return;
    }
    if (s->pending_count == ARRAY_SIZE(s->pending_can)) {
        warn_report("RH850 CAN backlog full, dropping ID 0x%x", ldl_le_p(payload));
        return;
    }
    tail = (s->pending_head + s->pending_count) % ARRAY_SIZE(s->pending_can);
    memcpy(s->pending_can[tail], payload, 5 + payload[4]);
    if (++s->pending_count == 1) {
        timer_mod(&s->can_retry, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 1);
    }
}

static void bridge_handle_adc_set(RH850F1LCsihDmacState *s,
                                  const uint8_t *payload, uint16_t len)
{
    uint8_t ch;
    uint16_t counts;

    if (!s->periph || len < 3) {
        return;
    }
    ch = payload[0];
    counts = lduw_le_p(payload + 1);
    rh850_f1l_adca_set_channel(s->periph, ch, counts);
}

static void bridge_handle_gpio_in(RH850F1LCsihDmacState *s,
                                  const uint8_t *payload, uint16_t len)
{
    if (!s->port || len < 3) {
        return;
    }
    rh850_f1l_port_set_input(s->port, payload[0], payload[1], payload[2] != 0);
}

static void bridge_handle_vol_step(RH850F1LCsihDmacState *s,
                                   const uint8_t *payload, uint16_t len)
{
    if (!s->port || len < 1) {
        return;
    }
    rh850_f1l_port_queue_vol_steps(s->port, (int8_t)payload[0]);
}

static void bridge_handle_tuner_set(RH850F1LCsihDmacState *s,
                                    const uint8_t *payload, uint16_t len)
{
    uint16_t freq;

    if (!s->periph || len < 12) {
        return;
    }
    freq = lduw_le_p(payload);
    rh850_f1l_tuner_set(s->periph, freq, payload[2], payload[3], payload + 4);
}

static void bridge_handle_uart_rx(RH850F1LCsihDmacState *s,
                                  const uint8_t *payload, uint16_t len)
{
    if (!s->periph || len < 2) {
        return;
    }
    rh850_f1l_rlin_inject_rx(s->periph, payload[0], payload + 1,
                             (size_t)(len - 1));
}

static int bridge_chr_can_read(void *opaque)
{
    RH850F1LCsihDmacState *s = opaque;
    return (int)(sizeof(s->rx_buf) - s->rx_len);
}

static void bridge_chr_read(void *opaque, const uint8_t *buf, int size)
{
    RH850F1LCsihDmacState *s = opaque;
    size_t off = 0;

    if (size <= 0) {
        return;
    }

    while (off < (size_t)size) {
        size_t space = sizeof(s->rx_buf) - s->rx_len;
        size_t copy_len = MIN((size_t)size - off, space);
        memcpy(s->rx_buf + s->rx_len, buf + off, copy_len);
        s->rx_len += copy_len;
        off += copy_len;

        while (s->rx_len >= sizeof(VipBridgeHdr)) {
            uint32_t magic = ldl_le_p(s->rx_buf);
            uint8_t mtype = s->rx_buf[4];
            uint8_t flags = s->rx_buf[5];
            uint16_t plen = lduw_le_p(s->rx_buf + 6);
            size_t frame_len;

            if (magic != VIP_BRIDGE_MAGIC || plen > VIP_BRIDGE_MAX_PAYLOAD) {
                qemu_log_mask(LOG_GUEST_ERROR,
                              "rh850-f1l-csih-dmac: invalid bridge header "
                              "(magic=0x%08x len=%u), resetting stream\n",
                              magic, plen);
                s->rx_len = 0;
                break;
            }

            frame_len = sizeof(VipBridgeHdr) + plen;
            if (s->rx_len < frame_len) {
                break;
            }

            const uint8_t *payload = s->rx_buf + sizeof(VipBridgeHdr);
            switch (mtype) {
            case VIP_BRIDGE_SPI_REQ:
                bridge_handle_spi_req(s, flags, payload, plen);
                break;
            case VIP_BRIDGE_CAN_RX:
                bridge_handle_can_rx(s, payload, plen);
                break;
            case VIP_BRIDGE_ADC_SET:
                bridge_handle_adc_set(s, payload, plen);
                break;
            case VIP_BRIDGE_GPIO_IN:
                bridge_handle_gpio_in(s, payload, plen);
                break;
            case VIP_BRIDGE_VOL_STEP:
                bridge_handle_vol_step(s, payload, plen);
                break;
            case VIP_BRIDGE_TUNER_SET:
                bridge_handle_tuner_set(s, payload, plen);
                break;
            case VIP_BRIDGE_UART_RX:
                bridge_handle_uart_rx(s, payload, plen);
                break;
            default:
                break;
            }

            if (s->rx_len > frame_len) {
                memmove(s->rx_buf, s->rx_buf + frame_len, s->rx_len - frame_len);
            }
            s->rx_len -= frame_len;
        }
    }
}

static void bridge_chr_event(void *opaque, QEMUChrEvent event)
{
    RH850F1LCsihDmacState *s = opaque;

    if (event == CHR_EVENT_OPENED || event == CHR_EVENT_CLOSED) {
        timer_del(&s->can_retry);
        s->pending_count = 0;
    }
    if (event == CHR_EVENT_OPENED) {
        uint8_t srq_lvl = s->last_srq_level ? 1 : 0;
        uint8_t rev_lvl = s->last_rev_level ? 1 : 0;
        s->rx_len = 0;
        bridge_send(s, VIP_BRIDGE_GPIO_SRQ, 0, &srq_lvl, 1);
        bridge_send(s, VIP_BRIDGE_GPIO_REV, 0, &rev_lvl, 1);
    } else if (event == CHR_EVENT_CLOSED) {
        s->rx_len = 0;
    }
}

static void srq_irq_handler(void *opaque, int n, int level)
{
    RH850F1LCsihDmacState *s = opaque;
    uint8_t lvl = level ? 1 : 0;

    s->last_srq_level = (level != 0);
    bridge_send(s, VIP_BRIDGE_GPIO_SRQ, 0, &lvl, 1);
}

static void rev_irq_handler(void *opaque, int n, int level)
{
    RH850F1LCsihDmacState *s = opaque;
    uint8_t lvl = level ? 1 : 0;

    s->last_rev_level = (level != 0);
    bridge_send(s, VIP_BRIDGE_GPIO_REV, 0, &lvl, 1);
}

void rh850_f1l_csih_send_can_tx(DeviceState *dev, uint32_t can_id,
                                const uint8_t *data, uint8_t dlc)
{
    RH850F1LCsihDmacState *s = RH850_F1L_CSIH_DMAC(dev);
    uint8_t pkt[5 + 8];

    if (dlc > 8) {
        dlc = 8;
    }
    stl_le_p(pkt, can_id & 0x1fffffffu);
    pkt[4] = dlc;
    if (dlc > 0 && data) {
        memcpy(pkt + 5, data, dlc);
    }
    bridge_send(s, VIP_BRIDGE_CAN_TX, 0, pkt, (uint16_t)(5 + dlc));
}

/* =========================================================================
 * CSIH3 MMIO (CTL @ 0xFFD86000, DATA @ 0xFFD87000)
 * ========================================================================= */

static uint64_t csih_ctl_read(void *opaque, hwaddr addr, unsigned size)
{
    RH850F1LCsihDmacState *s = opaque;
    uint32_t word_off = addr & ~3u;
    uint32_t val;

    if (word_off >= RH850_F1L_CSIH3_CTL_SIZE) {
        return 0;
    }
    val = s->csih_ctl_regs[word_off / 4];
    if (size == 1) {
        return (val >> ((addr & 3) * 8)) & 0xffu;
    }
    if (size == 2) {
        return (val >> ((addr & 2) * 8)) & 0xffffu;
    }
    return val;
}

static void csih_ctl_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    RH850F1LCsihDmacState *s = opaque;
    uint32_t word_off = addr & ~3u;
    uint32_t cur;

    if (word_off >= RH850_F1L_CSIH3_CTL_SIZE) {
        return;
    }
    cur = s->csih_ctl_regs[word_off / 4];
    if (size == 1) {
        unsigned shift = (addr & 3) * 8;
        s->csih_ctl_regs[word_off / 4] =
            (cur & ~(0xffu << shift)) | (((uint32_t)val & 0xffu) << shift);
    } else if (size == 2) {
        unsigned shift = (addr & 2) * 8;
        s->csih_ctl_regs[word_off / 4] =
            (cur & ~(0xffffu << shift)) | (((uint32_t)val & 0xffffu) << shift);
    } else {
        s->csih_ctl_regs[word_off / 4] = (uint32_t)val;
    }
}

static const MemoryRegionOps csih_ctl_ops = {
    .read = csih_ctl_read,
    .write = csih_ctl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static uint64_t csih_data_read(void *opaque, hwaddr addr, unsigned size)
{
    RH850F1LCsihDmacState *s = opaque;
    uint32_t word_off = addr & ~3u;
    uint32_t val;

    if (word_off >= RH850_F1L_CSIH3_DATA_SIZE) {
        return 0;
    }
    if (addr == 0x14) { /* CSIH3RX0H */
        return s->rx0h;
    }
    val = s->csih_data_regs[word_off / 4];
    if (size == 1) {
        return (val >> ((addr & 3) * 8)) & 0xffu;
    }
    if (size == 2) {
        return (val >> ((addr & 2) * 8)) & 0xffffu;
    }
    return val;
}

static void csih_data_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned size)
{
    RH850F1LCsihDmacState *s = opaque;
    uint32_t word_off = addr & ~3u;
    uint32_t cur;

    if (word_off >= RH850_F1L_CSIH3_DATA_SIZE) {
        return;
    }
    if (addr == 0x0c) { /* CSIH3TX0H byte-0 prime */
        s->tx_byte0 = (uint8_t)(val & 0xffu);
        s->tx_byte0_valid = true;
    }
    cur = s->csih_data_regs[word_off / 4];
    if (size == 1) {
        unsigned shift = (addr & 3) * 8;
        s->csih_data_regs[word_off / 4] =
            (cur & ~(0xffu << shift)) | (((uint32_t)val & 0xffu) << shift);
    } else if (size == 2) {
        unsigned shift = (addr & 2) * 8;
        s->csih_data_regs[word_off / 4] =
            (cur & ~(0xffffu << shift)) | (((uint32_t)val & 0xffffu) << shift);
    } else {
        s->csih_data_regs[word_off / 4] = (uint32_t)val;
    }
}

static const MemoryRegionOps csih_data_ops = {
    .read = csih_data_read,
    .write = csih_data_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

/* =========================================================================
 * DMAC MMIO (CH @ 0xFFFF8300, DTFR/DMACTL @ 0xFFFF8B00)
 * ========================================================================= */

static uint64_t dmac_read(void *opaque, hwaddr addr, unsigned size)
{
    RH850F1LCsihDmacState *s = opaque;

    if (addr == 0x04) {
        return s->dmor;
    }
    if (addr >= RH850_F1L_DMAC_CH0_OFF) {
        hwaddr rel = addr - RH850_F1L_DMAC_CH0_OFF;
        unsigned ch_idx = rel / RH850_F1L_DMAC_CH_STRIDE;
        hwaddr ch_off = rel % RH850_F1L_DMAC_CH_STRIDE;
        if (ch_idx < RH850_F1L_DMAC_NUM_CH) {
            RH850F1LDmacCh *c = &s->ch[ch_idx];
            switch (ch_off) {
            case 0x00: return c->dsa;
            case 0x10: return c->dda;
            case 0x1e: return c->dtc;
            case 0x24: return c->dtct;
            case 0x26: return c->dcen;
            default:   return 0;
            }
        }
    }
    return 0;
}

static void dmac_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RH850F1LCsihDmacState *s = opaque;

    if (addr == 0x04) {
        s->dmor = (uint32_t)val;
        return;
    }
    if (addr >= RH850_F1L_DMAC_CH0_OFF) {
        hwaddr rel = addr - RH850_F1L_DMAC_CH0_OFF;
        unsigned ch_idx = rel / RH850_F1L_DMAC_CH_STRIDE;
        hwaddr ch_off = rel % RH850_F1L_DMAC_CH_STRIDE;
        if (ch_idx < RH850_F1L_DMAC_NUM_CH) {
            RH850F1LDmacCh *c = &s->ch[ch_idx];
            switch (ch_off) {
            case 0x00: c->dsa = (uint32_t)val; break;
            case 0x10: c->dda = (uint32_t)val; break;
            case 0x1e: c->dtc = (uint16_t)val; break;
            case 0x24: c->dtct = (uint16_t)val; break;
            case 0x26: c->dcen = (uint8_t)val; break;
            default: break;
            }
        }
    }
}

static const MemoryRegionOps dmac_ops = {
    .read = dmac_read,
    .write = dmac_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static uint64_t dtfr_read(void *opaque, hwaddr addr, unsigned size)
{
    RH850F1LCsihDmacState *s = opaque;

    if (addr == 0x40) {
        return s->dmactl;
    }
    if (addr < RH850_F1L_DMAC_NUM_CH * 2) {
        return s->ch[addr / 2].dtfr;
    }
    return 0;
}

static void dtfr_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RH850F1LCsihDmacState *s = opaque;

    if (addr == 0x40) {
        s->dmactl = (uint32_t)val;
        return;
    }
    if (addr < RH850_F1L_DMAC_NUM_CH * 2) {
        s->ch[addr / 2].dtfr = (uint16_t)val;
    }
}

static const MemoryRegionOps dtfr_ops = {
    .read = dtfr_read,
    .write = dtfr_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

void rh850_f1l_csih_dmac_set_targets(DeviceState *dev, DeviceState *port,
                                     DeviceState *periph)
{
    RH850F1LCsihDmacState *s = RH850_F1L_CSIH_DMAC(dev);
    s->port = port;
    s->periph = periph;
}

static void f1l_csih_dmac_reset_hold(Object *obj, ResetType type)
{
    RH850F1LCsihDmacState *s = RH850_F1L_CSIH_DMAC(obj);

    memset(s->csih_ctl_regs, 0, sizeof(s->csih_ctl_regs));
    memset(s->csih_data_regs, 0, sizeof(s->csih_data_regs));
    s->tx_byte0 = 0;
    s->tx_byte0_valid = false;
    s->rx0h = 0;
    s->dmor = 0;
    s->dmactl = 0;
    memset(s->ch, 0, sizeof(s->ch));
    s->rx_len = 0;
    timer_del(&s->can_retry);
    s->pending_count = 0;
    s->last_srq_level = true;
    s->last_rev_level = true;
}

static void f1l_csih_dmac_realize(DeviceState *dev, Error **errp)
{
    RH850F1LCsihDmacState *s = RH850_F1L_CSIH_DMAC(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    memory_region_init_io(&s->csih_ctl_mmio, OBJECT(s), &csih_ctl_ops, s,
                          "rh850-f1l.csih3.ctl", RH850_F1L_CSIH3_CTL_SIZE);
    memory_region_init_io(&s->csih_data_mmio, OBJECT(s), &csih_data_ops, s,
                          "rh850-f1l.csih3.data", RH850_F1L_CSIH3_DATA_SIZE);
    memory_region_init_io(&s->dmac_mmio, OBJECT(s), &dmac_ops, s,
                          "rh850-f1l.dmac", RH850_F1L_DMAC_SIZE);
    memory_region_init_io(&s->dtfr_mmio, OBJECT(s), &dtfr_ops, s,
                          "rh850-f1l.dmac.dtfr", RH850_F1L_DMAC_DTFR_SIZE);

    sysbus_init_mmio(sbd, &s->csih_ctl_mmio);  /* 0 */
    sysbus_init_mmio(sbd, &s->csih_data_mmio); /* 1 */
    sysbus_init_mmio(sbd, &s->dmac_mmio);      /* 2 */
    sysbus_init_mmio(sbd, &s->dtfr_mmio);      /* 3 */

    qdev_init_gpio_in_named(dev, srq_irq_handler, "srq", 1);
    qdev_init_gpio_in_named(dev, rev_irq_handler, "rev", 1);

    timer_init_ms(&s->can_retry, QEMU_CLOCK_VIRTUAL, bridge_drain_can, s);
    qemu_chr_fe_set_handlers(&s->chr, bridge_chr_can_read, bridge_chr_read,
                             bridge_chr_event, NULL, s, NULL, true);
}

static int f1l_csih_dmac_post_load(void *opaque, int version_id)
{
    RH850F1LCsihDmacState *s = opaque;
    s->rx_len = 0;
    timer_del(&s->can_retry);
    s->pending_count = 0;
    return 0;
}

static const VMStateDescription vmstate_f1l_dmac_ch = {
    .name = TYPE_RH850_F1L_CSIH_DMAC "/dmac-ch",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(dsa, RH850F1LDmacCh),
        VMSTATE_UINT32(dda, RH850F1LDmacCh),
        VMSTATE_UINT16(dtc, RH850F1LDmacCh),
        VMSTATE_UINT16(dtct, RH850F1LDmacCh),
        VMSTATE_UINT8(dcen, RH850F1LDmacCh),
        VMSTATE_UINT16(dtfr, RH850F1LDmacCh),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_f1l_csih_dmac = {
    .name = TYPE_RH850_F1L_CSIH_DMAC,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = f1l_csih_dmac_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(csih_ctl_regs, RH850F1LCsihDmacState,
                             RH850_F1L_CSIH3_CTL_SIZE / 4),
        VMSTATE_UINT32_ARRAY(csih_data_regs, RH850F1LCsihDmacState,
                             RH850_F1L_CSIH3_DATA_SIZE / 4),
        VMSTATE_UINT8(tx_byte0, RH850F1LCsihDmacState),
        VMSTATE_BOOL(tx_byte0_valid, RH850F1LCsihDmacState),
        VMSTATE_UINT8(rx0h, RH850F1LCsihDmacState),
        VMSTATE_UINT32(dmor, RH850F1LCsihDmacState),
        VMSTATE_UINT32(dmactl, RH850F1LCsihDmacState),
        VMSTATE_STRUCT_ARRAY(ch, RH850F1LCsihDmacState, RH850_F1L_DMAC_NUM_CH,
                             1, vmstate_f1l_dmac_ch, RH850F1LDmacCh),
        VMSTATE_BOOL(last_srq_level, RH850F1LCsihDmacState),
        VMSTATE_BOOL(last_rev_level, RH850F1LCsihDmacState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property f1l_csih_dmac_properties[] = {
    DEFINE_PROP_CHR("chardev", RH850F1LCsihDmacState, chr),
};

static void f1l_csih_dmac_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    ResettableClass *rc = RESETTABLE_CLASS(oc);

    dc->realize = f1l_csih_dmac_realize;
    dc->vmsd = &vmstate_f1l_csih_dmac;
    device_class_set_props(dc, f1l_csih_dmac_properties);
    rc->phases.hold = f1l_csih_dmac_reset_hold;
}

static const TypeInfo f1l_csih_dmac_types[] = {
    {
        .name          = TYPE_RH850_F1L_CSIH_DMAC,
        .parent        = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(RH850F1LCsihDmacState),
        .class_init    = f1l_csih_dmac_class_init,
    },
};

DEFINE_TYPES(f1l_csih_dmac_types)
