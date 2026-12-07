/*
 * Freescale i.MX6 Smart Direct Memory Access (SDMA) controller
 *
 * Implements host MMIO interface, Channel 0 context loading (C0_SETDM /
 * C0_SETPM), and peripheral UART RX/TX scatter-gather DMA for Linux 3.0.35
 * imx-sdma / imx_uart so /dev/ttymxc4 (ALPS BT) operates in hardware DMA mode.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#include "qemu/osdep.h"
#include "hw/arm/fsl-imx6.h"
#include "hw/char/imx_serial.h"
#include "hw/core/irq.h"
#include "hw/dma/imx_sdma.h"
#include "migration/vmstate.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "system/address-spaces.h"

/* Host MMIO register offsets (version 2 layout for i.MX6Q) */
#define SDMA_H_C0PTR          0x000
#define SDMA_H_INTR           0x004
#define SDMA_H_STATSTOP       0x008
#define SDMA_H_START          0x00c
#define SDMA_H_EVTOVR         0x010
#define SDMA_H_DSPOVR         0x014
#define SDMA_H_HOSTOVR        0x018
#define SDMA_H_EVTPEND        0x01c
#define SDMA_H_RESET          0x024
#define SDMA_H_INTRMASK       0x028
#define SDMA_H_PSW            0x02c
#define SDMA_H_EVTERR         0x034
#define SDMA_H_CONFIG         0x038
#define SDMA_CHN0ADDR         0x05c
#define SDMA_CHNPRI_BASE      0x100
#define SDMA_CHNPRI_END       (SDMA_CHNPRI_BASE + 4 * IMX_SDMA_NUM_CHANNELS)
#define SDMA_CHNENBL_V2_BASE  0x200
#define SDMA_CHNENBL_V2_END   (SDMA_CHNENBL_V2_BASE + 4 * IMX_SDMA_NUM_EVENTS)

/* Buffer Descriptor mode.status flags (drivers/dma/imx-sdma.c) */
#define BD_DONE  0x01
#define BD_WRAP  0x02
#define BD_CONT  0x04
#define BD_INTR  0x08
#define BD_RROR  0x10
#define BD_LAST  0x20
#define BD_EXTD  0x80

/* Channel 0 commands */
#define C0_SETDM 0x01
#define C0_GETDM 0x02
#define C0_SETPM 0x04
#define C0_GETPM 0x06

#define IMX_SDMA_BD_SIZE         12
#define IMX_SDMA_RX_IDLE_NS      1000000LL /* 1 ms idle completes empty RX BD */
#define IMX_SDMA_MAX_BD_CHAIN    64

static const hwaddr imx6_uart_bases[] = {
    FSL_IMX6_UART1_ADDR,
    FSL_IMX6_UART2_ADDR,
    FSL_IMX6_UART3_ADDR,
    FSL_IMX6_UART4_ADDR,
    FSL_IMX6_UART5_ADDR,
};

static bool imx_sdma_match_uart(uint32_t per_addr, hwaddr *base_out,
                                bool *is_tx_out)
{
    uint32_t reg_off = per_addr & 0xfffu;
    hwaddr base = (hwaddr)(per_addr & ~0xfffu);

    for (size_t i = 0; i < ARRAY_SIZE(imx6_uart_bases); i++) {
        if (base == imx6_uart_bases[i]) {
            if (reg_off == 0x00) {
                *base_out = base;
                *is_tx_out = false;
                return true;
            }
            if (reg_off == 0x40) {
                *base_out = base;
                *is_tx_out = true;
                return true;
            }
        }
    }
    return false;
}

/*
 * A p2p channel context (3.0.35 sdma_load_context, DMA_DEV_TO_DEV) carries
 * two peripheral addresses (gReg[2] source, gReg[6] destination) and two
 * DMA events; memory<->peripheral contexts carry one event and at most one
 * distinct peripheral block (UART scripts repeat the same base).
 */
static bool imx_sdma_is_p2p(const IMXSDMAChannel *c)
{
    return c->shp_addr && c->per_addr &&
           (c->shp_addr & ~0x3fffu) != (c->per_addr & ~0x3fffu) &&
           ctpop32(c->event_mask0) + ctpop32(c->event_mask1) >= 2;
}

static void imx_sdma_update_irq(IMXSDMAState *s)
{
    /*
     * Bit 0 of SDMA_H_INTR is polled synchronously by sdma_run_channel0(),
     * whereas channels 1..31 assert GIC SPI 2 for sdma_int_handler().
     */
    qemu_set_irq(s->irq, (s->intr & ~1u) != 0);
}

static uint32_t read_bd_field_u32(hwaddr bd_addr, hwaddr off)
{
    return address_space_ldl_le(&address_space_memory, bd_addr + off,
                                MEMTXATTRS_UNSPECIFIED, NULL);
}

static uint16_t read_bd_u16(hwaddr bd_addr, hwaddr off)
{
    return address_space_lduw_le(&address_space_memory, bd_addr + off,
                                 MEMTXATTRS_UNSPECIFIED, NULL);
}

static uint8_t read_bd_u8(hwaddr bd_addr, hwaddr off)
{
    return address_space_ldub(&address_space_memory, bd_addr + off,
                              MEMTXATTRS_UNSPECIFIED, NULL);
}

static void write_bd_u16(hwaddr bd_addr, hwaddr off, uint16_t val)
{
    address_space_stw_le(&address_space_memory, bd_addr + off, val,
                         MEMTXATTRS_UNSPECIFIED, NULL);
}

static void write_bd_u8(hwaddr bd_addr, hwaddr off, uint8_t val)
{
    address_space_stb(&address_space_memory, bd_addr + off, val,
                      MEMTXATTRS_UNSPECIFIED, NULL);
}

static void imx_sdma_run_ch0(IMXSDMAState *s)
{
    if (!s->mc0ptr) {
        s->intr |= 1u;
        return;
    }

    /*
     * The 3.0.35 driver always rebuilds a transfer from bd[0] and never
     * relies on the engine's saved current-BD pointer, so every channel
     * start walks from the CCB baseBDptr.
     */
    uint32_t base_bd = read_bd_field_u32(s->mc0ptr, 4);
    hwaddr bd_addr = base_bd;

    for (int step = 0; step < IMX_SDMA_MAX_BD_CHAIN && bd_addr; step++) {
        uint8_t status = read_bd_u8(bd_addr, 2);
        uint8_t cmd = read_bd_u8(bd_addr, 3);
        uint32_t buf_addr = read_bd_field_u32(bd_addr, 4);
        uint32_t ext_addr = read_bd_field_u32(bd_addr, 8);

        if (!(status & BD_DONE)) {
            break;
        }

        if (cmd == C0_SETDM && buf_addr) {
            int target_ch = (int)((ext_addr >> 5) - 64);
            if (target_ch >= 0 && target_ch < IMX_SDMA_NUM_CHANNELS) {
                uint8_t ctx[40];
                if (address_space_read(&address_space_memory, buf_addr,
                                       MEMTXATTRS_UNSPECIFIED,
                                       ctx, sizeof(ctx)) == MEMTX_OK) {
                    IMXSDMAChannel *tc = &s->chan[target_ch];
                    tc->script_pc = lduw_le_p(ctx + 0x00) & 0x3fff;
                    tc->event_mask1 = ldl_le_p(ctx + 0x08);
                    tc->event_mask0 = ldl_le_p(ctx + 0x0c);
                    /*
                     * struct sdma_context_data: gReg[2] (+0x10) is the second
                     * peripheral address, gReg[6] (+0x20) the shared
                     * peripheral address the UART scripts use (URXD/UTXD).
                     */
                    tc->shp_addr = ldl_le_p(ctx + 0x10);
                    tc->per_addr = ldl_le_p(ctx + 0x20);
                    tc->watermark = ldl_le_p(ctx + 0x24);
                }
            }
        } else if (cmd != C0_SETPM && cmd != C0_GETDM && cmd != C0_GETPM) {
            qemu_log_mask(LOG_UNIMP, "%s: unsupported CH0 cmd 0x%02x\n",
                          TYPE_IMX_SDMA, cmd);
        }

        write_bd_u8(bd_addr, 2, status & ~BD_DONE);
        if ((status & BD_LAST) || !(status & BD_CONT)) {
            break;
        }
        bd_addr = (status & BD_WRAP) ? base_bd : (bd_addr + IMX_SDMA_BD_SIZE);
    }

    s->statstop &= ~1u;
    s->hstart &= ~1u;
    s->intr |= 1u;
}

static void imx_sdma_complete_uart_rx(IMXSDMAChannel *c, hwaddr uart_base,
                                      bool allow_empty)
{
    IMXSDMAState *s = c->sdma;
    uint32_t ch_bit = 1u << c->ch;

    if (!s->mc0ptr) {
        c->pending = false;
        c->rx_wait_armed = false;
        s->statstop &= ~ch_bit;
        return;
    }

    hwaddr ccb_addr = (hwaddr)s->mc0ptr + (hwaddr)c->ch * 16;
    uint32_t base_bd = read_bd_field_u32(ccb_addr, 4);
    hwaddr bd_addr = base_bd;
    if (!bd_addr) {
        c->pending = false;
        c->rx_wait_armed = false;
        s->statstop &= ~ch_bit;
        return;
    }

    uint16_t max_count = read_bd_u16(bd_addr, 0);
    uint8_t status = read_bd_u8(bd_addr, 2);
    uint32_t buf_addr = read_bd_field_u32(bd_addr, 4);
    if (!(status & BD_DONE)) {
        c->pending = false;
        c->rx_wait_armed = false;
        s->statstop &= ~ch_bit;
        return;
    }

    uint32_t uts1 = address_space_ldl_le(&address_space_memory,
                                         uart_base + 0xb4,
                                         MEMTXATTRS_UNSPECIFIED, NULL);
    if ((uts1 & UTS1_RXEMPTY) && !allow_empty) {
        c->pending = false;
        c->rx_wait_armed = true;
        timer_mod_ns(&c->rx_idle_timer,
                     qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                     IMX_SDMA_RX_IDLE_NS);
        return;
    }

    uint16_t transferred = 0;
    uint8_t chunk[256];
    size_t chunk_len = 0;

    while (transferred < max_count) {
        uts1 = address_space_ldl_le(&address_space_memory, uart_base + 0xb4,
                                    MEMTXATTRS_UNSPECIFIED, NULL);
        if (uts1 & UTS1_RXEMPTY) {
            break;
        }
        uint32_t urxd = address_space_ldl_le(&address_space_memory,
                                             uart_base + 0x00,
                                             MEMTXATTRS_UNSPECIFIED, NULL);
        chunk[chunk_len++] = (uint8_t)(urxd & 0xff);
        if (chunk_len == sizeof(chunk) || transferred + chunk_len == max_count) {
            if (buf_addr) {
                address_space_write(&address_space_memory,
                                    (hwaddr)buf_addr + transferred,
                                    MEMTXATTRS_UNSPECIFIED,
                                    chunk, chunk_len);
            }
            transferred += (uint16_t)chunk_len;
            chunk_len = 0;
        }
    }
    if (chunk_len > 0) {
        if (buf_addr) {
            address_space_write(&address_space_memory,
                                (hwaddr)buf_addr + transferred,
                                MEMTXATTRS_UNSPECIFIED,
                                chunk, chunk_len);
        }
        transferred += (uint16_t)chunk_len;
    }

    timer_del(&c->rx_idle_timer);
    c->rx_wait_armed = false;
    c->pending = false;

    /*
     * Write actual transferred byte count back into bd.mode.count and clear
     * BD_DONE so sdma_int_handler computes chn_real_count -> residue cleanly.
     */
    write_bd_u16(bd_addr, 0, transferred);
    write_bd_u8(bd_addr, 2, status & ~BD_DONE);

    s->statstop &= ~ch_bit;
    s->hstart &= ~ch_bit;
    s->intr |= ch_bit;
    imx_sdma_update_irq(s);
}

static void imx_sdma_run_uart_tx(IMXSDMAChannel *c, hwaddr uart_base)
{
    IMXSDMAState *s = c->sdma;
    uint32_t ch_bit = 1u << c->ch;

    if (!s->mc0ptr) {
        c->pending = false;
        s->statstop &= ~ch_bit;
        return;
    }

    hwaddr ccb_addr = (hwaddr)s->mc0ptr + (hwaddr)c->ch * 16;
    uint32_t base_bd = read_bd_field_u32(ccb_addr, 4);
    hwaddr bd_addr = base_bd;

    for (int step = 0; step < IMX_SDMA_MAX_BD_CHAIN && bd_addr; step++) {
        uint16_t count = read_bd_u16(bd_addr, 0);
        uint8_t status = read_bd_u8(bd_addr, 2);
        uint32_t buf_addr = read_bd_field_u32(bd_addr, 4);

        if (!(status & BD_DONE)) {
            break;
        }

        uint8_t chunk[256];
        uint32_t off = 0;
        while (off < count && buf_addr) {
            size_t n = MIN((size_t)(count - off), sizeof(chunk));
            if (address_space_read(&address_space_memory,
                                   (hwaddr)buf_addr + off,
                                   MEMTXATTRS_UNSPECIFIED,
                                   chunk, n) != MEMTX_OK) {
                break;
            }
            for (size_t i = 0; i < n; i++) {
                address_space_stl_le(&address_space_memory,
                                     uart_base + 0x40,
                                     chunk[i],
                                     MEMTXATTRS_UNSPECIFIED, NULL);
            }
            off += (uint32_t)n;
        }

        write_bd_u8(bd_addr, 2, status & ~BD_DONE);
        if ((status & BD_LAST) || !(status & BD_CONT)) {
            break;
        }
        bd_addr = (status & BD_WRAP) ? base_bd : (bd_addr + IMX_SDMA_BD_SIZE);
    }

    c->pending = false;
    s->statstop &= ~ch_bit;
    s->hstart &= ~ch_bit;
    s->intr |= ch_bit;
    imx_sdma_update_irq(s);
}

static void imx_sdma_complete_unhandled(IMXSDMAChannel *c)
{
    IMXSDMAState *s = c->sdma;
    uint32_t ch_bit = 1u << c->ch;

    if (s->mc0ptr) {
        hwaddr ccb_addr = (hwaddr)s->mc0ptr + (hwaddr)c->ch * 16;
        hwaddr bd_addr = read_bd_field_u32(ccb_addr, 4);
        if (bd_addr) {
            uint8_t status = read_bd_u8(bd_addr, 2);
            if (status & BD_DONE) {
                write_bd_u8(bd_addr, 2, status & ~BD_DONE);
            }
        }
    }

    c->pending = false;
    s->statstop &= ~ch_bit;
    s->hstart &= ~ch_bit;
    s->intr |= ch_bit;
    imx_sdma_update_irq(s);
}

static void imx_sdma_rx_idle_cb(void *opaque)
{
    IMXSDMAChannel *c = opaque;
    hwaddr uart_base = 0;
    bool is_tx = false;

    if (!c->rx_wait_armed) {
        return;
    }
    if (imx_sdma_match_uart(c->per_addr, &uart_base, &is_tx) && !is_tx) {
        imx_sdma_complete_uart_rx(c, uart_base, true);
    } else {
        c->rx_wait_armed = false;
    }
}

static void imx_sdma_bh_cb(void *opaque)
{
    IMXSDMAState *s = IMX_SDMA(opaque);

    for (int ch = 1; ch < IMX_SDMA_NUM_CHANNELS; ch++) {
        IMXSDMAChannel *c = &s->chan[ch];
        if (!c->pending) {
            continue;
        }
        hwaddr uart_base = 0;
        bool is_tx = false;
        if (imx_sdma_match_uart(c->per_addr, &uart_base, &is_tx)) {
            if (is_tx) {
                imx_sdma_run_uart_tx(c, uart_base);
            } else {
                imx_sdma_complete_uart_rx(c, uart_base, false);
            }
        } else if (imx_sdma_is_p2p(c)) {
            /*
             * Peripheral-to-peripheral (e.g. ASRC output -> ESAI TX for
             * asrc_esai): the p2p script runs until the channel is disabled
             * and never completes a BD or raises H_INTR; 3.0.35
             * sdma_tasklet() logs "Unvalid SDMA MODE!" for a mode-3 IRQ.
             * No data is moved, so just leave the channel enabled.
             */
            c->pending = false;
        } else {
            qemu_log_mask(LOG_UNIMP,
                          "%s: ch %d DMA for non-UART per_addr 0x%08x\n",
                          TYPE_IMX_SDMA, ch, c->per_addr);
            imx_sdma_complete_unhandled(c);
        }
    }
}

static void imx_sdma_dma_req_cb(void *opaque, int n, int level)
{
    IMXSDMAState *s = IMX_SDMA(opaque);
    if (!level || n < 0 || n >= IMX_SDMA_NUM_EVENTS) {
        return;
    }

    uint32_t mask = s->chnenbl[n] & ~1u;
    bool wake = false;
    while (mask) {
        int ch = ctz32(mask);
        mask &= ~(1u << ch);
        IMXSDMAChannel *c = &s->chan[ch];
        if (c->rx_wait_armed || (s->statstop & (1u << ch))) {
            timer_del(&c->rx_idle_timer);
            c->rx_wait_armed = false;
            c->pending = true;
            wake = true;
        }
    }
    if (wake && s->bh) {
        qemu_bh_schedule(s->bh);
    }
}

static uint64_t imx_sdma_read(void *opaque, hwaddr offset, unsigned size)
{
    IMXSDMAState *s = IMX_SDMA(opaque);

    if (offset >= SDMA_CHNPRI_BASE && offset < SDMA_CHNPRI_END) {
        return s->chnpri[(offset - SDMA_CHNPRI_BASE) >> 2];
    }
    if (offset >= SDMA_CHNENBL_V2_BASE && offset < SDMA_CHNENBL_V2_END) {
        return s->chnenbl[(offset - SDMA_CHNENBL_V2_BASE) >> 2];
    }

    switch (offset) {
    case SDMA_H_C0PTR:
        return s->mc0ptr;
    case SDMA_H_INTR:
        return s->intr;
    case SDMA_H_STATSTOP:
        return s->statstop;
    case SDMA_H_START:
        return s->hstart;
    case SDMA_H_EVTOVR:
        return s->evtovr;
    case SDMA_H_DSPOVR:
        return s->dspovr;
    case SDMA_H_HOSTOVR:
        return s->hostovr;
    case SDMA_H_EVTPEND:
        return s->evtpend;
    case SDMA_H_RESET:
        return 0;
    case SDMA_H_INTRMASK:
        return s->intrmask;
    case SDMA_H_PSW:
        return 0;
    case SDMA_H_EVTERR:
        return s->evterr;
    case SDMA_H_CONFIG:
        return s->config;
    case SDMA_CHN0ADDR:
        return s->chn0addr;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad read offset 0x%" HWADDR_PRIx "\n",
                      TYPE_IMX_SDMA, offset);
        return 0;
    }
}

static void imx_sdma_reset_state(IMXSDMAState *s)
{
    if (s->bh) {
        qemu_bh_cancel(s->bh);
    }
    s->mc0ptr = 0;
    s->intr = 0;
    s->statstop = 0;
    s->hstart = 0;
    s->evtovr = 0;
    s->dspovr = 0;
    s->hostovr = 0;
    s->evtpend = 0;
    s->intrmask = 0;
    s->evterr = 0;
    s->config = 0;
    s->chn0addr = 0x0050;
    memset(s->chnpri, 0, sizeof(s->chnpri));
    memset(s->chnenbl, 0, sizeof(s->chnenbl));

    for (int ch = 0; ch < IMX_SDMA_NUM_CHANNELS; ch++) {
        IMXSDMAChannel *c = &s->chan[ch];
        timer_del(&c->rx_idle_timer);
        c->script_pc = 0;
        c->event_mask0 = 0;
        c->event_mask1 = 0;
        c->shp_addr = 0;
        c->per_addr = 0;
        c->watermark = 0;
        c->pending = false;
        c->rx_wait_armed = false;
    }
    imx_sdma_update_irq(s);
}

static void imx_sdma_write(void *opaque, hwaddr offset, uint64_t val,
                           unsigned size)
{
    IMXSDMAState *s = IMX_SDMA(opaque);
    uint32_t v = (uint32_t)val;

    if (offset >= SDMA_CHNPRI_BASE && offset < SDMA_CHNPRI_END) {
        s->chnpri[(offset - SDMA_CHNPRI_BASE) >> 2] = v;
        return;
    }
    if (offset >= SDMA_CHNENBL_V2_BASE && offset < SDMA_CHNENBL_V2_END) {
        s->chnenbl[(offset - SDMA_CHNENBL_V2_BASE) >> 2] = v;
        return;
    }

    switch (offset) {
    case SDMA_H_C0PTR:
        s->mc0ptr = v;
        break;
    case SDMA_H_INTR:
        s->intr &= ~v;
        imx_sdma_update_irq(s);
        break;
    case SDMA_H_STATSTOP:
        /* W1C clears active/armed state when sdma_disable_channel() writes 1<<ch */
        s->statstop &= ~v;
        s->hstart &= ~v;
        for (int ch = 0; ch < IMX_SDMA_NUM_CHANNELS; ch++) {
            if (v & (1u << ch)) {
                s->chan[ch].pending = false;
                s->chan[ch].rx_wait_armed = false;
                timer_del(&s->chan[ch].rx_idle_timer);
            }
        }
        break;
    case SDMA_H_START:
        if (v & 1u) {
            imx_sdma_run_ch0(s);
        }
        if (v & ~1u) {
            uint32_t mask = v & ~1u;
            s->statstop |= mask;
            s->hstart |= mask;
            while (mask) {
                int ch = ctz32(mask);
                mask &= ~(1u << ch);
                IMXSDMAChannel *c = &s->chan[ch];
                timer_del(&c->rx_idle_timer);
                c->rx_wait_armed = false;
                c->pending = true;
            }
            if (s->bh) {
                qemu_bh_schedule(s->bh);
            }
        }
        break;
    case SDMA_H_EVTOVR:
        s->evtovr = v;
        break;
    case SDMA_H_DSPOVR:
        s->dspovr = v;
        break;
    case SDMA_H_HOSTOVR:
        s->hostovr = v;
        break;
    case SDMA_H_EVTPEND:
        s->evtpend = v;
        break;
    case SDMA_H_RESET:
        if (v & 1u) {
            imx_sdma_reset_state(s);
        }
        break;
    case SDMA_H_INTRMASK:
        s->intrmask = v;
        break;
    case SDMA_H_EVTERR:
        s->evterr &= ~v;
        break;
    case SDMA_H_CONFIG:
        s->config = v;
        break;
    case SDMA_CHN0ADDR:
        s->chn0addr = v;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad write offset 0x%" HWADDR_PRIx
                      " val 0x%x\n", TYPE_IMX_SDMA, offset, v);
        break;
    }
}

static const MemoryRegionOps imx_sdma_ops = {
    .read = imx_sdma_read,
    .write = imx_sdma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static const VMStateDescription vmstate_imx_sdma_channel = {
    .name = "imx.sdma.channel",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16(script_pc, IMXSDMAChannel),
        VMSTATE_UINT32(event_mask0, IMXSDMAChannel),
        VMSTATE_UINT32(event_mask1, IMXSDMAChannel),
        VMSTATE_UINT32(shp_addr, IMXSDMAChannel),
        VMSTATE_UINT32(per_addr, IMXSDMAChannel),
        VMSTATE_UINT32(watermark, IMXSDMAChannel),
        VMSTATE_BOOL(pending, IMXSDMAChannel),
        VMSTATE_BOOL(rx_wait_armed, IMXSDMAChannel),
        VMSTATE_TIMER(rx_idle_timer, IMXSDMAChannel),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_imx_sdma = {
    .name = TYPE_IMX_SDMA,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(mc0ptr, IMXSDMAState),
        VMSTATE_UINT32(intr, IMXSDMAState),
        VMSTATE_UINT32(statstop, IMXSDMAState),
        VMSTATE_UINT32(hstart, IMXSDMAState),
        VMSTATE_UINT32(evtovr, IMXSDMAState),
        VMSTATE_UINT32(dspovr, IMXSDMAState),
        VMSTATE_UINT32(hostovr, IMXSDMAState),
        VMSTATE_UINT32(evtpend, IMXSDMAState),
        VMSTATE_UINT32(intrmask, IMXSDMAState),
        VMSTATE_UINT32(evterr, IMXSDMAState),
        VMSTATE_UINT32(config, IMXSDMAState),
        VMSTATE_UINT32(chn0addr, IMXSDMAState),
        VMSTATE_UINT32_ARRAY(chnpri, IMXSDMAState, IMX_SDMA_NUM_CHANNELS),
        VMSTATE_UINT32_ARRAY(chnenbl, IMXSDMAState, IMX_SDMA_NUM_EVENTS),
        VMSTATE_STRUCT_ARRAY(chan, IMXSDMAState, IMX_SDMA_NUM_CHANNELS, 1,
                             vmstate_imx_sdma_channel, IMXSDMAChannel),
        VMSTATE_END_OF_LIST()
    }
};

static void imx_sdma_init(Object *obj)
{
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    IMXSDMAState *s = IMX_SDMA(obj);

    memory_region_init_io(&s->iomem, obj, &imx_sdma_ops, s,
                          TYPE_IMX_SDMA, FSL_IMX6_SDMA_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    qdev_init_gpio_in_named(DEVICE(obj), imx_sdma_dma_req_cb,
                            "dma-req", IMX_SDMA_NUM_EVENTS);

    for (int ch = 0; ch < IMX_SDMA_NUM_CHANNELS; ch++) {
        s->chan[ch].sdma = s;
        s->chan[ch].ch = ch;
        timer_init_ns(&s->chan[ch].rx_idle_timer, QEMU_CLOCK_VIRTUAL,
                      imx_sdma_rx_idle_cb, &s->chan[ch]);
    }
}

static void imx_sdma_realize(DeviceState *dev, Error **errp)
{
    IMXSDMAState *s = IMX_SDMA(dev);
    s->bh = qemu_bh_new(imx_sdma_bh_cb, s);
}

static void imx_sdma_finalize(Object *obj)
{
    IMXSDMAState *s = IMX_SDMA(obj);

    if (s->bh) {
        qemu_bh_delete(s->bh);
        s->bh = NULL;
    }
    for (int ch = 0; ch < IMX_SDMA_NUM_CHANNELS; ch++) {
        timer_del(&s->chan[ch].rx_idle_timer);
    }
}

static void imx_sdma_reset(DeviceState *dev)
{
    imx_sdma_reset_state(IMX_SDMA(dev));
}

static void imx_sdma_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = imx_sdma_realize;
    device_class_set_legacy_reset(dc, imx_sdma_reset);
    dc->vmsd = &vmstate_imx_sdma;
    dc->desc = "i.MX6 Smart DMA (SDMA) controller";
}

static const TypeInfo imx_sdma_info = {
    .name = TYPE_IMX_SDMA,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IMXSDMAState),
    .instance_init = imx_sdma_init,
    .instance_finalize = imx_sdma_finalize,
    .class_init = imx_sdma_class_init,
};

static void imx_sdma_register_types(void)
{
    type_register_static(&imx_sdma_info);
}

type_init(imx_sdma_register_types)
