/*
 * Minimal i.MX6 IPUv3 Display Controller for VW RCD 330 (800x480)
 *
 * Emulates IPUv3 register storage, instant IDMAC busy-clear, and
 * CPMEM Channel 23 (MEM_BG_SYNC) framebuffer scanout to QEMU's QemuConsole.
 *
 * This code is licensed under the GPL, version 2 or later.
 */

#include "qemu/osdep.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "ui/console.h"
#include "ui/pixel_ops.h"
#include "hw/display/framebuffer.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "system/address-spaces.h"
#include "system/dma.h"

#define TYPE_IMX6_IPU "imx6.ipu"
OBJECT_DECLARE_SIMPLE_TYPE(IMX6IPUState, IMX6_IPU)

#define IMX6_IPU_SIZE       0x400000
#define IMX6_IPU_REG_WORDS  (IMX6_IPU_SIZE / 4)

/* i.MX6Q/DL IPU1 register offsets relative to 0x02400000 */
#define IPU_CM_BASE         0x00200000
#define IPU_IDMAC_BASE      0x00208000
#define IPU_CPMEM_BASE      0x00300000

#define IPU_INT_CTRL_1      (IPU_CM_BASE + 0x003C)
#define IPU_INT_CTRL_15     (IPU_CM_BASE + 0x0074)
#define IPU_SRM_PRI2        (IPU_CM_BASE + 0x00A4)
#define IPU_MEM_RST         (IPU_CM_BASE + 0x00DC)
#define IPU_INT_STAT_1      (IPU_CM_BASE + 0x0200)
#define IPU_INT_STAT_15     (IPU_CM_BASE + 0x0238)
#define IPU_CH_DB_MODE_SEL0 (IPU_CM_BASE + 0x0150)
#define IPU_CUR_BUF_0       (IPU_CM_BASE + 0x023C)
#define IPU_CUR_BUF_1       (IPU_CM_BASE + 0x0240)
#define IPU_IDMAC_CH_EN_1   (IPU_IDMAC_BASE + 0x0004)
#define IPU_IDMAC_CH_EN_2   (IPU_IDMAC_BASE + 0x0008)
#define IPU_IDMAC_CH_BUSY_1 (IPU_IDMAC_BASE + 0x0100)
#define IPU_IDMAC_CH_BUSY_2 (IPU_IDMAC_BASE + 0x0104)

#define RCD330_WIDTH        800
#define RCD330_HEIGHT       480
#define RCD330_DEFAULT_FB   0x2c000000

struct IMX6IPUState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    QemuConsole *con;
    qemu_irq irq[2];
    QEMUTimer *vsync_timer;

    uint32_t *regs;
    uint8_t *fb_buf;
    uint8_t *prev_fb;
    uint32_t fb_buf_size;
    bool have_prev_fb;
};

static inline bool ipu_is_err_reg(int i)
{
    /* IPUv3H INT_STAT_5(4), 6(5), 9(8), 10(9) are error-IRQ regs, not sync-IRQ */
    return (i == 4 || i == 5 || i == 8 || i == 9);
}

static void imx6_ipu_update_irq(IMX6IPUState *s)
{
    bool pending = false;
    for (int i = 0; i < 15; i++) {
        if (ipu_is_err_reg(i)) {
            continue;
        }
        uint32_t stat = s->regs[(IPU_INT_STAT_1 >> 2) + i];
        uint32_t ctrl = s->regs[(IPU_INT_CTRL_1 >> 2) + i];
        if (stat & ctrl) {
            pending = true;
            break;
        }
    }
    qemu_set_irq(s->irq[1], pending ? 1 : 0);
}

static void imx6_ipu_vsync_cb(void *opaque)
{
    IMX6IPUState *s = IMX6_IPU(opaque);
    bool any_ctrl = false;
    uint32_t ch_en1 = s->regs[IPU_IDMAC_CH_EN_1 >> 2];
    uint32_t ch_en2 = s->regs[IPU_IDMAC_CH_EN_2 >> 2];
    for (int i = 0; i < 15; i++) {
        if (ipu_is_err_reg(i)) {
            continue;
        }
        uint32_t ctrl = s->regs[(IPU_INT_CTRL_1 >> 2) + i];
        if (i == 0 || i == 2) {
            ctrl &= ch_en1; /* Channels 0..31 EOF/NFB4EOF only if enabled */
        } else if (i == 1 || i == 3) {
            ctrl &= ch_en2; /* Channels 32..63 EOF/NFB4EOF only if enabled */
        }
        if (ctrl) {
            s->regs[(IPU_INT_STAT_1 >> 2) + i] |= ctrl;
            any_ctrl = true;
        }
    }
    s->regs[IPU_SRM_PRI2 >> 2] &= ~0xfu;
    imx6_ipu_update_irq(s);
    if (any_ctrl) {
        timer_mod(s->vsync_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 16666667ULL);
    }
}

static uint64_t imx6_ipu_read(void *opaque, hwaddr offset, unsigned size)
{
    IMX6IPUState *s = IMX6_IPU(opaque);

    if (offset == IPU_IDMAC_CH_BUSY_1 || offset == IPU_IDMAC_CH_BUSY_2) {
        return 0;
    }

    uint32_t idx = offset >> 2;
    if (idx < IMX6_IPU_REG_WORDS) {
        return s->regs[idx];
    }
    return 0;
}

static void imx6_ipu_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    IMX6IPUState *s = IMX6_IPU(opaque);
    uint32_t idx = offset >> 2;

    if (idx >= IMX6_IPU_REG_WORDS) {
        return;
    }

    if (offset == IPU_MEM_RST) {
        /* Bit 31 (MEM_RST_EN) auto-clears once memory reset completes */
        s->regs[idx] = (uint32_t)value & ~(1u << 31);
        return;
    }

    if (offset == IPU_SRM_PRI2) {
        /* Shadow register update bits [3:0] complete immediately */
        s->regs[idx] = (uint32_t)value & ~0xfu;
        return;
    }

    if (offset >= IPU_INT_STAT_1 && offset <= IPU_INT_STAT_15) {
        /* W1C interrupt status */
        s->regs[idx] &= ~(uint32_t)value;
        imx6_ipu_update_irq(s);
        return;
    }

    s->regs[idx] = (uint32_t)value;
    if (offset >= IPU_INT_CTRL_1 && offset <= IPU_INT_CTRL_15) {
        imx6_ipu_update_irq(s);
        if (value && !timer_pending(s->vsync_timer)) {
            timer_mod(s->vsync_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 16666667ULL);
        }
    }
}

static const MemoryRegionOps imx6_ipu_ops = {
    .read = imx6_ipu_read,
    .write = imx6_ipu_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static uint32_t imx6_ipu_get_fb_addr(IMX6IPUState *s, int *bpp_out)
{
    /*
     * CPMEM channel 23 = MEM_BG_SYNC (primary framebuffer /dev/fb0).
     * Each channel is 0x40 bytes: word 0 (0x00..0x1c), word 1 (0x20..0x3c).
     * EBA0 is word1[28:0] << 3 at offset +0x20.
     * BPP is word1[31:29] (3 = 16bpp, 0 = 32bpp, 2 = 24bpp).
     */
    uint32_t ch23_w1 = (IPU_CPMEM_BASE + 23 * 0x40 + 0x20) >> 2;
    uint32_t eba0_reg = s->regs[ch23_w1];
    uint32_t eba1_reg = s->regs[ch23_w1 + 1];
    uint32_t ch_en = s->regs[IPU_IDMAC_CH_EN_1 >> 2];

    /* Check if double-buffering switched to EBA1 */
    uint32_t db_mode = s->regs[IPU_CH_DB_MODE_SEL0 >> 2];
    uint32_t cur_buf = s->regs[IPU_CUR_BUF_0 >> 2];
    uint32_t raw_eba = eba0_reg;
    if ((db_mode & (1u << 23)) && (cur_buf & (1u << 23)) && (eba1_reg & 0x1fffffff)) {
        raw_eba = eba1_reg;
    }

    uint32_t fb_phys = (raw_eba & 0x1fffffff) << 3;
    if (!(ch_en & (1u << 23)) || fb_phys < 0x10000000) {
        fb_phys = RCD330_DEFAULT_FB;
    }

    uint32_t bpp_code = (eba0_reg >> 29) & 0x7;
    if (bpp_code == 0) {
        *bpp_out = 32;
    } else if (bpp_code == 2) {
        *bpp_out = 24;
    } else {
        *bpp_out = 16;
    }

    return fb_phys;
}

static bool imx6_ipu_gfx_update(void *opaque)
{
    IMX6IPUState *s = IMX6_IPU(opaque);
    DisplaySurface *surface = qemu_console_surface(s->con);

    if (!surface || surface_width(surface) != RCD330_WIDTH ||
        surface_height(surface) != RCD330_HEIGHT) {
        qemu_console_resize(s->con, RCD330_WIDTH, RCD330_HEIGHT);
        surface = qemu_console_surface(s->con);
    }

    int bpp = 16;
    uint32_t fb_phys = imx6_ipu_get_fb_addr(s, &bpp);
    uint32_t frame_bytes = RCD330_WIDTH * RCD330_HEIGHT * (bpp / 8);

    if (dma_memory_read(&address_space_memory, fb_phys, s->fb_buf,
                        frame_bytes, MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
        return false;
    }

    if (s->have_prev_fb && memcmp(s->fb_buf, s->prev_fb, frame_bytes) == 0) {
        return false;
    }
    memcpy(s->prev_fb, s->fb_buf, frame_bytes);
    s->have_prev_fb = true;

    uint32_t *dst = (uint32_t *)surface_data(surface);
    int dst_stride = surface_stride(surface) / 4;

    if (bpp == 16) {
        const uint16_t *src = (const uint16_t *)s->fb_buf;
        for (int y = 0; y < RCD330_HEIGHT; y++) {
            for (int x = 0; x < RCD330_WIDTH; x++) {
                uint16_t p = src[y * RCD330_WIDTH + x];
                uint8_t r = ((p >> 11) & 0x1f) * 255 / 31;
                uint8_t g = ((p >> 5) & 0x3f) * 255 / 63;
                uint8_t b = (p & 0x1f) * 255 / 31;
                dst[y * dst_stride + x] = 0xff000000u | (r << 16) | (g << 8) | b;
            }
        }
    } else if (bpp == 32) {
        const uint32_t *src = (const uint32_t *)s->fb_buf;
        for (int y = 0; y < RCD330_HEIGHT; y++) {
            memcpy(&dst[y * dst_stride], &src[y * RCD330_WIDTH],
                   RCD330_WIDTH * 4);
        }
    } else {
        const uint8_t *src = s->fb_buf;
        for (int y = 0; y < RCD330_HEIGHT; y++) {
            for (int x = 0; x < RCD330_WIDTH; x++) {
                int idx = (y * RCD330_WIDTH + x) * 3;
                dst[y * dst_stride + x] = 0xff000000u |
                                          (src[idx + 2] << 16) |
                                          (src[idx + 1] << 8) |
                                          src[idx];
            }
        }
    }

    qemu_console_update(s->con, 0, 0, RCD330_WIDTH, RCD330_HEIGHT);
    return true;
}

static const GraphicHwOps imx6_ipu_gfx_ops = {
    .gfx_update = imx6_ipu_gfx_update,
};

static void imx6_ipu_realize(DeviceState *dev, Error **errp)
{
    IMX6IPUState *s = IMX6_IPU(dev);

    s->regs = g_new0(uint32_t, IMX6_IPU_REG_WORDS);
    s->fb_buf_size = RCD330_WIDTH * RCD330_HEIGHT * 4;
    s->fb_buf = g_malloc0(s->fb_buf_size);
    s->prev_fb = g_malloc0(s->fb_buf_size);
    s->have_prev_fb = false;

    memory_region_init_io(&s->iomem, OBJECT(dev), &imx6_ipu_ops, s,
                          TYPE_IMX6_IPU, IMX6_IPU_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq[0]);
    sysbus_init_irq(SYS_BUS_DEVICE(dev), &s->irq[1]);

    s->con = qemu_graphic_console_create(dev, 0, &imx6_ipu_gfx_ops, s);
    qemu_console_resize(s->con, RCD330_WIDTH, RCD330_HEIGHT);
    s->vsync_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, imx6_ipu_vsync_cb, s);
}

static void imx6_ipu_reset(DeviceState *dev)
{
    IMX6IPUState *s = IMX6_IPU(dev);
    memset(s->regs, 0, IMX6_IPU_SIZE);
}

static void imx6_ipu_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = imx6_ipu_realize;
    device_class_set_legacy_reset(dc, imx6_ipu_reset);
    dc->desc = "i.MX6 IPUv3 Display Controller";
}

static const TypeInfo imx6_ipu_info = {
    .name = TYPE_IMX6_IPU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IMX6IPUState),
    .class_init = imx6_ipu_class_init,
};

static void imx6_ipu_register_types(void)
{
    type_register_static(&imx6_ipu_info);
}

type_init(imx6_ipu_register_types)
