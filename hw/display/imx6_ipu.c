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
#include "migration/vmstate.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "system/address-spaces.h"
#include "system/dma.h"

#define TYPE_IMX6_IPU "imx6.ipu"
OBJECT_DECLARE_SIMPLE_TYPE(IMX6IPUState, IMX6_IPU)

#define IMX6_IPU_SIZE       0x400000
#define IMX6_IPU_REG_WORDS  (IMX6_IPU_SIZE / 4)

/* i.MX6Q/DL IPU1 register offsets relative to 0x02400000 */
#define IPU_CM_BASE             0x00200000
#define IPU_IDMAC_BASE          0x00208000
#define IPU_DP_BASE             0x00218000
#define IPU_CPMEM_BASE          0x00300000

#define IPU_INT_CTRL_1          (IPU_CM_BASE + 0x003C)
#define IPU_INT_CTRL_15         (IPU_CM_BASE + 0x0074)
#define IPU_SRM_PRI2            (IPU_CM_BASE + 0x00A4)
#define IPU_MEM_RST             (IPU_CM_BASE + 0x00DC)
#define IPU_INT_STAT_1          (IPU_CM_BASE + 0x0200)
#define IPU_INT_STAT_15         (IPU_CM_BASE + 0x0238)
#define IPU_CH_DB_MODE_SEL0     (IPU_CM_BASE + 0x0150)
#define IPU_CUR_BUF_0           (IPU_CM_BASE + 0x023C)
#define IPU_CUR_BUF_1           (IPU_CM_BASE + 0x0240)
#define IPU_IDMAC_CH_EN_1       (IPU_IDMAC_BASE + 0x0004)
#define IPU_IDMAC_CH_EN_2       (IPU_IDMAC_BASE + 0x0008)
#define IPU_IDMAC_CH_BUSY_1     (IPU_IDMAC_BASE + 0x0100)
#define IPU_IDMAC_CH_BUSY_2     (IPU_IDMAC_BASE + 0x0104)

#define DP_COM_CONF_SYNC        (IPU_DP_BASE + 0x00)
#define DP_GRAPH_WIND_CTRL_SYNC (IPU_DP_BASE + 0x04)
#define DP_FG_POS_SYNC          (IPU_DP_BASE + 0x08)

/*
 * DP_COM_CONF_SYNC bits (Option A — verified against i.MX6Q/DL RM,
 * u-boot/drivers/video/imx/ipu_regs.h, and 5624_vw kernelImage
 * _ipu_dp_dc_enable @ 0x802d39e4, ipu_disp_set_global_alpha @ 0x802d25ec,
 * and ipu_disp_set_color_key @ 0x802d23e8):
 *   bit 0 (0x01): FG_EN - Foreground channel enabled in DP
 *   bit 1 (0x02): GWSEL - Graphic Window Select (1 = FG on top, 0 = BG on top)
 *   bit 2 (0x04): GWAM  - Global Alpha Mode (1 = global GWAV, 0 = local alpha)
 *   bit 3 (0x08): GWCKE - Graphic Window Color Key Enable (1 = enabled)
 */
#define DP_COM_CONF_FG_EN       (1u << 0)
#define DP_COM_CONF_GWSEL       (1u << 1)
#define DP_COM_CONF_GWAM        (1u << 2)
#define DP_COM_CONF_GWCKE       (1u << 3)

#define RCD330_WIDTH            800
#define RCD330_HEIGHT           480
#define RCD330_DEFAULT_FB       0x2c000000

struct IMX6IPUState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    QemuConsole *con;
    qemu_irq irq[2];
    QEMUTimer *vsync_timer;

    uint32_t *regs;
    uint32_t *rgb565_lut;
    uint8_t *fb_buf;
    uint8_t *fg_buf;
    uint8_t *prev_fb;
    uint32_t fb_buf_size;
    int prev_bpp;
    bool have_prev_fb;
    bool prev_fg_active;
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

static uint32_t imx6_ipu_get_ch_addr(IMX6IPUState *s, int ch, int *bpp_out)
{
    /*
     * CPMEM channel 23 = MEM_BG_SYNC (/dev/fb0), channel 27 = MEM_FG_SYNC (/dev/fb1).
     * Each channel is 0x40 bytes: word 0 (0x00..0x1c), word 1 (0x20..0x3c),
     * e.g. Ch 27 word 1 is IPU_CPMEM_BASE + 27 * 0x40 + 0x20.
     * EBA0 is word1[28:0] << 3 at offset +0x20; EBA1 is word1 + 1.
     * BPP is word1[31:29] (3 = 16bpp, 0 = 32bpp, 2 = 24bpp).
     */
    uint32_t ch_w1 = (IPU_CPMEM_BASE + (uint32_t)ch * 0x40 + 0x20) >> 2;
    uint32_t eba0_reg = s->regs[ch_w1];
    uint32_t eba1_reg = s->regs[ch_w1 + 1];
    uint32_t ch_en = s->regs[IPU_IDMAC_CH_EN_1 >> 2];

    /* Check if double-buffering switched to EBA1 */
    uint32_t db_mode = s->regs[IPU_CH_DB_MODE_SEL0 >> 2];
    uint32_t cur_buf = s->regs[IPU_CUR_BUF_0 >> 2];
    uint32_t raw_eba = eba0_reg;
    if ((db_mode & (1u << ch)) && (cur_buf & (1u << ch)) && (eba1_reg & 0x1fffffff)) {
        raw_eba = eba1_reg;
    }

    uint32_t fb_phys = (raw_eba & 0x1fffffff) << 3;
    if (ch == 23 && (!(ch_en & (1u << 23)) || fb_phys < 0x10000000)) {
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

static inline uint32_t imx6_ipu_read_pixel(const uint32_t *rgb565_lut,
                                           const uint8_t *row, int x, int bpp)
{
    if (bpp == 16) {
        uint16_t p16;
        memcpy(&p16, row + (size_t)x * 2, sizeof(p16));
        return rgb565_lut[p16];
    } else if (bpp == 32) {
        uint32_t p32;
        memcpy(&p32, row + (size_t)x * 4, sizeof(p32));
        return p32;
    } else {
        size_t idx = (size_t)x * 3;
        return 0xff000000u |
               ((uint32_t)row[idx + 2] << 16) |
               ((uint32_t)row[idx + 1] << 8) |
               (uint32_t)row[idx];
    }
}

static inline uint32_t imx6_ipu_blend_pixel(uint32_t bg_px, uint32_t fg_px,
                                            uint32_t com_conf, uint32_t gw_ctrl)
{
    bool fg_on_top = (com_conf & DP_COM_CONF_GWSEL) != 0;
    uint32_t top_px = fg_on_top ? fg_px : bg_px;
    uint32_t bot_px = fg_on_top ? bg_px : fg_px;

    if ((com_conf & DP_COM_CONF_GWCKE) &&
        ((top_px & 0x00ffffffu) == (gw_ctrl & 0x00ffffffu))) {
        return 0xff000000u | (bot_px & 0x00ffffffu);
    }

    uint32_t alpha = (com_conf & DP_COM_CONF_GWAM)
                         ? ((gw_ctrl >> 24) & 0xffu)
                         : ((top_px >> 24) & 0xffu);
    if (alpha == 255u) {
        return 0xff000000u | (top_px & 0x00ffffffu);
    }
    if (alpha == 0u) {
        return 0xff000000u | (bot_px & 0x00ffffffu);
    }

    uint32_t inv = 255u - alpha;
    uint32_t r = ((((top_px >> 16) & 0xffu) * alpha) +
                  (((bot_px >> 16) & 0xffu) * inv) + 127u) / 255u;
    uint32_t g = ((((top_px >> 8) & 0xffu) * alpha) +
                  (((bot_px >> 8) & 0xffu) * inv) + 127u) / 255u;
    uint32_t b = (((top_px & 0xffu) * alpha) +
                  ((bot_px & 0xffu) * inv) + 127u) / 255u;
    return 0xff000000u | (r << 16) | (g << 8) | b;
}

static inline void imx6_ipu_render_single_row(const uint32_t *rgb565_lut,
                                              uint32_t *dst_row,
                                              const uint8_t *row_cur, int bpp)
{
    if (bpp == 16) {
        const uint16_t *src_row = (const uint16_t *)row_cur;
        for (int x = 0; x < RCD330_WIDTH; x++) {
            dst_row[x] = rgb565_lut[src_row[x]];
        }
    } else if (bpp == 32) {
        memcpy(dst_row, row_cur, RCD330_WIDTH * 4);
    } else {
        for (int x = 0; x < RCD330_WIDTH; x++) {
            int idx = x * 3;
            dst_row[x] = 0xff000000u |
                         ((uint32_t)row_cur[idx + 2] << 16) |
                         ((uint32_t)row_cur[idx + 1] << 8) |
                         row_cur[idx];
        }
    }
}

static bool imx6_ipu_gfx_update(void *opaque)
{
    IMX6IPUState *s = IMX6_IPU(opaque);
    DisplaySurface *surface = qemu_console_surface(s->con);

    if (!surface || surface_width(surface) != RCD330_WIDTH ||
        surface_height(surface) != RCD330_HEIGHT) {
        qemu_console_resize(s->con, RCD330_WIDTH, RCD330_HEIGHT);
        surface = qemu_console_surface(s->con);
        s->have_prev_fb = false;
    }

    int bpp = 16;
    uint32_t fb_phys = imx6_ipu_get_ch_addr(s, 23, &bpp);
    uint32_t row_bytes = RCD330_WIDTH * (bpp / 8);
    uint32_t frame_bytes = row_bytes * RCD330_HEIGHT;

    if (dma_memory_read(&address_space_memory, fb_phys, s->fb_buf,
                        frame_bytes, MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
        return true;
    }

    bool fg_ready = false;
    int fg_bpp = 32;
    uint32_t fg_row_bytes = 0;
    uint32_t ch_en1 = s->regs[IPU_IDMAC_CH_EN_1 >> 2];
    uint32_t com_conf = s->regs[DP_COM_CONF_SYNC >> 2];
    if ((ch_en1 & (1u << 27)) && (com_conf & DP_COM_CONF_FG_EN)) {
        uint32_t fg_phys = imx6_ipu_get_ch_addr(s, 27, &fg_bpp);
        fg_row_bytes = RCD330_WIDTH * (fg_bpp / 8);
        uint32_t fg_frame_bytes = fg_row_bytes * RCD330_HEIGHT;
        if (fg_phys >= 0x10000000 &&
            dma_memory_read(&address_space_memory, fg_phys, s->fg_buf,
                            fg_frame_bytes, MEMTXATTRS_UNSPECIFIED) == MEMTX_OK) {
            fg_ready = true;
        }
    }

    uint32_t gw_ctrl = s->regs[DP_GRAPH_WIND_CTRL_SYNC >> 2];
    uint32_t fg_pos = s->regs[DP_FG_POS_SYNC >> 2];
    int fg_xp = (int)((fg_pos >> 16) & 0x7ffu);
    int fg_yp = (int)(fg_pos & 0x7ffu);
    if (fg_xp > RCD330_WIDTH) {
        fg_xp = RCD330_WIDTH;
    }
    if (fg_yp > RCD330_HEIGHT) {
        fg_yp = RCD330_HEIGHT;
    }

    uint32_t *dst = (uint32_t *)surface_data(surface);
    int dst_stride = surface_stride(surface) / 4;
    bool full_redraw = !s->have_prev_fb || s->prev_bpp != bpp ||
                       fg_ready || s->prev_fg_active;
    int min_dirty_y = RCD330_HEIGHT;
    int max_dirty_y = -1;

    for (int y = 0; y < RCD330_HEIGHT; y++) {
        const uint8_t *row_cur = s->fb_buf + (size_t)y * row_bytes;
        uint8_t *row_prev = s->prev_fb + (size_t)y * row_bytes;

        if (!full_redraw && memcmp(row_cur, row_prev, row_bytes) == 0) {
            continue;
        }

        if (y < min_dirty_y) {
            min_dirty_y = y;
        }
        max_dirty_y = y;
        memcpy(row_prev, row_cur, row_bytes);

        uint32_t *dst_row = &dst[y * dst_stride];
        if (!fg_ready || y < fg_yp || fg_xp >= RCD330_WIDTH) {
            imx6_ipu_render_single_row(s->rgb565_lut, dst_row, row_cur, bpp);
        } else {
            const uint8_t *fg_row = s->fg_buf + (size_t)(y - fg_yp) * fg_row_bytes;
            for (int x = 0; x < fg_xp; x++) {
                dst_row[x] = imx6_ipu_read_pixel(s->rgb565_lut, row_cur, x, bpp);
            }
            for (int x = fg_xp; x < RCD330_WIDTH; x++) {
                uint32_t bg_px = imx6_ipu_read_pixel(s->rgb565_lut, row_cur, x, bpp);
                uint32_t fg_px = imx6_ipu_read_pixel(s->rgb565_lut, fg_row,
                                                     x - fg_xp, fg_bpp);
                dst_row[x] = imx6_ipu_blend_pixel(bg_px, fg_px, com_conf, gw_ctrl);
            }
        }
    }

    s->have_prev_fb = true;
    s->prev_bpp = bpp;
    s->prev_fg_active = fg_ready;

    if (max_dirty_y < 0) {
        return true;
    }

    qemu_console_update(s->con, 0, min_dirty_y, RCD330_WIDTH,
                        max_dirty_y - min_dirty_y + 1);
    return true;
}

static const GraphicHwOps imx6_ipu_gfx_ops = {
    .gfx_update = imx6_ipu_gfx_update,
};

static void imx6_ipu_realize(DeviceState *dev, Error **errp)
{
    IMX6IPUState *s = IMX6_IPU(dev);

    s->regs = g_new0(uint32_t, IMX6_IPU_REG_WORDS);
    s->rgb565_lut = g_new(uint32_t, 65536);
    for (uint32_t p = 0; p < 65536; p++) {
        uint32_t r = ((p >> 11) & 0x1f) * 255 / 31;
        uint32_t g = ((p >> 5) & 0x3f) * 255 / 63;
        uint32_t b = (p & 0x1f) * 255 / 31;
        s->rgb565_lut[p] = 0xff000000u | (r << 16) | (g << 8) | b;
    }
    s->fb_buf_size = RCD330_WIDTH * RCD330_HEIGHT * 4;
    s->fb_buf = g_malloc0(s->fb_buf_size);
    s->fg_buf = g_malloc0(s->fb_buf_size);
    s->prev_fb = g_malloc0(s->fb_buf_size);
    s->prev_bpp = 0;
    s->have_prev_fb = false;
    s->prev_fg_active = false;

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
    s->prev_bpp = 0;
    s->have_prev_fb = false;
    s->prev_fg_active = false;
    if (s->con) {
        DisplaySurface *surface = qemu_console_surface(s->con);
        if (surface) {
            memset(surface_data(surface), 0,
                   (size_t)surface_stride(surface) * surface_height(surface));
            qemu_console_update(s->con, 0, 0,
                                surface_width(surface),
                                surface_height(surface));
        }
    }
}

static int imx6_ipu_post_load(void *opaque, int version_id)
{
    IMX6IPUState *s = IMX6_IPU(opaque);
    s->have_prev_fb = false;
    s->prev_bpp = 0;
    s->prev_fg_active = false;
    imx6_ipu_update_irq(s);
    return 0;
}

static const VMStateDescription vmstate_imx6_ipu = {
    .name = TYPE_IMX6_IPU,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = imx6_ipu_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BUFFER_POINTER_UNSAFE(regs, IMX6IPUState, 1, IMX6_IPU_SIZE),
        VMSTATE_TIMER_PTR(vsync_timer, IMX6IPUState),
        VMSTATE_END_OF_LIST()
    }
};

static void imx6_ipu_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = imx6_ipu_realize;
    device_class_set_legacy_reset(dc, imx6_ipu_reset);
    dc->vmsd = &vmstate_imx6_ipu;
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
