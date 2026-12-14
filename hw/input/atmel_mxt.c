/*
 * Atmel maXTouch (T100) I2C Touchscreen Controller Emulation for VW RCD 330
 *
 * Exposes a 16-bit register I2C slave at 0x4b with Information Block,
 * T5/T6/T7/T8/T44/T100 object table, valid 24-bit CRC, and QEMU absolute
 * pointer input handler -> T100 touch events.
 *
 * This code is licensed under the GPL, version 2 or later.
 */

#include "qemu/osdep.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/i2c/i2c.h"
#include "migration/vmstate.h"
#include "qemu/module.h"
#include "ui/input.h"

#define TYPE_ATMEL_MXT "atmel.mxt"
OBJECT_DECLARE_SIMPLE_TYPE(AtmelMxtState, ATMEL_MXT)

#define MXT_WIDTH           800
#define MXT_HEIGHT          480

#define MXT_NUM_OBJECTS     6
#define MXT_INFO_SIZE       7
#define MXT_OBJ_SIZE        6
#define MXT_TABLE_END       (MXT_INFO_SIZE + MXT_NUM_OBJECTS * MXT_OBJ_SIZE)
#define MXT_CRC_SIZE        3

/* Object start addresses (placed after info+table+CRC at 0x0040) */
#define MXT_T44_ADDR        0x0040  /* 1 byte: message count */
#define MXT_T5_ADDR         0x0041  /* 10 bytes: message (report_id + 9 bytes) */
#define MXT_T6_ADDR         0x0050  /* 6 bytes: command processor */
#define MXT_T7_ADDR         0x0058  /* 3 bytes: power config */
#define MXT_T8_ADDR         0x0060  /* 10 bytes: acquisition config */
#define MXT_T100_ADDR       0x0070  /* 56 bytes: multiple touch touchscreen */

#define MXT_MEM_SIZE        256

struct AtmelMxtState {
    I2CSlave parent_obj;
    qemu_irq irq;
    QemuInputHandlerState *input_handler;

    uint8_t mem[MXT_MEM_SIZE];
    uint16_t reg_addr;
    uint8_t addr_bytes;

    /* Pending touch state */
    int32_t cur_x;
    int32_t cur_y;
    bool touching;
    bool prev_touching;
    bool dirty;
};

static uint32_t mxt_crc24(const uint8_t *data, size_t len)
{
    uint32_t crc = 0;
    for (size_t i = 0; i + 1 < len; i += 2) {
        crc = ((crc << 1) ^ (crc & 0x800000 ? 0x80001b : 0)) & 0xffffff;
        crc ^= data[i] | ((uint32_t)data[i + 1] << 8);
    }
    if (len & 1) {
        crc = ((crc << 1) ^ (crc & 0x800000 ? 0x80001b : 0)) & 0xffffff;
        crc ^= data[len - 1];
    }
    return crc & 0xffffff;
}

static void mxt_enforce_t100_range(AtmelMxtState *s)
{
    s->mem[MXT_T100_ADDR + 0] = 0x83; /* CTRL: ENABLE | RPTEN */
    s->mem[MXT_T100_ADDR + 1] &= ~0x20u; /* CFG1: keep SWITCHXY cleared */
    s->mem[MXT_T100_ADDR + 3] = 0x04; /* TCHAUX: area at +6 */
    s->mem[MXT_T100_ADDR + 13] = (MXT_WIDTH - 1) & 0xff;
    s->mem[MXT_T100_ADDR + 14] = ((MXT_WIDTH - 1) >> 8) & 0xff;
    s->mem[MXT_T100_ADDR + 24] = (MXT_HEIGHT - 1) & 0xff;
    s->mem[MXT_T100_ADDR + 25] = ((MXT_HEIGHT - 1) >> 8) & 0xff;
}

static void mxt_init_info_block(AtmelMxtState *s)
{
    memset(s->mem, 0, sizeof(s->mem));

    /* Information block (7 bytes) matching /lib/firmware/maxtouch.cfg */
    s->mem[0] = 0xa4; /* family_id (maXTouch T100 family) */
    s->mem[1] = 0x18; /* variant_id */
    s->mem[2] = 0x10; /* version 1.0 */
    s->mem[3] = 0xaa; /* build */
    s->mem[4] = 0x20; /* matrix_xsize */
    s->mem[5] = 0x14; /* matrix_ysize */
    s->mem[6] = MXT_NUM_OBJECTS;

    /* Object table entries (6 bytes each) */
    struct {
        uint8_t type;
        uint16_t addr;
        uint8_t size_minus_1;
        uint8_t instances_minus_1;
        uint8_t num_report_ids;
    } objs[MXT_NUM_OBJECTS] = {
        { 44,  MXT_T44_ADDR,  0,  0, 0 }, /* T44: Message Count */
        { 5,   MXT_T5_ADDR,   9,  0, 0 }, /* T5:  Message Processor */
        { 6,   MXT_T6_ADDR,   5,  0, 1 }, /* T6:  Command Processor (id 1) */
        { 7,   MXT_T7_ADDR,   2,  0, 0 }, /* T7:  Power Config */
        { 8,   MXT_T8_ADDR,   9,  0, 0 }, /* T8:  Acquisition Config */
        { 100, MXT_T100_ADDR, 55, 0, 4 }, /* T100: Multi-touch (ids 2..5) */
    };

    for (int i = 0; i < MXT_NUM_OBJECTS; i++) {
        uint8_t *p = &s->mem[MXT_INFO_SIZE + i * MXT_OBJ_SIZE];
        p[0] = objs[i].type;
        p[1] = objs[i].addr & 0xff;
        p[2] = (objs[i].addr >> 8) & 0xff;
        p[3] = objs[i].size_minus_1;
        p[4] = objs[i].instances_minus_1;
        p[5] = objs[i].num_report_ids;
    }

    uint32_t crc = mxt_crc24(s->mem, MXT_TABLE_END);
    s->mem[MXT_TABLE_END + 0] = crc & 0xff;
    s->mem[MXT_TABLE_END + 1] = (crc >> 8) & 0xff;
    s->mem[MXT_TABLE_END + 2] = (crc >> 16) & 0xff;

    /* T100 config: ctrl = 0x83, cfg1 = 0x80, tchaux = 0x04 (area at +6),
     * xrange = 799 (0x31f) at +13..14, yrange = 479 (0x1df) at +24..25
     * (matching /lib/firmware/maxtouch.cfg) */
    s->mem[MXT_T100_ADDR + 1] = 0x80;
    mxt_enforce_t100_range(s);
}

static inline int32_t div_round_nearest(int64_t num, int64_t den)
{
    if (den < 0) {
        num = -num;
        den = -den;
    }
    return (int32_t)((num >= 0 ? (num + den / 2) : (num - den / 2)) / den);
}

/*
 * Inverts the factory /etc/pointercal linear transform:
 *   a = [775, -66330, 53052216, -67001, -250, 31844040, 65536]
 *   sx * 65536 =  775 * mt_x - 66330 * mt_y + 53052216
 *   sy * 65536 = -67001 * mt_x - 250 * mt_y + 31844040
 * combined with 5624 atmel_mxt_ts driver axis mapping:
 *   mt_x = 479 - raw_y,  mt_y = 799 - raw_x
 * Note: factory /etc/pointercal maps raw_x=0..799 to bezel-inset sx (~6..805),
 * so sx < 6 clamps to valid raw_x = 0 while preserving unmodified /etc/pointercal.
 */
static void mxt_screen_to_raw(int32_t sx, int32_t sy,
                              uint16_t *raw_x_out, uint16_t *raw_y_out)
{
    const int64_t a0 = 775, a1 = -66330, a2 = 53052216;
    const int64_t a3 = -67001, a4 = -250, a5 = 31844040, a6 = 65536;
    const int64_t det = a0 * a4 - a1 * a3; /* -4444370080 */
    int64_t rhs_x = (int64_t)sx * a6 - a2;
    int64_t rhs_y = (int64_t)sy * a6 - a5;
    int32_t mt_x = div_round_nearest(rhs_x * a4 - rhs_y * a1, det);
    int32_t mt_y = div_round_nearest(a0 * rhs_y - a3 * rhs_x, det);
    int32_t rx = (MXT_WIDTH - 1) - mt_y;
    int32_t ry = (MXT_HEIGHT - 1) - mt_x;
    if (rx < 0) rx = 0;
    if (rx >= MXT_WIDTH) rx = MXT_WIDTH - 1;
    if (ry < 0) ry = 0;
    if (ry >= MXT_HEIGHT) ry = MXT_HEIGHT - 1;
    *raw_x_out = (uint16_t)rx;
    *raw_y_out = (uint16_t)ry;
}

static void mxt_push_touch_msg(AtmelMxtState *s)
{
    /*
     * T5 Message format for T100 finger 0 (report_id = t100_reportid_min + 2 = 4;
     * report_id 2 is T100 screen status, 3 is reserved, 4..5 are fingers 0..1):
     *   [0] = report_id (4 = T100 touch 0)
     *   [1] = tchstatus: bit7=DETECT, bit6:4=TYPE(1=finger), bit3:0=EVENT
     *         EVENT: 1=MOVE, 4=DOWN, 5=UP
     *   [2..3] = x (LE16)
     *   [4..5] = y (LE16)
     *   [6]    = area (TCHAUX=0x04 -> ABS_MT_TOUCH_MAJOR)
     */
    uint8_t event = 0;
    uint8_t detect = 0;
    if (s->touching && !s->prev_touching) {
        event = 4; /* DOWN */
        detect = 0x80;
    } else if (s->touching && s->prev_touching) {
        event = 1; /* MOVE */
        detect = 0x80;
    } else if (!s->touching && s->prev_touching) {
        event = 5; /* UP */
        detect = 0x00;
    } else {
        return;
    }
    s->prev_touching = s->touching;

    uint16_t raw_x = 0, raw_y = 0;
    mxt_screen_to_raw(s->cur_x, s->cur_y, &raw_x, &raw_y);

    uint8_t *t5 = &s->mem[MXT_T5_ADDR];
    memset(t5, 0, 10);
    t5[0] = 4; /* report_id for T100 finger 0 (t100_reportid_min=2 + 2) */
    t5[1] = detect | (1 << 4) | event;
    t5[2] = raw_x & 0xff;
    t5[3] = (raw_x >> 8) & 0xff;
    t5[4] = raw_y & 0xff;
    t5[5] = (raw_y >> 8) & 0xff;
    t5[6] = 10; /* touch area */
    t5[7] = s->touching ? 50 : 0; /* amplitude */

    s->mem[MXT_T44_ADDR] = 1;
    qemu_irq_lower(s->irq); /* active-low IRQ */
}

static int atmel_mxt_event(I2CSlave *i2c, enum i2c_event event)
{
    AtmelMxtState *s = ATMEL_MXT(i2c);
    if (event == I2C_START_SEND) {
        s->addr_bytes = 0;
    }
    return 0;
}

static uint8_t atmel_mxt_recv(I2CSlave *i2c)
{
    AtmelMxtState *s = ATMEL_MXT(i2c);
    uint8_t val = 0xff;
    if (s->reg_addr < MXT_MEM_SIZE) {
        val = s->mem[s->reg_addr];
        /* Reading T5 clears message count and deasserts IRQ */
        if (s->reg_addr == MXT_T5_ADDR + 8) {
            s->mem[MXT_T44_ADDR] = 0;
            s->mem[MXT_T5_ADDR] = 0xff;
            qemu_irq_raise(s->irq);
        }
        s->reg_addr++;
    }
    return val;
}

static int atmel_mxt_send(I2CSlave *i2c, uint8_t data)
{
    AtmelMxtState *s = ATMEL_MXT(i2c);
    if (s->addr_bytes == 0) {
        s->reg_addr = data;
        s->addr_bytes = 1;
    } else if (s->addr_bytes == 1) {
        s->reg_addr |= ((uint16_t)data << 8);
        s->addr_bytes = 2;
    } else {
        if (s->reg_addr < MXT_MEM_SIZE && s->reg_addr >= MXT_T6_ADDR) {
            s->mem[s->reg_addr] = data;
            if (s->reg_addr >= MXT_T100_ADDR &&
                s->reg_addr < MXT_T100_ADDR + 56) {
                mxt_enforce_t100_range(s);
            }
            /* Respond to T6 RESET / BACKUPNV / CALIBRATE / REPORTALL with IRQ */
            if (s->reg_addr == MXT_T6_ADDR && data != 0) {
                s->mem[MXT_T6_ADDR] = 0;
                memset(&s->mem[MXT_T5_ADDR], 0, 10);
                s->mem[MXT_T5_ADDR] = 1;      /* T6 report_id = 1 */
                s->mem[MXT_T5_ADDR + 1] = 0x80; /* RESET status */
                s->mem[MXT_T44_ADDR] = 1;
                qemu_irq_lower(s->irq);
            } else if ((s->reg_addr == MXT_T6_ADDR + 1 ||
                        s->reg_addr == MXT_T6_ADDR + 2 ||
                        s->reg_addr == MXT_T6_ADDR + 3) && data != 0) {
                s->mem[s->reg_addr] = 0;
                memset(&s->mem[MXT_T5_ADDR], 0, 10);
                s->mem[MXT_T5_ADDR] = 1;      /* T6 report_id = 1 */
                s->mem[MXT_T5_ADDR + 1] = 0x00; /* Done / CRC report */
                s->mem[MXT_T5_ADDR + 2] = s->mem[MXT_TABLE_END + 0];
                s->mem[MXT_T5_ADDR + 3] = s->mem[MXT_TABLE_END + 1];
                s->mem[MXT_T5_ADDR + 4] = s->mem[MXT_TABLE_END + 2];
                s->mem[MXT_T44_ADDR] = 1;
                qemu_irq_lower(s->irq);
            }
        }
        s->reg_addr++;
    }
    return 0;
}

static void mxt_input_event(DeviceState *dev, QemuConsole *src,
                            QemuInputEvent *evt)
{
    AtmelMxtState *s = ATMEL_MXT(dev);
    if (evt->type == INPUT_EVENT_KIND_ABS) {
        const InputMoveEvent *move = &evt->abs;
        int32_t v = (int32_t)move->value;
        if (v < 0) v = 0;
        if (v > 0x7fff) v = 0x7fff;
        if (move->axis == INPUT_AXIS_X) {
            s->cur_x = (v * (MXT_WIDTH - 1)) / 0x7fff;
            s->dirty = true;
        } else if (move->axis == INPUT_AXIS_Y) {
            s->cur_y = (v * (MXT_HEIGHT - 1)) / 0x7fff;
            s->dirty = true;
        }
    } else if (evt->type == INPUT_EVENT_KIND_BTN) {
        const InputBtnEvent *btn = &evt->btn;
        if (btn->button == INPUT_BUTTON_LEFT) {
            s->touching = btn->down;
            s->dirty = true;
        }
    }
}

static void mxt_input_sync(DeviceState *dev)
{
    AtmelMxtState *s = ATMEL_MXT(dev);
    if (s->dirty) {
        s->dirty = false;
        mxt_push_touch_msg(s);
    }
}

static const QemuInputHandler mxt_input_handler = {
    .name  = "Atmel maXTouch Touchscreen",
    .mask  = INPUT_EVENT_MASK_BTN | INPUT_EVENT_MASK_ABS,
    .event = mxt_input_event,
    .sync  = mxt_input_sync,
};

static void atmel_mxt_realize(DeviceState *dev, Error **errp)
{
    AtmelMxtState *s = ATMEL_MXT(dev);
    qdev_init_gpio_out_named(dev, &s->irq, "irq", 1);
    qemu_irq_raise(s->irq); /* active-low idle high */
    mxt_init_info_block(s);
    s->input_handler = qemu_input_handler_register(dev, &mxt_input_handler);
    qemu_input_handler_activate(s->input_handler);
}

static void atmel_mxt_reset_hold(Object *obj, ResetType type)
{
    AtmelMxtState *s = ATMEL_MXT(obj);
    mxt_init_info_block(s);
    s->addr_bytes = 0;
    s->reg_addr = 0;
    s->touching = false;
    s->prev_touching = false;
    s->dirty = false;
}

static void atmel_mxt_reset_exit(Object *obj, ResetType type)
{
    AtmelMxtState *s = ATMEL_MXT(obj);
    /* Raise active-low IRQ in exit phase (after imx_gpio_reset zeros psr in hold) */
    qemu_irq_raise(s->irq);
}

static int atmel_mxt_post_load(void *opaque, int version_id)
{
    AtmelMxtState *s = ATMEL_MXT(opaque);
    qemu_set_irq(s->irq, s->mem[MXT_T44_ADDR] ? 0 : 1);
    return 0;
}

static const VMStateDescription vmstate_atmel_mxt = {
    .name = TYPE_ATMEL_MXT,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = atmel_mxt_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, AtmelMxtState),
        VMSTATE_UINT8_ARRAY(mem, AtmelMxtState, MXT_MEM_SIZE),
        VMSTATE_UINT16(reg_addr, AtmelMxtState),
        VMSTATE_UINT8(addr_bytes, AtmelMxtState),
        VMSTATE_INT32(cur_x, AtmelMxtState),
        VMSTATE_INT32(cur_y, AtmelMxtState),
        VMSTATE_BOOL(touching, AtmelMxtState),
        VMSTATE_BOOL(prev_touching, AtmelMxtState),
        VMSTATE_BOOL(dirty, AtmelMxtState),
        VMSTATE_END_OF_LIST()
    }
};

static void atmel_mxt_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    dc->realize = atmel_mxt_realize;
    dc->vmsd = &vmstate_atmel_mxt;
    rc->phases.hold = atmel_mxt_reset_hold;
    rc->phases.exit = atmel_mxt_reset_exit;
    k->event = atmel_mxt_event;
    k->recv = atmel_mxt_recv;
    k->send = atmel_mxt_send;
}

static const TypeInfo atmel_mxt_info = {
    .name = TYPE_ATMEL_MXT,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(AtmelMxtState),
    .class_init = atmel_mxt_class_init,
};

static void atmel_mxt_register_types(void)
{
    type_register_static(&atmel_mxt_info);
}

type_init(atmel_mxt_register_types)
