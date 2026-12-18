/*
 * Renesas RH850 Vehicle Interface Processor (VIP) Bridge for VW RCD 330
 *
 * Bridges the i.MX6 SoC SPI IPCL link (libHAL.so / opt/vgw) to a co-simulated
 * Renesas RH850/F1L QEMU instance running stock vipImage.bin:
 *  - Forwards SPI/MMIO IPCL frames bidirectionally over the RH850 bridge socket
 *  - Translates host control-panel commands into RH850 hardware stimuli
 *    (RSCFD CAN/BAP frames, RLIN30 EOL frames, GPIO lines, ADCA0 battery ADC,
 *    rotary volume interrupts, and RIIC0 TEF6638/SAF775x tuner overrides)
 *  - Drives i.MX6 hardware-direct peripherals (faceplate /dev/event0 hardkeys,
 *    tuner quadrature encoder GPIOs, and ALPS C210 Bluetooth UART5)
 *
 * This code is licensed under the GPL, version 2 or later.
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/cutils.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "chardev/char-fe.h"
#include "system/memory.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/misc/rcd330_alps_bt.h"
#include "hw/misc/rcd330_mqb_bap.h"
#include "hw/misc/rcd330_vip_bridge.h"
#include "hw/ssi/ssi.h"
#include "migration/vmstate.h"
#include "qemu/module.h"
#include "qemu/timer.h"

#define TYPE_RCD330_VIP "rcd330-vip"
OBJECT_DECLARE_SIMPLE_TYPE(Rcd330VipState, RCD330_VIP)

#define IPCL_MAX_FRAME      1024
#define VIP_QUEUE_CAP       128
#define EOL_QUEUE_CAP       16
#define EOL_MAX_PAYLOAD     120

typedef struct {
    uint8_t data[IPCL_MAX_FRAME];
    uint16_t len;
} IpclFrame;

typedef struct {
    uint8_t group;
    uint8_t sub;
    uint8_t len;
    uint8_t data[EOL_MAX_PAYLOAD];
} EolFrame;

typedef enum {
    SPI_PHASE_HDR = 0,
    SPI_PHASE_DATA,
    SPI_PHASE_ACK,
} SpiPhase;

typedef enum {
    BRIDGE_ST_IDLE = 0,
    BRIDGE_ST_WAIT_DATA_RESP,
    BRIDGE_ST_WAIT_ACK_SRQ,
    BRIDGE_ST_WAIT_ACK_RESP,
} VipBridgeState;

struct Rcd330VipState {
    SSIPeripheral parent_obj;

    CharFrontend chr;
    qemu_irq srq_irq;
    qemu_irq knob_a_irq;
    qemu_irq knob_b_irq;
    qemu_irq rev_gpio_irq;
    bool knob_a_level;
    bool srq_low;
    int knob_pending_steps;
    QEMUTimer *srq_timer;
    QEMUTimer *knob_timer;
    bool pwr_btn_down;
    uint16_t held_keys_mask;

    /* SPI IPCL transfer state */
    bool cs_active;
    uint32_t phase;
    uint16_t hdr_idx;
    uint8_t hdr_rx[2];
    uint8_t hdr_tx[2];

    uint16_t data_idx;
    uint16_t host_tx_len;
    uint16_t vip_tx_len;
    uint8_t host_rx_buf[IPCL_MAX_FRAME];
    uint8_t vip_tx_buf[IPCL_MAX_FRAME];

    /* Outgoing RH850 -> SoC IPCL frame queue */
    IpclFrame queue[VIP_QUEUE_CAP];
    int q_head;
    int q_tail;
    int q_count;

    /* Control socket line buffer */
    char cmd_buf[4096];
    int cmd_len;
    bool cmd_overflow;

    /* Simulated vehicle environment fed to RH850 via CAN/GPIO/ADC/EOL */
    bool startup_synced;
    uint8_t ign_state;      /* 0=OFF, 1=CL_S, 2=CL_15 */
    uint8_t pwr_off;        /* 0=ON, 1=OFF */
    uint8_t cl_58;          /* Terminal 58 illumination (0=OFF, 1=ON) */
    uint8_t cl_58d;         /* Terminal 58d display backlight PWM (0..100) */
    uint8_t cl_58s;         /* Terminal 58s switch backlight PWM (0..100) */
    uint8_t light_sensor;   /* PQ ambient light sensor (0..253; 254=hold, 255=fault) */
    uint16_t batt_dv;       /* 12V battery voltage in 0.1 V (60..160, default 126) */
    uint8_t rev_gear;       /* 0=forward, 1=reverse */
    uint16_t speed_kmh;
    uint16_t rpm;
    uint8_t fuel_pct;
    int8_t ext_temp_c;
    uint8_t temp_unit_f;    /* 0=C, 1=F */
    uint8_t doors_mask;
    uint8_t lights_mask;
    uint8_t handbrake;
    uint8_t aux_connected;  /* 0=unplugged, 1=plugged */
    uint8_t ecall_mute_pin; /* 0=inactive, 1=active (P8_1 active-low) */
    uint8_t safe_code_locked; /* 0=unlocked, 1=locked */
    uint8_t delivery_mode;  /* 0=normal, 1=transport/delivery */
    uint32_t odometer_km;   /* 20-bit odometer km */
    uint8_t can_lang_valid; /* 0=keep PSS lang, 1=apply can_lang_code */
    uint8_t can_lang_code;  /* CAN cluster language code */

    /* VRM, hardware identity, coding & OPS configuration mirrored to RH850 */
    uint8_t platform;       /* 1=PQ, 2=MQB */
    uint8_t brand;          /* 1=SKODA, 2=VW */
    uint8_t vehicle;        /* PQ: 1..26 (default 0x13=VW370), MQB: 0x32..0x52 */
    uint8_t can_speed;      /* 1=HS (500k), 2=LS (100k) */
    char part_num[12];      /* 11-char ASCII + NUL */
    uint8_t coding[25];
    uint8_t coding_len;     /* 7 for PQ, 25 for MQB */
    uint8_t speakers;       /* 2 or 4 */
    uint8_t eng_mode;       /* Adaptation Ch 50: 0 or 1 */
    uint8_t ops_sensors[4]; /* [front, rear, right, left] */

    /* Startup qdev overrides applied in vip_realize */
    uint8_t prop_platform;
    uint8_t prop_brand;
    uint8_t prop_vehicle;
    uint8_t prop_can_speed;
    uint8_t prop_speakers;
    uint8_t prop_eng_mode;
    char *prop_part_num;
    char *prop_coding_hex;

    /* Tuner RF simulator settings forwarded to RH850 RIIC0 TEF6638/SAF775x */
    uint16_t fm_freq;       /* 10 kHz units (FM) or 1 kHz units (AM) */
    char rds_ps[9];         /* 8-char RDS PS name */
    bool tuner_trace;       /* TUNER_TRACE -> passive EVT TUNERCMD / EVT TUNER */
    bool car_trace;         /* CAR_TRACE -> passive EVT CAR (IPCL 0x0C:0x02) */

    /* Fast MMIO IPCL bridge (0x021fc000) bypassing imx-sdma */
    MemoryRegion mmio;
    uint8_t mmio_tx_buf[IPCL_MAX_FRAME];
    uint16_t mmio_tx_len;
    uint8_t mmio_rx_buf[IPCL_MAX_FRAME];
    uint16_t mmio_rx_len;
    uint16_t mmio_rx_pos;

    /* Virtual /dev/event0 hardkey FIFO (MMIO offset 0x20) */
    uint32_t key_q[64];
    int key_head;
    int key_tail;
    int key_count;

    /* Attached virtual ALPS C210 Bluetooth UART5 backend */
    Chardev *alps_bt;

    /* RH850 co-simulation socket bridge (bridge-chr property) */
    CharFrontend bridge_chr;
    bool bridge_enabled;
    bool bridge_srq_low;
    bool bridge_tx_inflight;
    bool bridge_ready;
    VipBridgeState bridge_state;
    QEMUTimer *bridge_timer;
    QEMUTimer *bridge_can_timer;
    QEMUTimer *bridge_swc_timer;
    QEMUTimer *bridge_eol_timer;
    QEMUTimer *bridge_bap_timer;
    MqbBapState mqb_bap;
    uint8_t bridge_swc_cnt;
    uint8_t bridge_boot_phase;
    bool bridge_mqb_restarted;
    bool bridge_ops_active;
    uint8_t bridge_popup_mode;  /* 0=off, 1=OPS, 3=RVC, 5=RVC+OPS */
    uint8_t bridge_ops_ack_pending;
    uint8_t bridge_ops_dist[4];
    uint8_t can_time_year;  /* years since 2000 (0..127) */
    uint8_t can_time_month; /* 1..12 */
    uint8_t can_time_day;   /* 1..31 */
    uint8_t can_time_hour;  /* 0..23 */
    uint8_t can_time_min;   /* 0..59 */
    uint8_t can_time_sec;   /* 0..59 */
    uint8_t time_24h;       /* 0=24h, 1=12h */
    uint8_t bridge_rx_accum[sizeof(VipBridgeHdr) + VIP_BRIDGE_MAX_PAYLOAD];
    size_t bridge_rx_len;
    IpclFrame bridge_tx_q[VIP_QUEUE_CAP];
    int bridge_tx_head;
    int bridge_tx_tail;
    int bridge_tx_count;

    /* Paced RLIN30 EOL TX queue (1 frame / 150 ms so RH850 never drops bursts) */
    EolFrame bridge_eol_q[EOL_QUEUE_CAP];
    int bridge_eol_head;
    int bridge_eol_tail;
    int bridge_eol_count;
};

MemoryRegion *rcd330_vip_mmio(DeviceState *dev);

static uint16_t ipcl_crc16(const uint8_t *buf, size_t len)
{
    /* CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) verified in libHAL.so & RH850 */
    uint16_t crc = 0xffff;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)buf[i] << 8;
        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

static void vip_notify_host(Rcd330VipState *s, const char *msg)
{
    if (qemu_chr_fe_backend_connected(&s->chr)) {
        qemu_chr_fe_write_all(&s->chr, (const uint8_t *)msg, strlen(msg));
    }
}

static void vip_notify_hex_evt(Rcd330VipState *s, const char *prefix,
                               const uint8_t *data, size_t len)
{
    if (!qemu_chr_fe_backend_connected(&s->chr) || !data || len == 0) {
        return;
    }
    g_autoptr(GString) line = g_string_new(prefix);
    for (size_t i = 0; i < len; i++) {
        g_string_append_printf(line, "%02x", data[i]);
    }
    g_string_append_c(line, '\n');
    vip_notify_host(s, line->str);
}

static void vip_pulse_srq(Rcd330VipState *s)
{
    if (!s->srq_low) {
        s->srq_low = true;
        qemu_irq_lower(s->srq_irq);
    }
    timer_mod(s->srq_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000000);
}

static void vip_srq_timer_cb(void *opaque)
{
    Rcd330VipState *s = RCD330_VIP(opaque);
    if (s->srq_low) {
        s->srq_low = false;
        qemu_irq_raise(s->srq_irq);
    }
    if (s->q_count > 0) {
        timer_mod(s->srq_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 2000000);
    }
}

static bool vip_is_ops_enabled(const Rcd330VipState *s)
{
    return s->ops_sensors[0] > 0 || s->ops_sensors[1] > 0 ||
           s->ops_sensors[2] > 0 || s->ops_sensors[3] > 0;
}

static bool vip_is_rvc_coded(const Rcd330VipState *s)
{
    if (s->platform == 2) {
        return (s->coding[19] & 0x10u) != 0;
    }
    return (s->coding[3] & 0x40u) != 0;
}

static void vip_bridge_enqueue_rx_frame(Rcd330VipState *s,
                                        const uint8_t *buf, uint16_t len)
{
    if (len < 6 || len > IPCL_MAX_FRAME) {
        return;
    }
    if (s->q_count >= VIP_QUEUE_CAP) {
        /* Evict oldest unread pre-boot/stale frame so fresh replies are never lost */
        s->q_head = (s->q_head + 1) % VIP_QUEUE_CAP;
        s->q_count--;
    }
    IpclFrame *f = &s->queue[s->q_tail];
    memcpy(f->data, buf, len);
    f->len = len;
    s->q_tail = (s->q_tail + 1) % VIP_QUEUE_CAP;
    s->q_count++;
    vip_pulse_srq(s);
}

/* Queue a host notification for explicit controls missing from the PQ VIP. */
static void vip_queue_ipcl(Rcd330VipState *s, uint8_t grp, uint8_t sub,
                                const uint8_t *payload, uint16_t plen)
{
    uint8_t frame[IPCL_MAX_FRAME];
    uint16_t sub_len;
    uint16_t total;
    uint16_t crc;

    if (plen + 8 > IPCL_MAX_FRAME) {
        return;
    }
    sub_len = (uint16_t)(4 + plen);
    total = (uint16_t)(2 + sub_len + 2);
    frame[0] = (uint8_t)((total >> 8) & 0xffu);
    frame[1] = (uint8_t)(total & 0xffu);
    frame[2] = (uint8_t)((sub_len >> 8) & 0xffu);
    frame[3] = (uint8_t)(sub_len & 0xffu);
    frame[4] = grp;
    frame[5] = sub;
    if (plen > 0 && payload) {
        memcpy(&frame[6], payload, plen);
    }
    crc = ipcl_crc16(frame, (size_t)(6 + plen));
    frame[6 + plen] = (uint8_t)((crc >> 8) & 0xffu);
    frame[7 + plen] = (uint8_t)(crc & 0xffu);
    if (s->tuner_trace && grp == 0x05 && sub == 0x00 && plen > 0 && payload) {
        vip_notify_hex_evt(s, "EVT TUNER ", payload, plen);
    }
    vip_bridge_enqueue_rx_frame(s, frame, total);
}

/* =========================================================================
 * RH850 Co-Simulation Socket Bridge
 * ========================================================================= */

static void vip_bridge_send_raw(Rcd330VipState *s, uint8_t type, uint8_t flags,
                                const uint8_t *payload, uint16_t len)
{
    uint8_t frame[sizeof(VipBridgeHdr) + VIP_BRIDGE_MAX_PAYLOAD];
    VipBridgeHdr hdr;

    if (!s->bridge_enabled || !qemu_chr_fe_backend_open(&s->bridge_chr) ||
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
    qemu_chr_fe_write_all(&s->bridge_chr, frame, sizeof(hdr) + len);
}

static void vip_bridge_send_can_rx(Rcd330VipState *s, uint32_t can_id,
                                   const uint8_t *data, uint8_t dlc)
{
    uint8_t pkt[5 + 8];

    if (!s->bridge_enabled || !qemu_chr_fe_backend_open(&s->bridge_chr)) {
        return;
    }
    if (dlc > 8) {
        dlc = 8;
    }
    stl_le_p(pkt, can_id & 0x1fffffffu);
    pkt[4] = dlc;
    if (dlc > 0 && data) {
        memcpy(pkt + 5, data, dlc);
    }
    vip_bridge_send_raw(s, VIP_BRIDGE_CAN_RX, 0, pkt, (uint16_t)(5 + dlc));
}

static void vip_bridge_send_adc(Rcd330VipState *s, uint8_t ch, uint16_t counts)
{
    uint8_t pkt[3];

    if (!s->bridge_enabled || !qemu_chr_fe_backend_open(&s->bridge_chr)) {
        return;
    }
    pkt[0] = ch;
    stw_le_p(pkt + 1, counts & 0x0fffu);
    vip_bridge_send_raw(s, VIP_BRIDGE_ADC_SET, 0, pkt, sizeof(pkt));
}

static void vip_bridge_send_gpio_in(Rcd330VipState *s, uint8_t group,
                                    uint8_t bit, bool level)
{
    uint8_t pkt[3] = { group, bit, level ? 1 : 0 };

    if (!s->bridge_enabled || !qemu_chr_fe_backend_open(&s->bridge_chr)) {
        return;
    }
    vip_bridge_send_raw(s, VIP_BRIDGE_GPIO_IN, 0, pkt, sizeof(pkt));
}

static void vip_bridge_send_vol_step(Rcd330VipState *s, int8_t steps)
{
    uint8_t pkt = (uint8_t)steps;

    if (!s->bridge_enabled || !qemu_chr_fe_backend_open(&s->bridge_chr) ||
        steps == 0) {
        return;
    }
    vip_bridge_send_raw(s, VIP_BRIDGE_VOL_STEP, 0, &pkt, 1);
}

static void vip_bridge_send_uart_rx(Rcd330VipState *s, uint8_t ch,
                                    const uint8_t *data, uint16_t len)
{
    uint8_t pkt[1 + 128];

    if (!s->bridge_enabled || !qemu_chr_fe_backend_open(&s->bridge_chr) ||
        !data || len == 0 || len > 128) {
        return;
    }
    pkt[0] = ch;
    memcpy(pkt + 1, data, len);
    vip_bridge_send_raw(s, VIP_BRIDGE_UART_RX, 0, pkt, (uint16_t)(1 + len));
}

static void vip_bridge_emit_eol_now(Rcd330VipState *s, const EolFrame *e)
{
    /* RH850 RLIN30 EOL UART frame (vipImage.bin 0x26110 + 0x25dee + 0x25e1c):
     *   [0xFF, len, group, sub, data[0..len-1], sum8(bytes 0..3+len)]
     * Runs native EOL handler (updates RAM + DataFlash + IPCL broadcast). */
    uint8_t frame[4 + EOL_MAX_PAYLOAD + 1];
    uint8_t sum = 0;

    if (e->len > EOL_MAX_PAYLOAD) {
        return;
    }
    frame[0] = 0xff;
    frame[1] = e->len;
    frame[2] = e->group;
    frame[3] = e->sub;
    if (e->len > 0) {
        memcpy(frame + 4, e->data, e->len);
    }
    for (size_t i = 0; i < (size_t)(4 + e->len); i++) {
        sum = (uint8_t)(sum + frame[i]);
    }
    frame[4 + e->len] = sum;
    vip_bridge_send_uart_rx(s, 0, frame, (uint16_t)(5 + e->len));
}

static void vip_bridge_eol_timer_cb(void *opaque)
{
    Rcd330VipState *s = RCD330_VIP(opaque);

    if (!s->bridge_enabled || !qemu_chr_fe_backend_open(&s->bridge_chr) ||
        s->bridge_eol_count <= 0) {
        return;
    }
    EolFrame e = s->bridge_eol_q[s->bridge_eol_head];
    s->bridge_eol_head = (s->bridge_eol_head + 1) % EOL_QUEUE_CAP;
    s->bridge_eol_count--;
    vip_bridge_emit_eol_now(s, &e);
    if (s->bridge_eol_timer) {
        timer_mod(s->bridge_eol_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 150);
    }
}

static void vip_bridge_send_eol(Rcd330VipState *s, uint8_t group, uint8_t sub,
                                const uint8_t *data, uint8_t len)
{
    if (!s->bridge_enabled || len > EOL_MAX_PAYLOAD) {
        return;
    }
    if (s->bridge_eol_count >= EOL_QUEUE_CAP) {
        /* Evict oldest queued EOL frame so latest GUI updates are never lost */
        s->bridge_eol_head = (s->bridge_eol_head + 1) % EOL_QUEUE_CAP;
        s->bridge_eol_count--;
    }
    EolFrame *e = &s->bridge_eol_q[s->bridge_eol_tail];
    e->group = group;
    e->sub = sub;
    e->len = len;
    if (len > 0 && data) {
        memcpy(e->data, data, len);
    }
    s->bridge_eol_tail = (s->bridge_eol_tail + 1) % EOL_QUEUE_CAP;
    s->bridge_eol_count++;

    if (s->bridge_eol_timer && !timer_pending(s->bridge_eol_timer) &&
        qemu_chr_fe_backend_open(&s->bridge_chr)) {
        /* Drain first frame immediately if idle, spacing subsequent frames 150 ms */
        EolFrame first = s->bridge_eol_q[s->bridge_eol_head];
        s->bridge_eol_head = (s->bridge_eol_head + 1) % EOL_QUEUE_CAP;
        s->bridge_eol_count--;
        vip_bridge_emit_eol_now(s, &first);
        timer_mod(s->bridge_eol_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 150);
    }
}

static void vip_bridge_send_tuner_set(Rcd330VipState *s)
{
    /* Payload: LE u16 freq, u8 band, u8 signal_lvl, char rds_ps[8] */
    uint8_t pkt[12];

    if (!s->bridge_enabled || !qemu_chr_fe_backend_open(&s->bridge_chr)) {
        return;
    }
    memset(pkt, ' ', sizeof(pkt));
    stw_le_p(pkt, s->fm_freq);
    pkt[2] = (s->fm_freq < 2000) ? 1 : 0;
    pkt[3] = 0x55; /* strong locked TEF6638/SAF775x signal (>= 0x40) */
    size_t ps_len = strnlen(s->rds_ps, 8);
    if (ps_len > 0) {
        memcpy(pkt + 4, s->rds_ps, ps_len);
    }
    vip_bridge_send_raw(s, VIP_BRIDGE_TUNER_SET, 0, pkt, sizeof(pkt));
}

static uint32_t vip_bridge_ops_can_id(const Rcd330VipState *s)
{
    return (s->platform == 2) ? 0x17330a10u : 0x6dau;
}

static void vip_bridge_push_mqb_bap_adp(Rcd330VipState *s)
{
    /* MQB RLIN30 EOL [0x03, 0x55] (bytes 0..31) & [0x03, 0x57] (bytes 32..63):
     * _Adp_Car_Function_List_Bap_0B3D[0..63] enabling all 24 Car/Assist BAP
     * LSGs (plus 0x0A OPS when enabled; 0x2D External Amp stays 0xFC). */
    if (!s->bridge_enabled || s->platform != 2) {
        return;
    }
    uint8_t lo[32], hi[32];
    mqb_bap_fill_0b3d(vip_is_ops_enabled(s), lo, hi);
    vip_bridge_send_eol(s, 0x03, 0x55, lo, sizeof(lo));
    vip_bridge_send_eol(s, 0x03, 0x57, hi, sizeof(hi));
}

static void vip_bridge_push_mqb_carmenu_adp(Rcd330VipState *s)
{
    /* MQB RLIN30 EOL [0x03, 0x53] (60 B, 5532 0x49fc2 -> 0x27bd6):
     * _Adp_Car_Function_Adaptations_Gen2_0B3C:
     * all 26 Car menu slots enabled (0x07; byte 2 gated by ops_enabled). */
    if (!s->bridge_enabled || s->platform != 2) {
        return;
    }
    uint8_t adp_0b3c[60];
    mqb_bap_fill_0b3c(vip_is_ops_enabled(s), adp_0b3c);
    vip_bridge_send_eol(s, 0x03, 0x53, adp_0b3c, sizeof(adp_0b3c));
}

static void vip_bridge_push_mqb_mfl_adp(Rcd330VipState *s)
{
    /* MQB RLIN30 EOL [0x03, 0x59] (8 B, 5532 0x49fc2 -> 0x283c0):
     * _Adp_Car_Function_List_Can_0B5B:
     * low nibble != 0 enables MFL steering wheel controls (0x3e32a). */
    if (!s->bridge_enabled || s->platform != 2) {
        return;
    }
    static const uint8_t mfl_adp[8] = {
        0xf1, 0xf0, 0xf0, 0xf0, 0xf0, 0xf0, 0xf0, 0xf0
    };
    vip_bridge_send_eol(s, 0x03, 0x59, mfl_adp, sizeof(mfl_adp));
}

static void vip_bridge_push_mqb_appconnect_adp(Rcd330VipState *s)
{
    /* MQB RLIN30 EOL [0x03, 0x5D] (2 B -> _Adp_Vehicle_Cfg_22AD bytes 7..8):
     *   byte7 bit6 = CarLife, bit7 = Android Auto
     *   byte8 bit0 = CarPlay, bit5 = MirrorLink
     * ROW VIP (SW5515 0x28390) rejects (byte7 & 0x40), allowing Android Auto;
     * CN VIP (5532 0x2836e / 8599 0x5836a) rejects (byte7 & 0x80), allowing CarLife.
     * Sending both via the paced EOL queue ensures ROW accepts [0x80, 0x21] (ignoring
     * [0x40, 0x21]) and CN accepts [0x40, 0x21] (ignoring [0x80, 0x21]). */
    if (!s->bridge_enabled || s->platform != 2) {
        return;
    }
    static const uint8_t row_22ad[2] = { 0x80, 0x21 };
    static const uint8_t cn_22ad[2]  = { 0x40, 0x21 };
    vip_bridge_send_eol(s, 0x03, 0x5d, row_22ad, sizeof(row_22ad));
    vip_bridge_send_eol(s, 0x03, 0x5d, cn_22ad, sizeof(cn_22ad));
}

static void vip_bridge_push_rvc_coding(Rcd330VipState *s)
{
    /* MQB RLIN30 EOL [0x01, 0x11] / [0x01, 0x12] (5532 0x49c7e / 8599 0x79ec6):
     * immediately sets/clears MQB coding[19] bit 4 (RVC-Low) in RAM + DataFlash
     * before UDS ClearDTC restarts BAP PDC. PQ uses coding[3] via 0x03:0x0F.
     * Its 0x01:0x11 command opens the camera preview instead. */
    if (!s->bridge_enabled || s->platform != 2) {
        return;
    }
    vip_bridge_send_eol(s, 0x01, vip_is_rvc_coded(s) ? 0x11u : 0x12u, NULL, 0);
}

static void vip_bridge_push_mqb_safecode_bypass(Rcd330VipState *s)
{
    /* MQB ROW RLIN30 EOL [0x01, 0x0C] (SW5515_MQB 0x4a47a -> 0x54360
     * _sc_eol_unlock_screen): when DataFlash block 0x29 is unprogrammed
     * (DFA_read == 2) and HMI startup completed (0xfede9038 == 1), sets
     * _sc_screen_unlocked_flag = 1 and emits IPCL 0x06:0x0C [0x01, 0x00]
     * (unlocked) so ROW MQB boots past SafeCode (ShowPage 232). Safely a
     * no-op on CN MQB VIPs (case 0x0c: break;). */
    if (!s->bridge_enabled || s->platform != 2 || s->safe_code_locked) {
        return;
    }
    vip_bridge_send_eol(s, 0x01, 0x0cu, NULL, 0);
}

static void vip_bridge_send_can_ign(Rcd330VipState *s)
{
    if (s->platform == 2) {
        /* MQB NMH_Gateway 0x1B000010 (29-bit, dlc=8):
         * Keeps MQB Network Management active so IL_RX_EN (0xFEE016A6 & 0x0C)
         * never drops to 0 (BusSleep), which otherwise blocks ALL 33 standard
         * CAN RX handles (0x3C0, 0x3DA, 0x3DB, 0x3DC, 0x5F0, 0x663, ...). */
        static const uint8_t nmh[8] = {
            0x10, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
        };
        /* MQB Klemmen_Status_01 0x3C0 (dlc=3): b2 bit0=ZAS_Kl_S, bit1=ZAS_Kl_15 */
        uint8_t kl[3] = {
            0x00, 0x00,
            (uint8_t)(((s->ign_state >= 1) ? 0x01u : 0u) |
                      ((s->ign_state >= 2) ? 0x02u : 0u)),
        };
        /* MQB Systeminfo_01 0x585 (dlc=3):
         *   b1 bit1=SI_T_Mode (transport/delivery), bit3=SI_NWDF_gueltig
         *   b2=0x00 -> all CAN/BAP buses active (5532 0x3d382) */
        uint8_t sysinfo[3] = {
            0x00,
            (uint8_t)((s->delivery_mode ? 0x02u : 0x00u) | 0x08u),
            0x00,
        };
        /* MQB Motor_14 0x3BE (dlc=6): b2 bit3 (0x08) drives 5532 0x3e518 -> IPCL 0x06:0x04[2] */
        uint8_t m14[6] = {
            0x00, 0x00, (uint8_t)(s->cl_58 ? 0x08u : 0x00u), 0x00, 0x00, 0x00
        };
        vip_bridge_send_can_rx(s, 0x1b000010u, nmh, sizeof(nmh));
        vip_bridge_send_can_rx(s, 0x3c0, kl, sizeof(kl));
        vip_bridge_send_can_rx(s, 0x585, sysinfo, sizeof(sysinfo));
        vip_bridge_send_can_rx(s, 0x3be, m14, sizeof(m14));
        /* MQB Kombi_02 0x6B7 (dlc=8):
         *   b0 = filtered outside temp (0.5 C, -50 offset)
         *   b3 = 0x01 signals instrument cluster connected
         *   (KBI_Kilometerstand != 0x1FFFD -> vnim_cluster_connect_indicate = 1)
         *   so ROW MQB safecode.obj enables EOL bypass [0x01, 0x1C]. */
        uint8_t kombi2[8] = {
            (uint8_t)((s->ext_temp_c + 50) * 2),
            0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00,
        };
        vip_bridge_send_can_rx(s, 0x6b7, kombi2, sizeof(kombi2));
        /* MQB Personalization CAN gate 0x16A9540A (bit 3 = 1 -> enabled) */
        static const uint8_t perso[8] = {
            0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
        };
        vip_bridge_send_can_rx(s, 0x16a9540au, perso, sizeof(perso));
        return;
    }
    /* PQ35 ZAS 0x575 (dlc=1 -> 0xfee01114): b0 bit0=CL_S, bit1=CL_15, bit3=CL_58 */
    uint8_t zas = (uint8_t)(((s->ign_state >= 1) ? 0x01u : 0u) |
                            ((s->ign_state >= 2) ? 0x02u : 0u) |
                            (s->cl_58 ? 0x08u : 0u));
    vip_bridge_send_can_rx(s, 0x575, &zas, 1);
}

static void vip_bridge_send_can_bsg(Rcd330VipState *s)
{
    if (s->platform == 2) {
        /* MQB Gateway_72 0x3DB (dlc=5):
         *   b2 bit4=FL, bit5=FR; b3 bit0=RL, bit2=RR, bit6=Trunk;
         *   b4 bit6=BCM1_RFahrlicht_Fzg_Anf (reverse gear -> IPCL 0x06:0x08) */
        uint8_t gw72[5] = {
            0x00, 0x00,
            (uint8_t)(((s->doors_mask & 1) ? 0x10u : 0u) |
                      ((s->doors_mask & 2) ? 0x20u : 0u)),
            (uint8_t)(((s->doors_mask & 4) ? 0x01u : 0u) |
                      ((s->doors_mask & 8) ? 0x04u : 0u) |
                      ((s->doors_mask & 16) ? 0x40u : 0u)),
            (uint8_t)(s->rev_gear ? 0x40u : 0x00u),
        };
        vip_bridge_send_can_rx(s, 0x3db, gw72, sizeof(gw72));
        return;
    }
    /* PQ35 BSG 0x470 (dlc=2 -> 0xfee01118..1119):
     * b0 bit5=REV; b1 bit0=RR, bit1=RL, bit2=FL, bit3=FR, bit5=Trunk */
    uint8_t bsg[2] = {
        (uint8_t)(s->rev_gear ? 0x20u : 0x00u),
        (uint8_t)(((s->doors_mask & 8) ? 0x01u : 0u) |
                  ((s->doors_mask & 4) ? 0x02u : 0u) |
                  ((s->doors_mask & 1) ? 0x04u : 0u) |
                  ((s->doors_mask & 2) ? 0x08u : 0u) |
                  ((s->doors_mask & 16) ? 0x20u : 0u)),
    };
    vip_bridge_send_can_rx(s, 0x470, bsg, sizeof(bsg));
}

static void vip_bridge_send_can_dim(Rcd330VipState *s)
{
    if (s->platform == 2) {
        /* MQB Dimmung_01 0x5F0 (dlc=2):
         *   b0 = DI_KL_58xd (0..100), b1[6:0] = DI_KL_58xs (0..100),
         *   b1 bit7 = DI_Display_Nachtdesign (night mode) */
        uint8_t dim[2] = {
            (uint8_t)MIN((int)s->cl_58d, 100),
            (uint8_t)((MIN((int)s->cl_58s, 100) & 0x7fu) |
                      (s->cl_58 ? 0x80u : 0x00u)),
        };
        vip_bridge_send_can_rx(s, 0x5f0, dim, sizeof(dim));
        return;
    }
    /* PQ35 Dimming 0x635 (dlc=3 -> 0xfee0111c..111e):
     * b0 = cl_58d & 0x7f (bit7=0 valid, !=0 means CL58 on), b1 = cl_58s, b2 = light */
    uint8_t dim[3] = {
        (uint8_t)(s->cl_58d & 0x7fu),
        s->cl_58s,
        s->light_sensor,
    };
    vip_bridge_send_can_rx(s, 0x635, dim, sizeof(dim));
}

static void vip_bridge_send_can_kombi(Rcd330VipState *s)
{
    if (s->platform == 2) {
        /* MQB Gateway_71 0x3DA (dlc=8):
         *   b1 bit4=0 (ESP_QBit_v_Signal valid, 0x3e4dc)
         *   b3..b4 = LE uint16(kmh * 100) (0x52e3a)
         *   b7 bit0 = handbrake/PDC flag (0x3e28e -> IPCL 0x06:0x03) */
        uint32_t raw = (uint32_t)s->speed_kmh * 100u;
        if (raw > 65534u) {
            raw = 65534u;
        }
        uint8_t gw71[8] = {
            0x00, 0x00, 0x00,
            (uint8_t)(raw & 0xffu),
            (uint8_t)((raw >> 8) & 0xffu),
            0x00, 0x00,
            (uint8_t)(s->handbrake ? 0x01u : 0x00u),
        };
        /* MQB Kombi_02 0x6B7 (dlc=8):
         *   b0 = filtered outside temp (0.5 C, -50 offset)
         *   b3 = 0x01 preserves KBI_Kilometerstand cluster-connected flag */
        uint8_t kombi2[8] = {
            (uint8_t)((s->ext_temp_c + 50) * 2),
            0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00,
        };
        vip_bridge_send_can_rx(s, 0x3da, gw71, sizeof(gw71));
        vip_bridge_send_can_rx(s, 0x6b7, kombi2, sizeof(kombi2));
        return;
    }
    /* PQ35 Kombi 0x527 (dlc=8 -> 0xfee01134..113b):
     * 0x44ff2 speed: raw=kmh*100 -> b1=(raw&0x7f)<<1, b2=(raw>>7)&0xff
     * 0x2e83e ext_temp: b5=(temp_c + 50)*2 */
    uint32_t raw = (uint32_t)s->speed_kmh * 100u;
    if (raw > 32767u) {
        raw = 32767u;
    }
    uint8_t kombi[8] = {
        0,
        (uint8_t)((raw & 0x7fu) << 1),
        (uint8_t)((raw >> 7) & 0xffu),
        0,
        0,
        (uint8_t)((s->ext_temp_c + 50) * 2),
        0,
        0,
    };
    vip_bridge_send_can_rx(s, 0x527, kombi, sizeof(kombi));
}

static void vip_bridge_send_can_rpm(Rcd330VipState *s)
{
    if (s->platform == 2) {
        /* MQB Gateway_73 0x3DC (dlc=4):
         *   b0 bit0=0 (valid, 0x3e20e), b2..b3 = LE uint16(rpm * 4) (0x52e14) */
        uint16_t raw = (uint16_t)(s->rpm * 4u);
        uint8_t gw73[4] = {
            0x00, 0x00,
            (uint8_t)(raw & 0xffu),
            (uint8_t)((raw >> 8) & 0xffu),
        };
        vip_bridge_send_can_rx(s, 0x3dc, gw73, sizeof(gw73));
        return;
    }
    /* PQ35 Motor 0x35b (dlc=5 -> 0xfee0113c..1140):
     * 0x4501a rpm: raw=rpm*4 -> b1=raw&0xff, b2=(raw>>8)&0xff */
    uint16_t raw = (uint16_t)(s->rpm * 4u);
    uint8_t rpm[5] = {
        0,
        (uint8_t)(raw & 0xffu),
        (uint8_t)((raw >> 8) & 0xffu),
        0,
        0,
    };
    vip_bridge_send_can_rx(s, 0x35b, rpm, sizeof(rpm));
}

static void vip_bridge_send_can_handbrake(Rcd330VipState *s)
{
    if (s->platform == 2) {
        /* MQB handbrake lives in Gateway_71 0x3DA byte 7 bit 0 */
        vip_bridge_send_can_kombi(s);
        return;
    }
    /* PQ35 Kombi 0x497 (dlc=8 -> 0xfee011b8): 0x2e892 b2 bit7=handbrake */
    uint8_t hb[8] = {
        0, 0, (uint8_t)(s->handbrake ? 0x80u : 0x00u), 0, 0, 0, 0, 0
    };
    vip_bridge_send_can_rx(s, 0x497, hb, sizeof(hb));
}

static void vip_bridge_send_can_units(Rcd330VipState *s)
{
    if (s->platform == 2) {
        /* MQB Einheiten_01 0x643 (dlc=3):
         *   b0 bit7=time_12h (0x3e26a), bit6=temp_unit_f (0x3e27e)
         *   b2 = KBI_Einheit_Sprache */
        uint8_t units[3] = {
            (uint8_t)((s->time_24h ? 0x80u : 0x00u) |
                      (s->temp_unit_f ? 0x40u : 0x00u)),
            0x00,
            s->can_lang_valid ? s->can_lang_code : 0x00u,
        };
        vip_bridge_send_can_rx(s, 0x643, units, sizeof(units));
        return;
    }
    /* PQ35 0x60e (dlc=2 -> 0xfee01124): b0 bit1=temp_unit_f, bit7=time_12h */
    uint8_t units[2] = {
        (uint8_t)((s->temp_unit_f ? 0x02u : 0x00u) |
                  (s->time_24h ? 0x80u : 0x00u)),
        0,
    };
    vip_bridge_send_can_rx(s, 0x60e, units, sizeof(units));
}

static void vip_bridge_send_can_lang(Rcd330VipState *s)
{
    if (s->platform == 2) {
        /* MQB cluster language lives in Einheiten_01 0x643 byte 2 */
        vip_bridge_send_can_units(s);
        return;
    }
    /* PQ35 0x653 (dlc=4 -> 0xfee01128..112b): 0x2e5d0 b0 bit7=valid, 0x2e5e0 b1=lang */
    uint8_t lang[4] = {
        (uint8_t)(s->can_lang_valid ? 0x80u : 0x00u),
        s->can_lang_code,
        0,
        0,
    };
    vip_bridge_send_can_rx(s, 0x653, lang, sizeof(lang));
}

static void vip_bridge_send_can_odo_time(Rcd330VipState *s)
{
    /* PQ35 0x65d / MQB Diagnose_01 0x6b2 (identical 8-byte layout):
     * odo20 (b1..b3[3:0]), yr7, mo4, dy5, hr5, mn6, sc6, b7 bit7=0 valid */
    uint32_t odo = s->odometer_km & 0xfffffu;
    uint8_t yr = s->can_time_year & 0x7fu;
    uint8_t mo = s->can_time_month & 0x0fu;
    uint8_t dy = s->can_time_day & 0x1fu;
    uint8_t hr = s->can_time_hour & 0x1fu;
    uint8_t mn = s->can_time_min & 0x3fu;
    uint8_t sc = s->can_time_sec & 0x3fu;
    uint8_t pkt[8] = {
        0x00,
        (uint8_t)(odo & 0xffu),
        (uint8_t)((odo >> 8) & 0xffu),
        (uint8_t)(((odo >> 16) & 0x0fu) | ((yr & 0x0fu) << 4)),
        (uint8_t)(((yr >> 4) & 0x07u) | ((mo & 0x0fu) << 3) | ((dy & 0x01u) << 7)),
        (uint8_t)(((dy >> 1) & 0x0fu) | ((hr & 0x0fu) << 4)),
        (uint8_t)(((hr >> 4) & 0x01u) | ((mn & 0x3fu) << 1) | ((sc & 0x01u) << 7)),
        (uint8_t)((sc >> 1) & 0x1fu),
    };
    vip_bridge_send_can_rx(s, (s->platform == 2) ? 0x6b2u : 0x65du,
                           pkt, sizeof(pkt));
}

static void vip_bridge_send_can_swc(Rcd330VipState *s, uint8_t code)
{
    if (s->platform == 2) {
        /* MQB MFL_Tasten_Kon_01 0x5BF (dlc=4, 5532 0x3e32a):
         *   b0=key code, b2[3:0]=thumbwheel delta, b3[3:0]=3 (Infotainment) */
        uint8_t mqb_code = 0x00;
        switch (code) {
        case 0x06: mqb_code = 0x10; break; /* VOL+ */
        case 0x07: mqb_code = 0x11; break; /* VOL- */
        case 0x2a: mqb_code = 0x20; break; /* MUTE */
        case 0x02: mqb_code = 0x15; break; /* NEXT / SEEK+ */
        case 0x03: mqb_code = 0x16; break; /* PREV / SEEK- */
        case 0x1a: mqb_code = 0x1c; break; /* PHONE */
        case 0x2b: mqb_code = 0x19; break; /* VOICE */
        default:   mqb_code = 0x00; break; /* release */
        }
        uint8_t swc[4] = { mqb_code, 0x00, 0x00, 0x03 };
        vip_bridge_send_can_rx(s, 0x5bf, swc, sizeof(swc));
        return;
    }
    /* PQ35 MFL 0x5c1 (dlc=4 -> 0xfee01174): 0x2e4da b0=code, b2[3:0]=rolling cnt */
    s->bridge_swc_cnt = (s->bridge_swc_cnt + 1u) & 0x0fu;
    uint8_t swc[4] = { code, 0x00, s->bridge_swc_cnt, 0x00 };
    vip_bridge_send_can_rx(s, 0x5c1, swc, sizeof(swc));
}

static void vip_bridge_swc_timer_cb(void *opaque)
{
    Rcd330VipState *s = RCD330_VIP(opaque);
    if (s->bridge_enabled && qemu_chr_fe_backend_open(&s->bridge_chr)) {
        vip_bridge_send_can_swc(s, 0x00);
    }
}

static void vip_bridge_send_can_bem(Rcd330VipState *s)
{
    if (s->platform == 2) {
        /* MQB BEM_02 0x663 (dlc=6):
         *   b0[2:0] == 2 -> BEM Stage 2 critical shutdown (<= 10.5V)
         *   b0 bit7 (0x80) -> MIB_Stromsparmodus Stage 1 low battery (<= 11.5V) */
        uint8_t bem[6] = {
            (uint8_t)((s->batt_dv <= 105 ? 0x02u : 0x00u) |
                      (s->batt_dv <= 115 ? 0x80u : 0x00u)),
            0x00, 0x00, 0x00, 0x00, 0x00,
        };
        vip_bridge_send_can_rx(s, 0x663, bem, sizeof(bem));
        return;
    }
    /* PQ35 BEM 0x571 (dlc=6 -> 0xfee0110c..1111):
     *   0x2e5fa: b3 bit 6 (0x40) = BEM Stage 2 critical shutdown (<= 10.5V)
     *   0x2e5ea: b5 bit 1 (0x02) = BEM Stage 1 low-battery warning (<= 11.5V) */
    uint8_t bem[6] = {
        (uint8_t)((s->batt_dv - 50) * 2), 0x00, 0x00,
        (uint8_t)(s->batt_dv <= 105 ? 0x40u : 0x00u),
        0x00,
        (uint8_t)(s->batt_dv <= 115 ? 0x02u : 0x00u),
    };
    vip_bridge_send_can_rx(s, 0x571, bem, sizeof(bem));
}

static void vip_bridge_send_can_gw_list(Rcd330VipState *s)
{
    if (s->platform == 2) {
        /* MQB enables BAP LSGs via DataFlash adaptation 0B3D (pushed via EOL on
         * boot/OPS_CFG) and keeps buses active via Systeminfo_01 (0x585). */
        return;
    }
    /* PQ35 Gateway installation list 0x655 (dlc=8 -> 0xfee01190..1197):
     *   0x2e8c0: b2 bit 4 (0x10) = PDC/OPS controller installed -> enables BAP LSG 0x0A */
    uint8_t gw[8] = {
        0x00, 0x00,
        (uint8_t)(vip_is_ops_enabled(s) ? 0x10u : 0x00u),
        0x00, 0x00, 0x00, 0x00, 0x00,
    };
    vip_bridge_send_can_rx(s, 0x655, gw, sizeof(gw));
}

static void vip_bridge_send_can_ops_config(Rcd330VipState *s)
{
    /* Step 1 of BAP PDC (LSG 0x0A, DataSpec 4) handshake on 0x6da (PQ) or 0x17330a10 (MQB) */
    uint8_t cfg[8] = { 0x42, 0x82, 0x03, 0x01, 0x0a, 0x00, 0x04, 0x01 };
    vip_bridge_send_can_gw_list(s);
    vip_bridge_send_can_rx(s, vip_bridge_ops_can_id(s), cfg, sizeof(cfg));
}

static void vip_bridge_send_can_ops_handshake(Rcd330VipState *s)
{
    /* Step 2 of BAP PDC handshake on 0x6da (PQ) or 0x17330a10 (MQB) */
    uint32_t ops_id = vip_bridge_ops_can_id(s);
    uint8_t cfg[8]   = { 0x42, 0x82, 0x03, 0x01, 0x0a, 0x00, 0x04, 0x01 };
    uint8_t fl1[8]   = { 0x80, 0x08, 0x42, 0x83, 0x78, 0x03, 0x3c, 0x00 };
    uint8_t fl2[8]   = { 0xc0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    uint8_t hb[8]    = { 0x42, 0x84, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    uint8_t setup[8] = {
        0x42, 0x8e,
        (uint8_t)MIN((int)s->ops_sensors[0], 4),
        (uint8_t)MIN((int)s->ops_sensors[1], 4),
        (uint8_t)MIN((int)s->ops_sensors[3], 4),
        (uint8_t)MIN((int)s->ops_sensors[2], 4),
        0x00, 0x00,
    };
    uint8_t op[8]    = { 0x42, 0x8f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };

    vip_bridge_send_can_gw_list(s);
    vip_bridge_send_can_rx(s, ops_id, cfg, sizeof(cfg));
    vip_bridge_send_can_rx(s, ops_id, fl1, sizeof(fl1));
    vip_bridge_send_can_rx(s, ops_id, fl2, sizeof(fl2));
    vip_bridge_send_can_rx(s, ops_id, hb, sizeof(hb));
    vip_bridge_send_can_rx(s, ops_id, setup, sizeof(setup));
    vip_bridge_send_can_rx(s, ops_id, op, sizeof(op));
}

static void vip_bridge_send_can_popup(Rcd330VipState *s, uint8_t mode)
{
    /* BAP PDC (LSG 0x0A, DataSpec 4) FctId 0x14/0x15 popup request on
     * 0x6da (PQ) or 0x17330a10 (MQB): mode 0=OFF, 1=OPS, 3=RVC, 5=RVC+OPS. */
    uint32_t ops_id = vip_bridge_ops_can_id(s);
    s->bridge_popup_mode = mode;
    s->bridge_ops_active = (mode != 0);

    uint8_t st_byte = 0x00u;
    if (mode == 1u) {
        st_byte = 0x11u;
    } else if (mode != 0u) {
        st_byte = 0x21u;
    }
    uint8_t st[8]  = { 0x42, 0x94, mode ? 1u : 0u, 0x00, 0, 0, 0, 0 };
    uint8_t pop[8] = { 0x42, 0x95, st_byte, mode, 0, 0, 0, 0 };
    vip_bridge_send_can_rx(s, ops_id, st, sizeof(st));
    vip_bridge_send_can_rx(s, ops_id, pop, sizeof(pop));
    if (s->bridge_boot_phase >= 7) {
        s->bridge_ops_ack_pending = 1;
    }
}

static void vip_bridge_send_can_ops(Rcd330VipState *s, uint8_t a, uint8_t b,
                                    uint8_t c, uint8_t d)
{
    /* BAP PDC (LSG 0x0A, DataSpec 4) on 0x6da (PQ) or 0x17330a10 (MQB) */
    uint32_t ops_id = vip_bridge_ops_can_id(s);
    bool active = !(a >= 250 && b >= 250 && c >= 250 && d >= 250);
    s->bridge_ops_dist[0] = a;
    s->bridge_ops_dist[1] = b;
    s->bridge_ops_dist[2] = c;
    s->bridge_ops_dist[3] = d;

    uint8_t front[8] = { 0x42, 0x92, a, b, c, d, 0, 0 };
    uint8_t rear[8]  = { 0x42, 0x93, a, b, c, d, 0, 0 };
    vip_bridge_send_can_rx(s, ops_id, front, sizeof(front));
    vip_bridge_send_can_rx(s, ops_id, rear, sizeof(rear));
    vip_bridge_send_can_popup(s, active ? 1u : 0u);
}

static void vip_bridge_send_can_climate(Rcd330VipState *s, uint8_t fl, uint8_t fr,
                                        uint8_t fan, uint8_t mode)
{
    /* BAP Climate/HVAC (LSG 0x01) on 0x6d6 (PQ) or 0x17330110 (MQB) */
    uint8_t clim[8] = { 0x40, (uint8_t)(0x40u | 0x10u), fl, fr, fan, mode, 0, 0 };
    vip_bridge_send_can_rx(s, (s->platform == 2) ? 0x17330110u : 0x6d6u,
                           clim, sizeof(clim));
}

static void vip_bridge_send_can_mfa(Rcd330VipState *s, uint16_t spd, uint16_t cons,
                                    uint16_t range_km, uint32_t trip_km)
{
    /* BAP MFA on 0x6d8 (PQ LSG 0x07) or 0x17330f10 (MQB LSG 0x0F) */
    uint32_t mfa_id = (s->platform == 2) ? 0x17330f10u : 0x6d8u;
    uint8_t lsg_hi = (s->platform == 2) ? 0x43u : 0x41u;
    uint8_t mfa1[8] = {
        lsg_hi, (uint8_t)(0xc0u | 0x10u),
        (uint8_t)(range_km & 0xffu), (uint8_t)((range_km >> 8) & 0xffu),
        (uint8_t)(cons & 0xffu), (uint8_t)((cons >> 8) & 0xffu),
        (uint8_t)(spd & 0xffu), (uint8_t)((spd >> 8) & 0xffu),
    };
    uint8_t mfa2[8] = {
        lsg_hi, (uint8_t)(0xc0u | 0x11u),
        (uint8_t)(trip_km & 0xffu), (uint8_t)((trip_km >> 8) & 0xffu),
        (uint8_t)((trip_km >> 16) & 0xffu), 0, 0, 0,
    };
    vip_bridge_send_can_rx(s, mfa_id, mfa1, sizeof(mfa1));
    vip_bridge_send_can_rx(s, mfa_id, mfa2, sizeof(mfa2));
}

static void vip_bridge_push_coding(Rcd330VipState *s, bool live);
static void vip_bridge_push_engmode(Rcd330VipState *s);

static void vip_mqb_bap_can_send_cb(void *opaque, uint32_t can_id,
                                    const uint8_t *data, uint8_t dlc)
{
    Rcd330VipState *s = RCD330_VIP(opaque);
    vip_bridge_send_can_rx(s, can_id, data, dlc);
}

static void vip_mqb_bap_clock_sync_cb(void *opaque, uint8_t year_2k,
                                      uint8_t month, uint8_t day,
                                      uint8_t hour, uint8_t min, uint8_t sec)
{
    Rcd330VipState *s = RCD330_VIP(opaque);
    s->can_time_year = year_2k;
    s->can_time_month = month;
    s->can_time_day = day;
    s->can_time_hour = hour;
    s->can_time_min = min;
    s->can_time_sec = sec;
    vip_bridge_send_can_odo_time(s);
}

static void vip_bridge_bap_arm(Rcd330VipState *s)
{
    if (s->bridge_bap_timer && s->mqb_bap.outbox_count > 0 &&
        !timer_pending(s->bridge_bap_timer)) {
        timer_mod(s->bridge_bap_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 10);
    }
}

static void vip_bridge_bap_timer_cb(void *opaque)
{
    Rcd330VipState *s = RCD330_VIP(opaque);
    if (!s->bridge_enabled || !qemu_chr_fe_backend_open(&s->bridge_chr) ||
        s->platform != 2) {
        return;
    }
    mqb_bap_drain_outbox(&s->mqb_bap, 8);
    if (s->mqb_bap.outbox_count > 0) {
        timer_mod(s->bridge_bap_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 10);
    }
}

static void vip_bridge_handle_can_tx(Rcd330VipState *s, uint32_t can_id,
                                     const uint8_t *data, uint8_t dlc)
{
    if (s->platform != 2) {
        return;
    }
    if (mqb_bap_on_can_tx(&s->mqb_bap, can_id, data, dlc)) {
        vip_bridge_bap_arm(s);
    }
}

static void vip_bridge_can_timer_cb(void *opaque)
{
    Rcd330VipState *s = RCD330_VIP(opaque);

    if (!s->bridge_enabled || !qemu_chr_fe_backend_open(&s->bridge_chr)) {
        return;
    }
    /* Periodic CAN keepalive keeps RH850 NMH / CL_15, exterior temp, doors/rev,
     * dimming, BEM, and GW PDC alive without hitting RH850's CAN RX timeouts.
     * On cold boot (retained RAM == 0), stock RH850 enters PWR_STATE_OFF_USER
     * on CL_15 until a short P0_6 power button press transitions it to RUN. */
    if (s->bridge_boot_phase == 0) {
        vip_bridge_send_can_ign(s);
        s->bridge_boot_phase = 1;
        timer_mod(s->bridge_can_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 500);
        return;
    }
    if (s->bridge_boot_phase == 1) {
        vip_bridge_send_can_ign(s);
        if (!s->pwr_off && s->ign_state >= 1 && !s->pwr_btn_down) {
            vip_bridge_send_gpio_in(s, 0, 6, false);
            s->bridge_boot_phase = 2;
            timer_mod(s->bridge_can_timer,
                      qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 120);
            return;
        }
        s->bridge_boot_phase = 3;
    } else if (s->bridge_boot_phase == 2) {
        if (!s->pwr_btn_down) {
            vip_bridge_send_gpio_in(s, 0, 6, true);
        }
        s->bridge_boot_phase = 3;
    } else if (s->bridge_boot_phase == 3 && !s->bridge_ready) {
        /* Keep waking the MCU while waiting for the first IPCL handshake. */
        vip_bridge_send_can_ign(s);
    } else if (s->bridge_boot_phase == 3) {
        vip_bridge_send_can_ign(s);
        vip_bridge_send_can_gw_list(s);
        if (s->platform == 2) {
            vip_bridge_push_rvc_coding(s);
            vip_bridge_push_mqb_bap_adp(s);
        }
        vip_bridge_push_coding(s, false);
        s->bridge_boot_phase = 4;
    } else if (s->bridge_boot_phase == 4) {
        vip_bridge_send_can_ign(s);
        vip_bridge_send_can_gw_list(s);
        if (s->platform == 2) {
            if (s->bridge_eol_count > 0 || timer_pending(s->bridge_eol_timer)) {
                /* Wait for 0B3D[0..63] EOL frames to land before ClearDTC */
                timer_mod(s->bridge_can_timer,
                          qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 200);
                return;
            }
            if (!s->bridge_mqb_restarted) {
                /* UDS ClearDiagnosticInformation (0x14 FF FF FF) on MQB 5F CAN
                 * 0x773 runs 0x5f2aa (4-tick delay -> BAP_Stop() -> 0x6d2ac(0)
                 * -> 0x6d382 -> 0x88116(1) while BAP is STOPPED -> BAP_Start()),
                 * cleanly latching RVC coding & 0B3D without resetting MCU. */
                static const uint8_t uds_clear_dtc[8] = {
                    0x04, 0x14, 0xff, 0xff, 0xff, 0x00, 0x00, 0x00
                };
                s->bridge_mqb_restarted = true;
                vip_bridge_send_can_rx(s, 0x773, uds_clear_dtc,
                                       sizeof(uds_clear_dtc));
                s->bridge_boot_phase = 5;
                timer_mod(s->bridge_can_timer,
                          qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 1000);
                return;
            }
        } else {
            if (s->eng_mode) {
                vip_bridge_push_engmode(s);
            }
            if (vip_is_ops_enabled(s)) {
                vip_bridge_send_can_ops_config(s);
            }
        }
        s->bridge_boot_phase = 5;
    } else if (s->bridge_boot_phase == 5) {
        vip_bridge_send_can_ign(s);
        vip_bridge_send_can_gw_list(s);
        if (s->platform == 2) {
            vip_bridge_push_mqb_mfl_adp(s);
            if (vip_is_ops_enabled(s)) {
                vip_bridge_send_can_ops_config(s);
            }
        } else if (vip_is_ops_enabled(s)) {
            vip_bridge_send_can_ops_handshake(s);
        }
        s->bridge_boot_phase = 6;
    } else if (s->bridge_boot_phase == 6) {
        vip_bridge_send_can_ign(s);
        vip_bridge_send_can_gw_list(s);
        if (s->platform == 2) {
            vip_bridge_push_mqb_carmenu_adp(s);
            vip_bridge_push_mqb_appconnect_adp(s);
            vip_bridge_push_mqb_safecode_bypass(s);
            if (vip_is_ops_enabled(s)) {
                vip_bridge_send_can_ops_handshake(s);
            }
            mqb_bap_start_all(&s->mqb_bap);
            vip_bridge_bap_arm(s);
            s->bridge_boot_phase = 11;
        } else {
            if (vip_is_ops_enabled(s) && !s->bridge_ops_active) {
                vip_bridge_send_can_ops(s, 255, 255, 255, 255);
            }
            s->bridge_boot_phase = 7;
        }
    } else if (s->bridge_boot_phase == 11) {
        /* MQB Step 3: populate cached BAP OPS FctIds 500 ms after FunctionList */
        vip_bridge_send_can_ign(s);
        if (vip_is_ops_enabled(s) && !s->bridge_ops_active) {
            vip_bridge_send_can_ops(s, 255, 255, 255, 255);
        }
        s->bridge_boot_phase = 7;
    } else {
        /* Steady-state 500 ms CAN refresh (0x65d/0x6b2 TIME stays on-change-only) */
        if ((s->bridge_boot_phase == 7 && s->startup_synced) ||
            s->bridge_boot_phase == 8) {
            vip_bridge_push_coding(s, false);
            s->bridge_boot_phase = 9;
        } else if (s->bridge_boot_phase == 9) {
            if (s->platform == 2) {
                vip_bridge_push_mqb_bap_adp(s);
                vip_bridge_push_mqb_carmenu_adp(s);
                vip_bridge_push_mqb_appconnect_adp(s);
                vip_bridge_push_mqb_safecode_bypass(s);
                s->bridge_boot_phase = 12;
            } else {
                if (s->eng_mode) {
                    vip_bridge_push_engmode(s);
                }
                s->bridge_boot_phase = 10;
            }
        } else if (s->bridge_boot_phase == 12) {
            if (s->eng_mode) {
                vip_bridge_push_engmode(s);
            }
            s->bridge_boot_phase = 10;
        }
        if (s->bridge_ops_ack_pending > 0) {
            /* Confirm BAP FctId 0x15 Status (0x42, 0x95) before periodic CAN burst:
             *   OPS (mode 1): [0x11, 0x01] -> 0x9a682 emits CarIfPopupCmd_Acknowledge 1
             *   RVC (mode 3): [0x21, 0x03] (hi nibble 2 so 0x9a682 calls 0x889ca -> 3!)
             *   OFF (mode 0): [0x00, 0x00] -> CarIfPopupCmd_Acknowledge 0 */
            uint8_t st_byte = 0x00u;
            if (s->bridge_popup_mode == 1u) {
                st_byte = 0x11u;
            } else if (s->bridge_popup_mode != 0u) {
                st_byte = 0x21u;
            }
            uint8_t ack[8] = {
                0x42, 0x95, st_byte, s->bridge_popup_mode, 0, 0, 0, 0,
            };
            s->bridge_ops_ack_pending--;
            vip_bridge_send_can_rx(s, vip_bridge_ops_can_id(s),
                                   ack, sizeof(ack));
        }
        vip_bridge_send_can_ign(s);
        vip_bridge_send_can_kombi(s);
        vip_bridge_send_can_bsg(s);
        vip_bridge_send_can_dim(s);
        vip_bridge_send_can_rpm(s);
        vip_bridge_send_can_handbrake(s);
        vip_bridge_send_can_bem(s);
        vip_bridge_send_can_gw_list(s);
        vip_bridge_send_can_lang(s);
        vip_bridge_send_can_units(s);
        if (s->platform == 2) {
            mqb_bap_tick_500ms(&s->mqb_bap, s->speed_kmh, s->rpm,
                               s->ext_temp_c);
            vip_bridge_bap_arm(s);
        }
    }

    timer_mod(s->bridge_can_timer,
              qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 500);
}

static void vip_bridge_arm_watchdog(Rcd330VipState *s)
{
    if (s->bridge_timer) {
        timer_mod(s->bridge_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 250);
    }
}

static const uint8_t ipcl_ack[] = { 0x00, 0x05, 0x01, 0x23, 0x48 };

static void vip_bridge_start_data(Rcd330VipState *s);

static void vip_bridge_watchdog_cb(void *opaque)
{
    Rcd330VipState *s = RCD330_VIP(opaque);

    if (s->bridge_state != BRIDGE_ST_IDLE) {
        qemu_log_mask(LOG_GUEST_ERROR, "rcd330-vip: SPI timeout in state %d\n",
                      s->bridge_state);
        s->bridge_state = BRIDGE_ST_IDLE;
        s->bridge_tx_inflight = false;
        if (s->bridge_srq_low) {
            vip_bridge_start_data(s);
        }
    }
}

static void vip_bridge_start_data(Rcd330VipState *s)
{
    static const uint8_t zero_hdr[2] = { 0x00, 0x00 };

    if (!s->bridge_enabled || !qemu_chr_fe_backend_open(&s->bridge_chr) ||
        s->bridge_state != BRIDGE_ST_IDLE) {
        return;
    }

    s->bridge_srq_low = false;
    s->bridge_state = BRIDGE_ST_WAIT_DATA_RESP;
    vip_bridge_arm_watchdog(s);

    if (s->bridge_tx_count > 0) {
        const IpclFrame *f = &s->bridge_tx_q[s->bridge_tx_head];
        s->bridge_tx_inflight = true;
        vip_bridge_send_raw(s, VIP_BRIDGE_SPI_REQ, VIP_BRIDGE_FLAG_AUTO_LEN,
                            f->data, f->len);
    } else {
        s->bridge_tx_inflight = false;
        vip_bridge_send_raw(s, VIP_BRIDGE_SPI_REQ, VIP_BRIDGE_FLAG_AUTO_LEN,
                            zero_hdr, sizeof(zero_hdr));
    }
}

static void vip_bridge_start_ack(Rcd330VipState *s)
{
    if (!s->bridge_enabled || !qemu_chr_fe_backend_open(&s->bridge_chr) ||
        s->bridge_state != BRIDGE_ST_WAIT_ACK_SRQ) {
        return;
    }

    s->bridge_srq_low = false;
    s->bridge_state = BRIDGE_ST_WAIT_ACK_RESP;
    vip_bridge_arm_watchdog(s);
    vip_bridge_send_raw(s, VIP_BRIDGE_SPI_REQ, 0, ipcl_ack, sizeof(ipcl_ack));
}

static void vip_bridge_enqueue_tx(Rcd330VipState *s,
                                  const uint8_t *buf, uint16_t len)
{
    if (!s->bridge_enabled || len < 6 || len > IPCL_MAX_FRAME) {
        return;
    }
    if (s->bridge_tx_count >= VIP_QUEUE_CAP) {
        if (s->bridge_tx_inflight) {
            return;
        }
        s->bridge_tx_head = (s->bridge_tx_head + 1) % VIP_QUEUE_CAP;
        s->bridge_tx_count--;
    }
    IpclFrame *f = &s->bridge_tx_q[s->bridge_tx_tail];
    memcpy(f->data, buf, len);
    f->len = len;
    s->bridge_tx_tail = (s->bridge_tx_tail + 1) % VIP_QUEUE_CAP;
    s->bridge_tx_count++;

    if (s->bridge_state == BRIDGE_ST_IDLE && s->bridge_srq_low) {
        vip_bridge_start_data(s);
    }
}

static void vip_bridge_send_ipcl(Rcd330VipState *s, uint8_t grp, uint8_t sub,
                                 const uint8_t *payload, uint16_t plen)
{
    uint8_t frame[IPCL_MAX_FRAME];
    uint16_t sub_len;
    uint16_t total;
    uint16_t crc;

    if (!s->bridge_enabled || plen + 8 > IPCL_MAX_FRAME) {
        return;
    }
    sub_len = (uint16_t)(4 + plen);
    total = (uint16_t)(2 + sub_len + 2);
    frame[0] = (uint8_t)((total >> 8) & 0xffu);
    frame[1] = (uint8_t)(total & 0xffu);
    frame[2] = (uint8_t)((sub_len >> 8) & 0xffu);
    frame[3] = (uint8_t)(sub_len & 0xffu);
    frame[4] = grp;
    frame[5] = sub;
    if (plen > 0 && payload) {
        memcpy(&frame[6], payload, plen);
    }
    crc = ipcl_crc16(frame, (size_t)(6 + plen));
    frame[6 + plen] = (uint8_t)((crc >> 8) & 0xffu);
    frame[7 + plen] = (uint8_t)(crc & 0xffu);
    vip_bridge_enqueue_tx(s, frame, total);
}

static void vip_bridge_push_coding(Rcd330VipState *s, bool live)
{
    if (!s->bridge_enabled) {
        return;
    }
    if (s->platform == 2) {
        /* MQB RH850 RLIN30 EOL [0x03, 0x51, coding[0..24]]:
         * validates 25-byte MQB coding, writes DataFlash, broadcasts IPCL 0x07:0x01.
         * (Initial RVC bit latching is handled at boot phase 0 via [0x01, 0x11/0x12]
         * before UDS ClearDTC; do not re-trigger [0x01, 0x11] here after boot as
         * SW5515_MQB treats it as an EOL RVC preview request.) */
        if (s->coding_len < 25) {
            return;
        }
        vip_bridge_send_eol(s, 0x03, 0x51, s->coding, 25);
        return;
    }
    /* Native PQ RH850 RLIN30 EOL [0x03, 0x0F, coding[0..6]]:
     * validates PQ coding, updates RAM, writes DataFlash 0xB7, broadcasts IPCL */
    if (s->coding_len < 7) {
        return;
    }
    if (live || s->startup_synced) {
        vip_bridge_send_eol(s, 0x03, 0x0f, s->coding, 7);
    }
    vip_bridge_send_can_gw_list(s);

    uint8_t c8[3] = {
        0x08,
        (uint8_t)((s->coding[3] & 0x40u) ? 1 : 0),
        (uint8_t)(s->coding[6] & 0x3fu),
    };
    vip_bridge_send_ipcl(s, 0x0e, 0x01, c8, sizeof(c8));
}

static void vip_bridge_push_vrm(Rcd330VipState *s)
{
    if (!s->bridge_enabled) {
        return;
    }
    /* EOL [0x03, 0x03, part_num[11]] updates DataFlash 0xB1 + live RAM */
    vip_bridge_send_eol(s, 0x03, 0x03, (const uint8_t *)s->part_num, 11);

    uint8_t set_veh[3] = { 0x07, 0x00, s->vehicle };
    uint8_t set_pn[2 + 11] = { 0x07, 0x01 };
    uint8_t df_b3[6 + 11] = { 0x05, 0x03, 0x00, 0xb3, 0x00, 0x0b };
    memcpy(set_pn + 2, s->part_num, 11);
    memcpy(df_b3 + 6, s->part_num, 11);
    vip_bridge_send_ipcl(s, 0x0e, 0x01, set_veh, sizeof(set_veh));
    vip_bridge_send_ipcl(s, 0x0e, 0x01, set_pn, sizeof(set_pn));
    vip_bridge_send_ipcl(s, 0x0e, 0x01, df_b3, sizeof(df_b3));
}

static void vip_bridge_push_engmode(Rcd330VipState *s)
{
    if (!s->bridge_enabled) {
        return;
    }
    /* Native RH850 RLIN30 EOL [0x03, 0x5B, eng_mode]:
     * updates live RAM, writes DataFlash 0xCF, broadcasts IPCL 0x07:0x01 */
    uint8_t em = s->eng_mode ? 1 : 0;
    vip_bridge_send_eol(s, 0x03, 0x5b, &em, 1);
}

static void vip_bridge_snoop_host_tx(Rcd330VipState *s,
                                     const uint8_t *body, uint16_t body_len);

static void vip_bridge_handle_spi_resp(Rcd330VipState *s,
                                       const uint8_t *payload, uint16_t plen)
{
    if (s->bridge_timer) {
        timer_del(s->bridge_timer);
    }

    if (s->bridge_state == BRIDGE_ST_WAIT_DATA_RESP) {
        bool is_ack = (plen >= 5 && (payload[0] & 0x0fu) == 0x00 &&
                       payload[1] == 0x05 && payload[2] == 0x01);
        if (is_ack) {
            s->bridge_tx_inflight = false;
            s->bridge_state = BRIDGE_ST_IDLE;
            if (s->bridge_srq_low) {
                vip_bridge_start_data(s);
            }
            return;
        }

        if (plen >= 6) {
            uint16_t vlen = ((uint16_t)(payload[0] & 0x0fu) << 8) | payload[1];
            if (vlen >= 6 && vlen <= plen && vlen <= IPCL_MAX_FRAME) {
                /* Auto-detect PQ (1) vs MQB (2) from RH850's VRM platform byte */
                uint16_t off = 2;
                while (off + 4 <= vlen - 2) {
                    uint16_t mlen = ((uint16_t)payload[off] << 8) |
                                    payload[off + 1];
                    if (mlen < 4 || off + mlen > vlen - 2) {
                        break;
                    }
                    if (s->tuner_trace && payload[off + 2] == 0x05 &&
                        payload[off + 3] == 0x00 && mlen > 4) {
                        vip_notify_hex_evt(s, "EVT TUNER ",
                                           payload + off + 4,
                                           (size_t)(mlen - 4));
                    }
                    if (s->car_trace && payload[off + 2] == 0x0c &&
                        payload[off + 3] == 0x02 && mlen > 4) {
                        vip_notify_hex_evt(s, "EVT CAR ",
                                           payload + off + 4,
                                           (size_t)(mlen - 4));
                    }
                    if (mlen >= 6 && payload[off + 2] == 0x0e &&
                        payload[off + 3] == 0x02 && payload[off + 4] == 0x02) {
                        uint8_t plat = payload[off + 5];
                        if ((plat == 1 || plat == 2) && s->platform != plat) {
                            s->platform = plat;
                            if (plat == 2 && s->coding_len != 25) {
                                static const uint8_t def_mqb[25] = {
                                    0x02, 0x73, 0, 0, 0, 0, 0, 0,
                                    0, 0, 0, 0, 0, 0, 0, 0,
                                    0x2f, 0x00, 0x18, 0x10, 0, 0, 0, 0, 0,
                                };
                                memcpy(s->coding, def_mqb, sizeof(def_mqb));
                                s->coding_len = sizeof(def_mqb);
                            }
                            if (s->bridge_boot_phase >= 4) {
                                s->bridge_boot_phase = 3;
                            }
                        }
                    }
                    off += mlen;
                }
                vip_bridge_enqueue_rx_frame(s, payload, vlen);
            }
        }

        s->bridge_state = BRIDGE_ST_WAIT_ACK_SRQ;
        vip_bridge_arm_watchdog(s);
        if (s->bridge_srq_low) {
            vip_bridge_start_ack(s);
        }
        return;
    }

    if (s->bridge_state == BRIDGE_ST_WAIT_ACK_RESP) {
        /* Stock spi_ipcl_communication retries unless all five bytes match. */
        if (plen == sizeof(ipcl_ack) && !memcmp(payload, ipcl_ack, plen)) {
            s->bridge_ready = true;
            if (s->bridge_tx_inflight && s->bridge_tx_count > 0) {
                const IpclFrame *f = &s->bridge_tx_q[s->bridge_tx_head];
                if (f->len >= 6 && f->len <= IPCL_MAX_FRAME) {
                    vip_bridge_snoop_host_tx(s, f->data + 2, f->len - 4);
                }
                s->bridge_tx_head = (s->bridge_tx_head + 1) % VIP_QUEUE_CAP;
                s->bridge_tx_count--;
            }
        }
        s->bridge_tx_inflight = false;
        s->bridge_state = BRIDGE_ST_IDLE;
        if (s->bridge_srq_low) {
            vip_bridge_start_data(s);
        }
    }
}

static void vip_bridge_feed_bytes(Rcd330VipState *s, const uint8_t *buf,
                                  size_t size)
{
    size_t off = 0;

    while (off < size) {
        size_t space = sizeof(s->bridge_rx_accum) - s->bridge_rx_len;
        size_t chunk = MIN(size - off, space);
        memcpy(s->bridge_rx_accum + s->bridge_rx_len, buf + off, chunk);
        s->bridge_rx_len += chunk;
        off += chunk;

        while (s->bridge_rx_len >= sizeof(VipBridgeHdr)) {
            uint32_t magic = ldl_le_p(s->bridge_rx_accum);
            uint8_t mtype = s->bridge_rx_accum[4];
            uint16_t plen = lduw_le_p(s->bridge_rx_accum + 6);
            size_t frame_len;

            if (magic != VIP_BRIDGE_MAGIC || plen > VIP_BRIDGE_MAX_PAYLOAD) {
                qemu_log_mask(LOG_GUEST_ERROR,
                              "rcd330-vip: invalid bridge header "
                              "(magic=0x%08x len=%u), resetting stream\n",
                              magic, plen);
                s->bridge_rx_len = 0;
                break;
            }

            frame_len = sizeof(VipBridgeHdr) + plen;
            if (s->bridge_rx_len < frame_len) {
                break;
            }

            const uint8_t *payload = s->bridge_rx_accum + sizeof(VipBridgeHdr);
            switch (mtype) {
            case VIP_BRIDGE_SPI_RESP:
                vip_bridge_handle_spi_resp(s, payload, plen);
                break;
            case VIP_BRIDGE_GPIO_SRQ:
                if (plen >= 1) {
                    bool low = (payload[0] == 0);
                    s->bridge_srq_low = low;
                    if (low) {
                        if (s->bridge_state == BRIDGE_ST_IDLE) {
                            vip_bridge_start_data(s);
                        } else if (s->bridge_state == BRIDGE_ST_WAIT_ACK_SRQ) {
                            vip_bridge_start_ack(s);
                        }
                    }
                }
                break;
            case VIP_BRIDGE_GPIO_REV:
                if (plen >= 1) {
                    s->rev_gear = (payload[0] == 0) ? 1 : 0;
                    qemu_set_irq(s->rev_gpio_irq, payload[0] ? 1 : 0);
                }
                break;
            case VIP_BRIDGE_CAN_TX:
                if (plen >= 5) {
                    uint32_t can_id = ldl_le_p(payload);
                    uint8_t dlc = payload[4];
                    if (dlc > 8) {
                        dlc = 8;
                    }
                    if ((size_t)(5 + dlc) <= plen) {
                        vip_bridge_handle_can_tx(s, can_id, payload + 5, dlc);
                    }
                }
                break;
            default:
                break;
            }

            if (s->bridge_rx_len > frame_len) {
                memmove(s->bridge_rx_accum, s->bridge_rx_accum + frame_len,
                        s->bridge_rx_len - frame_len);
            }
            s->bridge_rx_len -= frame_len;
        }
    }
}

static int vip_bridge_can_receive(void *opaque)
{
    Rcd330VipState *s = RCD330_VIP(opaque);
    return (int)(sizeof(s->bridge_rx_accum) - s->bridge_rx_len);
}

static void vip_bridge_receive(void *opaque, const uint8_t *buf, int size)
{
    Rcd330VipState *s = RCD330_VIP(opaque);
    if (size > 0) {
        vip_bridge_feed_bytes(s, buf, (size_t)size);
    }
}

static void vip_bridge_event(void *opaque, QEMUChrEvent event)
{
    Rcd330VipState *s = RCD330_VIP(opaque);
    if (event == CHR_EVENT_OPENED || event == CHR_EVENT_CLOSED) {
        if (s->bridge_timer) {
            timer_del(s->bridge_timer);
        }
        if (s->bridge_can_timer) {
            timer_del(s->bridge_can_timer);
        }
        if (s->bridge_swc_timer) {
            timer_del(s->bridge_swc_timer);
        }
        if (s->bridge_eol_timer) {
            timer_del(s->bridge_eol_timer);
        }
        if (s->bridge_bap_timer) {
            timer_del(s->bridge_bap_timer);
        }
        mqb_bap_reset(&s->mqb_bap);
        s->bridge_rx_len = 0;
        s->bridge_state = BRIDGE_ST_IDLE;
        s->bridge_tx_inflight = false;
        s->bridge_srq_low = false;
        s->bridge_ready = false;
        s->bridge_boot_phase = 0;
        s->bridge_mqb_restarted = false;
        s->bridge_ops_active = false;
        s->bridge_popup_mode = 0;
        s->bridge_ops_ack_pending = 0;
        s->bridge_eol_head = 0;
        s->bridge_eol_tail = 0;
        s->bridge_eol_count = 0;
        if (event == CHR_EVENT_OPENED && s->bridge_can_timer) {
            timer_mod(s->bridge_can_timer,
                      qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 200);
        }
    }
}

static void vip_bridge_snoop_host_tx(Rcd330VipState *s,
                                     const uint8_t *body, uint16_t body_len)
{
    /* Passive protocol observer for RH850 timing synchronization (never injects
     * synthetic VIP IPCL frames — all responses come strictly from RH850). */
    uint16_t off = 0;

    while (off + 4 <= body_len) {
        uint16_t mlen = ((uint16_t)body[off] << 8) | body[off + 1];
        if (mlen < 4 || off + mlen > body_len) {
            break;
        }
        if (mlen >= 5) {
            uint8_t grp = body[off + 2];
            uint8_t sub = body[off + 3];
            uint8_t cmd = body[off + 4];
            if (s->tuner_trace && grp == 0x05 && sub == 0x01) {
                vip_notify_hex_evt(s, "EVT TUNERCMD ",
                                   body + off + 4, (size_t)(mlen - 4));
            }
            if (grp == 0x01 && sub == 0x03 && cmd == 0x04) {
                /* pa_host_start_complete (5624 0x14ee8) enables EOL coding.
                 * The earlier CarIf 0x57 request does not set this flag. */
                s->startup_synced = true;
                if (s->bridge_boot_phase >= 7) {
                    s->bridge_boot_phase = 8;
                }
            } else if (grp == 0x0c && cmd == 0x49) {
                /* HMI acknowledged CarIfPopupCmd_Request; confirm BAP FctId 0x15
                 * Status on the simulated PDC CAN bus so RH850 emits Ack. */
                s->bridge_ops_ack_pending = 1;
                if (s->bridge_can_timer && s->bridge_boot_phase >= 10) {
                    int64_t now = qemu_clock_get_ms(QEMU_CLOCK_REALTIME);
                    timer_mod_anticipate(s->bridge_can_timer, now + 250);
                }
            }
        }
        off += mlen;
    }
}

/* =========================================================================
 * SPI & MMIO Transport
 * ========================================================================= */

static uint32_t vip_ssi_transfer(SSIPeripheral *dev, uint32_t tx)
{
    Rcd330VipState *s = RCD330_VIP(dev);
    uint8_t rx = 0xff;

    switch (s->phase) {
    case SPI_PHASE_HDR:
        if (s->hdr_idx == 0) {
            if (s->q_count > 0) {
                IpclFrame *f = &s->queue[s->q_head];
                memcpy(s->vip_tx_buf, f->data, f->len);
                s->vip_tx_len = f->len;
                s->q_head = (s->q_head + 1) % VIP_QUEUE_CAP;
                s->q_count--;
            } else {
                s->vip_tx_len = 0;
            }
            s->hdr_tx[0] = (s->vip_tx_len >> 8) & 0xff;
            s->hdr_tx[1] = s->vip_tx_len & 0xff;
        }
        s->hdr_rx[s->hdr_idx] = (uint8_t)tx;
        rx = s->hdr_tx[s->hdr_idx];
        s->hdr_idx++;

        if (s->hdr_idx == 2) {
            s->host_tx_len = ((uint16_t)s->hdr_rx[0] << 8) | s->hdr_rx[1];
            if (s->host_tx_len == 0x0500) {
                s->phase = SPI_PHASE_ACK;
                s->data_idx = 0;
            } else {
                s->phase = SPI_PHASE_DATA;
                s->data_idx = 0;
            }
        }
        break;

    case SPI_PHASE_DATA: {
        uint16_t host_rem = (s->host_tx_len >= 2) ? (s->host_tx_len - 2) : 0;
        uint16_t vip_rem = (s->vip_tx_len >= 2) ? (s->vip_tx_len - 2) : 0;

        if (s->data_idx < host_rem && s->data_idx < IPCL_MAX_FRAME) {
            s->host_rx_buf[s->data_idx] = (uint8_t)tx;
        }
        if (s->data_idx < vip_rem) {
            rx = s->vip_tx_buf[2 + s->data_idx];
        } else {
            rx = 0x00;
        }
        s->data_idx++;

        if (s->data_idx >= host_rem && s->data_idx >= vip_rem) {
            if (host_rem >= 4 && s->bridge_enabled) {
                uint16_t flen = MIN((uint16_t)(host_rem + 2),
                                    (uint16_t)IPCL_MAX_FRAME);
                uint8_t wire[IPCL_MAX_FRAME];
                wire[0] = s->hdr_rx[0];
                wire[1] = s->hdr_rx[1];
                memcpy(wire + 2, s->host_rx_buf, flen - 2);
                vip_bridge_enqueue_tx(s, wire, flen);
            }
            s->phase = SPI_PHASE_HDR;
            s->hdr_idx = 0;
        }
        break;
    }

    case SPI_PHASE_ACK: {
        static const uint8_t ack[3] = { 0x01, 0x23, 0x48 };
        rx = (s->data_idx < 3) ? ack[s->data_idx] : 0x00;
        s->data_idx++;
        if (s->data_idx >= 3) {
            s->phase = SPI_PHASE_HDR;
            s->hdr_idx = 0;
        }
        break;
    }
    }

    return rx;
}

static int vip_ssi_cs(SSIPeripheral *dev, bool select)
{
    Rcd330VipState *s = RCD330_VIP(dev);
    s->cs_active = select;
    if (select) {
        s->phase = SPI_PHASE_HDR;
        s->hdr_idx = 0;
        s->data_idx = 0;
    }
    return 0;
}

/* =========================================================================
 * Hardware-Direct i.MX6 Faceplate Inputs (Hardkeys + Tuner Rotary Encoder)
 * ========================================================================= */

static void vip_enqueue_key(Rcd330VipState *s, uint16_t code, uint8_t value)
{
    if (s->key_count >= 64) {
        return;
    }
    /* Encode as bit31=valid | (code << 8) | value */
    s->key_q[s->key_tail] = 0x80000000u | ((uint32_t)code << 8) | value;
    s->key_tail = (s->key_tail + 1) % 64;
    s->key_count++;
}

/*
 * Exact /dev/event0 EV_KEY codes verified from 5624_vw opt/hmi VKeyDriver (0xaa71c):
 * On PQ + ROW (platform == 1), 0xaa71c remaps 3->5 (PHONE), 4->10 (APP), 5->4 (SETUP).
 * On MQB (platform == 2), codes pass through unmapped: 3=VOICE, 4=SETUP, 5=PHONE, 10=APP.
 */
static uint8_t vip_button_code(const Rcd330VipState *s, const char *name)
{
    if (!strcmp(name, "RADIO"))   return 1;
    if (!strcmp(name, "MEDIA"))   return 2;
    if (!strcmp(name, "TUNE_OK")) return 6;
    if (!strcmp(name, "EJECT"))   return 9;
    if (s->platform == 1) {
        if (!strcmp(name, "PHONE")) return 3;
        if (!strcmp(name, "APP"))   return 4;
        if (!strcmp(name, "SETUP")) return 5;
        if (!strcmp(name, "VOICE")) return 3;
    } else {
        if (!strcmp(name, "VOICE")) return 3;
        if (!strcmp(name, "SETUP")) return 4;
        if (!strcmp(name, "PHONE")) return 5;
        if (!strcmp(name, "APP"))   return 10;
    }
    return 0;
}

static void vip_step_tuner_knob(Rcd330VipState *s, bool up)
{
    bool next_a = !s->knob_a_level;
    bool next_b = up ? !next_a : next_a;
    qemu_set_irq(s->knob_b_irq, next_b ? 1 : 0);
    s->knob_a_level = next_a;
    qemu_set_irq(s->knob_a_irq, next_a ? 1 : 0);
}

static void vip_knob_timer_cb(void *opaque)
{
    Rcd330VipState *s = RCD330_VIP(opaque);
    if (s->knob_pending_steps == 0) {
        return;
    }
    bool up = s->knob_pending_steps > 0;
    vip_step_tuner_knob(s, up);
    s->knob_pending_steps += up ? -1 : 1;
    if (s->knob_pending_steps != 0) {
        timer_mod(s->knob_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 5000000);
    }
}

/* =========================================================================
 * Hex & Coding Parsers
 * ========================================================================= */

static int vip_parse_hex_bytes(const char *hex, uint8_t *out, int max_len)
{
    int count = 0;
    while (*hex && count < max_len) {
        while (*hex == ' ' || *hex == '\t' || *hex == ':') {
            hex++;
        }
        if (!hex[0] || !hex[1]) {
            break;
        }
        int hi = g_ascii_xdigit_value(hex[0]);
        int lo = g_ascii_xdigit_value(hex[1]);
        if (hi < 0 || lo < 0) {
            return -1;
        }
        out[count++] = (uint8_t)((hi << 4) | lo);
        hex += 2;
    }
    return count;
}

static bool vip_parse_hex_frame_bytes(const char *rest, uint8_t *out,
                                      int max_len, int *out_len)
{
    while (*rest == ' ' || *rest == '\t') {
        rest++;
    }
    if (*rest == '\0') {
        *out_len = 0;
        return true;
    }
    int nibs = 0;
    for (const char *p = rest; *p; p++) {
        if (*p == ' ' || *p == '\t' || *p == ':') {
            continue;
        }
        if (g_ascii_xdigit_value(*p) < 0) {
            return false;
        }
        nibs++;
    }
    if ((nibs & 1) != 0 || (nibs / 2) > max_len) {
        return false;
    }
    int plen = vip_parse_hex_bytes(rest, out, max_len);
    if (plen < 0 || plen != nibs / 2) {
        return false;
    }
    *out_len = plen;
    return true;
}

static void vip_set_part_num(Rcd330VipState *s, const char *part)
{
    if (!part || !part[0]) {
        return;
    }
    memset(s->part_num, ' ', 11);
    size_t plen = strlen(part);
    if (plen > 11) {
        plen = 11;
    }
    memcpy(s->part_num, part, plen);
    s->part_num[11] = '\0';
}

static bool vip_validate_pq_coding(const uint8_t b[7])
{
    /* Exact PQ Long Coding validation rules from vipImage.bin FUN_ram_0001f48a */
    uint16_t sum = 0;
    for (int i = 0; i < 7; i++) {
        sum += b[i];
    }
    if (sum == 0 || (b[0] & 0xe0) != 0) {
        return false;
    }
    if (b[1] == 0x02) {
        if (b[2] != 0x00 || b[4] > 0x01) {
            return false;
        }
    } else if (b[1] == 0x00) {
        if (b[2] == 0x02) {
            if (b[4] > 0x02) {
                return false;
            }
        } else if (b[2] == 0x04) {
            if (b[4] > 0x04) {
                return false;
            }
        } else {
            return false;
        }
    } else {
        return false;
    }
    if ((b[3] & 0x9d) != 0 || b[5] != 0x00 || b[6] >= 0x40) {
        return false;
    }
    return true;
}

static int vip_parse_coding_hex(const char *hex, uint8_t out[25])
{
    int nibs = 0;
    for (const char *p = hex; *p; p++) {
        if (*p == ' ' || *p == '\t' || *p == ':') {
            continue;
        }
        if (g_ascii_xdigit_value(*p) < 0) {
            return -1;
        }
        nibs++;
    }
    if ((nibs & 1) != 0) {
        return -1;
    }
    int byte_len = nibs / 2;
    if (byte_len != 7 && byte_len != 25) {
        return -1;
    }
    int n = vip_parse_hex_bytes(hex, out, 25);
    return (n == byte_len) ? n : -1;
}

static void vip_commit_coding_bytes(Rcd330VipState *s, const uint8_t *tmp, int n)
{
    memset(s->coding, 0, sizeof(s->coding));
    memcpy(s->coding, tmp, n);
    s->coding_len = (uint8_t)n;
    if (s->platform == 1 && n >= 7) {
        s->vehicle = s->coding[6] & 0x3f;
        if (s->coding[1] == 0x00 && (s->coding[2] == 2 || s->coding[2] == 4)) {
            s->speakers = s->coding[2];
        }
    }
}

static bool vip_apply_coding_hex(Rcd330VipState *s, const char *hex)
{
    uint8_t tmp[25];
    int n = vip_parse_coding_hex(hex, tmp);
    if (n < 0) {
        return false;
    }
    vip_commit_coding_bytes(s, tmp, n);
    return true;
}

/* =========================================================================
 * Host Control Protocol (GUI -> RH850 Bridge -> Emulated Unit)
 * ========================================================================= */

static bool vip_require_bridge(Rcd330VipState *s)
{
    if (!s->bridge_enabled) {
        vip_notify_host(s, "ERR RH850 bridge not attached\n");
        return false;
    }
    if (!qemu_chr_fe_backend_open(&s->bridge_chr)) {
        vip_notify_host(s, "ERR RH850 bridge disconnected\n");
        return false;
    }
    return true;
}

static void vip_process_cmd(Rcd330VipState *s, const char *line)
{
    char cmd[32] = {0};
    char arg1[64] = {0};
    int a = 0, b = 0, c = 0, d = 0, e = 0, f = 0;

    if (sscanf(line, "BTN %63s %d", arg1, &a) == 2) {
        if (!strcmp(arg1, "POWER")) {
            if (!vip_require_bridge(s)) {
                return;
            }
            /* Active-low P0_6 (falling edge -> RH850 EIINT ch 31) */
            s->bridge_boot_phase = 3;
            s->pwr_btn_down = (a != 0);
            vip_bridge_send_gpio_in(s, 0, 6, a == 0);
        } else if (!strcmp(arg1, "MUTE")) {
            if (!vip_require_bridge(s)) {
                return;
            }
            vip_bridge_send_can_swc(s, a ? 0x2au : 0x00u);
        } else {
            uint8_t code = vip_button_code(s, arg1);
            if (code > 0 && code < 16) {
                uint8_t val = (uint8_t)(a ? 1 : 0);
                if (val) {
                    s->held_keys_mask |= (uint16_t)(1u << code);
                } else {
                    s->held_keys_mask &= (uint16_t)~(1u << code);
                }
                vip_enqueue_key(s, code, val);
            }
        }
        vip_notify_host(s, "OK BTN\n");
    } else if (sscanf(line, "ENC %63s %d", arg1, &a) == 2) {
        if (!strcmp(arg1, "TUNE")) {
            if (a != 0) {
                int steps = (a > 0) ? a : -a;
                if (steps > 8) {
                    steps = 8;
                }
                vip_step_tuner_knob(s, a > 0);
                if (steps > 1) {
                    int rem = (a > 0) ? (steps - 1) : -(steps - 1);
                    s->knob_pending_steps += rem;
                    if (s->knob_pending_steps > 16) {
                        s->knob_pending_steps = 16;
                    }
                    if (s->knob_pending_steps < -16) {
                        s->knob_pending_steps = -16;
                    }
                    timer_mod(s->knob_timer,
                              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 5000000);
                }
            }
        } else {
            if (!vip_require_bridge(s)) {
                return;
            }
            if (a > 64) {
                a = 64;
            }
            if (a < -64) {
                a = -64;
            }
            vip_bridge_send_vol_step(s, (int8_t)a);
        }
        vip_notify_host(s, "OK ENC\n");
    } else if (sscanf(line, "IGN %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        uint8_t prev_ign = s->ign_state;
        if (a < 0) {
            a = 0;
        }
        if (a > 2) {
            a = 2;
        }
        if (a == 0) {
            s->pwr_off = 1;
        } else if (s->ign_state == 0) {
            s->pwr_off = 0;
        }
        s->ign_state = (uint8_t)a;
        vip_bridge_send_can_ign(s);
        /* Rising CL_15 restarts MQB/PQ BAP stack (BAP_Stop -> BAP_Start),
         * resetting LSG 0x0A back to WAIT_FOR_CONFIG; re-handshake OPS. */
        if (s->ign_state >= 2 && prev_ign < 2 && s->bridge_boot_phase >= 7) {
            s->bridge_boot_phase = (s->platform == 2) ? 5 : 4;
        }
        vip_notify_host(s, "OK IGN\n");
    } else if (sscanf(line, "REV %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        bool changed = s->rev_gear != !!a;
        s->rev_gear = !!a;
        vip_bridge_send_can_bsg(s);
        qemu_set_irq(s->rev_gpio_irq, !s->rev_gear);
        if (s->platform == 2) {
            if (vip_is_ops_enabled(s)) {
                if (s->rev_gear) {
                    vip_bridge_send_can_popup(s, vip_is_rvc_coded(s) ? 3u : 1u);
                } else if (s->bridge_popup_mode != 0) {
                    vip_bridge_send_can_popup(s, 0u);
                }
            }
        } else if (changed && vip_is_rvc_coded(s)) {
            /* PQ PDC reports OPS only. Mirror the camera status from
             * 5624 0x2ffae without putting the VIP in EOL preview mode. */
            uint8_t popup[] = { 0x4b, 2, s->rev_gear ? 3 : 0, s->rev_gear };
            vip_queue_ipcl(s, 0x0c, 2, popup, sizeof(popup));
        }
        vip_notify_host(s, "OK REV\n");
    } else if (sscanf(line, "SPEED %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        s->speed_kmh = (uint16_t)a;
        vip_bridge_send_can_kombi(s);
        vip_notify_host(s, "OK SPEED\n");
    } else if (sscanf(line, "RPM %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        s->rpm = (uint16_t)a;
        vip_bridge_send_can_rpm(s);
        vip_notify_host(s, "OK RPM\n");
    } else if (sscanf(line, "FUEL %d", &a) == 1) {
        s->fuel_pct = (uint8_t)a;
        vip_notify_host(s, "OK FUEL\n");
    } else if (sscanf(line, "CL58 %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        if (a <= 0) {
            s->cl_58 = 0;
            s->cl_58d = 0;
            s->cl_58s = 0;
        } else if (a == 1) {
            s->cl_58 = 1;
            s->cl_58d = 100;
            s->cl_58s = 100;
        } else {
            if (a > 100) {
                a = 100;
            }
            s->cl_58 = 1;
            s->cl_58d = (uint8_t)a;
            s->cl_58s = (uint8_t)a;
        }
        vip_bridge_send_can_dim(s);
        vip_bridge_send_can_ign(s);
        vip_notify_host(s, "OK CL58\n");
    } else if (sscanf(line, "CL58D %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        if (a < 0) {
            a = 0;
        }
        if (a > 100) {
            a = 100;
        }
        s->cl_58d = (uint8_t)a;
        s->cl_58 = (s->cl_58d > 0 || s->cl_58s > 0) ? 1 : 0;
        vip_bridge_send_can_dim(s);
        vip_bridge_send_can_ign(s);
        vip_notify_host(s, "OK CL58D\n");
    } else if (sscanf(line, "CL58S %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        if (a < 0) {
            a = 0;
        }
        if (a > 100) {
            a = 100;
        }
        s->cl_58s = (uint8_t)a;
        s->cl_58 = (s->cl_58d > 0 || s->cl_58s > 0) ? 1 : 0;
        vip_bridge_send_can_dim(s);
        vip_bridge_send_can_ign(s);
        vip_notify_host(s, "OK CL58S\n");
    } else if (sscanf(line, "LIGHT %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        if (a < 0) {
            a = 0;
        }
        if (a > 255) {
            a = 255;
        }
        s->light_sensor = (uint8_t)a;
        vip_bridge_send_can_dim(s);
        vip_notify_host(s, "OK LIGHT\n");
    } else if (sscanf(line, "BATT %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        if (a < 60) {
            a = 60;
        }
        if (a > 160) {
            a = 160;
        }
        s->batt_dv = (uint16_t)a;
        /* RH850 ADCA0DR00: mV = (counts * 0x58F2) >> 12 */
        uint16_t counts = (uint16_t)DIV_ROUND_UP(s->batt_dv * 100u << 12, 0x58f2u);
        vip_bridge_send_adc(s, 0, counts);
        vip_bridge_send_gpio_in(s, 8, 0, s->batt_dv >= 75);
        vip_bridge_send_can_bem(s);
        /* Prompt RH850 to emit fresh battery voltage report IPCL 0x08:0x02 [0x8b] */
        uint8_t q[1] = { 0x13 };
        vip_bridge_send_ipcl(s, 0x08, 0x03, q, sizeof(q));
        vip_notify_host(s, "OK BATT\n");
    } else if (sscanf(line, "TEMP %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        if (a < -49) {
            a = -49;
        }
        if (a > 77) {
            a = 77;
        }
        s->ext_temp_c = (int8_t)a;
        vip_bridge_send_can_kombi(s);
        if (s->platform == 2) {
            mqb_bap_set_outside_temp(&s->mqb_bap, s->ext_temp_c,
                                     s->mqb_bap.temp_unit_f);
        }
        vip_notify_host(s, "OK TEMP\n");
    } else if (sscanf(line, "LANG %d %d", &a, &b) == 2) {
        if (!vip_require_bridge(s)) {
            return;
        }
        s->can_lang_valid = a ? 1 : 0;
        s->can_lang_code = (uint8_t)(b & 0xff);
        vip_bridge_send_can_lang(s);
        vip_notify_host(s, "OK LANG\n");
    } else if (sscanf(line, "DOORS %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        s->doors_mask = (uint8_t)a;
        vip_bridge_send_can_bsg(s);
        vip_notify_host(s, "OK DOORS\n");
    } else if (sscanf(line, "HANDBRAKE %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        s->handbrake = (uint8_t)(a ? 1 : 0);
        vip_bridge_send_can_handbrake(s);
        vip_notify_host(s, "OK HANDBRAKE\n");
    } else if (sscanf(line, "LIGHTS %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        s->lights_mask = (uint8_t)a;
        s->handbrake = (uint8_t)(a ? 1 : 0);
        vip_bridge_send_can_handbrake(s);
        vip_notify_host(s, "OK LIGHTS\n");
    } else if (sscanf(line, "OPS_CFG %d %d %d %d", &a, &b, &c, &d) == 4) {
        if (!vip_require_bridge(s)) {
            return;
        }
        bool was_enabled = vip_is_ops_enabled(s);
        s->ops_sensors[0] = (uint8_t)(a & 0xff);
        s->ops_sensors[1] = (uint8_t)(b & 0xff);
        s->ops_sensors[2] = (uint8_t)(c & 0xff);
        s->ops_sensors[3] = (uint8_t)(d & 0xff);
        vip_bridge_send_can_gw_list(s);
        if (s->platform == 2) {
            vip_bridge_push_mqb_bap_adp(s);
            vip_bridge_push_mqb_carmenu_adp(s);
        }
        if (!was_enabled && vip_is_ops_enabled(s) && s->bridge_boot_phase >= 7) {
            s->bridge_boot_phase = (s->platform == 2) ? 5 : 4;
        } else if (vip_is_ops_enabled(s)) {
            uint8_t setup[8] = {
                0x42, 0x8e,
                (uint8_t)MIN((int)s->ops_sensors[0], 4),
                (uint8_t)MIN((int)s->ops_sensors[1], 4),
                (uint8_t)MIN((int)s->ops_sensors[3], 4),
                (uint8_t)MIN((int)s->ops_sensors[2], 4),
                0x00, 0x00,
            };
            vip_bridge_send_can_rx(s, vip_bridge_ops_can_id(s),
                                   setup, sizeof(setup));
        }
        vip_notify_host(s, "OK OPS_CFG\n");
    } else if (sscanf(line, "OPS %d %d %d %d", &a, &b, &c, &d) == 4) {
        if (!vip_require_bridge(s)) {
            return;
        }
        vip_bridge_send_can_ops(s, (uint8_t)a, (uint8_t)b,
                                (uint8_t)c, (uint8_t)d);
        vip_notify_host(s, "OK OPS\n");
    } else if (sscanf(line, "VRM %d %d %d %d %63s", &a, &b, &c, &d, arg1) >= 4) {
        if (!vip_require_bridge(s)) {
            return;
        }
        s->platform = (a == 2) ? 2 : 1;
        s->brand = (b == 1) ? 1 : 2;
        s->vehicle = (uint8_t)(c & 0xff);
        s->can_speed = (d == 2) ? 2 : 1;
        vip_set_part_num(s, arg1);
        vip_bridge_push_vrm(s);
        vip_notify_host(s, "OK VRM\n");
    } else if (sscanf(line, "SPEAKERS %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        s->speakers = (a == 2) ? 2 : 4;
        if (s->platform == 1) {
            s->coding[2] = s->speakers;
            vip_bridge_push_coding(s, true);
        }
        vip_notify_host(s, "OK SPEAKERS\n");
    } else if (sscanf(line, "ENGMODE %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        s->eng_mode = a ? 1 : 0;
        vip_bridge_push_engmode(s);
        vip_notify_host(s, "OK ENGMODE\n");
    } else if (!strncmp(line, "CODING ", 7) || !strncmp(line, "CODING_SYNC ", 12)) {
        if (!vip_require_bridge(s)) {
            return;
        }
        bool live = (line[6] == ' ');
        const char *hex = live ? (line + 7) : (line + 12);
        uint8_t tmp[25];
        int n = vip_parse_coding_hex(hex, tmp);
        if (n < 0) {
            vip_notify_host(s, "ERR CODING\n");
        } else if (live &&
                   ((s->platform == 1 && n != 7) ||
                    (s->platform == 2 && n != 25) ||
                    (s->platform == 1 && !vip_validate_pq_coding(tmp)))) {
            vip_notify_host(s, "ERR CODING_INVALID\n");
        } else {
            vip_commit_coding_bytes(s, tmp, n);
            vip_bridge_push_coding(s, live);
            vip_notify_host(s, live ? "OK CODING\n" : "OK CODING_SYNC\n");
        }
    } else if (sscanf(line, "AUX %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        s->aux_connected = a ? 1 : 0;
        /* Active-low P8_4 (0=plugged, 1=unplugged) */
        vip_bridge_send_gpio_in(s, 8, 4, s->aux_connected == 0);
        vip_notify_host(s, "OK AUX\n");
    } else if (sscanf(line, "ECALL %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        s->ecall_mute_pin = a ? 1 : 0;
        /* Active-low P8_1 (0=muted, 1=unmuted) runs RH850 hardware mute */
        vip_bridge_send_gpio_in(s, 8, 1, s->ecall_mute_pin == 0);
        if (s->platform == 1) {
            /* 5624 0x166d6 updates the pin, but 0x11aa6 ignores query 0x19. */
            uint8_t mute[] = { 0x90, s->ecall_mute_pin };
            vip_queue_ipcl(s, 8, 2, mute, sizeof(mute));
        }
        vip_notify_host(s, "OK ECALL\n");
    } else if (sscanf(line, "SAFECODE %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        s->safe_code_locked = a ? 1 : 0;
        if (s->platform == 2) {
            /* MQB SCode_01 (0x12DD546D, dlc=8) + ROW EOL bypass on unlock */
            uint8_t sc[8] = {
                0, 0, 0, (uint8_t)(s->safe_code_locked ? 0x01u : 0x00u),
                0, 0, 0, 0,
            };
            vip_bridge_send_can_rx(s, 0x12dd546du, sc, sizeof(sc));
            if (!s->safe_code_locked) {
                vip_bridge_push_mqb_safecode_bypass(s);
            }
        } else {
            /* VBAPProxy (5624 0xb9970), MSG_NET2AP_HMI_SC_STATE. */
            uint8_t state[] = { 1, s->safe_code_locked };
            vip_queue_ipcl(s, 6, 0x0c, state, sizeof(state));
        }
        vip_notify_host(s, "OK SAFECODE\n");
    } else if (sscanf(line, "DELIVERY %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        s->delivery_mode = a ? 1 : 0;
        if (s->platform == 2) {
            /* MQB Systeminfo_01 (0x585) b1 bit1 = SI_T_Mode */
            vip_bridge_send_can_ign(s);
        } else {
            /* PQ Adaptation Ch 2 (DataFlash block 0x00CD bit 0 = transport mode) */
            uint8_t df_cd[7] = { 0x05, 0x03, 0x00, 0xcd, 0x00, 0x01,
                                 (uint8_t)(s->delivery_mode ? 1 : 0) };
            vip_bridge_send_ipcl(s, 0x0e, 0x01, df_cd, sizeof(df_cd));
        }
        vip_notify_host(s, "OK DELIVERY\n");
    } else if (sscanf(line, "ODO %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        if (a < 0) {
            a = 0;
        }
        if (a > 0xffffff) {
            a = 0xffffff;
        }
        s->odometer_km = (uint32_t)a;
        vip_bridge_send_can_odo_time(s);
        vip_bridge_send_can_units(s);
        vip_notify_host(s, "OK ODO\n");
    } else if (sscanf(line, "MFA %d %d %d %d", &a, &b, &c, &d) == 4) {
        if (!vip_require_bridge(s)) {
            return;
        }
        int spd = (a < 0) ? 0 : (a > 600 ? 600 : a);
        int cons = (b < 0) ? 0 : (b > 999 ? 999 : b);
        int range_km = (c < 0) ? 0 : (c > 9999 ? 9999 : c);
        int trip_km = (d < 0) ? 0 : (d > 1000000 ? 1000000 : d);
        vip_bridge_send_can_mfa(s, (uint16_t)(spd * 10), (uint16_t)(cons * 10),
                                (uint16_t)range_km, (uint32_t)trip_km * 10u);
        vip_notify_host(s, "OK MFA\n");
    } else if (sscanf(line, "CLIMATE %d %d %d %d", &a, &b, &c, &d) == 4) {
        if (!vip_require_bridge(s)) {
            return;
        }
        vip_bridge_send_can_climate(s, (uint8_t)a, (uint8_t)b,
                                    (uint8_t)c, (uint8_t)d);
        vip_notify_host(s, "OK CLIMATE\n");
    } else if (sscanf(line, "CAR_RANGE %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        if (s->platform != 2) {
            vip_notify_host(s, "ERR MQB_ONLY\n");
            return;
        }
        int km = (a < 0) ? 0 : (a > 9999 ? 9999 : a);
        mqb_bap_set_range(&s->mqb_bap, (uint16_t)km);
        vip_bridge_bap_arm(s);
        vip_notify_host(s, "OK CAR_RANGE\n");
    } else if (sscanf(line, "CAR_TRIP %d %d %d %d %d", &a, &b, &c, &d, &e) == 5) {
        if (!vip_require_bridge(s)) {
            return;
        }
        if (s->platform != 2) {
            vip_notify_host(s, "ERR MQB_ONLY\n");
            return;
        }
        if (a < 0 || a > 2) {
            vip_notify_host(s, "ERR CAR_TRIP\n");
            return;
        }
        uint32_t dist = (b < 0) ? 0u : (uint32_t)b;
        uint32_t tmin = (c < 0) ? 0u : (uint32_t)c;
        uint16_t spd  = (d < 0) ? 0u : (d > 65000 ? 65000u : (uint16_t)d);
        uint16_t cons = (e < 0) ? 0u : (e > 65000 ? 65000u : (uint16_t)e);
        mqb_bap_set_trip(&s->mqb_bap, (uint8_t)a, dist, tmin, spd, cons);
        vip_bridge_bap_arm(s);
        vip_notify_host(s, "OK CAR_TRIP\n");
    } else if (sscanf(line, "CAR_DRIVE %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        if (s->platform != 2) {
            vip_notify_host(s, "ERR MQB_ONLY\n");
            return;
        }
        mqb_bap_set_live_drive(&s->mqb_bap, a != 0);
        vip_notify_host(s, "OK CAR_DRIVE\n");
    } else if (sscanf(line, "CAR_WARN %63s", arg1) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        if (s->platform != 2) {
            vip_notify_host(s, "ERR MQB_ONLY\n");
            return;
        }
        if (!mqb_bap_set_warning_preset(&s->mqb_bap, arg1)) {
            vip_notify_host(s, "ERR CAR_WARN\n");
            return;
        }
        vip_bridge_bap_arm(s);
        vip_notify_host(s, "OK CAR_WARN\n");
    } else if (sscanf(line, "CAR_SS %d %d", &a, &b) == 2) {
        if (!vip_require_bridge(s)) {
            return;
        }
        if (s->platform != 2) {
            vip_notify_host(s, "ERR MQB_ONLY\n");
            return;
        }
        uint8_t st = (a < 0) ? 0u : (a > 12 ? 12u : (uint8_t)a);
        uint8_t rsn = (b < 0) ? 0u : (b > 255 ? 255u : (uint8_t)b);
        mqb_bap_set_start_stop(&s->mqb_bap, st, rsn);
        vip_bridge_bap_arm(s);
        vip_notify_host(s, "OK CAR_SS\n");
    } else if (sscanf(line, "CAR_TPMS %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        if (s->platform != 2) {
            vip_notify_host(s, "ERR MQB_ONLY\n");
            return;
        }
        uint8_t st = (a < 0) ? 0u : (uint8_t)(a & 0x07);
        mqb_bap_set_tpms(&s->mqb_bap, st);
        vip_bridge_bap_arm(s);
        vip_notify_host(s, "OK CAR_TPMS\n");
    } else if (sscanf(line, "CAR_SVC %d %d %d %d", &a, &b, &c, &d) == 4) {
        if (!vip_require_bridge(s)) {
            return;
        }
        if (s->platform != 2) {
            vip_notify_host(s, "ERR MQB_ONLY\n");
            return;
        }
        uint16_t okm = (a < 0) ? 0u : (a > 65000 ? 65000u : (uint16_t)a);
        uint16_t od  = (b < 0) ? 0u : (b > 65000 ? 65000u : (uint16_t)b);
        uint16_t ikm = (c < 0) ? 0u : (c > 65000 ? 65000u : (uint16_t)c);
        uint16_t id  = (d < 0) ? 0u : (d > 65000 ? 65000u : (uint16_t)d);
        mqb_bap_set_service(&s->mqb_bap, okm, od, ikm, id);
        vip_bridge_bap_arm(s);
        vip_notify_host(s, "OK CAR_SVC\n");
    } else if (sscanf(line, "CAR_CLIM %d %d %d %d %d %d",
                      &a, &b, &c, &d, &e, &f) == 6) {
        if (!vip_require_bridge(s)) {
            return;
        }
        if (s->platform != 2) {
            vip_notify_host(s, "ERR MQB_ONLY\n");
            return;
        }
        uint8_t fl = (a < 20) ? 20u : (a > 70 ? 70u : (uint8_t)a);
        uint8_t fr = (b < 20) ? 20u : (b > 70 ? 70u : (uint8_t)b);
        uint8_t fan = (c < 0) ? 0u : (c > 12 ? 12u : (uint8_t)c);
        uint8_t flg = (uint8_t)(d & 0xff);
        uint8_t sl = (e < 0) ? 0u : (e > 3 ? 3u : (uint8_t)e);
        uint8_t sr = (f < 0) ? 0u : (f > 3 ? 3u : (uint8_t)f);
        mqb_bap_set_climate(&s->mqb_bap, fl, fr, fan, flg, sl, sr);
        vip_bridge_bap_arm(s);
        vip_notify_host(s, "OK CAR_CLIM\n");
    } else if (sscanf(line, "CAR_FPA %d", &a) == 1) {
        if (!vip_require_bridge(s)) {
            return;
        }
        if (s->platform != 2) {
            vip_notify_host(s, "ERR MQB_ONLY\n");
            return;
        }
        uint8_t mode = (a < 0) ? 0u : (a > 15 ? 15u : (uint8_t)a);
        mqb_bap_set_fpa(&s->mqb_bap, mode);
        vip_bridge_bap_arm(s);
        vip_notify_host(s, "OK CAR_FPA\n");
    } else if (!strncmp(line, "CAR_TRACE ", 10)) {
        if (sscanf(line + 10, "%d", &a) == 1 && (a == 0 || a == 1)) {
            s->car_trace = (a != 0);
            vip_notify_host(s, "OK CAR_TRACE\n");
        } else {
            vip_notify_host(s, "ERR CAR_TRACE\n");
        }
    } else if (sscanf(line, "SWC %63s", arg1) == 1) {
        uint8_t mfl = 0x00;
        if (!strcmp(arg1, "VOL+")) {
            mfl = 0x06;
        } else if (!strcmp(arg1, "VOL-")) {
            mfl = 0x07;
        } else if (!strcmp(arg1, "MUTE")) {
            mfl = 0x2a;
        } else if (!strcmp(arg1, "NEXT") || !strcmp(arg1, "SEEK+") ||
                   !strcmp(arg1, "UP")) {
            mfl = 0x02;
        } else if (!strcmp(arg1, "PREV") || !strcmp(arg1, "SEEK-") ||
                   !strcmp(arg1, "DOWN")) {
            mfl = 0x03;
        } else if (!strcmp(arg1, "OK") || !strcmp(arg1, "TUNE_OK")) {
            mfl = 0x01;
        } else if (!strcmp(arg1, "PHONE")) {
            mfl = 0x1a;
        } else if (!strcmp(arg1, "VOICE")) {
            mfl = 0x2b;
        }
        if (mfl != 0x00) {
            if (!vip_require_bridge(s)) {
                return;
            }
            vip_bridge_send_can_swc(s, mfl);
            if (s->bridge_swc_timer) {
                timer_mod(s->bridge_swc_timer,
                          qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 120);
            }
        } else {
            uint8_t code = vip_button_code(s, arg1);
            if (code > 0) {
                vip_enqueue_key(s, code, 1);
                vip_enqueue_key(s, code, 0);
            }
        }
        vip_notify_host(s, "OK SWC\n");
    } else if (sscanf(line, "TIME %d %d %d %d %d %d",
                      &a, &b, &c, &d, &e, &f) == 6) {
        if (!vip_require_bridge(s)) {
            return;
        }
        s->can_time_year = (uint8_t)((a >= 2000 ? a - 2000 : 0) & 0x7f);
        s->can_time_month = (uint8_t)(b & 0x0f);
        s->can_time_day = (uint8_t)(c & 0x1f);
        s->can_time_hour = (uint8_t)(d & 0x1f);
        s->can_time_min = (uint8_t)(e & 0x3f);
        s->can_time_sec = (uint8_t)(f & 0x3f);
        vip_bridge_send_can_odo_time(s);
        vip_bridge_send_can_units(s);
        vip_notify_host(s, "OK TIME\n");
    } else if (!strncmp(line, "TUNER ", 6)) {
        if (!vip_require_bridge(s)) {
            return;
        }
        char ps_buf[32] = {0};
        int n = sscanf(line + 6, "%d %31[^\r\n]", &a, ps_buf);
        if (n >= 1 && a >= 500) {
            s->fm_freq = (uint16_t)a;
            if (n >= 2 && ps_buf[0]) {
                pstrcpy(s->rds_ps, sizeof(s->rds_ps), ps_buf);
            } else {
                snprintf(s->rds_ps, sizeof(s->rds_ps), "%u.%u",
                         s->fm_freq / 100, (s->fm_freq % 100) / 10);
            }
            vip_bridge_send_tuner_set(s);
            uint8_t tune[3] = {
                0x65,
                (uint8_t)((s->fm_freq >> 8) & 0xffu),
                (uint8_t)(s->fm_freq & 0xffu),
            };
            vip_bridge_send_ipcl(s, 0x05, 0x01, tune, sizeof(tune));
            vip_notify_host(s, "OK TUNER\n");
        } else {
            vip_notify_host(s, "ERR TUNER\n");
        }
    } else if (!strncmp(line, "TUNER_TRACE ", 12)) {
        if (sscanf(line + 12, "%d", &a) == 1 && (a == 0 || a == 1)) {
            s->tuner_trace = (a != 0);
            vip_notify_host(s, "OK TUNER_TRACE\n");
        } else {
            vip_notify_host(s, "ERR TUNER_TRACE\n");
        }
    } else if (!strncmp(line, "HOSTCMD ", 8)) {
        if (!vip_require_bridge(s)) {
            return;
        }
        unsigned int grp = 0, sub = 0;
        int consumed = 0;
        if (sscanf(line + 8, "%x %x%n", &grp, &sub, &consumed) == 2 &&
            grp <= 0xff && sub <= 0xff &&
            (line[8 + consumed] == '\0' ||
             line[8 + consumed] == ' ' ||
             line[8 + consumed] == '\t')) {
            uint8_t pl[IPCL_MAX_FRAME - 8];
            int plen = 0;
            if (vip_parse_hex_frame_bytes(line + 8 + consumed, pl,
                                          (int)sizeof(pl), &plen)) {
                vip_bridge_send_ipcl(s, (uint8_t)grp, (uint8_t)sub,
                                     pl, (uint16_t)plen);
                vip_notify_host(s, "OK HOSTCMD\n");
            } else {
                vip_notify_host(s, "ERR HOSTCMD\n");
            }
        } else {
            vip_notify_host(s, "ERR HOSTCMD\n");
        }
    } else if (!strncmp(line, "CAN ", 4)) {
        unsigned int can_id = 0;
        int consumed = 0;
        if (sscanf(line + 4, "%x%n", &can_id, &consumed) == 1 &&
            can_id <= 0x1fffffffu &&
            (line[4 + consumed] == '\0' ||
             line[4 + consumed] == ' ' ||
             line[4 + consumed] == '\t')) {
            uint8_t data[8];
            int dlc = 0;
            if (vip_parse_hex_frame_bytes(line + 4 + consumed, data,
                                          (int)sizeof(data), &dlc)) {
                if (s->bridge_enabled) {
                    vip_bridge_send_can_rx(s, (uint32_t)can_id, data,
                                           (uint8_t)dlc);
                    vip_notify_host(s, "OK CAN\n");
                } else {
                    vip_notify_host(s, "ERR CAN bridge not attached\n");
                }
            } else {
                vip_notify_host(s, "ERR CAN\n");
            }
        } else {
            vip_notify_host(s, "ERR CAN\n");
        }
    } else if (!strncmp(line, "RAW ", 4)) {
        unsigned int grp = 0, sub = 0;
        int consumed = 0;
        if (sscanf(line + 4, "%x %x%n", &grp, &sub, &consumed) == 2 &&
            grp <= 0xff && sub <= 0xff &&
            (line[4 + consumed] == '\0' ||
             line[4 + consumed] == ' ' ||
             line[4 + consumed] == '\t')) {
            uint8_t pl[IPCL_MAX_FRAME - 8];
            int plen = 0;
            if (vip_parse_hex_frame_bytes(line + 4 + consumed, pl,
                                          (int)sizeof(pl), &plen)) {
                vip_queue_ipcl(s, (uint8_t)grp, (uint8_t)sub,
                                    pl, (uint16_t)plen);
                vip_notify_host(s, "OK RAW\n");
            } else {
                vip_notify_host(s, "ERR RAW\n");
            }
        } else {
            vip_notify_host(s, "ERR RAW\n");
        }
    } else if (!strcmp(line, "BT") || !strncmp(line, "BT ", 3)) {
        if (s->alps_bt) {
            g_autoptr(GString) reply = g_string_new(NULL);
            rcd330_alps_bt_process_ctl(s->alps_bt, line, reply);
            if (reply->len > 0) {
                vip_notify_host(s, reply->str);
            }
        } else {
            vip_notify_host(s, "ERR BT not attached\n");
        }
    } else if (sscanf(line, "%31s", cmd) == 1 && !strcmp(cmd, "PING")) {
        vip_notify_host(s, "PONG rcd330-vip\n");
    } else {
        vip_notify_host(s, "ERR unknown command\n");
    }
}

static int vip_chr_can_receive(void *opaque)
{
    Rcd330VipState *s = RCD330_VIP(opaque);
    if (s->cmd_overflow) {
        return (int)sizeof(s->cmd_buf);
    }
    int rem = (int)sizeof(s->cmd_buf) - 1 - s->cmd_len;
    return rem > 0 ? rem : (int)sizeof(s->cmd_buf);
}

static void vip_chr_receive(void *opaque, const uint8_t *buf, int size)
{
    Rcd330VipState *s = RCD330_VIP(opaque);
    for (int i = 0; i < size; i++) {
        char ch = (char)buf[i];
        if (ch == '\n' || ch == '\r') {
            if (s->cmd_overflow) {
                vip_notify_host(s, "ERR line too long\n");
                s->cmd_len = 0;
                s->cmd_overflow = false;
            } else if (s->cmd_len > 0) {
                s->cmd_buf[s->cmd_len] = '\0';
                vip_process_cmd(s, s->cmd_buf);
                s->cmd_len = 0;
            }
        } else if (s->cmd_overflow) {
            /* Drain remaining bytes of overflowing line until newline */
        } else if (s->cmd_len < (int)sizeof(s->cmd_buf) - 1) {
            s->cmd_buf[s->cmd_len++] = ch;
        } else {
            s->cmd_overflow = true;
        }
    }
}

static void vip_chr_event(void *opaque, QEMUChrEvent event)
{
    Rcd330VipState *s = RCD330_VIP(opaque);
    if (event == CHR_EVENT_CLOSED) {
        s->pwr_btn_down = false;
        s->cmd_len = 0;
        s->cmd_overflow = false;
        if (s->held_keys_mask != 0) {
            for (uint16_t code = 1; code < 16; code++) {
                if (s->held_keys_mask & (1u << code)) {
                    vip_enqueue_key(s, code, 0);
                }
            }
            s->held_keys_mask = 0;
        }
    }
}

static uint64_t vip_mmio_read(void *opaque, hwaddr offset, unsigned size)
{
    Rcd330VipState *s = RCD330_VIP(opaque);
    (void)size;
    if (offset == 0x10) {
        if (s->q_count > 0) {
            IpclFrame *f = &s->queue[s->q_head];
            memcpy(s->mmio_rx_buf, f->data, f->len);
            s->mmio_rx_len = f->len;
            s->mmio_rx_pos = 0;
            s->q_head = (s->q_head + 1) % VIP_QUEUE_CAP;
            s->q_count--;
            return s->mmio_rx_len;
        }
        s->mmio_rx_len = 0;
        s->mmio_rx_pos = 0;
        return 0;
    }
    if (offset == 0x14) {
        if (s->mmio_rx_pos < s->mmio_rx_len) {
            return s->mmio_rx_buf[s->mmio_rx_pos++];
        }
        return 0;
    }
    if (offset == 0x18) {
        uint32_t st = 0;
        if (s->q_count > 0) {
            st |= 1u;
        }
        if (s->key_count > 0) {
            st |= 2u;
        }
        if (!s->rev_gear) {
            st |= 4u;
        }
        return st;
    }
    if (offset == 0x20) {
        if (s->key_count > 0) {
            uint32_t ev = s->key_q[s->key_head];
            s->key_head = (s->key_head + 1) % 64;
            s->key_count--;
            return ev;
        }
        return 0;
    }
    return 0;
}

static void vip_mmio_write(void *opaque, hwaddr offset, uint64_t val, unsigned size)
{
    Rcd330VipState *s = RCD330_VIP(opaque);
    (void)size;
    if (offset == 0x00) {
        s->mmio_tx_len = 0;
    } else if (offset == 0x04) {
        if (s->mmio_tx_len < IPCL_MAX_FRAME) {
            s->mmio_tx_buf[s->mmio_tx_len++] = (uint8_t)val;
        }
    } else if (offset == 0x08) {
        if (s->mmio_tx_len >= 6 && s->bridge_enabled) {
            uint16_t flen = ((uint16_t)(s->mmio_tx_buf[0] & 0x0fu) << 8) |
                            s->mmio_tx_buf[1];
            if (flen >= 6 && flen <= s->mmio_tx_len) {
                vip_bridge_enqueue_tx(s, s->mmio_tx_buf, flen);
            }
        }
        s->mmio_tx_len = 0;
    } else if (offset == 0x28) {
        /* BT_RST mirror from hal shim /sys/class/gpio/gpio176/value */
        if (s->alps_bt) {
            rcd330_alps_bt_set_reset(s->alps_bt, (val & 1u) == 0);
        }
    }
}

static const MemoryRegionOps vip_mmio_ops = {
    .read = vip_mmio_read,
    .write = vip_mmio_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
};

MemoryRegion *rcd330_vip_mmio(DeviceState *dev)
{
    return &RCD330_VIP(dev)->mmio;
}

void rcd330_vip_set_alps_bt(DeviceState *vip, Chardev *bt)
{
    RCD330_VIP(vip)->alps_bt = bt;
}

static void vip_realize(SSIPeripheral *dev, Error **errp)
{
    Rcd330VipState *s = RCD330_VIP(dev);
    static const uint8_t default_pq_coding[7] = {
        0x0e, 0x00, 0x04, 0x40, 0x04, 0x00, 0x13
    };

    qdev_init_gpio_out_named(DEVICE(dev), &s->srq_irq, "srq", 1);
    qdev_init_gpio_out_named(DEVICE(dev), &s->knob_a_irq, "knob-a", 1);
    qdev_init_gpio_out_named(DEVICE(dev), &s->knob_b_irq, "knob-b", 1);
    qdev_init_gpio_out_named(DEVICE(dev), &s->rev_gpio_irq, "rev-gpio", 1);
    s->srq_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, vip_srq_timer_cb, s);
    s->knob_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, vip_knob_timer_cb, s);

    /* Initial vehicle/coding state synced to RH850 on connect */
    s->platform = 1;  /* PQ */
    s->brand = 2;     /* VW */
    s->vehicle = 0x13;/* VW370 */
    s->can_speed = 1; /* HS 500k */
    pstrcpy(s->part_num, sizeof(s->part_num), "6RD035187B ");
    memset(s->coding, 0, sizeof(s->coding));
    memcpy(s->coding, default_pq_coding, sizeof(default_pq_coding));
    s->coding_len = sizeof(default_pq_coding);
    s->speakers = 4;
    s->eng_mode = 0;
    s->ops_sensors[0] = 4;
    s->ops_sensors[1] = 4;
    s->ops_sensors[2] = 0;
    s->ops_sensors[3] = 0;

    /* Apply startup qdev overrides */
    s->platform = (s->prop_platform == 2) ? 2 : 1;
    s->brand = (s->prop_brand == 1) ? 1 : 2;
    s->vehicle = s->prop_vehicle;
    s->can_speed = (s->prop_can_speed == 2) ? 2 : 1;
    s->speakers = (s->prop_speakers == 2) ? 2 : 4;
    s->eng_mode = s->prop_eng_mode ? 1 : 0;
    vip_set_part_num(s, s->prop_part_num);
    if (s->prop_coding_hex && s->prop_coding_hex[0]) {
        vip_apply_coding_hex(s, s->prop_coding_hex);
    }

    memory_region_init_io(&s->mmio, OBJECT(dev), &vip_mmio_ops, s,
                          "rcd330-vip-mmio", 0x1000);
    qemu_chr_fe_set_handlers(&s->chr, vip_chr_can_receive, vip_chr_receive,
                             vip_chr_event, NULL, s, NULL, true);

    s->bridge_timer = timer_new_ms(QEMU_CLOCK_REALTIME,
                                   vip_bridge_watchdog_cb, s);
    s->bridge_can_timer = timer_new_ms(QEMU_CLOCK_REALTIME,
                                       vip_bridge_can_timer_cb, s);
    s->bridge_swc_timer = timer_new_ms(QEMU_CLOCK_REALTIME,
                                       vip_bridge_swc_timer_cb, s);
    s->bridge_eol_timer = timer_new_ms(QEMU_CLOCK_REALTIME,
                                       vip_bridge_eol_timer_cb, s);
    s->bridge_bap_timer = timer_new_ms(QEMU_CLOCK_REALTIME,
                                       vip_bridge_bap_timer_cb, s);
    mqb_bap_init(&s->mqb_bap, vip_mqb_bap_can_send_cb, s);
    mqb_bap_set_clock_cb(&s->mqb_bap, vip_mqb_bap_clock_sync_cb, s);
    s->bridge_enabled = (qemu_chr_fe_get_driver(&s->bridge_chr) != NULL);
    if (s->bridge_enabled) {
        qemu_chr_fe_set_handlers(&s->bridge_chr, vip_bridge_can_receive,
                                 vip_bridge_receive, vip_bridge_event,
                                 NULL, s, NULL, true);
    }
}

static void vip_reset_hold(Object *obj, ResetType type)
{
    Rcd330VipState *s = RCD330_VIP(obj);

    timer_del(s->srq_timer);
    timer_del(s->knob_timer);
    if (s->bridge_timer) {
        timer_del(s->bridge_timer);
    }
    if (s->bridge_can_timer) {
        timer_del(s->bridge_can_timer);
    }
    if (s->bridge_swc_timer) {
        timer_del(s->bridge_swc_timer);
    }
    if (s->bridge_eol_timer) {
        timer_del(s->bridge_eol_timer);
    }
    if (s->bridge_bap_timer) {
        timer_del(s->bridge_bap_timer);
    }
    mqb_bap_reset(&s->mqb_bap);
    s->bridge_swc_cnt = 0;
    s->bridge_ready = false;
    s->bridge_boot_phase = 0;
    s->bridge_mqb_restarted = false;
    s->bridge_ops_active = false;
    s->bridge_popup_mode = 0;
    s->bridge_ops_ack_pending = 0;
    s->bridge_eol_head = 0;
    s->bridge_eol_tail = 0;
    s->bridge_eol_count = 0;
    if (s->bridge_enabled && qemu_chr_fe_backend_open(&s->bridge_chr) &&
        s->bridge_can_timer) {
        timer_mod(s->bridge_can_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 200);
    }
    s->can_time_year = 26;
    s->can_time_month = 1;
    s->can_time_day = 1;
    s->can_time_hour = 12;
    s->can_time_min = 0;
    s->can_time_sec = 0;
    s->time_24h = 0;
    s->pwr_btn_down = false;
    s->held_keys_mask = 0;
    s->phase = SPI_PHASE_HDR;
    s->hdr_idx = 0;
    s->data_idx = 0;
    s->q_head = 0;
    s->q_tail = 0;
    s->q_count = 0;
    s->cmd_len = 0;
    s->cmd_overflow = false;
    s->startup_synced = false;
    s->ign_state = 2; /* CL_15 ignition on by default */
    s->pwr_off = 0;
    s->cl_58 = 0;
    s->cl_58d = 0;
    s->cl_58s = 0;
    s->light_sensor = 128;
    s->batt_dv = 126; /* 12.6 V nominal */
    s->rev_gear = 0;
    s->speed_kmh = 0;
    s->rpm = 0;
    s->fuel_pct = 75;
    s->ext_temp_c = 21;
    s->temp_unit_f = 0;
    s->doors_mask = 0;
    s->lights_mask = 0;
    s->handbrake = 0;
    s->aux_connected = 0;
    s->ecall_mute_pin = 0;
    s->safe_code_locked = 0;
    s->delivery_mode = 0;
    s->odometer_km = 0;
    s->can_lang_valid = 0;
    s->can_lang_code = 0;
    s->fm_freq = 9580;
    pstrcpy(s->rds_ps, sizeof(s->rds_ps), "RCD 330 ");
    s->tuner_trace = false;
    s->car_trace = false;
    s->mmio_tx_len = 0;
    s->mmio_rx_len = 0;
    s->mmio_rx_pos = 0;
    s->key_head = 0;
    s->key_tail = 0;
    s->key_count = 0;
    s->knob_a_level = false;
    s->srq_low = false;
    s->knob_pending_steps = 0;
    s->bridge_srq_low = false;
    s->bridge_tx_inflight = false;
    s->bridge_state = BRIDGE_ST_IDLE;
    s->bridge_rx_len = 0;
    s->bridge_tx_head = 0;
    s->bridge_tx_tail = 0;
    s->bridge_tx_count = 0;
}

static void vip_reset_exit(Object *obj, ResetType type)
{
    Rcd330VipState *s = RCD330_VIP(obj);
    /* Drive external GPIO lines in exit phase (after imx_gpio_reset clears psr in hold) */
    qemu_set_irq(s->knob_a_irq, 0);
    qemu_set_irq(s->knob_b_irq, 0);
    qemu_irq_raise(s->srq_irq);
    /* gpio44 (REV) is active-low: HIGH (1) = forward/idle, LOW (0) = reverse */
    qemu_irq_raise(s->rev_gpio_irq);
}

static int vip_post_load(void *opaque, int version_id)
{
    Rcd330VipState *s = RCD330_VIP(opaque);

    if (s->q_head < 0 || s->q_head >= VIP_QUEUE_CAP) {
        s->q_head = 0;
    }
    if (s->q_tail < 0 || s->q_tail >= VIP_QUEUE_CAP) {
        s->q_tail = 0;
    }
    if (s->q_count < 0 || s->q_count > VIP_QUEUE_CAP) {
        s->q_count = 0;
    }
    if (s->bridge_tx_head < 0 || s->bridge_tx_head >= VIP_QUEUE_CAP) {
        s->bridge_tx_head = 0;
    }
    if (s->bridge_tx_tail < 0 || s->bridge_tx_tail >= VIP_QUEUE_CAP) {
        s->bridge_tx_tail = 0;
    }
    if (s->bridge_tx_count < 0 || s->bridge_tx_count > VIP_QUEUE_CAP) {
        s->bridge_tx_count = 0;
    }
    if (s->mmio_tx_len > IPCL_MAX_FRAME) {
        s->mmio_tx_len = 0;
    }
    if (s->mmio_rx_len > IPCL_MAX_FRAME) {
        s->mmio_rx_len = 0;
    }
    if (s->mmio_rx_pos > s->mmio_rx_len) {
        s->mmio_rx_pos = s->mmio_rx_len;
    }
    if (s->key_head < 0 || s->key_head >= 64) {
        s->key_head = 0;
    }
    if (s->key_tail < 0 || s->key_tail >= 64) {
        s->key_tail = 0;
    }
    if (s->key_count < 0 || s->key_count > 64) {
        s->key_count = 0;
    }
    if (s->phase > SPI_PHASE_ACK) {
        s->phase = SPI_PHASE_HDR;
    }
    if (s->coding_len > sizeof(s->coding)) {
        s->coding_len = sizeof(s->coding);
    }
    if (s->mqb_bap.outbox_head >= MQB_BAP_OUTBOX_CAP) {
        s->mqb_bap.outbox_head = 0;
    }
    if (s->mqb_bap.outbox_count > MQB_BAP_OUTBOX_CAP) {
        s->mqb_bap.outbox_count = 0;
    }
    if (s->mqb_bap.prop_count > MQB_BAP_MAX_PROPS) {
        s->mqb_bap.prop_count = 0;
    }
    if (s->mqb_bap.rx_rr >= MQB_BAP_RX_SLOTS) {
        s->mqb_bap.rx_rr = 0;
    }
    s->part_num[sizeof(s->part_num) - 1] = '\0';
    s->rds_ps[sizeof(s->rds_ps) - 1] = '\0';
    s->cmd_len = 0;
    s->cmd_overflow = false;
    s->bridge_rx_len = 0;
    s->bridge_state = BRIDGE_ST_IDLE;
    s->bridge_tx_inflight = false;
    s->bridge_eol_head = 0;
    s->bridge_eol_tail = 0;
    s->bridge_eol_count = 0;
    qemu_set_irq(s->srq_irq, s->srq_low ? 0 : 1);
    qemu_set_irq(s->rev_gpio_irq, s->rev_gear ? 0 : 1);
    qemu_set_irq(s->knob_a_irq, s->knob_a_level ? 1 : 0);
    qemu_set_irq(s->knob_b_irq, 0);
    if (s->bridge_enabled && s->bridge_srq_low) {
        vip_bridge_start_data(s);
    }
    return 0;
}

static const VMStateDescription vmstate_mqb_bap_can_frame = {
    .name = TYPE_RCD330_VIP "/mqb-bap-can-frame",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(can_id, MqbBapCanFrame),
        VMSTATE_UINT8(dlc, MqbBapCanFrame),
        VMSTATE_UINT8_ARRAY(data, MqbBapCanFrame, 8),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_mqb_bap_prop_entry = {
    .name = TYPE_RCD330_VIP "/mqb-bap-prop-entry",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(lsg, MqbBapPropEntry),
        VMSTATE_UINT8(fct, MqbBapPropEntry),
        VMSTATE_UINT8(len, MqbBapPropEntry),
        VMSTATE_UINT8_ARRAY(data, MqbBapPropEntry, MQB_BAP_MAX_PROP_LEN),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_mqb_bap_rx_slot = {
    .name = TYPE_RCD330_VIP "/mqb-bap-rx-slot",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(active, MqbBapRxSlot),
        VMSTATE_UINT8(lsg, MqbBapRxSlot),
        VMSTATE_UINT8(ch, MqbBapRxSlot),
        VMSTATE_UINT8(op, MqbBapRxSlot),
        VMSTATE_UINT8(fct, MqbBapRxSlot),
        VMSTATE_UINT8(next_seq, MqbBapRxSlot),
        VMSTATE_UINT16(expected_len, MqbBapRxSlot),
        VMSTATE_UINT16(received, MqbBapRxSlot),
        VMSTATE_UINT8_ARRAY(buf, MqbBapRxSlot, MQB_BAP_MAX_PROP_LEN),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_mqb_bap_trip_bank = {
    .name = TYPE_RCD330_VIP "/mqb-bap-trip-bank",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(dist_km10, MqbBapTripBank),
        VMSTATE_UINT32(time_min, MqbBapTripBank),
        VMSTATE_UINT16(avg_spd_kmh10, MqbBapTripBank),
        VMSTATE_UINT16(avg_cons_10, MqbBapTripBank),
        VMSTATE_UINT32(frac_m, MqbBapTripBank),
        VMSTATE_UINT32(frac_ms, MqbBapTripBank),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_mqb_bap = {
    .name = TYPE_RCD330_VIP "/mqb-bap",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(outbox, MqbBapState, MQB_BAP_OUTBOX_CAP, 1,
                             vmstate_mqb_bap_can_frame, MqbBapCanFrame),
        VMSTATE_UINT16(outbox_head, MqbBapState),
        VMSTATE_UINT16(outbox_count, MqbBapState),
        VMSTATE_STRUCT_ARRAY(props, MqbBapState, MQB_BAP_MAX_PROPS, 1,
                             vmstate_mqb_bap_prop_entry, MqbBapPropEntry),
        VMSTATE_UINT16(prop_count, MqbBapState),
        VMSTATE_STRUCT_ARRAY(rx_slots, MqbBapState, MQB_BAP_RX_SLOTS, 1,
                             vmstate_mqb_bap_rx_slot, MqbBapRxSlot),
        VMSTATE_UINT8(rx_rr, MqbBapState),
        VMSTATE_UINT16(range_km, MqbBapState),
        VMSTATE_UINT32(range_m_used, MqbBapState),
        VMSTATE_STRUCT_ARRAY(trips, MqbBapState, 3, 1,
                             vmstate_mqb_bap_trip_bank, MqbBapTripBank),
        VMSTATE_BOOL(live_drive, MqbBapState),
        VMSTATE_UINT8(live_tick_div, MqbBapState),
        VMSTATE_INT8(ext_temp_c, MqbBapState),
        VMSTATE_UINT8(temp_unit_f, MqbBapState),
        VMSTATE_UINT8(warn_preset, MqbBapState),
        VMSTATE_UINT8(ss_state, MqbBapState),
        VMSTATE_UINT8(ss_reason, MqbBapState),
        VMSTATE_UINT8(tpms_status, MqbBapState),
        VMSTATE_UINT8(clk_year_2k, MqbBapState),
        VMSTATE_UINT8(clk_month, MqbBapState),
        VMSTATE_UINT8(clk_day, MqbBapState),
        VMSTATE_UINT8(clk_hour, MqbBapState),
        VMSTATE_UINT8(clk_min, MqbBapState),
        VMSTATE_UINT8(clk_sec, MqbBapState),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_ipcl_frame = {
    .name = TYPE_RCD330_VIP "/ipcl-frame",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(data, IpclFrame, IPCL_MAX_FRAME),
        VMSTATE_UINT16(len, IpclFrame),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_rcd330_vip = {
    .name = TYPE_RCD330_VIP,
    .version_id = 4,
    .minimum_version_id = 4,
    .post_load = vip_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_SSI_PERIPHERAL(parent_obj, Rcd330VipState),
        VMSTATE_BOOL(knob_a_level, Rcd330VipState),
        VMSTATE_BOOL(srq_low, Rcd330VipState),
        VMSTATE_INT32(knob_pending_steps, Rcd330VipState),
        VMSTATE_TIMER_PTR(srq_timer, Rcd330VipState),
        VMSTATE_TIMER_PTR(knob_timer, Rcd330VipState),
        VMSTATE_BOOL(pwr_btn_down, Rcd330VipState),
        VMSTATE_UINT16(held_keys_mask, Rcd330VipState),
        VMSTATE_BOOL(cs_active, Rcd330VipState),
        VMSTATE_UINT32(phase, Rcd330VipState),
        VMSTATE_UINT16(hdr_idx, Rcd330VipState),
        VMSTATE_UINT8_ARRAY(hdr_rx, Rcd330VipState, 2),
        VMSTATE_UINT8_ARRAY(hdr_tx, Rcd330VipState, 2),
        VMSTATE_UINT16(data_idx, Rcd330VipState),
        VMSTATE_UINT16(host_tx_len, Rcd330VipState),
        VMSTATE_UINT16(vip_tx_len, Rcd330VipState),
        VMSTATE_UINT8_ARRAY(host_rx_buf, Rcd330VipState, IPCL_MAX_FRAME),
        VMSTATE_UINT8_ARRAY(vip_tx_buf, Rcd330VipState, IPCL_MAX_FRAME),
        VMSTATE_STRUCT_ARRAY(queue, Rcd330VipState, VIP_QUEUE_CAP, 1,
                             vmstate_ipcl_frame, IpclFrame),
        VMSTATE_INT32(q_head, Rcd330VipState),
        VMSTATE_INT32(q_tail, Rcd330VipState),
        VMSTATE_INT32(q_count, Rcd330VipState),
        VMSTATE_BOOL(startup_synced, Rcd330VipState),
        VMSTATE_UINT8(ign_state, Rcd330VipState),
        VMSTATE_UINT8(pwr_off, Rcd330VipState),
        VMSTATE_UINT8(cl_58, Rcd330VipState),
        VMSTATE_UINT8(cl_58d, Rcd330VipState),
        VMSTATE_UINT8(cl_58s, Rcd330VipState),
        VMSTATE_UINT8(light_sensor, Rcd330VipState),
        VMSTATE_UINT16(batt_dv, Rcd330VipState),
        VMSTATE_UINT8(rev_gear, Rcd330VipState),
        VMSTATE_UINT16(speed_kmh, Rcd330VipState),
        VMSTATE_UINT16(rpm, Rcd330VipState),
        VMSTATE_UINT8(fuel_pct, Rcd330VipState),
        VMSTATE_INT8(ext_temp_c, Rcd330VipState),
        VMSTATE_UINT8(temp_unit_f, Rcd330VipState),
        VMSTATE_UINT8(doors_mask, Rcd330VipState),
        VMSTATE_UINT8(lights_mask, Rcd330VipState),
        VMSTATE_UINT8(handbrake, Rcd330VipState),
        VMSTATE_UINT8(aux_connected, Rcd330VipState),
        VMSTATE_UINT8(ecall_mute_pin, Rcd330VipState),
        VMSTATE_UINT8(safe_code_locked, Rcd330VipState),
        VMSTATE_UINT8(delivery_mode, Rcd330VipState),
        VMSTATE_UINT32(odometer_km, Rcd330VipState),
        VMSTATE_UINT8(can_lang_valid, Rcd330VipState),
        VMSTATE_UINT8(can_lang_code, Rcd330VipState),
        VMSTATE_UINT8(platform, Rcd330VipState),
        VMSTATE_UINT8(brand, Rcd330VipState),
        VMSTATE_UINT8(vehicle, Rcd330VipState),
        VMSTATE_UINT8(can_speed, Rcd330VipState),
        VMSTATE_BUFFER_UNSAFE_INFO_TEST(part_num, Rcd330VipState, NULL, 3,
                                        vmstate_info_buffer, 12),
        VMSTATE_UINT8_ARRAY(coding, Rcd330VipState, 25),
        VMSTATE_UINT8(coding_len, Rcd330VipState),
        VMSTATE_UINT8(speakers, Rcd330VipState),
        VMSTATE_UINT8(eng_mode, Rcd330VipState),
        VMSTATE_UINT8_ARRAY(ops_sensors, Rcd330VipState, 4),
        VMSTATE_UINT16(fm_freq, Rcd330VipState),
        VMSTATE_BUFFER_UNSAFE_INFO_TEST(rds_ps, Rcd330VipState, NULL, 3,
                                        vmstate_info_buffer, 9),
        VMSTATE_BOOL(tuner_trace, Rcd330VipState),
        VMSTATE_BOOL(car_trace, Rcd330VipState),
        VMSTATE_UINT8_ARRAY(mmio_tx_buf, Rcd330VipState, IPCL_MAX_FRAME),
        VMSTATE_UINT16(mmio_tx_len, Rcd330VipState),
        VMSTATE_UINT8_ARRAY(mmio_rx_buf, Rcd330VipState, IPCL_MAX_FRAME),
        VMSTATE_UINT16(mmio_rx_len, Rcd330VipState),
        VMSTATE_UINT16(mmio_rx_pos, Rcd330VipState),
        VMSTATE_UINT32_ARRAY(key_q, Rcd330VipState, 64),
        VMSTATE_INT32(key_head, Rcd330VipState),
        VMSTATE_INT32(key_tail, Rcd330VipState),
        VMSTATE_INT32(key_count, Rcd330VipState),
        VMSTATE_BOOL(bridge_srq_low, Rcd330VipState),
        VMSTATE_STRUCT_ARRAY(bridge_tx_q, Rcd330VipState, VIP_QUEUE_CAP, 1,
                             vmstate_ipcl_frame, IpclFrame),
        VMSTATE_INT32(bridge_tx_head, Rcd330VipState),
        VMSTATE_INT32(bridge_tx_tail, Rcd330VipState),
        VMSTATE_INT32(bridge_tx_count, Rcd330VipState),
        VMSTATE_STRUCT(mqb_bap, Rcd330VipState, 1, vmstate_mqb_bap, MqbBapState),
        VMSTATE_UINT8(bridge_swc_cnt, Rcd330VipState),
        VMSTATE_UINT8(bridge_boot_phase, Rcd330VipState),
        VMSTATE_BOOL(bridge_mqb_restarted, Rcd330VipState),
        VMSTATE_BOOL(bridge_ops_active, Rcd330VipState),
        VMSTATE_UINT8(bridge_popup_mode, Rcd330VipState),
        VMSTATE_UINT8(bridge_ops_ack_pending, Rcd330VipState),
        VMSTATE_UINT8_ARRAY(bridge_ops_dist, Rcd330VipState, 4),
        VMSTATE_UINT8(can_time_year, Rcd330VipState),
        VMSTATE_UINT8(can_time_month, Rcd330VipState),
        VMSTATE_UINT8(can_time_day, Rcd330VipState),
        VMSTATE_UINT8(can_time_hour, Rcd330VipState),
        VMSTATE_UINT8(can_time_min, Rcd330VipState),
        VMSTATE_UINT8(can_time_sec, Rcd330VipState),
        VMSTATE_UINT8(time_24h, Rcd330VipState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property vip_properties[] = {
    DEFINE_PROP_CHR("chardev", Rcd330VipState, chr),
    DEFINE_PROP_CHR("bridge-chr", Rcd330VipState, bridge_chr),
    DEFINE_PROP_UINT8("platform", Rcd330VipState, prop_platform, 1),
    DEFINE_PROP_UINT8("brand", Rcd330VipState, prop_brand, 2),
    DEFINE_PROP_UINT8("vehicle", Rcd330VipState, prop_vehicle, 0x13),
    DEFINE_PROP_UINT8("can-speed", Rcd330VipState, prop_can_speed, 1),
    DEFINE_PROP_UINT8("speakers", Rcd330VipState, prop_speakers, 4),
    DEFINE_PROP_UINT8("eng-mode", Rcd330VipState, prop_eng_mode, 0),
    DEFINE_PROP_STRING("part-num", Rcd330VipState, prop_part_num),
    DEFINE_PROP_STRING("coding-hex", Rcd330VipState, prop_coding_hex),
};

static void vip_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    SSIPeripheralClass *k = SSI_PERIPHERAL_CLASS(klass);

    k->realize = vip_realize;
    k->transfer = vip_ssi_transfer;
    k->set_cs = vip_ssi_cs;
    k->cs_polarity = SSI_CS_NONE;

    rc->phases.hold = vip_reset_hold;
    rc->phases.exit = vip_reset_exit;
    dc->vmsd = &vmstate_rcd330_vip;
    device_class_set_props(dc, vip_properties);
    dc->desc = "VW RCD 330 Renesas RH850 VIP Bridge (SPI IPCL + CAN/Buttons)";
}

static const TypeInfo rcd330_vip_info = {
    .name = TYPE_RCD330_VIP,
    .parent = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(Rcd330VipState),
    .class_init = vip_class_init,
};

static void rcd330_vip_register_types(void)
{
    type_register_static(&rcd330_vip_info);
}

type_init(rcd330_vip_register_types)
