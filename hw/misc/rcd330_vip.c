/*
 * Renesas RH850 Vehicle Interface Processor (VIP) MCU Emulation for VW RCD 330
 *
 * Emulates the SPI IPCL link to libHAL.so / opt/vgw:
 *  - Responds to pwr_agent power handshakes, VRM/HW info queries, opt/diag
 *    coding/adaptation queries, audio_proc VIP DSP commands, and AM/FM tuner
 *  - Queues VIP -> SoC IPCL frames (physical buttons, rotary encoders, volume
 *    overlay & SWC, CAN/BAP telemetry, RVC/OPS popups, climate, time sync)
 *  - Exposes a line-based control protocol over QEMU Chardev (TCP/Unix socket)
 *    for the desktop control panel UI.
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
#include "system/runstate.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/misc/rcd330_alps_bt.h"
#include "hw/misc/rcd330_vip_bridge.h"
#include "hw/ssi/ssi.h"
#include "migration/vmstate.h"
#include "qemu/module.h"
#include "qemu/timer.h"

#define TYPE_RCD330_VIP "rcd330-vip"
OBJECT_DECLARE_SIMPLE_TYPE(Rcd330VipState, RCD330_VIP)

#define IPCL_MAX_FRAME      1024
#define VIP_QUEUE_CAP       128

typedef struct {
    uint8_t data[IPCL_MAX_FRAME];
    uint16_t len;
} IpclFrame;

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
    QEMUTimer *pwr_hold_timer;
    bool pwr_btn_down;
    bool pwr_reboot_fired;
    uint16_t held_keys_mask;

    /* SPI IPCL transfer state */
    bool cs_active;
    SpiPhase phase;
    uint16_t hdr_idx;
    uint8_t hdr_rx[2];
    uint8_t hdr_tx[2];

    uint16_t data_idx;
    uint16_t host_tx_len;
    uint16_t vip_tx_len;
    uint8_t host_rx_buf[IPCL_MAX_FRAME];
    uint8_t vip_tx_buf[IPCL_MAX_FRAME];

    /* Outgoing VIP -> SoC queue */
    IpclFrame queue[VIP_QUEUE_CAP];
    int q_head;
    int q_tail;
    int q_count;

    /* Control socket line buffer */
    char cmd_buf[4096];
    int cmd_len;
    bool cmd_overflow;

    /* Simulated vehicle & power state */
    bool startup_synced;
    uint8_t ign_state;      /* 0=OFF, 1=CL_S, 2=CL_15 */
    uint8_t pwr_off;        /* 0=ON (RUN/TEMP_ON), 1=OFF (STANDBY/OFF_USER) */
    uint8_t cl_58;          /* PQ Terminal 58 illumination (0=OFF, 1=ON) */
    uint8_t cl_58d;         /* MQB Terminal 58d display backlight PWM (0..100) */
    uint8_t cl_58s;         /* MQB Terminal 58s switch backlight PWM (0..100) */
    uint8_t light_sensor;   /* PQ ambient light sensor (0..253; 254=hold, 255=fault) */
    uint16_t batt_dv;       /* 12V battery voltage in 0.1 V (60..160, default 126=12.6V) */
    uint8_t rev_gear;       /* 0=forward, 1=reverse */
    uint16_t speed_kmh;
    uint16_t rpm;
    uint8_t fuel_pct;
    int8_t ext_temp_c;
    uint8_t temp_unit_f;    /* 0=C, 1=F */
    uint8_t rhd;            /* 0=LHD, 1=RHD */
    uint8_t doors_mask;
    uint8_t lights_mask;
    uint8_t handbrake;
    uint8_t vol_level;      /* 0..30 */
    uint8_t muted;          /* 0/1 */
    uint8_t dsp_bal;        /* 0..18 (center 9) */
    uint8_t dsp_fad;        /* 0..18 (center 9) */
    uint8_t dsp_bass;       /* 0..18 (center 9) */
    uint8_t dsp_mid;        /* 0..18 (center 9) */
    uint8_t dsp_treb;       /* 0..18 (center 9) */
    uint8_t popup_mode;     /* 0=off, 1=OPS, 3/4=RVC */
    uint8_t backlight_on;   /* 1=ON (0x08:0x03 [0x04]), 0=OFF (0x08:0x03 [0x05]) */
    uint8_t aux_connected;  /* 0=unplugged, 1=plugged */
    uint8_t ecall_mute_pin; /* hardware eCall/telematics mute pin (0=inactive, 1=active) */
    uint8_t safe_code_locked; /* 0=unlocked, 1=Safe Code locked */
    uint8_t delivery_mode;  /* 0=normal customer mode, 1=delivery/transport mode */
    uint32_t odometer_km;   /* 24-bit odometer km (0x06:0x0c [0x03, b2, b1, b0]) */
    uint8_t can_lang_valid; /* 0=keep PSS lang, 1=apply can_lang_code */
    uint8_t can_lang_code;  /* BAP/CAN language code in IPCL(0x06, 0x08)[1] */

    /* Last saved HMI audio mode (IPCL 0x08:0x03 [0x01] / 0x08:0x02 [0x81]) */
    uint8_t audio_pri;
    uint8_t audio_sec;
    uint8_t audio_main_page;
    uint8_t audio_sub_page;

    /* VRM, hardware identity, coding & OPS configuration */
    uint8_t platform;       /* 1=PQ, 2=MQB */
    uint8_t brand;          /* 1=SKODA, 2=VW */
    uint8_t vehicle;        /* PQ: 1..26 (default 0x13=VW370), MQB: 0x32..0x52 */
    uint8_t can_speed;      /* 1=HS (500k), 2=LS (100k) */
    char part_num[12];      /* 11-char ASCII + NUL */
    char hw_ver[4];         /* 3-char ASCII + NUL */
    char serial_num[15];    /* 14-char ASCII + NUL */
    uint8_t coding[25];
    uint8_t coding_len;     /* 7 for PQ, 25 for MQB */
    uint8_t speakers;       /* 2 or 4 */
    uint8_t eng_mode;       /* PQ Adaptation Ch 50: 0 or 1 */
    uint8_t threshold_high; /* PQ Adaptation Ch 36: default 5 */
    uint8_t ml_country_code;/* PQ Adaptation Ch 47: MirrorLink country code */
    uint8_t ops_sensors[4]; /* [front, rear, right, left] */

    /* Startup qdev overrides applied in vip_realize (headless / coding-file parity) */
    uint8_t prop_platform;
    uint8_t prop_brand;
    uint8_t prop_vehicle;
    uint8_t prop_can_speed;
    uint8_t prop_speakers;
    uint8_t prop_eng_mode;
    char *prop_part_num;
    char *prop_coding_hex;

    /* Non-volatile VIP warm RAM for opt/pss type-3 blocks 0..8 (326 bytes used) */
    uint8_t pss_warm_ram[512];

    /* AM/FM Tuner simulation */
    QEMUTimer *tuner_timer;
    uint16_t fm_freq;          /* in 10 kHz units (FM) or 1 kHz units (AM) */
    uint16_t tuner_saved_freq; /* start freq for seek/scan/autostore cancel */
    uint8_t tuner_band;        /* 0..2=FM1..3, 3..5=AM1..3 */
    uint8_t tuner_state;       /* 0x00=idle, 0x01=tuned, 0x02..0x0d active ops */
    uint8_t tuner_op;          /* VIP_TUNER_OP_* timer state */
    bool tuner_op_down;        /* active seek/repeat/scan direction */
    uint8_t active_preset;     /* 1..5 within active sub-bank, 0=none */
    uint8_t seek_mode;         /* 0x00=all, 0x07, 0x08 */
    uint8_t sort_mode;         /* 0x00=freq, 0x09=alpha, 0x0a=signal */
    uint16_t tuner_presets[36];/* 6 banks (FM1..3, AM1..3) * 6 words */
    bool tuner_trace;          /* TUNER_TRACE -> EVT TUNERCMD / EVT TUNER */
    char rds_ps[9];            /* 8-char RDS PS name */
    char rds_rt[73];           /* 72-char legacy display string */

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

    /* Optional RH850 co-simulation socket bridge (bridge-chr property) */
    CharFrontend bridge_chr;
    bool bridge_enabled;
    bool bridge_srq_low;
    bool bridge_tx_inflight;
    VipBridgeState bridge_state;
    QEMUTimer *bridge_timer;
    QEMUTimer *bridge_can_timer;
    QEMUTimer *bridge_swc_timer;
    uint8_t bridge_swc_cnt;
    uint8_t bridge_boot_phase;
    bool bridge_rx_saw_sc_state;
    bool bridge_rx_saw_mute_in;
    bool bridge_ops_active;
    uint8_t bridge_ops_ack_pending;
    uint8_t bridge_ops_dist[4];
    uint8_t can_time_year;  /* years since 2000 (0..127) */
    uint8_t can_time_month; /* 1..12 */
    uint8_t can_time_day;   /* 1..31 */
    uint8_t can_time_hour;  /* 0..23 */
    uint8_t can_time_min;   /* 0..59 */
    uint8_t can_time_sec;   /* 0..59 */
    uint8_t time_24h;       /* 0=24h, 1=12h (CAN 0x60e b0 bit 7) */
    uint8_t bridge_rx_accum[sizeof(VipBridgeHdr) + VIP_BRIDGE_MAX_PAYLOAD];
    size_t bridge_rx_len;
    IpclFrame bridge_tx_q[VIP_QUEUE_CAP];
    int bridge_tx_head;
    int bridge_tx_tail;
    int bridge_tx_count;
};

MemoryRegion *rcd330_vip_mmio(DeviceState *dev);

static uint16_t ipcl_crc16(const uint8_t *buf, size_t len)
{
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
                               const uint8_t *buf, uint16_t len)
{
    if (!qemu_chr_fe_backend_connected(&s->chr)) {
        return;
    }
    g_autoptr(GString) msg = g_string_new(prefix);
    for (uint16_t i = 0; i < len; i++) {
        g_string_append_printf(msg, "%02x", buf[i]);
    }
    g_string_append_c(msg, '\n');
    vip_notify_host(s, msg->str);
}

static void vip_notify_audio(Rcd330VipState *s)
{
    g_autofree char *msg = g_strdup_printf(
        "AUDIO VOL=%u MUTE=%u BAL=%u FAD=%u BASS=%u MID=%u TREB=%u\n",
        s->vol_level, s->muted, s->dsp_bal, s->dsp_fad,
        s->dsp_bass, s->dsp_mid, s->dsp_treb);
    vip_notify_host(s, msg);
}

static void vip_pulse_srq(Rcd330VipState *s)
{
    if (!s->srq_low) {
        s->srq_low = true;
        qemu_irq_lower(s->srq_irq);
        timer_mod(s->srq_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000000);
    }
}

static void vip_srq_timer_cb(void *opaque)
{
    Rcd330VipState *s = RCD330_VIP(opaque);
    if (s->srq_low) {
        s->srq_low = false;
        qemu_irq_raise(s->srq_irq);
        if (s->q_count > 0) {
            /* Keep line high for 2 ms before issuing next falling edge */
            timer_mod(s->srq_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 2000000);
        }
    } else if (s->q_count > 0) {
        vip_pulse_srq(s);
    }
}

static void vip_enqueue_ipcl(Rcd330VipState *s, uint8_t grp, uint8_t sub,
                             const uint8_t *payload, uint16_t plen)
{
    if (s->q_count >= VIP_QUEUE_CAP || plen + 8 > IPCL_MAX_FRAME) {
        return;
    }
    IpclFrame *f = &s->queue[s->q_tail];
    uint16_t sub_len = 4 + plen;
    uint16_t total = 2 + sub_len + 2; /* [total_hi, total_lo, sub_hi, sub_lo, grp, sub, payload..., crc_hi, crc_lo] */
    f->data[0] = (total >> 8) & 0xff;
    f->data[1] = total & 0xff;
    f->data[2] = (sub_len >> 8) & 0xff;
    f->data[3] = sub_len & 0xff;
    f->data[4] = grp;
    f->data[5] = sub;
    if (plen > 0 && payload) {
        memcpy(&f->data[6], payload, plen);
    }
    uint16_t crc = ipcl_crc16(f->data, 6 + plen);
    f->data[6 + plen] = (crc >> 8) & 0xff;
    f->data[7 + plen] = crc & 0xff;
    f->len = total;

    s->q_tail = (s->q_tail + 1) % VIP_QUEUE_CAP;
    s->q_count++;

    if (s->tuner_trace && grp == 0x05 && sub == 0x00 && plen > 0 && payload) {
        vip_notify_hex_evt(s, "EVT TUNER ", payload, plen);
    }

    vip_pulse_srq(s);
}

static uint8_t vip_current_pwr_mode(const Rcd330VipState *s)
{
    /*
     * PWR_STATE_* enum (opt/pwr_agent 0xafe4):
     *   2 = PWR_STATE_STANDBY   (IGN OFF, screen black 0x26, Groups 1..6 -> WS_IDLE)
     *   3 = PWR_STATE_RUN       (IGN ON, normal operation)
     *   6 = PWR_STATE_TEMP_ON   (IGN OFF, user pressed POWER for 30-min run)
     *   7 = PWR_STATE_OFF_USER  (IGN ON, user pressed POWER -> clock 0x5c / black 0x26)
     */
    if (s->ign_state == 0) {
        return s->pwr_off ? 2 : 6;
    }
    return s->pwr_off ? 7 : 3;
}

static void vip_send_clamp_state(Rcd330VipState *s)
{
    /*
     * IPCL(0x06, 0x04) -> VMF(0xA2, 0x03) (vipImage.bin 0x2d29c / VBAPProxy 0xb9970:2454):
     *   [0]=CL_S (0/1), [1]=CL_15 (0/1), [2]=CL_58 (0/1, PQ illumination clamp)
     * Read by Engineering Testmode VETMSwCarMainPage (0x23cc20) and MQB lockouts.
     */
    uint8_t pl[3] = {
        (uint8_t)(s->ign_state >= 1 ? 1 : 0),
        (uint8_t)(s->ign_state >= 2 ? 1 : 0),
        (uint8_t)(s->cl_58 ? 1 : 0),
    };
    vip_enqueue_ipcl(s, 0x06, 0x04, pl, sizeof(pl));
}

static void vip_send_power_state(Rcd330VipState *s)
{
    /* Enqueue DEV_STS (0x01:0x03) BEFORE MODE_CHG (0x01:0x01) so VPowerProxy reads live CL_S/CL_15 */
    uint8_t dev_b0 = (uint8_t)((s->ign_state >= 2 ? 0x04 : 0x00) |
                               (s->ign_state >= 1 ? 0x01 : 0x00));
    uint8_t dev_pl[5] = { 0x05, dev_b0, 0x00, 0x00, 0x00 };
    uint8_t pwr_pl[4] = {
        0x03, vip_current_pwr_mode(s), 0x00,
        (uint8_t)(s->ign_state ? 1 : 0),
    };
    vip_enqueue_ipcl(s, 0x01, 0x03, dev_pl, sizeof(dev_pl));
    vip_enqueue_ipcl(s, 0x01, 0x01, pwr_pl, sizeof(pwr_pl));
    vip_send_clamp_state(s);
}

static uint8_t vip_batt_hw_state(uint16_t batt_dv)
{
    /* Matches vipImage.bin @0x558b0 voltage state table (0.1 V thresholds):
     *   0=<6.5V, 1=6.5..6.9V, 2=7.0..18.5V (normal), 3=18.6..19.5V, 4=>19.5V
     */
    if (batt_dv < 65) {
        return 0;
    }
    if (batt_dv < 70) {
        return 1;
    }
    if (batt_dv <= 185) {
        return 2;
    }
    if (batt_dv <= 195) {
        return 3;
    }
    return 4;
}

static void vip_send_battery_voltage(Rcd330VipState *s)
{
    /*
     * IPCL(0x08, 0x02) -> VMF(0x74, 0x01) [0x8b, hw_state, volt_dV_hi, volt_dV_lo]
     * Matches vipImage.bin 0x11aa6 case 0x13 & VPowerProxy 0x5bab4:2075.
     * Engineering Testmode VETMSwCarMainPage (0x23cc20) formats volt_dV as "%u.%u V".
     */
    uint8_t pl[4] = {
        0x8b,
        vip_batt_hw_state(s->batt_dv),
        (uint8_t)((s->batt_dv >> 8) & 0xff),
        (uint8_t)(s->batt_dv & 0xff),
    };
    vip_enqueue_ipcl(s, 0x08, 0x02, pl, sizeof(pl));
}

static void vip_send_bem_car_info(Rcd330VipState *s)
{
    /*
     * IPCL(0x06, 0x08) -> VMF(0xA2, 0x06) (vipImage.bin 0x2d360 / VBAPProxy 0xb9970:2538):
     *   [0]=lang_valid (0=keep PSS lang), [1]=lang_code,
     *   [2]=BEM Stage 1 low-battery warning (<=11.5V -> popup 0x6b "Attention: 12V battery low..."),
     *   [3]=BEM Stage 2 critical shutdown (<=10.5V -> popup 0x64 "12V battery almost drained..."),
     *   [4]=0, [5]=trunk_open, [6]=rev_gear,
     *   [7]=10, [8..17]="V03.70.03\0", [23]=10, [24..33]="V03.05.01\0"
     * Note: On PQ, VBAPProxy (0xb7130) shows battery popups when CL_15 is OFF (CL_S/ACC)
     * and auto-dismisses them when CL_15 turns ON; on MQB they show in any ignition state.
     */
    uint8_t pl[38];
    memset(pl, 0, sizeof(pl));
    pl[0] = s->can_lang_valid ? 1 : 0;
    pl[1] = s->can_lang_code;
    pl[2] = (s->batt_dv <= 115) ? 1 : 0;
    pl[3] = (s->batt_dv <= 105) ? 1 : 0;
    pl[5] = (s->doors_mask & 16) ? 1 : 0;
    pl[6] = s->rev_gear ? 1 : 0;
    pl[7] = 10;
    memcpy(&pl[8], "V03.70.03", 10);
    pl[23] = 10;
    memcpy(&pl[24], "V03.05.01", 10);
    vip_enqueue_ipcl(s, 0x06, 0x08, pl, sizeof(pl));
}

static void vip_send_audio_mode(Rcd330VipState *s)
{
    uint8_t pl[5] = {
        0x81, s->audio_pri, s->audio_sec,
        s->audio_main_page, s->audio_sub_page,
    };
    vip_enqueue_ipcl(s, 0x08, 0x02, pl, sizeof(pl));
}

static bool vip_is_rvc_coded(const Rcd330VipState *s)
{
    if (s->platform == 2) {
        return (s->coding_len >= 20) && ((s->coding[19] & 0x10) != 0);
    }
    return (s->coding_len >= 4) && ((s->coding[3] & 0x40) != 0);
}

static bool vip_is_ops_enabled(const Rcd330VipState *s)
{
    return (s->ops_sensors[0] | s->ops_sensors[1] |
            s->ops_sensors[2] | s->ops_sensors[3]) != 0;
}

static void vip_send_vrm(Rcd330VipState *s)
{
    /*
     * IPCL(0x0E, 0x02) -> VMF(0x10, 0x05) -> opt/pwr_agent -> PA_OUT_VRM_INTO (0x0C:0x06):
     *   [0]=0x02, [1]=platform (1=PQ/2=MQB), [2]=brand (1=SKODA/2=VW),
     *   [3]=vehicle, [4]=0, [5..15]=part_num[11], [16]=can_speed (1=HS/2=LS)
     */
    uint8_t pl[17];
    memset(pl, 0, sizeof(pl));
    pl[0] = 0x02;
    pl[1] = s->platform;
    pl[2] = s->brand;
    pl[3] = s->vehicle;
    pl[4] = 0x00;
    memcpy(&pl[5], s->part_num, 11);
    pl[16] = s->can_speed;
    vip_enqueue_ipcl(s, 0x0e, 0x02, pl, sizeof(pl));
}

static void vip_send_hw_info(Rcd330VipState *s)
{
    /*
     * IPCL(0x0E, 0x02) [0x04] (verified in vipImage.bin 0x13894 case 3):
     *   [0]=0x04, [1..11]=part_num[11], [12..14]=hw_ver[3], [15..28]=serial[14]
     */
    uint8_t pl[29];
    memset(pl, ' ', sizeof(pl));
    pl[0] = 0x04;
    memcpy(&pl[1], s->part_num, 11);
    memcpy(&pl[12], s->hw_ver, 3);
    memcpy(&pl[15], s->serial_num, 14);
    vip_enqueue_ipcl(s, 0x0e, 0x02, pl, sizeof(pl));
}

static void vip_send_ops_config(Rcd330VipState *s)
{
    /* IPCL(0x0C, 0x02) -> VMF(0x70, 0x01) 0x0C: MSG_BAP_IPCL_SENSOR_MUMBER */
    uint8_t pl[5] = {
        0x0c, s->ops_sensors[0], s->ops_sensors[1],
        s->ops_sensors[2], s->ops_sensors[3],
    };
    vip_enqueue_ipcl(s, 0x0c, 0x02, pl, sizeof(pl));

    /* On MQB, also enable BAP OPS adaptation (0x70) so VBAPProxy FUN_000afbe4 passes */
    if (s->platform == 2) {
        uint8_t adapt[49];
        memset(adapt, 0, sizeof(adapt));
        adapt[0] = 0x70;
        adapt[3] = vip_is_ops_enabled(s) ? 0x03 : 0x00;
        vip_enqueue_ipcl(s, 0x0c, 0x02, adapt, sizeof(adapt));
    }
}

static void vip_send_diag_u8(Rcd330VipState *s, uint8_t action_id, uint8_t val)
{
    uint8_t pl[5] = { 0x04, 0x06, 0x00, action_id, val };
    vip_enqueue_ipcl(s, 0x07, 0x01, pl, sizeof(pl));
}

static void vip_send_speakers(Rcd330VipState *s)
{
    /* IPCL(0x07, 0x01) actionId=0x01 (vipImage.bin 0x216da) -> opt/diag 0xe028 -> VDiagProxy+9 */
    vip_send_diag_u8(s, 0x01, s->speakers);
}

static void vip_send_eng_mode(Rcd330VipState *s)
{
    /* IPCL(0x07, 0x01) actionId=0x07 (vipImage.bin 0x232ec, PQ Ch 50) -> opt/diag -> VDiagProxy+0xe */
    vip_send_diag_u8(s, 0x07, s->eng_mode ? 1 : 0);
}

static void vip_send_threshold_high(Rcd330VipState *s)
{
    /* IPCL(0x07, 0x01) actionId=0x09 (vipImage.bin 0x23320, PQ Ch 36) -> opt/diag */
    vip_send_diag_u8(s, 0x09, s->threshold_high);
}

static void vip_send_ml_country_code(Rcd330VipState *s)
{
    /* IPCL(0x07, 0x01) actionId=0x0a (vipImage.bin 0x23354, PQ Ch 47) -> opt/diag */
    vip_send_diag_u8(s, 0x0a, s->ml_country_code);
}

static void vip_send_coding(Rcd330VipState *s)
{
    /* IPCL(0x07, 0x01) actionId=0x05 (vipImage.bin 0x23158) -> opt/diag 0x13660 */
    uint8_t n = (s->platform == 2) ? 25 : 7;
    if (n > s->coding_len) {
        n = s->coding_len;
    }
    if (n == 0) {
        return;
    }
    uint8_t pl[4 + 25];
    pl[0] = (uint8_t)(3 + n);
    pl[1] = 0x06;
    pl[2] = 0x00;
    pl[3] = 0x05;
    memcpy(&pl[4], s->coding, n);
    vip_enqueue_ipcl(s, 0x07, 0x01, pl, (uint16_t)(4 + n));
}

static void vip_send_popup_ack(Rcd330VipState *s, uint8_t mode, uint8_t rvc_flag)
{
    /* IPCL(0x0C, 0x02) -> VMF(0x70, 0x01) CarIfPopupCmd_Acknowledge: [0x4B, 0x02, mode, rvc_flag] */
    s->popup_mode = mode;
    uint8_t pl[4] = { 0x4b, 0x02, mode, rvc_flag };
    vip_enqueue_ipcl(s, 0x0c, 0x02, pl, sizeof(pl));
}

static void vip_send_car_status(Rcd330VipState *s)
{
    /*
     * IPCL(0x06, 0x06) -> VMF(0xA2, 0x05) (vipImage.bin 0x2d554 / VBAPProxy 0xb9970:2468):
     *   [0]=PQ light_sensor (0..253; 254=hold, 255=fault),
     *   [1]=ext_temp_raw ((C + 50) * 2; 0x01..0xFE valid),
     *   [2]=unit (0=C, 1=F),
     *   [3]=PQ: temp_invalid (0=valid) | MQB: CL_58d (0..100),
     *   [4]=PQ: 0                      | MQB: CL_58s (0..100),
     *   [5]=night_mode (1 when CL_58 / CL_58d active; drives CarPlay/AA/MirrorLink night mode),
     *   [6]=rhd (0=LHD, 1=RHD)
     */
    int tc = s->ext_temp_c;
    if (tc < -49) {
        tc = -49;
    } else if (tc > 77) {
        tc = 77;
    }
    uint8_t temp_raw = (uint8_t)((tc + 50) * 2);
    uint8_t b3 = (s->platform == 2) ? s->cl_58d : 0;
    uint8_t b4 = (s->platform == 2) ? s->cl_58s : 0;
    uint8_t night = (s->platform == 2) ? (s->cl_58d > 0 ? 1 : 0) : (s->cl_58 ? 1 : 0);
    uint8_t pl[7] = { s->light_sensor, temp_raw, s->temp_unit_f ? 1 : 0, b3, b4, night, s->rhd ? 1 : 0 };
    vip_enqueue_ipcl(s, 0x06, 0x06, pl, sizeof(pl));

    if (s->platform == 2) {
        int16_t t10 = (int16_t)(tc * 10);
        uint8_t mqb_pl[5] = {
            0x55,
            (uint8_t)(((uint16_t)t10 >> 8) & 0xff),
            (uint8_t)((uint16_t)t10 & 0xff),
            s->temp_unit_f ? 1 : 0,
            0x01,
        };
        vip_enqueue_ipcl(s, 0x0c, 0x02, mqb_pl, sizeof(mqb_pl));
    }
}

#define VIP_FM_MIN_FREQ       8750u
#define VIP_FM_MAX_FREQ       10800u
#define VIP_AM_MIN_FREQ       531u
#define VIP_AM_MAX_FREQ       1602u
#define VIP_FM_PRESET_EMPTY   0x3200u /* > 0x2a30 max FM (vipImage.bin 0x33e56) */
#define VIP_AM_PRESET_EMPTY   0xa0abu /* > 20000 max AM (vipImage.bin 0x33e56) */

enum {
    VIP_TUNER_OP_NONE = 0,
    VIP_TUNER_OP_SEEK,
    VIP_TUNER_OP_REPEAT_SEEK,
    VIP_TUNER_OP_SCAN_SEEK,
    VIP_TUNER_OP_SCAN_DWELL,
    VIP_TUNER_OP_AUTOSTORE,
    VIP_TUNER_OP_INIT_AUTOSTORE,
};

enum {
    VIP_TUNER_ST_IDLE = 0x00,
    VIP_TUNER_ST_TUNED = 0x01,
    VIP_TUNER_ST_SEEK_UP = 0x02,
    VIP_TUNER_ST_SEEK_DN = 0x03,
    VIP_TUNER_ST_REP_UP = 0x04,
    VIP_TUNER_ST_REP_DN = 0x05,
    VIP_TUNER_ST_SCAN_UP = 0x06,
    VIP_TUNER_ST_SCAN_DN = 0x07,
    VIP_TUNER_ST_SCAN_DWELL = 0x08,
    VIP_TUNER_ST_AUTOSTORE = 0x09,
    VIP_TUNER_ST_INIT_AS_FM = 0x0c,
    VIP_TUNER_ST_INIT_AS_AM = 0x0d,
};

typedef struct {
    uint16_t freq;
    const char *ps;
    const char *rt;
    uint8_t sig;
} VipFmPreset;

static const VipFmPreset vip_fm_presets[] = {
    { 8750,  "VW RADIO", "VW RCD 330 QEMU Live FM/RDS Simulation - 87.5 MHz", 85 },
    { 9120,  "BAYERN 3", "BAYERN 3 - Hits & Traffic Service - 91.2 MHz", 92 },
    { 9580,  "RCD 330 ", "RCD 330 Desay SV / Visteon Infotainment - 95.8 MHz", 96 },
    { 9850,  "SWR3    ", "SWR3 - Mehr Hits, Mehr Kicks - 98.5 MHz", 88 },
    { 10140, "RADIO 1 ", "RADIO 1 - Digital Stereo Broadcast - 101.4 MHz", 80 },
    { 10460, "CLASSIC ", "CLASSIC FM - Symphony Orchestra Live - 104.6 MHz", 76 },
};

static const VipFmPreset vip_am_presets[] = {
    { 531,   "        ", "RCD 330 QEMU AM Tuner - 531 kHz", 72 },
    { 720,   "        ", "RCD 330 QEMU AM Tuner - 720 kHz", 78 },
    { 855,   "        ", "RCD 330 QEMU AM Tuner - 855 kHz", 82 },
    { 999,   "        ", "RCD 330 QEMU AM Tuner - 999 kHz", 90 },
    { 1215,  "        ", "RCD 330 QEMU AM Tuner - 1215 kHz", 75 },
    { 1440,  "        ", "RCD 330 QEMU AM Tuner - 1440 kHz", 68 },
};

static bool vip_tuner_is_am(const Rcd330VipState *s)
{
    return s->tuner_band >= 3;
}

static uint16_t vip_tuner_empty_word(bool is_am)
{
    return is_am ? VIP_AM_PRESET_EMPTY : VIP_FM_PRESET_EMPTY;
}

static bool vip_tuner_preset_valid(uint16_t freq, bool is_am)
{
    return is_am
        ? (freq >= VIP_AM_MIN_FREQ && freq <= 20000u)
        : (freq >= VIP_FM_MIN_FREQ && freq <= 0x2a30u);
}

static uint8_t vip_tuner_stop_op(Rcd330VipState *s, uint16_t *saved_freq)
{
    uint8_t prev_op = s->tuner_op;
    if (saved_freq) {
        *saved_freq = s->tuner_saved_freq;
    }
    if (s->tuner_timer) {
        timer_del(s->tuner_timer);
    }
    s->tuner_op = VIP_TUNER_OP_NONE;
    s->tuner_saved_freq = 0;
    return prev_op;
}

static void vip_tuner_reset_presets(Rcd330VipState *s, bool reset_fm, bool reset_am)
{
    for (size_t b = 0; b < 6; b++) {
        bool am = b >= 3;
        if ((am && !reset_am) || (!am && !reset_fm)) {
            continue;
        }
        s->tuner_presets[b * 6] = 0x0000;
        for (size_t slot = 1; slot <= 5; slot++) {
            s->tuner_presets[b * 6 + slot] = vip_tuner_empty_word(am);
        }
    }
}

static bool vip_tuner_slot_loc(bool is_am, uint8_t one_based,
                               uint8_t *out_bank, uint8_t *out_slot)
{
    uint8_t raw = one_based & 0x7fu;
    if (raw < 1 || raw > 15) {
        return false;
    }
    uint8_t idx0 = raw - 1u;
    *out_bank = (uint8_t)((is_am ? 3u : 0u) + (idx0 / 5u));
    *out_slot = (uint8_t)((idx0 % 5u) + 1u);
    return true;
}

static void vip_update_rds_from_freq(Rcd330VipState *s)
{
    if (vip_tuner_is_am(s)) {
        snprintf(s->rds_ps, sizeof(s->rds_ps), "AM %u", s->fm_freq);
        snprintf(s->rds_rt, sizeof(s->rds_rt),
                 "RCD 330 QEMU AM Tuner - %u kHz", s->fm_freq);
        return;
    }
    for (size_t i = 0; i < ARRAY_SIZE(vip_fm_presets); i++) {
        if (s->fm_freq == vip_fm_presets[i].freq) {
            pstrcpy(s->rds_ps, sizeof(s->rds_ps), vip_fm_presets[i].ps);
            pstrcpy(s->rds_rt, sizeof(s->rds_rt), vip_fm_presets[i].rt);
            return;
        }
    }
    snprintf(s->rds_ps, sizeof(s->rds_ps), "FM %u.%u",
             s->fm_freq / 100, (s->fm_freq % 100) / 10);
    snprintf(s->rds_rt, sizeof(s->rds_rt),
             "RCD 330 QEMU FM Tuner - %u.%02u MHz Stereo RDS",
             s->fm_freq / 100, s->fm_freq % 100);
}

#define VIP_STATION_LIST_LEN ARRAY_SIZE(vip_fm_presets)

static void vip_build_sorted_station_list(const Rcd330VipState *s, bool for_am,
                                          VipFmPreset sorted[VIP_STATION_LIST_LEN])
{
    QEMU_BUILD_BUG_ON(ARRAY_SIZE(vip_am_presets) != ARRAY_SIZE(vip_fm_presets));
    const VipFmPreset *src = for_am ? vip_am_presets : vip_fm_presets;
    memcpy(sorted, src, sizeof(VipFmPreset) * VIP_STATION_LIST_LEN);

    if (s->sort_mode == 0x09) {
        /* Sort alphabetically by PS */
        for (size_t i = 0; i < VIP_STATION_LIST_LEN; i++) {
            for (size_t j = i + 1; j < VIP_STATION_LIST_LEN; j++) {
                if (strncmp(sorted[j].ps, sorted[i].ps, 8) < 0) {
                    VipFmPreset tmp = sorted[i];
                    sorted[i] = sorted[j];
                    sorted[j] = tmp;
                }
            }
        }
    } else if (s->sort_mode == 0x0a) {
        /* Sort by signal strength descending */
        for (size_t i = 0; i < VIP_STATION_LIST_LEN; i++) {
            for (size_t j = i + 1; j < VIP_STATION_LIST_LEN; j++) {
                if (sorted[j].sig > sorted[i].sig) {
                    VipFmPreset tmp = sorted[i];
                    sorted[i] = sorted[j];
                    sorted[j] = tmp;
                }
            }
        }
    }
}

static void vip_send_station_list_band(Rcd330VipState *s, bool for_am)
{
    /*
     * IPCL(0x05, 0x00) -> VMF(0x6f, 0x00) VAMFMProxy case 0x40 (0xae28c):
     *   [0x40, list_band (1=FM, 2=AM), entries...] where each 12-byte entry is:
     *   [freq_lo, freq_hi, flags, ps[0..7], sig]
     */
    VipFmPreset sorted[VIP_STATION_LIST_LEN];
    vip_build_sorted_station_list(s, for_am, sorted);

    uint8_t list[2 + VIP_STATION_LIST_LEN * 12];
    memset(list, 0, sizeof(list));
    list[0] = 0x40;
    list[1] = for_am ? 0x02 : 0x01;
    for (size_t i = 0; i < VIP_STATION_LIST_LEN; i++) {
        uint8_t *e = &list[2 + i * 12];
        e[0] = (uint8_t)(sorted[i].freq & 0xff);
        e[1] = (uint8_t)((sorted[i].freq >> 8) & 0xff);
        e[2] = for_am ? 0x00 : 0x03;
        memset(&e[3], for_am ? '\0' : ' ', 8);
        if (!for_am) {
            size_t pslen = strlen(sorted[i].ps);
            if (pslen > 8) {
                pslen = 8;
            }
            memcpy(&e[3], sorted[i].ps, pslen);
        }
        e[11] = sorted[i].sig;
    }
    vip_enqueue_ipcl(s, 0x05, 0x00, list, sizeof(list));
}

static void vip_send_station_list(Rcd330VipState *s)
{
    vip_send_station_list_band(s, vip_tuner_is_am(s));
}

static void vip_send_presets(Rcd330VipState *s)
{
    /*
     * IPCL(0x05, 0x00) -> VMF(0x6f, 0x00) VAMFMProxy case 0x3f (0xae28c -> 0x199278 -> 0x1232e4):
     *   [0x3f, uint16_le presets[36]] (73 bytes = 0x3f + 0x48-byte preset matrix)
     *   Banks 0..2 = FM1..3, banks 3..5 = AM1..3; word 0 unused, words 1..5 = slots 1..5.
     */
    uint8_t buf[1 + 72];
    buf[0] = 0x3f;
    for (size_t i = 0; i < 36; i++) {
        buf[1 + i * 2] = (uint8_t)(s->tuner_presets[i] & 0xff);
        buf[1 + i * 2 + 1] = (uint8_t)((s->tuner_presets[i] >> 8) & 0xff);
    }
    vip_enqueue_ipcl(s, 0x05, 0x00, buf, sizeof(buf));
}

static void vip_init_tuner_status_buf(const Rcd330VipState *s, uint8_t item,
                                      uint8_t buf[15])
{
    memset(buf, 0, 15);
    buf[0] = item;
    buf[1] = (uint8_t)(s->fm_freq & 0xff);
    buf[2] = (uint8_t)((s->fm_freq >> 8) & 0xff);
    memset(&buf[3], ' ', 8);
    size_t pslen = strlen(s->rds_ps);
    if (pslen > 8) {
        pslen = 8;
    }
    memcpy(&buf[3], s->rds_ps, pslen);
    buf[11] = s->tuner_band;
    buf[12] = s->active_preset;
}

static void vip_send_tuner_status_only(Rcd330VipState *s)
{
    /*
     * IPCL(0x05, 0x00) -> VMF(0x6f, 0x00) VAMFMProxy::RecieveVmfMsg (0xae28c):
     *   0x3d: [0x3d, freq_lo, freq_hi, ps[0..7], band, active_preset, state, 0] (15 bytes)
     */
    uint8_t st[15];
    vip_init_tuner_status_buf(s, 0x3d, st);
    st[13] = 0x00; /* Idle default; 0x09 is suppressed in 0x16d160 */
    if (s->tuner_state != VIP_TUNER_ST_IDLE) {
        st[13] = s->tuner_state;
    }
    vip_enqueue_ipcl(s, 0x05, 0x00, st, sizeof(st));
}

static void vip_send_tuner_status(Rcd330VipState *s)
{
    vip_send_tuner_status_only(s);
    vip_send_presets(s);
    vip_send_station_list(s);
}

static void vip_send_band_changed(Rcd330VipState *s)
{
    uint8_t bc[15];
    vip_init_tuner_status_buf(s, 0x3e, bc);
    bc[13] = 0x00; /* Idle default */
    if (s->tuner_state != VIP_TUNER_ST_IDLE) {
        bc[13] = s->tuner_state;
    }
    vip_enqueue_ipcl(s, 0x05, 0x00, bc, sizeof(bc));
}

static void vip_tuner_step_freq(Rcd330VipState *s, bool is_down, int steps)
{
    if (steps < 1) {
        steps = 1;
    }
    bool am = vip_tuner_is_am(s);
    int delta = steps * (am ? 9 : 10);
    int lo = am ? (int)VIP_AM_MIN_FREQ : (int)VIP_FM_MIN_FREQ;
    int hi = am ? (int)VIP_AM_MAX_FREQ : (int)VIP_FM_MAX_FREQ;
    int nf = (int)s->fm_freq + (is_down ? -delta : delta);
    if (nf > hi) {
        nf = lo;
    }
    if (nf < lo) {
        nf = hi;
    }
    s->fm_freq = (uint16_t)nf;
    s->active_preset = 0;
    vip_update_rds_from_freq(s);
}

static uint16_t vip_tuner_next_seek_freq(const Rcd330VipState *s, bool down)
{
    if (vip_tuner_is_am(s)) {
        /* AM: 9 kHz steps, stopping at the band edge */
        int nf = (int)s->fm_freq + (down ? -9 : 9);
        if (nf < (int)VIP_AM_MIN_FREQ) {
            nf = (int)VIP_AM_MIN_FREQ;
        } else if (nf > (int)VIP_AM_MAX_FREQ) {
            nf = (int)VIP_AM_MAX_FREQ;
        }
        return (uint16_t)nf;
    }
    if (!down) {
        for (size_t i = 0; i < ARRAY_SIZE(vip_fm_presets); i++) {
            if (vip_fm_presets[i].freq > s->fm_freq) {
                return vip_fm_presets[i].freq;
            }
        }
        return vip_fm_presets[0].freq;
    }
    for (size_t i = ARRAY_SIZE(vip_fm_presets); i > 0; i--) {
        if (vip_fm_presets[i - 1].freq < s->fm_freq) {
            return vip_fm_presets[i - 1].freq;
        }
    }
    return vip_fm_presets[ARRAY_SIZE(vip_fm_presets) - 1].freq;
}

static void vip_tuner_autostore_fill(Rcd330VipState *s, bool is_am)
{
    const VipFmPreset *src = is_am ? vip_am_presets : vip_fm_presets;
    VipFmPreset ranked[ARRAY_SIZE(vip_fm_presets)];
    memcpy(ranked, src, sizeof(ranked));
    for (size_t i = 0; i < ARRAY_SIZE(ranked); i++) {
        for (size_t j = i + 1; j < ARRAY_SIZE(ranked); j++) {
            if (ranked[j].sig > ranked[i].sig) {
                VipFmPreset tmp = ranked[i];
                ranked[i] = ranked[j];
                ranked[j] = tmp;
            }
        }
    }
    vip_tuner_reset_presets(s, !is_am, is_am);
    uint8_t base_bank = is_am ? 3 : 0;
    for (size_t i = 0; i < ARRAY_SIZE(ranked) && i < 6; i++) {
        uint8_t b = (uint8_t)(base_bank + (i / 5u));
        uint8_t slot = (uint8_t)((i % 5u) + 1u);
        s->tuner_presets[b * 6 + slot] = ranked[i].freq;
    }
    if (vip_tuner_is_am(s) == is_am) {
        s->tuner_band = base_bank;
        s->fm_freq = ranked[0].freq;
        s->active_preset = 1;
        vip_update_rds_from_freq(s);
    }
}

static void vip_tuner_timer_cb(void *opaque)
{
    Rcd330VipState *s = RCD330_VIP(opaque);
    switch (s->tuner_op) {
    case VIP_TUNER_OP_SEEK:
        s->fm_freq = vip_tuner_next_seek_freq(s, s->tuner_op_down);
        s->active_preset = 0;
        vip_update_rds_from_freq(s);
        s->tuner_op = VIP_TUNER_OP_NONE;
        s->tuner_saved_freq = 0;
        s->tuner_state = VIP_TUNER_ST_TUNED;
        vip_send_tuner_status_only(s);
        break;
    case VIP_TUNER_OP_REPEAT_SEEK:
        vip_tuner_step_freq(s, s->tuner_op_down, 1);
        vip_send_tuner_status_only(s);
        timer_mod(s->tuner_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 120000000ULL);
        break;
    case VIP_TUNER_OP_SCAN_SEEK:
        s->fm_freq = vip_tuner_next_seek_freq(s, s->tuner_op_down);
        s->active_preset = 0;
        vip_update_rds_from_freq(s);
        s->tuner_op = VIP_TUNER_OP_SCAN_DWELL;
        s->tuner_state = VIP_TUNER_ST_SCAN_DWELL;
        vip_send_tuner_status_only(s);
        timer_mod(s->tuner_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 5000000000ULL);
        break;
    case VIP_TUNER_OP_SCAN_DWELL:
        s->tuner_op = VIP_TUNER_OP_SCAN_SEEK;
        s->tuner_state = s->tuner_op_down ? VIP_TUNER_ST_SCAN_DN : VIP_TUNER_ST_SCAN_UP;
        vip_send_tuner_status_only(s);
        timer_mod(s->tuner_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 40000000ULL);
        break;
    case VIP_TUNER_OP_AUTOSTORE: {
        bool am = vip_tuner_is_am(s);
        vip_tuner_autostore_fill(s, am);
        s->tuner_op = VIP_TUNER_OP_NONE;
        s->tuner_saved_freq = 0;
        s->tuner_state = VIP_TUNER_ST_TUNED;
        vip_send_station_list_band(s, am);
        vip_send_presets(s);
        vip_send_tuner_status_only(s);
        break;
    }
    case VIP_TUNER_OP_INIT_AUTOSTORE: {
        bool am = vip_tuner_is_am(s);
        vip_tuner_autostore_fill(s, false);
        vip_tuner_autostore_fill(s, true);
        s->tuner_op = VIP_TUNER_OP_NONE;
        s->tuner_saved_freq = 0;
        s->tuner_state = VIP_TUNER_ST_TUNED;
        vip_send_station_list_band(s, am);
        vip_send_presets(s);
        vip_send_tuner_status_only(s);
        break;
    }
    default:
        s->tuner_op = VIP_TUNER_OP_NONE;
        break;
    }
}

static void vip_tuner_store_preset(Rcd330VipState *s, uint8_t one_based)
{
    uint8_t bank = 0, slot = 0;
    if (vip_tuner_slot_loc(vip_tuner_is_am(s), one_based, &bank, &slot)) {
        s->tuner_presets[bank * 6 + slot] = s->fm_freq;
        if (bank == s->tuner_band) {
            s->active_preset = slot;
        }
    }
    s->tuner_state = VIP_TUNER_ST_TUNED;
    vip_send_tuner_status_only(s);
    vip_send_presets(s);
}

static void vip_tuner_switch_band(Rcd330VipState *s, uint8_t new_band)
{
    s->tuner_band = (new_band < 6) ? new_band : (uint8_t)(new_band % 6);
    if (vip_tuner_is_am(s) && s->fm_freq >= 2000) {
        s->fm_freq = 999;
    } else if (!vip_tuner_is_am(s) && s->fm_freq < 2000) {
        s->fm_freq = 9580;
    }
    s->active_preset = 0;
    s->tuner_state = VIP_TUNER_ST_TUNED;
    vip_update_rds_from_freq(s);
    vip_send_band_changed(s);
    vip_send_tuner_status(s);
}

static void vip_tuner_apply_cancel_or_stop(Rcd330VipState *s, bool restore,
                                           uint16_t saved_freq)
{
    if (restore && saved_freq >= 500) {
        s->fm_freq = saved_freq;
        vip_update_rds_from_freq(s);
    }
    s->tuner_state = VIP_TUNER_ST_TUNED;
}

static void vip_handle_tuner_cmd(Rcd330VipState *s, const uint8_t *pl, uint16_t plen)
{
    if (plen < 1) {
        return;
    }
    if (plen >= 3 && pl[0] == 0x65) {
        vip_tuner_stop_op(s, NULL);
        uint16_t fq = ((uint16_t)pl[1] << 8) | pl[2];
        if (fq < 500) {
            fq = ((uint16_t)pl[2] << 8) | pl[1];
        }
        if (fq >= 500) {
            s->fm_freq = fq;
            if (fq < 2000) {
                if (s->tuner_band < 3) {
                    s->tuner_band = 3;
                }
            } else if (s->tuner_band >= 3) {
                s->tuner_band = 0;
            }
            s->active_preset = 0;
            vip_update_rds_from_freq(s);
        }
        s->tuner_state = VIP_TUNER_ST_TUNED;
        vip_send_tuner_status_only(s);
    } else if (plen >= 3 && pl[0] == 0x37) {
        if (pl[2] == 0x02 && (pl[1] == 0x00 || pl[1] == 0x01)) {
            /* 0xad5d4 / 0xad680: SeekUp / SeekDown */
            vip_tuner_stop_op(s, NULL);
            s->tuner_saved_freq = s->fm_freq;
            s->active_preset = 0;
            s->tuner_op = VIP_TUNER_OP_SEEK;
            s->tuner_op_down = (pl[1] != 0);
            s->tuner_state = s->tuner_op_down ? VIP_TUNER_ST_SEEK_DN : VIP_TUNER_ST_SEEK_UP;
            vip_send_tuner_status_only(s);
            timer_mod(s->tuner_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 40000000ULL);
        } else if (pl[2] == 0x00 && (pl[1] == 0x02 || pl[1] == 0x03)) {
            /* 0xad738 / 0xad7e8: SeekStop (02) / SeekCancel (03) */
            uint16_t saved = 0;
            uint8_t prev_op = vip_tuner_stop_op(s, &saved);
            bool active = (prev_op == VIP_TUNER_OP_SEEK ||
                           prev_op == VIP_TUNER_OP_REPEAT_SEEK);
            vip_tuner_apply_cancel_or_stop(s, pl[1] == 0x03 && active, saved);
            vip_send_tuner_status_only(s);
        } else if (pl[2] == 0x01) {
            /* 0xad560: [0x37, is_down | ((steps & 0xff) << 1), 0x01] */
            vip_tuner_stop_op(s, NULL);
            bool is_down = (pl[1] & 1) != 0;
            int steps = pl[1] >> 1;
            vip_tuner_step_freq(s, is_down, steps);
            s->tuner_state = VIP_TUNER_ST_TUNED;
            vip_send_tuner_status_only(s);
        }
    } else if (plen >= 2 && pl[0] == 0x38) {
        /* 0xad400 / 0xad4ac: ManualRepeatSeekUp (0) / Down (1) */
        vip_tuner_stop_op(s, NULL);
        s->tuner_saved_freq = s->fm_freq;
        s->tuner_op = VIP_TUNER_OP_REPEAT_SEEK;
        s->tuner_op_down = (pl[1] & 1) != 0;
        s->tuner_state = s->tuner_op_down ? VIP_TUNER_ST_REP_DN : VIP_TUNER_ST_REP_UP;
        vip_tuner_step_freq(s, s->tuner_op_down, 1);
        vip_send_tuner_status_only(s);
        timer_mod(s->tuner_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 120000000ULL);
    } else if (plen >= 2 && pl[0] == 0x30) {
        /* 0xaf164: band switch */
        vip_tuner_stop_op(s, NULL);
        vip_tuner_switch_band(s, pl[1]);
    } else if (pl[0] == 0x31) {
        vip_send_station_list(s);
    } else if (plen >= 2 && pl[0] == 0x33) {
        /* 0xad88c / vip 0x36322: band-type select (0x01=FM, 0x02=AM) */
        vip_tuner_stop_op(s, NULL);
        if (pl[1] == 0x01 && vip_tuner_is_am(s)) {
            vip_tuner_switch_band(s, 0);
        } else if (pl[1] == 0x02 && !vip_tuner_is_am(s)) {
            vip_tuner_switch_band(s, 3);
        } else {
            s->tuner_state = VIP_TUNER_ST_TUNED;
            vip_send_tuner_status_only(s);
        }
    } else if (plen >= 2 && pl[0] == 0x34) {
        /* 0xad8f4 / vip 0x36080: sub-band (0x0a..0x0f -> bands 0..5) */
        vip_tuner_stop_op(s, NULL);
        uint8_t nb = s->tuner_band;
        if (pl[1] >= 0x0a && pl[1] <= 0x0f) {
            nb = (uint8_t)(pl[1] - 0x0a);
        } else if (pl[1] == 0x12) {
            nb = (uint8_t)((s->tuner_band + 1) % 6);
        } else if (pl[1] == 0x13) {
            nb = (uint8_t)((s->tuner_band + 5) % 6);
        }
        vip_tuner_switch_band(s, nb);
    } else if (plen >= 2 && pl[0] == 0x35) {
        /* 0xad9b0: store preset (1..15) */
        vip_tuner_stop_op(s, NULL);
        vip_tuner_store_preset(s, pl[1]);
    } else if (plen >= 2 && pl[0] == 0x36) {
        /* 0xada68: recall preset (1..15) */
        vip_tuner_stop_op(s, NULL);
        bool am = vip_tuner_is_am(s);
        uint8_t raw = pl[1] & 0x7fu;
        uint8_t bank = s->tuner_band;
        uint8_t slot = 0;
        if (raw >= 1 && raw <= 5) {
            slot = raw;
        } else if (vip_tuner_slot_loc(am, raw, &bank, &slot)) {
            /* global 6..15 -> sub-bank 1..2 / 4..5 */
        }
        if (slot >= 1 && slot <= 5) {
            uint16_t pf = s->tuner_presets[bank * 6 + slot];
            if (vip_tuner_preset_valid(pf, bank >= 3)) {
                s->tuner_band = bank;
                s->fm_freq = pf;
                s->active_preset = slot;
                vip_update_rds_from_freq(s);
            }
        }
        s->tuner_state = VIP_TUNER_ST_TUNED;
        vip_send_tuner_status_only(s);
    } else if (pl[0] == 0x3a) {
        /* 0xaedb0: StationlistBack */
        vip_tuner_stop_op(s, NULL);
        s->tuner_state = VIP_TUNER_ST_TUNED;
        vip_send_tuner_status_only(s);
    } else if (pl[0] == 0x3b) {
        /* 0xad1a4: TunerList ETM monitor -> 0x3b (25 bytes) */
        uint8_t mon[25];
        memset(mon, 0, sizeof(mon));
        mon[0] = 0x3b;
        mon[1] = (uint8_t)(s->fm_freq & 0xff);
        mon[2] = (uint8_t)((s->fm_freq >> 8) & 0xff);
        memset(&mon[3], ' ', 8);
        size_t pslen = strlen(s->rds_ps);
        if (pslen > 8) {
            pslen = 8;
        }
        memcpy(&mon[3], s->rds_ps, pslen);
        mon[11] = s->tuner_band;
        mon[12] = vip_tuner_is_am(s) ? 0x00 : 0x03;
        vip_enqueue_ipcl(s, 0x05, 0x00, mon, sizeof(mon));
    } else if (plen >= 2 && pl[0] == 0x3c) {
        /* 0xad1f0: GetStationListInfo -> 0x40 */
        bool for_am = (pl[1] == 0x02) ? true
                    : (pl[1] == 0x01) ? false
                    : vip_tuner_is_am(s);
        vip_send_station_list_band(s, for_am);
    } else if (pl[0] == 0x3d) {
        /* 0xad104: GetCurrentInfo -> 0x3d */
        vip_send_tuner_status_only(s);
    } else if (plen >= 2 && pl[0] == 0x3e) {
        /* 0xadd30 / 0xadd84: AutoStore (00) / AutoStoreCancel (02) */
        uint16_t saved = 0;
        uint8_t prev_op = vip_tuner_stop_op(s, &saved);
        if (pl[1] == 0x02) {
            vip_tuner_apply_cancel_or_stop(
                s, prev_op == VIP_TUNER_OP_AUTOSTORE, saved);
            vip_send_station_list(s);
            vip_send_tuner_status_only(s);
        } else {
            s->tuner_saved_freq = s->fm_freq;
            s->tuner_op = VIP_TUNER_OP_AUTOSTORE;
            s->tuner_state = VIP_TUNER_ST_AUTOSTORE;
            timer_mod(s->tuner_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 40000000ULL);
        }
    } else if (plen >= 2 && pl[0] == 0x3f) {
        /* 0xade30 / 0xade7c: InitAutoStore (00) / InitAutoStoreCancel (02) */
        uint16_t saved = 0;
        uint8_t prev_op = vip_tuner_stop_op(s, &saved);
        if (pl[1] == 0x02) {
            vip_tuner_apply_cancel_or_stop(
                s, prev_op == VIP_TUNER_OP_INIT_AUTOSTORE, saved);
            vip_send_tuner_status_only(s);
        } else {
            s->tuner_saved_freq = s->fm_freq;
            s->tuner_op = VIP_TUNER_OP_INIT_AUTOSTORE;
            s->tuner_state = vip_tuner_is_am(s) ? VIP_TUNER_ST_INIT_AS_AM
                                                : VIP_TUNER_ST_INIT_AS_FM;
            vip_send_tuner_status_only(s);
            timer_mod(s->tuner_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 40000000ULL);
        }
    } else if (plen >= 2 && pl[0] == 0x40) {
        /* 0xadb2c / 0xadbd0 / 0xadc80: Scan (00/01), ScanStop (04), ScanCancel (06) */
        if (pl[1] == 0x00 || pl[1] == 0x01) {
            vip_tuner_stop_op(s, NULL);
            s->tuner_saved_freq = s->fm_freq;
            s->active_preset = 0;
            s->tuner_op = VIP_TUNER_OP_SCAN_SEEK;
            s->tuner_op_down = (pl[1] == 0x01);
            s->tuner_state = s->tuner_op_down ? VIP_TUNER_ST_SCAN_DN : VIP_TUNER_ST_SCAN_UP;
            vip_send_tuner_status_only(s);
            timer_mod(s->tuner_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 40000000ULL);
        } else if (pl[1] == 0x04 || pl[1] == 0x06) {
            uint16_t saved = 0;
            uint8_t prev_op = vip_tuner_stop_op(s, &saved);
            bool active = (prev_op == VIP_TUNER_OP_SCAN_SEEK ||
                           prev_op == VIP_TUNER_OP_SCAN_DWELL);
            vip_tuner_apply_cancel_or_stop(s, pl[1] == 0x06 && active, saved);
            vip_send_tuner_status_only(s);
        }
    } else if (plen >= 2 && pl[0] == 0x47) {
        /* 0xaeaf4: SetSortingSTL (0x00=freq, 0x09=alpha, 0x0a=sig) */
        s->sort_mode = pl[1];
    } else if (plen >= 2 && pl[0] == 0x48) {
        /* 0xae128: SetSeekmode (0x00, 0x07, 0x08) */
        s->seek_mode = pl[1];
    } else if (pl[0] == 0x49) {
        /* 0xae094: DeletePresetAll for current FM/AM band */
        vip_tuner_stop_op(s, NULL);
        bool am = vip_tuner_is_am(s);
        vip_tuner_reset_presets(s, !am, am);
        s->active_preset = 0;
        s->tuner_state = VIP_TUNER_ST_TUNED;
        vip_send_presets(s);
        vip_send_tuner_status_only(s);
    } else if (plen >= 2 && pl[0] == 0x4a) {
        /* 0xadff0: DeletePreset(i) */
        vip_tuner_stop_op(s, NULL);
        uint8_t bank = 0, slot = 0;
        bool am = vip_tuner_is_am(s);
        if (vip_tuner_slot_loc(am, pl[1], &bank, &slot)) {
            s->tuner_presets[bank * 6 + slot] = vip_tuner_empty_word(am);
            if (bank == s->tuner_band && s->active_preset == slot) {
                s->active_preset = 0;
            }
        }
        s->tuner_state = VIP_TUNER_ST_TUNED;
        vip_send_presets(s);
        vip_send_tuner_status_only(s);
    } else if (plen >= 2 && pl[0] == 0x4b) {
        /* 0xaec08 / 0xaecb0: StationOrPresetNext (00) / Previous (01) */
        vip_tuner_stop_op(s, NULL);
        bool down = (pl[1] & 1) != 0;
        bool am = vip_tuner_is_am(s);
        uint8_t base = am ? 3 : 0;
        uint8_t valid_banks[15];
        uint8_t valid_slots[15];
        int count = 0;
        int cur_idx = -1;
        for (uint8_t b = base; b < base + 3; b++) {
            for (uint8_t sl = 1; sl <= 5; sl++) {
                uint16_t f = s->tuner_presets[b * 6 + sl];
                if (vip_tuner_preset_valid(f, am)) {
                    if (b == s->tuner_band && sl == s->active_preset) {
                        cur_idx = count;
                    }
                    valid_banks[count] = b;
                    valid_slots[count] = sl;
                    count++;
                }
            }
        }
        if (count > 0) {
            int next_idx = (cur_idx < 0)
                ? (down ? count - 1 : 0)
                : ((cur_idx + (down ? count - 1 : 1)) % count);
            s->tuner_band = valid_banks[next_idx];
            s->active_preset = valid_slots[next_idx];
            s->fm_freq = s->tuner_presets[s->tuner_band * 6 + s->active_preset];
        } else {
            s->fm_freq = vip_tuner_next_seek_freq(s, down);
            s->active_preset = 0;
        }
        vip_update_rds_from_freq(s);
        s->tuner_state = VIP_TUNER_ST_TUNED;
        vip_send_tuner_status_only(s);
    } else if (plen >= 2 && pl[0] == 0x4c) {
        /* vip 0x33d78: tune 1-based station list index */
        vip_tuner_stop_op(s, NULL);
        bool am = vip_tuner_is_am(s);
        VipFmPreset sorted[VIP_STATION_LIST_LEN];
        vip_build_sorted_station_list(s, am, sorted);
        uint8_t idx = pl[1] ? (uint8_t)(pl[1] - 1) : 0;
        if (idx < VIP_STATION_LIST_LEN) {
            s->fm_freq = sorted[idx].freq;
            s->active_preset = 0;
            vip_update_rds_from_freq(s);
        }
        s->tuner_state = VIP_TUNER_ST_TUNED;
        vip_send_tuner_status_only(s);
    } else if (plen >= 3 && pl[0] == 0x4d) {
        /* 0xaee44: StationlistStorePreset(band/idx, slot) */
        vip_tuner_stop_op(s, NULL);
        vip_tuner_store_preset(s, pl[2]);
    } else if (pl[0] == 0x4e) {
        /* 0xae1f0: seek mode query -> 0x43 */
        uint8_t seek_mode[2] = { 0x43, s->seek_mode };
        vip_enqueue_ipcl(s, 0x05, 0x00, seek_mode, sizeof(seek_mode));
    } else if (pl[0] == 0x4f) {
        /* 0xaf298 / vip 0x365d6: band limits -> 0x44 (11 bytes) */
        static const uint8_t limits[11] = {
            0x44,
            0x2e, 0x22, /* FM min 8750 */
            0x30, 0x2a, /* FM max 10800 */
            0x13, 0x02, /* AM min 531 */
            0x42, 0x06, /* AM max 1602 */
            0x0a,       /* FM step 10 (100 kHz) */
            0x09,       /* AM step 9 kHz */
        };
        vip_enqueue_ipcl(s, 0x05, 0x00, limits, sizeof(limits));
    } else if (pl[0] == 0x50) {
        /* 0xaf070 / vip 0x37db2: FactoryReset */
        vip_tuner_stop_op(s, NULL);
        vip_tuner_reset_presets(s, true, true);
        s->seek_mode = 0;
        s->sort_mode = 0;
        s->active_preset = 0;
        s->fm_freq = vip_tuner_is_am(s) ? VIP_AM_MIN_FREQ : VIP_FM_MIN_FREQ;
        vip_update_rds_from_freq(s);
        s->tuner_state = VIP_TUNER_ST_TUNED;
        vip_send_presets(s);
        vip_send_tuner_status_only(s);
    } else if (pl[0] == 0x5f) {
        /* 0xaeef8: ParaSetStart -> 0x42 (33 bytes) */
        uint8_t para[33];
        memset(para, 0, sizeof(para));
        para[0] = 0x42;
        vip_enqueue_ipcl(s, 0x05, 0x00, para, sizeof(para));
    } else if (pl[0] == 0x64) {
        /* 0xaef94: ParaSettedDataSend -> accepted silently */
    }
}

static void vip_send_odometer(Rcd330VipState *s)
{
    /* IPCL(0x06, 0x0c) -> VMF(0xa2, 0x09) [0x03, b2, b1, b0] (vipImage.bin 0x2d70a) */
    uint8_t pl[4] = {
        0x03,
        (uint8_t)((s->odometer_km >> 16) & 0xff),
        (uint8_t)((s->odometer_km >> 8) & 0xff),
        (uint8_t)(s->odometer_km & 0xff),
    };
    vip_enqueue_ipcl(s, 0x06, 0x0c, pl, sizeof(pl));
}

static void vip_send_bap_startup(Rcd330VipState *s)
{
    /*
     * IPCL(0x06, 0x0c) -> VMF(0xA2, 0x09) (VBAPProxy 0xb9970:2638):
     *   [0x01, sc_state] = MSG_NET2AP_HMI_SC_STATE (0=unlocked, 1=Safe Code locked)
     *   [0x02, deliver]  = MSG_NET2AP_HMI_DELIVER_STATE (0=customer, 1=delivery)
     */
    static const uint8_t sc_unlocked[2] = { 0x01, 0x00 };
    static const uint8_t sc_locked[2]   = { 0x01, 0x01 };
    static const uint8_t deliver_ok[2]  = { 0x02, 0x00 };
    static const uint8_t deliver_on[2]  = { 0x02, 0x01 };
    vip_enqueue_ipcl(s, 0x06, 0x0c,
                     s->safe_code_locked ? sc_locked : sc_unlocked, 2);
    vip_enqueue_ipcl(s, 0x06, 0x0c,
                     s->delivery_mode ? deliver_on : deliver_ok, 2);
    vip_send_clamp_state(s);
    vip_send_ops_config(s);
    vip_send_car_status(s);
    vip_send_bem_car_info(s);
    vip_send_battery_voltage(s);
}

static void vip_send_startup_handshake(Rcd330VipState *s)
{
    static const uint8_t ready_reply[] = { 0x01 };
    vip_enqueue_ipcl(s, 0x01, 0x01, ready_reply, sizeof(ready_reply));
    vip_send_power_state(s);
    vip_send_vrm(s);
    vip_send_hw_info(s);
    vip_send_bap_startup(s);
    vip_send_audio_mode(s);
    vip_send_tuner_status(s);
}

static void vip_handle_host_frame(Rcd330VipState *s, const uint8_t *buf,
                                  uint16_t len)
{
    uint16_t off = 0;
    while (off + 4 <= len) {
        uint16_t mlen = ((uint16_t)buf[off] << 8) | buf[off + 1];
        if (mlen < 4 || off + mlen > len) {
            break;
        }
        uint8_t grp = buf[off + 2];
        uint8_t sub = buf[off + 3];
        const uint8_t *pl = buf + off + 4;
        uint16_t plen = mlen - 4;

        /* pwr_agent startup handshake (VMF 0x8f:0x01 -> IPCL 0x01:0x01 [0x01]) */
        if (grp == 0x01 && sub == 0x01) {
            if (plen >= 1 && pl[0] == 0x01) {
                vip_send_startup_handshake(s);
                s->startup_synced = true;
            }
        }
        /* pwr_agent watchdog (0x02), start-complete (0x04), shutdown-complete (0x05) */
        if (grp == 0x01 && sub == 0x03) {
            if (!s->startup_synced && plen >= 1 && pl[0] == 0x02) {
                vip_send_startup_handshake(s);
                s->startup_synced = true;
            }
        }
        /* VPowerProxy power/USB/display subcommands (VMF 0x8F:0x2E -> IPCL 0x01:0x0C) */
        if (grp == 0x01 && sub == 0x0c && plen >= 1) {
            uint8_t val = (plen >= 2) ? pl[1] : 0;
            g_autofree char *pwr_msg = g_strdup_printf(
                "%s cmd=0x%02x val=%u\n",
                (pl[0] == 0x02 || pl[0] == 0x03) ? "USB_PWR" : "DISP_PWR",
                pl[0], (unsigned)val);
            vip_notify_host(s, pwr_msg);
        }
        /* audio_proc VIP DSP commands (VMF 0x8f:0x1f -> IPCL 0x03:0x00, replies on 0x03:0x02) */
        if (grp == 0x03 && sub == 0x00 && plen >= 1) {
            uint8_t p2 = (plen >= 3) ? pl[2] : 0;
            switch (pl[0]) {
            case 0x18: /* DSP EEPROM/PSS read -> default audio init */
                if (plen >= 3) {
                    uint8_t r[4] = { 0x58, pl[1], pl[2], 0xff };
                    vip_enqueue_ipcl(s, 0x03, 0x02, r, sizeof(r));
                }
                break;
            case 0x16: /* DSP wake/run -> enter RUN state */
                {
                    uint8_t r[4] = { 0x56, 0x02, 0x00, 0x00 };
                    vip_enqueue_ipcl(s, 0x03, 0x02, r, sizeof(r));
                }
                break;
            case 0x00: /* DSP source connect/disconnect -> enables audio_proc sink DAT_0003b304 */
                if (plen >= 4) {
                    uint8_t r[5] = { 0x40, pl[1], pl[2], pl[3], 0x00 };
                    vip_enqueue_ipcl(s, 0x03, 0x02, r, sizeof(r));
                }
                break;
            case 0x01: /* DSP mute ACK */
                if (plen >= 3) {
                    s->muted = pl[2] ? 1 : 0;
                    uint8_t r[5] = { 0x41, pl[1], pl[2], 0x00, 0x00 };
                    vip_enqueue_ipcl(s, 0x03, 0x02, r, sizeof(r));
                    vip_notify_audio(s);
                }
                break;
            case 0x02: /* DSP volume ACK */
                if (plen >= 3) {
                    s->vol_level = pl[2];
                    uint8_t r[4] = { 0x42, pl[1], pl[2], 0x00 };
                    vip_enqueue_ipcl(s, 0x03, 0x02, r, sizeof(r));
                    vip_notify_audio(s);
                }
                break;
            case 0x07: /* DSP balance */
            case 0x08: /* DSP fader */
            case 0x09: /* DSP GEQ preset (+ bass/mid/treb) */
            case 0x0a: /* DSP bass */
            case 0x0b: /* DSP mid */
            case 0x0c: /* DSP treble */
                if (plen >= 2) {
                    if (pl[0] == 0x07 && plen >= 3) {
                        s->dsp_bal = p2;
                    } else if (pl[0] == 0x08 && plen >= 3) {
                        s->dsp_fad = p2;
                    } else if (pl[0] == 0x09 && plen >= 6) {
                        s->dsp_bass = pl[3];
                        s->dsp_mid = pl[4];
                        s->dsp_treb = pl[5];
                    } else if (pl[0] == 0x0a && plen >= 3) {
                        s->dsp_bass = p2;
                    } else if (pl[0] == 0x0b && plen >= 3) {
                        s->dsp_mid = p2;
                    } else if (pl[0] == 0x0c && plen >= 3) {
                        s->dsp_treb = p2;
                    }
                    uint8_t r[4] = { (uint8_t)(pl[0] | 0x40), pl[1], p2, 0x00 };
                    vip_enqueue_ipcl(s, 0x03, 0x02, r, sizeof(r));
                    vip_notify_audio(s);
                }
                break;
            case 0x03: /* DSP phone_volume */
            case 0x04: /* DSP aux_lvl */
            case 0x05: /* DSP bta_lvl */
            case 0x06: /* DSP ipod_lvl */
            case 0x0d: /* DSP mic_mute */
            case 0x0e: /* DSP mic_db */
            case 0x0f: /* DSP mic_lvl_det */
            case 0x10: /* DSP mic_test */
            case 0x11: /* DSP db_offset */
            case 0x12: /* DSP loudness */
            case 0x13: /* DSP sys_tone */
                if (plen >= 2) {
                    uint8_t r[4] = { (uint8_t)(pl[0] | 0x40), pl[1], p2, 0x00 };
                    vip_enqueue_ipcl(s, 0x03, 0x02, r, sizeof(r));
                }
                break;
            case 0x17: /* DSP PSS write ACK */
                if (plen >= 3) {
                    uint8_t r[4] = { 0x57, pl[1], pl[2], 0x00 };
                    vip_enqueue_ipcl(s, 0x03, 0x02, r, sizeof(r));
                }
                break;
            default:
                break;
            }
        }
        /* AM/FM Tuner control commands from VAMFMProxy (VMF 0x8f:0x22 -> IPCL 0x05:0x01) */
        if (grp == 0x05 && sub == 0x01) {
            if (s->tuner_trace) {
                vip_notify_hex_evt(s, "EVT TUNERCMD ", pl, plen);
            }
            vip_handle_tuner_cmd(s, pl, plen);
        }
        /* opt/diag startup queries (VMF 0x8f:0x21 -> IPCL 0x07:0x00, vipImage.bin 0x1d64a) */
        if (grp == 0x07 && sub == 0x00 && plen >= 4 && pl[1] == 0x06) {
            if (pl[3] == 0x01) {
                vip_send_speakers(s);
            } else if (pl[3] == 0x06) {
                static const char kwp_info[31] = "TP:351 DEH:130 SDS:201 KWP:300";
                uint8_t r[35];
                r[0] = 0x22;
                r[1] = 0x06;
                r[2] = 0x00;
                r[3] = 0x06;
                memcpy(&r[4], kwp_info, sizeof(kwp_info));
                vip_enqueue_ipcl(s, 0x07, 0x01, r, sizeof(r));
            } else if (pl[3] == 0x07) {
                vip_send_eng_mode(s);
            } else if (pl[3] == 0x09) {
                vip_send_threshold_high(s);
            } else if (pl[3] == 0x0a) {
                vip_send_ml_country_code(s);
            }
        }
        /* AP-HMI -> VIP-HMI subcommands (VMF 0x8f:0x27 -> IPCL 0x08:0x03) */
        if (grp == 0x08 && sub == 0x03 && plen >= 1) {
            if (pl[0] == 0x01 && plen >= 5) {
                /* OnSaveAudioModeToVIP */
                s->audio_pri = pl[1];
                s->audio_sec = pl[2];
                s->audio_main_page = pl[3];
                s->audio_sub_page = pl[4];
            } else if (pl[0] == 0x02) {
                /* OnGetAudioModeFromVIP */
                vip_send_audio_mode(s);
            } else if (pl[0] == 0x03) {
                /* GetAuxModeFromVIP */
                uint8_t aux_state[2] = {
                    0x82, (uint8_t)(s->aux_connected ? 1 : 0)
                };
                vip_enqueue_ipcl(s, 0x08, 0x02, aux_state, sizeof(aux_state));
            } else if (pl[0] == 0x04 || pl[0] == 0x05) {
                /* SetBacklightOnOFF(1/0) — notify host, NEVER reset power state */
                s->backlight_on = (pl[0] == 0x04) ? 1 : 0;
                vip_notify_host(s, s->backlight_on ? "BACKLIGHT 1\n" : "BACKLIGHT 0\n");
            } else if (pl[0] == 0x13) {
                /* VPowerProxy::onSendGetBatteryState (0x57548 / vipImage.bin 0x11aa6) */
                vip_send_battery_voltage(s);
            } else if (pl[0] == 0x19) {
                /* GetMutePinState: hardware eCall/telematics mute pin (0 = inactive; 1 = eCall!) */
                static const uint8_t mute_pin_inactive[2] = { 0x90, 0x00 };
                static const uint8_t mute_pin_active[2]   = { 0x90, 0x01 };
                vip_enqueue_ipcl(s, 0x08, 0x02,
                                 s->ecall_mute_pin ? mute_pin_active : mute_pin_inactive,
                                 2);
            }
        }
        /* sysupdate reboot request (VMF 0x8f:0x19 -> IPCL 0x0B:0x02) */
        if (grp == 0x0b && sub == 0x02 && plen >= 1 && pl[0] == 0x01) {
            vip_notify_host(s, "REBOOT SYSUPDATE\n");
            qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
        }
        /* HMI BAP startup & OPS/RVC popup requests (VMF 0x8f:0x24 -> IPCL 0x0C:0x01) */
        if (grp == 0x0c && sub == 0x01 && plen >= 1) {
            if (pl[0] == 0x57) {
                /* VBAPProxy::OnSetBAPHMIStartUp: ACK 0x69 stops 200ms BapAckTimer + push SC_STATE=0, OPS, temp */
                static const uint8_t bap_start_ack[1] = { 0x69 };
                vip_enqueue_ipcl(s, 0x0c, 0x02, bap_start_ack, sizeof(bap_start_ack));
                vip_send_bap_startup(s);
            } else if (pl[0] == 0x72) {
                /* VBAPProxy::OnSetBAPHMIExit (0xb2310): ACK 0x6b stops 200ms BapAckTimer */
                static const uint8_t bap_exit_ack[1] = { 0x6b };
                vip_enqueue_ipcl(s, 0x0c, 0x02, bap_exit_ack, sizeof(bap_exit_ack));
            } else if (plen >= 3 && pl[0] == 0x49 && pl[1] == 0x01) {
                uint8_t req_mode = pl[2];
                if (req_mode == 5) {
                    /* Toggle OPS (1) <-> RVC (4) */
                    if (s->popup_mode == 3 || s->popup_mode == 4) {
                        vip_send_popup_ack(s, 1, 0);
                    } else if (vip_is_rvc_coded(s)) {
                        vip_send_popup_ack(s, 4, 1);
                    }
                } else {
                    uint8_t ack_mode = (req_mode == 3) ? 4 : req_mode;
                    vip_send_popup_ack(s, ack_mode, (ack_mode == 4) ? 1 : 0);
                }
            }
        }
        /* VRM & HW identity queries (VMF 0x8f:0x2b -> IPCL 0x0E:0x01, vipImage.bin 0x13894) */
        if (grp == 0x0e && sub == 0x01 && plen >= 1) {
            if (pl[0] == 0x01) {
                vip_send_vrm(s);
            } else if (pl[0] == 0x03) {
                vip_send_hw_info(s);
            }
        }
        /* opt/pss VIP warm-RAM backup (VMF 0x8D:0x01..0x03 -> IPCL 0x0A:0x04..0x06) */
        if (grp == 0x0a && sub == 0x04 && plen >= 4) {
            /* request_vip_warm_ram_data (opt/pss 0xb438): [addr_hi, addr_lo, len_hi, len_lo, ...] */
            uint16_t addr = ((uint16_t)pl[0] << 8) | pl[1];
            uint16_t rlen = ((uint16_t)pl[2] << 8) | pl[3];
            if ((uint32_t)addr < sizeof(s->pss_warm_ram)) {
                if ((uint32_t)addr + rlen > sizeof(s->pss_warm_ram)) {
                    rlen = (uint16_t)(sizeof(s->pss_warm_ram) - addr);
                }
                if (rlen > IPCL_MAX_FRAME - 16) {
                    rlen = IPCL_MAX_FRAME - 16;
                }
                uint8_t resp[5 + sizeof(s->pss_warm_ram)];
                resp[0] = (uint8_t)((addr >> 8) & 0xff);
                resp[1] = (uint8_t)(addr & 0xff);
                resp[2] = (uint8_t)((rlen >> 8) & 0xff);
                resp[3] = (uint8_t)(rlen & 0xff);
                resp[4] = 0x00;
                if (rlen > 0) {
                    memcpy(&resp[5], &s->pss_warm_ram[addr], rlen);
                }
                /* Replies on IPCL(0x0A, 0x02) -> VMF(0x97, 0x02) PWR_IPCL_MSG_BACKUP_DATA */
                vip_enqueue_ipcl(s, 0x0a, 0x02, resp, (uint16_t)(5 + rlen));
            }
        } else if (grp == 0x0a && sub == 0x05 && plen >= 5) {
            /* opt/pss warm-RAM write: [addr_hi, addr_lo, len_hi, len_lo, blk_id, data...] */
            uint16_t addr = ((uint16_t)pl[0] << 8) | pl[1];
            uint16_t wlen = ((uint16_t)pl[2] << 8) | pl[3];
            if (wlen <= plen - 5 &&
                (uint32_t)addr + wlen <= sizeof(s->pss_warm_ram)) {
                if (wlen > 0) {
                    memcpy(&s->pss_warm_ram[addr], &pl[5], wlen);
                }
            }
        } else if (grp == 0x0a && sub == 0x06) {
            /* update_vip_block_info (opt/pss 0xb80c) — accepted silently */
        }

        g_autofree char *line = g_strdup_printf("HOST_TX 0x%02x 0x%02x len=%u\n",
                                                grp, sub, (unsigned)plen);
        vip_notify_host(s, line);
        off += mlen;
    }
}

/* =========================================================================
 * RH850 Co-Simulation Socket Bridge (Async VipBridgeMsg State Machine)
 *
 * Strictly enforces at most one VIP_BRIDGE_SPI_REQ per RH850 SRQ(0) window:
 *   IDLE --[SRQ(0)]--> WAIT_DATA_RESP --[SPI_RESP]--> WAIT_ACK_SRQ
 *        --[SRQ(0)]--> WAIT_ACK_RESP  --[SPI_RESP]--> IDLE
 *
 * Never performs blocking socket reads under BQL; Host->VIP frames queue in
 * bridge_tx_q and VIP->Host frames enqueue into s->queue with vip_pulse_srq().
 * ========================================================================= */

static void vip_bridge_send_raw(Rcd330VipState *s, uint8_t type, uint8_t flags,
                                const uint8_t *payload, uint16_t len)
{
    uint8_t frame[sizeof(VipBridgeHdr) + VIP_BRIDGE_MAX_PAYLOAD];
    VipBridgeHdr hdr;

    if (!qemu_chr_fe_backend_connected(&s->bridge_chr) ||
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

    if (!s->bridge_enabled || !qemu_chr_fe_backend_connected(&s->bridge_chr)) {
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

    if (!s->bridge_enabled || !qemu_chr_fe_backend_connected(&s->bridge_chr)) {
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

    if (!s->bridge_enabled || !qemu_chr_fe_backend_connected(&s->bridge_chr)) {
        return;
    }
    vip_bridge_send_raw(s, VIP_BRIDGE_GPIO_IN, 0, pkt, sizeof(pkt));
}

static void vip_bridge_send_vol_step(Rcd330VipState *s, int8_t steps)
{
    uint8_t pkt = (uint8_t)steps;

    if (!s->bridge_enabled || !qemu_chr_fe_backend_connected(&s->bridge_chr) ||
        steps == 0) {
        return;
    }
    vip_bridge_send_raw(s, VIP_BRIDGE_VOL_STEP, 0, &pkt, 1);
}

static void vip_bridge_send_uart_rx(Rcd330VipState *s, uint8_t ch,
                                    const uint8_t *data, uint16_t len)
{
    uint8_t pkt[1 + 128];

    if (!s->bridge_enabled || !qemu_chr_fe_backend_connected(&s->bridge_chr) ||
        !data || len == 0 || len > 128) {
        return;
    }
    pkt[0] = ch;
    memcpy(pkt + 1, data, len);
    vip_bridge_send_raw(s, VIP_BRIDGE_UART_RX, 0, pkt, (uint16_t)(1 + len));
}

static void vip_bridge_send_eol(Rcd330VipState *s, uint8_t group, uint8_t sub,
                                const uint8_t *data, uint8_t len)
{
    /* RH850 RLIN30 EOL UART frame (vipImage.bin 0x26110 + 0x25dee + 0x25e1c):
     *   [0xFF, len, group, sub, data[0..len-1], sum8(bytes 0..3+len)]
     * Runs 0x25e6a -> 0x26404 natively (updates RAM + DataFlash + IPCL broadcast). */
    uint8_t frame[4 + 120 + 1];
    uint8_t sum = 0;
    size_t i;

    if (len > 120) {
        return;
    }
    frame[0] = 0xff;
    frame[1] = len;
    frame[2] = group;
    frame[3] = sub;
    if (len > 0 && data) {
        memcpy(frame + 4, data, len);
    }
    for (i = 0; i < (size_t)(4 + len); i++) {
        sum = (uint8_t)(sum + frame[i]);
    }
    frame[4 + len] = sum;
    vip_bridge_send_uart_rx(s, 0, frame, (uint16_t)(5 + len));
}

static void vip_bridge_send_tuner_set(Rcd330VipState *s)
{
    /* Payload: LE u16 freq, u8 band, u8 signal_lvl, char rds_ps[8] */
    uint8_t pkt[12];

    if (!s->bridge_enabled || !qemu_chr_fe_backend_connected(&s->bridge_chr)) {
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
    /* MQB RLIN30 EOL [0x03, 0x55] (32 B, 5532 0x49fc2):
     * _Adp_Car_Function_List_Bap_0B3D[0..31] (0xFEE005E8):
     * byte[0x0A] = 0x01 enables BAP OPS/PDC (LSG 0x0A) on bus 0 (Infotainment). */
    if (!s->bridge_enabled || s->platform != 2) {
        return;
    }
    uint8_t bap_adp[32];
    memset(bap_adp, 0xfc, sizeof(bap_adp));
    bap_adp[0x00] = 0x00;
    bap_adp[0x1c] = 0x00;
    if (vip_is_ops_enabled(s)) {
        bap_adp[0x0a] = 0x01;
    }
    vip_bridge_send_eol(s, 0x03, 0x55, bap_adp, sizeof(bap_adp));
}

static void vip_bridge_push_mqb_carmenu_adp(Rcd330VipState *s)
{
    /* MQB RLIN30 EOL [0x03, 0x53] (60 B, 5532 0x49fc2 -> 0x27bd6):
     * _Adp_Car_Function_Adaptations_Gen2_0B3B (0xFEE004E9 -> HMI 0x1ff8ac):
     * byte[2] bit0 = menu_display_pdc, bit1 = menu_display_pdc_clamp_15_off,
     * required by MQB HMI VBAPProxy::0xb0600() to open the OPS popup! */
    if (!s->bridge_enabled || s->platform != 2) {
        return;
    }
    uint8_t adp_0b3b[60];
    memset(adp_0b3b, 0, sizeof(adp_0b3b));
    if (vip_is_ops_enabled(s)) {
        adp_0b3b[2] = 0x03;
    }
    vip_bridge_send_eol(s, 0x03, 0x53, adp_0b3b, sizeof(adp_0b3b));
}

static void vip_bridge_push_mqb_mfl_adp(Rcd330VipState *s)
{
    /* MQB RLIN30 EOL [0x03, 0x59] (8 B, 5532 0x49fc2 -> 0x283c0):
     * _Adp_Car_Function_List_Can_0B5B (0xFEE005E0):
     * low nibble != 0 enables MFL steering wheel controls (0x3e32a). */
    if (!s->bridge_enabled || s->platform != 2) {
        return;
    }
    static const uint8_t mfl_adp[8] = {
        0xf1, 0xf0, 0xf0, 0xf0, 0xf0, 0xf0, 0xf0, 0xf0
    };
    vip_bridge_send_eol(s, 0x03, 0x59, mfl_adp, sizeof(mfl_adp));
}

static void vip_bridge_send_can_ign(Rcd330VipState *s)
{
    if (s->platform == 2) {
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
        vip_bridge_send_can_rx(s, 0x3c0, kl, sizeof(kl));
        vip_bridge_send_can_rx(s, 0x585, sysinfo, sizeof(sysinfo));
        vip_bridge_send_can_rx(s, 0x3be, m14, sizeof(m14));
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
        /* MQB Gateway_72 0x3DB (dlc=5, 5532 0xFEE018C8):
         *   b2 bit4=FL, bit5=FR; b3 bit0=RL, bit2=RR, bit6=Trunk;
         *   b4 bit6=BCM1_RFahrlicht_Fzg_Anf (reverse gear, 0x3e6cc) */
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
        /* MQB Dimmung_01 0x5F0 (dlc=2, 5532 0xFEE018B0):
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
        /* MQB Gateway_71 0x3DA (dlc=8, 5532 0xFEE018C0):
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
        /* MQB Kombi_02 0x6B7 (dlc=8): b0 = filtered outside temp (0.5 C, -50 offset) */
        uint8_t kombi2[8] = {
            (uint8_t)((s->ext_temp_c + 50) * 2),
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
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
        /* MQB Gateway_73 0x3DC (dlc=4, 5532 0xFEE018D0):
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
        /* MQB Einheiten_01 0x643 (dlc=3, 5532 0xFEE018B4):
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
         *   b0=key code, b2[3:0]=thumbwheel delta (for 0x12), b3[3:0]=3 (Infotainment) */
        uint8_t mqb_code = 0x00;
        uint8_t delta = 0x00;
        switch (code) {
        case 0x06: mqb_code = 0x10; break; /* VOL+ (0x3e32a -> 0x17) */
        case 0x07: mqb_code = 0x11; break; /* VOL- (0x3e32a -> 0x18) */
        case 0x2a: mqb_code = 0x20; break; /* MUTE (0x3e32a -> 0x1d) */
        case 0x02: mqb_code = 0x15; break; /* NEXT / SEEK+ (0x3e32a -> 0x1b) */
        case 0x03: mqb_code = 0x16; break; /* PREV / SEEK- (0x3e32a -> 0x1c) */
        case 0x1a: mqb_code = 0x1c; break; /* PHONE (0x3e32a -> 0x1e) */
        case 0x2b: mqb_code = 0x19; break; /* VOICE (0x3e32a -> 0x20) */
        default:   mqb_code = 0x00; break; /* release */
        }
        uint8_t swc[4] = { mqb_code, 0x00, delta, 0x03 };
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
    if (s->bridge_enabled && qemu_chr_fe_backend_connected(&s->bridge_chr)) {
        vip_bridge_send_can_swc(s, 0x00);
    }
}

static void vip_bridge_send_can_bem(Rcd330VipState *s)
{
    if (s->platform == 2) {
        /* MQB BEM_02 0x663 (dlc=6, 5532 0xFEE01894):
         *   0x3def8: b0[2:0] == 2 -> BEM Stage 2 critical shutdown (<= 10.5V)
         *   0x3e7dc: b0 bit7 (0x80) -> MIB_Stromsparmodus Stage 1 low battery (<= 11.5V) */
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
        0x00, 0x00, 0x00,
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
     *   0x2e8c0: b2 bit 4 (0x10) = PDC/OPS controller installed -> enables BAP LSG 0x0A! */
    uint8_t gw[8] = {
        0x00, 0x00,
        (uint8_t)(vip_is_ops_enabled(s) ? 0x10u : 0x00u),
        0x00, 0x00, 0x00, 0x00, 0x00,
    };
    vip_bridge_send_can_rx(s, 0x655, gw, sizeof(gw));
}

static void vip_bridge_send_can_ops_config(Rcd330VipState *s)
{
    /* Step 1 of BAP PDC (LSG 0x0A, DataSpec 4) handshake on 0x6da (PQ) or 0x17330a10 (MQB):
     * Send BAP_Config (03 01 0a 00 04 01) alone first so BAP switches LSG 0x0A
     * to DataSpec 4, transitions to RUNNING (3), and resets cache buffers. */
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

static void vip_bridge_send_can_ops(Rcd330VipState *s, uint8_t a, uint8_t b,
                                    uint8_t c, uint8_t d)
{
    /* BAP PDC (LSG 0x0A, DataSpec 4) on 0x6da (PQ) or 0x17330a10 (MQB) */
    uint32_t ops_id = vip_bridge_ops_can_id(s);
    bool active = !(a >= 250 && b >= 250 && c >= 250 && d >= 250);
    s->bridge_ops_active = active;
    s->bridge_ops_dist[0] = a;
    s->bridge_ops_dist[1] = b;
    s->bridge_ops_dist[2] = c;
    s->bridge_ops_dist[3] = d;

    uint8_t st[8]    = { 0x42, 0x94, active ? 1 : 0, 0x00, 0, 0, 0, 0 };
    uint8_t front[8] = { 0x42, 0x92, a, b, c, d, 0, 0 };
    uint8_t rear[8]  = { 0x42, 0x93, a, b, c, d, 0, 0 };
    uint8_t pop[8]   = { 0x42, 0x95, active ? 0x21u : 0x00u, active ? 0x01u : 0x00u, 0, 0, 0, 0 };
    vip_bridge_send_can_rx(s, ops_id, st, sizeof(st));
    vip_bridge_send_can_rx(s, ops_id, front, sizeof(front));
    vip_bridge_send_can_rx(s, ops_id, rear, sizeof(rear));
    vip_bridge_send_can_rx(s, ops_id, pop, sizeof(pop));
    if (s->bridge_boot_phase >= 7) {
        s->bridge_ops_ack_pending = 3;
    }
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

static void vip_bridge_can_timer_cb(void *opaque)
{
    Rcd330VipState *s = RCD330_VIP(opaque);

    if (!s->bridge_enabled || !qemu_chr_fe_backend_connected(&s->bridge_chr)) {
        return;
    }
    /* Periodic PQ35 CAN keepalive keeps RH850 0x2e390 (CL_15), exterior temp
     * (0x527), doors/rev (0x470), dimming (0x635), BEM (0x571), and GW PDC bit
     * (0x655) alive without hitting RH850's ~2s CAN RX timeout (0x2a508).
     * On cold boot (retained RAM 0xFEE00144 == 0), stock RH850 enters
     * PWR_STATE_OFF_USER (7) on CL_15 until a short P0_6 power button press
     * transitions it to PWR_STATE_RUN (3). Issue one 120 ms press if !pwr_off. */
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
    } else if (s->bridge_boot_phase == 3) {
        /* Once RH850 enters PWR_STATE_RUN, sync initial coding via RLIN30 EOL
         * (staggered 1 EOL frame per 500 ms tick so RH850 never drops frames). */
        vip_bridge_send_can_ign(s);
        vip_bridge_send_can_gw_list(s);
        vip_bridge_push_coding(s, false);
        s->bridge_boot_phase = 4;
    } else if (s->bridge_boot_phase == 4) {
        vip_bridge_send_can_ign(s);
        vip_bridge_send_can_gw_list(s);
        if (s->platform == 2) {
            vip_bridge_push_mqb_bap_adp(s);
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
            if (vip_is_ops_enabled(s)) {
                vip_bridge_send_can_ops_handshake(s);
            }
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
        if (s->bridge_boot_phase == 7 && s->startup_synced) {
            /* Delay boot coding EOL push by 1 tick after HMI startup so RH850
             * PWR_RUN_FLAG bit 1 is guaranteed set! */
            s->bridge_boot_phase = 8;
        } else if (s->bridge_boot_phase == 8) {
            vip_bridge_push_coding(s, false);
            s->bridge_boot_phase = 9;
        } else if (s->bridge_boot_phase == 9) {
            if (s->platform == 2) {
                vip_bridge_push_mqb_carmenu_adp(s);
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
             *   active:   [0x11, 0x01] (ACTIVE|ON, OPS) -> RH850 st=0x04 -> 0x5107c
             *             emits CarIfPopupCmd_Acknowledge 1 -> ShowPage 26 (vcar_ops)!
             *   inactive: [0x00, 0x00] (OFF) -> CarIfPopupCmd_Acknowledge 0 -> close! */
            uint8_t ack[8] = {
                0x42, 0x95,
                s->bridge_ops_active ? 0x11u : 0x00u,
                s->bridge_ops_active ? 0x01u : 0x00u,
                0, 0, 0, 0,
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
    }

    timer_mod(s->bridge_can_timer,
              qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 500);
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

static void vip_bridge_arm_watchdog(Rcd330VipState *s)
{
    if (s->bridge_timer) {
        timer_mod(s->bridge_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 250);
    }
}

static void vip_bridge_watchdog_cb(void *opaque)
{
    Rcd330VipState *s = RCD330_VIP(opaque);

    if (s->bridge_state == BRIDGE_ST_WAIT_DATA_RESP ||
        s->bridge_state == BRIDGE_ST_WAIT_ACK_RESP) {
        s->bridge_state = BRIDGE_ST_IDLE;
        s->bridge_tx_inflight = false;
    }
}

static void vip_bridge_start_data(Rcd330VipState *s)
{
    static const uint8_t zero_hdr[2] = { 0x00, 0x00 };

    if (!s->bridge_enabled || !qemu_chr_fe_backend_connected(&s->bridge_chr) ||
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
    static const uint8_t ipcl_ack[5] = { 0x00, 0x05, 0x01, 0x23, 0x48 };

    if (!s->bridge_enabled || !qemu_chr_fe_backend_connected(&s->bridge_chr) ||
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
    if (len < 6 || len > IPCL_MAX_FRAME) {
        return;
    }
    if (s->bridge_tx_count >= VIP_QUEUE_CAP) {
        /* Drop oldest queued frame if RH850 is paused/disconnected */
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
        /* MQB RH850 RLIN30 EOL UART [0x03, 0x51, coding[0..24]] (5532 0x49fc2 -> 0x495ae):
         * validates 25-byte MQB coding, writes DataFlash 0x0600, and broadcasts
         * IPCL(0x07, 0x01, actionId=5) to opt/diag & opt/hmi! */
        if (s->coding_len < 25) {
            return;
        }
        vip_bridge_send_eol(s, 0x03, 0x51, s->coding, 25);
        return;
    }
    /* Native PQ RH850 RLIN30 EOL UART [0x03, 0x0F, coding[0..6]] (0x26404 -> 0x25a68):
     * validates PQ coding, updates RAM 0xFEE00410, writes DataFlash 0xB7, AND
     * broadcasts IPCL(0x07, 0x01, actionId=5) to opt/diag & opt/hmi! */
    if (s->coding_len < 7) {
        return;
    }
    vip_bridge_send_eol(s, 0x03, 0x0f, s->coding, 7);
    vip_bridge_send_can_gw_list(s);

    /* Also update RVC/vehicle mirror via IPCL 0x0E:0x01 case 8 */
    uint8_t c8[3] = {
        0x08,
        (uint8_t)((s->coding[3] & 0x40u) ? 1 : 0),
        (uint8_t)(s->coding[6] & 0x3fu),
    };
    vip_bridge_send_ipcl(s, 0x0e, 0x01, c8, sizeof(c8));
    (void)live;
}

static void vip_bridge_push_vrm(Rcd330VipState *s)
{
    if (!s->bridge_enabled) {
        return;
    }
    /* EOL [0x03, 0x03, part_num[11]] updates DataFlash 0xB1 + live RAM 0x13cd6 */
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
    /* Native RH850 RLIN30 EOL UART [0x03, 0x5B, eng_mode] (0x26404 -> 0x2593a):
     * updates live RAM 0xFEE00014, writes DataFlash 0xCF, AND calls 0x232ec
     * to broadcast IPCL(0x07, 0x01, [4, 6, 0, 7, eng_mode]) to opt/diag & opt/hmi! */
    uint8_t em = s->eng_mode ? 1 : 0;
    vip_bridge_send_eol(s, 0x03, 0x5b, &em, 1);
}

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
            /* RH850 was in State 3 (ACK); keep any queued TX frame and re-sync */
            s->bridge_tx_inflight = false;
            s->bridge_state = BRIDGE_ST_IDLE;
            if (s->bridge_srq_low) {
                vip_bridge_start_data(s);
            }
            return;
        }

        if (s->bridge_tx_inflight && s->bridge_tx_count > 0) {
            s->bridge_tx_head = (s->bridge_tx_head + 1) % VIP_QUEUE_CAP;
            s->bridge_tx_count--;
        }
        s->bridge_tx_inflight = false;

        if (plen >= 6) {
            uint16_t vlen = ((uint16_t)(payload[0] & 0x0fu) << 8) | payload[1];
            if (vlen >= 6 && vlen <= plen && vlen <= IPCL_MAX_FRAME) {
                /* Scan sub-messages inside the IPCL frame [off..vlen-2) to track
                 * whether the guest VIP image natively emits SafeCode or MuteIn. */
                uint16_t off = 2;
                while (off + 4 <= vlen - 2) {
                    uint16_t mlen = ((uint16_t)payload[off] << 8) |
                                    payload[off + 1];
                    if (mlen < 4 || off + mlen > vlen - 2) {
                        break;
                    }
                    if (mlen >= 5) {
                        uint8_t grp = payload[off + 2];
                        uint8_t sub = payload[off + 3];
                        uint8_t cmd = payload[off + 4];
                        if (grp == 0x06 && sub == 0x0c && cmd == 0x01) {
                            s->bridge_rx_saw_sc_state = true;
                        } else if (grp == 0x08 && sub == 0x02 && cmd == 0x90) {
                            s->bridge_rx_saw_mute_in = true;
                        } else if (grp == 0x0e && sub == 0x02 && cmd == 0x02 &&
                                   mlen >= 6) {
                            uint8_t plat = payload[off + 5];
                            if ((plat == 1 || plat == 2) &&
                                s->platform != plat) {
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
                                /* Re-run boot handshake on detected platform */
                                if (s->bridge_boot_phase >= 4) {
                                    s->bridge_boot_phase = 3;
                                }
                            }
                        }
                    }
                    off += mlen;
                }
                vip_bridge_enqueue_rx_frame(s, payload, vlen);
            }
        }

        s->bridge_state = BRIDGE_ST_WAIT_ACK_SRQ;
        if (s->bridge_srq_low) {
            vip_bridge_start_ack(s);
        }
        return;
    }

    if (s->bridge_state == BRIDGE_ST_WAIT_ACK_RESP) {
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
        s->bridge_rx_len = 0;
        s->bridge_state = BRIDGE_ST_IDLE;
        s->bridge_tx_inflight = false;
        s->bridge_srq_low = false;
        s->bridge_boot_phase = 0;
        s->bridge_rx_saw_sc_state = false;
        s->bridge_rx_saw_mute_in = false;
        s->bridge_ops_active = false;
        s->bridge_ops_ack_pending = 0;
        if (event == CHR_EVENT_OPENED && s->bridge_can_timer) {
            /* Start periodic PQ35 CAN keepalive after 200ms */
            timer_mod(s->bridge_can_timer,
                      qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 200);
        }
    }
}

static void vip_bridge_snoop_host_tx(Rcd330VipState *s,
                                     const uint8_t *body, uint16_t body_len)
{
    /* Scan sub-messages in an ARM->VIP IPCL frame body [0..body_len).
     * Stock PQ 5624_vw vipImage.bin omits MQB/ROW SafeCode (IPCL 0x06:0x0c [0x01])
     * and eCall MuteIn (0x08:0x02 [0x90]; 0x11aa6 case 0x19 is a no-op).
     * Synthesize them only when the running RH850 image hasn't emitted them
     * natively, and sync initial coding once HMI starts up (RH850 in RUN). */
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
            if ((grp == 0x01 && sub == 0x01 && cmd == 0x01) ||
                (grp == 0x06 && sub == 0x0d && cmd == 0x01) ||
                (grp == 0x0c && sub == 0x01 && cmd == 0x57)) {
                if (!s->bridge_rx_saw_sc_state) {
                    uint8_t sc[2] = { 0x01, s->safe_code_locked };
                    uint8_t dm[2] = { 0x02, s->delivery_mode };
                    vip_enqueue_ipcl(s, 0x06, 0x0c, sc, sizeof(sc));
                    vip_enqueue_ipcl(s, 0x06, 0x0c, dm, sizeof(dm));
                }
                if (grp == 0x0c && !s->startup_synced) {
                    s->startup_synced = true;
                    vip_bridge_push_coding(s, false);
                }
            } else if (grp == 0x01 && sub == 0x03 && cmd == 0x04) {
                /* pwr_agent START_COMPLETE triggers RH850 0x14ee8 (PWR_RUN_FLAG bit 1);
                 * re-sync initial coding 500 ms later so 0x25a68 accepts it! */
                if (s->bridge_boot_phase >= 7) {
                    s->bridge_boot_phase = 8;
                }
            } else if (grp == 0x0c && cmd == 0x49) {
                /* VBAPProxy::OnSetBAPOPSPopUp (0xb6b70): HMI acknowledged
                 * CarIfPopupCmd_Request; confirm BAP FctId 0x15 Status across
                 * next ticks so RH850 st=0x04/0x06 emits CarIfPopupCmd_Acknowledge. */
                s->bridge_ops_ack_pending = 3;
                if (s->bridge_can_timer && s->bridge_boot_phase >= 10) {
                    timer_mod(s->bridge_can_timer,
                              qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 250);
                }
            } else if (grp == 0x08 && sub == 0x03 && cmd == 0x19 &&
                       !s->bridge_rx_saw_mute_in) {
                uint8_t mp[2] = { 0x90, s->ecall_mute_pin };
                vip_enqueue_ipcl(s, 0x08, 0x02, mp, sizeof(mp));
            }
        }
        off += mlen;
    }
}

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
            if (host_rem >= 4) {
                if (s->bridge_enabled) {
                    uint16_t flen = MIN((uint16_t)(host_rem + 2),
                                        (uint16_t)IPCL_MAX_FRAME);
                    uint8_t wire[IPCL_MAX_FRAME];
                    wire[0] = s->hdr_rx[0];
                    wire[1] = s->hdr_rx[1];
                    memcpy(wire + 2, s->host_rx_buf, flen - 2);
                    vip_bridge_enqueue_tx(s, wire, flen);
                    if (host_rem >= 2) {
                        vip_bridge_snoop_host_tx(s, s->host_rx_buf,
                                                 host_rem - 2);
                    }
                } else {
                    vip_handle_host_frame(s, s->host_rx_buf, host_rem - 2);
                }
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
    if (!strcmp(name, "RADIO"))   return 1;  /* HandleLPCLHardKeyRadio */
    if (!strcmp(name, "MEDIA"))   return 2;  /* HandleLPCLHardKeyMedia */
    if (!strcmp(name, "TUNE_OK")) return 6;  /* HandleLPCLHardKeyTune */
    if (!strcmp(name, "EJECT"))   return 9;  /* Engineering / Eject */
    if (s->platform == 1) {
        if (!strcmp(name, "PHONE")) return 3;  /* remapped 3 -> 5 (PHONE) */
        if (!strcmp(name, "APP"))   return 4;  /* remapped 4 -> 10 (APP) */
        if (!strcmp(name, "SETUP")) return 5;  /* remapped 5 -> 4 (SETUP) */
        if (!strcmp(name, "VOICE")) return 3;
    } else {
        if (!strcmp(name, "VOICE")) return 3;
        if (!strcmp(name, "SETUP")) return 4;
        if (!strcmp(name, "PHONE")) return 5;
        if (!strcmp(name, "APP"))   return 10;
    }
    return 0;
}

static void vip_send_speed_rpm(Rcd330VipState *s)
{
    /* IPCL(0x06, 0x00) -> VMF(0xa2, 0x00): BE uint16 speed (0.01 km/h), BE uint16 rpm */
    uint16_t spd100 = (uint16_t)(s->speed_kmh * 100u);
    uint8_t pl[4] = {
        (uint8_t)(spd100 >> 8), (uint8_t)(spd100 & 0xff),
        (uint8_t)(s->rpm >> 8), (uint8_t)(s->rpm & 0xff),
    };
    vip_enqueue_ipcl(s, 0x06, 0x00, pl, sizeof(pl));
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

static void vip_send_vol_knob(Rcd330VipState *s, int delta)
{
    if (delta == 0) {
        return;
    }
    int steps = (delta > 0) ? delta : -delta;
    if (steps > 10) {
        steps = 10;
    }
    /*
     * Real VIP rotary volume event: IPCL(0x08, 0x02) -> VMF(0x74, 0x01)
     * VPowerProxy::RecieveVmfMsg (0x5bab4:2162): [0x8c, 0x15(UP)|0x16(DOWN), steps]
     * Calls VAudioProxy::onSetVolumeValueCmd + VPopupManager::ShowPopup(0x88)!
     */
    uint8_t pl[3] = { 0x8c, (uint8_t)(delta > 0 ? 0x15 : 0x16), (uint8_t)steps };
    vip_enqueue_ipcl(s, 0x08, 0x02, pl, sizeof(pl));
}

static void vip_send_swc_key(Rcd330VipState *s, uint8_t key_id)
{
    /* IPCL(0x08, 0x02) -> VMF(0x74, 0x01) -> VPowerProxy::VIPKeyControl (0x576b0) */
    uint8_t pl[2] = { 0x83, key_id };
    vip_enqueue_ipcl(s, 0x08, 0x02, pl, sizeof(pl));
}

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

static void vip_pwr_hold_timer_cb(void *opaque)
{
    Rcd330VipState *s = RCD330_VIP(opaque);
    if (!s->pwr_btn_down) {
        return;
    }
    s->pwr_reboot_fired = true;
    s->pwr_btn_down = false;
    vip_notify_host(s, "REBOOT POWER_10S\n");
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
}

static void vip_process_cmd(Rcd330VipState *s, const char *line)
{
    char cmd[32] = {0};
    char arg1[64] = {0};
    int a = 0, b = 0, c = 0, d = 0, e = 0, f = 0;

    if (sscanf(line, "BTN %63s %d", arg1, &a) == 2) {
        if (!strcmp(arg1, "POWER")) {
            if (s->bridge_enabled) {
                /* Active-low P0_6 (falling edge -> EIINT ch 31) */
                s->bridge_boot_phase = 3;
                s->pwr_btn_down = (a != 0);
                vip_bridge_send_gpio_in(s, 0, 6, a == 0);
            } else if (a) {
                if (!s->pwr_btn_down) {
                    s->pwr_btn_down = true;
                    s->pwr_reboot_fired = false;
                    timer_mod(s->pwr_hold_timer,
                              qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 10000);
                }
            } else {
                timer_del(s->pwr_hold_timer);
                if (s->pwr_btn_down && !s->pwr_reboot_fired) {
                    s->pwr_off = !s->pwr_off;
                    vip_send_power_state(s);
                }
                s->pwr_btn_down = false;
                s->pwr_reboot_fired = false;
            }
        } else if (!strcmp(arg1, "MUTE")) {
            if (s->bridge_enabled) {
                vip_bridge_send_can_swc(s, a ? 0x2au : 0x00u);
            } else if (a) {
                vip_send_swc_key(s, 0x5d);
            }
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
                    if (s->knob_pending_steps > 16) s->knob_pending_steps = 16;
                    if (s->knob_pending_steps < -16) s->knob_pending_steps = -16;
                    timer_mod(s->knob_timer,
                              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 5000000);
                }
            }
        } else if (s->bridge_enabled) {
            if (a > 64) a = 64;
            if (a < -64) a = -64;
            vip_bridge_send_vol_step(s, (int8_t)a);
        } else {
            vip_send_vol_knob(s, a);
        }
        vip_notify_host(s, "OK ENC\n");
    } else if (sscanf(line, "IGN %d", &a) == 1) {
        if (a < 0) a = 0;
        if (a > 2) a = 2;
        if (a == 0) {
            s->pwr_off = 1;
        } else if (s->ign_state == 0) {
            s->pwr_off = 0;
        }
        s->ign_state = (uint8_t)a;
        if (s->bridge_enabled) {
            vip_bridge_send_can_ign(s);
        } else {
            vip_send_power_state(s);
        }
        vip_notify_host(s, "OK IGN\n");
    } else if (sscanf(line, "REV %d", &a) == 1) {
        s->rev_gear = (uint8_t)(a ? 1 : 0);
        if (s->bridge_enabled) {
            vip_bridge_send_can_bsg(s);
            if (s->platform == 2) {
                /* MQB RH850 reports reverse via IPCL 0x06:0x08 (0x3DB) rather
                 * than driving P9_3; mirror active-low gpio44 for /opt/camera. */
                qemu_set_irq(s->rev_gpio_irq, s->rev_gear ? 0 : 1);
            }
        } else {
            qemu_set_irq(s->rev_gpio_irq, s->rev_gear ? 0 : 1);
            vip_send_car_status(s);
            vip_send_bem_car_info(s);
            if (s->rev_gear) {
                if (vip_is_rvc_coded(s)) {
                    /* mode=4 opens VCameraPopupPage (0xdf / popup 0x0e) directly without analog CVBS lock wait */
                    vip_send_popup_ack(s, 4, 1);
                } else if (vip_is_ops_enabled(s)) {
                    vip_send_popup_ack(s, 1, 0);
                }
            } else {
                vip_send_popup_ack(s, 0, 0);
            }
        }
        vip_notify_host(s, "OK REV\n");
    } else if (sscanf(line, "SPEED %d", &a) == 1) {
        s->speed_kmh = (uint16_t)a;
        if (s->bridge_enabled) {
            vip_bridge_send_can_kombi(s);
        } else {
            vip_send_speed_rpm(s);
        }
        vip_notify_host(s, "OK SPEED\n");
    } else if (sscanf(line, "RPM %d", &a) == 1) {
        s->rpm = (uint16_t)a;
        if (s->bridge_enabled) {
            vip_bridge_send_can_rpm(s);
        } else {
            vip_send_speed_rpm(s);
        }
        vip_notify_host(s, "OK RPM\n");
    } else if (sscanf(line, "FUEL %d", &a) == 1) {
        /* Accepted for backwards compatibility; IPCL(0x06, 0x04) is [CL_S, CL_15, CL_58], not fuel */
        s->fuel_pct = (uint8_t)a;
        vip_notify_host(s, "OK FUEL\n");
    } else if (sscanf(line, "CL58 %d", &a) == 1) {
        if (a <= 0) {
            s->cl_58 = 0;
            s->cl_58d = 0;
            s->cl_58s = 0;
        } else if (a == 1) {
            s->cl_58 = 1;
            s->cl_58d = 100;
            s->cl_58s = 100;
        } else {
            if (a > 100) a = 100;
            s->cl_58 = 1;
            s->cl_58d = (uint8_t)a;
            s->cl_58s = (uint8_t)a;
        }
        if (s->bridge_enabled) {
            vip_bridge_send_can_dim(s);
            vip_bridge_send_can_ign(s);
        } else {
            vip_send_clamp_state(s);
            vip_send_car_status(s);
        }
        vip_notify_host(s, "OK CL58\n");
    } else if (sscanf(line, "CL58D %d", &a) == 1) {
        if (a < 0) a = 0;
        if (a > 100) a = 100;
        s->cl_58d = (uint8_t)a;
        s->cl_58 = (s->cl_58d > 0 || s->cl_58s > 0) ? 1 : 0;
        if (s->bridge_enabled) {
            vip_bridge_send_can_dim(s);
            vip_bridge_send_can_ign(s);
        } else {
            vip_send_clamp_state(s);
            vip_send_car_status(s);
        }
        vip_notify_host(s, "OK CL58D\n");
    } else if (sscanf(line, "CL58S %d", &a) == 1) {
        if (a < 0) a = 0;
        if (a > 100) a = 100;
        s->cl_58s = (uint8_t)a;
        s->cl_58 = (s->cl_58d > 0 || s->cl_58s > 0) ? 1 : 0;
        if (s->bridge_enabled) {
            vip_bridge_send_can_dim(s);
            vip_bridge_send_can_ign(s);
        } else {
            vip_send_clamp_state(s);
            vip_send_car_status(s);
        }
        vip_notify_host(s, "OK CL58S\n");
    } else if (sscanf(line, "LIGHT %d", &a) == 1) {
        if (a < 0) a = 0;
        if (a > 255) a = 255;
        s->light_sensor = (uint8_t)a;
        if (s->bridge_enabled) {
            vip_bridge_send_can_dim(s);
        } else {
            vip_send_car_status(s);
        }
        vip_notify_host(s, "OK LIGHT\n");
    } else if (sscanf(line, "BATT %d", &a) == 1) {
        if (a < 60) a = 60;
        if (a > 160) a = 160;
        s->batt_dv = (uint16_t)a;
        if (s->bridge_enabled) {
            /* RH850 0x16124: mV = (ADCA0DR00 * 0x58F2) >> 12 */
            uint16_t counts = (uint16_t)((((uint32_t)s->batt_dv * 100u) << 12) /
                                         0x58f2u);
            vip_bridge_send_adc(s, 0, counts);
            vip_bridge_send_gpio_in(s, 8, 0, s->batt_dv >= 75);
            /* PQ35 BEM 0x571 drives RH850 0x2d360 IPCL(0x06, 0x08) low-battery popups */
            vip_bridge_send_can_bem(s);
            /* Prompt RH850 0x11aa6 case 0x13 to emit fresh IPCL(0x08, 0x02, [0x8b]) */
            uint8_t q[1] = { 0x13 };
            vip_bridge_send_ipcl(s, 0x08, 0x03, q, sizeof(q));
        } else {
            vip_send_battery_voltage(s);
            uint16_t batt_cv = (uint16_t)(s->batt_dv * 10u);
            uint8_t pa_batt[6] = {
                0x04,
                vip_batt_hw_state(s->batt_dv),
                (uint8_t)((batt_cv >> 8) & 0xff),
                (uint8_t)(batt_cv & 0xff),
                0x00,
                0x00,
            };
            vip_enqueue_ipcl(s, 0x01, 0x03, pa_batt, sizeof(pa_batt));
            vip_send_bem_car_info(s);
        }
        vip_notify_host(s, "OK BATT\n");
    } else if (sscanf(line, "TEMP %d", &a) == 1) {
        if (a < -49) a = -49;
        if (a > 77) a = 77;
        s->ext_temp_c = (int8_t)a;
        if (s->bridge_enabled) {
            vip_bridge_send_can_kombi(s);
        } else {
            vip_send_car_status(s);
        }
        vip_notify_host(s, "OK TEMP\n");
    } else if (sscanf(line, "LANG %d %d", &a, &b) == 2) {
        s->can_lang_valid = a ? 1 : 0;
        s->can_lang_code = (uint8_t)(b & 0xff);
        if (s->bridge_enabled) {
            vip_bridge_send_can_lang(s);
        } else {
            vip_send_bem_car_info(s);
        }
        vip_notify_host(s, "OK LANG\n");
    } else if (sscanf(line, "DOORS %d", &a) == 1) {
        s->doors_mask = (uint8_t)a;
        if (s->bridge_enabled) {
            vip_bridge_send_can_bsg(s);
        } else {
            /* IPCL(0x06, 0x0c) -> VMF(0xa2, 0x09): [4, fl, fr, rl, rr, trunk, hood] */
            uint8_t pl[7] = {
                4,
                (uint8_t)((s->doors_mask & 1) ? 1 : 0),
                (uint8_t)((s->doors_mask & 2) ? 1 : 0),
                (uint8_t)((s->doors_mask & 4) ? 1 : 0),
                (uint8_t)((s->doors_mask & 8) ? 1 : 0),
                (uint8_t)((s->doors_mask & 16) ? 1 : 0),
                (uint8_t)((s->doors_mask & 32) ? 1 : 0),
            };
            vip_enqueue_ipcl(s, 0x06, 0x0c, pl, sizeof(pl));
            vip_send_bem_car_info(s);
        }
        vip_notify_host(s, "OK DOORS\n");
    } else if (sscanf(line, "HANDBRAKE %d", &a) == 1) {
        s->handbrake = (uint8_t)(a ? 1 : 0);
        if (s->bridge_enabled) {
            vip_bridge_send_can_handbrake(s);
        } else {
            /* IPCL(0x06, 0x03) -> VMF(0xA2, 0x02): park-brake / handbrake flag (vipImage.bin 0x2d6e4) */
            uint8_t pl[2] = { s->handbrake, 0 };
            vip_enqueue_ipcl(s, 0x06, 0x03, pl, sizeof(pl));
        }
        vip_notify_host(s, "OK HANDBRAKE\n");
    } else if (sscanf(line, "LIGHTS %d", &a) == 1) {
        /* Deprecated alias for HANDBRAKE (IPCL 0x06:0x03 is park-brake / handbrake) */
        s->lights_mask = (uint8_t)a;
        s->handbrake = (uint8_t)(a ? 1 : 0);
        if (s->bridge_enabled) {
            vip_bridge_send_can_handbrake(s);
        } else {
            /* IPCL(0x06, 0x03) -> VMF(0xa2, 0x02) */
            uint8_t pl[2] = { s->lights_mask, 0 };
            vip_enqueue_ipcl(s, 0x06, 0x03, pl, sizeof(pl));
        }
        vip_notify_host(s, "OK LIGHTS\n");
    } else if (sscanf(line, "OPS_CFG %d %d %d %d", &a, &b, &c, &d) == 4) {
        bool was_enabled = vip_is_ops_enabled(s);
        s->ops_sensors[0] = (uint8_t)(a & 0xff);
        s->ops_sensors[1] = (uint8_t)(b & 0xff);
        s->ops_sensors[2] = (uint8_t)(c & 0xff);
        s->ops_sensors[3] = (uint8_t)(d & 0xff);
        if (s->bridge_enabled) {
            vip_bridge_send_can_gw_list(s);
            if (s->platform == 2) {
                vip_bridge_push_mqb_bap_adp(s);
            }
            if (!was_enabled && vip_is_ops_enabled(s) && s->bridge_boot_phase >= 7) {
                s->bridge_boot_phase = 4;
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
        } else {
            vip_send_ops_config(s);
        }
        vip_notify_host(s, "OK OPS_CFG\n");
    } else if (sscanf(line, "OPS %d %d %d %d", &a, &b, &c, &d) == 4) {
        if (s->bridge_enabled) {
            vip_bridge_send_can_ops(s, (uint8_t)a, (uint8_t)b,
                                    (uint8_t)c, (uint8_t)d);
        } else {
            /* IPCL(0x0c, 0x02) -> VMF(0x70, 0x01): 0x01=FRONT, 0x02=RIGHT, 0x03=REAR, 0x04=LEFT */
            uint8_t front[5] = { 0x01, (uint8_t)a, (uint8_t)b, (uint8_t)c, (uint8_t)d };
            uint8_t rear[5]  = { 0x03, (uint8_t)a, (uint8_t)b, (uint8_t)c, (uint8_t)d };
            vip_enqueue_ipcl(s, 0x0c, 0x02, front, sizeof(front));
            vip_enqueue_ipcl(s, 0x0c, 0x02, rear, sizeof(rear));
            if (s->ops_sensors[2] > 0 || s->ops_sensors[3] > 0) {
                uint8_t right[5] = { 0x02, (uint8_t)a, (uint8_t)b, (uint8_t)c, (uint8_t)d };
                uint8_t left[5]  = { 0x04, (uint8_t)a, (uint8_t)b, (uint8_t)c, (uint8_t)d };
                vip_enqueue_ipcl(s, 0x0c, 0x02, right, sizeof(right));
                vip_enqueue_ipcl(s, 0x0c, 0x02, left, sizeof(left));
            }
            if (vip_is_ops_enabled(s)) {
                bool all_clear = (a >= 250 && b >= 250 && c >= 250 && d >= 250);
                if (all_clear) {
                    if (!(s->rev_gear && vip_is_rvc_coded(s))) {
                        vip_send_popup_ack(s, 0, 0);
                    }
                } else if (s->popup_mode == 0) {
                    vip_send_popup_ack(s, 1, 0);
                }
            }
        }
        vip_notify_host(s, "OK OPS\n");
    } else if (sscanf(line, "VRM %d %d %d %d %63s", &a, &b, &c, &d, arg1) >= 4) {
        s->platform = (a == 2) ? 2 : 1;
        s->brand = (b == 1) ? 1 : 2;
        s->vehicle = (uint8_t)(c & 0xff);
        s->can_speed = (d == 2) ? 2 : 1;
        vip_set_part_num(s, arg1);
        if (s->bridge_enabled) {
            vip_bridge_push_vrm(s);
        } else {
            vip_send_vrm(s);
            vip_send_hw_info(s);
            vip_send_clamp_state(s);
            vip_send_car_status(s);
            vip_send_bem_car_info(s);
        }
        vip_notify_host(s, "OK VRM\n");
    } else if (sscanf(line, "SPEAKERS %d", &a) == 1) {
        s->speakers = (a == 2) ? 2 : 4;
        if (s->bridge_enabled) {
            if (s->platform == 1) {
                s->coding[2] = s->speakers;
                vip_bridge_push_coding(s, true);
            }
        } else {
            vip_send_speakers(s);
        }
        vip_notify_host(s, "OK SPEAKERS\n");
    } else if (sscanf(line, "ENGMODE %d", &a) == 1) {
        s->eng_mode = a ? 1 : 0;
        if (s->bridge_enabled) {
            vip_bridge_push_engmode(s);
        } else {
            vip_send_eng_mode(s);
        }
        vip_notify_host(s, "OK ENGMODE\n");
    } else if (!strncmp(line, "CODING ", 7) || !strncmp(line, "CODING_SYNC ", 12)) {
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
            if (s->bridge_enabled) {
                vip_bridge_push_coding(s, live);
            } else if (live) {
                vip_send_coding(s);
            }
            vip_notify_host(s, live ? "OK CODING\n" : "OK CODING_SYNC\n");
        }
    } else if (sscanf(line, "AUX %d", &a) == 1) {
        s->aux_connected = a ? 1 : 0;
        if (s->bridge_enabled) {
            /* Active-low P8_4 (0=plugged, 1=unplugged) */
            vip_bridge_send_gpio_in(s, 8, 4, s->aux_connected == 0);
        } else {
            uint8_t pl[2] = { 0x82, s->aux_connected };
            vip_enqueue_ipcl(s, 0x08, 0x02, pl, sizeof(pl));
        }
        vip_notify_host(s, "OK AUX\n");
    } else if (sscanf(line, "ECALL %d", &a) == 1) {
        s->ecall_mute_pin = a ? 1 : 0;
        if (s->bridge_enabled) {
            /* Active-low P8_1 (0=muted, 1=unmuted) runs RH850 0x166d6 hw mute;
             * also emit 0x08:0x02 [0x90] when stock PQ VIP omits it for HMI. */
            vip_bridge_send_gpio_in(s, 8, 1, s->ecall_mute_pin == 0);
            if (!s->bridge_rx_saw_mute_in) {
                uint8_t pl[2] = { 0x90, s->ecall_mute_pin };
                vip_enqueue_ipcl(s, 0x08, 0x02, pl, sizeof(pl));
            }
        } else {
            uint8_t pl[2] = { 0x90, s->ecall_mute_pin };
            vip_enqueue_ipcl(s, 0x08, 0x02, pl, sizeof(pl));
        }
        vip_notify_host(s, "OK ECALL\n");
    } else if (sscanf(line, "SAFECODE %d", &a) == 1) {
        s->safe_code_locked = a ? 1 : 0;
        if (s->bridge_enabled) {
            if (s->platform == 2) {
                /* MQB SCode_01 (0x12DD546D, dlc=8) */
                uint8_t sc[8] = {
                    0, 0, 0, (uint8_t)(s->safe_code_locked ? 0x01u : 0x00u),
                    0, 0, 0, 0,
                };
                vip_bridge_send_can_rx(s, 0x12dd546du, sc, sizeof(sc));
            } else {
                /* PQ35 SAFE/component-protection via CAN 0x651 (b0 bit6+bit0) */
                uint8_t cp[7] = { (uint8_t)(s->safe_code_locked ? 0x41u : 0x00u),
                                  0, 0, 0, 0, 0, 0 };
                vip_bridge_send_can_rx(s, 0x651, cp, sizeof(cp));
            }
            if (!s->bridge_rx_saw_sc_state) {
                uint8_t pl[2] = { 0x01, s->safe_code_locked };
                vip_enqueue_ipcl(s, 0x06, 0x0c, pl, sizeof(pl));
            }
        } else {
            uint8_t pl[2] = { 0x01, s->safe_code_locked };
            vip_enqueue_ipcl(s, 0x06, 0x0c, pl, sizeof(pl));
        }
        vip_notify_host(s, "OK SAFECODE\n");
    } else if (sscanf(line, "DELIVERY %d", &a) == 1) {
        s->delivery_mode = a ? 1 : 0;
        if (s->bridge_enabled) {
            if (s->platform == 2) {
                /* MQB Systeminfo_01 (0x585) b1 bit1 = SI_T_Mode */
                vip_bridge_send_can_ign(s);
            } else {
                /* PQ Adaptation Ch 2 (DataFlash block 0x00CD bit 0 = transport mode) */
                uint8_t df_cd[7] = { 0x05, 0x03, 0x00, 0xcd, 0x00, 0x01,
                                     (uint8_t)(s->delivery_mode ? 1 : 0) };
                vip_bridge_send_ipcl(s, 0x0e, 0x01, df_cd, sizeof(df_cd));
            }
            if (!s->bridge_rx_saw_sc_state) {
                uint8_t pl[2] = { 0x02, s->delivery_mode };
                vip_enqueue_ipcl(s, 0x06, 0x0c, pl, sizeof(pl));
            }
        } else {
            uint8_t pl[2] = { 0x02, s->delivery_mode };
            vip_enqueue_ipcl(s, 0x06, 0x0c, pl, sizeof(pl));
        }
        vip_notify_host(s, "OK DELIVERY\n");
    } else if (sscanf(line, "ODO %d", &a) == 1) {
        if (a < 0) {
            a = 0;
        }
        if (a > 0xffffff) {
            a = 0xffffff;
        }
        s->odometer_km = (uint32_t)a;
        if (s->bridge_enabled) {
            vip_bridge_send_can_odo_time(s);
            vip_bridge_send_can_units(s);
        } else {
            vip_send_odometer(s);
        }
        vip_notify_host(s, "OK ODO\n");
    } else if (sscanf(line, "MFA %d %d %d %d", &a, &b, &c, &d) == 4) {
        int spd = (a < 0) ? 0 : (a > 600 ? 600 : a);
        int cons = (b < 0) ? 0 : (b > 999 ? 999 : b);
        int range_km = (c < 0) ? 0 : (c > 9999 ? 9999 : c);
        int trip_km = (d < 0) ? 0 : (d > 1000000 ? 1000000 : d);
        if (s->bridge_enabled) {
            vip_bridge_send_can_mfa(s, (uint16_t)(spd * 10), (uint16_t)(cons * 10),
                                    (uint16_t)range_km, (uint32_t)trip_km * 10u);
        } else {
            uint16_t spd10 = (uint16_t)(spd * 10);
            uint16_t cons10 = (uint16_t)(cons * 10);
            uint32_t trip10 = (uint32_t)trip_km * 10u;
            uint32_t mins = (spd > 0) ? (uint32_t)(((uint64_t)trip_km * 60u) / (uint32_t)spd) : 0u;
            uint8_t range_pl[7] = {
                0x53,
                (uint8_t)((range_km >> 8) & 0xff), (uint8_t)(range_km & 0xff),
                0xff, 0xff, 0x00, 0x00,
            };
            uint8_t mfa_pl[19] = {
                0x56,
                (uint8_t)((cons10 >> 8) & 0xff), (uint8_t)(cons10 & 0xff),
                0x00, 0x00,
                0x00, 0x00,
                (uint8_t)((trip10 >> 24) & 0xff), (uint8_t)((trip10 >> 16) & 0xff),
                (uint8_t)((trip10 >> 8) & 0xff),  (uint8_t)(trip10 & 0xff),
                (uint8_t)((mins >> 24) & 0xff),   (uint8_t)((mins >> 16) & 0xff),
                (uint8_t)((mins >> 8) & 0xff),    (uint8_t)(mins & 0xff),
                (uint8_t)((spd10 >> 8) & 0xff),   (uint8_t)(spd10 & 0xff),
                0x00, 0x00,
            };
            vip_enqueue_ipcl(s, 0x0c, 0x02, range_pl, sizeof(range_pl));
            vip_enqueue_ipcl(s, 0x0c, 0x02, mfa_pl, sizeof(mfa_pl));
        }
        vip_notify_host(s, "OK MFA\n");
    } else if (sscanf(line, "CLIMATE %d %d %d %d", &a, &b, &c, &d) == 4) {
        if (s->bridge_enabled) {
            vip_bridge_send_can_climate(s, (uint8_t)a, (uint8_t)b,
                                        (uint8_t)c, (uint8_t)d);
        } else {
            uint8_t pl[5] = { 0x01, (uint8_t)a, (uint8_t)b, (uint8_t)c, (uint8_t)d };
            vip_enqueue_ipcl(s, 0x0c, 0x04, pl, sizeof(pl));
        }
        vip_notify_host(s, "OK CLIMATE\n");
    } else if (sscanf(line, "SWC %63s", arg1) == 1) {
        if (s->bridge_enabled) {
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
        } else if (!strcmp(arg1, "VOL+")) {
            vip_send_swc_key(s, 0x57);
        } else if (!strcmp(arg1, "VOL-")) {
            vip_send_swc_key(s, 0x58);
        } else if (!strcmp(arg1, "MUTE")) {
            vip_send_swc_key(s, 0x5d);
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
        s->can_time_year = (uint8_t)((a >= 2000 ? a - 2000 : 0) & 0x7f);
        s->can_time_month = (uint8_t)(b & 0x0f);
        s->can_time_day = (uint8_t)(c & 0x1f);
        s->can_time_hour = (uint8_t)(d & 0x1f);
        s->can_time_min = (uint8_t)(e & 0x3f);
        s->can_time_sec = (uint8_t)(f & 0x3f);
        if (s->bridge_enabled) {
            vip_bridge_send_can_odo_time(s);
            vip_bridge_send_can_units(s);
        } else {
            /* IPCL(0x06, 0x07) -> VMF(0x10, 0x06): pwr_agent_vmf_rcv_network_rtc */
            uint8_t pl[7] = {
                s->can_time_year, (uint8_t)b, (uint8_t)c,
                (uint8_t)d, (uint8_t)e, (uint8_t)f, 0
            };
            vip_enqueue_ipcl(s, 0x06, 0x07, pl, sizeof(pl));
        }
        vip_notify_host(s, "OK TIME\n");
    } else if (!strncmp(line, "TUNER ", 6)) {
        char ps_buf[32] = {0};
        int n = sscanf(line + 6, "%d %31[^\r\n]", &a, ps_buf);
        if (n >= 1 && a >= 500) {
            vip_tuner_stop_op(s, NULL);
            s->fm_freq = (uint16_t)a;
            s->tuner_band = (a < 2000) ? 3 : 0;
            s->active_preset = 0;
            s->tuner_state = VIP_TUNER_ST_TUNED;
            if (n >= 2 && ps_buf[0]) {
                pstrcpy(s->rds_ps, sizeof(s->rds_ps), ps_buf);
                snprintf(s->rds_rt, sizeof(s->rds_rt),
                         "%s - %u.%02u MHz Stereo RDS (RCD 330 QEMU)",
                         ps_buf, s->fm_freq / 100, s->fm_freq % 100);
            } else {
                vip_update_rds_from_freq(s);
            }
            if (s->bridge_enabled) {
                vip_bridge_send_tuner_set(s);
                /* Command RH850 tuner (0x37396 case 0x65) to tune to the
                 * simulated station so RH850 reads RIIC0 SAF775x + RDS PS! */
                uint8_t tune[3] = {
                    0x65,
                    (uint8_t)((s->fm_freq >> 8) & 0xffu),
                    (uint8_t)(s->fm_freq & 0xffu),
                };
                vip_bridge_send_ipcl(s, 0x05, 0x01, tune, sizeof(tune));
            } else {
                vip_send_tuner_status(s);
            }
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
        unsigned int grp = 0, sub = 0;
        int consumed = 0;
        if (sscanf(line + 8, "%x %x%n", &grp, &sub, &consumed) == 2 &&
            grp <= 0xff && sub <= 0xff &&
            (line[8 + consumed] == '\0' ||
             line[8 + consumed] == ' ' ||
             line[8 + consumed] == '\t')) {
            uint8_t frame[IPCL_MAX_FRAME];
            int plen = 0;
            if (vip_parse_hex_frame_bytes(line + 8 + consumed, &frame[4],
                                          (int)sizeof(frame) - 4, &plen)) {
                if (s->bridge_enabled) {
                    vip_bridge_send_ipcl(s, (uint8_t)grp, (uint8_t)sub,
                                         &frame[4], (uint16_t)plen);
                } else {
                    uint16_t mlen = (uint16_t)(4 + plen);
                    frame[0] = (uint8_t)((mlen >> 8) & 0xff);
                    frame[1] = (uint8_t)(mlen & 0xff);
                    frame[2] = (uint8_t)grp;
                    frame[3] = (uint8_t)sub;
                    vip_handle_host_frame(s, frame, mlen);
                }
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
                vip_enqueue_ipcl(s, (uint8_t)grp, (uint8_t)sub, pl, (uint16_t)plen);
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
        timer_del(s->pwr_hold_timer);
        s->pwr_btn_down = false;
        s->pwr_reboot_fired = false;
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
        if (s->q_count > 0) st |= 1u;
        if (s->key_count > 0) st |= 2u;
        if (!s->rev_gear) st |= 4u;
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
        if (s->mmio_tx_len >= 6) {
            uint16_t flen = ((uint16_t)(s->mmio_tx_buf[0] & 0x0fu) << 8) |
                            s->mmio_tx_buf[1];
            if (flen >= 6 && flen <= s->mmio_tx_len) {
                if (s->bridge_enabled) {
                    vip_bridge_enqueue_tx(s, s->mmio_tx_buf, flen);
                    vip_bridge_snoop_host_tx(s, s->mmio_tx_buf + 2, flen - 4);
                } else {
                    vip_handle_host_frame(s, s->mmio_tx_buf + 2, flen - 4);
                    vip_pulse_srq(s);
                }
            }
        }
        s->mmio_tx_len = 0;
    } else if (offset == 0x28) {
        /*
         * BT_RST mirror: the guest hal shim forwards writes to the emulated
         * /sys/class/gpio/gpio176/value here (bit 0: 0 = reset low, 1 = high).
         */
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
    s->tuner_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, vip_tuner_timer_cb, s);
    s->pwr_hold_timer = timer_new_ms(QEMU_CLOCK_REALTIME,
                                     vip_pwr_hold_timer_cb, s);

    /* Non-volatile RH850 VIP EEPROM defaults (preserved across SoC resets) */
    s->platform = 1;  /* PQ */
    s->brand = 2;     /* VW */
    s->vehicle = 0x13;/* VW370 */
    s->can_speed = 1; /* HS 500k */
    pstrcpy(s->part_num, sizeof(s->part_num), "6RD035187B ");
    pstrcpy(s->hw_ver, sizeof(s->hw_ver), "541");
    pstrcpy(s->serial_num, sizeof(s->serial_num), "VWZ1Z2R3300001");
    memset(s->coding, 0, sizeof(s->coding));
    memcpy(s->coding, default_pq_coding, sizeof(default_pq_coding));
    s->coding_len = sizeof(default_pq_coding);
    s->speakers = 4;
    s->eng_mode = 0;
    s->threshold_high = 5;  /* PQ Adaptation Ch 36 (DAT_ram_fee00017) */
    s->ml_country_code = 0; /* PQ Adaptation Ch 47 (DAT_ram_fee00018) */
    s->ops_sensors[0] = 4;
    s->ops_sensors[1] = 4;
    s->ops_sensors[2] = 0;
    s->ops_sensors[3] = 0;
    memset(s->pss_warm_ram, 0, sizeof(s->pss_warm_ram));

    /* Apply validated qdev startup property overrides (headless / coding-file parity) */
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
    timer_del(s->tuner_timer);
    timer_del(s->pwr_hold_timer);
    if (s->bridge_timer) {
        timer_del(s->bridge_timer);
    }
    if (s->bridge_can_timer) {
        timer_del(s->bridge_can_timer);
    }
    if (s->bridge_swc_timer) {
        timer_del(s->bridge_swc_timer);
    }
    s->bridge_swc_cnt = 0;
    s->bridge_boot_phase = 0;
    s->bridge_rx_saw_sc_state = false;
    s->bridge_rx_saw_mute_in = false;
    s->bridge_ops_active = false;
    if (s->bridge_enabled && qemu_chr_fe_backend_connected(&s->bridge_chr) &&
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
    s->pwr_reboot_fired = false;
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
    s->rhd = 0;
    s->doors_mask = 0;
    s->lights_mask = 0;
    s->handbrake = 0;
    s->vol_level = 10;
    s->muted = 0;
    s->dsp_bal = 9;
    s->dsp_fad = 9;
    s->dsp_bass = 9;
    s->dsp_mid = 9;
    s->dsp_treb = 9;
    s->popup_mode = 0;
    s->backlight_on = 1;
    s->aux_connected = 0;
    s->ecall_mute_pin = 0;
    s->safe_code_locked = 0;
    s->delivery_mode = 0;
    s->odometer_km = 0;
    s->can_lang_valid = 0;
    s->can_lang_code = 0;
    s->audio_pri = 0x01;
    s->audio_sec = 0x01;
    s->audio_main_page = 0x01;
    s->audio_sub_page = 0x00;

    s->fm_freq = 9580;
    s->tuner_saved_freq = 0;
    s->tuner_band = 0;
    s->tuner_state = VIP_TUNER_ST_IDLE;
    s->tuner_op = VIP_TUNER_OP_NONE;
    s->tuner_op_down = false;
    s->active_preset = 0;
    s->seek_mode = 0;
    s->sort_mode = 0;
    s->tuner_trace = false;
    vip_tuner_reset_presets(s, true, true);
    pstrcpy(s->rds_ps, sizeof(s->rds_ps), "RCD 330 ");
    pstrcpy(s->rds_rt, sizeof(s->rds_rt),
            "RCD 330 Desay SV / Visteon Infotainment - 95.8 MHz");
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
    s->cmd_len = 0;
    s->cmd_overflow = false;
    s->bridge_rx_len = 0;
    s->bridge_state = BRIDGE_ST_IDLE;
    s->bridge_tx_inflight = false;
    return 0;
}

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
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = vip_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_SSI_PERIPHERAL(parent_obj, Rcd330VipState),
        VMSTATE_BOOL(knob_a_level, Rcd330VipState),
        VMSTATE_BOOL(srq_low, Rcd330VipState),
        VMSTATE_INT32(knob_pending_steps, Rcd330VipState),
        VMSTATE_UINT16(held_keys_mask, Rcd330VipState),
        VMSTATE_BOOL(cs_active, Rcd330VipState),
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
        VMSTATE_UINT8(doors_mask, Rcd330VipState),
        VMSTATE_UINT8(handbrake, Rcd330VipState),
        VMSTATE_UINT8(vol_level, Rcd330VipState),
        VMSTATE_UINT8(muted, Rcd330VipState),
        VMSTATE_UINT8_ARRAY(coding, Rcd330VipState, 25),
        VMSTATE_UINT8(coding_len, Rcd330VipState),
        VMSTATE_UINT8_ARRAY(pss_warm_ram, Rcd330VipState, 512),
        VMSTATE_UINT8_ARRAY(mmio_tx_buf, Rcd330VipState, IPCL_MAX_FRAME),
        VMSTATE_UINT16(mmio_tx_len, Rcd330VipState),
        VMSTATE_UINT8_ARRAY(mmio_rx_buf, Rcd330VipState, IPCL_MAX_FRAME),
        VMSTATE_UINT16(mmio_rx_len, Rcd330VipState),
        VMSTATE_UINT16(mmio_rx_pos, Rcd330VipState),
        VMSTATE_BOOL(bridge_srq_low, Rcd330VipState),
        VMSTATE_STRUCT_ARRAY(bridge_tx_q, Rcd330VipState, VIP_QUEUE_CAP, 1,
                             vmstate_ipcl_frame, IpclFrame),
        VMSTATE_INT32(bridge_tx_head, Rcd330VipState),
        VMSTATE_INT32(bridge_tx_tail, Rcd330VipState),
        VMSTATE_INT32(bridge_tx_count, Rcd330VipState),
        VMSTATE_UINT8(bridge_swc_cnt, Rcd330VipState),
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
    dc->desc = "VW RCD 330 Renesas RH850 VIP MCU (SPI IPCL + CAN/Buttons)";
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
