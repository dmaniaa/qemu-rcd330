/*
 * Renesas RH850 Vehicle Interface Processor (VIP) MCU Emulation for VW RCD 330
 *
 * Emulates the SPI IPCL link to libHAL.so / opt/vgw:
 *  - Responds to pwr_agent watchdog keepalives and vgw TX commands
 *  - Queues VIP -> SoC IPCL frames (physical buttons, rotary encoders,
 *    CAN/BAP telemetry, RVC reverse gear, OPS, climate, time sync)
 *  - Exposes a line-based control protocol over QEMU Chardev (TCP/Unix socket)
 *    for the desktop control panel UI.
 *
 * This code is licensed under the GPL, version 2 or later.
 */

#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "chardev/char-fe.h"
#include "system/memory.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/ssi/ssi.h"
#include "qemu/module.h"
#include "qemu/timer.h"

#define TYPE_RCD330_VIP "rcd330-vip"
OBJECT_DECLARE_SIMPLE_TYPE(Rcd330VipState, RCD330_VIP)

#define IPCL_MAX_FRAME      1024
#define VIP_QUEUE_CAP       64

typedef struct {
    uint8_t data[IPCL_MAX_FRAME];
    uint16_t len;
} IpclFrame;

typedef enum {
    SPI_PHASE_HDR = 0,
    SPI_PHASE_DATA,
    SPI_PHASE_ACK,
} SpiPhase;

struct Rcd330VipState {
    SSIPeripheral parent_obj;

    CharFrontend chr;
    qemu_irq srq_irq;
    qemu_irq knob_a_irq;
    qemu_irq knob_b_irq;
    bool knob_a_level;
    bool srq_low;
    int knob_pending_steps;
    QEMUTimer *srq_timer;
    QEMUTimer *knob_timer;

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
    char cmd_buf[512];
    int cmd_len;

    /* Simulated vehicle state */
    uint8_t ign_state;   /* 0=OFF, 1=CL_S, 2=CL_15 */
    uint8_t rev_gear;    /* 0=forward, 1=reverse */
    uint16_t speed_kmh;
    uint16_t rpm;
    uint8_t fuel_pct;
    int8_t ext_temp_c;
    uint8_t doors_mask;
    uint8_t lights_mask;
    uint8_t vol_level;   /* 0..30 */
    uint8_t muted;       /* 0/1 */
    uint8_t pwr_off;     /* 0=RUN, 1=OFF_USER */
    uint16_t fm_freq;    /* in 10 kHz units (FM) or 1 kHz units (AM) */
    uint8_t tuner_band;  /* 0=FM1, 1=FM2, 3=AM */
    char rds_ps[9];      /* 8-char RDS PS name */
    char rds_rt[73];     /* 72-char RDS RadioText */
    uint8_t wd_handshakes_sent;

    /* Fast MMIO IPCL bridge (0x021fc000) bypassing imx-sdma */
    MemoryRegion mmio;
    uint8_t mmio_tx_buf[IPCL_MAX_FRAME];
    uint16_t mmio_tx_len;
    uint8_t mmio_rx_buf[IPCL_MAX_FRAME];
    uint16_t mmio_rx_len;
    uint16_t mmio_rx_pos;

    /* Virtual /dev/event0 hardkey & tune-knob FIFO (MMIO offset 0x20) */
    uint32_t key_q[64];
    int key_head;
    int key_tail;
    int key_count;

    /* Direct VMF Audio/Volume event FIFO (MMIO offset 0x24) */
    uint32_t vol_q[32];
    int vol_head;
    int vol_tail;
    int vol_count;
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

    vip_pulse_srq(s);
}

typedef struct {
    uint16_t freq;
    const char *ps;
    const char *rt;
} VipFmPreset;

static const VipFmPreset vip_fm_presets[] = {
    { 8750,  "VW RADIO", "VW RCD 330 QEMU Live FM/RDS Simulation - 87.5 MHz" },
    { 9120,  "BAYERN 3", "BAYERN 3 - Hits & Traffic Service - 91.2 MHz" },
    { 9580,  "RCD 330 ", "RCD 330 Desay SV / Visteon Infotainment - 95.8 MHz" },
    { 9850,  "SWR3    ", "SWR3 - Mehr Hits, Mehr Kicks - 98.5 MHz" },
    { 10140, "RADIO 1 ", "RADIO 1 - Digital Stereo Broadcast - 101.4 MHz" },
    { 10460, "CLASSIC ", "CLASSIC FM - Symphony Orchestra Live - 104.6 MHz" },
};

static void vip_update_rds_from_freq(Rcd330VipState *s)
{
    if (s->tuner_band >= 3) {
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

static void vip_send_station_list(Rcd330VipState *s)
{
    /*
     * IPCL(0x05, 0x00) -> VMF(0x6f, 0x00) VAMFMProxy case 0x40 (0xae28c):
     *   [0x40, 0x01, entries...] where each 12-byte entry is:
     *   [freq_lo, freq_hi, flags, ps[0..7], sig]
     */
    uint8_t list[2 + ARRAY_SIZE(vip_fm_presets) * 12];
    memset(list, 0, sizeof(list));
    list[0] = 0x40;
    list[1] = 0x01;
    for (size_t i = 0; i < ARRAY_SIZE(vip_fm_presets); i++) {
        uint8_t *e = &list[2 + i * 12];
        e[0] = (uint8_t)(vip_fm_presets[i].freq & 0xff);
        e[1] = (uint8_t)((vip_fm_presets[i].freq >> 8) & 0xff);
        e[2] = 0x03;
        memset(&e[3], ' ', 8);
        size_t pslen = strlen(vip_fm_presets[i].ps);
        if (pslen > 8) {
            pslen = 8;
        }
        memcpy(&e[3], vip_fm_presets[i].ps, pslen);
        e[11] = 0x01;
    }
    vip_enqueue_ipcl(s, 0x05, 0x00, list, sizeof(list));
}

static void vip_send_tuner_status(Rcd330VipState *s)
{
    /*
     * IPCL(0x05, 0x00) -> VMF(0x6f, 0x00) VAMFMProxy::RecieveVmfMsg (0xae28c):
     *   0x3d: [0x3d, freq_lo, freq_hi, ps[0..7], band, flags, state] (15 bytes)
     *   0x3f: [0x3f, rt[0..71]] (73 bytes)
     *   0x40: station list
     */
    uint8_t st[15];
    memset(st, 0, sizeof(st));
    st[0] = 0x3d;
    st[1] = (uint8_t)(s->fm_freq & 0xff);
    st[2] = (uint8_t)((s->fm_freq >> 8) & 0xff);
    memset(&st[3], ' ', 8);
    size_t pslen = strlen(s->rds_ps);
    if (pslen > 8) {
        pslen = 8;
    }
    memcpy(&st[3], s->rds_ps, pslen);
    st[11] = s->tuner_band;
    st[12] = 0x03; /* Stereo + RDS available */
    st[13] = 0x09; /* Tuned / Idle state */
    vip_enqueue_ipcl(s, 0x05, 0x00, st, sizeof(st));

    uint8_t rt[73];
    memset(rt, ' ', sizeof(rt));
    rt[0] = 0x3f;
    size_t rtlen = strlen(s->rds_rt);
    if (rtlen > 72) {
        rtlen = 72;
    }
    memcpy(&rt[1], s->rds_rt, rtlen);
    vip_enqueue_ipcl(s, 0x05, 0x00, rt, sizeof(rt));
    vip_send_station_list(s);
}

static void vip_send_startup_handshake(Rcd330VipState *s)
{
    static const uint8_t ready_reply[] = { 0x01 };
    uint8_t run_mode[] = { 0x03, 0x03, 0x00, (uint8_t)(s->ign_state ? 1 : 0) };
    uint8_t dev_sts[]  = { 0x05, (uint8_t)((s->ign_state >= 2 ? 0x04 : 0) |
                                           (s->ign_state >= 1 ? 0x01 : 0)),
                           0x00, 0x00, 0x00 };
    static const uint8_t audio_mode_reply[] = { 0x81, 0x03, 0x03, 0x01 };
    vip_enqueue_ipcl(s, 0x01, 0x01, ready_reply, sizeof(ready_reply));
    vip_enqueue_ipcl(s, 0x01, 0x01, run_mode, sizeof(run_mode));
    vip_enqueue_ipcl(s, 0x01, 0x03, dev_sts, sizeof(dev_sts));
    vip_enqueue_ipcl(s, 0x08, 0x02, audio_mode_reply, sizeof(audio_mode_reply));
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
        /* Auto-reply to pwr_agent startup handshake (VMF 0x8f:0x01 -> IPCL 0x01:0x01) */
        if (grp == 0x01 && sub == 0x01) {
            vip_send_startup_handshake(s);
        }
        /* Auto-handshake on pwr_agent watchdog keepalives (IPCL 0x01:0x03) */
        if (grp == 0x01 && sub == 0x03) {
            if (s->wd_handshakes_sent < 12) {
                s->wd_handshakes_sent++;
                vip_send_startup_handshake(s);
            }
        }
        /* Auto-reply to VAudioProxy::OnGetAudioModeFromVIP (0x8f:0x27 -> IPCL 0x08:0x03) */
        if ((grp == 0x02 && sub == 0x08) || (grp == 0x08 && sub == 0x03)) {
            vip_send_startup_handshake(s);
        }
        /* AM/FM Tuner control commands from VAMFMProxy (VMF 0x8f:0x22 -> IPCL 0x05:0x01 per opt/vgw BIF1) */
        if (grp == 0x05 && sub == 0x01) {
            if (plen >= 3 && pl[0] == 0x65) {
                uint16_t fq = ((uint16_t)pl[1] << 8) | pl[2];
                if (fq < 500) {
                    fq = ((uint16_t)pl[2] << 8) | pl[1];
                }
                if (fq >= 500) {
                    s->fm_freq = fq;
                    if (fq < 2000) {
                        s->tuner_band = 3;
                    } else if (s->tuner_band >= 3) {
                        s->tuner_band = 0;
                    }
                    vip_update_rds_from_freq(s);
                }
            } else if (plen >= 3 && pl[0] == 0x37) {
                /* 0xad560: [0x37, is_down | ((steps & 0xff) << 1), 0x01] */
                bool is_down = (pl[1] & 1) != 0;
                int steps = pl[1] >> 1;
                if (steps < 1) {
                    steps = 1;
                }
                if (s->tuner_band >= 3) {
                    int delta = steps * 9;
                    int nf = (int)s->fm_freq + (is_down ? -delta : delta);
                    if (nf > 1602) nf = 531;
                    if (nf < 531) nf = 1602;
                    s->fm_freq = (uint16_t)nf;
                } else {
                    int delta = steps * 10;
                    int nf = (int)s->fm_freq + (is_down ? -delta : delta);
                    if (nf > 10800) nf = 8750;
                    if (nf < 8750) nf = 10800;
                    s->fm_freq = (uint16_t)nf;
                }
                vip_update_rds_from_freq(s);
            } else if (plen >= 2 && pl[0] == 0x30) {
                /* 0xaf164: band switch */
                s->tuner_band = pl[1];
                if (s->tuner_band >= 3 && s->fm_freq >= 2000) {
                    s->fm_freq = 999;
                } else if (s->tuner_band < 3 && s->fm_freq < 2000) {
                    s->fm_freq = 9580;
                }
                vip_update_rds_from_freq(s);
                uint8_t bc[15];
                memset(bc, 0, sizeof(bc));
                bc[0] = 0x3e;
                bc[1] = (uint8_t)(s->fm_freq & 0xff);
                bc[2] = (uint8_t)((s->fm_freq >> 8) & 0xff);
                memset(&bc[3], ' ', 8);
                size_t pslen = strlen(s->rds_ps);
                if (pslen > 8) {
                    pslen = 8;
                }
                memcpy(&bc[3], s->rds_ps, pslen);
                bc[11] = s->tuner_band;
                bc[12] = 0x03;
                bc[13] = 0x09;
                vip_enqueue_ipcl(s, 0x05, 0x00, bc, sizeof(bc));
            } else if (plen >= 1 && pl[0] == 0x4e) {
                /* 0xae1f0: seek mode query -> 0x43 */
                static const uint8_t seek_mode[2] = { 0x43, 0x00 };
                vip_enqueue_ipcl(s, 0x05, 0x00, seek_mode, sizeof(seek_mode));
            }
            vip_send_tuner_status(s);
        }
        g_autofree char *line = g_strdup_printf("HOST_TX 0x%02x 0x%02x len=%u\n",
                                                grp, sub, (unsigned)plen);
        vip_notify_host(s, line);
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
            /* Prepare next queued frame if any */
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
                vip_handle_host_frame(s, s->host_rx_buf, host_rem - 2);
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

/* Exact /dev/event0 EV_KEY codes verified from 5624_vw opt/hmi VIPCLNotifyFilter */
static uint8_t vip_button_code(const char *name)
{
    if (!strcmp(name, "RADIO"))   return 1;  /* HandleLPCLHardKeyRadio */
    if (!strcmp(name, "MEDIA"))   return 2;  /* HandleLPCLHardKeyMedia */
    if (!strcmp(name, "VOICE"))   return 3;  /* Voice / Mute */
    if (!strcmp(name, "MUTE"))    return 3;  /* Mute */
    if (!strcmp(name, "SETUP"))   return 4;  /* HandleLPCLHardKeySet */
    if (!strcmp(name, "PHONE"))   return 5;  /* HandleLPCLHardKeyPhone */
    if (!strcmp(name, "TUNE_OK")) return 6;  /* HandleLPCLHardKeyTune */
    if (!strcmp(name, "EJECT"))   return 9;  /* Engineering / Eject */
    if (!strcmp(name, "APP"))     return 10; /* App-Connect */
    return 0;
}

static void vip_enqueue_vol(Rcd330VipState *s, uint8_t kind, uint8_t v1, uint8_t v2)
{
    if (s->vol_count >= 32) {
        return;
    }
    s->vol_q[s->vol_tail] = 0x80000000u | ((uint32_t)kind << 16) |
                            ((uint32_t)v1 << 8) | v2;
    s->vol_tail = (s->vol_tail + 1) % 32;
    s->vol_count++;
}

static void vip_send_car_status(Rcd330VipState *s)
{
    /* IPCL(0x06, 0x06) -> VMF(0xa2, 0x05): [ext_temp_raw, 0, 0, 0, 0, rev_gear, 0] */
    uint8_t temp_raw = (uint8_t)((s->ext_temp_c + 50) * 2);
    uint8_t pl[7] = { temp_raw, 0, 0, 0, 0, s->rev_gear, 0 };
    vip_enqueue_ipcl(s, 0x06, 0x06, pl, sizeof(pl));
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

static void vip_step_volume(Rcd330VipState *s, int delta)
{
    uint8_t old_v = s->vol_level;
    int nv = (int)old_v + delta;
    if (nv < 0) nv = 0;
    if (nv > 30) nv = 30;
    s->vol_level = (uint8_t)nv;
    s->muted = 0;
    vip_enqueue_vol(s, 1, s->vol_level, old_v);
}

static void vip_process_cmd(Rcd330VipState *s, const char *line)
{
    char cmd[32] = {0};
    char arg1[32] = {0};
    int a = 0, b = 0, c = 0, d = 0, e = 0, f = 0;

    if (sscanf(line, "BTN %31s %d", arg1, &a) == 2) {
        if (!strcmp(arg1, "POWER")) {
            if (a) {
                /* Toggle between PWR_STATE_RUN (3) and PWR_STATE_OFF_USER (7) */
                s->pwr_off = !s->pwr_off;
                uint8_t pl[4] = { 0x03, (uint8_t)(s->pwr_off ? 7 : 3), 0x00,
                                  (uint8_t)(s->ign_state ? 1 : 0) };
                vip_enqueue_ipcl(s, 0x01, 0x01, pl, sizeof(pl));
            }
        } else if (!strcmp(arg1, "MUTE")) {
            if (a) {
                s->muted = !s->muted;
                vip_enqueue_vol(s, 2, s->muted, 0);
            }
            vip_enqueue_key(s, 3, (uint8_t)(a ? 1 : 0));
        } else {
            uint8_t code = vip_button_code(arg1);
            if (code > 0) {
                vip_enqueue_key(s, code, (uint8_t)(a ? 1 : 0));
            }
        }
        vip_notify_host(s, "OK BTN\n");
    } else if (sscanf(line, "ENC %31s %d", arg1, &a) == 2) {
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
        } else {
            /* VOL knob: direct VMF(0x3f, 0x00) primary volume update + IPCL */
            if (a != 0) {
                vip_step_volume(s, a > 0 ? 1 : -1);
            }
        }
        vip_notify_host(s, "OK ENC\n");
    } else if (sscanf(line, "IGN %d", &a) == 1) {
        s->ign_state = (uint8_t)a;
        /* PA_OUT_DEV_STS: IPCL(0x01, 0x03) -> VMF(0x10, 0x03) -> pwr_agent -> VMF(0x0c, 0x04)
         * b0 bits 1:0 = ACC (CL_S), bits 3:2 = IGN (CL_15) */
        uint8_t dev_b0 = (uint8_t)((s->ign_state >= 2 ? 0x04 : 0x00) |
                                   (s->ign_state >= 1 ? 0x01 : 0x00));
        uint8_t dev_pl[5] = { 0x05, dev_b0, 0x00, 0x00, 0x00 };
        uint8_t mode = (s->ign_state == 0) ? 2 : 3; /* 2=PWR_STATE_STANDBY, 3=PWR_STATE_RUN */
        uint8_t pwr_pl[4] = { 0x03, mode, 0x00, (uint8_t)(s->ign_state ? 1 : 0) };
        vip_enqueue_ipcl(s, 0x01, 0x01, pwr_pl, sizeof(pwr_pl));
        vip_enqueue_ipcl(s, 0x01, 0x03, dev_pl, sizeof(dev_pl));
        vip_notify_host(s, "OK IGN\n");
    } else if (sscanf(line, "REV %d", &a) == 1) {
        s->rev_gear = (uint8_t)(a ? 1 : 0);
        vip_send_car_status(s);
        vip_notify_host(s, "OK REV\n");
    } else if (sscanf(line, "SPEED %d", &a) == 1) {
        s->speed_kmh = (uint16_t)a;
        vip_send_speed_rpm(s);
        vip_notify_host(s, "OK SPEED\n");
    } else if (sscanf(line, "RPM %d", &a) == 1) {
        s->rpm = (uint16_t)a;
        vip_send_speed_rpm(s);
        vip_notify_host(s, "OK RPM\n");
    } else if (sscanf(line, "FUEL %d", &a) == 1) {
        s->fuel_pct = (uint8_t)a;
        /* IPCL(0x06, 0x04) -> VMF(0xa2, 0x03) */
        uint8_t pl[3] = { s->fuel_pct, 0, 0 };
        vip_enqueue_ipcl(s, 0x06, 0x04, pl, sizeof(pl));
        vip_notify_host(s, "OK FUEL\n");
    } else if (sscanf(line, "TEMP %d", &a) == 1) {
        s->ext_temp_c = (int8_t)a;
        vip_send_car_status(s);
        vip_notify_host(s, "OK TEMP\n");
    } else if (sscanf(line, "DOORS %d", &a) == 1) {
        s->doors_mask = (uint8_t)a;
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
        vip_notify_host(s, "OK DOORS\n");
    } else if (sscanf(line, "LIGHTS %d", &a) == 1) {
        s->lights_mask = (uint8_t)a;
        /* IPCL(0x06, 0x03) -> VMF(0xa2, 0x02) */
        uint8_t pl[2] = { s->lights_mask, 0 };
        vip_enqueue_ipcl(s, 0x06, 0x03, pl, sizeof(pl));
        vip_notify_host(s, "OK LIGHTS\n");
    } else if (sscanf(line, "OPS %d %d %d %d", &a, &b, &c, &d) == 4) {
        /* IPCL(0x0c, 0x02) -> VMF(0x70, 0x01): 0x01=PARK_SPACE_FRONT, 0x03=PARK_SPACE_REAR */
        uint8_t front[5] = { 0x01, (uint8_t)a, (uint8_t)b, (uint8_t)c, (uint8_t)d };
        uint8_t rear[5]  = { 0x03, (uint8_t)a, (uint8_t)b, (uint8_t)c, (uint8_t)d };
        vip_enqueue_ipcl(s, 0x0c, 0x02, front, sizeof(front));
        vip_enqueue_ipcl(s, 0x0c, 0x02, rear, sizeof(rear));
        vip_notify_host(s, "OK OPS\n");
    } else if (sscanf(line, "CLIMATE %d %d %d %d", &a, &b, &c, &d) == 4) {
        uint8_t pl[5] = { 0x01, (uint8_t)a, (uint8_t)b, (uint8_t)c, (uint8_t)d };
        vip_enqueue_ipcl(s, 0x0c, 0x04, pl, sizeof(pl));
        vip_notify_host(s, "OK CLIMATE\n");
    } else if (sscanf(line, "SWC %31s", arg1) == 1) {
        if (!strcmp(arg1, "VOL+")) {
            vip_step_volume(s, 1);
        } else if (!strcmp(arg1, "VOL-")) {
            vip_step_volume(s, -1);
        } else if (!strcmp(arg1, "MUTE")) {
            s->muted = !s->muted;
            vip_enqueue_vol(s, 2, s->muted, 0);
        } else {
            uint8_t code = vip_button_code(arg1);
            if (code > 0) {
                vip_enqueue_key(s, code, 1);
                vip_enqueue_key(s, code, 0);
            }
        }
        vip_notify_host(s, "OK SWC\n");
    } else if (sscanf(line, "TIME %d %d %d %d %d %d",
                      &a, &b, &c, &d, &e, &f) == 6) {
        /* IPCL(0x06, 0x07) -> VMF(0x10, 0x06): pwr_agent_vmf_rcv_network_rtc */
        uint8_t pl[7] = {
            (uint8_t)(a - 2000), (uint8_t)b, (uint8_t)c,
            (uint8_t)d, (uint8_t)e, (uint8_t)f, 0
        };
        vip_enqueue_ipcl(s, 0x06, 0x07, pl, sizeof(pl));
        vip_notify_host(s, "OK TIME\n");
    } else if (!strncmp(line, "TUNER ", 6)) {
        char ps_buf[32] = {0};
        int n = sscanf(line + 6, "%d %31[^\r\n]", &a, ps_buf);
        if (n >= 1 && a >= 500) {
            s->fm_freq = (uint16_t)a;
            s->tuner_band = (a < 2000) ? 3 : 0;
            if (n >= 2 && ps_buf[0]) {
                pstrcpy(s->rds_ps, sizeof(s->rds_ps), ps_buf);
                snprintf(s->rds_rt, sizeof(s->rds_rt),
                         "%s - %u.%02u MHz Stereo RDS (RCD 330 QEMU)",
                         ps_buf, s->fm_freq / 100, s->fm_freq % 100);
            } else {
                vip_update_rds_from_freq(s);
            }
            vip_send_tuner_status(s);
            vip_notify_host(s, "OK TUNER\n");
        } else {
            vip_notify_host(s, "ERR TUNER\n");
        }
    } else if (sscanf(line, "RAW %x %x %x %x", &a, &b, &c, &d) >= 2) {
        uint8_t pl[2] = { (uint8_t)c, (uint8_t)d };
        vip_enqueue_ipcl(s, (uint8_t)a, (uint8_t)b, pl, 2);
        vip_notify_host(s, "OK RAW\n");
    } else if (sscanf(line, "%31s", cmd) == 1 && !strcmp(cmd, "PING")) {
        vip_notify_host(s, "PONG rcd330-vip\n");
    } else {
        vip_notify_host(s, "ERR unknown command\n");
    }
}

static int vip_chr_can_receive(void *opaque)
{
    Rcd330VipState *s = RCD330_VIP(opaque);
    return sizeof(s->cmd_buf) - 1 - s->cmd_len;
}

static void vip_chr_receive(void *opaque, const uint8_t *buf, int size)
{
    Rcd330VipState *s = RCD330_VIP(opaque);
    for (int i = 0; i < size; i++) {
        char ch = (char)buf[i];
        if (ch == '\n' || ch == '\r') {
            if (s->cmd_len > 0) {
                s->cmd_buf[s->cmd_len] = '\0';
                vip_process_cmd(s, s->cmd_buf);
                s->cmd_len = 0;
            }
        } else if (s->cmd_len < (int)sizeof(s->cmd_buf) - 1) {
            s->cmd_buf[s->cmd_len++] = ch;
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
        if (s->vol_count > 0) st |= 4u;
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
    if (offset == 0x24) {
        if (s->vol_count > 0) {
            uint32_t ev = s->vol_q[s->vol_head];
            s->vol_head = (s->vol_head + 1) % 32;
            s->vol_count--;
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
            uint16_t flen = ((uint16_t)s->mmio_tx_buf[0] << 8) | s->mmio_tx_buf[1];
            if (flen >= 6 && flen <= s->mmio_tx_len) {
                vip_handle_host_frame(s, s->mmio_tx_buf + 2, flen - 4);
                vip_pulse_srq(s);
            }
        }
        s->mmio_tx_len = 0;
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

static void vip_realize(SSIPeripheral *dev, Error **errp)
{
    Rcd330VipState *s = RCD330_VIP(dev);

    qdev_init_gpio_out_named(DEVICE(dev), &s->srq_irq, "srq", 1);
    qdev_init_gpio_out_named(DEVICE(dev), &s->knob_a_irq, "knob-a", 1);
    qdev_init_gpio_out_named(DEVICE(dev), &s->knob_b_irq, "knob-b", 1);
    s->srq_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, vip_srq_timer_cb, s);
    s->knob_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, vip_knob_timer_cb, s);
    memory_region_init_io(&s->mmio, OBJECT(dev), &vip_mmio_ops, s,
                          "rcd330-vip-mmio", 0x1000);
    qemu_chr_fe_set_handlers(&s->chr, vip_chr_can_receive, vip_chr_receive,
                             NULL, NULL, s, NULL, true);
}

static void vip_reset_hold(Object *obj, ResetType type)
{
    Rcd330VipState *s = RCD330_VIP(obj);
    timer_del(s->srq_timer);
    timer_del(s->knob_timer);
    s->phase = SPI_PHASE_HDR;
    s->hdr_idx = 0;
    s->data_idx = 0;
    s->q_head = 0;
    s->q_tail = 0;
    s->q_count = 0;
    s->cmd_len = 0;
    s->ign_state = 2; /* CL_15 ignition on by default */
    s->rev_gear = 0;
    s->fuel_pct = 75;
    s->ext_temp_c = 21;
    s->vol_level = 10;
    s->muted = 0;
    s->pwr_off = 0;
    s->fm_freq = 9580;
    s->tuner_band = 0;
    pstrcpy(s->rds_ps, sizeof(s->rds_ps), "RCD 330 ");
    pstrcpy(s->rds_rt, sizeof(s->rds_rt),
            "RCD 330 Desay SV / Visteon Infotainment - 95.8 MHz");
    s->wd_handshakes_sent = 0;
    s->mmio_tx_len = 0;
    s->mmio_rx_len = 0;
    s->mmio_rx_pos = 0;
    s->key_head = 0;
    s->key_tail = 0;
    s->key_count = 0;
    s->vol_head = 0;
    s->vol_tail = 0;
    s->vol_count = 0;
    s->knob_a_level = false;
    s->srq_low = false;
    s->knob_pending_steps = 0;
}

static void vip_reset_exit(Object *obj, ResetType type)
{
    Rcd330VipState *s = RCD330_VIP(obj);
    /* Drive external GPIO lines in exit phase (after imx_gpio_reset clears psr in hold) */
    qemu_set_irq(s->knob_a_irq, 0);
    qemu_set_irq(s->knob_b_irq, 0);
    qemu_irq_raise(s->srq_irq);
}

static const Property vip_properties[] = {
    DEFINE_PROP_CHR("chardev", Rcd330VipState, chr),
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
