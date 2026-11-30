/*
 * Virtual ALPS C210 Bluetooth module Chardev on i.MX6 UART5 (/dev/ttymxc4)
 *
 * Implements the ALPS ASIP UART transport framing and application protocol
 * verified against retail 5624_vw opt/bt:
 *  - Header: hdr[0] start nibble (Host->ALPS 0xA0, ALPS->Host 0xD0; type bits
 *    0=data, 1=ACK, 2=NACK), 11-bit body length, CRC flag (bit 3), 3-bit seq
 *    (bits 6:4), ASIP reset flag (bit 7), 8-bit modular hdr[3] checksum.
 *  - Body: <HB (app_len LE, subhdr: 0x00=app, 0xF0=ASIP) + app_msg + trailing
 *    0x00 pad when app_len is even (0x57ea8 / 0x57fc4).
 *  - CRC-16: reflected polynomial 0x8408, init 0xFFFF, no final XOR (0x57ce4),
 *    appended little-endian.
 *  - App messages: <HH (opcode LE, param_len LE) + big-endian fields.
 *  - Complete BtConfigInitSM (0x28d80 / 0x2adb8), AA VR ECNR tracking
 *    (0x0331/0x0343/0x0388), HFP/AVRCP indications, and VIP BT ctl commands.
 *
 * This code is licensed under the GPL, version 2 or later.
 */

#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qemu/fifo8.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "chardev/char.h"
#include "hw/misc/rcd330_alps_bt.h"
#include "qom/object.h"
#include "system/reset.h"

#define ALPS_BT_OUTBUF_SZ 4096
/* C210 firmware boot time from BT_RST release to ASIP_INIT (assumed) */
#define ALPS_BT_BOOT_DELAY_MS 500
#define ALPS_BT_RXBUF_SZ  2048

/* Host -> ALPS start nibble 0xA0 (DAT_000b5dec); ALPS -> Host 0xD0 (DAT_000b5ded) */
#define ALPS_HOST_NIBBLE  0xA0
#define ALPS_DEV_DATA     0xD0
#define ALPS_DEV_ACK      0xD1
#define ALPS_DEV_NACK     0xD2

#define ALPS_CALL_IDLE     0
#define ALPS_CALL_INCOMING 1
#define ALPS_CALL_ACTIVE   2

struct Rcd330AlpsBtChardev {
    Chardev parent;

    Fifo8 outbuf;
    QEMUBH *tx_bh;
    QEMUTimer *boot_timer;  /* C210 boot after BT_RST release */
    /*
     * After ASIP_INIT the module holds further DATA frames until the host
     * ACKs it: opt/bt's UART parser (0x57320) returns on ASIP_INIT and drops
     * the rest of that read chunk, so a back-to-back 0x0401 would be lost.
     */
    Fifo8 held;
    bool hold_tx;
    uint32_t max_be_can_write;
    bool defer_tx;
    bool in_reset;          /* BT_RST (GPIO6_16 / gpio176) held low or booting */

    uint8_t rx_buf[ALPS_BT_RXBUF_SZ];
    size_t rx_len;

    uint8_t rx_seq;
    uint8_t tx_seq;
    bool asip_ext_hdr;

    /* Core module & audio DSP state */
    uint8_t local_addr[6];
    uint8_t ecnr_enabled;
    uint8_t audio_path;
    uint8_t codec_src;
    uint16_t support_service;
    char local_name[128];
    uint8_t discovery_mode;
    uint8_t pairing_mode;
    uint8_t connectable_mode;
    uint8_t max_inquiry_num;
    uint8_t auto_connect_mode;
    uint8_t char_filter;
    uint8_t eq_mode;
    uint8_t eq_bqf;
    uint8_t av_browsing;
    uint32_t cmd_count;

    /* Simulated remote device / HFP call / A2DP state */
    uint8_t connected;
    uint8_t dev_mac[6];
    char dev_name[128];
    uint8_t call_state;
    char call_number[64];
    char call_name[64];
    char a2dp_title[128];
    char a2dp_artist[128];
    char a2dp_album[128];
};
typedef struct Rcd330AlpsBtChardev Rcd330AlpsBtChardev;

DECLARE_INSTANCE_CHECKER(Rcd330AlpsBtChardev, RCD330_ALPS_BT_CHARDEV,
                         TYPE_CHARDEV_RCD330_ALPS_BT)

static uint16_t alps_crc16(const uint8_t *buf, size_t len)
{
    uint16_t crc = 0xffff;
    for (size_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (int b = 0; b < 8; b++) {
            if (crc & 1) {
                crc = (crc >> 1) ^ 0x8408;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

static void alps_release_held(Rcd330AlpsBtChardev *s);

static void alps_send_more(Rcd330AlpsBtChardev *s)
{
    Chardev *chr = CHARDEV(s);
    uint32_t avail = fifo8_num_used(&s->outbuf);

    while (avail > 0) {
        uint32_t can_write = (uint32_t)qemu_chr_be_can_write(chr);
        if (can_write == 0) {
            break;
        }
        if (can_write > s->max_be_can_write) {
            s->max_be_can_write = can_write;
        }
        /*
         * imx_serial flags URXD_OVRRUN on the 32nd byte in its 32-byte FIFO
         * (fifo32_num_used == FIFO_SIZE - 1). Keep 1 slot free when backend
         * has a multi-byte FIFO so multi-frame bursts drain without overrun.
         */
        uint32_t budget = can_write;
        if (s->max_be_can_write > 1) {
            if (budget <= 1) {
                break;
            }
            budget -= 1;
        }
        uint32_t want = MIN(avail, budget);
        uint32_t chunk_sz = 0;
        const uint8_t *ptr = fifo8_pop_bufptr(&s->outbuf, want, &chunk_sz);
        if (!ptr || chunk_sz == 0) {
            break;
        }
        qemu_chr_be_write(chr, ptr, (int)chunk_sz);
        avail -= chunk_sz;
    }
    if (!s->hold_tx && !fifo8_is_empty(&s->held) &&
        fifo8_num_free(&s->outbuf) > 0) {
        qemu_bh_schedule(s->tx_bh);
    }
}

static void alps_bt_tx_bh_cb(void *opaque)
{
    Rcd330AlpsBtChardev *s = RCD330_ALPS_BT_CHARDEV(opaque);
    if (!s->hold_tx && !fifo8_is_empty(&s->held)) {
        alps_release_held(s);
        return;
    }
    alps_send_more(s);
}

static bool alps_queue_raw_frame(Rcd330AlpsBtChardev *s, uint8_t hdr0,
                                 uint8_t seq, const uint8_t *body,
                                 uint16_t len11, bool asip_reset)
{
    uint8_t frame[4 + 1040 + 2];
    if (len11 > 1040) {
        return false;
    }
    frame[0] = hdr0;
    frame[1] = (uint8_t)(len11 & 0xff);
    frame[2] = (uint8_t)(((len11 >> 8) & 0x07) | 0x08 |
                         ((seq & 0x07) << 4) |
                         (asip_reset ? 0x80 : 0x00));
    frame[3] = (uint8_t)((frame[0] + frame[1] + frame[2]) & 0xff);
    if (len11 > 0 && body) {
        memcpy(&frame[4], body, len11);
    }
    uint16_t crc = alps_crc16(frame, 4 + len11);
    frame[4 + len11] = (uint8_t)(crc & 0xff);
    frame[5 + len11] = (uint8_t)((crc >> 8) & 0xff);

    uint32_t total = (uint32_t)(6 + len11);
    if (s->hold_tx && hdr0 == ALPS_DEV_DATA) {
        if (fifo8_num_free(&s->held) < total) {
            return false;
        }
        fifo8_push_all(&s->held, frame, total);
        return true;
    }
    if (fifo8_num_free(&s->outbuf) < total) {
        return false;
    }
    fifo8_push_all(&s->outbuf, frame, total);
    if (asip_reset && hdr0 == ALPS_DEV_DATA) {
        s->hold_tx = true;
    }
    if (!s->defer_tx) {
        alps_send_more(s);
    }
    return true;
}

static void alps_release_held(Rcd330AlpsBtChardev *s)
{
    s->hold_tx = false;
    while (!fifo8_is_empty(&s->held) && fifo8_num_free(&s->outbuf) > 0) {
        uint32_t n = 0;
        const uint8_t *p = fifo8_pop_bufptr(&s->held,
                                            MIN(fifo8_num_used(&s->held),
                                                fifo8_num_free(&s->outbuf)),
                                            &n);
        if (!p || n == 0) {
            break;
        }
        fifo8_push_all(&s->outbuf, p, n);
    }
    alps_send_more(s);
}

static void alps_queue_ack(Rcd330AlpsBtChardev *s, uint8_t seq)
{
    alps_queue_raw_frame(s, ALPS_DEV_ACK, seq & 0x07, NULL, 0, false);
}

static void alps_queue_nack(Rcd330AlpsBtChardev *s, uint8_t seq)
{
    alps_queue_raw_frame(s, ALPS_DEV_NACK, seq & 0x07, NULL, 0, false);
}

static void alps_queue_sub_msg(Rcd330AlpsBtChardev *s, uint8_t subhdr,
                               const uint8_t *app_msg, uint16_t app_len)
{
    uint8_t body[1040];
    uint16_t pad = ((app_len & 1) == 0) ? 1 : 0;
    uint16_t len11 = (uint16_t)(3 + app_len + pad);
    if (len11 > sizeof(body)) {
        return;
    }
    body[0] = (uint8_t)(app_len & 0xff);
    body[1] = (uint8_t)((app_len >> 8) & 0xff);
    body[2] = subhdr;
    if (app_len > 0 && app_msg) {
        memcpy(&body[3], app_msg, app_len);
    }
    if (pad) {
        body[3 + app_len] = 0x00;
    }
    uint8_t seq = s->tx_seq & 0x07;
    if (alps_queue_raw_frame(s, ALPS_DEV_DATA, seq, body, len11, false)) {
        s->tx_seq = (uint8_t)((seq + 1) & 0x07);
    }
}

static void alps_queue_app_msg(Rcd330AlpsBtChardev *s, uint16_t opcode,
                               const uint8_t *params, uint16_t plen)
{
    uint8_t msg[1036];
    if (4 + plen > sizeof(msg)) {
        return;
    }
    msg[0] = (uint8_t)(opcode & 0xff);
    msg[1] = (uint8_t)((opcode >> 8) & 0xff);
    msg[2] = (uint8_t)(plen & 0xff);
    msg[3] = (uint8_t)((plen >> 8) & 0xff);
    if (plen > 0 && params) {
        memcpy(&msg[4], params, plen);
    }
    alps_queue_sub_msg(s, 0x00, msg, (uint16_t)(4 + plen));
}

/* Status notification IND 0x0110: (1 inst, 2 BE statusID, 2 BE len, data) */
static void alps_queue_status_ind(Rcd330AlpsBtChardev *s, uint16_t status_id,
                                  const uint8_t *data, uint16_t dlen)
{
    uint8_t pl[5 + 512];
    if (dlen > 512) {
        dlen = 512;
    }
    pl[0] = 0x00;
    pl[1] = (uint8_t)((status_id >> 8) & 0xff);
    pl[2] = (uint8_t)(status_id & 0xff);
    pl[3] = (uint8_t)((dlen >> 8) & 0xff);
    pl[4] = (uint8_t)(dlen & 0xff);
    if (dlen > 0 && data) {
        memcpy(&pl[5], data, dlen);
    }
    alps_queue_app_msg(s, 0x0110, pl, (uint16_t)(5 + dlen));
}

/* Status notification IND 0x0110 with 2-byte UTF-8 charset prefix (0x2050..0x2055) */
static void alps_queue_av_text_ind(Rcd330AlpsBtChardev *s, uint16_t status_id,
                                   const char *text)
{
    uint8_t buf[2 + 250];
    size_t tlen = text ? strlen(text) : 0;
    if (tlen > 250) {
        tlen = 250;
    }
    /* Charset MIBenum UTF-8 (0x006A); opt/bt 0x1d234 slices at offset +2 */
    buf[0] = 0x00;
    buf[1] = 0x6a;
    if (tlen > 0) {
        memcpy(&buf[2], text, tlen);
    }
    alps_queue_status_ind(s, status_id, buf, (uint16_t)(2 + tlen));
}

static void alps_queue_startup(Rcd330AlpsBtChardev *s)
{
    /*
     * Queue ASIP_INIT reset frame (seq=0) + BT_APPL_APP_INIT_IND 0x0401 (seq=1)
     * reporting C210 firmware version (0xC210 BE) and full profile mask (0x193F).
     */
    alps_queue_raw_frame(s, ALPS_DEV_DATA, 0, NULL, 0, true);
    s->tx_seq = 1;

    uint8_t init_ind[13] = {
        0x00,                   /* status = 0 */
        0x00, 0x00,             /* code = 0 */
        0xC2, 0x10,             /* version = 0xC210 BE ("C210") */
        s->local_addr[0], s->local_addr[1], s->local_addr[2],
        s->local_addr[3], s->local_addr[4], s->local_addr[5],
        0x19, 0x3F,             /* function = HFP|AVP|PBAP|MAP|SPP */
    };
    alps_queue_app_msg(s, 0x0401, init_ind, sizeof(init_ind));
}

static uint16_t read_be16(const uint8_t *p)
{
    return ((uint16_t)p[0] << 8) | p[1];
}

static void alps_handle_app_cmd(Rcd330AlpsBtChardev *s, uint16_t opcode,
                                const uint8_t *params, uint16_t plen)
{
    uint8_t ok1[1] = { 0x00 };
    s->cmd_count++;

    switch (opcode) {
    case 0x0100: /* Get status */
        if (plen >= 3) {
            uint8_t inst = params[0];
            uint16_t sid = read_be16(params + 1);
            uint8_t resp[136] = { inst, 0x00, params[1], params[2], 0x00, 0x01, 0x00 };
            uint16_t dlen = 1;
            if (sid == 0x0302) {
                size_t nlen = strlen(s->local_name);
                if (nlen > sizeof(resp) - 6) {
                    nlen = sizeof(resp) - 6;
                }
                dlen = (uint16_t)nlen;
                resp[4] = (uint8_t)((dlen >> 8) & 0xff);
                resp[5] = (uint8_t)(dlen & 0xff);
                if (dlen > 0) {
                    memcpy(&resp[6], s->local_name, dlen);
                }
            } else if (sid == 0x0304) {
                dlen = 2;
                resp[4] = 0x00;
                resp[5] = 0x02;
                resp[6] = (uint8_t)((s->support_service >> 8) & 0xff);
                resp[7] = (uint8_t)(s->support_service & 0xff);
            } else if (sid == 0x0305) {
                resp[6] = (uint8_t)(s->discovery_mode |
                                    (s->pairing_mode << 1) |
                                    (s->connectable_mode << 2));
            }
            alps_queue_app_msg(s, 0x0100, resp, (uint16_t)(6 + dlen));
        } else {
            alps_queue_app_msg(s, 0x0100, ok1, sizeof(ok1));
        }
        break;

    case 0x0200: /* Set configuration (inst, BE cfg_id, BE data_len, data) */
        if (plen >= 5) {
            uint8_t inst = params[0];
            uint16_t cfg_id = read_be16(params + 1);
            uint16_t clen = read_be16(params + 3);
            const uint8_t *cdata = (5 + clen <= plen) ? &params[5] : NULL;
            if (cdata && clen >= 1) {
                if (cfg_id == 0x0306) {
                    s->max_inquiry_num = cdata[0];
                } else if (cfg_id == 0x0308) {
                    s->auto_connect_mode = cdata[0];
                } else if (cfg_id == 0x5007) {
                    s->char_filter = cdata[0];
                }
            }
            uint8_t cfm[4] = { inst, 0x00, params[1], params[2] };
            alps_queue_app_msg(s, 0x0200, cfm, sizeof(cfm));
        } else {
            uint8_t cfm[4] = { 0x00, 0x00, 0x00, 0x00 };
            alps_queue_app_msg(s, 0x0200, cfm, sizeof(cfm));
        }
        break;

    case 0x0201: /* Get configuration */
        if (plen >= 3) {
            uint16_t cfg_id = read_be16(params + 1);
            uint8_t resp[16] = { params[0], 0x00, params[1], params[2], 0x00, 0x02, 0xC2, 0x10 };
            uint16_t dlen = 1;
            if (cfg_id == 0x0301 || cfg_id == 0x0309) {
                resp[4] = 0x00;
                resp[5] = 0x02;
                dlen = 2;
            } else {
                resp[4] = 0x00;
                resp[5] = 0x01;
                resp[6] = 0x00;
                dlen = 1;
            }
            alps_queue_app_msg(s, 0x0201, resp, (uint16_t)(6 + dlen));
        } else {
            alps_queue_app_msg(s, 0x0201, ok1, sizeof(ok1));
        }
        break;

    case 0x030B: /* Set local name (2B BE len + name) */
        {
            uint16_t nlen = 0;
            if (plen >= 2) {
                nlen = read_be16(params);
                if (2 + nlen > plen) {
                    nlen = (uint16_t)(plen - 2);
                }
                if (nlen >= sizeof(s->local_name)) {
                    nlen = sizeof(s->local_name) - 1;
                }
                if (nlen > 0) {
                    memcpy(s->local_name, params + 2, nlen);
                }
            }
            s->local_name[nlen] = '\0';
            alps_queue_app_msg(s, 0x030B, ok1, sizeof(ok1));
            alps_queue_status_ind(s, 0x0302, (const uint8_t *)s->local_name, nlen);
        }
        break;

    case 0x030C: /* Set device mode (discovery, pairing, connectable) */
        if (plen >= 3) {
            s->discovery_mode = params[0] ? 1 : 0;
            s->pairing_mode = params[1] ? 1 : 0;
            s->connectable_mode = params[2] ? 1 : 0;
        }
        alps_queue_app_msg(s, 0x030C, ok1, sizeof(ok1));
        {
            uint8_t mode = (uint8_t)(s->discovery_mode |
                                     (s->pairing_mode << 1) |
                                     (s->connectable_mode << 2));
            alps_queue_status_ind(s, 0x0305, &mode, 1);
        }
        break;

    case 0x030F: /* Set support service (1 inst, 2 BE service) */
        {
            uint8_t inst = (plen >= 1) ? params[0] : 0;
            if (plen >= 3) {
                s->support_service = read_be16(params + 1);
            }
            uint8_t svc_be[2] = {
                (uint8_t)((s->support_service >> 8) & 0xff),
                (uint8_t)(s->support_service & 0xff),
            };
            uint8_t cfm[4] = { inst, 0x00, svc_be[0], svc_be[1] };
            alps_queue_app_msg(s, 0x030F, cfm, sizeof(cfm));
            alps_queue_status_ind(s, 0x0304, svc_be, sizeof(svc_be));
        }
        break;

    case 0x0331: /* Voice / ECNR mode (1 mode) */
        if (plen >= 1) {
            s->ecnr_enabled = params[0] ? 1 : 0;
        }
        alps_queue_app_msg(s, 0x0331, ok1, sizeof(ok1));
        break;

    case 0x0343: /* Set audio path (1 mode) */
        if (plen >= 1) {
            s->audio_path = params[0];
        }
        alps_queue_app_msg(s, 0x0343, ok1, sizeof(ok1));
        break;

    case 0x0388: /* Set codec src (1 mode) */
        if (plen >= 1) {
            s->codec_src = params[0];
        }
        alps_queue_app_msg(s, 0x0388, ok1, sizeof(ok1));
        break;

    case 0x0351: /* EQ set mode */
        if (plen >= 1) {
            s->eq_mode = params[0];
        }
        alps_queue_app_msg(s, 0x0351, ok1, sizeof(ok1));
        break;

    case 0x0352: /* EQ set param */
        if (plen >= 3) {
            s->eq_bqf = params[2];
        }
        alps_queue_app_msg(s, 0x0352, ok1, sizeof(ok1));
        break;

    case 0x0333: /* Vocle get param: (1 status, 1 index, 11,8 parameter) */
        {
            uint8_t idx = (plen >= 1) ? params[0] : 0;
            uint8_t resp[5] = { 0x00, idx, 0x00, 0x01, 0x00 };
            alps_queue_app_msg(s, 0x0333, resp, sizeof(resp));
        }
        break;

    case 0x0363: /* Advanced power mode control -> CFM + 0x0433 completion IND */
        alps_queue_app_msg(s, 0x0363, ok1, sizeof(ok1));
        {
            uint8_t sniff = (plen >= 1 && params[0] != 0) ? 1 : 0;
            uint8_t pwr_ind[3] = { 0x00, sniff, 0x00 };
            alps_queue_app_msg(s, 0x0433, pwr_ind, sizeof(pwr_ind));
        }
        break;

    case 0x2012: /* AVRCP set browsing channel */
        if (plen >= 1) {
            s->av_browsing = params[0];
        }
        alps_queue_app_msg(s, 0x2012, ok1, sizeof(ok1));
        break;

    case 0x0304:
    case 0x0305:
    case 0x0306:
    case 0x0307:
    case 0x0308:
    case 0x0309:
    case 0x030A:
    case 0x030D:
    case 0x030E:
    case 0x0311:
    case 0x0314:
    case 0x0332:
    case 0x0334:
    case 0x0337:
    case 0x0344:
    case 0x0345:
    case 0x0348:
    case 0x0360:
    case 0x0361:
    case 0x0362:
    case 0x0387:
    case 0x0202:
        alps_queue_app_msg(s, opcode, ok1, sizeof(ok1));
        break;

    case 0x0349: /* Mic gain get -> (1 status, 1 mic_gain) */
        {
            uint8_t resp[2] = { 0x00, 0x08 };
            alps_queue_app_msg(s, 0x0349, resp, sizeof(resp));
        }
        break;

    case 0x0336: /* RSSI -> (1 status, 1 rssi) */
        {
            uint8_t resp[2] = { 0x00, 0xc4 };
            alps_queue_app_msg(s, 0x0336, resp, sizeof(resp));
        }
        break;

    case 0x0402:
    case 0x0403:
    case 0x040B:
    case 0x040F:
    case 0x0412:
    case 0x0413:
        /* Host responses to ALPS pairing/auth INDs require no CFM */
        break;

    default:
        if (opcode >= 0x1001 && opcode <= 0x1043) {
            uint8_t inst = (plen >= 1) ? params[0] : 0;
            if (opcode == 0x1004) {
                s->call_state = ALPS_CALL_ACTIVE;
            } else if (opcode == 0x1005 || opcode == 0x1006) {
                s->call_state = ALPS_CALL_IDLE;
            }
            if (opcode == 0x100B || opcode == 0x1041 || opcode == 0x1042 || opcode == 0x1043) {
                uint8_t resp[5] = { inst, 0x00, 0x00, 0x00, 0x00 };
                alps_queue_app_msg(s, opcode, resp, sizeof(resp));
            } else {
                uint8_t resp[3] = { inst, 0x00, 0x00 };
                alps_queue_app_msg(s, opcode, resp, sizeof(resp));
            }
        } else if (opcode >= 0x2001 && opcode <= 0x2011) {
            if (opcode == 0x2008 || opcode == 0x200A || opcode == 0x200C) {
                uint8_t resp[5] = { 0x00, 0x00, 0x00, 0x00, 0x00 };
                alps_queue_app_msg(s, opcode, resp, sizeof(resp));
            } else {
                alps_queue_app_msg(s, opcode, ok1, sizeof(ok1));
            }
        } else if ((opcode >= 0x3001 && opcode <= 0x300B) ||
                   (opcode >= 0x5001 && opcode <= 0x5008) ||
                   opcode == 0x6200 || opcode == 0x6205 ||
                   (opcode >= 0x8001 && opcode <= 0x8012)) {
            if (opcode == 0x5002) {
                uint8_t resp[8] = { 0 };
                alps_queue_app_msg(s, opcode, resp, sizeof(resp));
            } else {
                alps_queue_app_msg(s, opcode, ok1, sizeof(ok1));
            }
        } else {
            alps_queue_app_msg(s, opcode, ok1, sizeof(ok1));
        }
        break;
    }
}

static void alps_handle_asip_ctrl(Rcd330AlpsBtChardev *s, const uint8_t *app_msg,
                                  uint16_t app_len)
{
    if (app_len < 1) {
        return;
    }
    uint8_t cmd = app_msg[0];
    if (cmd == 0x00) {
        uint8_t resp[3] = { 0x80, 0x00, 0x04 };
        alps_queue_sub_msg(s, 0xf0, resp, sizeof(resp));
    } else if (cmd == 0x01) {
        uint8_t resp[5] = { 0x81, 0x01, 0x00, 0x00, 0x00 };
        alps_queue_sub_msg(s, 0xf0, resp, sizeof(resp));
    } else if (cmd == 0x02) {
        uint8_t resp[64];
        uint16_t rlen = MIN(app_len, (uint16_t)sizeof(resp));
        memcpy(resp, app_msg, rlen);
        resp[0] = 0x82;
        s->asip_ext_hdr = true;
        alps_queue_sub_msg(s, 0xf0, resp, rlen);
    }
}

static void alps_handle_rx_frame(Rcd330AlpsBtChardev *s, const uint8_t *frame,
                                 size_t total)
{
    uint8_t hdr0 = frame[0];
    uint16_t len11 = (uint16_t)(frame[1] | ((frame[2] & 0x07) << 8));
    bool has_crc = (frame[2] & 0x08) != 0;
    uint8_t seq = (frame[2] >> 4) & 0x07;
    bool asip_reset = (frame[2] & 0x80) != 0;

    uint8_t expected_csum = (uint8_t)((frame[0] + frame[1] + frame[2]) & 0xff);
    if (frame[3] != expected_csum || !has_crc || alps_crc16(frame, total) != 0) {
        alps_queue_nack(s, s->rx_seq);
        return;
    }

    if (asip_reset && len11 == 0) {
        s->rx_seq = 0;
        s->tx_seq = 0;
        fifo8_reset(&s->outbuf);
        fifo8_reset(&s->held);
        s->hold_tx = false;
        alps_queue_startup(s);
        return;
    }

    if (hdr0 & 0x01) {
        /* Host ACK frame: the ACK of ASIP_INIT (seq 0) lets 0x0401 go out */
        if (s->hold_tx && seq == 0) {
            alps_release_held(s);
        }
        return;
    }
    if (hdr0 & 0x02) {
        /* Host NACK frame */
        return;
    }

    /* Duplicate retransmission of previous seq -> re-ACK only */
    if (seq == ((s->rx_seq + 7) & 0x07)) {
        alps_queue_ack(s, seq);
        return;
    }

    if (seq != s->rx_seq) {
        return;
    }
    s->rx_seq = (uint8_t)((seq + 1) & 0x07);
    alps_queue_ack(s, seq);

    if (len11 < 4) {
        return;
    }
    uint16_t app_len = (uint16_t)(frame[4] | ((uint16_t)frame[5] << 8));
    uint8_t subhdr = frame[6];
    if ((size_t)(3 + app_len) > len11) {
        return;
    }
    const uint8_t *app_msg = &frame[7];
    if (subhdr == 0xf0) {
        alps_handle_asip_ctrl(s, app_msg, app_len);
    } else if (subhdr == 0x00 && app_len >= 4) {
        uint16_t opcode = (uint16_t)(app_msg[0] | ((uint16_t)app_msg[1] << 8));
        uint16_t plen = (uint16_t)(app_msg[2] | ((uint16_t)app_msg[3] << 8));
        if (4 + plen <= app_len) {
            alps_handle_app_cmd(s, opcode, app_msg + 4, plen);
        }
    }
}

static void alps_consume_rx_stream(Rcd330AlpsBtChardev *s)
{
    while (s->rx_len > 0) {
        if ((s->rx_buf[0] & 0xf0) != ALPS_HOST_NIBBLE) {
            memmove(s->rx_buf, s->rx_buf + 1, s->rx_len - 1);
            s->rx_len--;
            continue;
        }
        if (s->rx_len < 4) {
            break;
        }
        uint16_t len11 = (uint16_t)(s->rx_buf[1] | ((s->rx_buf[2] & 0x07) << 8));
        bool has_crc = (s->rx_buf[2] & 0x08) != 0;
        size_t total = 4 + (size_t)len11 + (has_crc ? 2 : 0);
        if (len11 > 1040 || total > sizeof(s->rx_buf)) {
            memmove(s->rx_buf, s->rx_buf + 1, s->rx_len - 1);
            s->rx_len--;
            continue;
        }
        if (s->rx_len < total) {
            break;
        }
        alps_handle_rx_frame(s, s->rx_buf, total);
        if (s->rx_len > total) {
            memmove(s->rx_buf, s->rx_buf + total, s->rx_len - total);
            s->rx_len -= total;
        } else {
            s->rx_len = 0;
        }
    }
}

static int alps_bt_chr_write(Chardev *chr, const uint8_t *buf, int len)
{
    Rcd330AlpsBtChardev *s = RCD330_ALPS_BT_CHARDEV(chr);
    int off = 0;
    if (s->in_reset) {
        /* A C210 held in reset does not listen on its UART */
        return len;
    }

    while (off < len) {
        size_t space = sizeof(s->rx_buf) - s->rx_len;
        if (space == 0) {
            s->rx_len = 0;
            space = sizeof(s->rx_buf);
        }
        size_t chunk = MIN((size_t)(len - off), space);
        memcpy(s->rx_buf + s->rx_len, buf + off, chunk);
        s->rx_len += chunk;
        off += (int)chunk;
        alps_consume_rx_stream(s);
    }
    return len;
}

static void alps_bt_chr_accept_input(Chardev *chr)
{
    Rcd330AlpsBtChardev *s = RCD330_ALPS_BT_CHARDEV(chr);
    alps_send_more(s);
    /*
     * imx_serial_write(UCR2 |= UCR2_RXEN) calls accept_input() before updating
     * s->ucr2, so qemu_chr_be_can_write() transiently returns 0 here. Schedule
     * one BH pass to drain immediately after imx_serial_write() returns without
     * busy-looping while UCR2_RXEN is disabled.
     */
    if (!fifo8_is_empty(&s->outbuf) && qemu_chr_be_can_write(chr) == 0 &&
        s->tx_bh) {
        qemu_bh_schedule(s->tx_bh);
    }
}

static bool parse_mac_str(const char *str, uint8_t out[6])
{
    if (!str || !*str) {
        return false;
    }
    int count = 0;
    const char *p = str;
    while (*p && count < 6) {
        if (*p == ':' || *p == '-') {
            p++;
            continue;
        }
        int hi = g_ascii_xdigit_value(p[0]);
        int lo = p[1] ? g_ascii_xdigit_value(p[1]) : -1;
        if (hi < 0 || lo < 0) {
            return false;
        }
        out[count++] = (uint8_t)((hi << 4) | lo);
        p += 2;
    }
    while (*p == ' ' || *p == '\t') {
        p++;
    }
    return count == 6 && *p == '\0';
}

static const char *call_state_str(uint8_t st)
{
    switch (st) {
    case ALPS_CALL_INCOMING:
        return "INCOMING";
    case ALPS_CALL_ACTIVE:
        return "ACTIVE";
    default:
        return "IDLE";
    }
}

void rcd330_alps_bt_process_ctl(Chardev *chr, const char *line, GString *reply)
{
    Rcd330AlpsBtChardev *s = RCD330_ALPS_BT_CHARDEV(chr);

    if (!strcmp(line, "BT STATUS")) {
        g_string_append_printf(
            reply,
            "ECNR=%u PATH=%u CODEC=%u CONNECTED=%u CALL=%s\n",
            s->ecnr_enabled ? 1 : 0,
            s->audio_path,
            s->codec_src,
            s->connected ? 1 : 0,
            call_state_str(s->call_state));
        return;
    }

    if (!strcmp(line, "BT INFO")) {
        g_string_append_printf(
            reply,
            "ECNR=%u PATH=%u CODEC=%u CONNECTED=%u CALL=%s CMD_COUNT=%u RX_SEQ=%u TX_SEQ=%u LOCAL_NAME=%s\n",
            s->ecnr_enabled ? 1 : 0,
            s->audio_path,
            s->codec_src,
            s->connected ? 1 : 0,
            call_state_str(s->call_state),
            s->cmd_count,
            s->rx_seq,
            s->tx_seq,
            s->local_name);
        return;
    }

    if (!strncmp(line, "BT CONNECT ", 11)) {
        g_autofree char *arg = g_strstrip(g_strdup(line + 11));
        char *last_ws = strrchr(arg, ' ');
        char *tab_ws = strrchr(arg, '\t');
        if (tab_ws && (!last_ws || tab_ws > last_ws)) {
            last_ws = tab_ws;
        }
        uint8_t mac[6];
        if (!last_ws || !parse_mac_str(last_ws + 1, mac)) {
            g_string_append(reply, "ERR BT CONNECT\n");
            return;
        }
        *last_ws = '\0';
        g_strstrip(arg);
        size_t nlen = strlen(arg);
        if (nlen >= 2 && arg[0] == '"' && arg[nlen - 1] == '"') {
            arg[nlen - 1] = '\0';
            memmove(arg, arg + 1, nlen - 1);
        }
        if (!arg[0]) {
            g_string_append(reply, "ERR BT CONNECT\n");
            return;
        }
        s->connected = 1;
        memcpy(s->dev_mac, mac, 6);
        pstrcpy(s->dev_name, sizeof(s->dev_name), arg);

        /* 0x0417: BT_APPL_CONNECTION_STATUS_IND (1 status, 6 addr, 1 con_status) */
        uint8_t cstat[8] = {
            0x00,
            mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
            0x01,
        };
        alps_queue_app_msg(s, 0x0417, cstat, sizeof(cstat));

        /* 0x0407: BT_APPL_DEVICE_CONNECT_IND (1 inst, 1 status, 6 addr, 10,7 name, 2 func) */
        size_t slen = strlen(s->dev_name);
        if (slen > 120) {
            slen = 120;
        }
        uint8_t cind[11 + 120];
        cind[0] = 0x00;
        cind[1] = 0x00;
        memcpy(&cind[2], mac, 6);
        cind[8] = (uint8_t)slen;
        memcpy(&cind[9], s->dev_name, slen);
        cind[9 + slen] = 0x00;
        cind[10 + slen] = 0x0A; /* HFP (0x02) + A2DP/AVRCP (0x08) */
        alps_queue_app_msg(s, 0x0407, cind, (uint16_t)(11 + slen));

        uint8_t one = 1;
        alps_queue_status_ind(s, 0x2030, &one, 1);
        alps_queue_status_ind(s, 0x2031, &one, 1);

        g_string_append(reply, "OK BT CONNECT\n");
        return;
    }

    if (!strcmp(line, "BT DISCONNECT")) {
        uint8_t mac[6];
        memcpy(mac, s->dev_mac, 6);
        s->connected = 0;
        s->call_state = ALPS_CALL_IDLE;
        s->call_number[0] = '\0';
        s->call_name[0] = '\0';

        /* 0x0409: BT_APPL_DEVICE_DISCONNECT_IND (1 inst, 1 status, 6 addr, 1 reason, 2 func) */
        uint8_t dind[11] = {
            0x00, 0x00,
            mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
            0x13,       /* remote user terminated connection */
            0x00, 0x0A,
        };
        alps_queue_app_msg(s, 0x0409, dind, sizeof(dind));

        uint8_t cstat[8] = {
            0x00,
            mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
            0x00,
        };
        alps_queue_app_msg(s, 0x0417, cstat, sizeof(cstat));

        g_string_append(reply, "OK BT DISCONNECT\n");
        return;
    }

    if (!strncmp(line, "BT CALL INCOMING ", 17)) {
        g_autofree char *arg = g_strstrip(g_strdup(line + 17));
        if (!arg[0]) {
            g_string_append(reply, "ERR BT CALL\n");
            return;
        }
        const char *num = arg;
        const char *cname = "";
        char *sp = strpbrk(arg, " \t");
        if (sp) {
            *sp = '\0';
            sp++;
            while (*sp == ' ' || *sp == '\t') {
                sp++;
            }
            cname = sp;
        }
        pstrcpy(s->call_number, sizeof(s->call_number), num);
        pstrcpy(s->call_name, sizeof(s->call_name), cname);
        s->call_state = ALPS_CALL_INCOMING;

        uint8_t one = 1;
        uint8_t incoming = 5;
        alps_queue_status_ind(s, 0x1007, &one, 1); /* total calls = 1 */
        alps_queue_status_ind(s, 0x1117, &one, 1); /* call 1 handle = 1 */
        alps_queue_status_ind(s, 0x1111, &one, 1); /* call 1 dir = incoming */
        alps_queue_status_ind(s, 0x1114,
                              (const uint8_t *)s->call_number,
                              (uint16_t)strlen(s->call_number));
        if (s->call_name[0]) {
            alps_queue_status_ind(s, 0x1116,
                                  (const uint8_t *)s->call_name,
                                  (uint16_t)strlen(s->call_name));
        }
        alps_queue_status_ind(s, 0x1112, &incoming, 1); /* call 1 state = 5 */

        g_string_append(reply, "OK BT CALL\n");
        return;
    }

    if (!strcmp(line, "BT CALL ANSWER")) {
        s->call_state = ALPS_CALL_ACTIVE;
        uint8_t one = 1;
        alps_queue_status_ind(s, 0x1112, &one, 1); /* call 1 state = active */
        alps_queue_status_ind(s, 0x1006, &one, 1); /* HFP audio path = HF */
        g_string_append(reply, "OK BT CALL\n");
        return;
    }

    if (!strcmp(line, "BT CALL HANGUP")) {
        s->call_state = ALPS_CALL_IDLE;
        s->call_number[0] = '\0';
        s->call_name[0] = '\0';
        uint8_t zero = 0;
        alps_queue_status_ind(s, 0x1112, &zero, 1); /* call 1 state = idle */
        alps_queue_status_ind(s, 0x1007, &zero, 1); /* total calls = 0 */
        alps_queue_status_ind(s, 0x100a, &zero, 1); /* all calls idle */
        g_string_append(reply, "OK BT CALL\n");
        return;
    }

    if (!strncmp(line, "BT A2DP ", 8)) {
        const char *payload = line + 8;
        const char *sep1 = strchr(payload, '|');
        if (!sep1) {
            pstrcpy(s->a2dp_title, sizeof(s->a2dp_title), payload);
            s->a2dp_artist[0] = '\0';
            s->a2dp_album[0] = '\0';
        } else {
            size_t tlen = MIN((size_t)(sep1 - payload), sizeof(s->a2dp_title) - 1);
            memcpy(s->a2dp_title, payload, tlen);
            s->a2dp_title[tlen] = '\0';
            const char *sep2 = strchr(sep1 + 1, '|');
            if (!sep2) {
                pstrcpy(s->a2dp_artist, sizeof(s->a2dp_artist), sep1 + 1);
                s->a2dp_album[0] = '\0';
            } else {
                size_t alen = MIN((size_t)(sep2 - (sep1 + 1)),
                                  sizeof(s->a2dp_artist) - 1);
                memcpy(s->a2dp_artist, sep1 + 1, alen);
                s->a2dp_artist[alen] = '\0';
                pstrcpy(s->a2dp_album, sizeof(s->a2dp_album), sep2 + 1);
            }
        }
        uint8_t one = 1;
        alps_queue_status_ind(s, 0x2032, &one, 1);
        alps_queue_status_ind(s, 0x2001, &one, 1);
        alps_queue_av_text_ind(s, 0x2050, s->a2dp_title);
        alps_queue_av_text_ind(s, 0x2051, s->a2dp_artist);
        alps_queue_av_text_ind(s, 0x2052, s->a2dp_album);
        alps_queue_av_text_ind(s, 0x2054, "1");
        g_string_append(reply, "OK BT A2DP\n");
        return;
    }

    g_string_append(reply, "ERR BT unknown command\n");
}

static void alps_bt_reset(void *opaque)
{
    Rcd330AlpsBtChardev *s = RCD330_ALPS_BT_CHARDEV(opaque);
    static const uint8_t default_addr[6] = { 0x00, 0x1A, 0x7D, 0x33, 0x05, 0x62 };

    if (s->tx_bh) {
        qemu_bh_cancel(s->tx_bh);
    }
    fifo8_reset(&s->outbuf);
    fifo8_reset(&s->held);
    s->hold_tx = false;
    s->max_be_can_write = 0;
    s->rx_len = 0;
    s->rx_seq = 0;
    s->tx_seq = 0;
    s->asip_ext_hdr = false;

    memcpy(s->local_addr, default_addr, sizeof(default_addr));
    s->ecnr_enabled = 1;
    s->audio_path = 0;
    s->codec_src = 0;
    s->support_service = 0;
    s->local_name[0] = '\0';
    s->discovery_mode = 0;
    s->pairing_mode = 0;
    s->connectable_mode = 0;
    s->max_inquiry_num = 0x1e;
    s->auto_connect_mode = 0;
    s->char_filter = 1;
    s->eq_mode = 0;
    s->eq_bqf = 0;
    s->av_browsing = 0;
    s->cmd_count = 0;

    s->connected = 0;
    memset(s->dev_mac, 0, sizeof(s->dev_mac));
    s->dev_name[0] = '\0';
    s->call_state = ALPS_CALL_IDLE;
    s->call_number[0] = '\0';
    s->call_name[0] = '\0';
    s->a2dp_title[0] = '\0';
    s->a2dp_artist[0] = '\0';
    s->a2dp_album[0] = '\0';

    s->in_reset = false;
    if (s->boot_timer) {
        timer_del(s->boot_timer);
    }
    s->defer_tx = true;
    alps_queue_startup(s);
    s->defer_tx = false;
    if (s->tx_bh) {
        qemu_bh_schedule(s->tx_bh);
    }
}

static void alps_bt_boot_done(void *opaque)
{
    alps_bt_reset(opaque);
}

/*
 * opt/bt bt_hw_init (0x51a38) pulses the C210 reset line, GPIO 176
 * (hal_gpio_write 1 = low, 200 us, 2 = high); the guest hal shim mirrors it
 * to rcd330-vip MMIO +0x28. While the line is low the module is silent;
 * releasing it reboots the module, which then emits ASIP_INIT +
 * BT_APPL_APP_INIT_IND (0x0401) that BtConfigInitSM waits for.
 */
void rcd330_alps_bt_set_reset(Chardev *chr, bool asserted)
{
    Rcd330AlpsBtChardev *s = RCD330_ALPS_BT_CHARDEV(chr);

    if (asserted) {
        if (s->tx_bh) {
            qemu_bh_cancel(s->tx_bh);
        }
        timer_del(s->boot_timer);
        fifo8_reset(&s->outbuf);
        fifo8_reset(&s->held);
        s->hold_tx = false;
        s->rx_len = 0;
        s->in_reset = true;
    } else if (s->in_reset && !timer_pending(s->boot_timer)) {
        /*
         * bt_hw_init releases reset *before* HCITX_UART_InitPort (0x59388)
         * opens and tcflush()es /dev/ttymxc4, so the module's boot time is
         * what lets the real startup frames land after the port is set up.
         */
        timer_mod(s->boot_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                                 ALPS_BT_BOOT_DELAY_MS);
    }
}

static void alps_bt_chr_finalize(Object *obj)
{
    Rcd330AlpsBtChardev *s = RCD330_ALPS_BT_CHARDEV(obj);

    qemu_unregister_reset(alps_bt_reset, s);
    if (s->boot_timer) {
        timer_free(s->boot_timer);
        s->boot_timer = NULL;
    }
    if (s->tx_bh) {
        qemu_bh_delete(s->tx_bh);
        s->tx_bh = NULL;
    }
    fifo8_destroy(&s->outbuf);
    fifo8_destroy(&s->held);
}

static bool alps_bt_chr_open(Chardev *chr, ChardevBackend *backend,
                             Error **errp)
{
    Rcd330AlpsBtChardev *s = RCD330_ALPS_BT_CHARDEV(chr);

    fifo8_create(&s->outbuf, ALPS_BT_OUTBUF_SZ);
    fifo8_create(&s->held, ALPS_BT_OUTBUF_SZ);
    s->tx_bh = qemu_bh_new(alps_bt_tx_bh_cb, s);
    s->boot_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, alps_bt_boot_done, s);
    alps_bt_reset(s);
    qemu_register_reset(alps_bt_reset, s);

    /* Never send CHR_EVENT_OPENED */
    return true;
}

static void alps_bt_chr_class_init(ObjectClass *oc, const void *data)
{
    ChardevClass *cc = CHARDEV_CLASS(oc);

    cc->chr_open = alps_bt_chr_open;
    cc->chr_write = alps_bt_chr_write;
    cc->chr_accept_input = alps_bt_chr_accept_input;
}

static const TypeInfo rcd330_alps_bt_type_info = {
    .name = TYPE_CHARDEV_RCD330_ALPS_BT,
    .parent = TYPE_CHARDEV,
    .instance_size = sizeof(Rcd330AlpsBtChardev),
    .instance_finalize = alps_bt_chr_finalize,
    .class_init = alps_bt_chr_class_init,
};

static void rcd330_alps_bt_register_types(void)
{
    type_register_static(&rcd330_alps_bt_type_info);
}

type_init(rcd330_alps_bt_register_types);
