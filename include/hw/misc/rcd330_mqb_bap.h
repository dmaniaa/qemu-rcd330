/*
 * Pure-C table-driven MQB BAP Virtual Car Engine (24 Car/Comfort/Assist LSGs)
 *
 * Emulates the MQB vehicle gateway's BAP Function Control Units (FSGs) over
 * standard 29-bit CAN IDs (ASG TX 0x1733xx00 -> FSG RX 0x1733xx10) so stock
 * and custom RH850 VIP firmware can run the full MQB Car / Climate / FPA /
 * Settings suite with zero RH850 bypass.
 *
 * Zero QEMU header dependencies: compilable standalone for host unit tests.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_RCD330_MQB_BAP_H
#define HW_MISC_RCD330_MQB_BAP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MQB_BAP_OUTBOX_CAP   2048
#define MQB_BAP_MAX_PROP_LEN 68
#define MQB_BAP_MAX_PROPS    512
#define MQB_BAP_RX_SLOTS     4

/* VW BAP 3-bit OpCodes (verified against 5532 ROM & rcd330_vip.c) */
#define MQB_BAP_OP_RESET      0u
#define MQB_BAP_OP_GET        1u
#define MQB_BAP_OP_SETGET     2u
#define MQB_BAP_OP_HB_STATUS  3u
#define MQB_BAP_OP_STATUS     4u
#define MQB_BAP_OP_STATUS_ACK 5u
#define MQB_BAP_OP_ACK        6u
#define MQB_BAP_OP_ERROR      7u

typedef void (*MqbBapCanSendFn)(void *opaque, uint32_t can_id,
                                const uint8_t *data, uint8_t dlc);
typedef void (*MqbBapClockSyncFn)(void *opaque, uint8_t year_2k, uint8_t month,
                                  uint8_t day, uint8_t hour, uint8_t min,
                                  uint8_t sec);

typedef struct MqbBapCanFrame {
    uint32_t can_id;
    uint8_t  dlc;
    uint8_t  data[8];
} MqbBapCanFrame;

typedef struct MqbBapPropEntry {
    uint8_t  lsg;
    uint8_t  fct;
    uint8_t  len;
    uint8_t  data[MQB_BAP_MAX_PROP_LEN];
} MqbBapPropEntry;

typedef struct MqbBapRxSlot {
    bool     active;
    uint8_t  lsg;
    uint8_t  ch;
    uint8_t  op;
    uint8_t  fct;
    uint8_t  next_seq;
    uint16_t expected_len;
    uint16_t received;
    uint8_t  buf[MQB_BAP_MAX_PROP_LEN];
} MqbBapRxSlot;

typedef struct MqbBapTripBank {
    uint32_t dist_km10;     /* 0.1 km */
    uint32_t time_min;      /* whole minutes */
    uint16_t avg_spd_kmh10; /* 0.1 km/h */
    uint16_t avg_cons_10;   /* 0.1 L/100km */
    uint32_t frac_m;        /* sub-0.1km accumulator in meters (0..99) */
    uint32_t frac_ms;       /* sub-minute accumulator in ms (0..59999) */
} MqbBapTripBank;

typedef struct MqbBapState {
    MqbBapCanSendFn   send_cb;
    void             *send_opaque;
    MqbBapClockSyncFn clock_cb;
    void             *clock_opaque;

    MqbBapCanFrame outbox[MQB_BAP_OUTBOX_CAP];
    uint16_t       outbox_head;
    uint16_t       outbox_count;

    MqbBapPropEntry props[MQB_BAP_MAX_PROPS];
    uint16_t        prop_count;

    MqbBapRxSlot rx_slots[MQB_BAP_RX_SLOTS];
    uint8_t      rx_rr;

    /* Simulated vehicle telemetry state */
    uint16_t       range_km;
    uint32_t       range_m_used;
    MqbBapTripBank trips[3]; /* 0=Since Start, 1=Long-Term, 2=Since Refueling */
    bool           live_drive;
    uint8_t        live_tick_div;
    int8_t         ext_temp_c;
    uint8_t        temp_unit_f; /* 0=C, 1=F (tracks LSG 0x13:0x11) */
    uint8_t        warn_preset;
    uint8_t        ss_state;
    uint8_t        ss_reason;
    uint8_t        tpms_status;
    uint8_t        clk_year_2k;
    uint8_t        clk_month;
    uint8_t        clk_day;
    uint8_t        clk_hour;
    uint8_t        clk_min;
    uint8_t        clk_sec;
} MqbBapState;

void mqb_bap_init(MqbBapState *st, MqbBapCanSendFn send_cb, void *opaque);
void mqb_bap_set_clock_cb(MqbBapState *st, MqbBapClockSyncFn cb, void *opaque);
void mqb_bap_reset(MqbBapState *st);

/* Build full MQB diagnostic adaptation payloads (for RLIN30 EOL) */
void mqb_bap_fill_0b3d(bool ops_enabled, uint8_t out_lo[32], uint8_t out_hi[32]);
void mqb_bap_fill_0b3c(bool ops_enabled, uint8_t out[60]);

/* Kick off initial FSG startup handshakes for all 24 Car LSGs */
void mqb_bap_start_all(MqbBapState *st);

/* Handle incoming CAN TX frame from RH850 (returns true if consumed as MQB BAP) */
bool mqb_bap_on_can_tx(MqbBapState *st, uint32_t can_id,
                       const uint8_t *data, uint8_t dlc);

/* Drain up to max_frames from paced CAN-RX outbox (called on 10 ms timer) */
int mqb_bap_drain_outbox(MqbBapState *st, int max_frames);

/* Live-drive 500 ms integrator tick (called from 500 ms CAN keepalive timer) */
void mqb_bap_tick_500ms(MqbBapState *st, uint16_t speed_kmh,
                        uint16_t rpm, int8_t ext_temp_c);

/* High-level simulated-car setters (called from CAR_* VIP control commands) */
void mqb_bap_set_range(MqbBapState *st, uint16_t range_km);
void mqb_bap_set_trip(MqbBapState *st, uint8_t bank, uint32_t dist_km10,
                      uint32_t time_min, uint16_t avg_spd_kmh10,
                      uint16_t cons_10);
void mqb_bap_set_live_drive(MqbBapState *st, bool enable);
void mqb_bap_set_outside_temp(MqbBapState *st, int8_t ext_temp_c,
                              uint8_t temp_unit_f);
bool mqb_bap_set_warning_preset(MqbBapState *st, const char *preset);
void mqb_bap_set_start_stop(MqbBapState *st, uint8_t state, uint8_t reason);
void mqb_bap_set_tpms(MqbBapState *st, uint8_t status);
void mqb_bap_set_service(MqbBapState *st, uint16_t oil_km, uint16_t oil_days,
                         uint16_t insp_km, uint16_t insp_days);
void mqb_bap_set_climate(MqbBapState *st, uint8_t fl_c2, uint8_t fr_c2,
                         uint8_t fan, uint8_t flags,
                         uint8_t seat_l, uint8_t seat_r);
void mqb_bap_set_fpa(MqbBapState *st, uint8_t mode);

#endif /* HW_MISC_RCD330_MQB_BAP_H */
