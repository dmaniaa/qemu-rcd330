/*
 * Pure-C table-driven MQB BAP Virtual Car Engine (24 Car/Comfort/Assist LSGs)
 *
 * Verified against stock MQB VIP ROMs:
 *  - 5532 (280B) & 8.5.9.9 (CR222) BAP_Config (0x8b794), FunctionList (0xfedf2224),
 *    and FctRomTable (0x7a2ec, stride 0x34).
 *  - Segmented BCL framing (5532 0x55b6e): 12-bit length = BAP payload_len.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "hw/misc/rcd330_mqb_bap.h"
#include <string.h>

typedef struct MqbLsgDesc {
    uint8_t lsg;
    uint8_t cfg[6];
    uint8_t flist[8];
} MqbLsgDesc;

/*
 * All 24 MQB Car / Climate / Assist / Settings BAP LSGs.
 * (LSG 0x0A OPS/PDC remains handled by rcd330_vip.c; 0x28 is Headunit FSG;
 *  0x2D External Amp stays disabled.)
 * Byte-exact BAP_Config and FunctionList from 5532 / 8.5.9.9 ROM.
 */
static const MqbLsgDesc kMqbLsgs[] = {
    { 0x01, {0x03,0x00,0x01,0x00,0x06,0x06}, {0x38,0x07,0xFF,0xFF,0xFF,0xFF,0xFC,0x00} },
    { 0x02, {0x03,0x00,0x01,0x00,0x06,0x06}, {0x38,0x05,0x00,0x1F,0xFE,0x18,0x63,0xFF} },
    { 0x03, {0x03,0x00,0x03,0x00,0x04,0x01}, {0x38,0x07,0xFF,0xFC,0x00,0x00,0x00,0x00} },
    { 0x05, {0x03,0x00,0x05,0x00,0x03,0x06}, {0x38,0x01,0xFF,0xFF,0xF0,0x00,0x00,0x00} },
    { 0x07, {0x03,0x01,0x07,0x00,0x04,0x02}, {0x38,0x07,0xFF,0x80,0x00,0x00,0x00,0x00} },
    { 0x08, {0x03,0x00,0x08,0x00,0x05,0x01}, {0x38,0x07,0xFF,0xFC,0x00,0x00,0x00,0x00} },
    { 0x09, {0x03,0x00,0x09,0x00,0x05,0x04}, {0x38,0x07,0xFF,0xFF,0x00,0x00,0x00,0x00} },
    { 0x0C, {0x03,0x00,0x0C,0x00,0x03,0x01}, {0x38,0x05,0xFE,0x00,0x00,0x00,0x00,0x00} },
    { 0x0D, {0x03,0x01,0x0D,0x00,0x04,0x07}, {0x38,0x07,0xFF,0xFF,0xFF,0xF0,0x00,0x00} },
    { 0x0E, {0x03,0x00,0x0E,0x00,0x03,0x01}, {0x38,0x07,0x80,0x00,0x00,0x00,0x00,0x00} },
    { 0x0F, {0x03,0x00,0x0F,0x00,0x06,0x04}, {0x38,0x07,0xFF,0xFF,0xFF,0xFF,0xFF,0xE0} },
    { 0x10, {0x03,0x00,0x10,0x00,0x04,0x02}, {0x38,0x07,0xFF,0xFF,0xFF,0x00,0x00,0x00} },
    { 0x11, {0x03,0x00,0x11,0x00,0x04,0x01}, {0x38,0x07,0xF0,0x00,0x00,0x00,0x00,0x00} },
    { 0x12, {0x03,0x00,0x12,0x00,0x03,0x01}, {0x38,0x05,0xFF,0xC0,0x00,0x00,0x00,0x00} },
    { 0x13, {0x03,0x00,0x13,0x00,0x03,0x05}, {0x38,0x07,0xFE,0x00,0x00,0x00,0x00,0x00} },
    { 0x17, {0x03,0x01,0x17,0x00,0x05,0x06}, {0x38,0x07,0xFF,0xE0,0x00,0x00,0x00,0x00} },
    { 0x19, {0x03,0x00,0x19,0x00,0x04,0x03}, {0x38,0x07,0xFC,0x00,0x00,0x00,0x00,0x00} },
    { 0x1A, {0x03,0x00,0x1A,0x00,0x03,0x02}, {0x38,0x01,0xFF,0xF0,0x00,0x00,0x00,0x00} },
    { 0x1B, {0x03,0x00,0x1B,0x00,0x04,0x03}, {0x38,0x0D,0xFE,0x00,0x00,0x00,0x00,0x00} },
    { 0x1F, {0x03,0x01,0x1F,0x00,0x03,0x02}, {0x38,0x07,0xFF,0xE0,0x00,0x00,0x00,0x00} },
    { 0x22, {0x03,0x00,0x22,0x00,0x03,0x00}, {0x38,0x05,0x80,0x00,0x00,0x00,0x00,0x00} },
    { 0x26, {0x03,0x00,0x26,0x00,0x03,0x03}, {0x38,0x07,0xF0,0x00,0x00,0x00,0x00,0x00} },
    { 0x27, {0x03,0x00,0x27,0x00,0x03,0x03}, {0x38,0x07,0xF8,0x00,0x00,0x00,0x00,0x00} },
    { 0x3A, {0x03,0x00,0x3A,0x00,0x03,0x01}, {0x38,0x0D,0xC0,0x00,0x00,0x00,0x00,0x00} },
};

#define MQB_LSG_COUNT (sizeof(kMqbLsgs) / sizeof(kMqbLsgs[0]))

enum {
    FCT_CLS_PROP   = 0,
    FCT_CLS_ARRAY  = 2,
    FCT_CLS_METHOD = 3,
};

typedef struct MqbFctSpec {
    uint8_t lsg;
    uint8_t fct;
    uint8_t fcls;
    uint8_t rx_len; /* capped at MQB_BAP_MAX_PROP_LEN for arrays */
} MqbFctSpec;

/*
 * Complete FctRomTable wire sizes from 5532 ROM (0x7a2ec) for all 24 LSGs.
 * Ensures every Get(lsg, fct) replies with the exact byte count expected by RH850.
 */
static const MqbFctSpec kFctSpecs[] = {
    /* LSG 0x01 Climate */
    {0x01,0x0D,0,1},{0x01,0x0E,0,8},{0x01,0x0F,0,1},{0x01,0x10,0,1},{0x01,0x11,0,1},{0x01,0x12,0,1},
    {0x01,0x13,0,1},{0x01,0x14,0,1},{0x01,0x15,0,2},{0x01,0x16,0,4},{0x01,0x17,0,3},
    {0x01,0x18,0,1},{0x01,0x19,0,1},{0x01,0x1A,0,1},{0x01,0x1B,0,2},{0x01,0x1C,0,1},
    {0x01,0x1D,0,1},{0x01,0x1E,0,5},{0x01,0x1F,0,1},{0x01,0x20,0,1},{0x01,0x21,0,2},
    {0x01,0x22,0,1},{0x01,0x23,0,1},{0x01,0x24,0,5},{0x01,0x25,0,1},{0x01,0x26,0,1},
    {0x01,0x27,0,2},{0x01,0x28,0,1},{0x01,0x29,0,1},{0x01,0x2A,0,2},{0x01,0x2B,0,1},
    {0x01,0x2C,0,1},{0x01,0x2D,0,2},{0x01,0x2E,0,1},{0x01,0x2F,0,1},{0x01,0x30,0,1},
    {0x01,0x31,0,1},{0x01,0x32,0,1},{0x01,0x33,0,2},{0x01,0x34,0,3},{0x01,0x35,0,2},
    /* LSG 0x02 Climate 2 */
    {0x02,0x0D,0,1},{0x02,0x0F,0,1},{0x02,0x1B,0,2},{0x02,0x1C,0,1},{0x02,0x1D,0,1},{0x02,0x1E,0,5},
    {0x02,0x1F,0,1},{0x02,0x20,0,1},{0x02,0x21,0,2},{0x02,0x22,0,1},{0x02,0x23,0,1},
    {0x02,0x24,0,5},{0x02,0x25,0,1},{0x02,0x26,0,1},{0x02,0x2B,0,1},{0x02,0x2C,0,1},
    {0x02,0x31,0,1},{0x02,0x32,0,1},{0x02,0x36,0,1},{0x02,0x37,0,1},{0x02,0x38,0,1},
    {0x02,0x39,0,1},{0x02,0x3A,0,2},{0x02,0x3B,0,2},{0x02,0x3C,0,4},{0x02,0x3D,0,2},
    {0x02,0x3E,2,4},{0x02,0x3F,0,3},
    /* LSG 0x03 Aux Heater */
    {0x03,0x0D,0,1},{0x03,0x0E,0,1},{0x03,0x0F,0,1},{0x03,0x10,0,1},{0x03,0x11,0,2},{0x03,0x12,0,1},
    {0x03,0x13,0,1},{0x03,0x14,0,1},{0x03,0x15,0,1},{0x03,0x16,0,6},{0x03,0x17,0,6},
    {0x03,0x18,0,6},{0x03,0x19,0,1},{0x03,0x1A,0,1},{0x03,0x1B,0,1},{0x03,0x1C,0,2},
    {0x03,0x1D,0,1},
    /* LSG 0x05 ACC */
    {0x05,0x0F,0,1},{0x05,0x10,0,1},{0x05,0x11,0,1},{0x05,0x12,0,1},{0x05,0x13,0,2},
    {0x05,0x14,0,2},{0x05,0x15,0,2},{0x05,0x16,0,2},{0x05,0x17,0,3},{0x05,0x18,0,2},
    {0x05,0x19,0,3},{0x05,0x1A,0,3},{0x05,0x1B,0,1},{0x05,0x1C,0,1},{0x05,0x1D,0,4},
    {0x05,0x1E,0,3},{0x05,0x1F,0,3},{0x05,0x20,0,1},{0x05,0x21,0,2},{0x05,0x22,0,1},
    {0x05,0x23,0,2},
    /* LSG 0x07 Vehicle Status / Factory Reset */
    {0x07,0x0D,0,1},{0x07,0x0E,0,2},{0x07,0x0F,0,1},{0x07,0x10,0,6},{0x07,0x11,0,6},{0x07,0x12,0,6},
    {0x07,0x13,0,6},{0x07,0x14,2,4},{0x07,0x15,0,1},{0x07,0x16,3,1},{0x07,0x17,3,2},
    {0x07,0x18,0,2},
    /* LSG 0x08 Interior Light */
    {0x08,0x0D,0,1},{0x08,0x0E,0,41},{0x08,0x0F,0,1},{0x08,0x10,0,2},{0x08,0x11,0,2},{0x08,0x12,0,2},
    {0x08,0x13,0,2},{0x08,0x14,0,2},{0x08,0x15,0,3},{0x08,0x16,0,2},{0x08,0x17,0,2},
    {0x08,0x18,0,2},{0x08,0x19,0,2},{0x08,0x1A,0,2},{0x08,0x1B,0,2},{0x08,0x1C,0,2},
    {0x08,0x1D,0,2},
    /* LSG 0x09 Exterior Light */
    {0x09,0x0D,0,1},{0x09,0x0E,0,1},{0x09,0x0F,0,1},{0x09,0x10,0,2},{0x09,0x11,0,2},{0x09,0x12,0,2},
    {0x09,0x13,0,2},{0x09,0x14,0,2},{0x09,0x15,0,6},{0x09,0x16,0,3},{0x09,0x17,0,1},
    {0x09,0x18,0,2},{0x09,0x19,0,2},{0x09,0x1A,0,2},{0x09,0x1B,0,2},{0x09,0x1C,0,1},
    {0x09,0x1D,0,2},{0x09,0x1E,0,2},{0x09,0x1F,0,2},
    /* LSG 0x0C Mirrors & Wipers */
    {0x0C,0x0D,0,1},{0x0C,0x0F,0,1},{0x0C,0x10,0,1},{0x0C,0x11,0,1},{0x0C,0x12,0,1},{0x0C,0x13,0,1},
    {0x0C,0x14,0,1},{0x0C,0x15,0,1},{0x0C,0x16,0,2},
    /* LSG 0x0D Central Locking & Personalization */
    {0x0D,0x0D,0,1},{0x0D,0x0E,0,3},{0x0D,0x0F,0,1},{0x0D,0x10,0,2},{0x0D,0x11,0,2},{0x0D,0x12,0,1},
    {0x0D,0x13,0,2},{0x0D,0x14,0,1},{0x0D,0x15,0,1},{0x0D,0x16,0,1},{0x0D,0x17,0,2},
    {0x0D,0x18,0,1},{0x0D,0x19,0,1},{0x0D,0x1A,0,6},{0x0D,0x1B,0,2},{0x0D,0x1C,0,3},
    {0x0D,0x1D,0,1},{0x0D,0x1E,0,1},{0x0D,0x1F,3,11},{0x0D,0x20,0,42},{0x0D,0x21,0,36},
    {0x0D,0x22,0,3},{0x0D,0x23,0,3},{0x0D,0x24,2,4},{0x0D,0x25,0,1},{0x0D,0x26,0,2},
    {0x0D,0x27,3,4},{0x0D,0x28,0,6},{0x0D,0x29,0,1},{0x0D,0x2A,0,2},{0x0D,0x2B,0,2},
    /* LSG 0x0E TPMS */
    {0x0E,0x0D,0,1},{0x0E,0x0E,0,1},{0x0E,0x0F,0,1},{0x0E,0x10,0,1},
    /* LSG 0x0F BC / MFA */
    {0x0F,0x0D,0,1},{0x0F,0x0E,0,3},{0x0F,0x0F,0,1},{0x0F,0x10,0,7},{0x0F,0x11,3,1},{0x0F,0x12,0,3},
    {0x0F,0x13,0,1},{0x0F,0x14,0,1},{0x0F,0x15,0,6},{0x0F,0x16,0,6},{0x0F,0x17,0,5},
    {0x0F,0x18,0,18},{0x0F,0x19,0,18},{0x0F,0x1A,0,18},{0x0F,0x1B,0,4},{0x0F,0x1C,0,2},
    {0x0F,0x1D,0,4},{0x0F,0x1E,0,2},{0x0F,0x1F,2,4},{0x0F,0x20,0,4},{0x0F,0x21,0,8},
    {0x0F,0x22,0,3},{0x0F,0x23,0,5},{0x0F,0x24,0,8},{0x0F,0x25,0,3},{0x0F,0x26,0,5},
    {0x0F,0x27,0,6},{0x0F,0x28,0,1},{0x0F,0x29,0,3},{0x0F,0x2A,0,6},{0x0F,0x2B,0,1},
    {0x0F,0x2C,0,3},{0x0F,0x2D,0,3},{0x0F,0x2E,3,1},{0x0F,0x2F,0,5},{0x0F,0x30,0,6},
    {0x0F,0x31,0,6},{0x0F,0x32,0,6},{0x0F,0x33,0,6},{0x0F,0x34,0,6},{0x0F,0x35,0,6},
    {0x0F,0x36,0,6},{0x0F,0x37,0,6},{0x0F,0x38,0,7},{0x0F,0x39,0,4},{0x0F,0x3A,0,4},
    /* LSG 0x10 Seats */
    {0x10,0x0D,0,1},{0x10,0x0E,0,3},{0x10,0x0F,0,1},{0x10,0x10,0,2},{0x10,0x11,0,1},{0x10,0x12,0,5},
    {0x10,0x13,0,2},{0x10,0x14,0,3},{0x10,0x15,0,1},{0x10,0x16,0,4},{0x10,0x17,0,1},
    {0x10,0x18,0,1},{0x10,0x19,0,2},{0x10,0x1A,0,2},{0x10,0x1B,0,4},{0x10,0x1C,0,5},
    {0x10,0x1D,0,5},{0x10,0x1E,3,1},{0x10,0x1F,0,2},{0x10,0x20,0,3},{0x10,0x21,3,1},
    {0x10,0x22,0,2},{0x10,0x23,0,11},{0x10,0x24,0,11},{0x10,0x25,0,2},{0x10,0x26,0,4},
    {0x10,0x27,0,2},
    /* LSG 0x11 Clock */
    {0x11,0x0D,0,1},{0x11,0x0E,0,1},{0x11,0x0F,0,1},{0x11,0x10,0,3},{0x11,0x11,0,3},{0x11,0x12,0,1},
    {0x11,0x13,0,1},
    /* LSG 0x12 Service (SIA) */
    {0x12,0x0D,0,1},{0x12,0x0F,0,1},{0x12,0x10,0,3},{0x12,0x11,0,3},{0x12,0x12,0,3},{0x12,0x13,0,3},
    {0x12,0x14,3,1},{0x12,0x15,0,4},{0x12,0x16,0,4},{0x12,0x17,0,4},{0x12,0x18,0,4},
    {0x12,0x19,0,3},
    /* LSG 0x13 Units */
    {0x13,0x0D,0,1},{0x13,0x0E,0,1},{0x13,0x0F,0,1},{0x13,0x10,0,1},{0x13,0x11,0,1},{0x13,0x12,0,1},
    {0x13,0x13,0,1},{0x13,0x14,0,1},{0x13,0x15,0,1},{0x13,0x16,0,1},
    /* LSG 0x17 FPA / Driving Profile */
    {0x17,0x0D,0,1},{0x17,0x0E,0,6},{0x17,0x0F,0,1},{0x17,0x10,2,4},{0x17,0x11,0,1},{0x17,0x12,0,2},
    {0x17,0x13,0,3},{0x17,0x14,0,11},{0x17,0x15,0,1},{0x17,0x16,0,1},{0x17,0x17,0,10},
    {0x17,0x18,0,8},{0x17,0x19,2,4},{0x17,0x1A,0,1},
    /* LSG 0x19 Lane Assist / HCA */
    {0x19,0x0D,0,1},{0x19,0x0E,0,1},{0x19,0x0F,0,1},{0x19,0x10,0,2},{0x19,0x11,0,2},{0x19,0x12,0,2},
    {0x19,0x13,0,3},{0x19,0x14,0,3},{0x19,0x15,0,3},
    /* LSG 0x1A Side Assist / SWA */
    {0x1A,0x0F,0,1},{0x1A,0x10,0,1},{0x1A,0x11,0,2},{0x1A,0x12,0,2},{0x1A,0x13,0,1},
    {0x1A,0x14,0,1},{0x1A,0x15,0,1},{0x1A,0x16,0,3},{0x1A,0x17,0,2},{0x1A,0x18,0,2},
    {0x1A,0x19,0,2},{0x1A,0x1A,0,2},{0x1A,0x1B,0,2},
    /* LSG 0x1B AWV / Front Assist */
    {0x1B,0x0C,0,1},{0x1B,0x0D,0,1},{0x1B,0x0F,0,1},{0x1B,0x10,0,1},{0x1B,0x11,0,1},{0x1B,0x12,0,2},{0x1B,0x13,0,1},
    {0x1B,0x14,0,1},{0x1B,0x15,0,1},{0x1B,0x16,0,2},
    /* LSG 0x1F MKE / Fatigue */
    {0x1F,0x0D,0,1},{0x1F,0x0E,0,1},{0x1F,0x0F,0,1},{0x1F,0x10,0,2},{0x1F,0x11,0,2},{0x1F,0x12,0,2},
    {0x1F,0x13,0,2},{0x1F,0x14,0,2},{0x1F,0x15,0,13},{0x1F,0x16,0,6},{0x1F,0x17,0,1},
    {0x1F,0x18,0,3},{0x1F,0x19,0,3},{0x1F,0x1A,0,4},
    /* LSG 0x22 Traffic Sign / VZE */
    {0x22,0x0D,0,1},{0x22,0x0F,0,1},{0x22,0x10,0,1},
    /* LSG 0x26 ESC / Brakes */
    {0x26,0x0D,0,1},{0x26,0x0E,0,1},{0x26,0x0F,0,1},{0x26,0x10,0,2},{0x26,0x11,0,2},{0x26,0x12,0,2},
    {0x26,0x13,0,2},
    /* LSG 0x27 Start-Stop */
    {0x27,0x0D,0,1},{0x27,0x0E,0,1},{0x27,0x0F,0,1},{0x27,0x10,2,4},{0x27,0x11,2,4},{0x27,0x12,2,4},
    {0x27,0x13,0,1},{0x27,0x14,0,1},
    /* LSG 0x3A Pedestrian / Road Edge */
    {0x3A,0x0C,0,3},{0x3A,0x0D,0,1},{0x3A,0x0F,0,1},{0x3A,0x10,0,2},{0x3A,0x11,0,2},
};

#define MQB_FCT_SPEC_COUNT (sizeof(kFctSpecs) / sizeof(kFctSpecs[0]))

static const MqbLsgDesc *find_lsg(uint8_t lsg)
{
    for (size_t i = 0; i < MQB_LSG_COUNT; i++) {
        if (kMqbLsgs[i].lsg == lsg) {
            return &kMqbLsgs[i];
        }
    }
    return NULL;
}

static const MqbFctSpec *find_fct_spec(uint8_t lsg, uint8_t fct)
{
    for (size_t i = 0; i < MQB_FCT_SPEC_COUNT; i++) {
        if (kFctSpecs[i].lsg == lsg && kFctSpecs[i].fct == fct) {
            return &kFctSpecs[i];
        }
    }
    return NULL;
}

static MqbBapPropEntry *find_prop(MqbBapState *st, uint8_t lsg, uint8_t fct)
{
    for (uint16_t i = 0; i < st->prop_count; i++) {
        if (st->props[i].lsg == lsg && st->props[i].fct == fct) {
            return &st->props[i];
        }
    }
    return NULL;
}

static MqbBapPropEntry *set_prop(MqbBapState *st, uint8_t lsg, uint8_t fct,
                                 const uint8_t *data, uint8_t len)
{
    if (len > MQB_BAP_MAX_PROP_LEN) {
        len = MQB_BAP_MAX_PROP_LEN;
    }
    MqbBapPropEntry *e = find_prop(st, lsg, fct);
    if (!e) {
        if (st->prop_count >= MQB_BAP_MAX_PROPS) {
            return NULL;
        }
        e = &st->props[st->prop_count++];
        e->lsg = lsg;
        e->fct = fct;
    }
    e->len = len;
    memset(e->data, 0, sizeof(e->data));
    if (len > 0 && data) {
        memcpy(e->data, data, len);
    }
    return e;
}

static void enqueue_frame(MqbBapState *st, uint32_t can_id,
                          const uint8_t *data, uint8_t dlc)
{
    if (st->outbox_count >= MQB_BAP_OUTBOX_CAP) {
        return;
    }
    uint16_t tail = (uint16_t)((st->outbox_head + st->outbox_count) %
                               MQB_BAP_OUTBOX_CAP);
    MqbBapCanFrame *f = &st->outbox[tail];
    f->can_id = can_id;
    f->dlc = dlc > 8 ? 8 : dlc;
    memset(f->data, 0, sizeof(f->data));
    if (f->dlc > 0 && data) {
        memcpy(f->data, data, f->dlc);
    }
    st->outbox_count++;
}

static void enqueue_bap_msg(MqbBapState *st, uint8_t lsg, uint8_t op,
                            uint8_t fct, const uint8_t *data, uint16_t len)
{
    uint32_t can_id = 0x17330010u | ((uint32_t)lsg << 8);
    uint8_t h0 = (uint8_t)(((op & 0x07u) << 4) | ((lsg >> 2) & 0x0fu));
    uint8_t h1 = (uint8_t)(((lsg & 0x03u) << 6) | (fct & 0x3fu));

    if (len <= 6u) {
        uint8_t f[8] = {0};
        f[0] = h0;
        f[1] = h1;
        if (len > 0 && data) {
            memcpy(f + 2, data, len);
        }
        enqueue_frame(st, can_id, f, (uint8_t)(2u + len));
        return;
    }

    /* Segmented VW BAP framing (5532 0x55b6e): 12-bit length = payload_len */
    uint8_t start[8] = {0};
    start[0] = (uint8_t)(0x80u | ((len >> 8) & 0x0fu)); /* ch 0 */
    start[1] = (uint8_t)(len & 0xffu);
    start[2] = h0;
    start[3] = h1;
    uint16_t first = len < 4u ? len : 4u;
    if (data && first > 0) {
        memcpy(start + 4, data, first);
    }
    enqueue_frame(st, can_id, start, 8);

    uint16_t off = first;
    uint8_t seq = 0;
    while (off < len) {
        uint8_t cont[8] = {0};
        cont[0] = (uint8_t)(0xC0u | (seq & 0x0fu)); /* ch 0 */
        uint16_t chunk = (uint16_t)(len - off);
        if (chunk > 7u) {
            chunk = 7u;
        }
        if (data) {
            memcpy(cont + 1, data + off, chunk);
        }
        enqueue_frame(st, can_id, cont, 8);
        off = (uint16_t)(off + chunk);
        seq = (uint8_t)((seq + 1u) & 0x0fu);
    }
}

static void encode_outside_temp_prop(MqbBapState *st, bool emit)
{
    /* LSG 0x0F FctID 0x20 OutdoorTemperature (5532 VIP 0x5ed4e/0x5ed06 ->
     * IPCL 0x0C:0x02 sub 0x55 -> HMI VBAPProxy 0xb718c + status bar 0x2adec):
     *   [0..1] = LE int16 temperature in tenths (-580 .. +1710 = -58.0..+171.0)
     *            in the active unit (HMI divides by 10.0f directly, no C->F conv)
     *   [2]    = unit (0 = C, 1 = F)
     *   [3]    = validity (1 = valid; 0 = init/hidden; 2 = invalid/error) */
    int32_t tenths = st->temp_unit_f
        ? ((int32_t)st->ext_temp_c * 18 + 320)
        : ((int32_t)st->ext_temp_c * 10);
    if (tenths < -580) {
        tenths = -580;
    } else if (tenths > 1710) {
        tenths = 1710;
    }
    uint16_t raw = (uint16_t)(int16_t)tenths;
    uint8_t b[4] = {
        (uint8_t)(raw & 0xffu),
        (uint8_t)((raw >> 8) & 0xffu),
        (uint8_t)(st->temp_unit_f ? 1u : 0u),
        0x01u,
    };
    set_prop(st, 0x0F, 0x20, b, sizeof(b));
    if (emit) {
        enqueue_bap_msg(st, 0x0F, MQB_BAP_OP_STATUS, 0x20, b, sizeof(b));
    }
}

static void encode_range_prop(MqbBapState *st, bool emit)
{
    /* LSG 0x0F FctID 0x16 (5532 0x5e5a4): 6 bytes */
    uint8_t b[6] = {
        (uint8_t)(st->range_km & 0xffu),
        (uint8_t)((st->range_km >> 8) & 0xffu),
        0x00, /* km */
        0xFF, 0xFF, /* secondary range N/A */
        0x00,
    };
    set_prop(st, 0x0F, 0x16, b, sizeof(b));
    if (emit) {
        enqueue_bap_msg(st, 0x0F, MQB_BAP_OP_STATUS, 0x16, b, sizeof(b));
    }
}

static void encode_trip_prop(MqbBapState *st, uint8_t bank, bool emit)
{
    if (bank >= 3u) {
        return;
    }
    /* LSG 0x0F FctID 0x18/0x19/0x1A (5532 0x5e806): 18 bytes */
    const MqbBapTripBank *t = &st->trips[bank];
    uint8_t fct = (uint8_t)(0x18u + bank);
    uint8_t b[18];
    memset(b, 0, sizeof(b));
    b[0]  = (uint8_t)(t->avg_cons_10 & 0xffu);
    b[1]  = (uint8_t)((t->avg_cons_10 >> 8) & 0xffu);
    b[2]  = 0x00; /* L/100km */
    b[3]  = 0xFF; /* secondary consumption N/A */
    b[4]  = 0xFF;
    b[5]  = 0x00;
    b[6]  = (uint8_t)(t->dist_km10 & 0xffu);
    b[7]  = (uint8_t)((t->dist_km10 >> 8) & 0xffu);
    b[8]  = (uint8_t)((t->dist_km10 >> 16) & 0xffu);
    b[9]  = (uint8_t)((t->dist_km10 >> 24) & 0xffu);
    b[10] = 0x00; /* km */
    b[11] = (uint8_t)(t->time_min & 0xffu);
    b[12] = (uint8_t)((t->time_min >> 8) & 0xffu);
    b[13] = (uint8_t)((t->time_min >> 16) & 0xffu);
    b[14] = (uint8_t)((t->time_min >> 24) & 0xffu);
    b[15] = (uint8_t)(t->avg_spd_kmh10 & 0xffu);
    b[16] = (uint8_t)((t->avg_spd_kmh10 >> 8) & 0xffu);
    b[17] = 0x00; /* km/h */
    set_prop(st, 0x0F, fct, b, sizeof(b));
    if (emit) {
        enqueue_bap_msg(st, 0x0F, MQB_BAP_OP_STATUS, fct, b, sizeof(b));
    }
}

static void encode_service_props(MqbBapState *st, uint16_t oil_km,
                                 uint16_t oil_days, uint16_t insp_km,
                                 uint16_t insp_days, bool emit)
{
    /* LSG 0x12 FctID 0x10..0x13 (5532 0x6a152/0x6a196/0x6a1e6/0x6a21a + HMI 0x28b718):
     *   status: 2 = regular countdown shown on HMI, 3 = service due/overdue (0/1 hidden!)
     *   0x10/0x12 distance: [status<<4 | unit(0=km), LE16(km / 100) (0..0x7ff)]
     *   0x11/0x13 days:     [status, LE16(days) (0..0x7ff)] */
    uint16_t ikm100 = (uint16_t)(insp_km / 100u);
    uint16_t okm100 = (uint16_t)(oil_km / 100u);
    if (ikm100 > 0x7ffu) {
        ikm100 = 0x7ffu;
    }
    if (okm100 > 0x7ffu) {
        okm100 = 0x7ffu;
    }
    if (insp_days > 0x7ffu) {
        insp_days = 0x7ffu;
    }
    if (oil_days > 0x7ffu) {
        oil_days = 0x7ffu;
    }
    uint8_t ik_st = (insp_km == 0u) ? 0x03u : 0x02u;
    uint8_t id_st = (insp_days == 0u) ? 0x03u : 0x02u;
    uint8_t ok_st = (oil_km == 0u) ? 0x03u : 0x02u;
    uint8_t od_st = (oil_days == 0u) ? 0x03u : 0x02u;
    uint8_t b10[3] = { (uint8_t)(ik_st << 4), (uint8_t)(ikm100 & 0xffu), (uint8_t)(ikm100 >> 8) };
    uint8_t b11[3] = { id_st, (uint8_t)(insp_days & 0xffu), (uint8_t)(insp_days >> 8) };
    uint8_t b12[3] = { (uint8_t)(ok_st << 4), (uint8_t)(okm100 & 0xffu), (uint8_t)(okm100 >> 8) };
    uint8_t b13[3] = { od_st, (uint8_t)(oil_days & 0xffu), (uint8_t)(oil_days >> 8) };
    set_prop(st, 0x12, 0x10, b10, 3);
    set_prop(st, 0x12, 0x11, b11, 3);
    set_prop(st, 0x12, 0x12, b12, 3);
    set_prop(st, 0x12, 0x13, b13, 3);
    if (emit) {
        enqueue_bap_msg(st, 0x12, MQB_BAP_OP_STATUS, 0x10, b10, 3);
        enqueue_bap_msg(st, 0x12, MQB_BAP_OP_STATUS, 0x11, b11, 3);
        enqueue_bap_msg(st, 0x12, MQB_BAP_OP_STATUS, 0x12, b12, 3);
        enqueue_bap_msg(st, 0x12, MQB_BAP_OP_STATUS, 0x13, b13, 3);
    }
}

static void encode_climate_props(MqbBapState *st, uint8_t fl_c2, uint8_t fr_c2,
                                 uint8_t fan, uint8_t flags,
                                 uint8_t seat_l, uint8_t seat_r, bool emit)
{
    /* Verified 5532 0x65f5e / 0x66214: temp_0.01C = b0 * 10 + 1000 */
    uint8_t fl_raw = (fl_c2 >= 20u) ? (uint8_t)((fl_c2 - 20u) * 5u) : 0u;
    uint8_t fr_raw = (fr_c2 >= 20u) ? (uint8_t)((fr_c2 - 20u) * 5u) : 0u;
    uint8_t t_fl[2] = { fl_raw, 0x00 };
    uint8_t t_fr[2] = { fr_raw, 0x00 };
    uint8_t ac[1]   = { (uint8_t)((flags & 0x02u) ? 1u : 0u) };
    uint8_t auto_b[1] = { (uint8_t)(((fan & 0x0fu) << 4) |
                                    ((flags & 0x01u) ? 0x08u : 0x00u)) };
    uint8_t sync[2] = { (uint8_t)((flags & 0x04u) ? 1u : 0u), 0x03 };
    uint8_t dist[5] = { 0x04, 0x04, 0x04, (uint8_t)(flags & 0x01u),
                        (uint8_t)(fan <= 12u ? fan : 12u) };
    uint8_t sl[1]   = { (uint8_t)(seat_l <= 3u ? seat_l : 3u) };
    uint8_t sr[1]   = { (uint8_t)(seat_r <= 3u ? seat_r : 3u) };
    /* LSG 0x03 Aux Heater FctID 0x14 (5532 0x67d02): bit0 = heating active */
    uint8_t aux[1]  = { (uint8_t)((flags & 0x08u) ? 1u : 0u) };

    set_prop(st, 0x01, 0x11, ac, 1);
    set_prop(st, 0x01, 0x12, auto_b, 1);
    set_prop(st, 0x01, 0x15, sync, 2);
    set_prop(st, 0x01, 0x1B, t_fl, 2);
    set_prop(st, 0x01, 0x1E, dist, 5);
    set_prop(st, 0x01, 0x1F, sl, 1);
    set_prop(st, 0x01, 0x21, t_fr, 2);
    set_prop(st, 0x01, 0x24, dist, 5);
    set_prop(st, 0x01, 0x25, sr, 1);
    set_prop(st, 0x03, 0x14, aux, 1);

    if (emit) {
        enqueue_bap_msg(st, 0x01, MQB_BAP_OP_STATUS, 0x11, ac, 1);
        enqueue_bap_msg(st, 0x01, MQB_BAP_OP_STATUS, 0x12, auto_b, 1);
        enqueue_bap_msg(st, 0x01, MQB_BAP_OP_STATUS, 0x15, sync, 2);
        enqueue_bap_msg(st, 0x01, MQB_BAP_OP_STATUS, 0x1B, t_fl, 2);
        enqueue_bap_msg(st, 0x01, MQB_BAP_OP_STATUS, 0x1E, dist, 5);
        enqueue_bap_msg(st, 0x01, MQB_BAP_OP_STATUS, 0x1F, sl, 1);
        enqueue_bap_msg(st, 0x01, MQB_BAP_OP_STATUS, 0x21, t_fr, 2);
        enqueue_bap_msg(st, 0x01, MQB_BAP_OP_STATUS, 0x24, dist, 5);
        enqueue_bap_msg(st, 0x01, MQB_BAP_OP_STATUS, 0x25, sr, 1);
        enqueue_bap_msg(st, 0x03, MQB_BAP_OP_STATUS, 0x14, aux, 1);
    }
}

static void populate_defaults(MqbBapState *st)
{
    st->prop_count = 0;

    /* Seed every non-Array/non-Method property with zeroed exact ROM length */
    for (size_t i = 0; i < MQB_FCT_SPEC_COUNT; i++) {
        if (kFctSpecs[i].fcls == FCT_CLS_PROP) {
            set_prop(st, kFctSpecs[i].lsg, kFctSpecs[i].fct, NULL,
                     kFctSpecs[i].rx_len);
        }
    }

    /* LSG 0x01 Climate FSG_Setup (0x12 = 2-zone + bit4 0x10 so 5532 0x66df2 keeps 0x12 Fan/AUTO) */
    {
        uint8_t s01[8] = { 0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02 };
        set_prop(st, 0x01, 0x0E, s01, sizeof(s01));
    }
    encode_climate_props(st, 43, 43, 3, 0x03, 0, 0, false);

    /* LSG 0x07 Vehicle Status */
    {
        uint8_t s07[2] = { 0x01, 0x00 };
        set_prop(st, 0x07, 0x0E, s07, 2);
    }

    /* LSG 0x08 Interior Light & 0x09 Exterior Light defaults */
    {
        uint8_t s08[41];
        memset(s08, 0, sizeof(s08));
        s08[0] = 0x01;
        set_prop(st, 0x08, 0x0E, s08, sizeof(s08));
        uint8_t il[2] = { 0x01, 0x50 };
        set_prop(st, 0x08, 0x10, il, 2);
        set_prop(st, 0x08, 0x11, il, 2);

        uint8_t s09[1] = { 0x01 };
        set_prop(st, 0x09, 0x0E, s09, 1);
        uint8_t ch[2] = { 0x01, 0x14 }; /* Coming/Leaving Home 20s */
        set_prop(st, 0x09, 0x10, ch, 2);
        set_prop(st, 0x09, 0x11, ch, 2);
        uint8_t drl[2] = { 0x01, 0x01 };
        set_prop(st, 0x09, 0x12, drl, 2);
    }

    /* LSG 0x0C Mirrors & Wipers */
    {
        uint8_t on[1] = { 0x01 };
        set_prop(st, 0x0C, 0x10, on, 1);
        set_prop(st, 0x0C, 0x11, on, 1);
        set_prop(st, 0x0C, 0x13, on, 1);
    }

    /* LSG 0x0D Opening & Closing + Personalization */
    {
        uint8_t s0d[3] = { 0x01, 0x01, 0x01 };
        set_prop(st, 0x0D, 0x0E, s0d, 3);
        uint8_t p_act[3] = { 0x01, 0x01, 0x00 }; /* Active profile 1 */
        set_prop(st, 0x0D, 0x22, p_act, 3);
    }

    /* LSG 0x0E Exterior Mirrors (5532 0x67996 -> IPCL 0x2c/0x6e -> HMI 0x287804
     * VBAPProxy::OnSetBAPFolderInPark: bit0=sync, bit1=lower-in-reverse, bit2=fold) */
    {
        uint8_t s0e[1] = { 0x01 };
        uint8_t mir[1] = { 0x07 }; /* sync + lower-in-reverse + fold-on-park enabled */
        set_prop(st, 0x0E, 0x0E, s0e, 1);
        set_prop(st, 0x0E, 0x10, mir, 1);
        st->tpms_status = 0;
    }

    /* LSG 0x0F BC / MFA (5532 0x5dc92/0x5e5a4/0x5e806/0x5ed4e) */
    {
        uint8_t s0f[3] = { 0xF1, 0x00, 0x01 };
        set_prop(st, 0x0F, 0x0E, s0f, 3);
        uint8_t mfa_chk[7] = { 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00 };
        set_prop(st, 0x0F, 0x10, mfa_chk, 7);
        uint8_t cur_cons[6] = { 0x40, 0x00, 0x00, 0xFF, 0xFF, 0x00 }; /* 6.4 L/100km */
        set_prop(st, 0x0F, 0x15, cur_cons, 6);
    }
    st->ext_temp_c = 21;
    st->temp_unit_f = 0;
    st->range_km = 520;
    st->range_m_used = 0;
    st->trips[0] = (MqbBapTripBank){ 425, 48, 530, 64, 0, 0 };
    st->trips[1] = (MqbBapTripBank){ 12840, 1410, 546, 68, 0, 0 };
    st->trips[2] = (MqbBapTripBank){ 2680, 295, 545, 65, 0, 0 };
    encode_outside_temp_prop(st, false);
    encode_range_prop(st, false);
    encode_trip_prop(st, 0, false);
    encode_trip_prop(st, 1, false);
    encode_trip_prop(st, 2, false);

    /* LSG 0x11 Clock (5532 0x62cfc: 0x10=Date [year_2k, month, day], 0x11=Time [h, m, s]) */
    st->clk_year_2k = 26;
    st->clk_month = 6;
    st->clk_day = 15;
    st->clk_hour = 12;
    st->clk_min = 0;
    st->clk_sec = 0;
    {
        uint8_t s11[1] = { 0x01 };
        uint8_t dt[3]  = { st->clk_year_2k, st->clk_month, st->clk_day };
        uint8_t tm[3]  = { st->clk_hour, st->clk_min, st->clk_sec };
        uint8_t dst[1] = { 0x01 };
        set_prop(st, 0x11, 0x0E, s11, 1);
        set_prop(st, 0x11, 0x10, dt, 3);
        set_prop(st, 0x11, 0x11, tm, 3);
        set_prop(st, 0x11, 0x13, dst, 1);
    }

    /* LSG 0x12 Service (SIA): Oil 15000 km / 365 d, Insp 30000 km / 730 d */
    encode_service_props(st, 15000, 365, 30000, 730, false);

    /* LSG 0x13 Units (metric: km, km/h, C, L/100km, bar) */
    {
        uint8_t s13[1] = { 0x01 };
        set_prop(st, 0x13, 0x0E, s13, 1);
    }

    /* LSG 0x17 FPA / Driving Profile (5532 0x61f5c: s17[0] bits[7:1]=all 7 profiles; Normal=2) */
    {
        uint8_t s17[6] = { 0xFE, 0x01, 0x01, 0x01, 0x00, 0x00 };
        uint8_t mode[1] = { 0x02 }; /* Normal */
        uint8_t m2[2] = { 0x02, 0x00 };
        set_prop(st, 0x17, 0x0E, s17, 6);
        set_prop(st, 0x17, 0x11, mode, 1);
        set_prop(st, 0x17, 0x12, m2, 2);
    }

    /* LSG 0x26 ESC & 0x27 Start-Stop */
    {
        uint8_t s26[1] = { 0x01 };
        set_prop(st, 0x26, 0x0E, s26, 1);
        uint8_t s27[1] = { 0x01 };
        uint8_t ss[1]  = { 0x02 }; /* Available / Engine running */
        set_prop(st, 0x27, 0x0E, s27, 1);
        set_prop(st, 0x27, 0x13, ss, 1);
        st->ss_state = 2;
        st->ss_reason = 0;
    }

    /* LSG 0x19 / 0x1F / 0x10 setups */
    {
        uint8_t one[1] = { 0x01 };
        uint8_t s10[3] = { 0x01, 0x01, 0x00 };
        set_prop(st, 0x10, 0x0E, s10, 3);
        set_prop(st, 0x19, 0x0E, one, 1);
        set_prop(st, 0x1F, 0x0E, one, 1);
    }
}

void mqb_bap_init(MqbBapState *st, MqbBapCanSendFn send_cb, void *opaque)
{
    memset(st, 0, sizeof(*st));
    st->send_cb = send_cb;
    st->send_opaque = opaque;
    populate_defaults(st);
}

void mqb_bap_set_clock_cb(MqbBapState *st, MqbBapClockSyncFn cb, void *opaque)
{
    st->clock_cb = cb;
    st->clock_opaque = opaque;
}

void mqb_bap_reset(MqbBapState *st)
{
    MqbBapCanSendFn scb = st->send_cb;
    void *sop = st->send_opaque;
    MqbBapClockSyncFn ccb = st->clock_cb;
    void *cop = st->clock_opaque;
    mqb_bap_init(st, scb, sop);
    st->clock_cb = ccb;
    st->clock_opaque = cop;
}

void mqb_bap_fill_0b3d(bool ops_enabled, uint8_t out_lo[32], uint8_t out_hi[32])
{
    memset(out_lo, 0xFC, 32);
    memset(out_hi, 0xFC, 32);
    out_lo[0x00] = 0x00;
    out_lo[0x1C] = 0x00;

    for (size_t i = 0; i < MQB_LSG_COUNT; i++) {
        uint8_t lsg = kMqbLsgs[i].lsg;
        if (lsg < 32u) {
            out_lo[lsg] = 0x01;
        } else if (lsg < 64u) {
            out_hi[lsg - 32u] = 0x01;
        }
    }
    if (ops_enabled) {
        out_lo[0x0A] = 0x01;
    }
    /* Keep 0x2D (External Amp) disabled (0xFC) so internal speaker amp works */
    out_hi[0x2D - 32u] = 0xFC;
}

void mqb_bap_fill_0b3c(bool ops_enabled, uint8_t out[60])
{
    static const uint8_t kCarMenuIndices[26] = {
        0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
        0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F,
        0x11, 0x13, 0x14, 0x17, 0x1C, 0x21, 0x23, 0x26,
        0x27, 0x2F
    };
    memset(out, 0x00, 60);
    for (size_t i = 0; i < sizeof(kCarMenuIndices); i++) {
        uint8_t idx = kCarMenuIndices[i];
        if (idx == 0x02 && !ops_enabled) {
            out[idx] = 0x00;
        } else {
            out[idx] = 0x07; /* visible + clamp15_off + over_threshold_high */
        }
    }
}

static void send_lsg_handshake(MqbBapState *st, const MqbLsgDesc *d,
                               bool include_key_props)
{
    uint8_t hb[1] = { 0x00 };
    uint8_t op[1] = { 0x00 };
    enqueue_bap_msg(st, d->lsg, MQB_BAP_OP_STATUS, 0x02, d->cfg, 6);
    enqueue_bap_msg(st, d->lsg, MQB_BAP_OP_STATUS, 0x03, d->flist, 8);
    enqueue_bap_msg(st, d->lsg, MQB_BAP_OP_STATUS, 0x04, hb, 1);

    MqbBapPropEntry *ctrl_c = find_prop(st, d->lsg, 0x0C);
    if (ctrl_c) {
        enqueue_bap_msg(st, d->lsg, MQB_BAP_OP_STATUS, 0x0C,
                        ctrl_c->data, ctrl_c->len);
    }
    MqbBapPropEntry *ctrl = find_prop(st, d->lsg, 0x0D);
    if (ctrl) {
        enqueue_bap_msg(st, d->lsg, MQB_BAP_OP_STATUS, 0x0D,
                        ctrl->data, ctrl->len);
    }
    MqbBapPropEntry *setup = find_prop(st, d->lsg, 0x0E);
    if (setup) {
        enqueue_bap_msg(st, d->lsg, MQB_BAP_OP_STATUS, 0x0E,
                        setup->data, setup->len);
    }
    enqueue_bap_msg(st, d->lsg, MQB_BAP_OP_STATUS, 0x0F, op, 1);

    if (!include_key_props) {
        return;
    }

    /* Push key telemetry properties for primary Car/Climate/Status LSGs */
    static const struct { uint8_t lsg; uint8_t fct; } kKeyProps[] = {
        {0x0F,0x10},{0x0F,0x12},{0x0F,0x15},{0x0F,0x16},
        {0x0F,0x18},{0x0F,0x19},{0x0F,0x1A},{0x0F,0x20},
        {0x12,0x10},{0x12,0x11},{0x12,0x12},{0x12,0x13},
        {0x13,0x10},{0x13,0x11},{0x13,0x12},{0x13,0x13},
        {0x13,0x14},{0x13,0x15},{0x13,0x16},
        {0x11,0x10},{0x11,0x11},{0x11,0x13},
        {0x01,0x11},{0x01,0x12},{0x01,0x15},{0x01,0x1B},{0x01,0x1E},
        {0x01,0x1F},{0x01,0x21},{0x01,0x24},{0x01,0x25},{0x03,0x14},
        {0x17,0x11},{0x17,0x12},
        {0x27,0x13},{0x0E,0x10},
        {0x07,0x10},{0x07,0x11},{0x07,0x12},{0x07,0x13},
    };
    for (size_t i = 0; i < sizeof(kKeyProps) / sizeof(kKeyProps[0]); i++) {
        if (kKeyProps[i].lsg == d->lsg) {
            MqbBapPropEntry *p = find_prop(st, d->lsg, kKeyProps[i].fct);
            if (p) {
                enqueue_bap_msg(st, d->lsg, MQB_BAP_OP_STATUS, p->fct,
                                p->data, p->len);
            }
        }
    }
}

void mqb_bap_start_all(MqbBapState *st)
{
    for (size_t i = 0; i < MQB_LSG_COUNT; i++) {
        send_lsg_handshake(st, &kMqbLsgs[i], true);
    }
}

static uint16_t write_status_array_hdr(uint8_t *out, uint8_t asg_taid,
                                       uint8_t total, uint8_t mode,
                                       uint16_t start, uint16_t elements)
{
    /* Verified 5532 0x6dec0 -> 0x5bd62:
     *   8-bit indexing ((mode & 0x80) == 0): 5 B [asg_taid, total, mode, start, elements]
     *  16-bit indexing ((mode & 0x80) != 0): 7 B [asg_taid, total, mode, start_lo, start_hi, elem_lo, elem_hi] */
    out[0] = asg_taid;
    out[1] = total;
    out[2] = mode;
    if ((mode & 0x80u) == 0u) {
        out[3] = (uint8_t)(start & 0xffu);
        out[4] = (uint8_t)(elements & 0xffu);
        return 5u;
    }
    out[3] = (uint8_t)(start & 0xffu);
    out[4] = (uint8_t)((start >> 8) & 0xffu);
    out[5] = (uint8_t)(elements & 0xffu);
    out[6] = (uint8_t)((elements >> 8) & 0xffu);
    return 7u;
}

static void handle_get_array(MqbBapState *st, uint8_t lsg, uint8_t fct,
                             const uint8_t *payload, uint16_t len)
{
    uint8_t asg_taid = (len >= 1) ? payload[0] : 0x00u;
    uint8_t mode     = (len >= 2) ? payload[1] : 0x00u;
    uint16_t start   = 0u;
    if ((mode & 0x80u) == 0u) {
        start = (len >= 3) ? payload[2] : 0u;
    } else if (len >= 4) {
        start = (uint16_t)(payload[2] | ((uint16_t)payload[3] << 8));
    }

    if (lsg == 0x27 && (fct == 0x10 || fct == 0x11 || fct == 0x12)) {
        /* Start-Stop reasons array (0x10..0x12) */
        uint8_t count = (st->ss_reason != 0) ? 1u : 0u;
        uint8_t rsp[12];
        uint16_t hlen = write_status_array_hdr(rsp, asg_taid, count, mode, start, count);
        uint16_t rlen = hlen;
        if (count > 0) {
            rsp[rlen++] = 0x01; /* pos 1 */
            rsp[rlen++] = st->ss_reason;
        }
        enqueue_bap_msg(st, lsg, MQB_BAP_OP_STATUS, fct, rsp, rlen);
        return;
    }

    if (lsg == 0x0D && fct == 0x24) {
        /* Personalization 3 user profiles: Driver 1, Driver 2, Guest */
        static const uint8_t kProfiles[] = {
            0x01, 8, 'D','r','i','v','e','r',' ','1',
            0x02, 8, 'D','r','i','v','e','r',' ','2',
            0x03, 5, 'G','u','e','s','t'
        };
        uint8_t rsp[7 + sizeof(kProfiles)];
        uint16_t hlen = write_status_array_hdr(rsp, asg_taid, 3, mode, start, 3);
        memcpy(rsp + hlen, kProfiles, sizeof(kProfiles));
        enqueue_bap_msg(st, lsg, MQB_BAP_OP_STATUS, fct, rsp,
                        (uint16_t)(hlen + sizeof(kProfiles)));
        return;
    }

    /* Generic empty StatusArray matching TAID & indexing width */
    uint8_t rsp[7];
    uint16_t hlen = write_status_array_hdr(rsp, asg_taid, 0, mode, start, 0);
    enqueue_bap_msg(st, lsg, MQB_BAP_OP_STATUS, fct, rsp, hlen);
}

static void dispatch_bap_msg(MqbBapState *st, uint8_t lsg, uint8_t op,
                             uint8_t fct, const uint8_t *payload, uint16_t len)
{
    const MqbLsgDesc *desc = find_lsg(lsg);
    if (!desc) {
        return;
    }

    /* BAP_Config / FunctionList / Heartbeat / GetAll */
    if (op == MQB_BAP_OP_GET || op == MQB_BAP_OP_RESET) {
        if (fct == 0x02) {
            send_lsg_handshake(st, desc, true);
            return;
        }
        if (fct == 0x03) {
            enqueue_bap_msg(st, lsg, MQB_BAP_OP_STATUS, 0x03, desc->flist, 8);
            return;
        }
        if (fct == 0x04) {
            uint8_t hb[1] = { 0x00 };
            enqueue_bap_msg(st, lsg, MQB_BAP_OP_STATUS, 0x04, hb, 1);
            return;
        }
        if (fct == 0x01) {
            /* Cache GetAll: send all stored properties for this LSG */
            for (uint16_t i = 0; i < st->prop_count; i++) {
                if (st->props[i].lsg == lsg) {
                    enqueue_bap_msg(st, lsg, MQB_BAP_OP_STATUS,
                                    st->props[i].fct, st->props[i].data,
                                    st->props[i].len);
                }
            }
            return;
        }
    }

    const MqbFctSpec *spec = find_fct_spec(lsg, fct);

    /* Special Method: LSG 0x0F FctID 0x11 Trip Reset (5532 0x5e278) */
    if (lsg == 0x0F && fct == 0x11 &&
        (op == MQB_BAP_OP_SETGET || op == MQB_BAP_OP_RESET)) {
        uint8_t mask = (len >= 1) ? payload[0] : 0x00u;
        if (mask & 0x02u) {
            memset(&st->trips[0], 0, sizeof(st->trips[0]));
            encode_trip_prop(st, 0, true);
        }
        if (mask & 0x04u) {
            memset(&st->trips[1], 0, sizeof(st->trips[1]));
            encode_trip_prop(st, 1, true);
        }
        if (mask & 0x08u) {
            memset(&st->trips[2], 0, sizeof(st->trips[2]));
            encode_trip_prop(st, 2, true);
        }
        enqueue_bap_msg(st, 0x0F, MQB_BAP_OP_STATUS, 0x11, &mask, 1);
        return;
    }

    /* Special Method: LSG 0x07 FctID 0x17 Factory Reset (5532 0x69e9e) */
    if (lsg == 0x07 && fct == 0x17 &&
        (op == MQB_BAP_OP_SETGET || op == MQB_BAP_OP_RESET)) {
        uint8_t ack[2] = { 0x00, 0x00 };
        if (len >= 2) {
            ack[0] = payload[0];
            ack[1] = payload[1];
        }
        populate_defaults(st);
        enqueue_bap_msg(st, 0x07, MQB_BAP_OP_STATUS, 0x17, ack, 2);
        return;
    }

    /* Special Property: LSG 0x13 FctID 0x11 Temperature Unit (5532 HMI 0xb2d64 ->
     * VIP 0x468c8 case 2 -> prop 0x000e -> LSG 0x13:0x11). Syncs OutdoorTemperature. */
    if (lsg == 0x13 && fct == 0x11 && op == MQB_BAP_OP_SETGET && len >= 1) {
        uint8_t u = (payload[0] != 0) ? 1u : 0u;
        st->temp_unit_f = u;
        set_prop(st, 0x13, 0x11, &u, 1);
        enqueue_bap_msg(st, 0x13, MQB_BAP_OP_STATUS, 0x11, &u, 1);
        encode_outside_temp_prop(st, true);
        return;
    }

    /* Special Property: LSG 0x11 Clock Date (0x10) / Time (0x11) SetGet (5532 0x62cfc) */
    if (lsg == 0x11 && (fct == 0x10 || fct == 0x11) &&
        op == MQB_BAP_OP_SETGET && len >= 3) {
        if (fct == 0x10) {
            st->clk_year_2k = payload[0];
            st->clk_month   = payload[1];
            st->clk_day     = payload[2];
        } else {
            st->clk_hour = payload[0];
            st->clk_min  = payload[1];
            st->clk_sec  = payload[2];
        }
        set_prop(st, 0x11, fct, payload, 3);
        enqueue_bap_msg(st, 0x11, MQB_BAP_OP_STATUS, fct, payload, 3);
        if (st->clock_cb) {
            st->clock_cb(st->clock_opaque, st->clk_year_2k, st->clk_month,
                         st->clk_day, st->clk_hour, st->clk_min, st->clk_sec);
        }
        return;
    }

    /* BAP Arrays */
    if (spec && spec->fcls == FCT_CLS_ARRAY) {
        if (op == MQB_BAP_OP_GET || op == MQB_BAP_OP_SETGET) {
            handle_get_array(st, lsg, fct, payload, len);
        }
        return;
    }

    /* Generic Methods (echo Result) */
    if (spec && spec->fcls == FCT_CLS_METHOD) {
        if (op == MQB_BAP_OP_SETGET || op == MQB_BAP_OP_RESET) {
            uint8_t rlen = spec->rx_len;
            uint8_t rbuf[MQB_BAP_MAX_PROP_LEN];
            memset(rbuf, 0, sizeof(rbuf));
            if (len > 0 && payload) {
                uint16_t cp = len < rlen ? len : rlen;
                memcpy(rbuf, payload, cp);
            }
            enqueue_bap_msg(st, lsg, MQB_BAP_OP_STATUS, fct, rbuf, rlen);
        }
        return;
    }

    /* Generic Properties: Get / SetGet */
    if (op == MQB_BAP_OP_GET) {
        MqbBapPropEntry *p = find_prop(st, lsg, fct);
        if (p) {
            enqueue_bap_msg(st, lsg, MQB_BAP_OP_STATUS, fct, p->data, p->len);
        } else if (spec) {
            uint8_t z[MQB_BAP_MAX_PROP_LEN];
            memset(z, 0, sizeof(z));
            enqueue_bap_msg(st, lsg, MQB_BAP_OP_STATUS, fct, z, spec->rx_len);
        }
        return;
    }

    if (op == MQB_BAP_OP_SETGET || op == MQB_BAP_OP_STATUS_ACK) {
        uint8_t store_len = spec ? spec->rx_len
                                 : (uint8_t)(len > MQB_BAP_MAX_PROP_LEN
                                                 ? MQB_BAP_MAX_PROP_LEN : len);
        uint8_t buf[MQB_BAP_MAX_PROP_LEN];
        memset(buf, 0, sizeof(buf));
        if (len > 0 && payload) {
            uint16_t cp = len < store_len ? len : store_len;
            memcpy(buf, payload, cp);
        }
        set_prop(st, lsg, fct, buf, store_len);
        enqueue_bap_msg(st, lsg, MQB_BAP_OP_STATUS, fct, buf, store_len);
    }
}

static MqbBapRxSlot *find_rx_slot(MqbBapState *st, uint8_t lsg, uint8_t ch)
{
    for (int i = 0; i < MQB_BAP_RX_SLOTS; i++) {
        if (st->rx_slots[i].active && st->rx_slots[i].lsg == lsg &&
            st->rx_slots[i].ch == ch) {
            return &st->rx_slots[i];
        }
    }
    return NULL;
}

bool mqb_bap_on_can_tx(MqbBapState *st, uint32_t can_id,
                       const uint8_t *data, uint8_t dlc)
{
    /* Match ASG TX IDs 0x1733xx00 for our 24 managed LSGs */
    if ((can_id & 0xffff00ffu) != 0x17330000u) {
        return false;
    }
    uint8_t lsg = (uint8_t)((can_id >> 8) & 0xffu);
    if (!find_lsg(lsg)) {
        return false;
    }
    if (!data || dlc < 2u) {
        return true;
    }
    if (dlc > 8u) {
        dlc = 8u;
    }

    uint8_t b0 = data[0];
    if ((b0 & 0x80u) == 0u) {
        /* Single-frame BAP */
        uint8_t op  = (uint8_t)((b0 >> 4) & 0x07u);
        uint8_t hdr_lsg = (uint8_t)(((b0 & 0x0fu) << 2) | ((data[1] >> 6) & 0x03u));
        uint8_t fct = (uint8_t)(data[1] & 0x3fu);
        if (hdr_lsg != lsg) {
            return true;
        }
        dispatch_bap_msg(st, lsg, op, fct, data + 2, (uint16_t)(dlc - 2u));
        return true;
    }

    uint8_t ch = (uint8_t)((b0 >> 4) & 0x03u);

    if ((b0 & 0xc0u) == 0x80u) {
        /* Segmented start frame: 12-bit length = BAP payload_len */
        MqbBapRxSlot *existing = find_rx_slot(st, lsg, ch);
        if (existing) {
            existing->active = false;
        }
        if (dlc < 4u) {
            return true;
        }
        uint16_t plen = (uint16_t)(((uint16_t)(b0 & 0x0fu) << 8) | data[1]);
        if (plen == 0u || plen > MQB_BAP_MAX_PROP_LEN) {
            return true;
        }
        uint8_t h0 = data[2];
        uint8_t h1 = data[3];
        uint8_t hdr_lsg = (uint8_t)(((h0 & 0x0fu) << 2) | ((h1 >> 6) & 0x03u));
        if (hdr_lsg != lsg) {
            return true;
        }

        MqbBapRxSlot *slot = NULL;
        for (int i = 0; i < MQB_BAP_RX_SLOTS; i++) {
            if (!st->rx_slots[i].active) {
                slot = &st->rx_slots[i];
                break;
            }
        }
        if (!slot) {
            slot = &st->rx_slots[st->rx_rr % MQB_BAP_RX_SLOTS];
            st->rx_rr++;
        }

        memset(slot, 0, sizeof(*slot));
        slot->active = true;
        slot->lsg = lsg;
        slot->ch = ch;
        slot->op = (uint8_t)((h0 >> 4) & 0x07u);
        slot->fct = (uint8_t)(h1 & 0x3fu);
        slot->expected_len = plen;
        slot->next_seq = 0;

        uint16_t take = (uint16_t)(dlc - 4u);
        if (take > plen) {
            take = plen;
        }
        if (take > 0u) {
            memcpy(slot->buf, data + 4, take);
        }
        slot->received = take;
        if (slot->received == slot->expected_len) {
            slot->active = false;
            dispatch_bap_msg(st, slot->lsg, slot->op, slot->fct,
                             slot->buf, slot->expected_len);
        }
        return true;
    }

    /* Segmented continuation frame (0xC0..0xFF) */
    MqbBapRxSlot *slot = find_rx_slot(st, lsg, ch);
    if (!slot) {
        return true;
    }
    uint8_t seq = (uint8_t)(b0 & 0x0fu);
    if (seq != slot->next_seq || dlc < 2u) {
        slot->active = false;
        return true;
    }
    slot->next_seq = (uint8_t)((slot->next_seq + 1u) & 0x0fu);

    uint16_t rem = (uint16_t)(slot->expected_len - slot->received);
    uint16_t take = (uint16_t)(dlc - 1u);
    if (take > rem) {
        take = rem;
    }
    memcpy(slot->buf + slot->received, data + 1, take);
    slot->received = (uint16_t)(slot->received + take);

    if (slot->received == slot->expected_len) {
        slot->active = false;
        dispatch_bap_msg(st, slot->lsg, slot->op, slot->fct,
                         slot->buf, slot->expected_len);
    }
    return true;
}

int mqb_bap_drain_outbox(MqbBapState *st, int max_frames)
{
    int sent = 0;
    while (sent < max_frames && st->outbox_count > 0) {
        MqbBapCanFrame f = st->outbox[st->outbox_head];
        st->outbox_head = (uint16_t)((st->outbox_head + 1u) % MQB_BAP_OUTBOX_CAP);
        st->outbox_count--;
        if (st->send_cb) {
            st->send_cb(st->send_opaque, f.can_id, f.data, f.dlc);
        }
        sent++;
    }
    return sent;
}

void mqb_bap_tick_500ms(MqbBapState *st, uint16_t speed_kmh,
                        uint16_t rpm, int8_t ext_temp_c)
{
    (void)ext_temp_c;
    if (!st->live_drive) {
        return;
    }

    /* Distance covered in 500 ms: meters = speed_kmh * 500 / 3600 = speed * 5 / 36 */
    uint32_t dm = ((uint32_t)speed_kmh * 5u + 18u) / 36u;
    uint16_t inst_cons = (rpm > 0)
        ? (uint16_t)(45u + (rpm / 100u) + (speed_kmh / 10u))
        : 0u; /* 0.1 L/100km */

    for (uint8_t b = 0; b < 3u; b++) {
        MqbBapTripBank *t = &st->trips[b];
        t->frac_m += dm;
        while (t->frac_m >= 100u) {
            t->frac_m -= 100u;
            t->dist_km10++;
        }
        if (speed_kmh > 0 || rpm > 0) {
            t->frac_ms += 500u;
            if (t->frac_ms >= 60000u) {
                t->frac_ms -= 60000u;
                t->time_min++;
            }
            if (t->time_min > 0) {
                uint32_t spd10 = (t->dist_km10 * 60u) / t->time_min;
                t->avg_spd_kmh10 = (spd10 > 65000u) ? 65000u : (uint16_t)spd10;
            } else {
                t->avg_spd_kmh10 = (uint16_t)(speed_kmh * 10u);
            }
            if (inst_cons > 0) {
                t->avg_cons_10 = (uint16_t)((t->avg_cons_10 * 7u + inst_cons + 4u) / 8u);
            }
        }
    }

    st->range_m_used += dm;
    if (st->range_m_used >= 1000u) {
        uint32_t km_dec = st->range_m_used / 1000u;
        st->range_m_used %= 1000u;
        if (st->range_km > km_dec) {
            st->range_km = (uint16_t)(st->range_km - km_dec);
        } else {
            st->range_km = 0;
        }
    }

    /* Emit live updates every 2s (4 * 500ms) */
    st->live_tick_div++;
    if (st->live_tick_div >= 4u) {
        st->live_tick_div = 0;
        uint8_t cur_cons[6] = {
            (uint8_t)(inst_cons & 0xffu),
            (uint8_t)((inst_cons >> 8) & 0xffu),
            0x00, 0xFF, 0xFF, 0x00
        };
        set_prop(st, 0x0F, 0x15, cur_cons, 6);
        enqueue_bap_msg(st, 0x0F, MQB_BAP_OP_STATUS, 0x15, cur_cons, 6);
        encode_range_prop(st, true);
        encode_trip_prop(st, 0, true);
        encode_trip_prop(st, 1, true);
        encode_trip_prop(st, 2, true);
    }
}

void mqb_bap_set_range(MqbBapState *st, uint16_t range_km)
{
    st->range_km = range_km;
    st->range_m_used = 0;
    encode_range_prop(st, true);
}

void mqb_bap_set_trip(MqbBapState *st, uint8_t bank, uint32_t dist_km10,
                      uint32_t time_min, uint16_t avg_spd_kmh10,
                      uint16_t cons_10)
{
    if (bank >= 3u) {
        return;
    }
    st->trips[bank].dist_km10 = dist_km10;
    st->trips[bank].time_min = time_min;
    st->trips[bank].avg_spd_kmh10 = avg_spd_kmh10;
    st->trips[bank].avg_cons_10 = cons_10;
    st->trips[bank].frac_m = 0;
    st->trips[bank].frac_ms = 0;
    encode_trip_prop(st, bank, true);
}

void mqb_bap_set_live_drive(MqbBapState *st, bool enable)
{
    st->live_drive = enable;
    st->live_tick_div = 0;
}

void mqb_bap_set_outside_temp(MqbBapState *st, int8_t ext_temp_c,
                              uint8_t temp_unit_f)
{
    st->ext_temp_c = ext_temp_c;
    st->temp_unit_f = temp_unit_f ? 1u : 0u;
    encode_outside_temp_prop(st, true);
}

static bool streq_ci(const char *a, const char *b)
{
    while (*a && *b) {
        char ca = (*a >= 'A' && *a <= 'Z') ? (char)(*a - 'A' + 'a') : *a;
        char cb = (*b >= 'A' && *b <= 'Z') ? (char)(*b - 'A' + 'a') : *b;
        if (ca != cb) {
            return false;
        }
        a++;
        b++;
    }
    return *a == '\0' && *b == '\0';
}

bool mqb_bap_set_warning_preset(MqbBapState *st, const char *preset)
{
    /* Note: stock 5532 / 8.5.9.9 MQB VIP only decodes LSG 0x07 FctID 0x0F/0x17
     * (Factory Reset) and HMI has no Vehicle Status fault-list page. Retained
     * on LSG 0x07:0x10 for custom VIP/HMI experimentation without touching
     * LSG 0x0E (Exterior Mirrors). */
    uint8_t w[6] = {0};
    if (!preset) {
        return false;
    }
    if (streq_ci(preset, "none")) {
        st->warn_preset = 0;
        st->tpms_status = 0;
    } else if (streq_ci(preset, "low_fuel")) {
        st->warn_preset = 1;
        w[0] = 0x01; w[1] = 0x01;
    } else if (streq_ci(preset, "washer")) {
        st->warn_preset = 2;
        w[0] = 0x01; w[2] = 0x02;
    } else if (streq_ci(preset, "tpms")) {
        st->warn_preset = 3;
        w[0] = 0x01; w[3] = 0x04;
        st->tpms_status = 1;
    } else if (streq_ci(preset, "bulb")) {
        st->warn_preset = 4;
        w[0] = 0x01; w[4] = 0x08;
    } else if (streq_ci(preset, "oil")) {
        st->warn_preset = 5;
        w[0] = 0x02; w[5] = 0x10;
    } else {
        return false;
    }
    set_prop(st, 0x07, 0x10, w, 6);
    enqueue_bap_msg(st, 0x07, MQB_BAP_OP_STATUS, 0x10, w, 6);
    return true;
}

void mqb_bap_set_start_stop(MqbBapState *st, uint8_t state, uint8_t reason)
{
    if (state > 12u) {
        state = 12u;
    }
    st->ss_state = state;
    st->ss_reason = reason;
    set_prop(st, 0x27, 0x13, &state, 1);
    enqueue_bap_msg(st, 0x27, MQB_BAP_OP_STATUS, 0x13, &state, 1);

    /* Notify RH850 array manager via ChangedArray (op=5, 5532 0x6a646 -> 0x6df9e)
     * so VIP fetches the updated Start-Stop reason array with GetArray. */
    uint8_t chg[4] = { 0x00, 0x00, 0x00, (uint8_t)(reason ? 1u : 0u) };
    enqueue_bap_msg(st, 0x27, MQB_BAP_OP_STATUS_ACK, 0x10, chg, sizeof(chg));
    enqueue_bap_msg(st, 0x27, MQB_BAP_OP_STATUS_ACK, 0x11, chg, sizeof(chg));
    enqueue_bap_msg(st, 0x27, MQB_BAP_OP_STATUS_ACK, 0x12, chg, sizeof(chg));
}

void mqb_bap_set_tpms(MqbBapState *st, uint8_t status)
{
    /* Note: LSG 0x0E is Exterior Mirrors (not TPMS), and stock 5532/8.5.9.9
     * HMI has no TPMS warning banner (only the TPMS SET store-pressure button). */
    st->tpms_status = (uint8_t)(status & 0x07u);
}

void mqb_bap_set_service(MqbBapState *st, uint16_t oil_km, uint16_t oil_days,
                         uint16_t insp_km, uint16_t insp_days)
{
    encode_service_props(st, oil_km, oil_days, insp_km, insp_days, true);
}

void mqb_bap_set_climate(MqbBapState *st, uint8_t fl_c2, uint8_t fr_c2,
                         uint8_t fan, uint8_t flags,
                         uint8_t seat_l, uint8_t seat_r)
{
    encode_climate_props(st, fl_c2, fr_c2, fan, flags, seat_l, seat_r, true);
}

void mqb_bap_set_fpa(MqbBapState *st, uint8_t mode)
{
    uint8_t m1[1] = { mode };
    uint8_t m2[2] = { mode, 0x00 };
    set_prop(st, 0x17, 0x11, m1, 1);
    set_prop(st, 0x17, 0x12, m2, 2);
    enqueue_bap_msg(st, 0x17, MQB_BAP_OP_STATUS, 0x11, m1, 1);
    enqueue_bap_msg(st, 0x17, MQB_BAP_OP_STATUS, 0x12, m2, 2);
}
