/*
 * Renesas RH850/F1L Minimal Board Peripherals (PORT, RSCAN0, RIIC0, ADCA0,
 * TAUD0/TAUB0/TAUJ0, WDTA0)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_RH850_F1L_PERIPH_H
#define HW_RH850_F1L_PERIPH_H

#include "hw/core/sysbus.h"
#include "qom/object.h"
#include "qemu/main-loop.h"
#include "qemu/timer.h"

#define TYPE_RH850_F1L_PORT   "rh850-f1l-port"
#define TYPE_RH850_F1L_PERIPH "rh850-f1l-periph"

OBJECT_DECLARE_SIMPLE_TYPE(RH850F1LPortState, RH850_F1L_PORT)
OBJECT_DECLARE_SIMPLE_TYPE(RH850F1LPeriphState, RH850_F1L_PERIPH)

#define RH850_F1L_PORT_BASE   0xffc10000u
#define RH850_F1L_PORT_SIZE   0x5000u
#define RH850_F1L_PORT_GROUPS 32

#define RH850_F1L_RSCAN0_BASE 0xffd00000u
#define RH850_F1L_RSCAN0_SIZE 0x2000u
#define RH850_F1L_RIIC0_BASE  0xffca0000u
#define RH850_F1L_RIIC0_SIZE  0x100u
#define RH850_F1L_ADCA0_BASE  0xfff20000u
#define RH850_F1L_ADCA0_SIZE  0x500u
#define RH850_F1L_TAUD0_BASE  0xffe20000u
#define RH850_F1L_TAUD0_SIZE  0x1000u
#define RH850_F1L_TAUB0_BASE  0xffe30000u
#define RH850_F1L_TAUB0_SIZE  0x1000u
#define RH850_F1L_TAUJ0_BASE  0xffe50000u
#define RH850_F1L_TAUJ0_SIZE  0x2000u
#define RH850_F1L_WDTA0_BASE  0xffed0000u
#define RH850_F1L_WDTA0_SIZE  0x100u
#define RH850_F1L_RLIN3_BASE  0xffcf0000u
#define RH850_F1L_RLIN3_SIZE  0x400u

#define RH850_F1L_INTP_VOLA_IRQ   6   /* P10_9  (volume encoder A, both edges) */
#define RH850_F1L_INTP_VOLB_IRQ   7   /* P10_10 (volume encoder B, both edges) */
#define RH850_F1L_INTP_PWR_IRQ    31  /* P0_6   (power button, falling edge) */
#define RH850_F1L_INTP_KL30_IRQ   35  /* P8_0   (KL30 battery OK, falling edge) */
#define RH850_F1L_INTP9_IRQ       141
#define RH850_F1L_RSCAN_RXF_IRQ   15
#define RH850_F1L_RSCAN_TX_IRQ    18  /* INTRCAN0TRX */
#define RH850_F1L_RLIN30_RX_IRQ   27  /* INTUR0R (RLIN30 EOL UART RX) */
#define RH850_F1L_RIIC0_TI_IRQ    68  /* INTRIIC0TI  (0x19f2e -> 0x195fa) */
#define RH850_F1L_RIIC0_TE_IRQ    69  /* INTRIIC0TEI (0x19fb2 -> 0x19644) */
#define RH850_F1L_RIIC0_RI_IRQ    70  /* INTRIIC0RI  (0x1a036 -> 0x197d4) */
#define RH850_F1L_RIIC0_EE_IRQ    71  /* INTRIIC0EE  (0x1a0ba -> 0x196f0) */

#define RH850_F1L_RLIN_RX_FIFO_CAP 256
#define RH850_F1L_TUNER_PRESETS    8

typedef struct RH850F1LTunerStation {
    uint16_t freq;
    uint8_t  band;
    uint8_t  signal;
    uint8_t  rds_ps[8];
} RH850F1LTunerStation;

typedef struct RH850F1LCanFrame {
    uint32_t id;
    uint32_t ptr;
    uint32_t df0;
    uint32_t df1;
} RH850F1LCanFrame;

#define RH850_F1L_RSCAN_FIFO_DEPTH 256

typedef void (*RH850F1LCanTxCb)(void *opaque, uint32_t can_id,
                                const uint8_t *data, uint8_t dlc);

struct RH850F1LPortState {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    qemu_irq intp9_irq;
    qemu_irq intp_pwr_irq;
    qemu_irq intp_kl30_irq;
    qemu_irq intp_vol_a_irq;
    qemu_irq intp_vol_b_irq;
    qemu_irq srq_out;
    qemu_irq rev_out;

    uint16_t regs[RH850_F1L_PORT_SIZE / 2];
    uint16_t input_mask[RH850_F1L_PORT_GROUPS];
    uint16_t input_val[RH850_F1L_PORT_GROUPS];
    bool last_srq_level;
    bool last_rev_level;
    bool last_cs_level;
    bool last_pwr_level;
    bool last_kl30_level;
    bool last_vol_a_level;
    bool last_vol_b_level;

    QEMUTimer *vol_timer;
    int32_t vol_pending_steps;
    int8_t vol_cur_dir;
    bool vol_mid_phase;
};

struct RH850F1LPeriphState {
    SysBusDevice parent_obj;

    MemoryRegion rscan_mmio;
    MemoryRegion riic_mmio;
    MemoryRegion adca_mmio;
    MemoryRegion taud_mmio;
    MemoryRegion taub_mmio;
    MemoryRegion tauj_mmio;
    MemoryRegion wdta_mmio;
    MemoryRegion rlin_mmio;

    qemu_irq rscan_rxf_irq;
    qemu_irq rscan_tx_irq;
    qemu_irq riic_ee_irq;
    qemu_irq riic_ri_irq;
    qemu_irq riic_ti_irq;
    qemu_irq riic_te_irq;
    qemu_irq rlin0_rx_irq;

    /* RSCAN0 */
    uint32_t rscan_regs[RH850_F1L_RSCAN0_SIZE / 4];
    RH850F1LCanFrame rscan_fifo[RH850_F1L_RSCAN_FIFO_DEPTH];
    uint32_t rscan_fifo_head;
    uint32_t rscan_fifo_count;
    RH850F1LCanTxCb rscan_tx_cb;
    void *rscan_tx_opaque;

    /* RIIC0 + virtual SAF775x/TEF6638 tuner responder */
    uint32_t riic_regs[RH850_F1L_RIIC0_SIZE / 4];
    QEMUBH *riic_bh;
    bool riic_awaiting_addr;
    bool riic_read_mode;
    bool riic_rx_dummy;
    uint8_t riic_pending_irq_mask; /* bit0=EE, bit1=RI, bit2=TI, bit3=TE */
    uint8_t riic_cur_addr;
    uint8_t riic_tx_buf[48];
    uint8_t riic_tx_len;
    uint8_t riic_rx_buf[32];
    uint8_t riic_rx_pos;
    uint8_t riic_rx_len;
    uint16_t tuner_freq;        /* last simulated/configured station freq */
    uint8_t tuner_band;
    uint8_t tuner_signal;
    uint8_t tuner_rds_ps[8];
    uint16_t tuner_tuned_freq;  /* freq last tuned by RH850 via I2C */
    uint8_t tuner_tuned_band;
    uint8_t tuner_rds_seg;      /* rotating Group 0A PS segment 0..3 */
    RH850F1LTunerStation tuner_stations[RH850_F1L_TUNER_PRESETS];
    uint8_t tuner_station_count;

    /* ADCA0, TAU, WDTA0, RLIN3 */
    uint32_t adca_regs[RH850_F1L_ADCA0_SIZE / 4];
    uint16_t adca_ch[16];
    uint16_t taud_regs[RH850_F1L_TAUD0_SIZE / 2];
    uint16_t taub_regs[RH850_F1L_TAUB0_SIZE / 2];
    uint32_t tauj_regs[RH850_F1L_TAUJ0_SIZE / 4];
    uint32_t wdta_regs[RH850_F1L_WDTA0_SIZE / 4];
    uint8_t rlin_regs[RH850_F1L_RLIN3_SIZE];
    bool rlin0_rx_valid;
    QEMUTimer *rlin0_rx_timer;
    uint8_t rlin0_rx_fifo[RH850_F1L_RLIN_RX_FIFO_CAP];
    uint16_t rlin0_rx_head;
    uint16_t rlin0_rx_count;
};

void rh850_f1l_port_set_input(DeviceState *dev, int group, int bit, bool level);
void rh850_f1l_port_queue_vol_steps(DeviceState *dev, int8_t steps);
bool rh850_f1l_rscan_inject_frame(DeviceState *dev, uint32_t can_id,
                                  const uint8_t *data, uint8_t dlc);
void rh850_f1l_rscan_set_tx_cb(DeviceState *dev, RH850F1LCanTxCb cb,
                               void *opaque);
void rh850_f1l_adca_set_channel(DeviceState *dev, uint8_t ch, uint16_t counts);
void rh850_f1l_tuner_set(DeviceState *dev, uint16_t freq, uint8_t band,
                         uint8_t signal, const uint8_t rds_ps[8]);
void rh850_f1l_rlin_inject_rx(DeviceState *dev, uint8_t ch,
                              const uint8_t *data, size_t len);

#endif /* HW_RH850_F1L_PERIPH_H */
