/*
 * Renesas RH850/F1L FACI DataFlash Controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_RH850_F1L_FACI_H
#define HW_RH850_F1L_FACI_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_RH850_F1L_FACI "rh850-f1l-faci"
OBJECT_DECLARE_SIMPLE_TYPE(RH850F1LFaciState, RH850_F1L_FACI)

#define RH850_F1L_FACI_CTRL_BASE    0xffa10000u
#define RH850_F1L_FACI_CTRL_SIZE    0x00000100u
#define RH850_F1L_FACI_FCURAM_BASE  0xffa12000u
#define RH850_F1L_FACI_FCURAM_SIZE  0x00004000u
#define RH850_F1L_FACI_CMD_BASE     0xffa20000u
#define RH850_F1L_FACI_CMD_SIZE     0x00001000u
#define RH850_F1L_FACI_ECC_BASE     0xffc62c00u
#define RH850_F1L_FACI_ECC_SIZE     0x00000100u
#define RH850_F1L_FACI_BFL_BASE     0xffc59000u
#define RH850_F1L_FACI_BFL_SIZE     0x00002000u
#define RH850_F1L_FACI_PRD_BASE     0xffcd0000u
#define RH850_F1L_FACI_PRD_SIZE     0x00000100u
#define RH850_F1L_BFLASH_BASE       0x00010000u
#define RH850_F1L_BFLASH_SIZE       0x00008000u

struct RH850F1LFaciState {
    SysBusDevice parent_obj;

    MemoryRegion mmio_ctrl;   /* 0xFFA10000 (0x100) */
    MemoryRegion mmio_fcuram; /* 0xFFA12000 (0x4000) */
    MemoryRegion mmio_cmd;    /* 0xFFA20000 (0x1000) */
    MemoryRegion mmio_ecc;    /* 0xFFC62C00 (0x100) */
    MemoryRegion mmio_bfl;    /* 0xFFC59000 (0x2000) */
    MemoryRegion bflash_rom;  /* 0x00010000 (0x8000, enabled when BFLSEL=1) */
    MemoryRegion prd_rom;     /* 0xFFCD0000 (0x100, permanent silicon ID) */

    uint8_t *dflash_buf;
    size_t dflash_size;
    char *dflash_path;

    uint8_t fastat;
    uint8_t bflsel;
    uint8_t bfl_cfg;
    uint32_t fsaddr;
    uint32_t feaddr;
    uint16_t fcurame;
    uint16_t fpckar;
    uint32_t fstatr;
    uint16_t fentryr;
    uint32_t fbcstat;
    uint32_t fpsaddr;

    /* Command sequencer state */
    uint8_t pending_cmd;
    bool prog_count_set;
    uint16_t prog_words_left;
    uint16_t prog_words_idx;
    uint16_t prog_buf[16];
};

void rh850_f1l_faci_set_dflash(DeviceState *dev, uint8_t *buf, size_t size,
                               const char *backing_path);

#endif
