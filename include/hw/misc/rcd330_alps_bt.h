/*
 * Virtual ALPS C210 Bluetooth module on i.MX6 UART5 (/dev/ttymxc4)
 * for VW / Visteon RCD 330 system emulation.
 *
 * This code is licensed under the GPL, version 2 or later.
 */

#ifndef HW_MISC_RCD330_ALPS_BT_H
#define HW_MISC_RCD330_ALPS_BT_H

#include "chardev/char.h"
#include "hw/core/qdev.h"

#define TYPE_CHARDEV_RCD330_ALPS_BT "chardev-rcd330-alps-bt"

void rcd330_alps_bt_process_ctl(Chardev *chr, const char *line, GString *reply);
void rcd330_alps_bt_set_reset(Chardev *chr, bool asserted);
void rcd330_vip_set_alps_bt(DeviceState *vip, Chardev *bt);

#endif /* HW_MISC_RCD330_ALPS_BT_H */
