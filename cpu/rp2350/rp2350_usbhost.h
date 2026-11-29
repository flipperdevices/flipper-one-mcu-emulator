/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_USBHOST_H
#define M33MU_CPU_RP2350_USBHOST_H

#include <stddef.h>
#include "m33mu/types.h"
#include "m33mu/usbdev.h"

/* A USB host inside the emulator (a PC on the other end of the cable) for
 * the RP2350 USB device controller: it enumerates the device and talks CDC
 * ACM; off unless M33MU_USBHOST is set.  See rp2350_usbhost.c. */
void mm_rp2350_usbhost_attach(const struct mm_usbdev_ops *ops, void *opaque);
void mm_rp2350_usbhost_stats(void);
/* USB2.0_SEL from the Main Expander model (after the I2C devices attach) */
void mm_rp2350_usbhost_attach_expander(void);
/* from the controller model: its pull-up, and a buffer the firmware armed */
void mm_rp2350_usbhost_pullup(mm_bool on);
void mm_rp2350_usbhost_kick(void);
/* The `usb` monitor command; MM_FALSE when off. */
int mm_rp2350_usbhost_monitor(const char *args, char *out, size_t out_len);

#endif /* M33MU_CPU_RP2350_USBHOST_H */
