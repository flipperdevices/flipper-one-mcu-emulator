/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_BOOTROM_H
#define M33MU_CPU_RP2350_BOOTROM_H

#include <stddef.h>
#include "m33mu/types.h"
#include "m33mu/cpu.h"
#include "m33mu/memmap.h"

mm_bool mm_rp2350_bootrom_read(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 *value_out);
mm_bool mm_rp2350_bootrom_write(void *opaque, mm_u32 offset, mm_u32 size_bytes, mm_u32 value);
mm_bool mm_rp2350_bootrom_handle(struct mm_cpu *cpu, struct mm_memmap *map);
/* At a reset: MM_TRUE when the last reboot() asked for BOOTSEL; the core then
 * starts at mm_rp2350_bootsel_park_pc() and waits there. */
mm_bool mm_rp2350_bootsel_take(void);
mm_u32 mm_rp2350_bootsel_park_pc(void);
/* the `bootsel` monitor command */
void mm_rp2350_bootsel_state(char *out, size_t out_len);

#endif /* M33MU_CPU_RP2350_BOOTROM_H */
