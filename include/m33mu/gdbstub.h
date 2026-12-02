/* m33mu -- an ARMv8-M Emulator
 *
 * Copyright (C) 2025  Daniele Lacamera <root@danielinux.net>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as published
 * by the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU Affero General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 */

#ifndef M33MU_GDBSTUB_H
#define M33MU_GDBSTUB_H

#include "m33mu/types.h"
#include "m33mu/cpu.h"
#include "m33mu/memmap.h"

struct mm_flash_timing;

struct mm_gdb_stub {
    int listen_fd;
    int client_fd;
    mm_bool connected;
    mm_bool to_interrupt;
    mm_bool running;
    mm_bool step_pending;
    mm_bool alive;
    mm_bool request_reset;
    mm_bool request_quit;
    mm_bool reverse_exec;
    mm_u64 fault_clocks[16];
    mm_u8 fault_clock_count;
    struct {
        mm_u32 addr;
        mm_u32 addr_alias;
        mm_u8 len;
        mm_u8 orig[4];
        mm_bool valid;
        mm_bool alias_valid;
    } breakpoints[16];
    mm_bool rearm_valid;
    mm_u32 rearm_addr;
    char exec_path[256];
    char cpu_name[64];
    /* Test-harness monitor commands (docs/gdb-monitor.md). The run loop
     * points vcycles at the current run's counter, adds it to vtime_base
     * at each reset, and keeps cpu_hz current. */
    mm_u64 *vcycles;
    mm_u64 vtime_base;
    mm_u64 cpu_hz;
    mm_bool run_deadline_set;
    mm_u64 run_deadline;
    mm_bool request_power_cycle;
    /* lockups since the start (`monitor lockup`): the run loop counts them,
     * keeps whether the core is locked up now and where it was */
    mm_u32 lockups;
    mm_bool locked;
    mm_u32 lockup_pc;
    const struct mm_flash_timing *flash_timing;
};

void mm_gdb_stub_init(struct mm_gdb_stub *stub);
mm_bool mm_gdb_stub_start(struct mm_gdb_stub *stub, int port);
mm_bool mm_gdb_stub_wait_client(struct mm_gdb_stub *stub);
mm_bool mm_gdb_stub_wait_client_blocking(struct mm_gdb_stub *stub);
void mm_gdb_stub_notify_stop(struct mm_gdb_stub *stub, int sig);
void mm_gdb_stub_close(struct mm_gdb_stub *stub);
void mm_gdb_stub_handle(struct mm_gdb_stub *stub, struct mm_cpu *cpu, struct mm_memmap *map);
mm_bool mm_gdb_stub_should_run(const struct mm_gdb_stub *stub);
/* MM_TRUE while something needs instruction-by-instruction execution:
 * breakpoints, a step, reverse execution, fault clocks. Otherwise the run
 * loop may use its translation-block fast path under a debugger too. */
mm_bool mm_gdb_stub_needs_precise(const struct mm_gdb_stub *stub);
mm_bool mm_gdb_stub_should_step(const struct mm_gdb_stub *stub);
mm_bool mm_gdb_stub_is_reverse(const struct mm_gdb_stub *stub);
mm_bool mm_gdb_stub_breakpoint_hit(const struct mm_gdb_stub *stub, mm_u32 pc);
void mm_gdb_stub_set_exec_path(struct mm_gdb_stub *stub, const char *path);
void mm_gdb_stub_maybe_rearm(struct mm_gdb_stub *stub, struct mm_memmap *map, enum mm_sec_state sec, mm_u32 pc);
mm_bool mm_gdb_stub_poll(struct mm_gdb_stub *stub, int timeout_ms);
void mm_gdb_stub_set_cpu_name(struct mm_gdb_stub *stub, const char *name);
mm_bool mm_gdb_stub_take_reset(struct mm_gdb_stub *stub);
mm_bool mm_gdb_stub_take_quit(struct mm_gdb_stub *stub);
mm_bool mm_gdb_stub_take_power_cycle(struct mm_gdb_stub *stub);
/* Virtual cycles since start, across resets. */
mm_u64 mm_gdb_stub_vtime(const struct mm_gdb_stub *stub);
/* Cycles left before the `monitor run-for` deadline, or (mm_u64)-1 when
 * none is set. */
mm_u64 mm_gdb_stub_cycles_to_deadline(const struct mm_gdb_stub *stub);
/* MM_TRUE once when the deadline is reached; clears it. */
mm_bool mm_gdb_stub_take_deadline(struct mm_gdb_stub *stub);

/* Monitor commands of the target's device models (docs/gdb-monitor.md).
 * `cmd` comes without "monitor ".  Returns 0 when it is not the hook's
 * command, 1 when it ran (out: reply lines, may be empty), -1 when it failed
 * (out: the reason, without "error: "). */
typedef int (*mm_gdb_monitor_hook_fn)(const char *cmd, char *out, size_t out_len);
void mm_gdb_set_monitor_hook(mm_gdb_monitor_hook_fn fn);
/* the target's board models at `monitor power-cycle` (0: none) */
typedef void (*mm_gdb_power_cycle_hook_fn)(void);
void mm_gdb_set_power_cycle_hook(mm_gdb_power_cycle_hook_fn fn);
void mm_gdb_run_power_cycle_hook(void);

#endif /* M33MU_GDBSTUB_H */
