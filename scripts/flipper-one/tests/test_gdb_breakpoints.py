"""GDB software breakpoints (src/gdbstub.c) on a function whose previous
instruction is 32-bit: the breakpoint goes exactly at the address asked, the
core stops with PC there, and after the breakpoint is removed the function
runs from its first instruction (the system keeps working).

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -v

Needs the firmware's ELF next to the UF2 for the symbol address.
"""

import os
import struct
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")
ELF = os.path.join(BUILD, "flipperone-mcu-firmware.elf") if BUILD else None
FUNC = "furi_event_loop_timer_start"


def elf_symbol(path, name):
    """Address of a function symbol in an ELF32 little-endian file (Thumb bit cleared)."""
    with open(path, "rb") as f:
        data = f.read()
    shoff, = struct.unpack_from("<I", data, 0x20)
    shentsize, shnum = struct.unpack_from("<HH", data, 0x2E)
    sections = [struct.unpack_from("<IIIIIIIIII", data, shoff + i * shentsize) for i in range(shnum)]
    for sh in sections:
        if sh[1] != 2:  # SHT_SYMTAB
            continue
        strtab = sections[sh[6]]
        for off in range(sh[4], sh[4] + sh[5], 16):
            st_name, st_value = struct.unpack_from("<II", data, off)
            end = data.index(b"\0", strtab[4] + st_name)
            if data[strtab[4] + st_name:end].decode() == name:
                return st_value & ~1
    raise KeyError(name)


def is_32bit_prefix(halfword):
    return (halfword >> 11) in (0x1D, 0x1E, 0x1F)


@unittest.skipUnless(BUILD and os.path.exists(ELF or ""), "set F1EMU_BUILD to a firmware build dir with the ELF")
class SoftwareBreakpointTest(unittest.TestCase):
    def setUp(self):
        self.addr = elf_symbol(ELF, FUNC)
        self.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                            os.path.join(BUILD, "partition_table.uf2"),
                            env={"M33MU_I2C1_MASTER": "live"}).start()
        self.gdb = self.emu.gdb
        Device(self.emu).boot()

    def tearDown(self):
        self.emu.close()

    def packet(self, text):
        self.gdb.send(text)
        return self.gdb._read_packet()

    def mem(self, addr, length):
        return bytes.fromhex(self.packet(f"m{addr:x},{length:x}"))

    def pc(self):
        return struct.unpack("<I", bytes.fromhex(self.packet("pf")[:8]))[0] & ~1

    def check(self, z0):
        before = self.mem(self.addr - 4, 8)
        prev = struct.unpack_from("<H", before, 0)[0]
        if not is_32bit_prefix(prev):
            self.skipTest(f"{FUNC} is not preceded by a 32-bit instruction in this build")
        self.assertEqual(self.packet(z0), "OK")
        after = self.mem(self.addr - 4, 8)
        self.assertEqual(after[:4], before[:4], "the previous instruction was patched")
        self.assertEqual(after[4:6], b"\x00\xbe")
        # the host sets the backlight timeout: the LED service starts its timer
        self.gdb.must("i2c1 write 69 03 52 05 00")
        self.gdb.must("run-for 300000")
        self.assertEqual(self.gdb.cont(), "S05")
        self.assertEqual(self.pc(), self.addr)
        self.assertEqual(self.packet(f"z0,{self.addr:x},2"), "OK")
        self.assertEqual(self.mem(self.addr - 4, 8), before)
        # the function runs from its first instruction: the system goes on
        self.emu.run(0.7)
        self.assertIn("read: 05 00", self.emu.i2c1("write_read 69 03 52 : 2"))
        self.assertFalse(self.emu.backlight()[0])  # the 0.5 s timeout ran out

    def test_with_kind(self):
        self.check(f"Z0,{self.addr:x},2")

    def test_without_kind(self):
        self.check(f"Z0,{self.addr:x}")


if __name__ == "__main__":
    unittest.main()
