"""The IQS7211E trackpad on the control bus (I2C0 0x56, RDY on GPIO9): the
firmware's init up to event mode and the touches it reports (`input dump`).

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -v

One emulator serves the class.
"""

import os
import re
import struct
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator, codec  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")
ELF = os.path.join(BUILD, "flipperone-mcu-firmware.elf") if BUILD else None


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

INIT = ("SYS      ACK_RESET", "SYS      TP_RE_ATI", "ATI      done", "CONFIG   event mode")


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class TrackpadTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                           os.path.join(BUILD, "partition_table.uf2"),
                           env={"M33MU_IQS7211E_LOG": "iqs7211e.log"}).start()
        cls.dev = Device(cls.emu)
        cls.dev.boot()
        cls.boot_rtt = codec.clean(cls.emu.log().encode())
        cls.boot_log = cls.emu.log("iqs7211e.log")

    @classmethod
    def tearDownClass(cls):
        cls.emu.close()

    def set(self, name, value="1"):
        self.emu.dev_set("i2c0", 0x56, name, value)

    def log(self):
        return self.emu.log("iqs7211e.log")[self.mark:]

    def setUp(self):
        self.set("release")
        self.emu.read_until_quiet(0.5, quiet=0.2)
        self.mark = len(self.emu.log("iqs7211e.log"))

    def dump(self, *inputs):
        """`input dump` while the inputs are set one by one; its touch lines."""
        self.emu.write(b"input dump\r")
        out = self.emu.read_until_quiet(0.5, quiet=0.2)
        for name, value in inputs:
            self.set(name, value)
            out += self.emu.read_until_quiet(0.5, quiet=0.2)
        self.emu.write(b"\x03")
        out += self.emu.read_until(codec.at_prompt, 2.0)
        return re.findall(r"touch: (\w+) x=(\d+) y=(\d+)", codec.clean(out))

    def assert_init(self, log):
        at = 0
        for step in INIT:
            found = log.find(step, at)
            self.assertGreaterEqual(found, 0, f"no '{step}' after the reset:\n{log}")
            at = found

    def test_boot_reaches_event_mode(self):
        self.assertIn("IQS7211E device ready at address 0x56", self.boot_rtt)
        self.assertNotRegex(self.boot_rtt, r"\[E\]\[(Iqs7211e|InputTouch)\]")
        self.assert_init(self.boot_log)
        self.assertNotIn("timed out", self.boot_log)

    def test_touch_move_release(self):
        events = self.dump(("touch", "100,200"), ("touch", "120,210"), ("release", "1"))
        self.assertEqual([e[0] for e in events], ["Start", "Move", "End"])
        self.assertEqual(events[0][1:], ("100", "200"))
        self.assertEqual(events[1][1:], ("120", "210"))
        self.assertNotIn("timed out", self.log())

    def test_resolution_clamps(self):
        # the X/Y resolution the firmware writes in its settings bound the fingers
        events = self.dump(("touch", "60000,60000"), ("release", "1"))
        self.assertEqual(events[0][0], "Start")
        self.assertLess(int(events[0][1]), 60000)
        self.assertLess(int(events[0][2]), 60000)

    @unittest.skipUnless(os.path.exists(ELF or ""), "needs the firmware ELF")
    def test_a_gesture_during_a_window_is_reported_next(self):
        # the firmware stops while it reads a window that reports a tap; a
        # double tap comes then and goes in the next window
        addr = elf_symbol(ELF, "iqs7211e_read_data")
        self.assertEqual(self.emu.gdb.packet(f"Z0,{addr:x},2"), "OK")
        self.set("gesture", "tap")
        self.emu.gdb.must("run-for 300000")
        self.assertEqual(self.emu.gdb.cont(), "S05")
        self.set("gesture", "double")
        self.assertEqual(self.emu.gdb.packet(f"z0,{addr:x},2"), "OK")
        self.emu.run(0.3)
        reports = re.findall(r"WINDOW   reports gestures (0x[0-9a-f]+)", self.log())
        self.assertEqual(reports, ["0x0001", "0x0002"])

    def test_chip_reset_is_initialised_again(self):
        self.set("reset")
        self.emu.read_until_quiet(1.0, quiet=0.3)
        log = self.log()
        self.assertIn("RESET    external", log)
        self.assert_init(log.split("RESET    external", 1)[1])
        events = self.dump(("touch", "10,20"), ("release", "1"))
        self.assertEqual([e[0] for e in events], ["Start", "End"])


if __name__ == "__main__":
    unittest.main()
