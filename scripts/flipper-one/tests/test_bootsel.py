"""BOOTSEL: `power boot` makes the firmware blank the display (its reset low)
and call the ROM's reboot() into BOOTSEL; the emulator keeps the core in the
ROM until the next reset (the bootrom's own USB device is not modelled), the
flash untouched.  A reset brings the firmware back.

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -v
"""

import os
import struct
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import USB, Device, Emulator, codec  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")
DISPLAY_RESET = 12  # gpio_display_reset


def elf_symbol_size(path, name):
    """st_size of a symbol in an ELF32 little-endian file, None if absent."""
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
            st_name, _, st_size = struct.unpack_from("<III", data, off)
            end = data.index(b"\0", strtab[4] + st_name)
            if data[strtab[4] + st_name:end] == name.encode():
                return st_size
    return None


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class BootselTest(unittest.TestCase):
    def setUp(self):
        self.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                            os.path.join(BUILD, "partition_table.uf2"),
                            env={"M33MU_USBHOST": "1", "M33MU_USBHOST_LOG": "usb.log"}).start()
        self.dev = Device(self.emu)
        self.banner = self.dev.boot()
        self.emu.usb("attach 1")
        self.emu.run(0.5)
        self.assertEqual(self.emu.usb()["state"], "configured")

    def tearDown(self):
        self.emu.close()

    def bootsel(self):
        return dict(line.split(" ", 1) for line in self.emu.gdb.must("bootsel").splitlines() if line)

    def assert_in_bootsel(self):
        state = self.bootsel()
        self.assertEqual(state["in_bootsel"], "1")
        self.assertEqual((state["flags"], state["gpio"]), ("0x00", "0"))  # reset_usb_boot(0, 0)
        self.assertEqual(self.emu.usb()["state"], "detached")  # the firmware's USB device is gone
        self.emu.run(0.5)
        self.assertEqual(self.emu.read(), b"")  # the console is silent

    def test_power_boot(self):
        self.emu.write(b"power boot\r")
        self.emu.run(0.5)
        self.emu.read()
        self.assert_in_bootsel()

    def test_power_boot_over_usb(self):
        usb = Device(self.emu, port=USB)
        usb.sync()
        self.emu.write(b"power boot\r", USB)
        self.emu.run(0.5)
        self.emu.read()
        self.assert_in_bootsel()

    def test_the_display_is_blanked(self):
        size = elf_symbol_size(os.path.join(BUILD, "flipperone-mcu-firmware.elf"), "furi_hal_power_enter_bootsel")
        if size is not None and size <= 8:
            self.skipTest("this firmware calls reset_usb_boot alone: no display blanking before BOOTSEL")
        self.emu.write(b"power boot\r")
        self.emu.run(0.5)
        self.assertTrue(int(self.bootsel()["pads_low"], 16) >> DISPLAY_RESET & 1,
                        "the display reset was not low when the firmware called reboot()")

    def test_overrides_drive_a_pad_only_through_its_function(self):
        # IO_BANK0 OEOVER/OUTOVER act on the function the pin has selected:
        # forced on and low, GPIO41 on SIO drives its pad low, GPIO40 on
        # UART does not (no UART is driving it either)
        def ctrl(pin, funcsel):
            value = (3 << 14) | (2 << 12) | funcsel  # OEOVER high, OUTOVER low
            addr = 0x40028004 + pin * 8
            self.assertEqual(self.emu.gdb.packet(f"M{addr:x},4:{struct.pack('<I', value).hex()}"), "OK")
        ctrl(40, 2)
        ctrl(41, 5)
        self.emu.write(b"power boot\r")
        self.emu.run(0.5)
        low = int(self.bootsel()["pads_low"], 16)
        self.assertEqual((low >> 40 & 1, low >> 41 & 1), (0, 1))

    def test_a_reset_brings_the_firmware_back(self):
        self.emu.write(b"power boot\r")
        self.emu.run(0.5)
        self.emu.read()
        self.emu.gdb.must("reset")
        again = codec.clean(self.emu.read_until(codec.at_prompt, 5.0))
        self.emu.run(1.0)
        self.assertEqual(self.bootsel()["in_bootsel"], "0")
        version = [line for line in codec.clean(self.banner.encode()).splitlines() if "Firmware version" in line]
        self.assertTrue(version and version[0] in again, "the flash changed")
        self.assertIn("Uptime:", self.dev.cli("uptime"))
        self.assertEqual(self.emu.usb()["state"], "configured")


if __name__ == "__main__":
    unittest.main()
