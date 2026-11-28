"""f1emu tests.

    python3 -m unittest discover -s scripts/flipper-one/tests -v

The codec tests need nothing. The device tests boot a firmware build in m33mu
and run only with F1EMU_BUILD set to the firmware build dir (the one with
flipperone-mcu-firmware.uf2 and partition_table.uf2); one emulator serves the
whole class.
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator, codec  # noqa: E402


class CodecTest(unittest.TestCase):
    def test_varint_round_trip(self):
        for value in (0, 1, 127, 128, 300, 37152, 2**31):
            encoded = codec.varint(value)
            parsed = codec.parse_message(codec.varint(1 << 3) + encoded)
            self.assertEqual(parsed.get(1, 0), value)

    def test_button_event_message(self):
        payload = codec.field_varint(1, codec.BUTTONS["down"]) + codec.field_varint(2, codec.ACTIONS["short"])
        msg = codec.message(codec.FIELD_BUTTON_EVENT, payload)
        self.assertEqual(msg[0], len(msg) - 1)
        inner = codec.parse_message(codec.parse_message(msg[1:])[codec.FIELD_BUTTON_EVENT])
        self.assertEqual(inner, {1: 8, 2: 2})

    def test_prompt(self):
        self.assertTrue(codec.at_prompt(b"uptime\r\nUptime: 0h0m3s\r\n\x1b[0mcontrol>: "))
        self.assertFalse(codec.at_prompt(b"control>: uptime\r\nUptime"))
        self.assertEqual(codec.clean(b"\x1b[32mok\x1b[0m\r\n"), "ok\n")


BUILD = os.environ.get("F1EMU_BUILD")


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class ElfTest(unittest.TestCase):
    def test_idle_task_matches_image(self):
        from f1emu import elf
        path = os.path.join(BUILD, "flipperone-mcu-firmware.elf")
        image = os.path.join(BUILD, "flipperone-mcu-firmware.uf2")
        (addr, size), = elf.functions(path, ["prvIdleTask"]).values()
        self.assertIsNotNone(elf.read(path, addr, size))
        self.assertEqual(elf.read(path, addr, size), elf.uf2_read(image, addr, size))


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class DeviceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                           os.path.join(BUILD, "partition_table.uf2")).start()
        cls.dev = Device(cls.emu)
        cls.dev.boot()

    @classmethod
    def tearDownClass(cls):
        cls.emu.close()

    def test_cli(self):
        self.assertIn("Uptime:", self.dev.cli("uptime"))

    def test_board_models_found(self):
        log = codec.clean(self.emu.log().encode())
        self.assertNotIn("Display not connected", log)
        self.assertNotIn("Failed to initialize Control Expander", log)
        self.assertIn("INA219 device ready", log)

    def test_panel_frame_matches_rpc(self):
        self.emu.run(0.1)
        self.assertEqual(self.dev.screenshot(), self.dev.screenshot_rpc())

    def test_screenshot_and_press(self):
        # from the desktop (a boot may have started the self check app),
        # key4 opens Settings
        if "no app is running" not in self.dev.cli("desktop get_run_app"):
            self.dev.cli("desktop stop_app")
            self.emu.run(0.3)
        width, height, before = self.dev.screenshot()
        self.assertEqual((width, height), (258, 144))
        self.dev.press("key4")
        self.emu.run(0.3)
        _, _, after = self.dev.screenshot()
        self.assertNotEqual(before, after, "the screen did not change after a button")
        self.dev.press("back")
        self.emu.run(0.3)
        self.assertEqual(self.dev.screenshot()[2], before, "back did not return to the desktop")

    def test_power_cycle(self):
        self.emu.power_cycle()
        self.assertIn("Welcome to Flipper One", self.dev.boot())
        self.assertIn("Uptime: 0h0m0s", self.dev.cli("uptime"))


if __name__ == "__main__":
    unittest.main()
