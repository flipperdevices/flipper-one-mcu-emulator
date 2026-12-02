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

    def test_run_length_frame(self):
        data = bytes([0x03, 0x10, 0x82, 0x01, 0x02, 0x00, 0x05, 0x01, 0xff])
        self.assertEqual(codec.decode_frame(codec.ENCODING_RUN_LENGTH, data),
                         bytes([0x10, 0x10, 0x10, 0x01, 0x02, 0xff]))

    def test_prompt(self):
        self.assertTrue(codec.at_prompt(b"uptime\r\nUptime: 0h0m3s\r\n\x1b[0mcontrol>: "))
        self.assertFalse(codec.at_prompt(b"control>: uptime\r\nUptime"))
        self.assertEqual(codec.clean(b"\x1b[32mok\x1b[0m\r\n"), "ok\n")


BUILD = os.environ.get("F1EMU_BUILD")


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class DeviceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                           os.path.join(BUILD, "partition_table.uf2"),
                           env={"M33MU_PCAL6416_MAIN_LOG": "main.log", "M33MU_DRV2605L_LOG": "haptic.log"}).start()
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
        self.assertIn("Detected BQ25798", log)
        self.assertIn("BQ28Z620 device ready", log)
        # no calibration in a blank NVM: the haptic service runs one at boot
        self.assertIn("Haptic auto-calibration successful", log)

    def test_cli_after_a_long_line(self):
        # a line longer than one monitor command goes in several
        self.emu.write(b"x" * 300 + b"\r")
        self.emu.run(0.3)
        self.emu.read()
        self.assertIn("Uptime:", self.dev.cli("uptime"))

    def test_panel_frame_matches_rpc(self):
        # on Settings, a screen that stands still (the desktop is animated)
        if "no app is running" not in self.dev.cli("desktop get_run_app"):
            self.dev.cli("desktop stop_app")
            self.emu.run(0.3)
        self.dev.press("key4")
        self.emu.run(0.5)
        try:
            self.assertEqual(self.dev.screenshot_rpc(), self.dev.screenshot())
        finally:
            self.dev.press("back")
            self.emu.run(0.3)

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
        # the desktop may be animated: not the same frame as before, but no
        # longer Settings
        self.assertNotEqual(self.dev.screenshot()[2], after, "back did not leave Settings")

    def test_device_models_listed(self):
        devs = self.emu.dev_list()
        self.assertIn(("i2c0", 0x20, "Control"), devs)
        self.assertIn(("pio", 0x20, "Main"), devs)

    def test_main_expander_latches_a_short_pulse(self):
        # the charger interrupt (P0_2) pulses low and back before the firmware
        # runs: the latch keeps it, the firmware reads it once
        mark = len(self.emu.log("main.log"))
        self.emu.dev_set("pio", 0x20, "p0_2", 0)
        self.emu.dev_set("pio", 0x20, "p0_2", 1)
        self.emu.run(0.1)
        reads = [l for l in self.emu.log("main.log")[mark:].splitlines() if " RD " in l and "INPUT" in l]
        self.assertTrue(reads, "the firmware did not read the expander after its INT")
        val = int(reads[0].split("val=")[1].split()[0], 16)
        self.assertEqual(val & 0x0004, 0, reads[0])  # P0_2 read low once
        self.assertIn("INT   released", self.emu.log("main.log")[mark:])

    def power_info(self):
        pairs = (line.split(":", 1) for line in self.dev.cli("power info").splitlines() if ":" in line)
        return {k.strip(): v.strip() for k, v in pairs}

    def test_charger_plug_and_unplug(self):
        self.emu.dev_set("pio", 0x6b, "vbus", 5000)
        self.emu.run(0.3)
        info = self.power_info()
        self.assertEqual(info["state"], "charging")
        self.assertEqual(info["USB.voltage"], "5000 mV")
        self.emu.dev_set("pio", 0x6b, "vbus", 0)
        self.emu.run(0.3)
        self.assertEqual(self.power_info()["state"], "discharging")

    def test_gauge_level(self):
        self.emu.dev_set("pio", 0x55, "soc", 42)
        self.emu.run(0.1)
        self.assertEqual(self.power_info()["BAT.level"], "42%")
        self.emu.dev_set("pio", 0x55, "soc", 80)

    def test_power_consumption(self):
        # 0x40 channel 1: 50 mOhm, the 81.92 mV range; 0x46 channel 2:
        # 50 mOhm, the 20.48 mV range (a quarter of the calibration)
        self.emu.dev_set("pio", 0x40, "ch1_vbus", 750)
        self.emu.dev_set("pio", 0x40, "ch1_vshunt", 10000)
        self.emu.dev_set("pio", 0x46, "ch2_vbus", 3300)
        self.emu.dev_set("pio", 0x46, "ch2_vshunt", 5000)
        self.emu.write(b"power consumption\r")
        screen = lambda d: codec.clean(d).rsplit("INA4230 4", 1)  # noqa: E731
        try:
            out = self.emu.read_until(lambda d: len(screen(d)) == 2 and "Channel 3" in screen(d)[1], 5.0)
        finally:
            self.dev.sync()
        text = codec.clean(out)
        self.assertNotIn("Failed to initialize", text)
        rows = {l.split(":", 1)[0].strip(): l for l in text.splitlines() if l.startswith("Channel ")}
        self.assertRegex(rows["Channel 0 (VDD_0V75_S3        )"],
                         r"Bus Voltage: 0\.749 V,\s+Shunt Voltage: 10\.000 mV,\s+Current: 0\.200 A")
        self.assertRegex(rows["Channel 1 (VCCIO3V3/1V8_SD_S0 )"],
                         r"Bus Voltage: 3\.299 V,\s+Shunt Voltage: 5\.000 mV,\s+Current: 0\.100 A,\s+Power: 0\.3\d\d W")

    def test_haptic_effect(self):
        mark = len(self.emu.log("haptic.log"))
        self.assertIn("RET: 0", self.dev.cli("hmi_test haptic 1 100"))
        self.assertIn("PLAY  effect=1 ", self.emu.log("haptic.log")[mark:])

    def test_haptic_calibration_fails(self):
        self.emu.dev_set("i2c0", 0x5a, "fail", 1)
        try:
            self.assertIn("Haptic calibration failed", self.dev.cli("hmi_test haptic 255"))
        finally:
            self.emu.dev_set("i2c0", 0x5a, "fail", 0)

    def test_gpio_drive(self):
        self.emu.gpio(40, 1)
        self.emu.gpio(40, None)

    def test_power_cycle(self):
        self.emu.power_cycle()
        self.assertIn("Welcome to Flipper One", self.dev.boot())
        # boot() lets one second pass after the prompt
        self.assertRegex(self.dev.cli("uptime"), r"Uptime: 0h0m[01]s")


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class HostPoweredTest(unittest.TestCase):
    def test_dma_waiting_on_pio_does_not_stop_the_core(self):
        # host rails read as on: the firmware starts the CPU app and a DMA
        # channel waits for screen data from the host through a PIO state
        # machine that never gets any; the core must go on
        with Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                      os.path.join(BUILD, "partition_table.uf2"),
                      env={"M33MU_PCAL6416_MAIN_EXT": "0xffff"}) as emu:
            dev = Device(emu)
            dev.boot()
            emu.run(2.0)
            self.assertIn("cpu_app", dev.cli("desktop get_run_app"))
            self.assertIn("Uptime:", dev.cli("uptime"))


if __name__ == "__main__":
    unittest.main()
