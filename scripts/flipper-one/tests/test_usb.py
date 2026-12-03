"""The firmware's USB device (TinyUSB, one CDC ACM port) through the USB host
model (rp2350_usbhost.c, a PC on the main Type-C): enumeration, the CLI and
RPC over USB, the PC pulled and plugged (on the Type-C model too, a charger
there has no USB host), a bus reset, DTR, and the USB 2.0
pins switching to the RK3576 while Linux runs (USB2.0_SEL).

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -v

Each test boots its own emulator.
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import USB, Device, Emulator, codec  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")


class _UsbBase(unittest.TestCase):
    env = {"M33MU_USBHOST": "1", "M33MU_USBHOST_LOG": "usb.log"}

    def setUp(self):
        self.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                            os.path.join(BUILD, "partition_table.uf2"), env=self.env).start()
        self.uart = Device(self.emu)
        self.uart.boot()
        self.usb = Device(self.emu, port=USB)
        self.plug()

    def tearDown(self):
        self.emu.close()

    def plug(self):
        self.emu.usb("attach 1")
        self.emu.run(0.5)
        self.assertEqual(self.emu.usb()["state"], "configured", self.emu.log("usb.log"))
        self.usb.sync()


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class UsbTest(_UsbBase):
    def test_enumeration(self):
        u = self.emu.usb()
        self.assertEqual((u["vid"], u["pid"]), ("37c1", "f101"))
        self.assertEqual(u["manufacturer"], "Flipper FZCO")
        self.assertTrue(u["product"].startswith("Flipper One MCU"), u["product"])
        self.assertEqual(u["cdc"], "1")
        self.assertEqual(u["error"], "-")

    def test_cli(self):
        self.assertIn("Uptime:", self.usb.cli("uptime"))
        self.assertIn("Flipper One", self.usb.cli("device_info"))

    def test_rpc(self):
        with self.usb.rpc() as session:
            width, height, pixels = session.screenshot()
        self.assertEqual((width, height, len(pixels)), (258, 144, 258 * 144))
        self.assertIn("Uptime:", self.usb.cli("uptime"))  # back to the CLI

    def test_cable_out_and_in(self):
        self.emu.usb("attach 0")
        self.emu.run(0.2)
        self.assertEqual(self.emu.usb()["state"], "detached")
        self.plug()
        self.assertEqual(self.emu.usb()["enumerations"], "2")
        self.assertIn("Uptime:", self.usb.cli("uptime"))

    def test_pc_pulled_from_the_type_c(self):
        # the PC is the partner on the main Type-C: unplugging it there takes
        # the USB host away as well
        self.emu.dev_set("pio", 0x22, "partner", "none")
        self.emu.run(0.2)
        self.assertEqual(self.emu.usb()["state"], "detached")

    def test_charger_has_no_usb_host(self):
        # a charger in place of the PC: VBUS but no data on the USB 2.0 pins
        self.emu.dev_set("pio", 0x22, "partner", "src")
        self.emu.run(0.5)
        self.assertEqual(self.emu.usb()["state"], "detached")
        self.assertEqual(self.emu.usb()["cable"], "0")

    def test_bus_reset(self):
        self.emu.usb("reset")
        self.emu.run(0.3)
        self.assertEqual(self.emu.usb()["state"], "configured")
        self.usb.sync()
        self.assertIn("Uptime:", self.usb.cli("uptime"))

    def test_dtr_off_and_on(self):
        self.emu.usb("dtr 0")
        self.emu.run(0.2)
        self.emu.usb("dtr 1")
        self.emu.run(0.3)
        self.assertIn("control>:", codec.clean(self.emu.read(USB)))  # a new session
        self.assertIn("Uptime:", self.usb.cli("uptime"))

    @unittest.expectedFailure
    def test_input_sent_before_dtr(self):
        # cli_vcp leaves what came without a session in TinyUSB's 64-byte RX
        # FIFO and does not read it on connect: OUT is never armed again
        self.emu.usb("dtr 0")
        self.emu.run(0.1)
        self.emu.write(b"uptime\r", USB)
        self.emu.run(0.3)
        self.emu.usb("dtr 1")
        self.emu.run(0.3)
        self.usb.sync()
        self.assertIn("Uptime:", self.usb.cli("uptime"))

    def test_cable_pulled_in_an_rpc_session(self):
        self.emu.write(b"rpc\r", USB)
        self.emu.run(0.3)
        self.emu.usb("attach 0")
        self.emu.run(0.3)
        self.plug()
        self.assertIn("Uptime:", self.usb.cli("uptime"))


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class UsbAndLinuxTest(_UsbBase):
    """The main Type-C's USB 2.0 pins go to the RK3576 while it runs."""

    env = dict(_UsbBase.env, M33MU_HOST="1", M33MU_I2C1_MASTER="live")

    def test_usb_goes_to_the_cpu_and_back(self):
        self.uart.cli("desktop stop_app")
        self.emu.run(0.3)
        self.uart.cli("desktop start_app cpu_app_start")
        self.emu.run(5.0)
        if self.emu.host()["phase"] != "kernel":
            self.skipTest("the host did not come up (a firmware without the host service?)")
        u = self.emu.usb()
        self.assertEqual((u["sel_mcu"], u["state"]), ("0", "detached"))
        self.emu.host("poweroff")
        self.emu.run(1.5)
        u = self.emu.usb()
        self.assertEqual((u["sel_mcu"], u["state"]), ("1", "configured"))
        self.usb.sync()
        self.assertIn("Uptime:", self.usb.cli("uptime"))


if __name__ == "__main__":
    unittest.main()
