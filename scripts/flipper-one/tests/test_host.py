"""The host CPU model (rp2350_host.c) against the firmware's host service
(applications/services/host/host.c): power from the Main Expander, the boot
and CPUSTATE reports of the Linux flipper-one-mcu driver, its interrupt
handling, suspend, reboot, power off, a hung boot, maskrom, an MCU reset.

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -v

Each test boots its own emulator (the host's state carries over otherwise).
The firmware logs "Host state: N": 0 off, 1 starting, 2 running, 3 not
responding, 4 maskrom, 5 handover.
"""

import os
import re
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator, codec  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")
OFF, STARTING, RUNNING, NOT_RESPONDING, MASKROM, HANDOVER = range(6)


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class HostTest(unittest.TestCase):
    def setUp(self):
        self.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                            os.path.join(BUILD, "partition_table.uf2"),
                            env={"M33MU_HOST": "1", "M33MU_HOST_LOG": "host.log", "M33MU_PCAL6416_MAIN_LOG": "main.log",
                                 "M33MU_I2C1_MASTER": "live"}).start()
        self.dev = Device(self.emu)
        self.dev.boot()

    def tearDown(self):
        self.emu.close()

    def host_states(self):
        rtt = codec.clean(self.emu.log().encode())
        states = [int(n) for n in re.findall(r"\[Host\] Host state: (\d+)", rtt)]
        if not states and "[CpuApp]" in rtt:
            # the CPU app ran, but nothing logs host states: a firmware from
            # before applications/services/host
            self.skipTest("this firmware has no host service")
        return states

    def start(self, app="cpu_app_start"):
        self.dev.cli("desktop stop_app")  # self check holds the desktop after boot
        self.emu.run(0.3)
        self.assertIn("started", self.dev.cli(f"desktop start_app {app}"))

    def up(self):
        self.start()
        self.emu.run(5.0)
        self.assertEqual(self.emu.host()["cpustate"], "online")
        self.assertEqual(self.host_states()[-1], RUNNING)

    def test_boot(self):
        self.up()
        self.assertEqual(self.host_states(), [STARTING, RUNNING])
        self.assertIn("CPU State: 3", codec.clean(self.emu.log().encode()))
        self.assertEqual(self.emu.host()["nacks"], "0")

    def test_input_interrupts(self):
        self.up()
        self.emu.jack("plug", "headphones")
        self.emu.run(1.5)
        h = self.emu.host()
        self.assertEqual(h["input"], "0x0004")
        self.assertEqual(h["headset"], "0x0001")
        self.emu.dev_set("i2c0", 0x56, "touch", "100,50")
        self.emu.run(0.2)
        h = self.emu.host()
        self.assertEqual(h["input"], "0x0002")
        self.assertEqual(h["touch"].split()[:2], ["100", "50"])
        irqs = int(self.emu.host()["irqs"])
        self.emu.run(0.5)  # the interrupt was cleared: no more reads
        self.assertEqual(int(self.emu.host()["irqs"]), irqs)

    def test_suspend_and_wake_by_touch(self):
        self.up()
        self.emu.host("suspend")
        self.emu.run(0.5)
        self.assertEqual(self.emu.host()["cpustate"], "suspend")
        self.emu.dev_set("i2c0", 0x56, "touch", "10,10")
        self.emu.run(0.3)
        h = self.emu.host()
        self.assertEqual((h["phase"], h["cpustate"]), ("kernel", "online"))

    def test_a_wake_during_suspend_calls_it_off(self):
        # woken between suspend-req and suspend: Linux stays up
        self.up()
        self.emu.host("suspend")
        self.emu.run(0.05)
        self.assertEqual(self.emu.host()["cpustate"], "suspend-request")
        self.emu.host("resume")
        self.emu.run(0.5)
        h = self.emu.host()
        self.assertEqual((h["phase"], h["cpustate"]), ("kernel", "online"))

    def test_reboot_from_linux(self):
        self.up()
        self.emu.host("reboot")
        self.emu.run(1.0)
        self.assertEqual(self.host_states()[-1], STARTING)
        self.emu.run(4.5)
        self.assertEqual(self.host_states()[-1], RUNNING)
        self.assertEqual(self.emu.host()["cpustate"], "online")

    def test_poweroff_from_linux(self):
        self.up()
        self.emu.host("poweroff")
        self.emu.run(1.5)
        self.assertEqual(self.emu.host()["phase"], "off")  # the firmware cut its power
        self.assertEqual(self.host_states()[-1], OFF)

    def input_limit_ma(self):
        """The charger's IINDPM (REG06, 10 mA a bit), as the chip holds it."""
        hi, lo = re.search(r"register 0x06: (\w\w) (\w\w)", self.dev.cli("i2c read main 6B 06 2")).groups()
        return (int(hi, 16) << 8 | int(lo, 16)) * 10

    def test_poweroff_keeps_the_input_limit_of_no_partner(self):
        """With no partner the PD stack's input limit is the charger's 100 mA
        floor. The power cut resets the charger, to its 500 mA start, and
        then the PD stack, for which nothing changed: the limit is written
        again all the same."""
        self.up()
        self.assertEqual(self.input_limit_ma(), 100)
        self.emu.host("poweroff")
        self.emu.run(1.5)
        self.assertEqual(self.emu.host()["phase"], "off")
        self.assertEqual(self.input_limit_ma(), 100)

    def test_hung_boot_is_not_responding(self):
        self.emu.host("hang", "bootloader")
        self.start()
        self.emu.run(32.0)
        self.assertEqual(self.host_states(), [STARTING, NOT_RESPONDING])

    def test_maskrom(self):
        self.start("cpu_app_maskrom")
        self.emu.run(3.0)
        self.assertEqual(self.emu.host()["phase"], "maskrom")
        self.assertEqual(self.host_states()[-1], MASKROM)

    def handover(self, how):
        self.emu.host("handover", how)
        self.start()
        self.emu.run(8.0)
        if "Invalid CPU state from I2C" in codec.clean(self.emu.log().encode()):
            self.skipTest("this firmware knows no pivot or kexec request (before b04896c)")
        self.assertEqual(self.host_states(), [STARTING, RUNNING, HANDOVER, RUNNING])
        self.assertEqual(self.emu.host()["cpustate"], "online")

    def test_handover_by_switch_root(self):
        self.handover("pivot")
        self.assertIn("CPUSTATE pivot-request", self.emu.log("host.log"))

    def test_handover_by_kexec(self):
        self.handover("kexec")
        log = self.emu.log("host.log")
        self.assertRegex(log, r"CPUSTATE kexec-request[\s\S]*CPUSTATE shutting-down[\s\S]*PROBE")

    def test_a_power_cycle_cuts_the_host(self):
        # the board loses power: the Main Expander forgets SYS_S5_EN, the host
        # goes down with it and stays down until the firmware starts it again
        self.up()
        self.emu.power_cycle()
        self.dev.boot()
        self.assertEqual(self.emu.host()["phase"], "off")
        self.assertIn("POWER cycled", self.emu.log("main.log"))

    @unittest.expectedFailure
    def test_host_survives_an_mcu_reset(self):
        # an MCU reset leaves the host powered (host.c finds it running); the
        # open-drain init glitch on GPIO38 resets the Main Expander instead
        self.up()
        self.emu.gdb.must("reset")
        self.emu.run(3.0)
        self.assertEqual(self.emu.host()["phase"], "kernel")


if __name__ == "__main__":
    unittest.main()
