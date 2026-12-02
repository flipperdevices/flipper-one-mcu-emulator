"""The 3.5 mm jack: plug detect (GPIO45) and the headset key (GPIO47, ADC
channel 7) as the firmware's headphones service sees them, read back from the
host's side (I2C_HEADPHONES_STATE over I2C1).

    F1EMU_BUILD=<firmware build> python3 -m unittest discover -s scripts/flipper-one/tests -v

One emulator serves the class; every test starts with nothing plugged in.
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from f1emu import Device, Emulator, codec  # noqa: E402

BUILD = os.environ.get("F1EMU_BUILD")

HOST = 0x69
HEADPHONES_STATE = 0x0208  # I2C_HEADPHONES_STATE_REG_ADDRESS
PRESENT, MIC, KEY_A, KEY_B, KEY_C, KEY_D = 1, 2, 4, 8, 16, 32
SETTLE = 1.5  # the service waits 10 x 100 ms after an edge, then polls every 100 ms


@unittest.skipUnless(BUILD, "set F1EMU_BUILD to a firmware build dir")
class JackTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.emu = Emulator(os.path.join(BUILD, "flipperone-mcu-firmware.uf2"),
                           os.path.join(BUILD, "partition_table.uf2"),
                           env={"M33MU_JACK_LOG": "jack.log", "M33MU_I2C1_MASTER": "live"}).start()
        Device(cls.emu).boot()

    @classmethod
    def tearDownClass(cls):
        cls.emu.close()

    def setUp(self):
        self.emu.jack("plug", "none")
        self.emu.jack("micbias", 0)
        self.emu.jack("mic_ohm", 2200)
        self.emu.run(0.5)

    def state(self):
        line = self.emu.i2c1(f"write_read {HOST:02x} {HEADPHONES_STATE >> 8:02x} {HEADPHONES_STATE & 0xff:02x} : 2")
        lo, hi = line.split("read: ")[1].split()
        return int(lo, 16) | int(hi, 16) << 8

    def plug(self, what, micbias=0, mic_ohm=2200):
        self.emu.jack("micbias", micbias)
        self.emu.jack("mic_ohm", mic_ohm)
        self.emu.jack("plug", what)
        self.emu.run(SETTLE)

    def press(self, key):
        self.emu.jack("key", key)
        self.emu.run(0.6)
        pressed = self.state()
        self.emu.jack("key", "none")
        self.emu.run(0.6)
        return pressed

    def test_a_channel_without_a_source_reads_mid_scale(self):
        channels = {int(c): (int(mv), src) for c, mv, src in
                    (line.split() for line in self.emu.gdb.must("adc").splitlines() if line)}
        self.assertEqual(channels[0], (0x7FF * 3300 // 4096, "none"))
        self.assertEqual(channels[7][1], "model")

    def test_nothing_after_boot(self):
        self.assertEqual(self.state(), 0)

    def test_headphones_in_and_out(self):
        self.plug("headphones")
        self.assertEqual(self.state(), PRESENT)
        self.emu.jack("plug", "none")
        self.emu.run(0.3)
        self.assertEqual(self.state(), 0)

    def test_plugged_across_an_mcu_reset(self):
        # the plug holds the detect pin; an MCU reset does not let it go
        self.plug("headphones")
        self.emu.gdb.must("reset")
        self.emu.read_until(codec.at_prompt, 5.0)
        self.emu.run(SETTLE)
        self.assertEqual(self.state(), PRESENT)

    def test_a_short_plug_is_not_reported(self):
        self.emu.jack("plug", "headphones")
        self.emu.run(0.5)
        self.emu.jack("plug", "none")
        self.emu.run(SETTLE)
        self.assertEqual(self.state(), 0)

    def test_headset_without_micbias_has_no_mic(self):
        self.plug("headset")
        self.assertEqual(self.state(), PRESENT)

    def test_keys_b_c_d(self):
        self.plug("headset", micbias=2970, mic_ohm=10000)
        self.assertEqual(self.state(), PRESENT | MIC)
        for key, bit in (("b", KEY_B), ("c", KEY_C), ("d", KEY_D)):
            with self.subTest(key=key):
                self.assertEqual(self.press(key), PRESENT | MIC | bit)
                self.assertEqual(self.state(), PRESENT | MIC)

    @unittest.expectedFailure
    def test_key_a(self):
        # 0 ohm reads 0 V: the driver's window for A is 0 < R < 100 ohm, exclusive
        self.plug("headset", micbias=2970, mic_ohm=10000)
        self.assertEqual(self.press("a"), PRESENT | MIC | KEY_A)

    @unittest.expectedFailure
    def test_typical_headset_mic(self):
        # MICBIAS 0.65 x 3.3 V and a 2.2 kohm electret: HP_KEY 1.07 V, under the
        # driver's 1.5 V microphone threshold (a probable firmware problem; the
        # MICBIAS Linux sets is not known)
        self.plug("headset", micbias=2150, mic_ohm=2200)
        self.assertEqual(self.state(), PRESENT | MIC)


if __name__ == "__main__":
    unittest.main()
