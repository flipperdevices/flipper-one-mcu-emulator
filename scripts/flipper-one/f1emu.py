#!/usr/bin/env python3
"""Boot a Flipper One MCU image in m33mu and run steps on it, in order.

    f1emu.py --build <firmware build dir> --cli device_info --press ok down --shot screen.png

The build dir has flipperone-mcu-firmware.uf2 and partition_table.uf2 (or pass
--image and --pt). Steps run in the order given, in one emulator, in virtual
time:
  --cli LINE         run a CLI command, print its output
  --press BTN...     click buttons (ok back up down left right key1 key2 key4 key5 power sw ptt)
  --shot PNG         save the screen (the last frame sent to the panel)
  --run SECONDS      let the firmware run
  --power-cycle      off and on again, then wait for the prompt
The board models (display TE, Control Expander, INA219, Main Expander register
file) are on; --no-models turns them off, -e NAME=VALUE sets any M33MU_*.
Exit status 1 with a one-line reason on failure.
"""

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from f1emu import Device, Emulator, write_png  # noqa: E402


class Step(argparse.Action):
    def __call__(self, parser, namespace, values, option_string=None):
        namespace.steps.append((self.dest, values))


def parse(argv):
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.set_defaults(steps=[])
    p.add_argument("--build", help="firmware build dir with flipperone-mcu-firmware.uf2 and partition_table.uf2")
    p.add_argument("--image", help="firmware .uf2")
    p.add_argument("--pt", help="partition_table.uf2")
    p.add_argument("--otp", help="OTP backing file to start from (default: blank)")
    p.add_argument("--no-models", action="store_true", help="no device models")
    p.add_argument("-e", action="append", default=[], metavar="NAME=VALUE", help="emulator environment, e.g. M33MU_PCAL6416_EXT=0xfffe")
    p.add_argument("--docker", action="store_true", default=None, help="run m33mu in a container (default on macOS)")
    p.add_argument("--keep", action="store_true", help="print the work dir (rtt.log, m33mu.log) and keep it")
    p.add_argument("--scale", type=int, default=3, help="enlarge screenshots this many times")
    p.add_argument("--cli", action=Step, metavar="LINE")
    p.add_argument("--press", action=Step, nargs="+", metavar="BTN")
    p.add_argument("--shot", action=Step, metavar="PNG")
    p.add_argument("--run", action=Step, type=float, metavar="SECONDS")
    p.add_argument("--power-cycle", action=Step, nargs=0)
    args = p.parse_args(argv)
    if args.build:
        args.image = args.image or os.path.join(args.build, "flipperone-mcu-firmware.uf2")
        args.pt = args.pt or os.path.join(args.build, "partition_table.uf2")
    if not args.image or not args.pt:
        p.error("pass --build, or --image and --pt")
    return args


def main(argv=None):
    args = parse(argv)
    env = dict(item.split("=", 1) for item in args.e)
    try:
        with Emulator(args.image, args.pt, models=not args.no_models, env=env,
                      docker=args.docker, otp=args.otp, keep=args.keep) as emu:
            if args.keep:
                print(f"work dir: {emu.workdir}", file=sys.stderr)
            dev = Device(emu)
            dev.boot()
            for kind, value in args.steps:
                if kind == "cli":
                    print(dev.cli(value))
                elif kind == "press":
                    dev.press(*value)
                elif kind == "shot":
                    width, height, pixels = dev.screenshot()
                    write_png(value, width, height, pixels, args.scale)
                    print(f"{value}: {width}x{height}")
                elif kind == "run":
                    emu.run(value)
                elif kind == "power_cycle":
                    emu.power_cycle()
                    dev.boot()
    except (RuntimeError, TimeoutError, OSError) as error:
        print(f"f1emu: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
