"""Drive the Flipper One MCU firmware in m33mu: CLI, screen, buttons, power.

    from f1emu import Emulator, Device
    with Emulator("flipperone-mcu-firmware.uf2", "partition_table.uf2") as emu:
        dev = Device(emu)
        dev.boot()
        print(dev.cli("device_info"))
"""

from .device import Device, RpcSession, write_png
from .emulator import BOARD_MODELS, UART0, UART1, USB, Emulator
from .gdb import GdbError, LockupError
from .ucsi import Ucsi, UcsiError

__all__ = ["BOARD_MODELS", "UART0", "UART1", "USB", "Device", "Emulator", "GdbError", "LockupError", "RpcSession", "Ucsi", "UcsiError", "write_png"]
