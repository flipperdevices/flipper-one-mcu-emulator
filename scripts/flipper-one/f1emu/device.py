"""The Flipper One MCU firmware as seen through its CLI on UART1: commands,
and the RPC session for the screen, buttons and touch. All waits are virtual
time (see emulator.py)."""

import re
import struct
import zlib
from contextlib import contextmanager

from . import codec

QUESTION = re.compile(rb"y/n\)?\s*$")


class _Port:
    """An Emulator whose console calls default to one port (a UART base or
    USB); everything else passes through."""

    def __init__(self, emu, port):
        self._emu = emu
        self._port = port

    def __getattr__(self, name):
        return getattr(self._emu, name)

    def write(self, data, base=None):
        return self._emu.write(data, self._port if base is None else base)

    def read(self, base=None):
        return self._emu.read(self._port if base is None else base)

    def unread(self, data, base=None):
        return self._emu.unread(data, self._port if base is None else base)

    def read_until(self, predicate, timeout, base=None, step=0.01):
        return self._emu.read_until(predicate, timeout, self._port if base is None else base, step)

    def read_until_quiet(self, timeout, quiet=0.1, base=None, step=0.01):
        return self._emu.read_until_quiet(timeout, quiet, self._port if base is None else base, step)

    def read_exact(self, count, timeout, base=None):
        return self._emu.read_exact(count, timeout, self._port if base is None else base)


class Device:
    def __init__(self, emu, port=None):
        """port: the console to talk to, UART1 by default; f1emu.USB for the
        CDC ACM port through the USB host model."""
        self.emu = emu if port is None else _Port(emu, port)

    def boot(self, timeout=5.0, settle=1.0):
        """Run until the CLI shows its prompt after power-up, then `settle`
        virtual seconds more: the prompt comes before the display and the
        desktop are up, and a button before that is lost. Returns the boot
        output."""
        out = codec.clean(self.emu.read_until(codec.at_prompt, timeout))
        if settle > 0:
            self.emu.run(settle)
        return out

    def sync(self):
        """Get the console to an idle prompt, whatever state it was left in."""
        self.emu.read_until_quiet(0.2, quiet=0.05)
        self.emu.write(codec.message(codec.FIELD_SESSION_CLOSE, b""))  # a leftover RPC session
        self.emu.run(0.1)
        self.emu.write(b"\x03")
        self.emu.read_until_quiet(0.5, quiet=0.1)
        self.emu.write(b"\r")
        try:
            self.emu.read_until(codec.at_prompt, 2.0)
        except TimeoutError as error:
            raise RuntimeError(f"no CLI prompt; got {codec.clean(error.data)[-200:]!r}") from None

    def cli(self, line, timeout=5.0, answer=None):
        """Run one CLI command; its output without the echo and the prompt.

        With answer, a y/n question the command asks is answered with it.
        """
        self.emu.write(line.encode() + b"\r")
        done = lambda d: codec.at_prompt(d) and line.encode() in d  # noqa: E731
        asked = lambda d: answer is not None and bool(QUESTION.search(codec.clean(d).encode()))  # noqa: E731
        try:
            reply = self.emu.read_until(lambda d: done(d) or asked(d), timeout)
            if not done(reply):
                self.emu.write(answer.encode())
                reply += self.emu.read_until(codec.at_prompt, timeout)
        except TimeoutError as error:
            self.emu.write(b"\x03")
            self.emu.read_until_quiet(1.0)
            raise TimeoutError(f"'{line}' did not finish in {timeout:.1f} s:\n{codec.clean(error.data)}") from None
        text = codec.clean(reply).split(line, 1)[-1]
        lines = text.strip("\n").split("\n")
        if lines and codec.PROMPT.search(lines[-1].encode()):
            lines.pop()
        return "\n".join(lines).strip("\n")

    @contextmanager
    def rpc(self):
        """An RPC session on the CLI port; closed and back at the prompt afterwards."""
        self.emu.write(b"rpc\r")
        try:
            self.emu.read_until(lambda d: bytes([codec.RPC_READY]) in d, 2.0)
        except TimeoutError as error:
            raise RuntimeError(f"MCU did not enter RPC mode: {codec.clean(error.data)!r}") from None
        session = RpcSession(self.emu)
        try:
            yield session
        finally:
            self.emu.write(codec.message(codec.FIELD_SESSION_CLOSE, b""))
            # The CLI comes back when the RPC task has seen the close, which
            # takes it a while; a CR before that is lost, so ask until the
            # prompt shows (it prints none by itself).
            data = b""
            for _ in range(20):
                data += self.emu.read_until_quiet(0.1, quiet=0.05)
                if codec.at_prompt(data):
                    break
                self.emu.write(b"\r")
            else:
                self.sync()

    def screenshot(self, settle=0.05):
        """(width, height, pixels): 8-bit grey, row by row.

        With the panel model on, the last frame the firmware sent to the
        display, after `settle` virtual seconds so a redraw just asked for
        reaches it; it costs no firmware time. Otherwise the RPC screen
        stream (screenshot_rpc).
        """
        if self.emu.env.get("M33MU_JD9853_FRAME"):
            self.emu.run(settle)
            frame = self.emu.panel_frame()
            if frame is not None:
                return frame
        return self.screenshot_rpc()

    # one-shot helpers, each in its own RPC session

    def screenshot_rpc(self, timeout=2.0):
        """The screen through the firmware's RPC screen stream: the canvas it
        renders, also without a panel; costs the firmware a redraw and the
        transfer over UART."""
        with self.rpc() as session:
            return session.screenshot(timeout)

    def press(self, *buttons, hold=0.0, repeats=0, gap=0.05, delay=0.15):
        with self.rpc() as session:
            for i, button in enumerate(buttons):
                if i:
                    self.emu.run(delay)
                session.click(button, hold=hold, repeats=repeats, gap=gap)


class RpcSession:
    def __init__(self, emu):
        self.emu = emu

    def send(self, field, payload):
        self.emu.write(codec.message(field, payload))

    def receive(self, timeout):
        """One RpcMessage as {field: value}."""
        deadline = self.emu.now() + timeout
        size = shift = 0
        while True:
            byte = self.emu.read_exact(1, max(deadline - self.emu.now(), 0.01))[0]
            size |= (byte & 0x7F) << shift
            shift += 7
            if not byte & 0x80:
                break
        return codec.parse_message(self.emu.read_exact(size, max(deadline - self.emu.now(), 0.01)))

    def screenshot(self, timeout=2.0):
        """(width, height, pixels): 8-bit grayscale, row by row."""
        self.send(codec.FIELD_START_VIRTUAL_DISPLAY, b"")
        try:
            deadline = self.emu.now() + timeout
            while True:
                message = self.receive(max(deadline - self.emu.now(), 0.01))
                if codec.FIELD_FRAME in message:
                    break
        finally:
            self.send(codec.FIELD_STOP_VIRTUAL_DISPLAY, b"")
        frame = codec.parse_message(message[codec.FIELD_FRAME])
        width, height, encoding = frame.get(1, 0), frame.get(2, 0), frame.get(3, 0)
        try:
            data = codec.decode_frame(encoding, frame.get(5, b""))
        except ValueError as error:
            raise RuntimeError(str(error)) from None
        if len(data) != width * height:
            raise RuntimeError(f"frame is {len(data)} bytes, expected {width}x{height}")
        return width, height, data

    def button(self, button, action):
        payload = codec.field_varint(1, codec.BUTTONS[button]) + codec.field_varint(2, codec.ACTIONS[action])
        self.send(codec.FIELD_BUTTON_EVENT, payload)

    def click(self, button, hold=0.0, repeats=0, gap=0.05):
        """press, short (or long and repeats), release: injected events derive nothing."""
        self.button(button, "press")
        if hold > 0:
            self.emu.run(hold)
            self.button(button, "long")
            for _ in range(repeats):
                self.emu.run(gap)
                self.button(button, "repeat")
            self.emu.run(gap)
        else:
            self.emu.run(gap)
            self.button(button, "short")
        self.button(button, "release")
        self.emu.run(gap)

    def touch(self, kind, x, y, pressure=8000):
        payload = (codec.field_varint(1, codec.TOUCH_TYPES[kind]) + codec.field_varint(2, x)
                   + codec.field_varint(3, y) + codec.field_varint(4, pressure))
        self.send(codec.FIELD_TOUCH_EVENT, payload)


def write_png(path, width, height, pixels, scale=1):
    """8-bit grayscale pixels to a PNG, enlarged `scale` times."""
    rows = []
    for y in range(height):
        row = pixels[y * width : (y + 1) * width]
        if scale > 1:
            row = bytes(v for v in row for _ in range(scale))
        rows.extend([b"\x00" + row] * scale)

    def chunk(kind, body):
        return struct.pack(">I", len(body)) + kind + body + struct.pack(">I", zlib.crc32(kind + body))

    header = struct.pack(">IIBBBBB", width * scale, height * scale, 8, 0, 0, 0, 0)
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header)
                + chunk(b"IDAT", zlib.compress(b"".join(rows), 9)) + chunk(b"IEND", b""))
