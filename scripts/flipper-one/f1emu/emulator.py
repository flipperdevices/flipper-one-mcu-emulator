"""Start m33mu with a Flipper One MCU image and drive it in virtual time.

The emulator runs under `--gdb --no-realtime`: nothing happens between calls,
and every wait below is virtual time, so a run gives the same result on a
fast and a slow host. On macOS, where m33mu does not build, it runs in a
Linux container (docker) from the Linux build in build-linux/.
"""

import os
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import uuid

from .gdb import Gdb, GdbError, LockupError

HERE = os.path.dirname(os.path.abspath(__file__))
EMU_ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))

UART0 = 0x40070000
UART1 = 0x40078000  # the CLI of the stock f1/f2 images
USB = "usb"  # the CDC ACM port through the USB host model (M33MU_USBHOST=1)

# The device models of a Flipper One board that the image finds at boot:
# display TE, Control Expander (I2C0), Main Expander, INA219, charger and
# fuel gauge (PIO bus). See docs/rp2350-flipper-one.md.
BOARD_MODELS = {
    "M33MU_JD9853": "1",
    "M33MU_PCAL6416": "1",
    "M33MU_PCAL6416_MAIN": "1",
    "M33MU_INA219": "1",
    "M33MU_BQ25798": "1",
    "M33MU_BQ28Z620": "1",
    "M33MU_INA4230": "1",
    "M33MU_DRV2605L": "1",
    "M33MU_FUSB302": "1",
    "M33MU_HD3SS3220": "1",
    "M33MU_IQS7211E": "1",
    "M33MU_WS2812": "1",
    "M33MU_PWM": "1",
    "M33MU_JACK": "1",
}


def _free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _docker():
    found = shutil.which("docker")
    if found:
        return found
    orb = os.path.expanduser("~/.orbstack/bin/docker")
    if os.access(orb, os.X_OK):
        return orb
    raise RuntimeError("docker not found (needed to run the Linux build of m33mu on this host)")


class Emulator:
    """One m33mu process with the image in flash. Use as a context manager.

    image, partition_table: the firmware build's .uf2 files.
    models: True for BOARD_MODELS, False for none, or a dict of M33MU_* to set.
    env: more M33MU_* variables, applied after models.
    docker: run in a container; default on macOS.
    m33mu: emulator binary (default build-linux/m33mu, then build/m33mu).
    otp: an OTP backing file to start from (copied); default: blank OTP.
    workdir: where the image, logs and OTP file go; a new temporary dir,
    removed on close unless keep is set, when not given.
    idle_skip: M33MU_IDLE_SLEEP, the core sleeps instead of spinning on a
    fixed point (the RTOS idle task between ticks); False runs every
    instruction.
    rng_seed: seed of the emulator's random numbers (TRNG, ROSC random bit),
    so runs repeat; None for a new one each run (m33mu.log has it).
    """

    def __init__(self, image, partition_table, models=True, env=None, docker=None,
                 m33mu=None, otp=None, workdir=None, keep=False, uarts=(UART1,), image_name="ubuntu:24.04",
                 idle_skip=True, rng_seed=1):
        self.docker = (sys.platform == "darwin") if docker is None else docker
        self.remove_workdir = workdir is None and not keep
        self.workdir = workdir or tempfile.mkdtemp(prefix="f1emu-")
        os.makedirs(self.workdir, exist_ok=True)
        shutil.copy(image, os.path.join(self.workdir, "image.uf2"))
        shutil.copy(partition_table, os.path.join(self.workdir, "partition_table.uf2"))
        if otp:
            shutil.copy(otp, os.path.join(self.workdir, "otp.bin"))
        self.env = {}
        if models is True:
            self.env.update(BOARD_MODELS)
        elif models:
            self.env.update(models)
        if idle_skip:
            self.env["M33MU_IDLE_SLEEP"] = "1"
        self.env.update(env or {})
        if self.env.get("M33MU_JD9853", "0") not in ("", "0"):
            # frames the firmware sends to the panel, see panel_frame()
            self.env.setdefault("M33MU_JD9853_FRAME", "frame.pgm")
        self.env.update({
            "M33MU_RP2350_PT": "partition_table.uf2",
            "M33MU_RTT": "rtt.log",
            "M33MU_OTP_FILE": "otp.bin",
        })
        self.m33mu = m33mu or os.environ.get("M33MU") or self._default_binary()
        self.uarts = tuple(uarts)
        self.rng_seed = rng_seed
        self.image_name = image_name
        self.port = _free_port()
        self.proc = None
        self._log = None
        self.container = None
        self.gdb = None
        self._rx = {base: b"" for base in self.uarts}
        self._rx[USB] = b""
        self._lockups = 0

    def _default_binary(self):
        for rel in ("build-linux/m33mu", "build/m33mu"):
            path = os.path.join(EMU_ROOT, rel)
            if os.access(path, os.X_OK):
                return path
        raise RuntimeError("m33mu not built: no build-linux/m33mu or build/m33mu; set M33MU")

    # --- process -----------------------------------------------------------

    def start(self):
        args = ["--cpu", "rp2350", "--gdb", "--port", "3333" if self.docker else str(self.port),
                "--no-realtime", "image.uf2"]
        if self.rng_seed is not None:
            args[-1:-1] = ["--rng-seed", str(self.rng_seed)]
        log = self._log = open(os.path.join(self.workdir, "m33mu.log"), "w")
        if self.docker:
            binary = os.path.abspath(self.m33mu)
            if os.path.commonpath([binary, EMU_ROOT]) != EMU_ROOT:
                raise RuntimeError(f"{binary} is outside {EMU_ROOT}, which is what the container sees")
            self.container = f"f1emu-{uuid.uuid4().hex[:8]}"
            cmd = [_docker(), "run", "--rm", "--name", self.container,
                   "-p", f"127.0.0.1:{self.port}:3333",
                   "-v", f"{EMU_ROOT}:/emu:ro", "-v", f"{os.path.abspath(self.workdir)}:/work",
                   "-w", "/work"]
            for key, value in self.env.items():
                cmd += ["-e", f"{key}={value}"]
            cmd += [self.image_name, "/emu/" + os.path.relpath(binary, EMU_ROOT), *args]
            self.proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
        else:
            env = dict(os.environ, **self.env)
            self.proc = subprocess.Popen([self.m33mu, *args], cwd=self.workdir, env=env,
                                         stdout=log, stderr=subprocess.STDOUT)
        try:
            self.gdb = Gdb(self.port)
            for base in self.uarts:  # before the firmware opens it
                self.gdb.must(f"uart attach 0x{base:x}")
        except Exception:
            self.close()
            raise
        return self

    def close(self):
        if self.gdb is not None:
            try:
                self.gdb.monitor("quit")
            except (OSError, GdbError):
                pass
            self.gdb.close()
            self.gdb = None
        if self.proc is not None:
            try:
                self.proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                if self.container:
                    subprocess.run([_docker(), "rm", "-f", self.container], capture_output=True)
                self.proc.kill()
                self.proc.wait()
            self.proc = None
        if self._log is not None:
            self._log.close()
            self._log = None
        if self.remove_workdir:
            shutil.rmtree(self.workdir, ignore_errors=True)
            self.remove_workdir = False

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.close()

    def log(self, name="rtt.log"):
        """Text of a file in the work dir: rtt.log (firmware log) or m33mu.log."""
        path = os.path.join(self.workdir, name)
        if not os.path.exists(path):
            return ""
        with open(path, "rb") as f:
            return f.read().decode("utf-8", "replace")

    def panel_frame(self):
        """The last frame the firmware sent to the display panel, as
        (width, height, pixels), or None when none was sent (or the panel
        model is off)."""
        name = self.env.get("M33MU_JD9853_FRAME")
        if not name:
            return None
        path = os.path.join(self.workdir, name)
        try:
            with open(path, "rb") as f:
                raw = f.read()
        except FileNotFoundError:
            return None
        magic, size, maxval, pixels = raw.split(b"\n", 3)
        width, height = (int(v) for v in size.split())
        if magic != b"P5" or maxval != b"255" or len(pixels) != width * height:
            raise RuntimeError(f"{path} is not a {width}x{height} PGM")
        return width, height, pixels

    # --- time --------------------------------------------------------------

    def now(self):
        """Virtual seconds since the emulator started (across resets)."""
        _, cycles, hz = self.gdb.must("vtime").split()
        return int(cycles) / max(int(hz), 1)

    def run(self, seconds):
        """Let the device run for this much virtual time."""
        us = max(int(seconds * 1e6), 1)
        self.gdb.must(f"run-for {us}")
        reply = self.gdb.cont()
        if reply != "S05":
            raise GdbError(f"core stopped with {reply} (see {self.workdir}/m33mu.log)")
        state = self.lockup()
        if state["count"] != self._lockups:
            self._lockups = state["count"]
            raise LockupError(f"the core locked up at pc 0x{state['pc']:08x}"
                              f"{'' if state['locked'] else ', then a reset'}"
                              f" (see {self.workdir}/rtt.log and m33mu.log)")

    def lockup(self):
        """{"locked": still locked up, "count": lockups so far, "pc": where the
        last one happened}. A locked-up core runs nothing until a reset (the
        watchdog's, or `gdb.must("reset")`); run() raises LockupError for one."""
        state = dict(line.split(" ", 1) for line in self.gdb.must("lockup").splitlines() if line)
        return {"locked": state["locked"] == "1", "count": int(state["count"]), "pc": int(state["pc"], 16)}

    def power_cycle(self):
        """Off and on again: RAM cleared, flash and OTP kept; the board's
        parts back to their power-on state (the host off), what the test set
        from outside kept. UART input queued and not yet read is dropped."""
        self.gdb.must("power-cycle")
        name = self.env.get("M33MU_JD9853_FRAME")
        if name:  # the panel shows nothing until the firmware draws again
            try:
                os.remove(os.path.join(self.workdir, name))
            except FileNotFoundError:
                pass
        for base in self.uarts:
            self._drain(base)
            self._rx[base] = b""

    # --- device models (rp2350_monitor.c) ---

    def dev_list(self):
        """[(bus, address, name)] of the I2C device models: bus is i2c0, i2c1 or pio."""
        out = self.gdb.must("dev list")
        return [(b, int(a, 16), n) for b, a, n in (line.split(" ", 2) for line in out.splitlines() if line)]

    def dev_set(self, bus, addr, name, value):
        """Set a physical input of a device model at this point of virtual
        time, e.g. dev_set("pio", 0x20, "p0_2", 0) pulls the Main Expander's
        P0_2 low (the charger interrupt)."""
        self.gdb.must(f"dev {bus} 0x{addr:02x} set {name} {value}")

    def gpio(self, n, level):
        """Drive GPIO n from outside: 0, 1, or None to let it go."""
        self.gdb.must(f"gpio {n} {'z' if level is None else int(bool(level))}")

    def pin(self, n):
        """The level of GPIO n now, 0 or 1, whoever drives it."""
        return int(self.gdb.must(f"gpio {n}").strip())

    def leds(self):
        """The WS2812 LED chains: [(powered, [0xRRGGBB, ...])], chain 1 first."""
        chains = []
        for line in self.gdb.must("ws2812").splitlines():
            parts = line.split()
            if len(parts) < 3:
                continue
            chains.append((parts[2] == "power=1", [int(c, 16) for c in parts[3:]]))
        return chains

    def _pwm(self):
        lines = self.gdb.must("pwm").splitlines()
        led = int(lines[0].split()[1], 16)
        _, state, ma = lines[1].split()
        pins = {}
        for line in lines[2:]:
            gpio, name, mode, hz, high = line.split()
            pins[name] = {"gpio": int(gpio[4:]), "mode": mode, "hz": float(hz), "high": float(high)}
        return led, state == "on", float(ma), pins

    def power_led(self):
        """The Power LED as (r, g, b), each 0-255: the share of the time it is on."""
        led = self._pwm()[0]
        return led >> 16, (led >> 8) & 0xFF, led & 0xFF

    def backlight(self):
        """The display backlight driver: (on, LED current in mA, {pin name: {gpio, mode, hz, high}})."""
        _, on, ma, pins = self._pwm()
        return on, ma, pins

    def jack(self, name=None, value=None):
        """Set an input of the 3.5 mm jack (plug none|headphones|headset, key
        none|a|b|c|d, micbias <mV>, mic_ohm <ohm>), or with no arguments its
        state as a dict."""
        if name is not None:
            self.gdb.must(f"jack {name} {value}")
            return None
        return dict(line.split(" ", 1) for line in self.gdb.must("jack").splitlines() if line)

    def host(self, name=None, value=""):
        """An input of the host CPU model (suspend, resume, reboot, poweroff,
        crash, hang bootloader|kernel|none, handover none|pivot|kexec, kernel_ms, online_ms,
        state <n>, micbias <mV>), or with no arguments its state as a dict.
        Needs env M33MU_HOST=1 and M33MU_I2C1_MASTER=live."""
        if name is not None:
            self.gdb.must(f"host {name} {value}".strip())
            return None
        return dict(line.split(" ", 1) for line in self.gdb.must("host").splitlines() if line)

    def usb(self, cmd=None):
        """The USB host model (M33MU_USBHOST=1): `attach 0|1`, `dtr 0|1`,
        `reset`, or with no argument its state as a dict (state, vid, pid,
        manufacturer, product, serial, cdc, ...)."""
        if cmd is not None:
            self.gdb.must(f"usb {cmd}")
            return None
        return dict((line.split(" ", 1) + [""])[:2] for line in self.gdb.must("usb").splitlines() if line)

    def adc(self, channel, mv):
        """Hold ADC channel 0-8 at mv millivolts, or None to let it go."""
        self.gdb.must(f"adc {channel} {'off' if mv is None else int(mv)}")

    # --- the host CPU on I2C1 (M33MU_I2C1_MASTER=live) ----------------------

    def i2c1(self, command, timeout=0.5, step=0.0005):
        """Run one I2C1 master command (rp2350_i2c1_master.c script syntax,
        e.g. "write_read 69 05 04 : 4") and return its RESULT line; the
        emulator runs until the transfer is over. Needs the emulator started
        with env M33MU_I2C1_MASTER=live."""
        queued = self.gdb.must(f"i2c1 {command}").strip()
        mine = f"RESULT {queued} " if queued.startswith("line=") else None
        waited = 0.0
        while True:
            state, _, results = self.gdb.must("i2c1").partition("\n")
            lines = [r.strip() for r in results.splitlines() if r.strip()]
            if mine is not None:
                # other masters of the queue (the host model) add results too
                found = [r for r in lines if r.startswith(mine)]
                if found:
                    return found[0]
            elif state.strip() == "idle":
                return lines[0] if lines else ""  # newest first
            if waited >= timeout:
                raise TimeoutError(f"i2c1 {command}: still busy after {timeout} s")
            self.run(step)
            waited += step

    # --- UART --------------------------------------------------------------

    def _drain(self, base):
        data = b""
        while True:
            cmd = "usb read" if base == USB else f"uart read 0x{base:x}"
            fields = self.gdb.must(cmd).split()
            if fields[2] != "-":
                data += bytes.fromhex(fields[2])
            if fields[1] == "0":
                return data

    def write(self, data, base=UART1):
        """Queue bytes for the firmware to receive."""
        data = bytes(data)
        # a monitor command is at most 255 characters: 96 bytes in hex and
        # the command fit
        for i in range(0, len(data), 96):
            if base == USB:
                self.gdb.must(f"usb write {data[i:i + 96].hex()}")
            else:
                self.gdb.must(f"uart write 0x{base:x} {data[i:i + 96].hex()}")

    def read(self, base=UART1):
        """What the firmware sent since the last read (no time passes)."""
        data = self._rx[base] + self._drain(base)
        self._rx[base] = b""
        return data

    def unread(self, data, base=UART1):
        self._rx[base] = bytes(data) + self._rx[base]

    def read_until(self, predicate, timeout, base=UART1, step=0.01):
        """Run until predicate(bytes so far) holds; TimeoutError after `timeout`
        virtual seconds, with the bytes in .data."""
        deadline = self.now() + timeout
        data = self.read(base)
        while not predicate(data):
            if self.now() >= deadline:
                error = TimeoutError(f"no expected output in {timeout:.2f} s of virtual time")
                error.data = data
                raise error
            self.run(step)
            data += self.read(base)
        return data

    def read_exact(self, count, timeout, base=UART1):
        data = self.read_until(lambda d: len(d) >= count, timeout, base)
        self.unread(data[count:], base)
        return data[:count]

    def read_until_quiet(self, timeout, quiet=0.1, base=UART1, step=0.01):
        """Run until `quiet` virtual seconds pass without a byte, at most `timeout`."""
        start = self.now()
        data = self.read(base)
        last = start
        while True:
            now = self.now()
            if now - start >= timeout or now - last >= quiet:
                return data
            self.run(step)
            chunk = self.read(base)
            if chunk:
                data += chunk
                last = self.now()
