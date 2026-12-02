"""The parts of the GDB remote protocol a test harness needs (docs/gdb-monitor.md)."""

import socket
import time


class GdbError(RuntimeError):
    pass


class LockupError(GdbError):
    """The core locked up (a fault it could not take) while the device ran."""


class Gdb:
    def __init__(self, port, host="127.0.0.1", connect_timeout=30.0, io_timeout=300.0):
        """Connect, and wait for the stop reply m33mu sends to a new client: a
        port forwarder (docker) may accept and drop connections before m33mu
        listens, so only that reply counts as connected."""
        deadline = time.monotonic() + connect_timeout
        while True:
            self.buf = b""
            try:
                self.sock = socket.create_connection((host, port), timeout=2.0)
                self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                if self._read_packet()[:1] not in ("S", "T"):
                    raise GdbError("no stop reply on connect")
                self.sock.settimeout(io_timeout)
                return
            except (OSError, GdbError):
                self.close()
                if time.monotonic() > deadline:
                    raise GdbError(f"no m33mu on port {port} after {connect_timeout:.0f} s") from None
                time.sleep(0.2)

    def close(self):
        try:
            self.sock.close()
        except (OSError, AttributeError):
            pass

    def _read_packet(self):
        while True:
            start = self.buf.find(b"$")
            if start >= 0:
                end = self.buf.find(b"#", start)
                if end >= 0 and len(self.buf) >= end + 3:
                    payload = self.buf[start + 1 : end]
                    self.buf = self.buf[end + 3 :]
                    self.sock.sendall(b"+")
                    return payload.decode()
            chunk = self.sock.recv(65536)
            if not chunk:
                raise GdbError("m33mu closed the connection")
            self.buf += chunk

    def send(self, payload):
        data = payload.encode()
        self.sock.sendall(b"$" + data + b"#%02x" % (sum(data) & 0xFF))

    def monitor(self, text):
        """Run a monitor command: (ok, console output)."""
        self.send("qRcmd," + text.encode().hex())
        out = ""
        while True:
            reply = self._read_packet()
            if reply.startswith("O") and reply != "OK":
                out += bytes.fromhex(reply[1:]).decode()
                continue
            if reply[:1] in ("S", "T"):
                # the stop reply m33mu sends unasked when a client connects
                continue
            return reply == "OK", out

    def packet(self, payload):
        """Send one GDB remote packet (e.g. "Z0,10030a30,2") and return the
        reply."""
        self.send(payload)
        return self._read_packet()

    def must(self, text):
        ok, out = self.monitor(text)
        if not ok:
            raise GdbError(f"monitor {text}: {out.strip()}")
        return out

    def cont(self):
        """Continue until the target stops; return the stop reply."""
        self.send("c")
        while True:
            reply = self._read_packet()
            if reply.startswith("O") and reply != "OK":
                continue
            return reply
