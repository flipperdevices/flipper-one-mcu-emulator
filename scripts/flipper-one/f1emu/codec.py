"""MCU console text and the RPC wire format of the Flipper One MCU firmware.

A copy, kept here so this tool does not depend on the firmware repository:
console text as the firmware's CLI prints it, and RpcMessage
(assets/proto/rpc.proto in flipperone-mcu-firmware) encoded by hand. Update it
when that protocol changes.

After the `rpc` command the MCU sends 0xFD, then both sides exchange
length-delimited messages.
"""

import re

# --- console text ---------------------------------------------------------

PROMPT = re.compile(rb"\w+>: ?$")
ANSI = re.compile(rb"\x1b\[[0-9;?]*[a-zA-Z]")


def at_prompt(data):
    """True when the console output ends with an idle prompt."""
    return bool(PROMPT.search(ANSI.sub(b"", data[-64:]).rstrip(b"\r\n")))


def clean(data):
    """Console bytes to text: drop ANSI escapes and carriage returns."""
    return ANSI.sub(b"", data).replace(b"\r", b"").decode("utf-8", "replace")


# --- RPC --------------------------------------------------------------------

RPC_READY = 0xFD

# RpcMessage oneof field numbers
FIELD_FRAME = 1
FIELD_BUTTON_EVENT = 2
FIELD_TOUCH_EVENT = 3
FIELD_START_VIRTUAL_DISPLAY = 4
FIELD_STOP_VIRTUAL_DISPLAY = 5
FIELD_SESSION_CLOSE = 6

BUTTONS = {
    "ok": 0, "back": 1, "key1": 2, "key2": 3, "power": 4, "key4": 5, "key5": 6,
    "sw": 7, "down": 8, "right": 9, "left": 10, "up": 11, "ptt": 12,
}  # fmt: skip
ACTIONS = {"press": 0, "release": 1, "short": 2, "long": 3, "repeat": 4}
TOUCH_TYPES = {"start": 0, "move": 1, "end": 2}
TOUCH_MAX_X, TOUCH_MAX_Y, TOUCH_MAX_PRESSURE = 1023, 767, 1024 * 16 - 1


def varint(value):
    out = bytearray()
    while True:
        byte = value & 0x7F
        value >>= 7
        out.append(byte | (0x80 if value else 0))
        if not value:
            return bytes(out)


def field_varint(number, value):
    # proto3 omits zero values; the decoder fills them in
    return varint(number << 3) + varint(value) if value else b""


def field_bytes(number, payload):
    return varint((number << 3) | 2) + varint(len(payload)) + payload


def message(field, payload):
    """One length-delimited RpcMessage with a single field set."""
    body = field_bytes(field, payload)
    return varint(len(body)) + body


def parse_message(payload):
    """Decode one message level into {field number: int or bytes}."""
    fields, pos = {}, 0

    def next_varint():
        nonlocal pos
        value = shift = 0
        while True:
            byte = payload[pos]
            pos += 1
            value |= (byte & 0x7F) << shift
            shift += 7
            if not byte & 0x80:
                return value

    while pos < len(payload):
        key = next_varint()
        number, wire_type = key >> 3, key & 7
        if wire_type == 0:
            fields[number] = next_varint()
        elif wire_type == 2:
            size = next_varint()
            fields[number] = payload[pos : pos + size]
            pos += size
        else:
            raise ValueError(f"Unexpected protobuf wire type {wire_type}")
    return fields


# Flipper_One_Frame.Encoding (assets/proto/frame.proto)
ENCODING_PLAIN = 0
ENCODING_RUN_LENGTH = 1


def decode_frame(encoding, data):
    """The pixels of a Frame's data: PLAIN as is; RUN_LENGTH is opcodes, one
    with the high bit set followed by (op & 0x7F) pixels as they are,
    otherwise by one pixel repeated (op & 0x7F) times."""
    if encoding == ENCODING_PLAIN:
        return bytes(data)
    if encoding != ENCODING_RUN_LENGTH:
        raise ValueError(f"frame encoding {encoding} is not supported")
    out = bytearray()
    i = 0
    while i < len(data):
        op = data[i]
        count = op & 0x7F
        if op & 0x80:
            if i + 1 + count > len(data):
                raise ValueError("RUN_LENGTH frame data ends inside a literal run")
            out += data[i + 1:i + 1 + count]
            i += 1 + count
        else:
            if i + 1 >= len(data):
                raise ValueError("RUN_LENGTH frame data ends inside a repeat")
            out += bytes([data[i + 1]]) * count
            i += 2
    return bytes(out)
