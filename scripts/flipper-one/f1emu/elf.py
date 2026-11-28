"""Function addresses from an ELF32 little-endian symbol table (standard library only)."""

import struct

STT_FUNC = 2


def functions(path, names):
    """{name: (address, size)} of the named functions found in the ELF's .symtab;
    the Thumb bit is cleared."""
    with open(path, "rb") as f:
        data = f.read()
    if data[:4] != b"\x7fELF" or data[4] != 1 or data[5] != 1:
        raise ValueError(f"{path}: not a 32-bit little-endian ELF")
    shoff, = struct.unpack_from("<I", data, 0x20)
    shentsize, shnum = struct.unpack_from("<HH", data, 0x2E)
    sections = [struct.unpack_from("<IIIIIIIIII", data, shoff + i * shentsize) for i in range(shnum)]
    wanted = set(names)
    found = {}
    for sh in sections:
        if sh[1] != 2:  # SHT_SYMTAB
            continue
        strtab = sections[sh[6]]
        str_off = strtab[4]
        for off in range(sh[4], sh[4] + sh[5], sh[9] or 16):
            name_off, value, size, info, _, _ = struct.unpack_from("<IIIBBH", data, off)
            if info & 0xF != STT_FUNC or size == 0:
                continue
            end = data.index(b"\0", str_off + name_off)
            name = data[str_off + name_off : end].decode("ascii", "replace")
            if name in wanted:
                found[name] = (value & ~1, size)
    return found
