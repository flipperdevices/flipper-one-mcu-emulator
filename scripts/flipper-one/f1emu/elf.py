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


def read(path, address, size):
    """Bytes the ELF loads at address..address+size (from its sections), or None."""
    with open(path, "rb") as f:
        data = f.read()
    shoff, = struct.unpack_from("<I", data, 0x20)
    shentsize, shnum = struct.unpack_from("<HH", data, 0x2E)
    for i in range(shnum):
        sh = struct.unpack_from("<IIIIIIIIII", data, shoff + i * shentsize)
        sh_type, sh_addr, sh_offset, sh_size = sh[1], sh[3], sh[4], sh[5]
        if sh_type == 1 and sh_addr <= address and address + size <= sh_addr + sh_size:  # SHT_PROGBITS
            start = sh_offset + address - sh_addr
            return data[start : start + size]
    return None


def uf2_read(path, address, size):
    """Bytes a UF2 image writes at address..address+size, or None where it has none."""
    out = bytearray(size)
    seen = bytearray(size)
    with open(path, "rb") as f:
        data = f.read()
    for off in range(0, len(data) - 511, 512):
        magic0, magic1, _, target, length = struct.unpack_from("<IIIII", data, off)
        if magic0 != 0x0A324655 or magic1 != 0x9E5D5157:
            continue
        lo, hi = max(target, address), min(target + length, address + size)
        if lo < hi:
            out[lo - address : hi - address] = data[off + 32 + lo - target : off + 32 + hi - target]
            seen[lo - address : hi - address] = b"\x01" * (hi - lo)
    return bytes(out) if all(seen) else None
