#!/usr/bin/env python3
"""
Coludo project, copyright under MIT license, Alexander Moiseichuk

An ELF's flash image as a UF2 for the RP2350's BOOTSEL drive (no picotool needed): every loadable segment whose
physical (load) address lies in flash, cut into 256-byte pages on 256-byte boundaries, each page one UF2 block of the
RP2350 Arm secure family. Pages the image only partly fills are padded with 0xFF.

  elf2uf2.py <elf> <uf2>
"""

import struct
import sys

UF2_MAGIC_START0 = 0x0A324655
UF2_MAGIC_START1 = 0x9E5D5157
UF2_MAGIC_END = 0x0AB16F30
UF2_FLAG_FAMILY_ID = 0x00002000
# the RP2350's Arm secure image family
FAMILY_RP2350_ARM_S = 0xE48BFF59
FLASH_START = 0x10000000
FLASH_END = 0x12000000
PAGE = 256


def flash_pages(elf: bytes) -> dict[int, bytearray]:
    """The image's flash content as {page address: 256 bytes}, from the ELF's PT_LOAD segments by physical address."""
    if elf[:4] != b'\x7fELF' or elf[4] != 1 or elf[5] != 1:
        raise ValueError('not a 32-bit little-endian ELF')
    (program_offset,) = struct.unpack_from('<I', elf, 0x1C)
    entry_size, count = struct.unpack_from('<HH', elf, 0x2A)
    pages: dict[int, bytearray] = {}
    for index in range(count):
        kind, offset, _virtual, physical, file_size, _memory_size, _flags, _align = struct.unpack_from(
            '<IIIIIIII', elf, program_offset + index * entry_size
        )
        if kind != 1 or file_size == 0 or not FLASH_START <= physical < FLASH_END:
            continue
        data = elf[offset : offset + file_size]
        for position in range(len(data)):
            address = physical + position
            page = pages.setdefault(address & ~(PAGE - 1), bytearray(b'\xff' * PAGE))
            page[address % PAGE] = data[position]
    return pages


def uf2(pages: dict[int, bytearray]) -> bytes:
    """`pages` as UF2 blocks, in address order."""
    blocks = []
    ordered = sorted(pages)
    for number, address in enumerate(ordered):
        header = struct.pack(
            '<IIIIIIII',
            UF2_MAGIC_START0,
            UF2_MAGIC_START1,
            UF2_FLAG_FAMILY_ID,
            address,
            PAGE,
            number,
            len(ordered),
            FAMILY_RP2350_ARM_S,
        )
        payload = bytes(pages[address]) + b'\x00' * (476 - PAGE)
        blocks.append(header + payload + struct.pack('<I', UF2_MAGIC_END))
    return b''.join(blocks)


def main() -> int:
    """The command line."""
    if len(sys.argv) != 3:
        print(__doc__, file=sys.stderr)
        return 2
    with open(sys.argv[1], 'rb') as handle:
        pages = flash_pages(handle.read())
    if not pages:
        print(f'{sys.argv[1]}: nothing to load into flash', file=sys.stderr)
        return 1
    with open(sys.argv[2], 'wb') as handle:
        handle.write(uf2(pages))
    first, last = min(pages), max(pages) + PAGE
    print(f'{sys.argv[2]}: {len(pages)} pages, 0x{first:08x}..0x{last:08x}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
