#!/usr/bin/env python3
"""v1.5 (STM32G0B1) update files from the app binary (linked at 0x08004000).

  makesyx_stm32.py app.bin out.syx [boot.bin merged.bin]

out.syx: the SysEx update format (build_sysex below), page numbers counted from the app base, every page
of the image, then the trailer page (magic, length, CRC32, ~magic; the bootloader's validity check) and the
run-app message. The web editor's "Update OS" flow sends it unchanged.
merged.bin: bootloader + app + trailer for dfu-util at 0x08000000 (ROM DFU), the first-install and recovery path.
Layout constants mirror stm32/regs.h."""
import struct, sys, zlib, os

PAGE_SIZE = 256
SYSEX_START, SYSEX_END, MFR_ID = 0xF0, 0xF7, 0x7D
CMD_WRITE_PAGE, CMD_EXECUTE = 0x01, 0x02


def pack_7bit(data):
    out = []
    for i in range(0, len(data), 7):
        chunk = data[i:i + 7]
        out.append(sum(1 << bit for bit, b in enumerate(chunk) if b & 0x80))
        out.extend(b & 0x7F for b in chunk)
    return out


def build_sysex(page, page_data):
    encoded = pack_7bit(page_data)
    n = len(encoded)
    x = 0
    for b in page_data:
        x ^= b
    return bytes([SYSEX_START, MFR_ID, CMD_WRITE_PAGE, (page >> 7) & 0x7F, page & 0x7F,
                  (n >> 7) & 0x7F, n & 0x7F, (x >> 4) & 0x0F, x & 0x0F] + encoded + [SYSEX_END])

BOOT_SIZE = 0x4000
TRAILER_OFF = 0x0803F800 - 0x08004000          # from the app base
TRAILER_MAGIC = 0x33303353
EDITOR_REFUSES = range(0x1F0, 0x1FE)           # pages the web editor refuses to send


def trailer(app):
    return struct.pack('<4I', TRAILER_MAGIC, len(app), zlib.crc32(app), TRAILER_MAGIC ^ 0xFFFFFFFF)


def syx(app):
    n = (len(app) + PAGE_SIZE - 1) // PAGE_SIZE
    if n > EDITOR_REFUSES.start:
        sys.exit('makesyx_stm32: app is %d bytes; the web editor refuses pages 0x1F0-0x1FD (keep it under 124 KB)' % len(app))
    img = app + b'\xff' * (n * PAGE_SIZE - len(app))
    out = b''.join(build_sysex(p, img[p * PAGE_SIZE:(p + 1) * PAGE_SIZE]) for p in range(n))
    tr = trailer(app) + b'\xff' * (PAGE_SIZE - 16)
    return out + build_sysex(TRAILER_OFF // PAGE_SIZE, tr) + bytes([SYSEX_START, MFR_ID, CMD_EXECUTE, SYSEX_END])


def merged(boot, app):
    assert len(boot) <= BOOT_SIZE, 'bootloader over 16 KB'
    img = boot + b'\xff' * (BOOT_SIZE - len(boot)) + app
    return img + b'\xff' * (BOOT_SIZE + TRAILER_OFF - len(img)) + trailer(app)


if __name__ == '__main__':
    app = open(sys.argv[1], 'rb').read()
    assert len(app) <= TRAILER_OFF, 'app overlaps the trailer page'
    open(sys.argv[2], 'wb').write(syx(app))
    if len(sys.argv) > 4:
        open(sys.argv[4], 'wb').write(merged(open(sys.argv[3], 'rb').read(), app))
