// rom_store.h -- user-supplied D650C mask ROM: persistence + the SysEx
// receiver (combined build only).
//
// The firmware ships WITHOUT the D650C mask ROM. The user
// supplies their own 2 KB dump and
// uploads it over DIN MIDI in the following nibble format:
//
//   F0 7D 03 03 7E 03 <blk> <2*N nibbles hi,lo> <ck hi> <ck lo> F7   blk = 0..2048/N-1
//   F0 7D 03 03 7F 00 F7                                             end mark
//
// Each block carries N ROM bytes; <ck> is the sum of those decoded bytes
// mod 256. N is learned from block 0, which must come first: any N that is a
// multiple of 128 and divides 2048. The editor sends 16 x 128 (short messages
// that fit small USB/DIN buffers); 2 x 1024 is also accepted.
// The web editor converts a raw 2048-byte .bin dump into this format
// (or forwards an existing .syx already in this format).
//
// Storage: the d650 area (combined.h map). Data at EE_ROM_DATA, sum16 at
// EE_ROM_SUM, magic byte at EE_ROM_MAGIC written LAST, so a torn upload can
// never validate at boot. The emulator runs the ROM from a 2 KB SRAM copy.
#pragma once
#include "board.h"
#include "../combined.h"

#define D650_ROM_SIZE 2048

static inline uint16_t rom_sum16(const uint8_t *p) {
  uint16_t s = 0;
  for (uint16_t i = 0; i < D650_ROM_SIZE; ++i) s += p[i];
  return s;
}

// Store -> dst. True only if the stored ROM is present and checksums clean.
static bool rom_load(uint8_t *dst) {
  if (d650_st_read(EE_ROM_MAGIC) != EE_ROM_MAGIC_VAL) return false;
  d650_st_read_block(dst, EE_ROM_DATA, D650_ROM_SIZE);
  const uint16_t want = (uint16_t)d650_st_read(EE_ROM_SUM)
                      | ((uint16_t)d650_st_read(EE_ROM_SUM + 1) << 8);
  return rom_sum16(dst) == want;
}

// src -> store; call only from the upload paths. The magic is invalidated first
// and rewritten last. `progress` is called every 64 bytes so the caller can
// keep an upload indicator animating.
static void rom_save(const uint8_t *src, void (*progress)() = nullptr) {
  d650_st_write(EE_ROM_MAGIC, 0xFF);
  for (uint16_t i = 0; i < D650_ROM_SIZE; i += 64) {
    d650_st_write_block(src + i, EE_ROM_DATA + i, 64);
    wdt_pet(); if (progress) progress();
  }
  const uint16_t s = rom_sum16(src);
  d650_st_write(EE_ROM_SUM, (uint8_t)(s & 0xFF));
  d650_st_write(EE_ROM_SUM + 1, (uint8_t)(s >> 8));
  d650_st_write(EE_ROM_MAGIC, EE_ROM_MAGIC_VAL);
  wdt_pet();
}

// ---------------------------------------------------------------------------
// Byte-fed receiver. Decodes directly into the caller's 2048-byte buffer.
// The caller must treat the buffer as garbage from ROMRX_STARTED until
// ROMRX_DONE (in live emulator mode: freeze the interpreter on STARTED and
// reload the buffer from the store if the transfer errors out or times out).
// ---------------------------------------------------------------------------
enum RomRxEvent : uint8_t {
  ROMRX_NONE = 0,      // nothing notable this byte
  ROMRX_STARTED,       // confirmed ROM-block message: buffer is being written
  ROMRX_BLOCK,         // one block landed and checksummed clean
  ROMRX_DONE,          // end marker seen with every block received
  ROMRX_ERROR,         // bad nibble/checksum/sequence: receiver reset
};

struct RomRx {
  uint8_t  state = 0;      // index into the expected-byte walk below
  uint8_t  blk = 0;        // current block number
  uint16_t size = 0;       // block size in bytes, learned from block 0 (0 = not yet)
  uint16_t base = 0;       // buf offset of the current block
  uint16_t cnt = 0;        // data bytes written in the current block
  uint8_t  hi = 0;         // latched high nibble
  bool     odd = false;    // a high nibble is latched
  bool     pend = false;   // `last` holds a decoded byte not yet written
  uint8_t  last = 0;       // newest decoded byte: data, or the checksum at F7
  uint8_t  sum = 0;        // running mod-256 sum of written bytes
  uint16_t got = 0;        // bit per received block
  uint32_t last_ms = 0;    // for the caller's stall timeout

  bool busy() const { return state >= 5; }  // past the shared F0 7D 03 03 header
  void reset() { state = 0; got = 0; size = 0; }

  RomRxEvent feed(uint8_t b, uint32_t now_ms) {
    if (b >= 0xF8) return ROMRX_NONE;              // realtime: legal anywhere
    last_ms = now_ms;
    if (b == 0xF0) { state = 1; return ROMRX_NONE; }
    if (state == 0) return ROMRX_NONE;             // not in a message
    if (b >= 0x80 && b != 0xF7) {                  // status aborts the message
      const RomRxEvent e = busy() ? ROMRX_ERROR : ROMRX_NONE;
      state = 0;
      return e;
    }
    switch (state) {
      case 1: state = (b == 0x7D) ? 2 : 0; return ROMRX_NONE;
      case 2: state = (b == 0x03) ? 3 : 0; return ROMRX_NONE;
      case 3: state = (b == 0x03) ? 4 : 0; return ROMRX_NONE;
      case 4:                                      // command: 7E data / 7F end
        if (b == 0x7E) { state = 5; return ROMRX_NONE; }
        if (b == 0x7F) { state = 10; return ROMRX_NONE; }
        state = 0; return ROMRX_NONE;
      case 5:                                      // block header constant
        if (b != 0x03) { state = 0; return ROMRX_ERROR; }
        state = 6; return ROMRX_NONE;
      case 6:                                      // block number
        if (b == 0) { size = 0; got = 0; }         // block 0 starts an upload
        else if (!size || (uint32_t)b * size >= D650_ROM_SIZE) { state = 0; return ROMRX_ERROR; }
        blk = b; base = (uint16_t)(b * size); cnt = 0; sum = 0; odd = pend = false;
        state = 7;
        return ROMRX_STARTED;                      // caller: buffer now dirty
      case 7:                                      // data nibbles, then ck hi, ck lo, F7
        if (b == 0xF7) {                           // the last decoded byte is the checksum
          state = 0;
          if (odd || !pend || last != sum) return ROMRX_ERROR;
          if (!size) {                             // block 0 fixes the size
            if (cnt < 128 || cnt % 128 || D650_ROM_SIZE % cnt) return ROMRX_ERROR;
            size = cnt;
          } else if (cnt != size) return ROMRX_ERROR;
          got |= (uint16_t)(1u << blk);
          return ROMRX_BLOCK;
        }
        if (b > 0x0F) { state = 0; return ROMRX_ERROR; }
        if (!odd) { hi = b; odd = true; return ROMRX_NONE; }
        odd = false;
        if (pend) {                                // previous byte was data: write it
          if ((uint32_t)base + cnt >= D650_ROM_SIZE || (size && cnt >= size)) { state = 0; return ROMRX_ERROR; }
          buf[base + cnt++] = last;
          sum = (uint8_t)(sum + last);
        }
        last = (uint8_t)((hi << 4) | b); pend = true;
        return ROMRX_NONE;
      case 10:                                     // end marker payload
        if (b != 0x00) { state = 0; return ROMRX_ERROR; }
        state = 11; return ROMRX_NONE;
      case 11: {                                   // end terminator
        state = 0;
        if (b != 0xF7) return ROMRX_ERROR;
        const bool ok = size && got == (uint16_t)((1u << (D650_ROM_SIZE / size)) - 1);
        got = 0; size = 0;
        return ok ? ROMRX_DONE : ROMRX_ERROR;
      }
      default: state = 0; return ROMRX_NONE;
    }
  }

  uint8_t *buf = nullptr;   // 2048-byte destination, set once by the owner
};
