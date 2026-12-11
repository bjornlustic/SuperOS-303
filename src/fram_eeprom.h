#pragma once
// fram_eeprom.h -- FRAM-backed block store, API-compatible with FlashEeprom.
// CY15B104Q 512 KB SPI FRAM (v1.2b CPU board). Same logical block-id space as
// the flash arena but with none of its mechanics: no banks, no GC, no wear
// budget (~10^13 cycles), and no CPU-halting SPM page writes -- SPI runs with
// interrupts live, so saves can never stall the sequencer, LED ISR, or UART.
//
// Layout: 16-byte arena header at the arena base, then one fixed 256-byte cell
// per block id:
//   cell(id) = base + 16 + id * 256
//   cell[0] = 0xA7 magic   cell[1] = payload len (1..FE_MAX_PAYLOAD)
//   cell[2..3] = CRC16-CCITT of payload (lo, hi)   cell[4..] = payload
// Two arenas exist on the FRAM, never overlapping each other or the d650 area
// (FR_D650_BASE = 0x20000..0x20FFF, combined.h):
//   0x00000  "S3F2"  the 32-step store (sig "superOS-s32b").
//                    Read only by the one-time migration (fram_migrate.h); this
//                    firmware never writes it, so it stays as a fallback copy.
//   0x40000  "S6F1"  the 64-step store this firmware runs on. FE_MAX_BLOCKS
//                    (449) cells end at 0x5C110, under the 0x7FFFC probe word.
// The rest of the 512 KB is free.
//
// Fresh (or garbage) FRAM is caught twice: the arena header magic triggers a
// one-time format on first mount, and the per-cell CRC rejects stray data.
// Power-cut safety: write() kills the cell magic first, then payload, then the
// full header. A cut anywhere leaves the cell reading as absent (never torn);
// losing the in-flight block is the accepted cost of a single-copy layout.

#include "fram.h"
#include "flash_eeprom.h"   // FE_MAX_BLOCKS / FE_MAX_PAYLOAD / fe_crc16

class FramEeprom {
public:
  typedef uint8_t (*ProgramFn)(uint16_t abs_page, const uint8_t *buf256);
  typedef void    (*ReadFn)(uint16_t abs_page, uint8_t *buf256);

  static constexpr uint32_t kArenaS32 = 0;           // 32-step store, header "S3F2"
  static constexpr uint32_t kArena64  = 0x40000UL;   // 64-step store, header "S6F1"
  static constexpr uint32_t kCellBase = 16;          // relative to the arena base
  static constexpr uint32_t kCellSize = 256;
  static constexpr uint8_t  kMagic    = 0xA7;

  // mount() results.
  static constexpr uint8_t kMounted  = 0;   // header valid, store as left
  static constexpr uint8_t kFormatted = 1;  // fresh FRAM: formatted, header written
  static constexpr uint8_t kMigrate  = 2;   // cells cleared next to a valid 32-step
                                            // store; header NOT written: migrate,
                                            // then commit()

  explicit FramEeprom(uint32_t base = kArena64, char tag = '6', char ver = '1')
      : base_(base), tag_(tag), ver_(ver) {}

  // Page-hook args accepted for FlashEeprom drop-in compatibility; unused.
  bool begin(ProgramFn, ReadFn) { return begin(); }
  bool begin() { mount(); return true; }

  uint8_t mount() {
    Fram::init();
    if (header_ok(base_, tag_, ver_)) return kMounted;
    // A valid 32-step store next door is a known FRAM: keep the d650 area and
    // leave the header off, so a power cut during the migration that follows
    // reads as "not migrated" and the next boot starts it again from the
    // untouched 32-step store.
    const bool s32 = (base_ != kArenaS32) && header_ok(kArenaS32, '3', '2');
    if (!s32) {
      // First mount of a fresh/unknown FRAM: also kill the d650 area magics
      // (combined.h map at 0x20000) so random FRAM contents can never
      // masquerade as valid emulator settings or a stored mask ROM. Explicit
      // format() calls (SuperOS layout change) leave the d650 area alone.
      const uint8_t dead2[2] = {0, 0};
      Fram::write(0x20001UL, dead2, 2);
    }
    clear_cells();
    if (s32) return kMigrate;
    commit();
    return kFormatted;
  }

  // Returns the stored payload length (clamped to dst_cap), 0 if absent/bad.
  // No payload-sized buffer: the record is read straight into dst and checked
  // there (dst is undefined after a 0 return). A record longer than dst_cap is
  // CRC-checked in 16-byte chunks first, then the head re-read into dst.
  uint8_t read(uint16_t id, uint8_t *dst, uint8_t dst_cap) {
    if (id >= FE_MAX_BLOCKS || dst_cap == 0) return 0;
    uint8_t hdr[4];
    Fram::read(cell(id), hdr, 4);
    if (hdr[0] != kMagic) return 0;
    const uint8_t len = hdr[1];
    if (len == 0 || len > FE_MAX_PAYLOAD) return 0;
    const uint16_t want = uint16_t(hdr[2]) | (uint16_t(hdr[3]) << 8);
    if (len <= dst_cap) {
      Fram::read(cell(id) + 4, dst, len);
      return (fe_crc16(0xFFFF, dst, len) == want) ? len : 0;
    }
    uint16_t crc = 0xFFFF;
    uint8_t chunk[16];
    for (uint8_t off = 0; off < len; off = uint8_t(off + sizeof(chunk))) {
      const uint8_t n = (len - off < sizeof(chunk)) ? uint8_t(len - off) : uint8_t(sizeof(chunk));
      Fram::read(cell(id) + 4 + off, chunk, n);
      crc = fe_crc16(crc, chunk, n);
    }
    if (crc != want) return 0;
    Fram::read(cell(id) + 4, dst, dst_cap);
    return dst_cap;
  }

  bool write(uint16_t id, const uint8_t *src, uint8_t len) {
    if (id >= FE_MAX_BLOCKS || len == 0 || len > FE_MAX_PAYLOAD) return false;
    const uint16_t crc = fe_crc16(0xFFFF, src, len);
    uint8_t hdr[4] = {kMagic, len, uint8_t(crc), uint8_t(crc >> 8)};
    const uint8_t dead = 0;
    Fram::write(cell(id), &dead, 1);        // invalidate first (power-cut safe)
    Fram::write(cell(id) + 4, src, len);
    Fram::write(cell(id), hdr, 4);          // header last = commit
    return true;
  }

  bool format() {
    clear_cells();
    commit();
    return true;
  }

  // Write the arena header: from here on mount() returns kMounted.
  void commit() {
    const uint8_t h[4] = {'S', uint8_t(tag_), 'F', uint8_t(ver_)};
    Fram::write(base_, h, 4);
  }

  // Shims for callers written against the flash arena's GC bookkeeping: FRAM
  // never runs out of append room, so there is no GC pressure and maintain()
  // has nothing to do.
  uint16_t free_pages() const { return 0xFFFF; }
  bool maintain(uint8_t) { return true; }

private:
  uint32_t base_;
  char tag_, ver_;

  uint32_t cell(uint16_t id) const { return base_ + kCellBase + uint32_t(id) * kCellSize; }
  static bool header_ok(uint32_t base, char tag, char ver) {
    uint8_t h[4];
    Fram::read(base, h, 4);
    return h[0] == 'S' && h[1] == uint8_t(tag) && h[2] == 'F' && h[3] == uint8_t(ver);
  }
  // Invalidate every cell, header first so the arena reads as unformatted
  // until commit().
  void clear_cells() {
    const uint8_t dead = 0;
    Fram::write(base_, &dead, 1);
    for (uint16_t id = 0; id < FE_MAX_BLOCKS; ++id)
      Fram::write(cell(id), &dead, 1);
  }
};
