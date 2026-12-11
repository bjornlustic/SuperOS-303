#pragma once
// fram_migrate.h -- one-time migration of the 32-step FRAM store into the
// 64-step one (SUPEROS_FRAM builds). Include AFTER the codecs.
//
// The 32-step store lives in the FramEeprom arena at 0x00000 ("S3F2"); this
// firmware runs on the arena at 0x40000 ("S6F1"). flash_persist_begin() calls this when
// mount() finds the new arena unformatted next to a valid old one. Every old
// record is decoded with the old map below and written into the new arena in
// the 64-step layouts: steps 33-64 empty (REST, no pitch, no ratchet, no
// probability, no filter CV), lengths and every other field unchanged. The old
// arena is only read, and the new arena header is committed only after this
// returns, so a power cut at any point leaves the next boot to start the
// migration again from the untouched old store. The d650 area (0x20000) is
// never touched.
//
// Accepted signatures on the "S3F2" arena (same block-id map, same poly /
// track / settings records):
//   "superOS-s32b"  60-byte pattern with ratchet[8] (a missing filter-CV range
//                   reads as blank)
//   "superOS-s32a"  52-byte pattern, ratchets in the probability region's trit
//                   tail. Those ratchets move into the variation-1 pattern's
//                   ratchet[], as s32b keeps them.
// Anything else is not migrated: the new arena is committed empty and
// Engine::Load formats it.

#ifdef __AVR__
#include <avr/wdt.h>
#define FRAM_MIG_WDT() wdt_reset()
#else
#define FRAM_MIG_WDT()
#endif

// The 32-step map (NUM_SLOTS 64): block ids and
// region sizes. Patterns 4 x 60 B per record (dense overflow 60 B), poly 2 x
// 120 B (overflow 115 B), tracks 2 x 104 B, probability 3 x 80 B (overflow
// 96 B), filter CV 3 x 75 B.
namespace s32 {
static constexpr uint8_t  STEPS = 32;
static constexpr uint8_t  LAYOUT_A = 1, LAYOUT_B = 2;   // s32a, s32b
static constexpr uint16_t PAT = 0, PATX = 48, POLY = 240, POLYX = 272, TRACK = 336,
                          SETTINGS = 340, PROB = 341, PROBX = 363, FCV = 427;
static constexpr uint8_t  PAT_REGION = 60, PAT_LEN = 60, POLY_REGION = 120,
                          POLY_LEN = 115, PROB_REGION = 80, FCV_REGION = 75;
}

static_assert(MAX_STEPS == 64 && NUM_SLOTS == 64, "migration targets 64 steps x 64 slots");

// Pattern: trimmed region [n][meta 12][time 8][ratchet 8][n pitch], or n = 0xFF
// for the dense 60 B record (pitch 32, time 8, meta 12, ratchet 8). s32a has
// no ratchet block: [n][meta 12][time 8][n pitch], dense 52 B. Out is the
// 64-step serialize_pattern() layout.
__attribute__((noinline)) inline void fram_mig_patterns(FramEeprom &old, uint8_t layout) {
  constexpr uint8_t T = MAX_STEPS, M = MAX_STEPS + MAX_STEPS / 4,
                    R = MAX_STEPS + MAX_STEPS / 4 + METADATA_SIZE;
  uint8_t blk[4 * s32::PAT_REGION];
  for (uint8_t g = 0; g < 48; ++g) {
    FRAM_MIG_WDT();
    if (old.read(uint16_t(s32::PAT + g), blk, sizeof(blk)) != sizeof(blk)) continue;
    for (uint8_t k = 0; k < 4; ++k) {
      const uint8_t pidx = uint8_t(g * 4 + k);
      const uint8_t *r = blk + k * s32::PAT_REGION;
      uint8_t out[PATTERN_SIZE];
      memset(out, PITCH_EMPTY, MAX_STEPS);
      memset(out + T, 0, PATTERN_SIZE - T);
      const bool b = (layout == s32::LAYOUT_B);
      if (r[0] == 0xFF) {
        uint8_t d[s32::PAT_LEN];
        const uint8_t len = b ? s32::PAT_LEN : uint8_t(s32::PAT_LEN - 8);
        if (old.read(uint16_t(s32::PATX + pidx), d, len) != len) continue;
        memcpy(out, d, 32);
        memcpy(out + T, d + 32, 8);
        memcpy(out + M, d + 40, METADATA_SIZE);
        if (b) memcpy(out + R, d + 52, 8);
      } else {
        const uint8_t n = (r[0] > s32::STEPS) ? s32::STEPS : r[0];
        memcpy(out + M, r + 1, METADATA_SIZE);
        memcpy(out + T, r + 13, 8);
        if (b) memcpy(out + R, r + 21, 8);
        memcpy(out, r + (b ? 29 : 21), n);
      }
      g_flash.write(uint16_t(FB_PATTERN_BASE + pidx), out, PATTERN_SIZE);
    }
  }
}

// Poly: trimmed region [c][time 8][acc 4][sld 4][dir][len][c chords x 3], or
// c = 0xFF for the dense 115 B record (32 chords x 3, time 8, acc 4, sld 4,
// count, dir, len). Out is the 64-step serialize() layout.
__attribute__((noinline)) inline void fram_mig_poly(FramEeprom &old) {
  uint8_t blk[2 * s32::POLY_REGION];
  for (uint8_t g = 0; g < 32; ++g) {
    FRAM_MIG_WDT();
    if (old.read(uint16_t(s32::POLY + g), blk, sizeof(blk)) != sizeof(blk)) continue;
    for (uint8_t k = 0; k < 2; ++k) {
      const uint8_t slot = uint8_t(g * 2 + k);
      const uint8_t *r = blk + k * s32::POLY_REGION;
      uint8_t out[POLY_BLOB_SIZE];
      poly_blank_blob(out);
      if (r[0] == 0xFF) {
        uint8_t d[s32::POLY_LEN];
        if (old.read(uint16_t(s32::POLYX + slot), d, sizeof(d)) != sizeof(d)) continue;
        memcpy(out, d, 96);
        memcpy(out + POLY_TIME_OFF, d + 96, 8);
        memcpy(out + POLY_ACC_OFF, d + 104, 4);
        memcpy(out + POLY_SLD_OFF, d + 108, 4);
        out[POLY_CNT_OFF] = d[112];
        out[POLY_DIR_OFF] = d[113];
        out[POLY_LEN_OFF] = d[114];
      } else {
        const uint8_t c = (r[0] > s32::STEPS) ? s32::STEPS : r[0];
        memcpy(out, r + 19, size_t(c) * 3);
        memcpy(out + POLY_TIME_OFF, r + 1, 8);
        memcpy(out + POLY_ACC_OFF, r + 9, 4);
        memcpy(out + POLY_SLD_OFF, r + 13, 4);
        out[POLY_CNT_OFF] = c;
        out[POLY_DIR_OFF] = r[17];
        out[POLY_LEN_OFF] = r[18];
      }
      g_flash.write(uint16_t(FB_POLY_BASE + slot), out, POLY_BLOB_SIZE);
    }
  }
}

// Tracks: 2 x 104 B per record, step-count independent; split one per cell.
__attribute__((noinline)) inline void fram_mig_tracks(FramEeprom &old) {
  uint8_t blk[2 * FB_TRACK_LEN];
  for (uint8_t g = 0; g < 4; ++g) {
    if (old.read(uint16_t(s32::TRACK + g), blk, sizeof(blk)) != sizeof(blk)) continue;
    WriteTrackAt(uint8_t(g * 2), blk);
    WriteTrackAt(uint8_t(g * 2 + 1), blk + FB_TRACK_LEN);
  }
}

// s32a ratchet: count 0 / 2 / 3 for each step of slot's variation-1 pattern,
// written into the migrated pattern cell's ratchet[] (2 bits per step).
inline void fram_mig_ratchets(uint8_t slot, const uint8_t *count32) {
  uint8_t pat[PATTERN_SIZE];
  const uint16_t id = uint16_t(FB_PATTERN_BASE + pattern_index_of(slot, 0));
  if (g_flash.read(id, pat, PATTERN_SIZE) != PATTERN_SIZE) return;   // no pattern, nothing to ratchet
  uint8_t *rat = pat + PATTERN_LEN_OFF + 1;
  bool any = false;
  for (uint8_t st = 0; st < s32::STEPS; ++st) {
    if (count32[st] < 2) continue;
    rat[st >> 2] = uint8_t((rat[st >> 2] & ~(0x03u << ((st & 3) * 2))) |
                           ((count32[st] & 0x03u) << ((st & 3) * 2)));
    any = true;
  }
  if (any) g_flash.write(id, pat, PATTERN_SIZE);
}

// Probability: region [n][armed 4][up-double 4][2 B per armed step], or
// n = 0xFF for the dense 96 B table. Out is 3 B per step, 64 steps. s32a adds
// the ratchet tail at [73..79] (5 steps per byte, base 3: 0 none, 1 = 2x,
// 2 = 3x) and keeps dense ratchets in b2 bits 2:1; both move to the pattern.
__attribute__((noinline)) inline void fram_mig_prob(FramEeprom &old, uint8_t layout) {
  uint8_t blk[3 * s32::PROB_REGION];
  for (uint8_t g = 0; g < 22; ++g) {
    FRAM_MIG_WDT();
    if (old.read(uint16_t(s32::PROB + g), blk, sizeof(blk)) != sizeof(blk)) continue;
    for (uint8_t k = 0; k < 3; ++k) {
      const uint8_t slot = uint8_t(g * 3 + k);
      if (slot >= NUM_SLOTS) break;
      const uint8_t *r = blk + k * s32::PROB_REGION;
      uint8_t out[FB_PROB_LEN];
      memset(out, 0, sizeof(out));
      if (r[0] == 0xFF) {
        if (old.read(uint16_t(s32::PROBX + slot), out, 3 * s32::STEPS) != 3 * s32::STEPS)
          memset(out, 0, sizeof(out));
      } else {
        uint8_t seen = 0;
        for (uint8_t step = 0; step < s32::STEPS && seen < r[0]; ++step) {
          if (!((r[1 + (step >> 3)] >> (step & 7)) & 1)) continue;
          out[step * 3]     = r[9 + seen * 2];
          out[step * 3 + 1] = r[9 + seen * 2 + 1];
          out[step * 3 + 2] = (r[5 + (step >> 3)] >> (step & 7)) & 1;
          ++seen;
        }
      }
      if (layout == s32::LAYOUT_A) {
        uint8_t count[s32::STEPS];
        for (uint8_t st = 0; st < s32::STEPS; ++st) {
          count[st] = uint8_t((out[st * 3 + 2] >> 1) & 0x03);
          out[st * 3 + 2] &= 0x01;
        }
        if (r[0] != 0xFF)
          for (uint8_t b = 0; b < 7; ++b) {
            uint8_t v = r[73 + b];
            for (uint8_t i = 0; i < 5; ++i, v = uint8_t(v / 3)) {
              const uint8_t st = uint8_t(b * 5 + i);
              if (st < s32::STEPS && (v % 3)) count[st] = uint8_t(v % 3 + 1);
            }
          }
        fram_mig_ratchets(slot, count);
      }
      WriteProbAt(slot, out);
    }
  }
}

// Filter CV: region [val 32][kt 32][flags 8][pdef][pkt][floor].
__attribute__((noinline)) inline void fram_mig_fcv(FramEeprom &old) {
  uint8_t blk[3 * s32::FCV_REGION];
  for (uint8_t g = 0; g < 22; ++g) {
    FRAM_MIG_WDT();
    if (old.read(uint16_t(s32::FCV + g), blk, sizeof(blk)) != sizeof(blk)) continue;
    for (uint8_t k = 0; k < 3; ++k) {
      const uint8_t slot = uint8_t(g * 3 + k);
      if (slot >= NUM_SLOTS) break;
      const uint8_t *r = blk + k * s32::FCV_REGION;
      uint8_t out[FCV_REGION];
      memset(out, 0, sizeof(out));
      memcpy(out + FCV_VAL_OFF, r, 32);
      memcpy(out + FCV_KT_OFF, r + 32, 32);
      memcpy(out + FCV_FLG_OFF, r + 64, 8);
      out[FCV_PDEF_OFF]  = r[72];
      out[FCV_PKT_OFF]   = r[73];
      out[FCV_FLOOR_OFF] = r[74];
      // Not WriteFcvAt: it skips a blank lane, and a blank lane here can still
      // carry a custom floor that only reads back if the cell exists.
      if (fcv_region_blank(out) && (!r[74] || r[74] == FCV_FLOOR_DEF)) continue;
      g_flash.write(uint16_t(FB_FCV_BASE + slot), out, FCV_REGION);
    }
  }
}

// Settings: same 32 B layout; only the signature changes. A short (no
// var2/var3) record is padded with the defaults PersistentSettings::Load uses.
// Returns the old layout (s32::LAYOUT_A / LAYOUT_B), 0 = not migratable.
__attribute__((noinline)) inline uint8_t fram_mig_settings(FramEeprom &old) {
  uint8_t b[FB_SETTINGS_LEN];
  b[22] = 2; b[23] = 3;
  memset(b + 24, 0, FB_SETTINGS_LEN - 24);
  b[FB_SETTINGS_LFO_OFF + 1] = 0x05;   // no LFO bytes: off, 1/4, depth 64, speed 64
  b[FB_SETTINGS_LFO_OFF + 2] = 64;
  b[FB_SETTINGS_LFO_OFF + 3] = 64;     // free-run speed
  if (old.read(s32::SETTINGS, b, FB_SETTINGS_LEN) < 22) return 0;
  const char *sig = reinterpret_cast<const char *>(b);
  const uint8_t layout = (strncmp(sig, "superOS-s32b", 12) == 0) ? s32::LAYOUT_B
                       : (strncmp(sig, "superOS-s32a", 12) == 0) ? s32::LAYOUT_A : 0;
  if (!layout) return 0;
  memcpy(b, sig_pew, kSigEepromLen);
  g_flash.write(FB_SETTINGS, b, FB_SETTINGS_LEN);
  return layout;
}

inline void fram_migrate_s32() {
  FramEeprom old(FramEeprom::kArenaS32, '3', '2');
  const uint8_t layout = fram_mig_settings(old);
  if (!layout) return;
  fram_mig_tracks(old);
  fram_mig_patterns(old, layout);   // before prob: s32a ratchets land in these
  fram_mig_poly(old);
  fram_mig_prob(old, layout);
  fram_mig_fcv(old);                // s32a has none: its ids read as absent
}
