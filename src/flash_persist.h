// flash_persist.h -- device glue between the persistence layer and the flash
// block store (flash_eeprom.h). Provides the page program/read hooks, the
// single FlashEeprom instance, and the logical block-id map.
#pragma once
#include <Arduino.h>
#include "flash_store.h"   // flash_write_page / pgm_read_byte_far / arena bounds
#include "flash_eeprom.h"
#ifdef SUPEROS_FRAM
#include "fram_eeprom.h"   // FRAM board: block store lives on the SPI FRAM
#endif

// The id space below addresses every slot on the device (4 groups x 16 = 64) in
// all three variations. It is not a storage promise: records exist only for
// what is actually written, and the live set must fit the arena
// (FE_RECORD_PAGES). Past that, write() refuses NEW blocks while existing ones
// can still be updated -- saving stops, nothing stored is lost.
// +MAX_STEPS/4 for the per-step ratchet block (Sequence::ratchet[]).
// 60 at MAX_STEPS = 32.
static constexpr uint8_t FB_PATTERN_LEN_ONE = MAX_STEPS + (MAX_STEPS / 4) + METADATA_SIZE + (MAX_STEPS / 4);

#ifndef SUPEROS_FRAM
// Logical block ids (must stay < FE_MAX_BLOCKS). Patterns and probability are
// both stored TRIMMED, several per page; poly, tracks and settings get a page
// each. Pattern ids use a flat variation-major index (var*NUM_SLOTS + slot,
// var 0/1 = the CV+MIDI pair, var 2 = mono var3), so all three variations share
// one id space -- see pattern_codec.h.
//   FB_PATTERN_BASE .. +47             : pattern groups, PAT_PER_BLOCK per block
//   FB_PATX_BASE .. +191               : dense pattern overflow, one per (slot,var)
//   FB_POLY_BASE .. / FB_POLYX_BASE ..  : poly var3 groups + dense overflow
//   FB_TRACK_BASE .. +3                : track pairs (2 tracks per record)
//   FB_SETTINGS                        : settings
//   FB_PROB_BASE .. / FB_PROBX_BASE .. : probability groups + dense overflow
//
// Full budget at MAX_STEPS = 32, everything armed:
// 48 pattern + 32 poly + 22 prob + 4 track + 1 settings = 107 pages.
static constexpr uint8_t  PAT_REGION     = 60;
static constexpr uint8_t  PAT_PER_BLOCK  = 4;
// +MAX_STEPS/4 for the per-step ratchet block.
static constexpr uint8_t  PAT_FIXED      = uint8_t(1 + METADATA_SIZE + MAX_STEPS / 4 + MAX_STEPS / 4); // 29
static constexpr uint8_t  PAT_SPARSE_MAX = PAT_REGION - PAT_FIXED;  // 31
// PAT_SPARSE_MAX (31) is one short of MAX_STEPS (32): a pattern whose last
// pitch slot (index 31) is written spills to the dense-overflow record
// (FB_PATX_BASE). Only a completely full pattern hits it.
static_assert(PAT_SPARSE_MAX >= 1 && PAT_SPARSE_MAX < PAT_REGION, "pattern sparse ceiling sane");
static constexpr uint8_t  FB_PATTERN_BLK_LEN = PAT_PER_BLOCK * PAT_REGION;   // 240
static constexpr uint16_t FB_PATTERN_COUNT   = uint16_t(3 * NUM_SLOTS);      // 192
static constexpr uint16_t FB_PATTERN_BASE = 0;
static constexpr uint16_t FB_PATTERN_BLOCKS =
    uint16_t((FB_PATTERN_COUNT + PAT_PER_BLOCK - 1) / PAT_PER_BLOCK);        // 48
static constexpr uint16_t FB_PATX_BASE  = uint16_t(FB_PATTERN_BASE + FB_PATTERN_BLOCKS);
// Poly var3, trimmed to the chords actually used (see poly_codec.h). The trim
// fixed part at 32 steps is 19 B, so a full 32-chord voice is 19 + 96 = 115 B
// and the dense overflow is unreachable (kept for safety).
static constexpr uint8_t  POLY_REGION      = 120;  // 2 per 242-byte record
static constexpr uint8_t  POLY_PER_BLOCK   = 2;
static constexpr uint8_t  POLY_SPARSE_MAX  = (POLY_REGION - 19) / 3;   // 33 >= 32 chords
static constexpr uint8_t  FB_POLY_BLK_LEN  = POLY_PER_BLOCK * POLY_REGION;  // 240
static constexpr uint16_t FB_POLY_BLOCKS   =
    uint16_t((NUM_SLOTS + POLY_PER_BLOCK - 1) / POLY_PER_BLOCK);           // 32
static constexpr uint16_t FB_POLY_BASE  = uint16_t(FB_PATX_BASE + FB_PATTERN_COUNT);
static constexpr uint16_t FB_POLYX_BASE = uint16_t(FB_POLY_BASE + FB_POLY_BLOCKS);
// Tracks are paired 2 per record (2 x 104 = 208 <= 242): 8 tracks -> 4 ids.
static constexpr uint8_t  TRACK_PER_BLOCK = 2;
static constexpr uint16_t FB_TRACK_BASE = uint16_t(FB_POLYX_BASE + NUM_SLOTS);
static constexpr uint16_t FB_TRACK_BLOCKS = uint16_t((8 + TRACK_PER_BLOCK - 1) / TRACK_PER_BLOCK);
static constexpr uint16_t FB_SETTINGS   = uint16_t(FB_TRACK_BASE + FB_TRACK_BLOCKS);
static_assert(FB_PATTERN_BLK_LEN <= FE_MAX_PAYLOAD, "pattern group must fit one record");
static_assert(PAT_FIXED + PAT_SPARSE_MAX <= PAT_REGION, "pattern region too small");

// Step-probability tables (variation 1 only). RAM and SysEx keep 3 bytes/step
// (b0 accent+slide levels, b1 down+up levels, b2 up-double), but STORAGE is
// sparse: a table is almost always a few armed steps in a field of zeros.
// Region layout (PROB_REGION bytes per slot, offsets for MAX_STEPS = 32):
//   [0]       armed-step count n, or 0xFF = stored in the dense overflow block
//   [1..4]    armed-step bitmap   [5..8] up-double bitmap
//   [9..72]   2 bytes per armed step, ascending: b0, b1
//   [73..79]  ratchet tail (b2 bits 2:1), trit-packed 5 steps/byte, fixed
//             offset; a zero tail means no ratchets
//             (constants + codec in prob_codec.h)
static constexpr uint8_t  PROB_SLOTS_PER_BLOCK = 3;
static constexpr uint8_t  PROB_REGION          = 80;
static constexpr uint8_t  PROB_FIXED           = uint8_t(1 + 2 * (MAX_STEPS / 8)); // 9
static constexpr uint8_t  PROB_SPARSE_MAX      = MAX_STEPS;  // 9 + 2*32 = 73 <= 80: overflow unreachable
static constexpr uint8_t  FB_PROB_BLK_LEN      = PROB_SLOTS_PER_BLOCK * PROB_REGION; // 240
static constexpr uint16_t FB_PROB_BLOCKS       =
    uint16_t((NUM_SLOTS + PROB_SLOTS_PER_BLOCK - 1) / PROB_SLOTS_PER_BLOCK);
static constexpr uint16_t FB_PROB_BASE  = uint16_t(FB_SETTINGS + 1);
static constexpr uint16_t FB_PROBX_BASE = uint16_t(FB_PROB_BASE + FB_PROB_BLOCKS);
static_assert(FB_PROB_BLK_LEN <= FE_MAX_PAYLOAD, "probability group must fit one record");
static_assert(PROB_FIXED + 2 * PROB_SPARSE_MAX <= PROB_REGION, "sparse region too small");
static_assert(FB_PROBX_BASE + NUM_SLOTS <= FE_MAX_BLOCKS, "block id map overflows the index");
// The group-block worst case (107) exceeds the 105 usable pages; a device
// with every slot and every step armed would fail to store the last two
// groups (they still play from RAM until power-off). The assert is a soft
// ceiling on the id map, not the live set.
static_assert(FB_PATTERN_BLOCKS + FB_POLY_BLOCKS + FB_PROB_BLOCKS +
                  FB_TRACK_BLOCKS + 1 <= FE_MAX_BLOCKS,
              "block-id map must index the whole live set");
#else
// FRAM (64 steps per section). No record budget: every block id owns a fixed
// 256-byte cell, so each item is stored DENSE in a cell of its own, in exactly
// its RAM layout, and read straight into place with no staging buffer. That is
// what keeps the stack inside the 8 KB SRAM at 64 steps: the trimmed group
// records above need a 240-byte block buffer plus a decode buffer per read.
//   FB_PATTERN_BASE + var*64 + slot : pattern, PATTERN_SIZE (108) B
//   FB_POLY_BASE + slot              : poly var3, POLY_BLOB_SIZE (227) B
//   FB_TRACK_BASE + track            : track, FB_TRACK_LEN (104) B
//   FB_SETTINGS                      : settings, FB_SETTINGS_LEN (32) B
//   FB_PROB_BASE + slot              : probability table, 3 * MAX_STEPS (192) B
//   FB_FCV_BASE + slot               : filter-CV lane, FCV_REGION (147) B
// 393 ids. A 32-step store is migrated on first boot (fram_migrate.h); its
// own map is spelled out there.
static constexpr uint16_t FB_PATTERN_BASE = 0;
static constexpr uint16_t FB_POLY_BASE    = uint16_t(FB_PATTERN_BASE + 3 * NUM_SLOTS);
static constexpr uint16_t FB_TRACK_BASE   = uint16_t(FB_POLY_BASE + NUM_SLOTS);
static constexpr uint16_t FB_SETTINGS     = uint16_t(FB_TRACK_BASE + 8);
static constexpr uint16_t FB_PROB_BASE    = uint16_t(FB_SETTINGS + 1);
static constexpr uint16_t FB_FCV_BASE     = uint16_t(FB_PROB_BASE + NUM_SLOTS);
static_assert(FB_FCV_BASE + NUM_SLOTS <= FE_MAX_BLOCKS, "block id map overflows the index");
static_assert(FB_PATTERN_LEN_ONE <= FE_MAX_PAYLOAD, "pattern must fit one cell");
#endif

// Per-step filter CV lane (variation 1 / the CV voice). Own block range, like
// probability: nothing here touches the pattern blob, so adding it needs no
// PATTERN_SIZE change and no settings-signature bump; a store without them
// reads these ids as absent.
//
// Region layout (FCV_REGION bytes per slot; offsets at MAX_STEPS = 32, with
// the 64-step FRAM build's in brackets):
//   [0..31]   [0..63]    filter CV per step, 0 = UNSET -> the pattern default
//   [32..63]  [64..127]  keytrack per step,  0 = UNSET -> the pattern default
//   [64..71]  [128..143] 2 bits/step: bit0 = enabled (panel ACCENT), bit1 = glide (SLIDE)
//   [72]      [144]      pattern default filter CV
//   [73]      [145]      pattern default keytrack
//   [74]      [146]      floor: the CV at which the filter is fully closed
static constexpr uint8_t  FCV_VAL_OFF   = 0;
static constexpr uint8_t  FCV_KT_OFF    = uint8_t(FCV_VAL_OFF + MAX_STEPS);
static constexpr uint8_t  FCV_FLG_OFF   = uint8_t(FCV_KT_OFF + MAX_STEPS);
static constexpr uint8_t  FCV_PDEF_OFF  = uint8_t(FCV_FLG_OFF + MAX_STEPS / 4);
static constexpr uint8_t  FCV_PKT_OFF   = uint8_t(FCV_PDEF_OFF + 1);
static constexpr uint8_t  FCV_FLOOR_OFF = uint8_t(FCV_PKT_OFF + 1);
static constexpr uint8_t  FCV_REGION    = uint8_t(FCV_FLOOR_OFF + 1);   // 75 (147 at 64 steps)
static constexpr uint8_t  FCV_FLOOR_DEF = 54;
#ifndef SUPEROS_FRAM
static constexpr uint8_t  FCV_SLOTS_PER_BLOCK = 3;
static constexpr uint8_t  FB_FCV_BLK_LEN = uint8_t(FCV_SLOTS_PER_BLOCK * FCV_REGION); // 225
static constexpr uint16_t FB_FCV_BLOCKS  =
    uint16_t((NUM_SLOTS + FCV_SLOTS_PER_BLOCK - 1) / FCV_SLOTS_PER_BLOCK);            // 22
static constexpr uint16_t FB_FCV_BASE = uint16_t(FB_PROBX_BASE + NUM_SLOTS);
static_assert(FB_FCV_BLK_LEN <= FE_MAX_PAYLOAD, "filter-CV group must fit one record");
static_assert(FB_FCV_BASE + FB_FCV_BLOCKS <= FE_MAX_BLOCKS,
              "filter-CV block ids overflow the index");
#endif

// Serialized sizes.
static constexpr uint8_t FB_TRACK_LEN    = 104;  // p_chain[32] + last[8] + transpose[64]; == TRACK_BYTES (asserted in engine.h)
static constexpr uint8_t FB_SETTINGS_LFO_OFF = uint8_t(24 + NUM_SLOTS / 8); // after the var3 poly bitmap
static constexpr uint8_t FB_SETTINGS_LEN = uint8_t(FB_SETTINGS_LFO_OFF + 4);   // + LFO shape/rate/depth/speed
static constexpr uint8_t FB_PROB_LEN     = uint8_t(3 * MAX_STEPS); // 192 <= FE_MAX_PAYLOAD

// Page hooks: the block store addresses absolute flash pages; program via the
// boot SPM service, read via far program-memory reads.
inline uint8_t fe_dev_program(uint16_t abs_page, const uint8_t *buf) {
  return flash_write_page(abs_page, buf);
}
inline void fe_dev_read(uint16_t abs_page, uint8_t *buf) {
  uint32_t a = (uint32_t)abs_page << 8;
  for (uint16_t i = 0; i < FE_PAGE; ++i) buf[i] = pgm_read_byte_far(a + i);
}

// Store backend: the wear-leveled internal-flash arena by default, or the
// CY15B104Q SPI FRAM on the FRAM CPU board (-DSUPEROS_FRAM). Same block-id
// map and API either way; the FRAM ignores the page hooks.
#ifdef SUPEROS_FRAM
typedef FramEeprom PersistStore;
#else
typedef FlashEeprom PersistStore;
#endif
extern PersistStore g_flash;

#ifdef SUPEROS_FRAM
inline bool ReadTrackAt(uint8_t track, uint8_t *dst /* FB_TRACK_LEN */) {
  return g_flash.read(uint16_t(FB_TRACK_BASE + track), dst, FB_TRACK_LEN) == FB_TRACK_LEN;
}
inline bool WriteTrackAt(uint8_t track, const uint8_t *src /* FB_TRACK_LEN */) {
  return g_flash.write(uint16_t(FB_TRACK_BASE + track), src, FB_TRACK_LEN);
}
#else
// Tracks, paired TRACK_PER_BLOCK per record. A fresh pair record is 0xFF-filled
// so the never-written sibling half still reads as "fresh" (LoadTrack's uninit
// detection keys on 0xFF).
inline bool ReadTrackAt(uint8_t track, uint8_t *dst /* FB_TRACK_LEN */) {
  uint8_t blk[TRACK_PER_BLOCK * FB_TRACK_LEN];
  if (g_flash.read(uint16_t(FB_TRACK_BASE + track / TRACK_PER_BLOCK), blk,
                   sizeof(blk)) != sizeof(blk))
    return false;
  memcpy(dst, blk + (track % TRACK_PER_BLOCK) * FB_TRACK_LEN, FB_TRACK_LEN);
  return true;
}
inline bool WriteTrackAt(uint8_t track, const uint8_t *src /* FB_TRACK_LEN */) {
  const uint16_t gblk = uint16_t(FB_TRACK_BASE + track / TRACK_PER_BLOCK);
  uint8_t blk[TRACK_PER_BLOCK * FB_TRACK_LEN];
  if (g_flash.read(gblk, blk, sizeof(blk)) != sizeof(blk))
    memset(blk, 0xFF, sizeof(blk));
  memcpy(blk + (track % TRACK_PER_BLOCK) * FB_TRACK_LEN, src, FB_TRACK_LEN);
  return g_flash.write(gblk, blk, sizeof(blk));
}
#endif

// Mount the arena (formats if blank). Returns false if flash is unavailable
// (e.g. SPM service not installed) -- the app then runs without persistence.
#ifdef SUPEROS_FRAM
// FRAM: a first mount next to a valid 32-step store migrates it (fram_migrate.h,
// included from persistent_settings.h) and only then commits the new arena.
inline void fram_migrate_s32();
inline bool flash_persist_begin() {
  if (g_flash.mount() == FramEeprom::kMigrate) {
    fram_migrate_s32();
    g_flash.commit();
  }
  return true;
}
#else
#ifdef SUPEROS_NO_VARIATIONS
// SUPEROS_NO_VARIATIONS: variation 2/3 and poly records left in the store are
// dead weight (up to 96 pages of a 107-page arena). Free them so new
// filter-lane and probability records always find room. A no-op once gone.
// Variation 1 is pattern index 0..NUM_SLOTS-1 (variation-major, pattern_codec.h).
inline void drop_variation_records() {
  for (uint16_t id = FB_PATTERN_BASE + NUM_SLOTS / PAT_PER_BLOCK; id < FB_PATTERN_BASE + FB_PATTERN_BLOCKS; ++id)
    g_flash.drop(id);
  for (uint16_t id = FB_PATX_BASE + NUM_SLOTS; id < FB_PATX_BASE + FB_PATTERN_COUNT; ++id)
    g_flash.drop(id);
  for (uint16_t id = FB_POLY_BASE; id < FB_TRACK_BASE; ++id)
    g_flash.drop(id);
}
#endif
inline bool flash_persist_begin() {
  const bool ok = g_flash.begin(fe_dev_program, fe_dev_read);
#ifdef SUPEROS_NO_VARIATIONS
  drop_variation_records();
#endif
  return ok;
}
#endif
