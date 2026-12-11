// flash_persist.h -- the logical block-id map over the block store
// (fram_eeprom.h) and the single store instance.
#pragma once
#include "fram_eeprom.h"

// The id space below addresses every slot on the device (4 groups x 16 = 64) in
// all three variations. It is not a storage promise: records exist only for
// what is actually written, and the live set must fit the arena
// (FE_RECORD_PAGES). Past that, write() refuses NEW blocks while existing ones
// can still be updated -- saving stops, nothing stored is lost.
// The last MAX_STEPS/4 is the per-step ratchet block (Sequence::ratchet[]). 60 at MAX_STEPS = 32.
static constexpr uint8_t FB_PATTERN_LEN_ONE = MAX_STEPS + (MAX_STEPS / 4) + METADATA_SIZE + (MAX_STEPS / 4);

// FRAM (64 steps per section). No record budget: every block id owns a fixed
// 256-byte cell, so each item is stored DENSE in a cell of its own, in exactly
// its RAM layout, and read straight into place with no staging buffer.
//   FB_PATTERN_BASE + var*64 + slot : pattern, PATTERN_SIZE (108) B
//   FB_POLY_BASE + slot              : poly var3, POLY_BLOB_SIZE (227) B
//   FB_TRACK_BASE + track            : track, FB_TRACK_LEN (104) B
//   FB_SETTINGS                      : settings, FB_SETTINGS_LEN (32) B
//   FB_PROB_BASE + slot              : probability table, 3 * MAX_STEPS (192) B
//   FB_FCV_BASE + slot               : filter-CV lane, FCV_REGION (147) B
// 393 ids. A 32-step store is migrated on first boot (fram_migrate.h); its map is spelled out there.
static constexpr uint16_t FB_PATTERN_BASE = 0;
static constexpr uint16_t FB_POLY_BASE    = uint16_t(FB_PATTERN_BASE + 3 * NUM_SLOTS);
static constexpr uint16_t FB_TRACK_BASE   = uint16_t(FB_POLY_BASE + NUM_SLOTS);
static constexpr uint16_t FB_SETTINGS     = uint16_t(FB_TRACK_BASE + 8);
static constexpr uint16_t FB_PROB_BASE    = uint16_t(FB_SETTINGS + 1);
static constexpr uint16_t FB_FCV_BASE     = uint16_t(FB_PROB_BASE + NUM_SLOTS);
static_assert(FB_FCV_BASE + NUM_SLOTS <= FE_MAX_BLOCKS, "block id map overflows the index");
static_assert(FB_PATTERN_LEN_ONE <= FE_MAX_PAYLOAD, "pattern must fit one cell");

// Per-step filter CV lane (variation 1 / the CV voice). Own block range, like
// probability, so it is independent of the pattern blob; a store without these
// ids reads them as absent.
//
// Region layout (FCV_REGION bytes per slot; offsets at MAX_STEPS = 32, with
// the 64-step FRAM build's in brackets):
//   [0..31]   [0..63]    filter CV per step, 0 = UNSET -> the pattern default
//   [32..63]  [64..127]  keytrack per step,  0 = UNSET -> the pattern default
//   [64..71]  [128..143] 2 bits/step: bit0 = enabled (panel ACCENT), bit1 = glide (SLIDE)
//   [72]      [144]      pattern default filter CV
//   [73]      [145]      pattern default keytrack
//   [74]      [146]      floor: the CV at which the filter is fully closed (about 54
//             with the panel CUT OFF knob at mid travel)
static constexpr uint8_t  FCV_VAL_OFF   = 0;
static constexpr uint8_t  FCV_KT_OFF    = uint8_t(FCV_VAL_OFF + MAX_STEPS);
static constexpr uint8_t  FCV_FLG_OFF   = uint8_t(FCV_KT_OFF + MAX_STEPS);
static constexpr uint8_t  FCV_PDEF_OFF  = uint8_t(FCV_FLG_OFF + MAX_STEPS / 4);
static constexpr uint8_t  FCV_PKT_OFF   = uint8_t(FCV_PDEF_OFF + 1);
static constexpr uint8_t  FCV_FLOOR_OFF = uint8_t(FCV_PKT_OFF + 1);
static constexpr uint8_t  FCV_REGION    = uint8_t(FCV_FLOOR_OFF + 1);   // 75 (147 at 64 steps)
static constexpr uint8_t  FCV_FLOOR_DEF = 54;

// Serialized sizes.
static constexpr uint8_t FB_TRACK_LEN    = 104;  // p_chain[32] + last[8] + transpose[64]; == TRACK_BYTES (asserted in engine.h)
static constexpr uint8_t FB_SETTINGS_LFO_OFF = uint8_t(24 + NUM_SLOTS / 8); // after the var3 poly bitmap
static constexpr uint8_t FB_SETTINGS_LEN = uint8_t(FB_SETTINGS_LFO_OFF + 4);   // + LFO shape/rate/depth/speed
static constexpr uint8_t FB_PROB_LEN     = uint8_t(3 * MAX_STEPS); // 192 <= FE_MAX_PAYLOAD

typedef FramEeprom PersistStore;
extern PersistStore g_flash;

inline bool ReadTrackAt(uint8_t track, uint8_t *dst /* FB_TRACK_LEN */) {
  return g_flash.read(uint16_t(FB_TRACK_BASE + track), dst, FB_TRACK_LEN) == FB_TRACK_LEN;
}
inline bool WriteTrackAt(uint8_t track, const uint8_t *src /* FB_TRACK_LEN */) {
  return g_flash.write(uint16_t(FB_TRACK_BASE + track), src, FB_TRACK_LEN);
}

// Mount the arena (formats if blank). A first mount next to a valid 32-step store migrates it (fram_migrate.h,
// included from persistent_settings.h) and only then commits the new arena.
inline void fram_migrate_s32();
inline bool flash_persist_begin() {
  if (g_flash.mount() == FramEeprom::kMigrate) {
    fram_migrate_s32();
    g_flash.commit();
  }
  return true;
}
