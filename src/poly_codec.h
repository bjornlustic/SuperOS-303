#pragma once
// poly_codec.h -- trimmed variation-3 poly storage codec.
//
// The dense poly blob is 227 bytes, 192 of which are chord notes (3 bytes for
// each of 64 chord slots). Stored trimmed, only chord_count chords are written.
//
// Region layout (POLY_REGION bytes), offsets derived from POLY_STEPS:
//   [0]                 chord count c (0..POLY_CHORDS), or 0xFF = dense overflow
//   [PT_TIME_OFF..]     time_data    [PT_ACC_OFF..] acc_bits   [PT_SLD_OFF..] sld_bits
//   [PT_DIR_OFF]        direction    [PT_LEN_OFF]   length
//   [POLY_TRIM_FIXED..] 3 bytes per stored chord
//
// Include AFTER the FB_* constants, PolyVoice and the g_flash instance.

static constexpr uint8_t PT_TIME_OFF     = 1;
static constexpr uint8_t PT_ACC_OFF      = uint8_t(PT_TIME_OFF + POLY_STEPS / 4);
static constexpr uint8_t PT_SLD_OFF      = uint8_t(PT_ACC_OFF + POLY_CHORDS / 8);
static constexpr uint8_t PT_DIR_OFF      = uint8_t(PT_SLD_OFF + POLY_CHORDS / 8);
static constexpr uint8_t PT_LEN_OFF      = uint8_t(PT_DIR_OFF + 1);
static constexpr uint8_t POLY_TRIM_FIXED = uint8_t(PT_LEN_OFF + 1); // count + streams, before the chords

inline void poly_trim_encode(const PolyVoice &pv, uint8_t *region, uint8_t c) {
  uint8_t dense[POLY_BLOB_SIZE];
  pv.serialize(dense);
  region[0] = c;
  memcpy(region + PT_TIME_OFF, dense + POLY_TIME_OFF, POLY_STEPS / 4);
  memcpy(region + PT_ACC_OFF,  dense + POLY_ACC_OFF,  POLY_CHORDS / 8);
  memcpy(region + PT_SLD_OFF,  dense + POLY_SLD_OFF,  POLY_CHORDS / 8);
  region[PT_DIR_OFF] = dense[POLY_DIR_OFF];
  region[PT_LEN_OFF] = dense[POLY_LEN_OFF];
  memcpy(region + POLY_TRIM_FIXED, dense, size_t(c) * 3);   // chords 0..c-1
}

inline void poly_trim_decode(PolyVoice &pv, const uint8_t *region) {
  const uint8_t c = region[0];
  uint8_t dense[POLY_BLOB_SIZE];
  memset(dense, 0, POLY_BLOB_SIZE);
  memcpy(dense, region + POLY_TRIM_FIXED, size_t(c) * 3);
  // Chords past the stored count read as empty voices, not as zeros (which
  // would decode to a real pitch).
  for (uint8_t i = c; i < POLY_CHORDS; ++i) {
    uint8_t *o = dense + i * 3;
    o[0] = uint8_t(POLY_EMPTY | (POLY_EMPTY << 6));
    o[1] = uint8_t((POLY_EMPTY >> 2) | (POLY_EMPTY << 4));
    o[2] = uint8_t((POLY_EMPTY >> 4) | (POLY_EMPTY << 2));
  }
  memcpy(dense + POLY_TIME_OFF, region + PT_TIME_OFF, POLY_STEPS / 4);
  memcpy(dense + POLY_ACC_OFF,  region + PT_ACC_OFF,  POLY_CHORDS / 8);
  memcpy(dense + POLY_SLD_OFF,  region + PT_SLD_OFF,  POLY_CHORDS / 8);
  dense[POLY_CNT_OFF] = c;
  dense[POLY_DIR_OFF] = region[PT_DIR_OFF];
  dense[POLY_LEN_OFF] = region[PT_LEN_OFF];
  pv.deserialize(dense);
}

// FRAM: one dense POLY_BLOB_SIZE record per slot (the serialize() layout).
// ReadPolyBlob fills a wire/serialize-format blob directly, so a SysEx reply
// for a non-resident slot needs no PolyVoice copy on the stack.

// What PolyVoice::Clear() serializes to.
inline void poly_blank_blob(uint8_t *raw) {
  for (uint8_t i = 0; i < POLY_CHORDS; ++i) {
    uint8_t *o = raw + i * 3;
    o[0] = uint8_t(POLY_EMPTY | (POLY_EMPTY << 6));
    o[1] = uint8_t((POLY_EMPTY >> 2) | (POLY_EMPTY << 4));
    o[2] = uint8_t((POLY_EMPTY >> 4) | (POLY_EMPTY << 2));
  }
  memset(raw + POLY_TIME_OFF, 0, POLY_CNT_OFF - POLY_TIME_OFF);
  raw[POLY_CNT_OFF] = 0;
  raw[POLY_DIR_OFF] = 0;
  raw[POLY_LEN_OFF] = 8;
}
inline void ReadPolyBlob(uint8_t abs_slot, uint8_t *raw) {
  if (g_flash.read(uint16_t(FB_POLY_BASE + abs_slot), raw, POLY_BLOB_SIZE) != POLY_BLOB_SIZE)
    poly_blank_blob(raw);
}
inline void ReadPolyAt(PolyVoice &pv, uint8_t abs_slot) {
  uint8_t dense[POLY_BLOB_SIZE];
  if (g_flash.read(uint16_t(FB_POLY_BASE + abs_slot), dense, POLY_BLOB_SIZE) == POLY_BLOB_SIZE)
    pv.deserialize(dense);
  else
    pv.Clear();
}
inline void WritePolyAt(const PolyVoice &pv, uint8_t abs_slot) {
  uint8_t dense[POLY_BLOB_SIZE];
  pv.serialize(dense);
  g_flash.write(uint16_t(FB_POLY_BASE + abs_slot), dense, POLY_BLOB_SIZE);
}
