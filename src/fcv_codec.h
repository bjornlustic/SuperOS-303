#pragma once
// fcv_codec.h -- per-step filter-CV lane storage codec (variation 1 / CV voice).
//
// Include AFTER the FB_FCV_* / FCV_* constants, MAX_STEPS and the g_flash instance are in scope.
//
// The lane lives in its OWN block range, NOT in the pattern blob, so
// PATTERN_SIZE, the record format and the settings signature do not depend on
// it, and a store without lane records reads them as absent.
//
// Unlike probability this region is FIXED size (75 B), not sparse: every slot's
// region is the same shape, so there is no dense-overflow path to reach.
//
// UNSET SEMANTICS (both, symmetric):
//   step value 0 -> use the pattern default for that pattern
//   pattern default 0 -> nothing to send; the step releases CC 74 to the knob
// A step also carries an ENABLE bit (panel ACCENT) so a value can be parked and
// muted without retyping it, and a GLIDE bit (panel SLIDE).

// ---------------------------------------------------------------------------
// Region accessors. `r` points at one slot's FCV_REGION bytes.
// ---------------------------------------------------------------------------
inline uint8_t fcv_step_val(const uint8_t *r, uint8_t step) {
  return r[FCV_VAL_OFF + (step & uint8_t(MAX_STEPS - 1))];
}
inline uint8_t fcv_step_kt(const uint8_t *r, uint8_t step) {
  return r[FCV_KT_OFF + (step & uint8_t(MAX_STEPS - 1))];
}
inline uint8_t fcv_flag_bits(const uint8_t *r, uint8_t step) {
  const uint8_t i = step & uint8_t(MAX_STEPS - 1);
  return uint8_t((r[FCV_FLG_OFF + (i >> 2)] >> ((i & 3) << 1)) & 0x03);
}
inline bool fcv_step_enabled(const uint8_t *r, uint8_t step) {
  return (fcv_flag_bits(r, step) & 0x01) != 0;
}
inline bool fcv_step_glide(const uint8_t *r, uint8_t step) {
  return (fcv_flag_bits(r, step) & 0x02) != 0;
}
inline void fcv_set_step_val(uint8_t *r, uint8_t step, uint8_t v) {
  r[FCV_VAL_OFF + (step & uint8_t(MAX_STEPS - 1))] = (v > 127) ? 127 : v;
}
inline void fcv_set_step_kt(uint8_t *r, uint8_t step, uint8_t v) {
  r[FCV_KT_OFF + (step & uint8_t(MAX_STEPS - 1))] = (v > 127) ? 127 : v;
}
inline void fcv_set_flag_bits(uint8_t *r, uint8_t step, uint8_t bits) {
  const uint8_t i  = step & uint8_t(MAX_STEPS - 1);
  const uint8_t sh = uint8_t((i & 3) << 1);
  r[FCV_FLG_OFF + (i >> 2)] =
      uint8_t((r[FCV_FLG_OFF + (i >> 2)] & ~(0x03u << sh)) | ((bits & 0x03u) << sh));
}
inline void fcv_set_step_enabled(uint8_t *r, uint8_t step, bool on) {
  fcv_set_flag_bits(r, step,
                    uint8_t(on ? (fcv_flag_bits(r, step) | 0x01)
                               : (fcv_flag_bits(r, step) & 0x02)));
}
inline void fcv_set_step_glide(uint8_t *r, uint8_t step, bool on) {
  fcv_set_flag_bits(r, step,
                    uint8_t(on ? (fcv_flag_bits(r, step) | 0x02)
                               : (fcv_flag_bits(r, step) & 0x01)));
}

inline uint8_t fcv_pat_default(const uint8_t *r) { return r[FCV_PDEF_OFF]; }
inline uint8_t fcv_pat_keytrack(const uint8_t *r) { return r[FCV_PKT_OFF]; }
inline uint8_t fcv_floor(const uint8_t *r) {
  // A never-written region reads 0; 0 is not a usable floor, so fall back to the
  // mid-knob default instead of pinning the filter shut.
  return r[FCV_FLOOR_OFF] ? r[FCV_FLOOR_OFF] : uint8_t(FCV_FLOOR_DEF);
}

// ---------------------------------------------------------------------------
// Effective values at playback. 0 on a step means UNSET: fall back to the
// pattern default. A disabled step is unset regardless of the value it parks.
// Returns 0 when there is nothing to send, i.e. release CC 74 to the knob.
// ---------------------------------------------------------------------------
inline uint8_t fcv_effective_val(const uint8_t *r, uint8_t step) {
  if (!fcv_step_enabled(r, step)) return fcv_pat_default(r);
  const uint8_t v = fcv_step_val(r, step);
  return v ? v : fcv_pat_default(r);
}
inline uint8_t fcv_effective_kt(const uint8_t *r, uint8_t step) {
  const uint8_t v = fcv_step_kt(r, step);
  return v ? v : fcv_pat_keytrack(r);
}

// ---------------------------------------------------------------------------
// TIE CONTINUATION. A TIE holds the previous NOTE's pitch, so a TIE with no
// filter CV of its own holds the previous step's cutoff too, rather than
// snapping to the pattern default half way through a held note. The walk
// continues through a whole tie chain.
//
// Only a TIE inherits: a NOTE or REST with no value of its own still falls back
// to the pattern default, so this cannot leak a value across a rest.
//
// Returns the step that OWNS the value; value, keytrack and glide are all read
// from that same owner, so a held note keeps one coherent set of settings.
inline uint8_t fcv_val_owner(const uint8_t *r, const Sequence &sq,
                             uint8_t step, uint8_t len) {
  if (len == 0) len = 1;
  uint8_t cur = uint8_t(step % len);
  for (uint8_t k = 0; k < len; ++k) {
    if (fcv_step_enabled(r, cur) && fcv_step_val(r, cur)) return cur;
    if (sq.time(cur) != 2) break;                  // not a TIE: no inheritance
    cur = uint8_t((cur + len - 1) % len);
  }
  return uint8_t(step % len);
}
inline uint8_t fcv_kt_owner(const uint8_t *r, const Sequence &sq,
                            uint8_t step, uint8_t len) {
  if (len == 0) len = 1;
  uint8_t cur = uint8_t(step % len);
  for (uint8_t k = 0; k < len; ++k) {
    if (fcv_step_kt(r, cur)) return cur;
    if (sq.time(cur) != 2) break;
    cur = uint8_t((cur + len - 1) % len);
  }
  return uint8_t(step % len);
}
/// Effective value with tie continuation. Falls back to the pattern default
/// only when nothing in the chain owns a value.
inline uint8_t fcv_effective_val_tied(const uint8_t *r, const Sequence &sq,
                                      uint8_t step, uint8_t len) {
  const uint8_t own = fcv_val_owner(r, sq, step, len);
  if (fcv_step_enabled(r, own) && fcv_step_val(r, own)) return fcv_step_val(r, own);
  return fcv_pat_default(r);
}
inline uint8_t fcv_effective_kt_tied(const uint8_t *r, const Sequence &sq,
                                     uint8_t step, uint8_t len) {
  const uint8_t own = fcv_kt_owner(r, sq, step, len);
  const uint8_t v = fcv_step_kt(r, own);
  return v ? v : fcv_pat_keytrack(r);
}
/// Glide is read from the step that owns the VALUE, so a tie chain keeps the
/// slide setting of the note it is holding instead of resetting mid-note.
inline bool fcv_effective_glide_tied(const uint8_t *r, const Sequence &sq,
                                     uint8_t step, uint8_t len) {
  return fcv_step_glide(r, fcv_val_owner(r, sq, step, len));
}

// ---------------------------------------------------------------------------
// Panel three-digit entry: F# = hundreds, G# = tens, A# = ones, white keys 1..8
// enter 1..8, DOWN enters 9, UP enters 0. Replacing a digit can overflow 127
// (a 3 in the hundreds column), so the result is CLAMPED rather than rejected:
// the display always shows a value the device can actually play.
inline uint8_t fcv_put_digit(uint8_t val, uint8_t digit, uint8_t n) {
  uint8_t h = uint8_t(val / 100), t = uint8_t((val / 10) % 10), o = uint8_t(val % 10);
  if      (digit == 0) h = n;
  else if (digit == 1) t = n;
  else                 o = n;
  const uint16_t v = uint16_t(h * 100 + t * 10 + o);
  return uint8_t(v > 127 ? 127 : v);
}
inline uint8_t fcv_digit_of(uint8_t val, uint8_t digit) {
  return (digit == 0) ? uint8_t(val / 100)
       : (digit == 1) ? uint8_t((val / 10) % 10)
                      : uint8_t(val % 10);
}

// ---------------------------------------------------------------------------
// Store I/O. FCV_SLOTS_PER_BLOCK slots share one record.
// ---------------------------------------------------------------------------
#ifndef SUPEROS_FRAM
inline uint16_t fcv_group_block(uint8_t abs_slot) {
  return uint16_t(FB_FCV_BASE + abs_slot / FCV_SLOTS_PER_BLOCK);
}
inline uint8_t fcv_region_index(uint8_t abs_slot) {
  return uint8_t(abs_slot % FCV_SLOTS_PER_BLOCK);
}

#endif

/// Read one slot's lane. A slot that was never written comes back all zeros
/// (every step unset, no pattern default) with the floor at its default.
inline void ReadFcvAt(uint8_t abs_slot, uint8_t *dst) {
  memset(dst, 0, FCV_REGION);
  dst[FCV_FLOOR_OFF] = FCV_FLOOR_DEF;
#ifdef SUPEROS_FRAM
  // FRAM: one dense FCV_REGION record per slot.
  if (g_flash.read(uint16_t(FB_FCV_BASE + abs_slot), dst, FCV_REGION) != FCV_REGION) {
    memset(dst, 0, FCV_REGION);
    dst[FCV_FLOOR_OFF] = FCV_FLOOR_DEF;
    return;
  }
#else
  uint8_t blk[FB_FCV_BLK_LEN];
  if (g_flash.read(fcv_group_block(abs_slot), blk, FB_FCV_BLK_LEN) != FB_FCV_BLK_LEN)
    return;                                   // never written
  memcpy(dst, blk + fcv_region_index(abs_slot) * FCV_REGION, FCV_REGION);
#endif
  if (!dst[FCV_FLOOR_OFF]) dst[FCV_FLOOR_OFF] = FCV_FLOOR_DEF;
}

/// True if the lane carries nothing worth a record: no step armed, no pattern
/// default, no pattern keytrack. The floor alone does not count, so an untouched
/// slot never consumes a cell.
inline bool fcv_region_blank(const uint8_t *r) {
  if (fcv_pat_default(r) || fcv_pat_keytrack(r)) return false;
  for (uint8_t i = 0; i < MAX_STEPS / 4; ++i)
    if (r[FCV_FLG_OFF + i]) return false;
  for (uint8_t s = 0; s < MAX_STEPS; ++s)
    if (r[FCV_VAL_OFF + s] || r[FCV_KT_OFF + s]) return false;
  return true;
}

inline void WriteFcvAt(uint8_t abs_slot, const uint8_t *src) {
#ifdef SUPEROS_FRAM
  // Blank lane and no record yet: skip, so untouched slots cost nothing.
  uint8_t probe;
  if (fcv_region_blank(src) && !g_flash.read(uint16_t(FB_FCV_BASE + abs_slot), &probe, 1))
    return;
  g_flash.write(uint16_t(FB_FCV_BASE + abs_slot), src, FCV_REGION);
#else
  const uint16_t gblk = fcv_group_block(abs_slot);
  uint8_t blk[FB_FCV_BLK_LEN];
  const bool have = (g_flash.read(gblk, blk, FB_FCV_BLK_LEN) == FB_FCV_BLK_LEN);
  // Blank lane and no group record yet: skip, so untouched slots cost nothing.
  // If the group already exists it must be rewritten, to CLEAR this slot.
  if (!have && fcv_region_blank(src)) return;
  if (!have) {
    memset(blk, 0, sizeof(blk));
    for (uint8_t i = 0; i < FCV_SLOTS_PER_BLOCK; ++i)
      blk[i * FCV_REGION + FCV_FLOOR_OFF] = FCV_FLOOR_DEF;
  }
  memcpy(blk + fcv_region_index(abs_slot) * FCV_REGION, src, FCV_REGION);
  g_flash.write(gblk, blk, FB_FCV_BLK_LEN);
#endif
}
