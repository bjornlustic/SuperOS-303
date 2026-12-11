#pragma once
// prob_codec.h -- step-probability table storage codec (variation 1).
//
// Include AFTER the FB_PROB_* constants, MAX_STEPS and the g_flash instance
// are in scope.

// FRAM: the 3-bytes-per-step table is stored as is, one record per slot. An
// all-zero table is not written unless the slot already has a record.
inline void ReadProbAt(uint8_t abs_slot, uint8_t *dst192) {
  if (g_flash.read(uint16_t(FB_PROB_BASE + abs_slot), dst192, FB_PROB_LEN) != FB_PROB_LEN)
    memset(dst192, 0, FB_PROB_LEN);
}
inline void WriteProbAt(uint8_t abs_slot, const uint8_t *src192) {
  uint8_t i = 0;
  while (i < FB_PROB_LEN && !src192[i]) ++i;
  // All zeros and nothing stored yet: skip, so unarmed slots never use a cell.
  if (i == FB_PROB_LEN) {
    uint8_t probe;
    if (!g_flash.read(uint16_t(FB_PROB_BASE + abs_slot), &probe, 1)) return;
  }
  g_flash.write(uint16_t(FB_PROB_BASE + abs_slot), src192, FB_PROB_LEN);
}

