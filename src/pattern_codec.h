#pragma once
// pattern_codec.h -- trimmed pattern storage codec.
//
// Stored trimmed, the pitch stream keeps only entries up to the highest
// non-empty index (not note_count: shortening a pattern keeps the steps past
// its end so they return when it is lengthened again).
//
// Region layout (PAT_REGION bytes):
//   [0]                 stored pitch count n (0..MAX_STEPS), or 0xFF = dense overflow
//   [1..METADATA_SIZE]  metadata: reserved[9] + transpose + engine + length
//   [PC_TIME_OFF..]     time_data (MAX_STEPS/4)
//   [PC_PITCH_OFF..]    n pitch bytes
// Include AFTER the FB_* constants, Sequence and the g_flash instance.

// Flat pattern index: variation-major so all three variations of a slot are
// addressable from one id space (var 0/1 = the CV + MIDI pair, var 2 = mono var3).
inline uint16_t pattern_index_of(uint8_t abs_slot, uint8_t var) {
  const uint8_t v = (var >= 2) ? 2 : var;
  return uint16_t(v) * uint16_t(NUM_SLOTS) + abs_slot;
}

static constexpr uint8_t PC_TIME_OFF  = 1 + METADATA_SIZE;               // 13
static constexpr uint8_t PC_RAT_OFF   = uint8_t(PC_TIME_OFF + MAX_STEPS / 4); // 21
static constexpr uint8_t PC_PITCH_OFF = uint8_t(PC_RAT_OFF + MAX_STEPS / 4);  // 29

inline void pattern_trim_encode(const Sequence &seq, uint8_t *region) {
  uint8_t n = 0;
  for (uint8_t i = MAX_STEPS; i-- > 0;)
    if (seq.pitch[i] != PITCH_EMPTY) { n = uint8_t(i + 1); break; }
  region[0] = n;
  memcpy(region + 1,           seq.reserved,  METADATA_SIZE);
  memcpy(region + PC_TIME_OFF, seq.time_data, MAX_STEPS / 4);
  memcpy(region + PC_RAT_OFF,  seq.ratchet,   MAX_STEPS / 4);
  memcpy(region + PC_PITCH_OFF, seq.pitch,    n);
}

inline void pattern_trim_decode(Sequence &seq, const uint8_t *region) {
  const uint8_t n = region[0];
  memcpy(seq.reserved,  region + 1,           METADATA_SIZE);
  memcpy(seq.time_data, region + PC_TIME_OFF, MAX_STEPS / 4);
  memcpy(seq.ratchet,   region + PC_RAT_OFF,  MAX_STEPS / 4);
  memset(seq.pitch, PITCH_EMPTY, MAX_STEPS);
  memcpy(seq.pitch, region + PC_PITCH_OFF, n);
}

// FRAM: one dense PATTERN_SIZE record per (slot, var), read straight into the
// Sequence. Its persisted fields are laid out contiguously from pitch[0] in the
// serialize_pattern() order (pitch, time_data, reserved..length, ratchet).
inline void ReadPatternAt(Sequence &seq, uint8_t abs_slot, uint8_t var) {
  if (g_flash.read(uint16_t(FB_PATTERN_BASE + pattern_index_of(abs_slot, var)),
                   seq.pitch, PATTERN_SIZE) != PATTERN_SIZE)
    clear_pattern_bytes(seq);
}
// The same record as a wire blob (SysEx replies): no Sequence on the stack.
// Absent reads as a cleared pattern (length 0, like ReadPatternAt).
inline void ReadPatternBlob(uint8_t abs_slot, uint8_t var, uint8_t *blob) {
  if (g_flash.read(uint16_t(FB_PATTERN_BASE + pattern_index_of(abs_slot, var)),
                   blob, PATTERN_SIZE) != PATTERN_SIZE) {
    memset(blob, PITCH_EMPTY, MAX_STEPS);
    memset(blob + MAX_STEPS, 0, PATTERN_SIZE - MAX_STEPS);
  }
}
inline void WritePatternAt(const Sequence &seq, uint8_t abs_slot, uint8_t var) {
  g_flash.write(uint16_t(FB_PATTERN_BASE + pattern_index_of(abs_slot, var)),
                seq.pitch, PATTERN_SIZE);
}
