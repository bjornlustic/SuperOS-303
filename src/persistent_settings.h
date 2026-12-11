// Copyright (c) 2026, Nicholas J. Michalek
//
// persistent_settings.h -- settings + pattern persistence over flash-as-EEPROM.
// Patterns, tracks, and settings are stored as logical blocks in the flash
// block store (flash_eeprom.h / flash_persist.h), not the hardware EEPROM.
// Depends on sequence.h for the Sequence struct.
#pragma once
#include <Arduino.h>
#include "sequence.h"
#include "flash_persist.h"
#include "poly.h"

// SysEx / flash pattern blob: pitch[MAX_STEPS] + time_data + 12 metadata bytes
// + the per-step ratchet block (Sequence::ratchet[]).
static constexpr int PATTERN_SIZE = MAX_STEPS + (MAX_STEPS / 4) + METADATA_SIZE + (MAX_STEPS / 4);
// Byte offset of `length` inside the persisted blob. Not PATTERN_SIZE - 1:
// the ratchet block follows length.
static constexpr int PATTERN_LEN_OFF = MAX_STEPS + (MAX_STEPS / 4) + METADATA_SIZE - 1;

static_assert(POLY_STEPS == MAX_STEPS, "poly step count must match MAX_STEPS");
static_assert(POLY_BLOB_SIZE <= FE_MAX_PAYLOAD, "poly blob must fit one flash record");
static_assert(FB_SETTINGS_LEN <= FE_MAX_PAYLOAD, "settings block must fit one record");

// Sig is prefix-matched: anything starting with sig_compat_prefix passes. A
// store with any other prefix is formatted, except that FRAM builds migrate a
// 32-step "s32a"/"s32b" store on first boot (fram_migrate.h).
// "s32b": 32-step layout with the ratchet block in the pattern blob.
// "s64a": FRAM builds, MAX_STEPS 64 and the dense FRAM block map.
#ifdef SUPEROS_FRAM
const char *const sig_pew = "superOS-s64a-v1";
const char *const sig_compat_prefix = "superOS-s64a";
#else
const char *const sig_pew = "superOS-s32b-v1";
const char *const sig_compat_prefix = "superOS-s32b";
#endif
static constexpr int kSigCompatPrefixLen = 12;
static constexpr int kSigEepromLen = 16;

struct PersistentSettings {
  char signature[16];
  /// MIDI input channel: 0 = omni, 1-16 = listen on that channel only.
  uint8_t midi_channel = 1;
  /// When false, MIDI Clock / Start / Stop are ignored (internal + DIN CLOCK jack only).
  bool midi_clock_receive = true;
  /// Which port's MIDI clock is followed while midi_clock_receive is on:
  /// 0 = either (first to send owns it, see clk_src_owns), 1 = TRS/DIN only, 2 = USB only.
  uint8_t midi_clock_port = 0;
  /// Sequence playback direction (SequenceDirection enum).
  uint8_t sequence_direction = 0; // DIR_FORWARD
  /// When true, MIDI IN messages are forwarded to MIDI OUT (software MIDI thru).
  bool midi_thru = false;
  /// LED brightness 1..8 (8 = full).
  uint8_t led_brightness = 8;
  /// Track-storage layout version; bump invalidates stored track blocks.
  uint8_t track_format = 0;
  /// MIDI output channels for multitimbral variations 2 and 3 (1..16).
  /// Variation 1 uses midi_channel; these drive the shadow voices.
  uint8_t var2_channel = 2;
  uint8_t var3_channel = 3;
  /// Per-slot bitmap: bit set = variation 3 of that slot is polyphonic.
  uint8_t var3_poly[NUM_SLOTS / 8] = {0};
  /// SysEx enables. Stored as DISABLED bits in the byte-17 flags (bit1 rx,
  /// bit2 tx) so a flags byte of 0/1 reads back as enabled.
  bool sysex_rx_enable = true;
  bool sysex_tx_enable = true;
  /// Filter LFO (lfo.h): shape 0 = off, rate = base | mod << 4 (mod 3 =
  /// free), depth 0..127 in filter-CV wire units, speed 0..127 (free only).
  uint8_t lfo_shape = 0;
  uint8_t lfo_rate  = 0x05;   // 1/4
  uint8_t lfo_depth = 64;
  uint8_t lfo_speed = 64;

  static constexpr uint8_t kTrackFormatVersion = 4;

  bool var3_is_poly(uint8_t slot) const {
    // No-variations build: no poly voice, so a stored poly flag reads 0 and
    // every poly path folds away.
    if (!kVariations) return false;
    slot &= uint8_t(NUM_SLOTS - 1);
    return (var3_poly[slot >> 3] >> (slot & 7)) & 1;
  }
  void set_var3_poly(uint8_t slot, bool on) {
    slot &= uint8_t(NUM_SLOTS - 1);
    const uint8_t m = uint8_t(1u << (slot & 7));
    if (on) var3_poly[slot >> 3] |= m; else var3_poly[slot >> 3] &= uint8_t(~m);
  }

  // Settings block byte layout (FB_SETTINGS_LEN = 24 + NUM_SLOTS/8 + 3):
  //   [0..15] signature  [16] midi_channel
  //   [17] flags(bit0=clock_rx, bit1=sysex_rx_DISABLED, bit2=sysex_tx_DISABLED,
  //        bits3-4=midi_clock_port)
  //   [18] direction  [19] thru  [20] led_brightness  [21] track_format
  //   [22] var2_channel  [23] var3_channel  [24..37] var3 poly bitmap
  //   (one bit per slot), then [FB_SETTINGS_LFO_OFF..+2] LFO shape/rate/depth/speed
  void serialize(uint8_t *b) const {
    memcpy(b, signature, 16);
    b[16] = midi_channel;
    b[17] = static_cast<uint8_t>((midi_clock_receive ? 1 : 0) |
                                 (sysex_rx_enable ? 0 : 2) |
                                 (sysex_tx_enable ? 0 : 4) |
                                 (midi_clock_port << 3));
    b[18] = sequence_direction;
    b[19] = midi_thru ? 1 : 0;
    b[20] = led_brightness;
    b[21] = track_format;
    b[22] = var2_channel;
    b[23] = var3_channel;
    memcpy(b + 24, var3_poly, sizeof(var3_poly));
    b[FB_SETTINGS_LFO_OFF]     = lfo_shape;
    b[FB_SETTINGS_LFO_OFF + 1] = lfo_rate;
    b[FB_SETTINGS_LFO_OFF + 2] = lfo_depth;
    b[FB_SETTINGS_LFO_OFF + 3] = lfo_speed;
  }
  // Garbage -> the defaults above (shape off), so a bad byte never starts an LFO.
  static bool lfo_rate_ok(uint8_t r) { return (r & 0x0F) < 9 && (r >> 4) <= 3; }
  void set_lfo(uint8_t shape, uint8_t rate, uint8_t depth, uint8_t speed) {
    lfo_shape = (shape & 0x3F) < 7 ? (shape & 0x47) : 0;   // Lfo::SHAPES, bit 6 = Lfo::DISABLED
    lfo_rate  = lfo_rate_ok(rate) ? rate : 0x05;
    lfo_depth = depth <= 127 ? depth : 64;
    lfo_speed = speed <= 127 ? speed : 64;
  }
  void deserialize(const uint8_t *b) {
    memcpy(signature, b, 16);
    midi_channel       = (b[16] <= 16) ? b[16] : 1;
    {
      const uint8_t fl = (b[17] <= 0x17) ? b[17] : 1; // garbage -> defaults
      midi_clock_receive = (fl & 1) != 0;
      midi_clock_port    = (fl >> 3) & 3;
      sysex_rx_enable    = (fl & 2) == 0;
      sysex_tx_enable    = (fl & 4) == 0;
    }
    sequence_direction = (b[18] < uint8_t(DIR_COUNT)) ? b[18] : 0;
    midi_thru          = (b[19] == 1);
    led_brightness     = (b[20] >= 1 && b[20] <= 8) ? b[20] : 8;
    track_format       = b[21];
    var2_channel       = (b[22] >= 1 && b[22] <= 16) ? b[22] : 2;
    var3_channel       = (b[23] >= 1 && b[23] <= 16) ? b[23] : 3;
    memcpy(var3_poly, b + 24, sizeof(var3_poly));
    set_lfo(b[FB_SETTINGS_LFO_OFF], b[FB_SETTINGS_LFO_OFF + 1], b[FB_SETTINGS_LFO_OFF + 2],
            b[FB_SETTINGS_LFO_OFF + 3]);
  }

  // Load the settings block. If absent (fresh flash), zero the signature so
  // Validate() fails and the engine runs its clean-init path. A short 22-byte
  // record (no var2/var3 channels) keeps the preset defaults and does not
  // trigger a wipe.
  void Load() {
    uint8_t b[FB_SETTINGS_LEN];
    b[22] = 2; b[23] = 3;
    memset(b + 24, 0, FB_SETTINGS_LEN - 24); // default var3 poly bitmap = all mono
    b[FB_SETTINGS_LFO_OFF + 1] = 0x05;       // a record without LFO bytes reads back
    b[FB_SETTINGS_LFO_OFF + 2] = 64;         // shape off, 1/4, depth 64,
    b[FB_SETTINGS_LFO_OFF + 3] = 64;         // speed 64
    const int got = g_flash.read(FB_SETTINGS, b, FB_SETTINGS_LEN);
    if (got >= 22)
      deserialize(b);
    else
      memset(signature, 0, sizeof(signature));
  }

  void Save() {
    uint8_t b[FB_SETTINGS_LEN];
    serialize(b);
    g_flash.write(FB_SETTINGS, b, FB_SETTINGS_LEN);
  }

  bool Validate() const {
    return strncmp(signature, sig_compat_prefix, kSigCompatPrefixLen) == 0;
  }

  // MIDI fields are loaded/clamped in Load() and persisted by Save().
  void load_midi_from_storage() {}
  void save_midi_to_storage() { Save(); }

  uint8_t get_track_format() const { return track_format; }
  void set_track_format(uint8_t v) { track_format = v; Save(); }
};

extern PersistentSettings GlobalSettings;

// -----------------------------------------------------------------------------
// Pattern serialization: pitch, time_data, metadata, ratchet.
// -----------------------------------------------------------------------------
inline void serialize_pattern(const Sequence &seq, uint8_t *dst) {
  memcpy(dst, seq.pitch, MAX_STEPS);
  memcpy(dst + MAX_STEPS, seq.time_data, MAX_STEPS / 4);
  memcpy(dst + MAX_STEPS + (MAX_STEPS / 4), seq.reserved, METADATA_SIZE); // reserved[]+transpose+engine+length
  memcpy(dst + MAX_STEPS + (MAX_STEPS / 4) + METADATA_SIZE, seq.ratchet, MAX_STEPS / 4);
}
inline void deserialize_pattern(Sequence &seq, const uint8_t *src) {
  memcpy(seq.pitch, src, MAX_STEPS);
  memcpy(seq.time_data, src + MAX_STEPS, MAX_STEPS / 4);
  memcpy(seq.reserved, src + MAX_STEPS + (MAX_STEPS / 4), METADATA_SIZE);
  memcpy(seq.ratchet, src + MAX_STEPS + (MAX_STEPS / 4) + METADATA_SIZE, MAX_STEPS / 4);
}
inline void clear_pattern_bytes(Sequence &seq) {
  memset(seq.pitch, PITCH_EMPTY, MAX_STEPS);
  memset(seq.time_data, 0, MAX_STEPS / 4);
  memset(seq.reserved, 0, METADATA_SIZE);
  memset(seq.ratchet, 0, MAX_STEPS / 4);   // pattern data too: never inherit it
  seq.length = 0; // Load() promotes 0 -> SetLength(8)
}

#include "pattern_codec.h"

// Variation-3 poly, trimmed to the chords actually used.
#include "poly_codec.h"

// Per-slot step-probability tables (variation 1), sparse-encoded.
#include "prob_codec.h"
// Per-step filter CV lane (own block range; see flash_persist.h FB_FCV_*).
#include "fcv_codec.h"
#ifdef SUPEROS_FRAM
// One-time migration of the 32-step store (called from flash_persist_begin).
#include "fram_migrate.h"
#endif
