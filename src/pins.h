// Copyright (c) 2026, Nicholas J. Michalek
//
// pins.h - TB-303 panel matrix: input/LED indices and debounce
//
// Defines: debounced PinState, switched_leds table,
// and indices used by main.cpp and drivers.h for scan order and LED framebuffers.

/*
 * The PH pins are used to select which buttons/LEDs to engage using PG, PA, and PB.
 *
 * PA are receiving status info, and a few buttons.
 * PB are switched inputs for the buttons in the switch board.
 * PG are switched outputs for the LEDs.
 * PC are direct outputs for a few other LEDs (which also engage CMOS memory, unused).
 *
 * PD and PF are data bits for CV out, which is a 6-bit number for pitch in semitones.
 * PE0 is the Accent bit.
 *
 * PI1 is Clock for CV Out and Accent, and also engages Slide while held
 * PI2 is Gate out
 */

#pragma once
#include "board.h"

// =============================================================================
// Logical inputs: order matches PollInputs() fill sequence (matrix + status)
// =============================================================================
// switched inputs, polled sequentially
enum InputIndex : uint8_t {
  C_KEY, // 0 - PB0 with PH0 low
  D_KEY,
  E_KEY,
  F_KEY, // 3 - PB3 with PH0 low

  G_KEY, // 4 - PB0 with PH1 low
  A_KEY,
  B_KEY,
  C_KEY2, // 7 - PB3 with PH1 low

  DOWN_KEY, // 8 - PB0 + PH2 low
  UP_KEY,
  ACCENT_KEY,
  SLIDE_KEY, // 11 - PB3 + PH2 low

  FSHARP_KEY, // 12 - PB0 with PH3 low
  GSHARP_KEY,
  ASHARP_KEY,
  BACK_KEY, // 15 - PB3 with PH3 low

  WRITE_MODE, // 16 - PA0 with PH0 low
  TRACK_SEL,
  CSHARP_KEY,
  DSHARP_KEY, // 19 - PA3 with PH0 low

  TRACK_BIT0, // 20 - PA0 with PH1 low
  TRACK_BIT1, // 21 - PA1
  TRACK_BIT2, // 22 - PA2
  DUMMY_PIN, // 23 unused

  CLEAR_KEY, // 24 - PA0 with PH2 low
  FUNCTION_KEY,
  PITCH_KEY,
  TIME_KEY, // 27 - PA3 with PH2 low

  DUMMY0, // 28 - PA0 w/ PH3 low, unused
  DUMMY1,
  DUMMY2,
  DUMMY3, // 31 - PA3 w/ PH3 low

  // Extra status pins - read with PH0-PH3 all held high
  RUN, // PA0
  TAP_NEXT, // turns on when holding first 4 white keys
  NOTHING,
  CLOCK, // PA3

  // PB0-PB3 with PH0-PH3 all high: unused
  PBUTTON0, PBUTTON1, PBUTTON2, PBUTTON3,

  INPUT_COUNT,
  EXTRA_PIN_OFFSET = RUN,
};

// Headless panel key injection (test builds only, SUPEROS_KEY_INJECT; same as
// the d650 emulator's 0x4B). SysEx 0x4B <idx> <state> sets an entry, applied by
// PollInputs before debounce, so an injected key goes through the same edge
// logic as a physical key. Per entry:
//     0  pass the real pin through (default)
//     1  force PRESSED
//     2  force RELEASED (makes the dial bits settable in both directions)
#ifdef SUPEROS_KEY_INJECT
inline uint8_t g_key_inject[INPUT_COUNT] = {};
inline bool key_inj_apply(uint8_t i, bool raw) {
  const uint8_t f = g_key_inject[i];
  return f ? (f == 1) : raw;
}
// Loop-timing probe (SysEx 0x4C -> 0x4D, reset on read): the longest main-loop
// pass and how many passes took more than one clock tick at once.
inline uint16_t g_dbg_loop_max_us  = 0;
inline uint16_t g_dbg_multi_ticks  = 0;
#endif


// =============================================================================
// Debounced digital input (shift register -> edges)
// =============================================================================
enum SignalState {
  // 3 bits for debounce
  STATE_OFF     = 0x00,
  STATE_RISING  = 0x03,
  STATE_FALLING = 0x04,
  STATE_ON      = 0x07,
};
struct PinState {
  uint8_t state = 0; // shiftreg
  void push(bool high) {
    state = (state << 1) | high;
  }
  const bool rising() const { return (state & STATE_ON) == STATE_RISING; }
  const bool falling() const { return (state & STATE_ON) == STATE_FALLING; }
  const bool held() const { return state & STATE_ON; }
  const bool read() const { return state & 1; }
};

// =============================================================================
// Modal modifiers + dial position, sampled once per loop iteration.
// `track_sel` and `write_mode` are dial bits (the 4-position rotary). The four
// (track_sel, write_mode) combinations correspond to the four DialMode values.
// =============================================================================
struct InputState {
  bool track_sel;   // dial: TRACK position when held
  bool write_mode;  // dial: WRITE position when held (TRACK_WRITE or PATTERN_WRITE)
  bool edit;        // TAP_NEXT held (edit-mode modifier)
  bool fn;          // FUNCTION_KEY held
  bool pitch;       // PITCH_KEY held
  bool time;        // TIME_KEY held
  bool clear;       // CLEAR_KEY held
};

inline InputState read_input_state(const PinState *inputs) {
  InputState s;
  s.track_sel  = inputs[TRACK_SEL].held();
  s.write_mode = inputs[WRITE_MODE].held();
  s.edit       = inputs[TAP_NEXT].held();
  s.fn         = inputs[FUNCTION_KEY].held();
  s.pitch      = inputs[PITCH_KEY].held();
  s.time       = inputs[TIME_KEY].held();
  s.clear      = inputs[CLEAR_KEY].held();
  return s;
}

enum class DialMode : uint8_t {
  PatternWrite = 0,
  PatternPlay  = 1,
  TrackWrite   = 2,
  TrackPlay    = 3,
};

inline DialMode dial_mode_of(const InputState &s) {
  if (s.track_sel) return s.write_mode ? DialMode::TrackWrite : DialMode::TrackPlay;
  return s.write_mode ? DialMode::PatternWrite : DialMode::PatternPlay;
}

// =============================================================================
// Matrix cell table: button index per LED cell (16 cells + 4 direct LEDs)
// =============================================================================
const InputIndex switched_leds[16 + 4] = {
  C_KEY, // [1] key, C
  D_KEY, // [2] key, D
  E_KEY, // [3] key, E
  F_KEY, // [4] key, F

  G_KEY, // [5] key, G
  A_KEY, // [6] key, A
  B_KEY, // [7] key, B
  C_KEY2, // [8] key, C2

  DOWN_KEY, // [9] or [DOWN]
  UP_KEY, // [0] or [UP]
  ACCENT_KEY, // [100] or [ACCENT]
  SLIDE_KEY, // [200] or [SLIDE]

  CSHARP_KEY, // [DEL] or C#
  DSHARP_KEY, // [INS] or D#
  FSHARP_KEY, // F#
  GSHARP_KEY, // G#

  // direct LEDs that don't need a select pin
  TIME_KEY,
  ASHARP_KEY,
  PITCH_KEY,
  FUNCTION_KEY,
};
const InputIndex pitched_keys[] = {
  C_KEY, CSHARP_KEY, D_KEY, DSHARP_KEY, E_KEY, F_KEY, FSHARP_KEY,
  G_KEY, GSHARP_KEY, A_KEY, ASHARP_KEY, B_KEY, C_KEY2
};

// =============================================================================
// LED framebuffer indices (Leds::Set): 0-15 matrix, 16-19 direct mode LEDs
// =============================================================================
// index into switched_leds array
enum OutputIndex {
  C_KEY_LED,
  D_KEY_LED,
  E_KEY_LED,
  F_KEY_LED,
  G_KEY_LED,
  A_KEY_LED,
  B_KEY_LED,
  C_KEY2_LED,
  DOWN_KEY_LED,
  UP_KEY_LED,
  ACCENT_KEY_LED,
  SLIDE_KEY_LED,
  CSHARP_KEY_LED,
  DSHARP_KEY_LED,
  FSHARP_KEY_LED,
  GSHARP_KEY_LED,
  TIME_MODE_LED,
  ASHARP_KEY_LED,
  PITCH_MODE_LED,
  FUNCTION_MODE_LED,

  TOTAL_LEDS
};
const OutputIndex pitch_leds[] = {
  C_KEY_LED, CSHARP_KEY_LED, D_KEY_LED, DSHARP_KEY_LED, E_KEY_LED, F_KEY_LED, FSHARP_KEY_LED,
  G_KEY_LED, GSHARP_KEY_LED, A_KEY_LED, ASHARP_KEY_LED, B_KEY_LED, C_KEY2_LED
};

