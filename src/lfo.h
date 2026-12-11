#pragma once
// lfo.h -- filter LFO waveform and clock-phase math. Pure (micros() only) so
// it can be tested on the host; FcvPlay (fcv_play.h) owns the output.
#include "board.h"

// -----------------------------------------------------------------------------
// Filter LFO, clocked from the sequencer's 24 PPQN tick (internal clock or MIDI
// clock alike), so every rate is a note division: 8 bars down to 1/32, each
// straight, dotted or triplet. Unipolar: it only ADDS above the lane value (or
// the pattern floor when the lane is silent), so depth 0 = no effect and the
// panel CUT OFF knob stays the bottom of the sweep. Synced: runs only while
// the transport runs; phase restarts on every start, so cycles line up with
// bars. FREE (mod 3): ignores the clock and runs at lfo_speed, also while
// stopped.
//
// Settings live in GlobalSettings (lfo_shape / lfo_rate / lfo_depth /
// lfo_speed): rate byte = base (low nibble, 0 = 8 bars .. 8 = 1/32) | mod << 4
// (0 straight, 1 dotted, 2 triplet, 3 free; free keeps the base so leaving
// free returns to the last division).
// -----------------------------------------------------------------------------
namespace Lfo {

enum : uint8_t { OFF, SINE, TRIANGLE, SAW, SQUARE, RANDOM, SAW_DOWN, SHAPES };
static constexpr uint8_t DISABLED   = 0x40;   // lfo_shape bit: off, shape kept (7-bit safe on the wire)
static constexpr uint8_t RATE_BASES = 9;
static constexpr uint8_t RATE_DEF   = 0x05;   // 1/4
static constexpr uint8_t DEPTH_DEF  = 64;
static constexpr uint8_t MOD_FREE   = 3;
static constexpr uint8_t SPEED_DEF  = 64;     // ~0.68 Hz, ~1.5 s per cycle

inline bool is_free(uint8_t rate) { return (rate >> 4) == MOD_FREE; }

/// Free-run phase increment per microsecond, phase 2^32 = one cycle. One speed
/// step = one semitone of rate (x2^(1/12)): speed 0 = ~60 s per cycle,
/// 64 = ~0.68 Hz, 127 = ~25.7 Hz. 72 = 2^32 / 60 s / 1e6, rounded.
inline uint32_t free_inc(uint8_t speed) {
  static const uint8_t kSemi[12] = {72, 76, 81, 86, 91, 96, 102, 108, 114, 121, 128, 136};
  if (speed > 127) speed = 127;
  return uint32_t(kSemi[speed % 12]) << (speed / 12);
}

/// Cycle length in HALF clock ticks (1/32 dotted is 4.5 ticks). Straight base
/// = 768 >> base ticks (8 bars = 768 .. 1/32 = 3), all divisible by 3.
inline uint16_t period2(uint8_t rate) {
  uint8_t b = rate & 0x0F;
  if (b >= RATE_BASES) b = RATE_BASES - 1;
  const uint16_t t = uint16_t(768u >> b);
  switch (rate >> 4) {
    case 1:  return uint16_t(t * 3);          // dotted  x1.5
    case 2:  return uint16_t(t * 4 / 3);      // triplet x2/3
    default: return uint16_t(t * 2);
  }
}

/// Waveform at phase 0..1023 -> 0..255. Starts at 0 (no modulation) on the
/// downbeat for sine/triangle/saw; saw down starts at 255. Sine = smoothstep of the triangle, which is
/// within 1% of a raised cosine and costs no table.
inline uint8_t wave(uint8_t shape, uint16_t ph, uint8_t held) {
  const uint8_t tri = uint8_t(ph < 512 ? (ph >> 1) : ((1023 - ph) >> 1));
  switch (shape) {
    case SINE:     return uint8_t((uint32_t(tri) * tri * (765u - 2u * tri)) / 65025u);
    case TRIANGLE: return tri;
    case SAW:      return uint8_t(ph >> 2);
    case SAW_DOWN: return uint8_t(255 - (ph >> 2));
    case SQUARE:   return ph < 512 ? 255 : 0;
    case RANDOM:   return held;
    default:       return 0;
  }
}

inline uint16_t pos2      = 0;       // half ticks into the current cycle
inline bool     armed     = true;    // next tick is the downbeat (phase 0)
inline uint32_t tick_us   = 0;       // micros() of the last tick
inline uint32_t tick_len  = 20833;   // last tick interval (us); 120 BPM default
inline uint8_t  held      = 0;       // RANDOM sample-and-hold value
inline uint8_t  rng       = 0xA5;
inline uint32_t poll_us   = 0;
inline uint32_t free_ph   = 0;       // free-run phase, 2^32 = one cycle
inline uint32_t free_us   = 0;       // micros() of the last free advance

inline uint8_t next_random() {       // 8-bit xorshift, never 0
  rng ^= uint8_t(rng << 3); rng ^= uint8_t(rng >> 5); rng ^= uint8_t(rng << 4);
  return rng;
}

inline void Reset() { pos2 = 0; armed = true; held = next_random(); }

/// One 24 PPQN clock tick while running.
inline void Tick(uint8_t rate) {
  const uint32_t now = micros();
  const uint32_t d   = now - tick_us;
  tick_us = now;
  if (armed) { armed = false; return; }        // first tick = phase 0
  if (d > 0 && d < 250000UL) tick_len = d;     // ignore stalls (< 10 BPM)
  const uint16_t p = period2(rate);
  pos2 = uint16_t(pos2 + 2);
  if (pos2 >= p) {
    pos2 = uint16_t(pos2 % p);                 // % also catches a rate change
    held = next_random();
  }
}

/// Current phase 0..1023, interpolated between ticks so a 1/32 sweep is
/// smooth rather than a 3-step staircase.
inline uint16_t phase(uint8_t rate) {
  uint32_t f = micros() - tick_us;
  if (f > tick_len) f = tick_len;               // clock late: hold at the tick end
  const uint32_t pos = uint32_t(pos2) * 256u + (f * 512u) / tick_len;
  uint32_t ph = (pos * 4u) / period2(rate);     // pos / (period2 * 256) * 1024
  return uint16_t(ph & 1023u);
}

/// Free run: advance by the elapsed time, return phase 0..1023. Called from
/// the ~1 ms poll; dt is clamped so a long stall (FRAM save) cannot overflow
/// inc * dt (25.7 Hz * 20 ms < 2^32).
inline uint16_t free_phase(uint8_t speed) {
  const uint32_t now = micros();
  uint32_t dt = now - free_us;
  free_us = now;
  if (dt > 20000UL) dt = 20000UL;
  const uint32_t prev = free_ph;
  free_ph += free_inc(speed) * dt;
  if (free_ph < prev) held = next_random();      // wrapped: new random step
  return uint16_t(free_ph >> 22);
}

} // namespace Lfo
