#pragma once
// fcv_play.h -- plays the per-step filter-CV lane on the CV voice.
//
// The device drives PC6 DIRECTLY through FilterCv::Engage() rather than sending
// itself CC 74: no MIDI round trip, and the glide can be interpolated from the
// MAIN LOOP (kHz) instead of the 24 PPQN clock tick (~48 Hz at 120 BPM), which
// is far too coarse for a smooth sweep.
//
// Value mapping: only CV floor..127 moves the filter (the floor is about 54
// with the CUT OFF knob at mid travel), so lane
// values and keytrack are both mapped into that window. Below the floor the
// injection cannot close the filter any further, it just wastes range.
//
// Glide follows the 303 NOTE slide: the flag sits on the SOURCE step, the sweep
// runs AT THE DESTINATION over a fixed portamento, and it only ever slides into
// the step IMMEDIATELY after. A destination with no value cancels it, exactly as
// a REST cancels a pitch slide.

#include "drivers.h"   // FilterCv
#include "engine.h"    // pulls persistent_settings -> flash_persist -> fcv_codec in order
#include "lfo.h"       // Lfo: the waveform/phase math, host-tested on its own

namespace FcvPlay {

static constexpr uint16_t SLIDE_MS     = 60;  // approximates the analog note slide
static constexpr uint8_t  PITCH_MAX    = 48;  // linear semitones, bottom C to top C
static constexpr uint8_t  WIRE_MAX     = 127;

inline bool     engaged   = false;    // we are currently driving the CV
inline bool     lane_on   = false;    // the lane has a value on this step (cur)
inline int16_t  cur       = 0;        // current lane wire value
inline int16_t  ramp_from = 0, ramp_to = 0;
inline uint32_t ramp_t0   = 0;
inline bool     ramping   = false;
inline uint8_t  last_sent = 0xFF;
inline uint8_t  floor_    = FCV_FLOOR_DEF; // active pattern's floor: the LFO base with no lane value
inline bool     lfo_on    = false;    // LFO running (shape set, depth > 0, transport running)
inline uint8_t  lfo_add   = 0;        // LFO contribution in wire units, 0..127

/// The one place PC6 is written: lane value (or the floor when only the LFO
/// is active) plus the LFO, or release when neither wants the CV.
inline void out() {
  int16_t v;
  if (lane_on)     v = cur;
  else if (lfo_on) v = floor_;
  else {
    // Only release what WE engaged. Testing FilterCv::active instead would make
    // a pattern with a blank lane tear down a CC 74 the editor is driving, on
    // every step; the lane must be invisible when it is not in use.
    if (engaged) {
      FilterCv::Release();
      engaged = false;
    }
    last_sent = 0xFF;
    return;
  }
  if (lfo_on) v += lfo_add;           // only ever adds, like keytrack
  if (v < 1)        v = 1;            // 0 on the wire is RELEASE, never a level
  if (v > WIRE_MAX) v = WIRE_MAX;
  if (uint8_t(v) == last_sent && engaged) return;
  last_sent = uint8_t(v);
  FilterCv::Engage(last_sent);
  engaged = true;
}

/// The lane has nothing on this step: drop it (the LFO, if on, keeps running).
inline void lane_off() {
  ramping = false;
  lane_on = false;
  out();
}

/// Release the CV back to the panel CUT OFF knob and forget any sweep and LFO.
inline void Release() {
  lfo_on = false;
  lane_off();
}

inline void send(int16_t v) {
  cur     = v;
  lane_on = true;
  out();
}

/// Lane value 1..127 -> the working window floor..127. Value 0 never reaches
/// here: it means UNSET and is resolved against the pattern default first.
inline int16_t to_wire(const uint8_t *lane, uint8_t raw) {
  const int16_t fl   = int16_t(fcv_floor(lane));
  const int16_t head = int16_t(WIRE_MAX - fl);
  if (head <= 0) return fl;
  return int16_t(fl + int16_t((int32_t(raw) * head) / WIRE_MAX));
}

/// Keytrack offset for a note, scaled into the headroom above the floor so the
/// bottom note adds nothing and the top note reaches exactly 127. Only ever
/// ADDS: a negative contribution could drive the value into the release code.
inline int16_t kt_offset(const uint8_t *lane, uint8_t kt, uint8_t pitch_lin) {
  if (!kt) return 0;
  const int16_t fl   = int16_t(fcv_floor(lane));
  const int16_t head = int16_t(WIRE_MAX - fl);
  if (head <= 0) return 0;
  if (pitch_lin > PITCH_MAX) pitch_lin = PITCH_MAX;
  return int16_t((int32_t(kt) * head * pitch_lin) / (int32_t(WIRE_MAX) * PITCH_MAX));
}

/// Called once per step boundary.
///   is_rest   : REST steps carry no filter CV and release to the knob
///   pitch_lin : the step's effective linear pitch 0..48, for keytrack
inline void OnStep(const uint8_t *lane, const Sequence &sq, uint8_t step,
                   uint8_t len, uint8_t pitch_lin, bool is_rest) {
  // Nothing configured anywhere: stay out of the way entirely so the panel
  // knob behaves exactly as it does with the feature unused.
  floor_ = fcv_floor(lane);
  if (fcv_region_blank(lane)) { lane_off(); return; }
  if (is_rest)                { lane_off(); return; }

  // Tie-aware: a TIE with nothing of its own holds the previous step's settings
  // rather than snapping to the pattern default part way through a held note.
  const uint8_t raw = fcv_effective_val_tied(lane, sq, step, len);
  const uint8_t kt  = fcv_effective_kt_tied(lane, sq, step, len);
  if (!raw && !kt)            { lane_off(); return; }

  // No lane value but keytrack is on: track from the floor, so a bottom note
  // sits at the knob's own cutoff and higher notes lift above it.
  const int16_t target = (raw ? to_wire(lane, raw) : int16_t(fcv_floor(lane)))
                       + kt_offset(lane, kt, pitch_lin);

  if (len == 0) len = 1;
  const uint8_t prev = uint8_t((step + len - 1) % len);
  // Slide only from the step immediately before, and only if we were already
  // driving: with nothing to slide FROM, the value must simply land.
  if (lane_on && fcv_effective_glide_tied(lane, sq, prev, len) &&
      fcv_effective_val_tied(lane, sq, prev, len)) {
    ramp_from = cur;
    ramp_to   = target;
    ramp_t0   = millis();
    ramping   = true;
    send(cur);                       // hold the old value; Poll() sweeps it
  } else {
    ramping = false;
    send(target);
  }
}


/// Called on each clock tick while running.
inline void LfoTick() { Lfo::Tick(GlobalSettings.lfo_rate); }
/// Called when the transport starts.
inline void LfoReset() { Lfo::Reset(); }

/// Called every main-loop pass. Interpolates a running glide and updates the
/// LFO (at most once per ms); idle otherwise.
inline void Poll(bool running) {
  bool dirty = false;
  if (ramping) {
    const uint32_t el = millis() - ramp_t0;
    if (el >= SLIDE_MS) {
      cur     = ramp_to;
      ramping = false;
    } else {
      cur = int16_t(ramp_from +
                    int16_t((int32_t(ramp_to - ramp_from) * int32_t(el)) / SLIDE_MS));
    }
    dirty = true;
  }
  const uint8_t shape = GlobalSettings.lfo_shape, depth = GlobalSettings.lfo_depth;
  const uint8_t rate = GlobalSettings.lfo_rate;
  const bool free = Lfo::is_free(rate);
  const bool want = (running || free) && shape != Lfo::OFF && shape < Lfo::SHAPES && depth;
  if (want != lfo_on) { lfo_on = want; dirty = true; }
  if (want && uint32_t(micros() - Lfo::poll_us) >= 1000u) {
    Lfo::poll_us = micros();
    const uint16_t ph = free ? Lfo::free_phase(GlobalSettings.lfo_speed) : Lfo::phase(rate);
    const uint8_t w = Lfo::wave(shape, ph, Lfo::held);
    lfo_add = uint8_t((uint16_t(w) * depth) / 255u);
    dirty = true;
  }
  if (dirty) out();
}

} // namespace FcvPlay
