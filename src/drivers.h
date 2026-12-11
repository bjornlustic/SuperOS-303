// Copyright (c) 2026, Nicholas J. Michalek
//
// drivers.h -- CV/gate/accent/slide output and LED matrix multiplex + input polling
//
// CV out: 6-bit pitch on PD0-3/PF0-1, gate PI2, accent PE0, latch strobe PI1 (high = slide), as the 303 CPU.

#pragma once
#include "pins.h"

// State and functions are C++17 `inline`: the combined build compiles this
// header into more than one TU (main.cpp and d650/emu_avr.cpp) and both must
// see the SAME driver state (the refresh ISR snapshot in particular).

static constexpr uint16_t SWITCH_DELAY = 15; // microseconds

//
// --- 303 CPU driver functions
//
namespace DAC {
  inline uint8_t pitch_ = 0;
  inline uint8_t slide_ = false;
  inline uint8_t accent_ = false;
  inline uint8_t gate_ = false;

  // Last values actually pushed to hardware. Send() is called every loop
  // iteration; without this cache the CV and latch lines would be re-thrashed (and the
  // latch re-pulsed) thousands of times per second even when nothing changed,
  // bleeding switching noise into the analog supply.
  inline uint8_t last_pitch_  = 0xFF;
  inline uint8_t last_slide_  = 0xFF;
  inline uint8_t last_accent_ = 0xFF;
  inline uint8_t last_gate_   = 0xFF;

  inline void Send() {
    if (pitch_ == last_pitch_ && slide_ == last_slide_
        && accent_ == last_accent_ && gate_ == last_gate_) {
      return;
    }
    last_pitch_  = pitch_;
    last_slide_  = slide_;
    last_accent_ = accent_;
    last_gate_   = gate_;

    cv_write(pitch_);
    // 4013 needs data stable before the latch clock edge (CD4013/HD14013).
    pad_write(pad::STROBE, false);
    pad_write(pad::GATE, gate_);
    pad_write(pad::ACCENT, accent_);
    pad_write(pad::STROBE, true);
    if (!slide_) pad_write(pad::STROBE, false);
  }

  inline void SetPitch(uint8_t p) {
    // 6-bit CV: clamp to 63
    pitch_ = (p > 63) ? 63 : p;
  }
  inline void SetGate(bool on) { 
    gate_ = on; 
  }
  inline void SetAccent(bool on) { 
    accent_ = on; 
  }
  inline void SetSlide(bool on) {
    slide_ = on;
  }
} // namespace DAC

// U5 path selector on edge pin 18 (PWM_CV), PB13: LOW = 303 mode (PC1 PWM ->
// R13/C3/R14 low-pass -> pin 18, the VCF-cutoff CV), HIGH = 606 mode (raw
// trigger). SetPwmCv drives PC1 as a plain level for the SysEx 0x32 bench test;
// in normal use FilterCv (below) drives it with TIM15 PWM for the CC74 cutoff
// CV. Don't run the 0x32 bench and a live CC74 CV at once.
namespace PathSwitch {
  inline void Set606(bool on) { pad_write(pad::U5_SEL, on); }
  inline void SetPwmCv(bool hi) { pwm_cv_level(hi); }
} // namespace PathSwitch

// Filter-cutoff CV over MIDI CC 74 (303 mode): TIM15_CH1 on PC1, 125 kHz, TOP
// 127, so the 7-bit CC value IS the duty; reconstructed by the R13-C3 low-pass.
// Requires PathSwitch::Set606(false).
namespace FilterCv {
  inline volatile bool active = false;   // firmware owns the cutoff CV
  // U7 always drives R14, so pin 18 cannot be handed back to the panel knob: release parks the duty at the
  // neutral 0.60 instead.
  inline void Engage(uint8_t val7) { active = true; filter_pwm(val7); }
  inline void Release() { active = false; filter_pwm(77); }
} // namespace FilterCv

// =============================================================================
// Leds namespace: 3-byte framebuffer + time-multiplexed matrix output
// =============================================================================
namespace Leds {
  // Double-buffered framebuffer: main loop writes to front[], ISR reads from
  // back[]. Swap() publishes a new frame. ISR-driven refresh eliminates
  // brightness flicker caused by variable main-loop timing (MIDI TX, DAC, etc.).
  inline volatile uint8_t back[3];     // ISR reads this
  inline volatile uint8_t back_dim[3]; // ISR reads this (dim layer)
  inline uint8_t front[3];             // main loop writes via Set()
  inline uint8_t front_dim[3];         // main loop writes via SetDim()

  inline volatile uint8_t brightness = 8;
  inline uint8_t pwm_phase  = 0;
  inline volatile uint8_t isr_tick = 0;

  inline void Set(OutputIndex ledidx, bool enable = true) {
    const uint8_t bit_idx = ledidx & 0x7;
    const uint8_t row = ledidx >> 3;
    front[row] = (front[row] & ~(1 << bit_idx)) | (enable << bit_idx);
  }
  inline void SetDim(OutputIndex ledidx, bool enable = true) {
    const uint8_t bit_idx = ledidx & 0x7;
    const uint8_t row = ledidx >> 3;
    front_dim[row] = (front_dim[row] & ~(1 << bit_idx)) | (enable << bit_idx);
  }
  // Status-line snapshot (panel_read bits 0-3 = PA0-3: RUN/TAP/-/CLOCK), captured
  // at the end of the all-selects-high settle below. A dedicated status
  // sampler would have to recreate exactly this electrical state with its
  // own select write + busy-wait; consumers read a ~2 kHz sample for free.
  inline volatile uint8_t last_status_pinb = 0;

  // Last matrix / mode-LED port images actually driven by SendISR. Redraw()
  // re-asserts them after an input scan blanks the matrix.
  inline uint8_t last_matrix = 0x0f;
  inline uint8_t last_mode   = 0;

  // Publish current front buffer to ISR. Call once per main-loop iteration
  // after all Set()/SetDim() calls, then clear front buffers for next frame.
  inline void Swap() {
    const uint32_t m = irq_save();
    back[0] = front[0]; back[1] = front[1]; back[2] = front[2];
    back_dim[0] = front_dim[0]; back_dim[1] = front_dim[1]; back_dim[2] = front_dim[2];
    irq_restore(m);
    front[0] = 0; front[1] = 0; front[2] = 0;
    front_dim[0] = 0; front_dim[1] = 0; front_dim[2] = 0;
  }

  // Called from the refresh timer at a fixed rate. Drives one matrix row per
  // call: deselect all rows, settle, snapshot the status lines, then select
  // row + columns.
  inline void SendISR() {
    const uint8_t tick = isr_tick++;
    // Advance the PWM phase every 2 ticks: keeps the dim-PWM cycle above
    // flicker (~61 Hz) at the 977 Hz refresh rate.
    if ((tick & 0x1) == 0) pwm_phase = (pwm_phase + 1) & 0x7;
    const bool lit     = (pwm_phase < brightness);
    // Dim window = phases 0..1 = 4 CONSECUTIVE ticks, so it covers every
    // matrix row (tick&3) exactly once per PWM cycle. Duty is 4/16.
    const bool dim_lit = (pwm_phase < 2);

    const uint8_t ri = (tick >> 1) & 1;
    const uint8_t sh = 4 * ((tick >> 0) & 1);
    uint8_t mask = 0;
    if (lit)     mask |= (back[ri] >> sh);
    if (dim_lit) mask |= (back_dim[ri] >> sh);

    matrix_write(0x0f);                    // all rows deselected, columns off
    delay_us(SWITCH_DELAY);
    last_status_pinb = panel_read();       // status snapshot (see above)
    const uint8_t mx = (uint8_t)((0x0f & ~(1 << (tick & 0x3))) | ((mask & 0x0f) << 4));
    matrix_write(mx);

    uint8_t direct = 0;                    // mode LEDs 16-19 on PC0-3
    if (lit)     direct |= back[2];
    if (dim_lit) direct |= back_dim[2];
    pads_write(pad::MODE, 4, direct);

    last_matrix = mx; last_mode = direct;  // for Redraw() after an input scan
  }

  // Re-assert the last frame SendISR drove, filling the matrix-dark gap left by
  // an input scan (PollInputs). It does NOT advance the PWM/row counters or
  // touch the refresh timer, so the refresh cadence stays independent of the
  // scan cadence (no brightness blips when a loop pass runs long).
  inline void Redraw() {
    matrix_write(0x0f);
    delay_us(SWITCH_DELAY);
    last_status_pinb = panel_read();
    matrix_write(last_matrix);
    pads_write(pad::MODE, 4, last_mode);
  }

  // TIM6 runs the refresh: 3906 Hz for the emulator, 977 Hz for SuperOS.
  inline void BeginRefresh();
  inline void BeginRefreshTimer1();
  inline void PauseRefresh()  { led_timer_irq(false); }
  inline void ResumeRefresh() { led_timer_irq(true); }

} // namespace Leds

// Tempo / DIN-sync CLOCK (status line PA3) edges, counted in the
// refresh ISR from the snapshot SendISR just took, so a long main-loop pass
// delays a tick instead of missing it. Same 3-sample debounce as PinState
// (0b011 = rising).
namespace ClockEdge {
  inline volatile uint8_t pending = 0;
  inline uint8_t hist = 0;
  inline void Sample() {
    hist = uint8_t((hist << 1) | ((Leds::last_status_pinb >> 3) & 1));
    if ((hist & 0x7) == 0x3 && pending < 255) ++pending;
  }
  inline uint8_t Take() {
    const uint32_t m = irq_save();
    const uint8_t n = pending;
    pending = 0;
    irq_restore(m);
    return n;
  }
} // namespace ClockEdge

inline void led_isr_emu() { Leds::SendISR(); }
inline void led_isr_superos() { Leds::SendISR(); ClockEdge::Sample(); }
inline void Leds::BeginRefresh() { led_timer_start(led_isr_emu, 3906); }
inline void Leds::BeginRefreshTimer1() { led_timer_start(led_isr_superos, 977); }

// =============================================================================
// PollInputs: read full button matrix; clears mux ghosting before sampling
// =============================================================================
inline void PollInputs(PinState *inputs) {
  // Raise all select pins and drive all LED pins LOW before reading.
  // This clears any residual LED drive state from the previous Leds::Send() call,
  // which would otherwise cause matrix crosstalk and ghost button reads.
  matrix_write(0x0f);
  delay_us(SWITCH_DELAY);

  // read PA and PB pins while select pins are high.
  // KEY_INJ applies g_key_inject (SysEx 0x4B, test builds only, pins.h) to the
  // pushed bit so an injected key debounces exactly like a physical one.
#ifdef SUPEROS_KEY_INJECT
#define KEY_INJ(i, raw) key_inj_apply(i, (raw))
#else
#define KEY_INJ(i, raw) (raw)
#endif
  for (uint8_t i = 0; i < 4; ++i) {
    inputs[EXTRA_PIN_OFFSET + i].push(KEY_INJ(EXTRA_PIN_OFFSET + i, pad_read(pad::STATUS[i]))); // PAx
  }

  // open each switched channel with select pin
  for (uint8_t i = 0; i < 4; ++i) {
    pad_write(pad::SELECT[i], false); // PHx
    delay_us(SWITCH_DELAY);
    for (uint8_t j = 0; j < 4; ++j) {
      inputs[ 0 + i*4 + j].push(KEY_INJ( 0 + i*4 + j, pad_read(pad::ROWS[j])));   // PBx
      inputs[16 + i*4 + j].push(KEY_INJ(16 + i*4 + j, pad_read(pad::STATUS[j]))); // PAx
    }
    pad_write(pad::SELECT[i], true); // PHx
  }
#undef KEY_INJ
}
