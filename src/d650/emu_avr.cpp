// emu_avr.cpp -- AT90USB1286 integration: runs the emulated TB-303 on the SuperOS
// board with MIDI (notes + clock), DIN sync, and a SuperOS-style config menu.
//
// Clock model: /INT is a fixed ~555 Hz sampler; the tempo/sync clock is
// edge-detected on the CLOCK status input (PA3). So the selected source
// (internal / MIDI clock / DIN sync) drives H.in[CLOCK]; /INT is pulsed at
// ~555 Hz regardless, scheduled in the emulated-cycle domain (one edge per
// 204.5 machine cycles, see the batch loop). See emu_sync.*.

#ifdef SUPEROS_COMBINED
// Combined build: main.cpp owns the Timer3 vector and g_flash; entry points
// are renamed and dispatched from combined.cpp, and all d650 persistence
// (uPD444 store + settings) lives in the internal EEPROM.
#define DRIVERS_NO_ISR
// The loop glue (input scan, LED publish, /INT scheduling) shares the
// real-time budget with the interpreter; keep it at -O3 under the global -Os.
#pragma GCC optimize("O3")
#endif

#include <Arduino.h>
#include <util/delay.h>   // _delay_ms: busy-wait, safe after cli() (0x4A)
#include "src/pins.h"
#include "src/drivers.h"
#include "src/sequence.h"        // MAX_STEPS/NUM_SLOTS/... used by flash_persist.h
#include "src/flash_persist.h"
#include "src/usb_sof.h"

#ifdef SUPEROS_COMBINED
#include <avr/eeprom.h>
#include "src/combined.h"
#define setup emu_setup
#define loop  emu_loop
#endif

extern "C" {
#include "emu/ucom4.h"
#include "emu/d650_host.h"
#if !defined(D650_ROM_IN_RAM) || defined(D650_ROM_EMBEDDED)
// Non-RAM builds run tb303_rom.h from PROGMEM; the RAM build only pulls it in
// as the D650_ROM_EMBEDDED boot fallback. That file is not part of this repo.
#include "emu/tb303_rom.h"
#endif
#include "emu/emu_settings.h"
#include "emu/emu_sync.h"
#include "emu/emu_notes.h"
}

// User-uploadable mask ROM (combined build, see rom_store.h).
#ifdef D650_ROM_IN_RAM
#include "rom_store.h"
#endif

static const uint8_t FB_EMU_SETTINGS = 120;   // flash block id (distinct from SuperOS)

#ifndef SUPEROS_COMBINED
PersistStore g_flash;  // flash_persist.h declares it extern; SuperOS defines it in main.cpp
#endif

// ---------------------------------------------------------------------------
#ifdef SUPEROS_COMBINED
static d650_host &H = *(d650_host *)g_fw_arena;   // overlays SuperOS's Engine
#else
static d650_host   H;
#endif

#ifdef D650_ROM_IN_RAM
// The mask ROM runs from a 2 KB SRAM copy in the arena TAIL, just past the d650
// machine (combined.cpp sizes g_fw_arena to hold d650_host + this). Loaded from
// EEPROM at boot; users upload their own dump over USB-C or DIN MIDI
// (rom_store.h). If no valid ROM is stored the emulator sits in upload-wait
// mode. D650_ROM_EMBEDDED supplies a boot fallback (tb303_rom.h).
static uint8_t *const s_rom = g_fw_arena + sizeof(d650_host);
static bool           s_rom_valid = false;   // EEPROM/embedded copy present + clean
static bool           s_rom_busy  = false;   // transfer in progress: interpreter frozen
static RomRx          s_rrx;
#endif
static PinState    g_inputs[INPUT_COUNT];
static EmuSettings g_set;
static EmuSync     g_sync;
static EmuNotesOut g_out;
static EmuLive     g_live;

static const uint32_t CYC_PER_US_Q16 = 7447;   // 113.636 kHz machine cycles, 16.16
static uint32_t g_last_us = 0, g_budget_q16 = 0;
static bool     g_menu = false;

// /INT delivery in the EMULATED-CYCLE domain. The board's /INT source is a
// fixed ~555 Hz oscillator: one rising edge every 204.5 machine cycles of the
// 113.636 kHz CPU clock (1.8 ms). Scheduling by emulated cycle count (Q8
// fraction keeps the long-term rate exact) delivers every edge inside the
// batch loop at the exact cycle, independent of host pass rate (a wall-clock
// flag consumed once per pass would drop edges whenever a pass runs long).
static const uint32_t INT_PERIOD_CYC_Q8 =
    (uint32_t)((uint64_t)EMU_INT_PERIOD_US * CYC_PER_US_Q16 / 256u);  // 204.5 cyc in Q8
static int32_t  s_int_due_q8 = 0;      // countdown (Q8 cycles) to the next /INT edge
static uint32_t g_int_edges_cyc = 0;   // /INT edges actually delivered to the CPU

// Always-on perf counters (1 Hz tick in loop). The diag build prints them on
// USB serial; the production build reports them in the SysEx status reply, so
// real-time health (cyc/s ~= 113636, caps stays 0) is verifiable over USB MIDI.
static uint16_t g_caps = 0;                       // backlog-drop events since boot
static uint32_t g_cyc_mark = 0, g_cyc_per_s = 0;
static uint32_t g_stat_ms = 0;
// Stall telemetry: max gap between loop() entries and max single-pass duration
// since the last 0x40 status request (reset on each reply). Catches any host
// stall (flash program, USB blocking, ISR storm) with ~us resolution.
static uint32_t g_max_gap_us = 0, g_max_pass_us = 0;
// Set by build_status_reply so the pass that answers the 0x40 probe does not
// become the first sample of the window it just opened.
static volatile uint8_t g_probe_pass = 0;
// Loop-shape counters (1 Hz): passes/s and wall time inside the emulation
// batch per second. Together with cyc/s these solve the pass-budget equation
// (per-pass overhead vs interpreter cost).
static uint32_t g_pass_cnt = 0, g_emu_us_acc = 0;
static uint16_t g_pass_per_s = 0, g_emu_ms_per_s = 0;
// Section-profile fields in the 0x41 reply (bytes 30-39). They read 0 unless
// micros() timing is added around loop sections; the bytes keep the layout.
static uint32_t g_sec_us[4];
static uint16_t g_sec_ms_per_s[4];
static uint16_t g_scan_ms_per_s = 0;
static uint16_t g_flash_writes = 0;               // pattern-block programs since boot
static uint16_t g_gate_edges = 0;                 // sequencer gate rising edges
static uint8_t  g_gate_prev  = 0;

// pattern persistence: the full 3x uPD444 store is D650_EXT_BYTES (1536) packed
// bytes, split into 192-byte flash blocks (ids 100..107).
// The EEPROM map in src/combined.h cannot see the real sizes; the asserts
// below tie them together here.
#ifdef SUPEROS_COMBINED
static_assert(EE_OFF_SETTINGS + EMU_SETTINGS_LEN <= EE_OFF_PATT,
              "d650 settings overlap the uPD444 pattern store");
static_assert(EE_OFF_PATT + D650_EXT_BYTES <= EE_OFF_ROM,
              "uPD444 pattern store overlaps the uploaded mask ROM");
static_assert(EE_OFF_ROM + D650_ROM_SIZE <= EE_OFF_DIAG,
              "uploaded mask ROM overlaps the wedge diagnostics");
#endif

static const uint8_t PATT_BLK_BASE = 100, PATT_BLK_LEN = 192;
// 0x47 bounds blk by PATT_BLK_N; this is the check that PATT_BLK_N * the block
// length cannot address past the store it is writing into.
static const uint8_t PATT_BLK_N = D650_EXT_BYTES / PATT_BLK_LEN;   // 8
static_assert(PATT_BLK_N * (uint16_t)PATT_BLK_LEN <= D650_EXT_BYTES,
              "pattern block writes run past the uPD444 store");

// Deferred incremental pattern save (see loop). flash_write_page halts the
// CPU ~9 ms/page and a GC can halt it for up to ~1 s, freezing the emulated
// 303 and missing CLOCK edges. So flash is touched only when a stall is
// invisible (in the menu, or when nothing has played and no key has moved for
// a while), one changed block at a time, spaced SAVE_SPACING_MS apart, with
// the GC paid at idle. A mid-play safety net trickles long-unsaved edits out
// one block per second, right after a gate falling edge, never into a GC.
static bool     s_save_pending = false;
static uint8_t  s_save_cursor  = 0;
static uint32_t s_ram_quiet_ms = 0;
static uint32_t s_ui_ms        = 0;    // last panel key/dial edge
static uint32_t s_gate_edge_ms = 0;    // last sequencer gate rising edge
static uint32_t s_gate_fall_ms = 0;    // last sequencer gate falling edge
static uint32_t s_flush_hold_ms = 0;   // no flash program before this time
#ifndef SUPEROS_COMBINED
static bool     s_gc_dead      = false; // GC failed (over-full arena): stop trying
#endif
static const uint16_t SAVE_QUIET_MS       = 1500;  // RAM quiet before any save
static const uint16_t SAVE_ACT_MS         = 1000;  // recent gate/key edge = active
#ifdef SUPEROS_COMBINED
// EEPROM byte programs never halt the CPU (the sweeper self-paces on
// eeprom_is_ready(), ~3.3 ms/byte, ~300 B/s), so this build does not use the
// flash idle/quiet gating at all: the store drains continuously (see the
// save site in loop). Only completed sweeps are held apart, so a byte that
// churns mid-play is rewritten at most once per hold (EEPROM wear).
static const uint16_t EE_SWEEP_HOLD_MS    = 5000;
#else
static const uint16_t SAVE_SPACING_MS     = 150;   // between idle block programs
static const uint16_t SAVE_TRICKLE_GAP_MS = 1000;  // spacing of mid-play programs
#endif
static const uint32_t SAVE_TRICKLE_MS     = 10000; // mid-play safety flush after
static const uint8_t  SAVE_GC_HEADROOM    = 12;    // idle GC below this many free pages

// External transport -> RUN line as a level, like the 303's DIN-sync RUN wire
// (it feeds the same PA0 input as the RUN/STOP button and stays high while the
// master runs). The sequencer stops as soon as the line falls, so it is held.
// The panel button still passes through whenever the external line is low.
// s_run_force: SysEx 0x49 test override (0/1 = force level, 2 = auto).
static uint8_t s_run_force = 2;

#ifdef SUPEROS_USB_MIDI
// SysEx key injection (test-only): 0x4B <idx> <0|1> holds/releases an input,
// 0x4C <idx> <count> <press_ms> <gap_ms> runs a tap train. Applied by OR-ing
// into H.in after the panel scan, so injected keys see the same 2 ms frame
// quantization as physical keys.
static uint8_t  s_inj_mask[(D650_IN_COUNT + 7) / 8];
static uint8_t  s_inj_any = 0;   // any hold bit set (skips the mask loop when idle)
static uint8_t  s_inj_idx = 0xFF, s_inj_count = 0, s_inj_press = 0, s_inj_gap = 0;
static uint32_t s_inj_t0 = 0;
#endif

static void patt_load_();
static bool patt_save_step();
static uint8_t run_line_level();

// ---------------------------------------------------------------------------
// MIDI OUT (DIN, USART1 @ 31250; mirrored to usbMIDI under SUPEROS_USB_MIDI,
// same dual-output scheme as SuperOS midi.cpp).
// ---------------------------------------------------------------------------
static inline void midi_tx(uint8_t b) { Serial1.write(b); }
static uint8_t midi_out_ch() { return g_set.midi_channel ? (uint8_t)(g_set.midi_channel - 1) : 0; }
static inline bool midi_src() { return emu_clk_base(g_set.clock_source) == EMU_CLK_MIDI; }
// Realtime byte to both MIDI outputs (SuperOS midi.cpp out_clock/out_start/...).
static void rt_out(uint8_t b) {
  if (!g_set.midi_out) return;
  midi_tx(b);
#ifdef SUPEROS_USB_MIDI
  if (usb_sof_alive()) usbMIDI.sendRealTime(b);
#endif
}
static void send_note_on (void *, uint8_t n, uint8_t v){
  midi_tx(0x90|midi_out_ch()); midi_tx(n); midi_tx(v);
#ifdef SUPEROS_USB_MIDI
  if (usb_sof_alive()) {
    usbMIDI.sendNoteOn(n, v, (uint8_t)(midi_out_ch() + 1));
    usbMIDI.send_now();
  }
#endif
}
static void send_note_off(void *, uint8_t n){
  midi_tx(0x80|midi_out_ch()); midi_tx(n); midi_tx(0);
#ifdef SUPEROS_USB_MIDI
  if (usb_sof_alive()) {
    usbMIDI.sendNoteOff(n, 0, (uint8_t)(midi_out_ch() + 1));
    usbMIDI.send_now();
  }
#endif
}

// ---------------------------------------------------------------------------
// CV hook: emulated ports -> SuperOS DAC + MIDI-note-out translation.
// ---------------------------------------------------------------------------
#ifdef EMU_USB_DIAG
static uint32_t dg_cv_commits = 0;
uint32_t dg_emu_us = 0, dg_steps = 0, dg_loops = 0;   // profiling
// bisect switches, toggled over USB serial: L = LED refresh ISR, D = DAC
// output, E = emulation stepping. For isolating input crosstalk sources.
static bool dg_led_off = false, dg_dac_off = false, dg_emu_off = false;
// W = interactive matrix mapping: continuously scan the raw matrix and report
// stable state changes per (select config, line) as the user works the panel.
bool dg_watch = false;
// Watch modes: W = classic 5-config scan, X = 16 PH combos, Z = full 256-value
// PORTF sweep (PH low nibble + PG high nibble) to resolve the board's true
// select logic. State packed 2 bits/line so the full table fits in SRAM.
uint8_t dg_watch_mode = 0;   // 0=W, 1=X, 2=Z
static uint16_t dg_last[256];
static void dg_watch_scan() {
  uint16_t ncfg = (dg_watch_mode == 2) ? 256 : (dg_watch_mode == 1) ? 16 : 5;
  for (uint16_t cfg = 0; cfg < ncfg; cfg++) {
    if      (dg_watch_mode == 2) PORTF = (uint8_t)cfg;
    else if (dg_watch_mode == 1) PORTF = (uint8_t)cfg;      // PG low
    else PORTF = (cfg == 0) ? 0x0F : (uint8_t)(0x0F & ~(1 << (cfg - 1)));
    delayMicroseconds(15);
    uint8_t cnt[8] = {0};
    for (uint8_t n = 0; n < 64; n++) {           // ~25 ms window per config:
      uint8_t v = PINB;                          // spans the tempo-clock period,
      for (uint8_t b = 0; b < 8; b++) if (v & (1 << b)) cnt[b]++;
      delayMicroseconds(390);                    // so a toggling line reads "mid"
    }
    for (uint8_t b = 0; b < 8; b++) {
      uint8_t st = (cnt[b] < 16) ? 0 : (cnt[b] > 48) ? 1 : 2;
      uint8_t sh = (uint8_t)(b << 1);
      uint8_t old = (dg_last[cfg] >> sh) & 3;
      if (st != old) {
        dg_last[cfg] = (uint16_t)((dg_last[cfg] & ~(3u << sh)) | ((uint16_t)st << sh));
        Serial.print(F("# F="));
        if (PORTF < 16) Serial.print('0');
        Serial.print(PORTF, HEX);
        Serial.print(b < 4 ? F(" PA") : F(" PB"));
        Serial.print(b & 3);
        Serial.print(F(" -> "));
        Serial.println(st == 2 ? F("clk") : (st ? F("1") : F("0")));
      }
    }
  }
  PORTF = 0x0F;
  Serial.println(F("# sweep done"));
}
#endif

// Tie re-latch coalescing. On a tied step PI1 (STROBE) stays high with a very
// short low pulse once per step. STROBE also switches the voice board's slide
// S/H (IC12 + C35), and reproducing that pulse disturbs C35, giving a small
// pitch dip per step on held notes. A falling PI1 with gate held and nothing
// else changed is parked here; if the next commit raises PI1 again with
// identical pitch/gate/accent the pair is dropped (STROBE stays high). Any
// other next commit, or the end of the batch, flushes it. Only a fall after
// PI1 was held high (> 64 cycles) is parked: a note-start strobe must not be
// stretched to the batch end.
static uint8_t s_cv_pend = 0, s_pend_p, s_pend_g, s_pend_a;
static uint32_t s_pi1_rise_cyc = 0;
static void apply_cv(uint8_t pitch, uint8_t gate, uint8_t accent, uint8_t slide) __attribute__((noinline));
static void cv_flush() {
  if (s_cv_pend) { s_cv_pend = 0; apply_cv(s_pend_p, s_pend_g, s_pend_a, 0); }
}
static void hook_cv(void *, uint8_t pitch, uint8_t gate, uint8_t accent, uint8_t slide) {
  if (s_cv_pend) {
    if (slide && pitch == s_pend_p && gate == s_pend_g && accent == s_pend_a) {
      s_cv_pend = 0;                       // tie re-latch: no-op on the latch
      return;
    }
    cv_flush();
  }
  if (!slide && gate && DAC::last_slide_ == 1 && DAC::last_gate_ == 1
      && DAC::last_pitch_ == pitch && DAC::last_accent_ == accent
      && (uint32_t)(H.cpu.cyc - s_pi1_rise_cyc) > 64) {
    s_cv_pend = 1; s_pend_p = pitch; s_pend_g = gate; s_pend_a = accent;
    return;
  }
  apply_cv(pitch, gate, accent, slide);
}
static void apply_cv(uint8_t pitch, uint8_t gate, uint8_t accent, uint8_t slide) {
  // No pitch shim: the DAC codes are the factory standard (low C key =
  // 1.000 V = code 23). SuperOS is aligned to the same codes via its clamp_cv.
  if (slide && DAC::last_slide_ != 1) s_pi1_rise_cyc = H.cpu.cyc;
#ifdef EMU_USB_DIAG
  if (dg_dac_off) { dg_cv_commits++; return; }
#endif
  DAC::SetPitch(pitch); DAC::SetGate(gate); DAC::SetAccent(accent); DAC::SetSlide(slide);
  DAC::Send();
  if (gate && !g_gate_prev) { g_gate_edges++; s_gate_edge_ms = millis(); }
  else if (!gate && g_gate_prev) s_gate_fall_ms = millis();
  g_gate_prev = gate;
#ifdef EMU_USB_DIAG
  dg_cv_commits++;
#endif
  // Sequencer notes -> MIDI OUT whenever the sequencer produces gates. Not gated
  // on g_sync.run: with an external source selected but its transport stopped,
  // the 303 can play from the panel RUN/STOP on the fallback internal clock,
  // and those notes must go out too.
  if (g_set.midi_out)
    emu_notes_out_update(&g_out, pitch, gate, accent, slide);
}
// Persistent LED image. The emulated CPU writes LEDs event-driven (a row at a
// time), but Leds::Swap() clears the front buffer every frame, so publishing
// raw events would show mostly-dark frames. Latch state here and republish the
// whole image once per frame.
//
// Mode LEDs (16..19) get a duty-cycle filter: they share PORTC with the
// uPD444 data bus, so pattern-RAM traffic sprays data nibbles into the latch.
// Integrate ON time in emulated machine cycles and threshold per frame, as the
// physical LED + eye do on the real board.
//
// Threshold is 1/16 of the frame, not majority: pattern clear (CLEAR + pattern
// key held) shows as all four LEDs glowing dimly at low duty, data-transient
// noise on OFF LEDs stays far below 1/16, and parked-ON LEDs stay far above it.
// Instantaneous LED image: [0] = LEDs 0-7, [1] = 8-15, [2] bits 0-3 =
// mode LEDs 16-19 (same layout as Leds::back[]). Byte ops via a mask LUT avoid
// 32-bit variable shifts (a loop on the shifter-less AVR) in this hot hook.
static uint8_t  g_led_img[3];
static const uint8_t BIT8[8] = {1, 2, 4, 8, 16, 32, 64, 128};
static uint8_t  g_led_pub[3] = {0xff, 0xff, 0xff};  // last published back[] image
static uint16_t g_mode_on[4];                 // ON cycles this frame, per mode LED
static uint32_t g_mode_acc_cyc, g_mode_frame_cyc;
static uint8_t  g_mode_bits = 0;              // current instantaneous PORTC state
static void mode_led_account() {
  const uint32_t c = H.cpu.cyc;
  const uint16_t d = (uint16_t)(c - g_mode_acc_cyc);
  if (d) {
    for (uint8_t i = 0; i < 4; i++)
      if (g_mode_bits & (1 << i)) g_mode_on[i] = (uint16_t)(g_mode_on[i] + d);
    g_mode_acc_cyc = c;
  }
}
static void hook_led(void *, uint8_t idx, uint8_t on) {
  if (idx >= 16 && idx < 20) {                // mode LED: integrate, don't latch
    const uint8_t bit = (uint8_t)(1 << (idx - 16));
    const uint8_t cur = (g_mode_bits & bit) ? 1 : 0;
    if (cur == (on ? 1 : 0)) return;          // unchanged: free (common case)
    mode_led_account();                       // account elapsed at the old state
    g_mode_bits ^= bit;
    return;
  }
  if (idx < 16) {
    const uint8_t b = BIT8[idx & 7];
    if (on) g_led_img[idx >> 3] |=  b;
    else    g_led_img[idx >> 3] &= (uint8_t)~b;
  }
}
static void leds_publish() {
  mode_led_account();
  const uint32_t total = H.cpu.cyc - g_mode_frame_cyc;
  if (total) {                                // menu freeze: keep previous image
    for (uint8_t i = 0; i < 4; i++) {
      if ((uint32_t)g_mode_on[i] * 16 > total) g_led_img[2] |=  BIT8[i];
      else                                     g_led_img[2] &= (uint8_t)~BIT8[i];
      g_mode_on[i] = 0;
    }
    g_mode_frame_cyc = H.cpu.cyc;
  }
  // Publish straight into the ISR's back buffer (g_led_img[] already has the
  // back[] layout; a per-LED Set loop is too slow here). Skip entirely when the
  // image is unchanged (the ISR keeps displaying back[]; only the menu path
  // uses Set/Swap).
  const uint8_t b0 = g_led_img[0];
  const uint8_t b1 = g_led_img[1];
  const uint8_t b2 = (uint8_t)(g_led_img[2] & 0x0f);
  if (b0 != g_led_pub[0] || b1 != g_led_pub[1] || b2 != g_led_pub[2]) {
    g_led_pub[0] = b0; g_led_pub[1] = b1; g_led_pub[2] = b2;
    const uint8_t s = SREG; cli();
    Leds::back[0] = b0; Leds::back[1] = b1; Leds::back[2] = b2;
    SREG = s;
  }
}
#ifdef D650_ROM_IN_RAM
// Mask-ROM upload indicator (no valid ROM yet, or a transfer in progress).
// Alternates the low-C and high-C key LEDs: slow while waiting for a ROM, fast
// while uploading. Draws directly
// (like the menu) and marks the publish cache dirty so normal LED publishing
// resumes cleanly once a ROM is running.
static void romwait_display() {
  const uint16_t half = s_rom_busy ? 100 : 400;   // ms per LED
  const bool phase = (uint8_t)(millis() / half) & 1;
  Leds::Set(phase ? C_KEY2_LED : C_KEY_LED, true);
  Leds::Swap();
  g_led_pub[0] = g_led_pub[1] = g_led_pub[2] = 0xff;
}
#endif

static const d650_drivers DRV = { hook_cv, hook_led, nullptr };

// ---------------------------------------------------------------------------
// MIDI IN parser (DIN). Realtime clock/transport + Note On/Off (live play + thru).
// ---------------------------------------------------------------------------
// CC 74 = filter cutoff CV, same mapping as SuperOS (midi.cpp): 0 hands the
// cutoff back to the panel knob, 1-127 is the PWM duty (TOP 127).
static void emu_filter_cc(uint8_t v) {
#ifndef EMU_USB_DIAG
  if (v == 0) FilterCv::Release();
  else        FilterCv::Engage(v);
#else
  (void)v;
#endif
}
static uint8_t s_status = 0, s_d1 = 0; static bool s_have_d1 = false;
static bool on_our_channel(uint8_t st) {
  if (g_set.midi_channel == 0) return true;                 // omni
  return (st & 0x0f) == (g_set.midi_channel - 1);
}
static void midi_handle_channel(uint8_t st, uint8_t d1, uint8_t d2) {
  const uint8_t type = st & 0xf0;
  if (g_set.midi_thru) { midi_tx(st); midi_tx(d1); if (type!=0xC0 && type!=0xD0) midi_tx(d2); }
  if (!on_our_channel(st)) return;
  if (type == 0x90 && d2 > 0)      emu_live_note_on(&g_live, d1, d2);   // live play
  else if (type == 0x80 || (type == 0x90 && d2 == 0)) emu_live_note_off(&g_live, d1);
  else if (type == 0xB0 && d1 == 74) emu_filter_cc(d2);
}
#ifdef D650_ROM_IN_RAM
static void din_send_status();   // defined below; answers the editor's 0x40 probe over DIN
static void enter_bootloader();  // defined below; 0x4A must also work over DIN (no-USB builds)
// Feed one raw MIDI byte to the mask-ROM receiver (rom_store.h). Shared by the
// DIN parser and the USB SysEx path so a ROM dump uploads over either transport.
// Decodes straight into the live s_rom, so a confirmed block start freezes the
// interpreter (emu_loop honours s_rom_busy); a failed/aborted transfer restores
// s_rom from the EEPROM copy. DONE persists and reboots into a clean D650C run.
static void rom_rx_feed(uint8_t b) {
  switch (s_rrx.feed(b, millis())) {
    case ROMRX_STARTED: s_rom_busy = true; break;
    case ROMRX_DONE:
      while (s_save_pending) patt_save_step();   // commit pending pattern edits
      // ~6.8 s of blocking EEPROM writes: pump the blink so the indicator keeps
      // moving instead of freezing on whichever LED was last published.
      rom_save(s_rom, romwait_display);
      combined_switch_firmware(FW_D650);         // soft reboot into the emulator
      break;                                     // (does not return)
    case ROMRX_ERROR:
      if (s_rom_valid && s_rom_busy) rom_load(s_rom);
      s_rom_busy = false;
      break;
    default: break;
  }
}
#endif
// MIDI clock / transport in, shared by the DIN and USB paths. Only with a MIDI
// clock source selected (a stray Start in DIN mode would force the RUN line and
// wait for pulses that never come), and only from the port that owns the clock
// (emu_sync_port_owns: one master on both ports must not double the tempo).
// Accepted bytes are echoed to both outputs, as SuperOS does when it follows
// MIDI clock, so the web editor and downstream gear can chase the 303. Clock
// only while the transport runs: stopped, a panel RUN makes the 303 the leader
// (clock_out_service) and an echoed master clock would double it.
// Continue = Start: the 303 has no song position, a RUN edge restarts at step 1.
static uint8_t s_stop_echoed = 0;   // clock_out_service: RUN fall already sent
static void midi_rt_in(uint8_t b, uint8_t port) {
  if (b != 0xF8 && b != 0xFA && b != 0xFB && b != 0xFC) return;
  if (!midi_src() || !emu_sync_port_owns(&g_sync, port, emu_clk_port(g_set.clock_source), millis()))
    return;
  if (b == 0xF8) emu_sync_ext_pulse(&g_sync, EMU_CLK_MIDI);
  else if (b == 0xFC) { emu_sync_transport(&g_sync, 0); emu_notes_out_all_off(&g_out); }
  else emu_sync_transport(&g_sync, 1);
  if (b != 0xF8) s_stop_echoed = (b == 0xFC);
  if (b != 0xF8 || g_sync.run) rt_out(b);
}
static void midi_in_poll() {
  while (Serial1.available()) {
    uint8_t b = (uint8_t)Serial1.read();
#ifdef D650_ROM_IN_RAM
    // Mask-ROM upload over DIN. Fed the raw byte before the channel parser (its
    // SysEx data bytes are otherwise discarded here).
    rom_rx_feed(b);
    // Minimal DIN matcher for the web editor's no-payload queries, so the unit
    // is recognizable over DIN while it sits in D650C mode: F0 7D 36 F7 -> 0x37
    // ROM status (0 none / 1 EEPROM / 2 embedded); F0 7D 40 F7 -> the 0x41
    // status reply (the editor's connection probe). Realtime bytes (>=0xF8) may
    // interleave and must not disturb the walk.
    if (b < 0xF8) {
      static uint8_t s_sxq = 0, s_sxcmd = 0;
      if (b == 0xF0) { s_sxq = 1; }
      else if (s_sxq == 1) s_sxq = (b == 0x7D) ? 2 : 0;
      else if (s_sxq == 2) { s_sxcmd = b; s_sxq = 3; }
      else if (s_sxq == 3) {
        if (b == 0xF7) {
          if (s_sxcmd == 0x36) {
            const uint8_t st = s_rom_valid
              ? ((d650_st_read(EE_ROM_MAGIC) == EE_ROM_MAGIC_VAL) ? 1 : 2) : 0;
            midi_tx(0xF0); midi_tx(0x7D); midi_tx(0x37); midi_tx(st); midi_tx(0xF7);
          } else if (s_sxcmd == 0x40) {
            din_send_status();
          } else if (s_sxcmd == 0x4A) {
            // Bootloader entry must work over DIN too: the no-USB-C hardware
            // has no other transport, and the whole point of 0x4A is updating
            // without the power-on button combo.
            enter_bootloader();                    // does not return
#ifdef SUPEROS_COMBINED
          } else if (s_sxcmd == 0x4D) {
            // Firmware switch to SuperOS over DIN (web editor's Switch button).
            while (s_save_pending) patt_save_step();
            combined_switch_firmware(FW_SUPEROS);  // does not return
#endif
          }
        }
        s_sxq = 0;      // any byte after the command ends this short-query walk
      }
    }
#endif
    if (b >= 0xF8) {                          // realtime (may interleave)
      midi_rt_in(b, EMU_PORT_DIN);
      continue;
    }
    // Status. System common (0xF0-0xF7, incl. SysEx) clears running status so
    // its data bytes below are ignored instead of misparsed as channel messages.
    if (b & 0x80) { s_status = (b < 0xF0) ? b : 0; s_have_d1 = false; continue; }
    if (!s_status) continue;                                      // data inside SysEx etc.
    if (!s_have_d1) { s_d1 = b; s_have_d1 = true; }               // data1
    else {                                                        // data2 -> complete
      midi_handle_channel(s_status, s_d1, b); s_have_d1 = false;
    }
  }
}

// ---------------------------------------------------------------------------
// CLOCK status-line sampler (PA3) + DIN run/stop (PA0). The board's own tempo
// oscillator (panel TEMPO knob) drives PA3 as a 24 ppqn square wave; the DIN
// jack's switching contacts substitute the DIN run and clock on the same RUN
// (PA0) / CLOCK (PA3) status lines when a cable is plugged. So one sampler
// serves both: in INTERNAL mode PA3 carries the knob oscillator (tempo follows
// the knob, exactly like the real 303 / SuperOS-303), and in DIN mode it
// carries the sync-in clock. The 4 ms matrix frame is too coarse for 24 ppqn
// edge detection above ~120 BPM, so sample the lines directly at ~1 kHz:
// select high (same setup PollInputs uses), short settle, read, edge-detect.
// MIDI mode does not use PA3 (MIDI clock arrives as 0xF8 bytes).
// ---------------------------------------------------------------------------
static uint8_t s_sync_prev = 0, s_run_prev = 0;
static void clock_in_poll() {
  const uint8_t src = emu_clk_base(g_set.clock_source);
  // The LED refresh ISR samples the status lines at ~2 kHz during its own
  // all-selects-high settle window (Leds::last_status_pinb). Edge-detect on
  // the snapshot; costs a few cycles per pass.
  const uint8_t v = Leds::last_status_pinb;
  const uint8_t c = (uint8_t)((v >> 3) & 1);   // CLOCK status line (PA3)
  const uint8_t r = (uint8_t)(v & 1);          // RUN status line (PA0)
  // Rising = one 24 ppqn pulse: the DIN master's clock while DIN transport
  // runs, otherwise the tempo knob (also in MIDI mode while MIDI is stopped,
  // so the panel RUN/STOP plays at the knob tempo, as in SuperOS).
  if (c && !s_sync_prev) {
    if (src == EMU_CLK_DIN && g_sync.run) {
      g_sync.clk_last_pulse_us = micros();
      emu_sync_ext_pulse(&g_sync, EMU_CLK_DIN);
    } else {
      emu_sync_knob_pulse(&g_sync, micros());
    }
  }
  s_sync_prev = c;
  // DIN run/stop is a level on PA0; INTERNAL has no external transport (the
  // panel RUN/STOP button drives the ROM's own play latch through the matrix).
  if (src == EMU_CLK_DIN && r != s_run_prev) {
    emu_sync_transport(&g_sync, r);
    if (!r) emu_notes_out_all_off(&g_out);
  }
  s_run_prev = r;
}

// ---------------------------------------------------------------------------
// Settings persistence (flash block; internal EEPROM in the combined build)
// ---------------------------------------------------------------------------
#ifdef SUPEROS_COMBINED
// Fresh EEPROM (magic missing) at boot: patt_load_ must NOT read the erased
// 0xFF area into the store; it keeps the zeroed SRAM store and lets the idle
// sweeper seed the EEPROM area with it in the background.
static bool s_ee_virgin = false;
static void settings_save() {
  uint8_t b[EMU_SETTINGS_LEN]; emu_settings_serialize(&g_set, b);
  d650_st_write_block(b, EE_EMU_SETTINGS, EMU_SETTINGS_LEN);
  d650_st_write(EE_EMU_MAGIC, EE_EMU_MAGIC_VAL);
}
static void settings_load() {
  if (d650_st_read(EE_EMU_MAGIC) == EE_EMU_MAGIC_VAL) {
    uint8_t b[EMU_SETTINGS_LEN];
    d650_st_read_block(b, EE_EMU_SETTINGS, EMU_SETTINGS_LEN);
    emu_settings_deserialize(&g_set, b);
  } else {
    s_ee_virgin = true;
    emu_settings_defaults(&g_set);
    settings_save();   // stamps the magic
  }
}
#else
static void settings_load() {
  uint8_t b[EMU_SETTINGS_LEN];
  if (g_flash.read(FB_EMU_SETTINGS, b, EMU_SETTINGS_LEN) == EMU_SETTINGS_LEN)
    emu_settings_deserialize(&g_set, b);
  else emu_settings_defaults(&g_set);
}
static void settings_save() {
  uint8_t b[EMU_SETTINGS_LEN]; emu_settings_serialize(&g_set, b);
  g_flash.write(FB_EMU_SETTINGS, b, EMU_SETTINGS_LEN);
}
#endif
static void settings_apply() {
  Leds::brightness = g_set.led_brightness;
  emu_sync_set_source(&g_sync, g_set.clock_source);
  emu_sync_set_bpm(&g_sync, g_set.internal_bpm);
  emu_notes_out_init(&g_out, g_set.pitch_base);
  g_out.note_on = send_note_on; g_out.note_off = send_note_off; g_out.u = nullptr;
  emu_live_init(&g_live, g_set.pitch_base);
}

// ---------------------------------------------------------------------------
// Leader clock + transport out (SuperOS midi_leader_transport): whenever the
// 303 is not following a running MIDI transport (INTERNAL, DIN sync, or a MIDI
// source while MIDI is stopped), a rising RUN line sends Start, a falling one
// Stop, and every CLOCK rising edge while running sends 0xF8, on DIN and USB.
// The ROM has no play latch of its own: RUN is a level on PA0 (the panel
// flip-flop, the DIN run wire, or run_line_level()), so H.in[D650_IN_RUN] IS
// the play state. A followed MIDI clock is echoed in midi_rt_in instead.
// Frozen while the menu is open (the emulated 303 does not run there).
// ---------------------------------------------------------------------------
static uint32_t s_clk_out_mark = 0;
static uint8_t  s_run_out = 0;
static void clock_out_service() {
  if (g_menu) return;
  const uint8_t run = H.in[D650_IN_RUN] & 1;
  const bool leader = !(midi_src() && g_sync.run);
  // The RUN fall after an echoed MIDI Stop lands a frame later: not a second Stop.
  if (leader && run != s_run_out && (run || !s_stop_echoed)) rt_out(run ? 0xFA : 0xFC);
  if (run != s_run_out) s_stop_echoed = 0;
  s_run_out = run;
  if (!leader || !run) { s_clk_out_mark = g_sync.clk_edges; return; }
  while (s_clk_out_mark != g_sync.clk_edges) { ++s_clk_out_mark; rt_out(0xF8); }
}

// ---------------------------------------------------------------------------
// USB MIDI (SUPEROS_USB_MIDI): RX mirror of the DIN handling, plus a small
// SysEx status/config protocol. Framing is SuperOS's (F0 7D <cmd> ... F7);
// commands live at 0x40+ so they never collide with the web editor's 0x10-0x2F
// range, and SuperOS ignores them. This is what makes the production
// build (which has no USB serial) testable and configurable over USB-C:
//   0x40              -> reply 0x41: clock source, channel, BPM, run, gate,
//                        pitch, accent/slide, clk_edges(14b), cyc/s(21b),
//                        caps(14b); all 7-bit fields, LSB first
//   0x42 <src>        -> set clock source 0=INTERNAL 1=MIDI any port 2=DIN
//                        3=MIDI TRS only 4=MIDI USB only (saved)
//   0x43 <lo7> <hi7>  -> set internal BPM 20..300 (saved)
//   0x44 <ch>         -> set MIDI channel 0=omni, 1..16 (saved)
//   0x46 <blk>        -> read pattern RAM block: reply 0x47 <blk> <220 packed>
//   0x47 <blk> <220b> -> write pattern RAM block; reply 0x48 <blk> <0=ok 1=err>
//   0x4A              -> reboot into the SysEx bootloader (no reply: the
//                        device detaches and re-enumerates as
//                        "SuperOS-303 Bootloader"; send the update .syx,
//                        its trailing 0x02 command reboots back to the app)
// Each config command answers with the 0x41 status reply as the ack.
// Blocks are the flash-persist granularity: 8 x 192 bytes of the packed
// uPD444 store (H.ext, 2 nibbles/byte = the full 3072-nibble pattern memory),
// 7-bit packed for SysEx (192 raw -> 220 wire bytes). This is the raw-RAM
// foundation for web editing and pattern backup: the host page reads/writes
// native 303 pattern memory directly, no format translation in firmware.
// ---------------------------------------------------------------------------
// Build the 46-byte 0x41 status reply (F0/F7 added by the transport). Shared by
// the USB sender and the DIN sender (D650_ROM_IN_RAM) so the web editor's
// connection probe (0x40) is answered over either transport.
static uint8_t build_status_reply(uint8_t *r) {
  r[0]  = 0x7D; r[1] = 0x41;
  r[2]  = g_set.clock_source;
  r[3]  = g_set.midi_channel;
  r[4]  = (uint8_t)(g_set.internal_bpm & 0x7F);
  r[5]  = (uint8_t)((g_set.internal_bpm >> 7) & 0x7F);
  r[6]  = (uint8_t)(g_sync.run & 1);
  r[7]  = (uint8_t)(H.gate & 1);
  r[8]  = (uint8_t)(H.pitch & 0x7F);
  r[9]  = (uint8_t)((H.accent & 1) | ((H.slide & 1) << 1));
  r[10] = (uint8_t)(g_sync.clk_edges & 0x7F);
  r[11] = (uint8_t)((g_sync.clk_edges >> 7) & 0x7F);
  r[12] = (uint8_t)(g_cyc_per_s & 0x7F);
  r[13] = (uint8_t)((g_cyc_per_s >> 7) & 0x7F);
  r[14] = (uint8_t)((g_cyc_per_s >> 14) & 0x7F);
  r[15] = (uint8_t)(g_caps & 0x7F);
  r[16] = (uint8_t)((g_caps >> 7) & 0x7F);
  r[17] = H.in[D650_IN_RUN] & 1;            // current RUN line level at the CPU
  r[18] = (uint8_t)(g_gate_edges & 0x7F);
  r[19] = (uint8_t)((g_gate_edges >> 7) & 0x7F);
  // stall telemetry since the previous status request, 128 us units (14 bit
  // spans 2.1 s), then reset so each poll reports its own interval
  uint32_t q = g_max_gap_us >> 7;  if (q > 16383) q = 16383;
  r[20] = (uint8_t)(q & 0x7F); r[21] = (uint8_t)((q >> 7) & 0x7F);
  q = g_max_pass_us >> 7;          if (q > 16383) q = 16383;
  r[22] = (uint8_t)(q & 0x7F); r[23] = (uint8_t)((q >> 7) & 0x7F);
  r[24] = (uint8_t)(g_flash_writes & 0x7F);
  r[25] = (uint8_t)((g_flash_writes >> 7) & 0x7F);
  r[26] = (uint8_t)(g_pass_per_s & 0x7F);
  r[27] = (uint8_t)((g_pass_per_s >> 7) & 0x7F);
  r[28] = (uint8_t)(g_emu_ms_per_s & 0x7F);
  r[29] = (uint8_t)((g_emu_ms_per_s >> 7) & 0x7F);
  for (uint8_t i = 0; i < 4; i++) {
    r[30 + 2*i] = (uint8_t)(g_sec_ms_per_s[i] & 0x7F);
    r[31 + 2*i] = (uint8_t)((g_sec_ms_per_s[i] >> 7) & 0x7F);
  }
  r[38] = (uint8_t)(g_scan_ms_per_s & 0x7F);
  r[39] = (uint8_t)((g_scan_ms_per_s >> 7) & 0x7F);
  // live H.in bitmap (40 inputs, 7 per byte): the emulated CPU's current input
  // lines incl. the physical mode dial
  for (uint8_t i = 0; i < 6; i++) r[40 + i] = 0;
  for (uint8_t i = 0; i < D650_IN_COUNT; i++)
    if (H.in[i]) r[40 + i / 7] |= (uint8_t)(1 << (i % 7));
  // These two bytes carry the remainder inside the 128 us quantum above, so a
  // host can reconstruct the figure to 1 us. Appended: r[0..45] keep their
  // meaning and units.
  r[46] = (uint8_t)(g_max_gap_us  & 0x7F);
  r[47] = (uint8_t)(g_max_pass_us & 0x7F);
  g_max_gap_us = g_max_pass_us = 0;
  g_probe_pass = 1;
  return 48;
}
#ifdef D650_ROM_IN_RAM
// DIN 0x41 status reply: lets the web editor's connection probe (0x40) detect a
// D650C unit over DIN as well as USB, so a ROM upload can be driven over either.
static void din_send_status() {
  uint8_t r[48];
  const uint8_t n = build_status_reply(r);
  midi_tx(0xF0);
  for (uint8_t i = 0; i < n; i++) midi_tx(r[i]);
  midi_tx(0xF7);
}
#endif
#ifdef D650_ROM_IN_RAM
// 0x4A: reboot into the SysEx bootloader without the power-on button combo.
// Parks BOOT_MAGIC in GPIOR0 (survives the jmp; any real reset clears it) so
// the bootloader stays resident instead of bouncing back to the app, and
// detaches USB first so the host sees a clean disconnect before the
// bootloader's own device attaches. Outside the SUPEROS_USB_MIDI block: the
// DIN path calls this too, and on no-USB builds the USB writes are no-ops on
// an already-down controller. A bootloader without the GPIOR0 magic check
// falls straight back into the app; enter it with TAP held at power-on instead.
static void enter_bootloader() {
  // Flush any pending pattern edits first: the jump never returns and the
  // packed uPD444 store in SRAM is lost. Bounded: <= 8 blocks, changed only.
  while (s_save_pending) patt_save_step();
  cli();
  UDCON |= (1 << DETACH);
  _delay_ms(30);                 // host must register the drop first
  USBCON = 0;                    // leave the controller clean for the
  PLLCSR = 0;                    // bootloader's own init
  GPIOR0 = 0xB7;                 // BOOT_MAGIC, keep in sync with bootload.c
  asm volatile("jmp 0x1F000");   // boot section (BOOTRST, BOOTSZ=01)
}
#endif
#ifdef SUPEROS_USB_MIDI
static bool chan_ok(uint8_t ch /*1..16*/) {
  return g_set.midi_channel == 0 || ch == g_set.midi_channel;
}
// `0x40 [pad]`: an optional trailing byte appends `pad` filler bytes to the
// reply, to check whether max_pass depends on the reply size. Bare `0x40` is
// pad 0. Capped at 32 because the reply buffer is a stack frame.
static uint8_t g_status_pad = 0;      // extra bytes on the NEXT reply, 0..32
static void usb_send_status() {
uint8_t r[48 + 32];
  uint8_t n = build_status_reply(r);
  for (uint8_t i = 0; i < g_status_pad; i++) r[n + i] = 0;
  n = (uint8_t)(n + g_status_pad);
  if (usb_sof_alive()) usbMIDI.sendSysEx(n, r, false);   // core wraps F0 .. F7
}
// 7-bit pack/unpack (SuperOS midi.cpp scheme): each group of up to 7 raw bytes
// goes out as 1 MSB-bitmap byte + 7 low-7-bit bytes. 192 raw -> 220 wire bytes.
static const uint16_t PATT_WIRE_LEN = 220;
static uint16_t pack7(const uint8_t *src, uint16_t len, uint8_t *out) {
  uint16_t o = 0;
  for (uint16_t i = 0; i < len; i += 7) {
    uint8_t msb = 0;
    const uint8_t n = (len - i >= 7) ? 7 : (uint8_t)(len - i);
    for (uint8_t b = 0; b < n; ++b)
      if (src[i + b] & 0x80) msb |= (uint8_t)(1u << b);
    out[o++] = msb;
    for (uint8_t b = 0; b < n; ++b) out[o++] = src[i + b] & 0x7F;
  }
  return o;
}
static void unpack7(const uint8_t *src, uint16_t wire_len, uint8_t *out) {
  uint16_t i = 0, o = 0;
  while (i < wire_len) {
    const uint8_t msb = src[i++];
    for (uint8_t b = 0; b < 7 && i < wire_len; ++b)
      out[o++] = (uint8_t)(src[i++] | ((msb >> b) & 1 ? 0x80 : 0));
  }
}
static void usb_send_ram_block(uint8_t blk) {
  uint8_t r[3 + PATT_WIRE_LEN];
  r[0] = 0x7D; r[1] = 0x47; r[2] = blk;
  const uint16_t wl = pack7(&H.ext[(uint16_t)blk * PATT_BLK_LEN], PATT_BLK_LEN, r + 3);
  if (usb_sof_alive()) usbMIDI.sendSysEx((uint16_t)(3 + wl), r, false);
}
static void usb_ram_ack(uint8_t blk, uint8_t status) {
  const uint8_t r[4] = { 0x7D, 0x48, blk, status };
  if (usb_sof_alive()) usbMIDI.sendSysEx(4, r, false);
}
static void usb_sysex_msg(const uint8_t *data, unsigned int sz) {
  if (sz < 4 || data[0] != 0xF0 || data[sz - 1] != 0xF7) return;
  const uint8_t *p = data + 1;
  const unsigned n = sz - 2;
  if (p[0] != 0x7D || n < 2) return;
  switch (p[1]) {
  case 0x40:
    // p[2] is the optional pad count; n counts p[0..] so n >= 3 means present.
    g_status_pad = (n >= 3 && p[2] <= 32) ? p[2] : 0;
    usb_send_status();
    break;
#ifdef D650_ROM_IN_RAM
  case 0x36: {   // web editor: mask-ROM status query -> 0x37 reply
    const uint8_t st = s_rom_valid
      ? ((d650_st_read(EE_ROM_MAGIC) == EE_ROM_MAGIC_VAL) ? 1 : 2) : 0;
    const uint8_t r[3] = { 0x7D, 0x37, st };
    if (usb_sof_alive()) usbMIDI.sendSysEx(3, r, false);
    break;
  }
#endif
  case 0x42:
    if (n >= 3 && p[2] < EMU_CLK_COUNT) {
      g_set.clock_source = p[2];
      settings_apply(); settings_save(); usb_send_status();
    }
    break;
  case 0x43:
    if (n >= 4) {
      uint16_t bpm = (uint16_t)(p[2] | ((uint16_t)p[3] << 7));
      if (bpm >= 20 && bpm <= 300) {
        g_set.internal_bpm = bpm;
        settings_apply(); settings_save(); usb_send_status();
      }
    }
    break;
  case 0x44:
    if (n >= 3 && p[2] <= 16) {
      g_set.midi_channel = p[2];
      settings_apply(); settings_save(); usb_send_status();
    }
    break;
  case 0x46:
    if (n >= 3 && p[2] < PATT_BLK_N) usb_send_ram_block(p[2]);
    break;
  case 0x49:   // RUN line test override: 0/1 force level, 2 = auto (default)
    if (n >= 3 && p[2] <= 2) { s_run_force = p[2]; usb_send_status(); }
    break;
  case 0x4B:   // key hold override: <idx> <0|1> (test only)
    if (n >= 4 && p[2] < D650_IN_COUNT) {
      if (p[3]) s_inj_mask[p[2] >> 3] |= (uint8_t)(1 << (p[2] & 7));
      else      s_inj_mask[p[2] >> 3] &= (uint8_t)~(1 << (p[2] & 7));
      s_inj_any = 0;
      for (uint8_t i = 0; i < sizeof(s_inj_mask); i++) s_inj_any |= s_inj_mask[i];
      usb_send_status();
    }
    break;
  case 0x4C:   // key tap train: <idx> <count> <press_ms> <gap_ms> (test only)
    if (n >= 6 && p[2] < D650_IN_COUNT) {
      s_inj_idx = p[2]; s_inj_count = p[3];
      s_inj_press = p[4]; s_inj_gap = p[5];
      s_inj_t0 = millis();
      usb_send_status();
    }
    break;
  case 0x4A:
    enter_bootloader();          // does not return
    break;
#ifdef SUPEROS_COMBINED
  case 0x4D:   // switch firmware to SuperOS (reboots; no reply)
    while (s_save_pending) patt_save_step();
    combined_switch_firmware(FW_SUPEROS);   // does not return
    break;
#endif
  case 0x47:
    if (n >= 3 + PATT_WIRE_LEN && p[2] < PATT_BLK_N) {
      const uint8_t blk = p[2];
      uint8_t *dst = &H.ext[(uint16_t)blk * PATT_BLK_LEN];
      unpack7(p + 3, PATT_WIRE_LEN, dst);
#ifdef SUPEROS_COMBINED
      // Blocking update of just this block. EEPROM worst case (all 192 bytes
      // differ) is ~630 ms; on the FRAM backend it is ~2 ms.
      d650_st_write_block(dst, EE_EMU_PATT + (uint16_t)blk * PATT_BLK_LEN, PATT_BLK_LEN);
      d650_st_write(EE_EMU_MAGIC, EE_EMU_MAGIC_VAL);
#else
      g_flash.write((uint8_t)(PATT_BLK_BASE + blk), dst, PATT_BLK_LEN);  // persist just this block
#endif
      usb_ram_ack(blk, 0);
    } else if (n >= 3) {
      usb_ram_ack(p[2], 1);
    }
    break;
  default: break;   // SuperOS web-editor pattern commands (0x10-0x2F) are not
                    // handled in D650C mode
  }
}
// USB SysEx reassembly (same reason as SuperOS midi.cpp): the AVR usb_midi
// core's complete-message buffer is only 60 bytes, but the 0x47 RAM write is
// F0 + 3 header + 220 packed + F7 = 225 bytes. Oversized messages are dropped.
static constexpr uint16_t kUsxCap = 3 + 3 + PATT_WIRE_LEN + 2;
#ifdef SUPEROS_COMBINED
// Shared with SuperOS's reassembly buffer (see combined.h): one firmware runs
// per boot, so they never both need it.
static_assert(kUsxCap <= FW_USB_SYSEX_SCRATCH, "USB SysEx scratch too small");
static uint8_t *const s_usx_buf = g_usb_sysex_scratch;
#else
static uint8_t  s_usx_buf[kUsxCap];
#endif
static uint16_t s_usx_len  = 0;
static bool     s_usx_drop = false;
static void usb_sysex_partial(const uint8_t *data, uint16_t length, bool complete) {
#ifdef D650_ROM_IN_RAM
  // Mask-ROM upload over USB-C. A ROM block is ~270 B (F0 7D 03 03 7E 03 <blk>
  // <256 nibbles> <ck> F7), streamed so it never has to go through
  // the whole-message reassembly path. Stream every byte straight into the
  // receiver state machine instead (it ignores everything that isn't the ROM
  // framing, so config/pattern messages still reassemble normally below).
  for (uint16_t i = 0; i < length; ++i) rom_rx_feed(data[i]);
#endif
  if (s_usx_len == 0) s_usx_drop = false;
  if (!s_usx_drop) {
    if (s_usx_len + length <= kUsxCap) {
      for (uint16_t i = 0; i < length; ++i) s_usx_buf[s_usx_len++] = data[i];
    } else {
      s_usx_drop = true;
    }
  }
  if (complete) {
    if (!s_usx_drop) usb_sysex_msg(s_usx_buf, s_usx_len);
    s_usx_len = 0;
    s_usx_drop = false;
  }
}
static void usb_midi_poll() {
  // Bounded drain (same rationale as SuperOS midi.cpp): read() returns false
  // for SysEx-continuation packets too, so keep going past a false return.
  // But bail out as soon as the RX endpoint is empty: this poll runs every
  // pass and must stay cheap. The probe is the same RWAL/RXOUTI check read() performs first
  // (endpoint 4 = MIDI_RX_ENDPOINT in the AVR usb_midi core).
  for (uint8_t n = 0; n < 48; ++n) {
    {
      const uint8_t s = SREG; cli();
      UENUM = 4;
      const uint8_t c = UEINTX;
      SREG = s;
      if (!(c & ((1 << RWAL) | (1 << RXOUTI)))) break;
    }
    if (!usbMIDI.read()) continue;
    const uint8_t t = usbMIDI.getType();
    if (t == usbMIDI.NoteOn) {
      if (!chan_ok(usbMIDI.getChannel())) continue;
      const uint8_t v = usbMIDI.getData2();
      if (v) emu_live_note_on(&g_live, usbMIDI.getData1(), v);
      else   emu_live_note_off(&g_live, usbMIDI.getData1());
    } else if (t == usbMIDI.NoteOff) {
      if (chan_ok(usbMIDI.getChannel())) emu_live_note_off(&g_live, usbMIDI.getData1());
    } else if (t == usbMIDI.ControlChange) {
      if (chan_ok(usbMIDI.getChannel()) && usbMIDI.getData1() == 74) emu_filter_cc(usbMIDI.getData2());
    } else if (t == usbMIDI.Clock || t == usbMIDI.Start || t == usbMIDI.Continue || t == usbMIDI.Stop) {
      midi_rt_in(t, EMU_PORT_USB);
    }
  }
}
#endif

// ---------------------------------------------------------------------------
// Config menu (mirrors SuperOS): FUNCTION + CLEAR to enter. Number keys 1-8
// (+ D# = high bank) set MIDI channel 1-16. TIME cycles clock source
// (INTERNAL->MIDI any->MIDI TRS->MIDI USB->DIN), LEDs as below.
// A# + UP/DOWN sets brightness. CLEAR exits.
// ---------------------------------------------------------------------------
static void menu_show_channel() {
  uint8_t dc = g_set.midi_channel ? g_set.midi_channel : 1;
  static bool s_high = false;
  if (g_inputs[DSHARP_KEY].rising()) s_high = !s_high;
  Leds::Set(DSHARP_KEY_LED, s_high);
  if (s_high) { if (dc >= 9 && dc <= 16) Leds::Set(OutputIndex((dc-9)&7), true); }
  else        { if (dc >= 1 && dc <= 8)  Leds::Set(OutputIndex((dc-1)&7), true); }
  for (uint8_t i = 0; i < 8; ++i)
    if (g_inputs[i].rising()) { g_set.midi_channel = (uint8_t)(i + 1 + (s_high ? 8 : 0)); settings_save(); break; }
}
static void process_menu() {
  Leds::Set(FUNCTION_MODE_LED, true);
  menu_show_channel();

  // clock source, cycled by TIME as in SuperOS: INTERNAL (LEDs off) -> MIDI
  // any port (TIME solid) -> MIDI TRS only (TIME blink) -> MIDI USB-C only
  // (TIME double blink) -> DIN sync (PITCH lit; the DIN signals ride the
  // board's own RUN/CLOCK status lines via the sync jack's switching contacts).
  if (g_inputs[TIME_KEY].rising()) {
    static const uint8_t NEXT[EMU_CLK_COUNT] = {
      EMU_CLK_MIDI,       // INTERNAL ->
      EMU_CLK_MIDI_TRS,   // MIDI     ->
      EMU_CLK_INTERNAL,   // DIN      ->
      EMU_CLK_MIDI_USB,   // MIDI_TRS ->
      EMU_CLK_DIN };      // MIDI_USB ->
    g_set.clock_source = NEXT[g_set.clock_source < EMU_CLK_COUNT ? g_set.clock_source : 0];
    settings_apply(); settings_save();
  }
  {
    const uint8_t port = emu_clk_port(g_set.clock_source);
    const uint16_t ph = (uint16_t)(millis() % 1000u);
    const bool lit = port == 0 ? true : port == 1 ? ph < 500
                   : (ph < 120 || (ph >= 240 && ph < 360));
    Leds::Set(TIME_MODE_LED, midi_src() && lit);
  }
  Leds::Set(PITCH_MODE_LED, g_set.clock_source == EMU_CLK_DIN);

  // MIDI thru on ACCENT
  Leds::Set(ACCENT_KEY_LED, g_set.midi_thru != 0);
  if (g_inputs[ACCENT_KEY].rising()) { g_set.midi_thru = !g_set.midi_thru; settings_save(); }

  // brightness: A# + UP/DOWN
  if (g_inputs[ASHARP_KEY].held()) {
    Leds::Set(ASHARP_KEY_LED, true);
    if (g_inputs[UP_KEY].rising()   && g_set.led_brightness < 8) { g_set.led_brightness++; Leds::brightness=g_set.led_brightness; settings_save(); }
    if (g_inputs[DOWN_KEY].rising() && g_set.led_brightness > 1) { g_set.led_brightness--; Leds::brightness=g_set.led_brightness; settings_save(); }
  }

#ifdef SUPEROS_COMBINED
  // G# = boot the SuperOS firmware. Blinking G# = the D650C is the running
  // firmware (SuperOS's menu shows it solid). On press: flush the uPD444
  // store to EEPROM first (bounded: changed bytes only), then reboot.
  Leds::Set(GSHARP_KEY_LED, (millis() >> 8) & 1);
  if (g_inputs[GSHARP_KEY].rising()) {
    while (s_save_pending) patt_save_step();
    combined_switch_firmware(FW_SUPEROS);   // does not return
  }
#endif

  // exit on CLEAR or FUNCTION (entry used FUNCTION *held* + CLEAR rising, so
  // a fresh FUNCTION press here is unambiguous)
  if (g_inputs[CLEAR_KEY].rising() || g_inputs[FUNCTION_KEY].rising()) g_menu = false;
}

// ---------------------------------------------------------------------------
// Input refresh: poll matrix; enter/exit menu; feed emulator when not in menu.
// ---------------------------------------------------------------------------
// Direct-port matrix scan, faster than the generic PollInputs (whose
// array-indexed digitalRead/digitalWrite would eat too much of the real-time
// budget). All eight matrix lines live on PINB (bits 0-3 = PA status, 4-7 =
// PB buttons) and the selects are PORTF bits 0-3, so each row is one settle +
// one PINB read.
// The PA (status) nibble needs a longer settle than the PB (button) nibble:
// those lines are driven high in other select states and decay through the
// switch board's 15 K pulldowns when the select changes, so read too early
// they ghost presses. Buttons are read at +15 us, the status nibble at +29 us.
#define PA_EXTRA_SETTLE_US 14
static void fast_poll_inputs(PinState *in) {
  PORTF = 0x0f;                                  // all selects high
  digitalWriteFast(PG0_PIN, LOW);                // clear LED drive residue
  digitalWriteFast(PG1_PIN, LOW);                // (same as PollInputs)
  digitalWriteFast(PG2_PIN, LOW);
  digitalWriteFast(PG3_PIN, LOW);
  delayMicroseconds(SWITCH_DELAY + PA_EXTRA_SETTLE_US);
  uint8_t v = PINB;
  for (uint8_t j = 0; j < 4; ++j)                // status pins: RUN/TAP/-/CLOCK
    in[EXTRA_PIN_OFFSET + j].push((v >> j) & 1);
  for (uint8_t i = 0; i < 4; ++i) {
    PORTF = (uint8_t)(0x0f & ~(1 << i));         // row select low
    delayMicroseconds(SWITCH_DELAY);
    const uint8_t vb = PINB;                     // buttons: valid at +15 us
    delayMicroseconds(PA_EXTRA_SETTLE_US);
    const uint8_t va = PINB;                     // status: residual decayed
    for (uint8_t j = 0; j < 4; ++j) {
      in[ 0 + i*4 + j].push((vb >> (4 + j)) & 1); // PBx = button block
      in[16 + i*4 + j].push((va >> j) & 1);       // PAx = status block
    }
  }
  PORTF = 0x0f;
}

static void refresh_inputs() {
  Leds::PauseRefresh();
  fast_poll_inputs(g_inputs);
  // Re-light the matrix NOW with the last frame so the scan (all selects high,
  // columns low) leaves no dark tail. Redraw() holds the last SendISR image
  // without advancing the row/PWM counters or re-phasing the timer, so the
  // refresh free-runs at a fixed cadence and brightness does not follow tempo.
#ifdef EMU_USB_DIAG
  if (!dg_led_off) { Leds::Redraw(); Leds::ResumeRefresh(); }
#else
  Leds::Redraw();
  Leds::ResumeRefresh();
#endif

  // menu entry: FUNCTION held + CLEAR rising (TAP not held), like SuperOS
  if (!g_menu && g_inputs[FUNCTION_KEY].held() && g_inputs[CLEAR_KEY].rising() && !g_inputs[TAP_NEXT].held()) {
    g_menu = true;
    // Clear the last-fed inputs (FUNCTION held, etc.) so the frozen 303 does
    // not see stale keys for a frame after menu exit.
    for (uint8_t i = 0; i < D650_IN_COUNT; i++) H.in[i] = 0;
    return;
  }

  if (g_menu) { process_menu(); return; }             // emulator frozen while in menu

  // held(), not read(): read() is the raw last sample, so a contact-bounce low
  // on the sample point would look like a release+repress mid-tap. held() is
  // high if any of the last 3 samples was high: press recognition still starts
  // on the first sample, bounce lows are bridged, release stretches ~8 ms
  // (harmless for keys). CLOCK is overwritten from g_sync every pass and RUN
  // is OR-ed with the external level below, so neither is affected.
  // One pass: feed H.in from the debounced samples AND detect key/dial edges
  // (any edge on inputs 0..TAP_NEXT = hands on the panel; holds flash programs
  // off per the save policy). CLOCK (35) toggles freely and stays excluded.
  uint8_t edge = 0;
  for (uint8_t i = 0; i < D650_IN_COUNT && i < INPUT_COUNT; i++) {
    const uint8_t st = g_inputs[i].state;
    H.in[i] = (st & STATE_ON) ? 1 : 0;                // held()
    if (i <= TAP_NEXT) {
      const uint8_t on = st & STATE_ON;
      edge |= (on == STATE_RISING) | (on == STATE_FALLING);
    }
  }
  if (edge) s_ui_ms = millis();
  if (run_line_level()) H.in[D650_IN_RUN] = 1;        // DIN-style run line (level)

#ifdef SUPEROS_USB_MIDI
  // test-only SysEx key injection (see s_inj_* above). Any active injection
  // counts as panel activity so the flash-save policy behaves as with real keys.
  if (s_inj_any || s_inj_count) {
    if (s_inj_any) {
      uint8_t m = 1, b = 0;
      for (uint8_t i = 0; i < D650_IN_COUNT; i++) {
        if (s_inj_mask[b] & m) H.in[i] = 1;
        m <<= 1; if (!m) { m = 1; b++; }
      }
    }
    if (s_inj_count && s_inj_idx < D650_IN_COUNT) {
      const uint32_t el = millis() - s_inj_t0;
      const uint16_t period = (uint16_t)s_inj_press + s_inj_gap;
      const uint32_t tap = period ? el / period : s_inj_count;
      if (tap >= s_inj_count) s_inj_count = 0;
      else if (el - tap * period < s_inj_press) H.in[s_inj_idx] = 1;
    }
    s_ui_ms = millis();
  }
#endif
}

// ---------------------------------------------------------------------------
void setup() {
  for (uint8_t i = 0; i < sizeof(OUTPUTS); i++) pinMode(OUTPUTS[i], OUTPUT);
  // Plain INPUT like SuperOS: the switch board has its own pulldowns and
  // row drivers. INPUT_PULLUP floats the PA lines high = every key reads held.
  for (uint8_t i = 0; i < sizeof(INPUTS);  i++) pinMode(INPUTS[i],  INPUT);
  DDRC = 0xff;
  // PC6 is the filter-cutoff CV (R13/C3/R14 into the Q10 cutoff junction), not
  // a DAC bit; driven low it would pull the cutoff down from the panel knob.
  // Same idle state as SuperOS: PC6 hi-Z, PA4 low (filtered 303 path), and
  // CC 74 takes it over (FilterCv, Timer3 PWM).
  PathSwitch::Set606(false);
  FilterCv::Release();
#ifdef EMU_USB_DIAG
  Leds::BeginRefresh();        // diag: Timer1 is the free-running bench clock
#else
  Leds::BeginRefreshTimer1();  // Timer3 stays free for the FilterCv PWM
#endif
  // LED refresh ISR at 977 Hz: the ISR busy-waits 15 us per entry, so a faster
  // rate costs CPU the interpreter needs for real time. Row multiplex is
  // 244 Hz and the dim-PWM cycle ~61 Hz (SendISR advances the PWM phase every
  // 2 ticks). Status-line snapshots at 977 Hz are still >4x oversampled at
  // 300 BPM (24 ppqn half period 4.2 ms). BeginRefreshTimer1 sets OCR1A = 255.
#ifdef EMU_USB_DIAG
  OCR3A = 255;
#endif
  Serial1.begin(31250);                 // DIN MIDI
#ifdef SUPEROS_USB_MIDI
  // 3-arg (partial) overload: reassembled in usb_sysex_partial so messages
  // bigger than the core's 60-byte buffer (the 0x47 RAM write) work.
  usbMIDI.setHandleSystemExclusive(usb_sysex_partial);
#endif
#ifdef EMU_USB_DIAG
  Serial.begin(9600);                   // USB CDC telemetry (baud ignored)
  TCCR1A = 0; TCCR1B = (1 << CS11) | (1 << CS10);  // Timer1 free-run /64: 4 us/tick (bench clock)
#endif

#ifndef SUPEROS_COMBINED
  flash_persist_begin();   // combined: SuperOS mounts the arena; d650 uses EEPROM
#endif
  settings_load();
#ifdef D650_ROM_IN_RAM
  // User mask ROM: EEPROM -> SRAM. Priority: EEPROM upload > embedded fallback
  // > none (upload-wait mode). The MIDI upload path stays live
  // in either case.
  s_rrx.buf = s_rom;
  s_rom_valid = rom_load(s_rom);
#ifdef D650_ROM_EMBEDDED
  if (!s_rom_valid) { memcpy_P(s_rom, tb303_rom, D650_ROM_SIZE); s_rom_valid = true; }
#endif
  if (!s_rom_valid) memset(s_rom, 0, D650_ROM_SIZE);
  d650_init(&H, s_rom, &DRV);
#else
  d650_init(&H, tb303_rom, &DRV);
#endif
  patt_load_();   // restore pattern RAM (already nibble-packed in the host)
  emu_sync_init(&g_sync, &g_set, micros());
  settings_apply();
  g_last_us = micros();
}

#ifdef SUPEROS_COMBINED
// Internal-EEPROM persistence: patt_save_step() is a non-blocking byte
// sweeper. It scans from a cursor for the next byte that differs from EEPROM
// (bounded per call) and programs it only when the EEPROM engine is free, so
// the CPU never stalls: a byte program runs ~3.3 ms in hardware while the
// interpreter keeps running. The whole flash save policy (quiet gating, GC
// headroom) exists to hide multi-ms CPU halts; EEPROM has none, so the save
// site in loop drains unconditionally (sweeps spaced EE_SWEEP_HOLD_MS).
static uint16_t s_ee_cursor = 0;

static void patt_load_() {
  if (s_ee_virgin) { s_save_pending = true; return; }  // keep zeroed store, seed the backend
  d650_st_read_block(H.ext, EE_EMU_PATT, D650_EXT_BYTES);
}
#ifdef SUPEROS_FRAM
// FRAM sweeper: compare one 64-byte chunk per pass in a single bus transaction
// (~0.7 ms) and rewrite the whole chunk on any difference (no wear budget to
// conserve, no write-completion wait). The EEPROM variant below must stay
// byte-at-a-time to hide its 3.3 ms hardware byte programs.
static bool patt_save_step() {
  uint8_t tmp[64];
  bool wrote = false;
  if (s_ee_cursor < D650_EXT_BYTES) {
    const uint16_t rem = (uint16_t)(D650_EXT_BYTES - s_ee_cursor);
    const uint16_t n = rem < 64 ? rem : 64;
    d650_st_read_block(tmp, EE_EMU_PATT + s_ee_cursor, n);
    if (memcmp(tmp, &H.ext[s_ee_cursor], n) != 0) {
      d650_st_write_block(&H.ext[s_ee_cursor], EE_EMU_PATT + s_ee_cursor, n);
      g_flash_writes++;
      wrote = true;
    }
    s_ee_cursor = (uint16_t)(s_ee_cursor + n);
  }
  if (s_ee_cursor >= D650_EXT_BYTES) { s_ee_cursor = 0; s_save_pending = false; }
  return wrote;
}
#else
static bool patt_save_step() {
  if (!d650_st_ready()) return false;
  uint8_t scanned = 0;
  while (s_ee_cursor < D650_EXT_BYTES && scanned < 64) {
    const uint8_t want = H.ext[s_ee_cursor];
    if (d650_st_read(EE_EMU_PATT + s_ee_cursor) != want) {
      eeprom_write_byte(EE_EMU_PATT + s_ee_cursor, want);
      s_ee_cursor++;
      g_flash_writes++;      // telemetry: bytes here, pages in the flash build
      return true;
    }
    s_ee_cursor++; scanned++;
  }
  if (s_ee_cursor >= D650_EXT_BYTES) { s_ee_cursor = 0; s_save_pending = false; }
  return false;
}
#endif
#else
static void patt_load_() {
  for (uint8_t b = 0; b < PATT_BLK_N; b++)
    g_flash.read((uint8_t)(PATT_BLK_BASE + b), &H.ext[(uint16_t)b * PATT_BLK_LEN], PATT_BLK_LEN);
}
// One step of the deferred save: compare the cursor block against flash and
// write only if it differs, so the worst per-call stall is a single record
// program and unchanged blocks cost no flash wear. Returns true if a page
// was actually programmed (the caller spaces the next call accordingly).
static bool patt_save_step() {
  uint8_t tmp[PATT_BLK_LEN];
  const uint8_t id = (uint8_t)(PATT_BLK_BASE + s_save_cursor);
  const uint8_t *src = &H.ext[(uint16_t)s_save_cursor * PATT_BLK_LEN];
  bool wrote = false;
  if (g_flash.read(id, tmp, PATT_BLK_LEN) != PATT_BLK_LEN || memcmp(tmp, src, PATT_BLK_LEN) != 0) {
    g_flash.write(id, src, PATT_BLK_LEN);
    g_flash_writes++;
    wrote = true;
  }
  if (++s_save_cursor >= PATT_BLK_N) { s_save_cursor = 0; s_save_pending = false; }
  return wrote;
}
#endif

// External RUN line level: high while an external clock source's transport is
// running (or forced by the SysEx 0x49 test override).
static uint8_t run_line_level() {
  if (s_run_force != 2) return s_run_force;
  return (g_sync.source != EMU_CLK_INTERNAL && g_sync.run) ? 1 : 0;
}

void loop() {
  const uint32_t now = micros();

  // stall telemetry: gap since the previous pass entered
  static uint32_t s_prev_entry_us = 0;
  static uint8_t  s_skip_gap = 0;   // set when the previous pass answered 0x40
  if (s_prev_entry_us && !s_skip_gap) {
    const uint32_t gap = now - s_prev_entry_us;
    if (gap > g_max_gap_us) g_max_gap_us = gap;
  }
  s_skip_gap = 0;
  s_prev_entry_us = now;

#ifdef EMU_USB_DIAG
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if      (ch == 'L') { dg_led_off = !dg_led_off; if (dg_led_off) Leds::PauseRefresh(); else Leds::ResumeRefresh(); Serial.print(F("# led_isr=")); Serial.println(!dg_led_off); }
    else if (ch == 'D') { dg_dac_off = !dg_dac_off; Serial.print(F("# dac=")); Serial.println(!dg_dac_off); }
    else if (ch == 'E') { dg_emu_off = !dg_emu_off; Serial.print(F("# emu=")); Serial.println(!dg_emu_off); }
    else if (ch == 'W' || ch == 'X' || ch == 'Z') {
      extern bool dg_watch; extern uint8_t dg_watch_mode;
      dg_watch_mode = (ch == 'Z') ? 2 : (ch == 'X') ? 1 : 0;
      dg_watch = !dg_watch;
      if (dg_watch) Leds::PauseRefresh(); else if (!dg_led_off) Leds::ResumeRefresh();
      Serial.print(F("# watch=")); Serial.print(dg_watch);
      Serial.print(F(" mode=")); Serial.println(dg_watch_mode);
    }
    else if (ch == 'R') {
      // Row-select candidate probe: hold PH2 low (matrix enabled), drive one
      // candidate output pin LOW at a time (others high), sample PA/PB.
      // Candidates: unused "memory" pins and mode-LED pins on the CPU board.
      Leds::PauseRefresh();
      struct { volatile uint8_t *port; uint8_t bit; const char *name; } cand[] = {
        { &PORTD, 0, "PD0(PE2)" }, { &PORTD, 1, "PD1(PE3)" },
        { &PORTD, 4, "PD4(ledT)" }, { &PORTD, 5, "PD5(ledA#)" },
        { &PORTD, 6, "PD6(ledP)" }, { &PORTD, 7, "PD7(ledF)" },
        { &PORTC, 6, "PC6(PF2)" }, { &PORTC, 7, "PC7(PF3)" },
        { &PORTE, 6, "PE6(acc)" }, { &PORTE, 7, "PE7(PE1)" },
      };
      uint8_t save_d = PORTD, save_c = PORTC, save_e = PORTE;
      for (int8_t k = -1; k < 10; k++) {
        // all candidates high, then one low
        PORTD |= 0xF3; PORTC |= 0xC0; PORTE |= 0xC0;
        if (k >= 0) *cand[k].port &= (uint8_t)~(1 << cand[k].bit);
        PORTF = 0x0B;                      // PH2 low, PH0/1/3 high, PG low
        delayMicroseconds(30);
        uint16_t hi[8] = {0};
        for (uint16_t n = 0; n < 200; n++) {
          uint8_t v = PINB;
          for (uint8_t b = 0; b < 8; b++) if (v & (1 << b)) hi[b]++;
          delayMicroseconds(100);
        }
        Serial.print(F("# cand "));
        Serial.print(k < 0 ? "none-low" : cand[k].name);
        Serial.print(F(" PA:"));
        for (uint8_t b = 0; b < 4; b++) { Serial.print(hi[b]); Serial.print(b < 3 ? ',' : ' '); }
        Serial.print(F("PB:"));
        for (uint8_t b = 4; b < 8; b++) { Serial.print(hi[b]); Serial.print(b < 7 ? ',' : ' '); }
        Serial.println();
      }
      PORTD = save_d; PORTC = save_c; PORTE = save_e; PORTF = 0x0F;
      if (!dg_led_off) Leds::ResumeRefresh();
      Serial.println(F("# cand done"));
    }
    else if (ch == 'M') {
      // Matrix truth table: for each select config, sample the raw PA/PB pins
      // (AVR PINB: low nibble = PA0-3, high nibble = PB0-3) 1000x and report
      // per-line high counts. PORTF low nibble = PH selects, high = PG (low).
      Leds::PauseRefresh();
      for (int cfg = 0; cfg < 5; cfg++) {
        PORTF = (cfg == 0) ? 0x0F : (0x0F & ~(1 << (cfg - 1)));
        delayMicroseconds(SWITCH_DELAY);
        uint16_t hi[8] = {0};
        for (uint16_t n = 0; n < 1000; n++) {
          uint8_t v = PINB;
          for (uint8_t b = 0; b < 8; b++) if (v & (1 << b)) hi[b]++;
          delayMicroseconds(37);   // ~37 ms window: spans tempo-clock cycles
        }
        Serial.print(cfg == 0 ? F("# allhigh ") : F("# row"));
        if (cfg) { Serial.print(cfg - 1); Serial.print(' '); }
        Serial.print(F("PA:"));
        for (uint8_t b = 0; b < 4; b++) { Serial.print(hi[b]); Serial.print(b < 3 ? ',' : ' '); }
        Serial.print(F("PB:"));
        for (uint8_t b = 4; b < 8; b++) { Serial.print(hi[b]); Serial.print(b < 7 ? ',' : ' '); }
        Serial.println();
      }
      PORTF = 0x0F;
      if (!dg_led_off) Leds::ResumeRefresh();
    }
  }
#endif

#ifdef EMU_USB_DIAG
  if (dg_watch) { dg_watch_scan(); return; }   // mapping mode: raw scans only
#endif

  // 1) I/O: MIDI in, DIN sync; panel matrix + LED frame gated on the LED-refresh
  // tick counter (every 2 ISR ticks ~= 2 ms), NOT wall-clock micros. The scan
  // blanks the matrix; a wall-clock cadence is asynchronous to the multiplex
  // frame, so the blanking beats against it (a light tempo-independent flicker).
  // Tying the scan to the frame counter lands it at a fixed cycle phase, so the
  // blanking is uniform. 2 ticks keeps the ROM's ~555 Hz-matched sample rate.
  midi_in_poll();
#ifdef SUPEROS_USB_MIDI
  usb_midi_poll();
#endif
#ifdef D650_ROM_IN_RAM
  // Stall recovery: a ROM transfer that started but stopped mid-stream (cable
  // pulled) would freeze the interpreter forever. After ~2 s of silence reset
  // the receiver and restore s_rom from the EEPROM copy (if any).
  if (s_rom_busy && (uint32_t)(millis() - s_rrx.last_ms) > 2000) {
    s_rrx.reset();
    if (s_rom_valid) rom_load(s_rom);
    s_rom_busy = false;
  }
#endif
  clock_in_poll();
  static uint8_t s_last_scan_tick = 0;
  bool frame = false;
  const uint8_t now_tick = Leds::isr_tick;
  if ((uint8_t)(now_tick - s_last_scan_tick) >= 2) { s_last_scan_tick = now_tick; refresh_inputs(); frame = true; }

  // 2) clock router: CLOCK tempo line. (emu_sync also schedules a wall-clock
  // int_pending flag; the AVR loop does not consume it: /INT is delivered in
  // the emulated-cycle domain inside the batch below.)
  emu_sync_service(&g_sync, now);
  H.in[D650_IN_CLOCK] = g_sync.clk_level;

  // External transport -> RUN line level, applied between input frames too so
  // a Start/Stop reaches the 555 Hz sampler without frame latency.
  const uint32_t ms_now = millis();

  // MIDI transport liveness (MIDI source only; DIN run is a sampled level and
  // self-corrects). A Start whose master then vanishes without a Stop (cable
  // pulled, DAW closed) would hold the RUN line forced high forever with no
  // CLOCK pulses: sequencer frozen and the panel button locked out. Treat
  // 500 ms without a clock edge (12 clocks even at 30 BPM) as a Stop.
  if (midi_src()) {
    static uint32_t s_live_ms = 0, s_edge_mark = 0;
    static uint8_t  s_live_run_prev = 0;
    if (g_sync.run) {
      if (!s_live_run_prev || g_sync.clk_edges != s_edge_mark) s_live_ms = ms_now;
      if ((ms_now - s_live_ms) > 500) {
        emu_sync_transport(&g_sync, 0);
        emu_notes_out_all_off(&g_out);
      }
    }
    s_edge_mark = g_sync.clk_edges;
    s_live_run_prev = (uint8_t)g_sync.run;
  }

  if (!g_menu && run_line_level()) H.in[D650_IN_RUN] = 1;
  clock_out_service();                   // leader Start/Stop/0xF8 -> DIN (+USB)

  // 3) real-time cycle budget (skip while menu freezes the 303).
  //
  // Batch policy: keep every pass short and drop deep backlog instead of
  // catching up. A long catch-up batch blocks input frames and LED publishing
  // and re-creates its own backlog. Catching up buys nothing musically: the
  // sequencer follows the CLOCK edges (tempo knob / MIDI clock), not the
  // emulated cycle count. So: run at most EMU_MAX_BATCH cycles per pass (I/O
  // cadence stays ~2 ms), carry at most EMU_MAX_BACKLOG, drop the rest
  // (g_caps counts drop events; nonzero means an overload/stall happened).
  const uint32_t EMU_MAX_BATCH   = 384;    // ~3.4 ms emulated per pass
  const uint32_t EMU_MAX_BACKLOG = 1024;   // ~9 ms; beyond this, drop
  uint32_t dt = now - g_last_us; g_last_us = now;
  if (dt > 50000) dt = 50000;
  g_budget_q16 += dt * CYC_PER_US_Q16;
  uint32_t owed = g_budget_q16 >> 16;
  if (owed > EMU_MAX_BACKLOG) {
    g_caps++;
    g_budget_q16 -= (owed - EMU_MAX_BACKLOG) << 16;
    owed = EMU_MAX_BACKLOG;
  }
  if (owed > EMU_MAX_BATCH) owed = EMU_MAX_BATCH;
  g_budget_q16 -= owed << 16;              // consume what this pass will run

  if (!g_menu
#ifdef D650_ROM_IN_RAM
      // No mask ROM yet (upload-wait) or a live upload in progress: freeze the
      // interpreter so it never executes a zeroed/half-written ROM. The panel,
      // config menu (boot SuperOS escape) and MIDI upload keep running.
      && s_rom_valid && !s_rom_busy
#endif
#ifdef EMU_USB_DIAG
      && !dg_emu_off
#endif
     ) {
    uint32_t spent = 0;
    const uint32_t emu_t0 = micros();
#ifdef EMU_USB_DIAG
    extern uint32_t dg_emu_us, dg_steps, dg_loops;
    uint32_t t0 = micros(); dg_loops++;
#endif
    // Batched execution, chunked at the next /INT edge: the countdown bounds
    // each chunk so the ~555 Hz pulse lands on its exact emulated cycle (the
    // rising edge latches int_f immediately; pulsing high+low between chunks
    // suffices). Multiple edges per pass are delivered when owed spans them.
    while (spent < owed) {
      if (s_int_due_q8 <= 0) {
        d650_clock(&H, 1); d650_clock(&H, 0);
        g_int_edges_cyc++;
        s_int_due_q8 += (int32_t)INT_PERIOD_CYC_Q8;
      }
      uint32_t chunk = owed - spent;
      const uint32_t due = (uint32_t)(s_int_due_q8 + 255) >> 8;  // cycles to the edge
      if (chunk > due) chunk = due;
      const uint32_t ran = d650_run(&H, chunk);
      spent += ran;
      s_int_due_q8 -= (int32_t)(ran << 8);
    }
    cv_flush();                            // a real slide-off never waits past the batch
    // The final d650_run overshoots `owed` by up to one instruction (<= 3
    // cycles). Charge the overshoot to the budget so the long-term rate stays
    // at 113.636 kHz.
    if (spent > owed) {
      const uint32_t oq = (spent - owed) << 16;
      g_budget_q16 = (g_budget_q16 > oq) ? (g_budget_q16 - oq) : 0;
    }
    g_emu_us_acc += micros() - emu_t0;
#ifdef EMU_USB_DIAG
    dg_steps += spent;   // machine cycles, not instructions
    dg_emu_us += micros() - t0;
#endif
    // Live MIDI play overrides CV while the sequencer transport is stopped.
    // The gate must also be written low once when the live note ends
    // (resolve() returns 0 then), or no later note retriggers the envelope.
    static uint8_t s_live_gate = 0;
    // Stopped = the RUN line the emulated CPU sees is low (g_sync.run is
    // pinned to 1 on the internal clock source, so it cannot be used here).
    if (!H.in[D650_IN_RUN]) {
      uint8_t p,g,a,sl;
      if (emu_live_resolve(&g_live, &p,&g,&a,&sl)) {
        DAC::SetPitch(p); DAC::SetGate(g); DAC::SetAccent(a); DAC::SetSlide(sl); DAC::Send();
        s_live_gate = 1;
      } else if (s_live_gate) {
        DAC::SetGate(0); DAC::SetSlide(0); DAC::Send();
        s_live_gate = 0;
      }
    } else if (s_live_gate) {
      // transport took over mid-note: drop the live voice, the sequencer drives the DAC
      g_live.active = 0;
      s_live_gate = 0;
    }
  }

  // 4) publish LEDs once per input frame (menu draws its own frame directly);
  // persist pattern RAM when changed and quiet
  if (frame) {
    if (g_menu) {                    // menu draws via Set/Swap into back[]:
      Leds::Swap();                  // invalidate the direct-publish cache
      g_led_pub[0] = g_led_pub[1] = g_led_pub[2] = 0xff;
    }
#ifdef D650_ROM_IN_RAM
    else if (!s_rom_valid || s_rom_busy) romwait_display();  // blink lo/hi C
#endif
    else leds_publish();
  }

  // Deferred incremental pattern persistence: note RAM writes (restarting the
  // quiet timer and the scan cursor), then flush per the save policy (see the
  // comment at the s_save_* statics): stalls only when they are invisible.
  if (d650_dirty(&H)) {
    d650_clear_dirty(&H);
    s_save_pending = true;
    s_save_cursor  = 0;
#ifdef SUPEROS_COMBINED
    s_ee_cursor    = 0;
#endif
    s_ram_quiet_ms = ms_now;
  }
#ifdef SUPEROS_COMBINED
  // EEPROM byte programs run in hardware without halting the CPU, so none of
  // the flash build's idle/quiet gating (which exists to hide SPM stalls)
  // applies: drain the store continuously. The only throttle is a hold
  // between completed sweeps, bounding a byte that churns mid-play to one
  // rewrite per EE_SWEEP_HOLD_MS (EEPROM wear). Draining continuously also
  // keeps the blocking flush at a firmware switch short.
  if (s_save_pending && (int32_t)(ms_now - s_flush_hold_ms) >= 0) {
    patt_save_step();
    if (!s_save_pending) s_flush_hold_ms = ms_now + EE_SWEEP_HOLD_MS;
  }
#else
  const bool editing    = g_inputs[FUNCTION_KEY].held() || g_inputs[WRITE_MODE].held();
  const bool seq_active = (uint32_t)(ms_now - s_gate_edge_ms) < SAVE_ACT_MS;
  const bool ui_active  = (uint32_t)(ms_now - s_ui_ms)        < SAVE_ACT_MS;
  // A stall is invisible in the menu (303 frozen, RAM cannot change) or when
  // nothing has played, no live MIDI note sounds, and no hands are on the panel.
  const bool idle = g_menu || (!editing && !ui_active && !seq_active
                               && H.gate == 0 && !g_live.active);
  if ((int32_t)(ms_now - s_flush_hold_ms) >= 0) {
    if (s_save_pending) {
      if (idle && (g_menu || ms_now - s_ram_quiet_ms >= SAVE_QUIET_MS)) {
        if (patt_save_step()) s_flush_hold_ms = ms_now + SAVE_SPACING_MS;
      } else if (!g_menu && !editing && seq_active
                 && ms_now - s_ram_quiet_ms >= SAVE_TRICKLE_MS
                 && H.gate == 0 && (uint32_t)(ms_now - s_gate_fall_ms) < 40
                 && g_flash.free_pages() >= 2) {
        // Mid-play safety net for long unsaved sessions: one block right
        // after a gate fall (farthest from the next note), never into a GC.
        if (patt_save_step()) s_flush_hold_ms = ms_now + SAVE_TRICKLE_GAP_MS;
      }
    }
    else if (idle && !s_gc_dead && g_flash.free_pages() < SAVE_GC_HEADROOM) {
      // Pay the long GC stall now, while nobody is listening or editing, so
      // it can never land inside a save while the sequencer runs.
      if (!g_flash.maintain(SAVE_GC_HEADROOM)) s_gc_dead = true;
      s_flush_hold_ms = ms_now + 5000;
    }
  }
#endif

  // 1 Hz perf counters (always on; surfaced via SysEx status in production)
  g_pass_cnt++;
  if (ms_now - g_stat_ms >= 1000) {
    g_stat_ms = ms_now;
    g_cyc_per_s = H.cpu.cyc - g_cyc_mark;
    g_cyc_mark  = H.cpu.cyc;
    g_pass_per_s   = (g_pass_cnt > 16383) ? 16383 : (uint16_t)g_pass_cnt;
    g_emu_ms_per_s = (uint16_t)(g_emu_us_acc / 1000);
    g_pass_cnt = 0; g_emu_us_acc = 0;
    for (uint8_t i = 0; i < 4; i++) { g_sec_ms_per_s[i] = (uint16_t)(g_sec_us[i] / 1000); g_sec_us[i] = 0; }
  }

  // stall telemetry: how long this pass took. A pass that answered 0x40 is not
  // recorded, so the probe's own reply never becomes the first sample of the
  // new window (a genuine stall in that same pass is not recorded either).
  const uint32_t pass_us = micros() - now;
  if (g_probe_pass) { g_probe_pass = 0; s_skip_gap = 1; }
  else if (pass_us > g_max_pass_us) g_max_pass_us = pass_us;

#ifdef EMU_USB_DIAG
  // 1 Hz telemetry over USB serial. Expected on healthy hardware:
  //   cyc/s ~= 113636 (real-time pacing), int/s ~= 555 (ISR sampler),
  //   clk/s = bpm*24/60 rising edges (48 @ 120 BPM internal).
  static uint32_t dg_ms, dg_int, dg_clk, dg_cyc;
  uint32_t ms = millis();
  if (ms - dg_ms >= 1000) {
    dg_ms = ms;
    uint32_t ints = g_int_edges_cyc - dg_int;   dg_int = g_int_edges_cyc;   // DELIVERED edges
    uint32_t clks = g_sync.clk_edges - dg_clk;  dg_clk = g_sync.clk_edges;
    uint32_t cycs = H.cpu.cyc - dg_cyc;         dg_cyc = H.cpu.cyc;
    Serial.print(F("up=")); Serial.print(ms / 1000);
    Serial.print(F("s cyc/s=")); Serial.print(cycs);
    Serial.print(F(" int/s=")); Serial.print(ints);
    Serial.print(F(" clk/s=")); Serial.print(clks);
    Serial.print(F(" pc=0x")); Serial.print(H.cpu.pc, HEX);
    Serial.print(F(" gate=")); Serial.print(H.gate);
    Serial.print(F(" pitch=")); Serial.print(H.pitch);
    Serial.print(F(" acc=")); Serial.print(H.accent);
    Serial.print(F(" slide=")); Serial.print(H.slide);
    Serial.print(F(" gate_edges=")); Serial.print(g_gate_edges);
    Serial.print(F(" cv=")); Serial.print(dg_cv_commits);
    Serial.print(F(" dirty=")); Serial.print(s_save_pending);
    Serial.print(F(" menu=")); Serial.print(g_menu);
    Serial.print(F(" emu_us=")); Serial.print(dg_emu_us);
    Serial.print(F(" steps=")); Serial.print(dg_steps);
    Serial.print(F(" loops=")); Serial.print(dg_loops);
    Serial.print(F(" caps=")); Serial.print(g_caps);   // passes that hit the backlog cap (cumulative)
    dg_emu_us = dg_steps = dg_loops = 0;
    // pure interpreter cost, interrupts off: AVR cycles per emulated machine
    // cycle (real-time budget is 141; runs the machine ~1.1 ms ahead, diag only)
    if (!g_menu) {
      cli();
      uint16_t t0 = TCNT1;
      uint32_t bc = d650_run(&H, 128);
      uint16_t t1 = TCNT1;
      sei();
      Serial.print(F(" bench_avrcyc_per_mcyc="));
      Serial.print((uint32_t)((uint16_t)(t1 - t0)) * 64u / bc);
    }
    Serial.print(F(" keys="));
    for (uint8_t i = 0; i < D650_IN_COUNT; i++)
      if (H.in[i]) { Serial.print(i); Serial.print(','); }
    Serial.println();
  }
#endif
}
