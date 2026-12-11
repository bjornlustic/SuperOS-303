// emu_avr.cpp - board integration: runs the emulated TB-303 on the SuperOS
// v1.5 board with MIDI (notes + clock), DIN sync, and a SuperOS-style config menu.
//
// Clock model: /INT is a fixed ~555 Hz sampler; the tempo/sync clock is
// edge-detected on the CLOCK status input (PA3). So the selected source
// (internal / MIDI clock / DIN sync) drives H.in[CLOCK]; /INT is pulsed at
// ~555 Hz regardless, scheduled in the emulated-cycle domain (one edge per
// 204.5 machine cycles, see the batch loop). See emu_sync.*.

// Combined build: main.cpp owns g_flash; entry points are renamed and
// dispatched from combined.cpp; d650 persistence (uPD444 store + settings)
// lives in the FRAM address space (combined.h).
// The loop glue (input scan, LED publish, /INT scheduling) shares the
// real-time budget with the interpreter; keep it at -O3 under the global -Os.
#pragma GCC optimize("O3")

#include "src/pins.h"
#include "src/drivers.h"
#include "src/sequence.h"        // MAX_STEPS/NUM_SLOTS/... used by flash_persist.h
#include "src/flash_persist.h"
#include "src/combined.h"
#define setup emu_setup
#define loop  emu_loop

extern "C" {
#include "emu/ucom4.h"
#include "emu/d650_host.h"
#include "emu/emu_settings.h"
#include "emu/emu_sync.h"
#include "emu/emu_notes.h"
}

// User-uploadable mask ROM (rom_store.h).
#include "rom_store.h"

static const uint8_t FB_EMU_SETTINGS = 120;   // block id (distinct from SuperOS)


// ---------------------------------------------------------------------------
static d650_host &H = *(d650_host *)g_fw_arena;   // overlays SuperOS's Engine

// The mask ROM runs from a 2 KB SRAM copy in the arena TAIL, just past the d650
// machine (combined.cpp sizes g_fw_arena to hold d650_host + this). Loaded from
// the store at boot; users upload their own dump over USB-C or DIN MIDI
// (rom_store.h). If no valid ROM is stored the emulator sits in upload-wait mode.
static uint8_t *const s_rom = g_fw_arena + sizeof(d650_host);
static bool           s_rom_valid = false;   // stored copy present + clean
static bool           s_rom_busy  = false;   // transfer in progress: interpreter frozen
static RomRx          s_rrx;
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
// batch loop at the exact cycle, independent of host pass rate.
static const uint32_t INT_PERIOD_CYC_Q8 =
    (uint32_t)((uint64_t)EMU_INT_PERIOD_US * CYC_PER_US_Q16 / 256u);  // 204.5 cyc in Q8
static int32_t  s_int_due_q8 = 0;      // countdown (Q8 cycles) to the next /INT edge
static uint32_t g_int_edges_cyc = 0;   // /INT edges actually delivered to the CPU

// Always-on perf counters (1 Hz tick in loop), reported in the SysEx status
// reply: real time is cyc/s ~= 113636 with caps staying 0.
static uint16_t g_caps = 0;                       // backlog-drop events since boot
static uint32_t g_cyc_mark = 0, g_cyc_per_s = 0;
static uint32_t g_stat_ms = 0;
// Stall telemetry: max gap between loop() entries and max single-pass duration
// since the last 0x40 status request (reset on each reply).
static uint32_t g_max_gap_us = 0, g_max_pass_us = 0;
// Set by build_status_reply so the pass that ANSWERS the 0x40 probe does not
// become the first sample of the window it just opened.
static volatile uint8_t g_probe_pass = 0;
// Loop-shape counters (1 Hz): passes/s and wall time inside the emulation
// batch per second.
static uint32_t g_pass_cnt = 0, g_emu_us_acc = 0;
static uint16_t g_pass_per_s = 0, g_emu_ms_per_s = 0;
// Section-profile fields in the 0x41 reply (bytes 30-39). Not sampled; the
// reply bytes are kept for layout stability and read 0.
static uint32_t g_sec_us[4];
static uint16_t g_sec_ms_per_s[4];
static uint16_t g_scan_ms_per_s = 0;
static uint16_t g_flash_writes = 0;               // pattern-block programs since boot
static uint16_t g_gate_edges = 0;                 // sequencer gate rising edges
static uint8_t  g_gate_prev  = 0;

// Pattern persistence: the full 3x uPD444 store is D650_EXT_BYTES (1536) packed
// bytes, addressed over SysEx as 192-byte blocks.
// The EEPROM image map in src/combined.h is checked here, where the real
// sizes are visible.
static_assert(EE_EMU_SETTINGS + EMU_SETTINGS_LEN <= EE_EMU_PATT,
              "d650 settings overlap the uPD444 pattern store");
static_assert(EE_EMU_PATT + D650_EXT_BYTES <= EE_ROM_DATA,
              "uPD444 pattern store overlaps the uploaded mask ROM");
static_assert(EE_ROM_DATA + D650_ROM_SIZE <= EE_SIZE,
              "uploaded mask ROM runs off the end of the map");

static const uint8_t PATT_BLK_BASE = 100, PATT_BLK_LEN = 192;
// 0x47 bounds blk by PATT_BLK_N; this is the check that PATT_BLK_N * the block
// length cannot address past the store it is writing into.
static const uint8_t PATT_BLK_N = D650_EXT_BYTES / PATT_BLK_LEN;   // 8
static_assert(PATT_BLK_N * (uint16_t)PATT_BLK_LEN <= D650_EXT_BYTES,
              "pattern block writes run past the uPD444 store");

// Deferred incremental pattern save (see loop).
static bool     s_save_pending = false;
static uint8_t  s_save_cursor  = 0;
static uint32_t s_ram_quiet_ms = 0;
static uint32_t s_ui_ms        = 0;    // last panel key/dial edge
static uint32_t s_gate_edge_ms = 0;    // last sequencer gate rising edge
static uint32_t s_gate_fall_ms = 0;    // last sequencer gate falling edge
static uint32_t s_flush_hold_ms = 0;   // no store write before this time
static const uint16_t SAVE_QUIET_MS       = 1500;  // RAM quiet before any save
static const uint16_t SAVE_ACT_MS         = 1000;  // recent gate/key edge = active
// The store drains continuously (see the save site in loop). Only completed
// sweeps are held apart, so a byte that churns mid-play is rewritten at most
// once per hold.
static const uint16_t EE_SWEEP_HOLD_MS    = 5000;
static const uint32_t SAVE_TRICKLE_MS     = 10000; // mid-play safety flush after
static const uint8_t  SAVE_GC_HEADROOM    = 12;    // idle GC below this many free pages

// External transport -> RUN line as a LEVEL, like the real 303's DIN-sync RUN
// wire (it feeds the same PA0 input as the RUN/STOP button and stays high
// while the master runs; the 303 stops sequencing when it falls).
// The panel button still passes through whenever the external line is low.
// s_run_force: SysEx 0x49 test override (0/1 = force level, 2 = auto).
static uint8_t s_run_force = 2;

// SysEx key injection (test-only): 0x4B <idx> <0|1> holds/releases an input,
// 0x4C <idx> <count> <press_ms> <gap_ms> runs a tap train. Applied by OR-ing
// into H.in after the panel scan, so injected keys see the same 2 ms frame
// quantization as physical keys.
static uint8_t  s_inj_mask[(D650_IN_COUNT + 7) / 8];
static uint8_t  s_inj_any = 0;   // any hold bit set (skips the mask loop when idle)
static uint8_t  s_inj_idx = 0xFF, s_inj_count = 0, s_inj_press = 0, s_inj_gap = 0;
static uint32_t s_inj_t0 = 0;

static void patt_load_();
static bool patt_save_step();
static uint8_t run_line_level();

// ---------------------------------------------------------------------------
// MIDI OUT (DIN, USART1 @ 31250; mirrored to USB, same dual-output scheme as
// SuperOS midi.cpp).
// ---------------------------------------------------------------------------
static inline void midi_tx(uint8_t b) { din.write(b); }
static uint8_t midi_out_ch() { return g_set.midi_channel ? (uint8_t)(g_set.midi_channel - 1) : 0; }
static inline bool midi_src() { return emu_clk_base(g_set.clock_source) == EMU_CLK_MIDI; }
// Realtime byte to both MIDI outputs (SuperOS midi.cpp out_clock/out_start/...).
static void rt_out(uint8_t b) {
  if (!g_set.midi_out) return;
  midi_tx(b);
  if (usb_sof_alive()) usb.sendRealTime(b);
}
static void send_note_on (void *, uint8_t n, uint8_t v){
  midi_tx(0x90|midi_out_ch()); midi_tx(n); midi_tx(v);
  if (usb_sof_alive()) {
    usb.sendNoteOn(n, v, (uint8_t)(midi_out_ch() + 1));
    usb.send_now();
  }
}
static void send_note_off(void *, uint8_t n){
  midi_tx(0x80|midi_out_ch()); midi_tx(n); midi_tx(0);
  if (usb_sof_alive()) {
    usb.sendNoteOff(n, 0, (uint8_t)(midi_out_ch() + 1));
    usb.send_now();
  }
}

// ---------------------------------------------------------------------------
// CV hook: emulated ports -> SuperOS DAC + MIDI-note-out translation.
// ---------------------------------------------------------------------------

// Tie re-latch coalescing. On a tied step PI1 (STROBE) stays high apart from a
// one-cycle low pulse per step. STROBE also switches the voice board's slide
// S/H (IC12 + C35 0.22u, ~22 ms); emulated, that pulse (a few us, plus Send's
// latch spike) would disturb C35 and dip the pitch of held notes each step.
// A falling PI1 with gate held and nothing else changed is parked here; if the
// next commit raises PI1 again with identical pitch/gate/accent the pair is
// dropped (STROBE stays high, as SuperOS does on ties). Any other next commit,
// or the end of the batch, flushes it. Only a fall after PI1 was held high
// (> 64 cycles) is parked: a note-start strobe (high 4 cycles, then low) must
// not be stretched to the batch end.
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
  // No pitch shim: the DAC codes are the factory standard (Service Notes CV
  // adjustment: low C key = 1.000 V = code 23). SuperOS uses the same codes.
  if (slide && DAC::last_slide_ != 1) s_pi1_rise_cyc = H.cpu.cyc;
  DAC::SetPitch(pitch); DAC::SetGate(gate); DAC::SetAccent(accent); DAC::SetSlide(slide);
  DAC::Send();
  if (gate && !g_gate_prev) { g_gate_edges++; s_gate_edge_ms = millis(); }
  else if (!gate && g_gate_prev) s_gate_fall_ms = millis();
  g_gate_prev = gate;
  // Sequencer notes -> MIDI OUT whenever the 303 produces gates. Not gated on
  // g_sync.run: with an external source selected but its transport stopped,
  // the 303 can play from the panel RUN/STOP on the fallback internal clock,
  // and those notes must go out too.
  if (g_set.midi_out)
    emu_notes_out_update(&g_out, pitch, gate, accent, slide);
}
// Persistent LED image. The emulated 303 writes LEDs event-driven (a row at a
// time), but Leds::Swap() clears the front buffer every frame, so publishing
// raw events would show mostly-dark frames. Latch state here and republish
// the whole image once per frame.
//
// Mode LEDs (16..19) get a duty-cycle filter: they share PORTC with the
// uPD444 data bus, so pattern-RAM traffic sprays data nibbles into the latch.
// Integrate ON time in EMULATED machine cycles and threshold per frame, which
// is what the physical LED + eye do on the real board.
//
// Threshold is 1/16 of the frame, NOT majority: pattern clear (CLEAR +
// pattern key held) shows as all four LEDs glowing dimly (~10-21% duty),
// data-transient noise on OFF LEDs stays near 2%, and parked-ON LEDs stay
// above 73%, so 1/16 (6.25%) separates all three cases.
// Instantaneous LED image: [0] = LEDs 0-7, [1] = 8-15, [2] bits 0-3 =
// mode LEDs 16-19 (same layout as Leds::back[]).
static uint8_t  g_led_img[3];
static const uint8_t BIT8[8] = {1, 2, 4, 8, 16, 32, 64, 128};
static uint8_t  g_led_pub[3] = {0xff, 0xff, 0xff};  // last published back[] image
static uint16_t g_mode_on[4];                 // ON cycles this frame, per mode LED
static uint32_t g_mode_acc_cyc, g_mode_frame_cyc;
static uint8_t  g_mode_bits = 0;              // current instantaneous mode-LED state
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
  // back[] layout). Skip when the image is unchanged; only the menu path uses
  // Set/Swap.
  const uint8_t b0 = g_led_img[0];
  const uint8_t b1 = g_led_img[1];
  const uint8_t b2 = (uint8_t)(g_led_img[2] & 0x0f);
  if (b0 != g_led_pub[0] || b1 != g_led_pub[1] || b2 != g_led_pub[2]) {
    g_led_pub[0] = b0; g_led_pub[1] = b1; g_led_pub[2] = b2;
    const uint32_t m = irq_save();
    Leds::back[0] = b0; Leds::back[1] = b1; Leds::back[2] = b2;
    irq_restore(m);
  }
}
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

static const d650_drivers DRV = { hook_cv, hook_led, nullptr };

// ---------------------------------------------------------------------------
// MIDI IN parser (DIN). Realtime clock/transport + Note On/Off (live play + thru).
// ---------------------------------------------------------------------------
// CC 74 = filter cutoff CV, same mapping as SuperOS (midi.cpp): 0 hands the
// cutoff back to the panel knob, 1-127 is the PWM duty (TOP 127).
static void emu_filter_cc(uint8_t v) {
  if (v == 0) FilterCv::Release();
  else        FilterCv::Engage(v);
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
static void din_send_status();   // defined below; answers the editor's 0x40 probe over DIN
static void enter_bootloader();  // defined below; 0x4A also works over DIN
// Feed one raw MIDI byte to the mask-ROM receiver (rom_store.h). Shared by the
// DIN parser and the USB SysEx path so a ROM dump uploads over either transport.
// Decodes straight into the live s_rom, so a confirmed block start freezes the
// interpreter (emu_loop honours s_rom_busy); a failed/aborted transfer restores
// s_rom from the stored copy. DONE persists and reboots into a clean D650C run.
static void rom_rx_feed(uint8_t b) {
  switch (s_rrx.feed(b, millis())) {
    case ROMRX_STARTED: s_rom_busy = true; break;
    case ROMRX_DONE:
      while (s_save_pending) patt_save_step();   // commit pending pattern edits
      // Blocking store writes: pump the blink so the indicator keeps moving.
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
  while (din.available()) {
    uint8_t b = (uint8_t)din.read();
    // Mask-ROM upload over DIN. Fed the raw byte before the channel parser (its
    // SysEx data bytes are otherwise discarded here).
    rom_rx_feed(b);
    // Minimal DIN matcher for the web editor's no-payload queries, so the unit
    // is recognizable over DIN while it sits in D650C mode: F0 7D 36 F7 -> 0x37
    // ROM status (0 none / 1 stored / 2 embedded); F0 7D 40 F7 -> the 0x41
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
            // Bootloader entry over DIN (updating without the power-on combo).
            enter_bootloader();                    // does not return
          } else if (s_sxcmd == 0x4D) {
            // Firmware switch to SuperOS over DIN (web editor's Switch button).
            while (s_save_pending) patt_save_step();
            combined_switch_firmware(FW_SUPEROS);  // does not return
          }
        }
        s_sxq = 0;      // any byte after the command ends this short-query walk
      }
    }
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
// the knob, like the real 303), and in DIN mode it carries the sync-in clock.
// The 4 ms matrix frame is too coarse for 24 ppqn edge detection, so the lines
// are sampled from the LED refresh ISR's snapshot.
// MIDI mode does not use PA3 (the clock arrives as 0xF8 pulses).
// ---------------------------------------------------------------------------
static uint8_t s_sync_prev = 0, s_run_prev = 0;
static void clock_in_poll() {
  const uint8_t src = emu_clk_base(g_set.clock_source);
  // The LED refresh ISR samples the status lines during its own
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
  // panel RUN/STOP button drives the 303's own play latch through the matrix).
  if (src == EMU_CLK_DIN && r != s_run_prev) {
    emu_sync_transport(&g_sync, r);
    if (!r) emu_notes_out_all_off(&g_out);
  }
  s_run_prev = r;
}

// ---------------------------------------------------------------------------
// Settings persistence (d650 area of the store, combined.h)
// ---------------------------------------------------------------------------
// Fresh store (magic missing) at boot: patt_load_ must NOT read the erased
// 0xFF area into the store; it keeps the zeroed SRAM store and lets the idle
// sweeper seed the d650 area with it in the background.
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
// The 303 has no play latch of its own: RUN is a level on PA0 (the panel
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
// USB MIDI: RX mirror of the DIN handling, plus a small SysEx status/config
// protocol. Framing is SuperOS's (F0 7D <cmd> ... F7); commands live at 0x40+
// so they never collide with the web editor's 0x10-0x2F range:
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
// Blocks are 8 x 192 bytes of the packed uPD444 store (H.ext, 2 nibbles/byte
// = the full 3072-nibble pattern memory), 7-bit packed for SysEx (192 raw ->
// 220 wire bytes). The host reads/writes native 303 pattern memory directly,
// with no format translation in firmware.
// ---------------------------------------------------------------------------
// Build the 48-byte 0x41 status reply (F0/F7 added by the transport). Shared by
// the USB sender and the DIN sender so the web editor's connection probe
// (0x40) is answered over either transport.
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
  // live H.in bitmap (40 inputs, 7 per byte): the CPU's current input lines,
  // incl. the physical mode dial
  for (uint8_t i = 0; i < 6; i++) r[40 + i] = 0;
  for (uint8_t i = 0; i < D650_IN_COUNT; i++)
    if (H.in[i]) r[40 + i / 7] |= (uint8_t)(1 << (i % 7));
  // Low 7 bits of max gap / max pass: with r[20..23] a host can reconstruct
  // both figures to 1 us.
  r[46] = (uint8_t)(g_max_gap_us  & 0x7F);
  r[47] = (uint8_t)(g_max_pass_us & 0x7F);
  g_max_gap_us = g_max_pass_us = 0;
  g_probe_pass = 1;
  return 48;
}
// DIN 0x41 status reply: lets the web editor's connection probe (0x40) detect a
// D650C unit over DIN as well as USB, so a ROM upload can be driven over either.
static void din_send_status() {
  uint8_t r[48];
  const uint8_t n = build_status_reply(r);
  midi_tx(0xF0);
  for (uint8_t i = 0; i < n; i++) midi_tx(r[i]);
  midi_tx(0xF7);
}
// 0x4A (USB or DIN): reboot into the SysEx bootloader without the power-on
// button combo. reboot_sysex_boot() detaches USB first so the host sees a clean
// disconnect, then resets with the RAM magic that keeps the bootloader resident.
static void enter_bootloader() {
  // Flush any pending pattern edits first: the jump never returns and the
  // packed uPD444 store in SRAM is lost. Bounded: <= 8 blocks, changed only.
  while (s_save_pending) patt_save_step();
  reboot_sysex_boot();
}
static bool chan_ok(uint8_t ch /*1..16*/) {
  return g_set.midi_channel == 0 || ch == g_set.midi_channel;
}
// `0x40 [pad]`: an optional trailing byte appends `pad` filler bytes (0..32)
// to the reply, to measure the reply's own cost in max_pass. Bare `0x40` is
// pad 0. The ceiling keeps the stack buffer small.
static uint8_t g_status_pad = 0;      // extra bytes on the NEXT reply, 0..32
static void usb_send_status() {
uint8_t r[48 + 32];
  uint8_t n = build_status_reply(r);
  for (uint8_t i = 0; i < g_status_pad; i++) r[n + i] = 0;
  n = (uint8_t)(n + g_status_pad);
  if (usb_sof_alive()) usb.sendSysEx(n, r, false);   // core wraps F0 .. F7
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
  if (usb_sof_alive()) usb.sendSysEx((uint16_t)(3 + wl), r, false);
}
static void usb_ram_ack(uint8_t blk, uint8_t status) {
  const uint8_t r[4] = { 0x7D, 0x48, blk, status };
  if (usb_sof_alive()) usb.sendSysEx(4, r, false);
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
  case 0x36: {   // web editor: mask-ROM status query -> 0x37 reply
    const uint8_t st = s_rom_valid
      ? ((d650_st_read(EE_ROM_MAGIC) == EE_ROM_MAGIC_VAL) ? 1 : 2) : 0;
    const uint8_t r[3] = { 0x7D, 0x37, st };
    if (usb_sof_alive()) usb.sendSysEx(3, r, false);
    break;
  }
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
  case 0x4D:   // switch firmware to SuperOS (reboots; no reply)
    while (s_save_pending) patt_save_step();
    combined_switch_firmware(FW_SUPEROS);   // does not return
    break;
  case 0x47:
    if (n >= 3 + PATT_WIRE_LEN && p[2] < PATT_BLK_N) {
      const uint8_t blk = p[2];
      uint8_t *dst = &H.ext[(uint16_t)blk * PATT_BLK_LEN];
      unpack7(p + 3, PATT_WIRE_LEN, dst);
      // Blocking update of just this block.
      d650_st_write_block(dst, EE_EMU_PATT + (uint16_t)blk * PATT_BLK_LEN, PATT_BLK_LEN);
      d650_st_write(EE_EMU_MAGIC, EE_EMU_MAGIC_VAL);
      usb_ram_ack(blk, 0);
    } else if (n >= 3) {
      usb_ram_ack(p[2], 1);
    }
    break;
  default: break;   // SuperOS web-editor pattern commands (0x10-0x2F) are not handled here
  }
}
// USB SysEx reassembly (as SuperOS midi.cpp): the USB MIDI layer hands SysEx
// over in 60-byte chunks, but the 0x47 RAM write is F0 + 3 header + 220
// packed + F7 = 225 bytes. Oversized messages are dropped.
static constexpr uint16_t kUsxCap = 3 + 3 + PATT_WIRE_LEN + 2;
// Shared with SuperOS's reassembly buffer (see combined.h): one firmware runs
// per boot, so they never both need it.
static_assert(kUsxCap <= FW_USB_SYSEX_SCRATCH, "USB SysEx scratch too small");
static uint8_t *const s_usx_buf = g_usb_sysex_scratch;
static uint16_t s_usx_len  = 0;
static bool     s_usx_drop = false;
static void usb_sysex_partial(const uint8_t *data, uint16_t length, bool complete) {
  // Mask-ROM upload over USB-C. A ROM block is ~2 KB (F0 7D 03 03 7E 03 <blk>
  // <2048 nibbles> <ck> F7), far larger than s_usx_buf, so it can't go through
  // the whole-message reassembly path. Stream every byte straight into the
  // receiver state machine instead (it ignores everything that isn't the ROM
  // framing, so config/pattern messages still reassemble normally below).
  for (uint16_t i = 0; i < length; ++i) rom_rx_feed(data[i]);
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
  // Bounded drain (as SuperOS midi.cpp): read() returns false for
  // SysEx-continuation packets too, so keep going past a false return, but
  // stop as soon as the receive queue is empty.
  for (uint8_t n = 0; n < 48; ++n) {
    if (!usb.rx_pending()) break;
    if (!usb.read()) continue;
    const uint8_t t = usb.getType();
    if (t == usb.NoteOn) {
      if (!chan_ok(usb.getChannel())) continue;
      const uint8_t v = usb.getData2();
      if (v) emu_live_note_on(&g_live, usb.getData1(), v);
      else   emu_live_note_off(&g_live, usb.getData1());
    } else if (t == usb.NoteOff) {
      if (chan_ok(usb.getChannel())) emu_live_note_off(&g_live, usb.getData1());
    } else if (t == usb.ControlChange) {
      if (chan_ok(usb.getChannel()) && usb.getData1() == 74) emu_filter_cc(usb.getData2());
    } else if (t == usb.Clock || t == usb.Start || t == usb.Continue || t == usb.Stop) {
      midi_rt_in(t, EMU_PORT_USB);
    }
  }
}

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

  // G# = boot the SuperOS firmware. Blinking G# = the D650C is the running
  // firmware (SuperOS's menu shows it solid). On press: flush the uPD444
  // store first (bounded: changed bytes only), then reboot.
  Leds::Set(GSHARP_KEY_LED, (millis() >> 8) & 1);
  if (g_inputs[GSHARP_KEY].rising()) {
    while (s_save_pending) patt_save_step();
    combined_switch_firmware(FW_SUPEROS);   // does not return
  }

  // exit on CLEAR or FUNCTION (entry used FUNCTION *held* + CLEAR rising, so
  // a fresh FUNCTION press here is unambiguous)
  if (g_inputs[CLEAR_KEY].rising() || g_inputs[FUNCTION_KEY].rising()) g_menu = false;
}

// ---------------------------------------------------------------------------
// Input refresh: poll matrix; enter/exit menu; feed emulator when not in menu.
// ---------------------------------------------------------------------------
// Direct-port matrix scan: each row is one select write + panel_read() reads
// (bits 0-3 = PA status, 4-7 = PB buttons).
// The PA (status) nibble needs a LONGER settle than the PB (button) nibble:
// those lines are actively driven high in other select states (the tempo osc
// on PA3, held mode keys during the LED ISR's row phases, PITCH/FUNCTION in
// the all-high phase) and then decay through the switch board's 15 K
// pulldowns when the select changes; read too early, the residual charge
// ghosts keys (e.g. PITCH held -> C#). So: buttons from one read at +15 us
// (driven hard via the row buffer), status nibble from a second read at +29 us.
#define PA_EXTRA_SETTLE_US 14
static void fast_poll_inputs(PinState *in) {
  matrix_write(0x0f);                            // all selects high, LED columns off
  delay_us(SWITCH_DELAY + PA_EXTRA_SETTLE_US);
  uint8_t v = panel_read();
  for (uint8_t j = 0; j < 4; ++j)                // status pins: RUN/TAP/-/CLOCK
    in[EXTRA_PIN_OFFSET + j].push((v >> j) & 1);
  for (uint8_t i = 0; i < 4; ++i) {
    matrix_write((uint8_t)(0x0f & ~(1 << i)));   // row select low
    delay_us(SWITCH_DELAY);
    const uint8_t vb = panel_read();             // buttons: valid at +15 us
    delay_us(PA_EXTRA_SETTLE_US);
    const uint8_t va = panel_read();             // status: residual decayed
    for (uint8_t j = 0; j < 4; ++j) {
      in[ 0 + i*4 + j].push((vb >> (4 + j)) & 1); // PBx = button block
      in[16 + i*4 + j].push((va >> j) & 1);       // PAx = status block
    }
  }
  matrix_write(0x0f);
}

static void refresh_inputs() {
  Leds::PauseRefresh();
  fast_poll_inputs(g_inputs);
  // Re-light the matrix NOW with the last frame so the scan (all selects high,
  // columns low) leaves no dark tail. Redraw() holds the last SendISR image
  // without advancing the row/PWM counters or the refresh timer, so the
  // refresh free-runs at a fixed cadence.
  Leds::Redraw();
  Leds::ResumeRefresh();

  // menu entry: FUNCTION held + CLEAR rising (TAP not held), like SuperOS
  if (!g_menu && g_inputs[FUNCTION_KEY].held() && g_inputs[CLEAR_KEY].rising() && !g_inputs[TAP_NEXT].held()) {
    g_menu = true;
    // The frozen 303 keeps the last-fed inputs latched (FUNCTION held, etc.);
    // clear them so it resumes from a clean slate after menu exit.
    for (uint8_t i = 0; i < D650_IN_COUNT; i++) H.in[i] = 0;
    return;
  }

  if (g_menu) { process_menu(); return; }             // emulator frozen while in menu

  // held(), not read(): read() is the raw last sample, so a contact-bounce low
  // landing on the sample point would look like a release+repress mid-tap.
  // held() is high if ANY of the last 3 samples was high: press recognition still starts
  // on the first sample, bounce lows are bridged, release stretches ~8 ms
  // (harmless for keys). CLOCK is overwritten from g_sync every pass and RUN
  // is OR-ed with the external level below, so neither is affected.
  // One pass: feed H.in from the debounced samples AND detect key/dial edges
  // (any edge on inputs 0..TAP_NEXT = hands on the panel). CLOCK (35) toggles
  // freely and stays excluded.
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

  // test-only SysEx key injection (see s_inj_* above). Any active injection
  // counts as panel activity.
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
}

// ---------------------------------------------------------------------------
void setup() {
  // Same idle state as SuperOS: U5 on the filtered 303 path, pin-18 PWM at the
  // neutral duty until CC 74 takes it over. Pins are set up by the board layer.
  PathSwitch::Set606(false);
  FilterCv::Release();
  Leds::BeginRefreshTimer1();
  // LED refresh at 977 Hz: the ISR busy-waits 15 us per entry, so a faster
  // rate costs interpreter time. Row multiplex is 244 Hz and the dim-PWM cycle
  // ~61 Hz. Status-line snapshots for the CLOCK/RUN sampler are >4x
  // oversampled at 300 BPM (24 ppqn half period 4.2 ms).
  din.begin(31250);                     // DIN MIDI
  // 3-arg (partial) overload: reassembled in usb_sysex_partial so messages
  // bigger than the 60-byte USB chunk (the 0x47 RAM write) work.
  usb.setHandleSystemExclusive(usb_sysex_partial);

  settings_load();
  // User mask ROM: store -> SRAM, or none (upload-wait mode). The MIDI upload
  // path stays live in either case.
  s_rrx.buf = s_rom;
  s_rom_valid = rom_load(s_rom);
  if (!s_rom_valid) memset(s_rom, 0, D650_ROM_SIZE);
  d650_init(&H, s_rom, &DRV);
  patt_load_();   // restore pattern RAM (already nibble-packed in the host)
  emu_sync_init(&g_sync, &g_set, micros());
  settings_apply();
  g_last_us = micros();
}

// Pattern persistence: patt_save_step() is an incremental sweeper over the
// d650 area; the save site in loop drains it continuously (sweeps spaced
// EE_SWEEP_HOLD_MS).
static uint16_t s_ee_cursor = 0;

static void patt_load_() {
  if (s_ee_virgin) { s_save_pending = true; return; }  // keep zeroed store, seed the backend
  d650_st_read_block(H.ext, EE_EMU_PATT, D650_EXT_BYTES);
}
// Compare one 64-byte chunk per call and rewrite the whole chunk on any
// difference.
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



  // 1) I/O: MIDI in, DIN sync; panel matrix + LED frame gated on the LED-refresh
  // tick counter (every 2 ISR ticks ~= 2 ms), NOT wall-clock micros. The scan
  // blanks the matrix; a wall-clock cadence is asynchronous to the multiplex
  // frame, so the blanking beats against it (a light tempo-independent flicker).
  // Tying the scan to the frame counter lands it at a fixed cycle phase, so the
  // blanking is uniform. 2 ticks keeps the ~555 Hz-matched sample rate.
  midi_in_poll();
  usb_midi_poll();
  // Stall recovery: a ROM transfer that started but stopped mid-stream (cable
  // pulled) would freeze the interpreter forever. After ~2 s of silence reset
  // the receiver and restore s_rom from the stored copy (if any).
  if (s_rom_busy && (uint32_t)(millis() - s_rrx.last_ms) > 2000) {
    s_rrx.reset();
    if (s_rom_valid) rom_load(s_rom);
    s_rom_busy = false;
  }
  clock_in_poll();
  static uint8_t s_last_scan_tick = 0;
  bool frame = false;
  const uint8_t now_tick = Leds::isr_tick;
  if ((uint8_t)(now_tick - s_last_scan_tick) >= 2) { s_last_scan_tick = now_tick; refresh_inputs(); frame = true; }

  // 2) clock router: CLOCK tempo line. /INT is delivered in the emulated-cycle
  // domain inside the batch below (emu_sync's int_pending flag is not used).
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
  // Batch policy: keep every pass SHORT and drop deep backlog instead of
  // catching up. A long catch-up batch blocks input frames and LED publishes
  // and re-creates its own backlog; catching up buys nothing musically, since
  // sequencing follows the CLOCK edges (tempo knob / MIDI clock), not the
  // emulated cycle count. So: run at most EMU_MAX_BATCH cycles per pass (I/O
  // cadence stays ~2 ms), carry at most EMU_MAX_BACKLOG, drop the rest
  // (g_caps counts drop events; nonzero means overload/stall happened).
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
      // No mask ROM yet (upload-wait) or a live upload in progress: freeze the
      // interpreter so it never executes a zeroed/half-written ROM. The panel,
      // config menu (boot SuperOS escape) and MIDI upload keep running.
      && s_rom_valid && !s_rom_busy
     ) {
    uint32_t spent = 0;
    const uint32_t emu_t0 = micros();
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
    // Live MIDI play overrides CV while the sequencer transport is stopped.
    // The gate must also be written LOW once when the live note ends
    // (resolve() returns 0 then), or the next note cannot retrigger the envelope.
    static uint8_t s_live_gate = 0;
    // Stopped = the RUN line the CPU sees is low (g_sync.run is pinned to 1 on
    // the internal clock source).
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
      // transport took over mid-note: drop the live voice, the 303 drives the DAC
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
    else if (!s_rom_valid || s_rom_busy) romwait_display();  // blink lo/hi C
    else leds_publish();
  }

  // Deferred incremental pattern persistence: note RAM writes (restarting the
  // quiet timer and the scan cursor), then flush.
  if (d650_dirty(&H)) {
    d650_clear_dirty(&H);
    s_save_pending = true;
    s_save_cursor  = 0;
    s_ee_cursor    = 0;
    s_ram_quiet_ms = ms_now;
  }
  // Drain the store continuously. The only throttle is a hold between
  // completed sweeps, bounding a byte that churns mid-play to one rewrite per
  // EE_SWEEP_HOLD_MS. Saving while playing keeps the firmware-switch flush short.
  if (s_save_pending && (int32_t)(ms_now - s_flush_hold_ms) >= 0) {
    patt_save_step();
    if (!s_save_pending) s_flush_hold_ms = ms_now + EE_SWEEP_HOLD_MS;
  }

  // 1 Hz perf counters (always on; reported in the SysEx status reply)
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
  // recorded, so the probe's own reply never becomes the window's first sample
  // (a genuine stall in that same pass is not recorded either).
  const uint32_t pass_us = micros() - now;
  if (g_probe_pass) { g_probe_pass = 0; s_skip_gap = 1; }
  else if (pass_us > g_max_pass_us) g_max_pass_us = pass_us;

}
