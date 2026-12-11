// combined.cpp -- entry dispatch for the SuperOS + D650C image.
#include "board.h"
#include "pins.h"
#include "drivers.h"
#include "combined.h"
#include "engine.h"
extern "C" {
#include "emu/ucom4.h"
#include "emu/d650_host.h"
}

// The emulator runs the mask ROM from a 2 KB SRAM copy that lives
// in the arena TAIL, just past the d650 machine (only one firmware runs per
// boot, so in SuperOS mode Engine owns the whole arena and the ROM copy is
// dormant). Size the arena to fit whichever side is larger: SuperOS's Engine,
// or the d650 machine plus the 2 KB ROM. See emu_avr.cpp (s_rom) + rom_store.h.
static constexpr unsigned kD650Side = sizeof(d650_host) + 2048u; // D650_ROM_SIZE
// Engine + the SuperOS tail ring, or the d650 side, whichever is larger.
static constexpr unsigned kSuperOsSide = sizeof(Engine) + FW_ARENA_SUPEROS_TAIL;
alignas(8) uint8_t g_fw_arena[kSuperOsSide > kD650Side ? kSuperOsSide : kD650Side];
// midi.cpp parks its SuperOS-only SysEx TX ring at g_fw_arena + sizeof(Engine).
static_assert(sizeof(Engine) + FW_ARENA_SUPEROS_TAIL <= sizeof(g_fw_arena),
              "arena tail too small for the SuperOS-only overlay (see combined.h)");

// Shared inbound USB SysEx reassembly scratch (see combined.h).
alignas(8) uint8_t g_usb_sysex_scratch[FW_USB_SYSEX_SCRATCH];

// main.cpp and d650/emu_avr.cpp rename their setup/loop to these.
void superos_setup(); void superos_loop();
void emu_setup();     void emu_loop();

static uint8_t g_fw = FW_SUPEROS;

void setup() {
  // 8 s freeze-recovery watchdog, petted every loop() pass. Clears every
  // legitimate long stall (store flush, the 4 s firmware-switch lockout).
  wdt_start();
  const uint8_t sel = ee_read(EE_FW_SELECT);
  g_fw = (sel == FW_D650) ? FW_D650 : FW_SUPEROS;
  // Mount the store before dispatch: the d650 side's storage shims need the
  // first-boot format to have run. superos_setup() calls it again; idempotent.
  flash_persist_begin();
  if (g_fw == FW_D650) emu_setup(); else superos_setup();
}

void loop() {
  wdt_pet();
  if (g_fw == FW_D650) emu_loop(); else superos_loop();
}

void combined_switch_firmware(uint8_t fw) {
  wdt_pet();   // fresh 8 s budget for the flushes + lockout below
  ee_write(EE_FW_SELECT, fw);
  // Input lockout before the reboot: a key still held through the reset lands
  // in the bootloader's stay-resident window (the TAP line is sampled 40 ms
  // after reset, and the diode-less matrix can ghost other held keys onto it)
  // and the unit sits in the bootloader looking crashed until power-off.
  // Wait until every momentary key (incl. the G#/switch key itself) has read
  // released for 250 ms straight. Dial lines are levels and are ignored.
  // Hard 4 s timeout so a stuck line can't block the switch forever.
  {
    static const uint8_t kMomentary[] = {
      C_KEY, D_KEY, E_KEY, F_KEY, G_KEY, A_KEY, B_KEY, C_KEY2,
      DOWN_KEY, UP_KEY, ACCENT_KEY, SLIDE_KEY,
      FSHARP_KEY, GSHARP_KEY, ASHARP_KEY, BACK_KEY,
      CSHARP_KEY, DSHARP_KEY,
      CLEAR_KEY, FUNCTION_KEY, PITCH_KEY, TIME_KEY,
      RUN, TAP_NEXT,
    };
    PinState keys[INPUT_COUNT];
    const uint32_t t0 = millis();
    uint32_t idle_since = millis();
    while (millis() - t0 < 4000) {
      Leds::PauseRefresh();
      PollInputs(keys);
      Leds::ResumeRefresh();
      bool any = false;
      for (uint8_t i = 0; i < sizeof(kMomentary); ++i)
        any |= keys[kMomentary[i]].read();
      const uint32_t now = millis();
      if (any) idle_since = now;
      else if (now - idle_since >= 250) break;
      delay(2);
    }
  }
  reboot();   // flushes the store, detaches USB, buffers off, system reset
}
