// combined.h -- SuperOS-303 + D650C-emulator image. One firmware runs per
// boot, selected by byte 0 of the EEPROM image (kept in the
// persistent store, stm32/app/nvstore.cpp) and switchable from either
// firmware's FUNCTION+CLEAR config menu.
//
// EEPROM image map (4096 bytes):
//   0x000            firmware select: 0/0xFF = SuperOS, 1 = D650C
// d650 area, stored at FR_D650_BASE + the same offsets in the FRAM address space:
//   0x001            d650 area magic (EE_EMU_MAGIC_VAL when initialized)
//   0x002            mask-ROM magic (EE_ROM_MAGIC_VAL when a valid ROM is stored)
//   0x003..0x004     mask-ROM sum16 (LE) over the 2048 ROM bytes
//   0x008..0x017     d650 settings blob (EMU_SETTINGS_LEN = 16)
//   0x020..0x61F     d650 uPD444 packed pattern store (D650_EXT_BYTES = 1536)
//   0x620..0xE1F     user-loaded D650C mask ROM (2048 bytes, uploaded over
//                    SysEx, see src/d650/rom_store.h)
//   0xE20..0xFFF     free
#pragma once
#include <stdint.h>

static constexpr uint16_t EE_SIZE         = 4096;
static constexpr uint16_t EE_FW_SELECT    = 0x000;
static constexpr uint16_t EE_EMU_MAGIC    = 0x001;
static constexpr uint16_t EE_ROM_MAGIC    = 0x002;
static constexpr uint16_t EE_ROM_SUM      = 0x003;   // two bytes
static constexpr uint16_t EE_ROM_SUM_LEN  = 2;
static constexpr uint16_t EE_EMU_SETTINGS = 0x008;
static constexpr uint16_t EE_EMU_PATT     = 0x020;
static constexpr uint16_t EE_ROM_DATA     = 0x620;

static_assert(EE_ROM_SUM + EE_ROM_SUM_LEN <= EE_EMU_SETTINGS,
              "the head (incl. the 2-byte ROM checksum) runs into settings");
static_assert(EE_EMU_SETTINGS < EE_EMU_PATT, "settings run into the pattern store");
static_assert(EE_EMU_PATT < EE_ROM_DATA, "pattern store runs into the mask ROM");

static constexpr uint8_t FW_SUPEROS = 0;   // also 0xFF (virgin store)
static constexpr uint8_t FW_D650    = 1;

#include "fram.h"
// 0x20000: between the 32-step store (0x0..0x1AB10, migration source) and the 64-step store at 0x40000.
static constexpr uint32_t FR_D650_BASE = 0x20000UL;
inline uint8_t d650_st_read(uint16_t a) {
  uint8_t v;
  Fram::read(FR_D650_BASE + a, &v, 1);
  return v;
}
inline void d650_st_write(uint16_t a, uint8_t v) { Fram::write(FR_D650_BASE + a, &v, 1); }
inline void d650_st_read_block(void *dst, uint16_t a, uint16_t n) {
  Fram::read(FR_D650_BASE + a, (uint8_t *)dst, n);
}
inline void d650_st_write_block(const void *src, uint16_t a, uint16_t n) {
  Fram::write(FR_D650_BASE + a, (const uint8_t *)src, n);
}
// Bump when d650 settings defaults/semantics change. Mismatch re-defaults settings AND re-seeds the store.
static constexpr uint8_t EE_EMU_MAGIC_VAL = 0x67;
// Written LAST by rom_save (invalidated first) so a torn ROM upload never
// validates at boot.
static constexpr uint8_t EE_ROM_MAGIC_VAL = 0x6D;

// Select the other firmware and reboot through the bootloader's app entry.
// Defined in combined.cpp; callable from either firmware's config menu.
void combined_switch_firmware(uint8_t fw);

// RAM overlay: only one firmware runs per boot, so the two biggest per-side
// objects (SuperOS Engine, d650 machine incl. the 1536-byte uPD444 store)
// share this arena. Sized in combined.cpp to max(sizeof(Engine),
// sizeof(d650_host)); zeroed BSS at every boot (Engine is placement-new'ed in
// superos_setup, d650_init memsets).
extern uint8_t g_fw_arena[];

// SuperOS-only scratch carved out of the arena TAIL, at offset sizeof(Engine).
// Only valid while SuperOS runs: in D650C mode these bytes hold the mask ROM.
// combined.cpp sizes the arena to include it.
static constexpr unsigned FW_ARENA_SUPEROS_TAIL = 512;   // midi.cpp SysEx TX ring

// Inbound USB SysEx reassembly scratch, shared between the two firmwares: the
// USB MIDI layer hands SysEx over in 60-byte chunks (board.h), so each
// side reassembles oversized messages itself. Only one firmware runs per boot,
// so they share the bytes instead of carrying ~500 B of BSS between them.
// Sized for the larger user, SuperOS's 0x26 poly-blob set:
// F0 + 5 header + 260 packed + F7 = 267. Both sides static_assert their need.
static constexpr unsigned FW_USB_SYSEX_SCRATCH = 267;
extern uint8_t g_usb_sysex_scratch[FW_USB_SYSEX_SCRATCH];
