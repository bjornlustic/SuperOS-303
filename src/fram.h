// The store's address space: an SRAM mirror journaled to flash bank 2 (stm32/app/nvstore.cpp), laid out as a
// CY15B104Q SPI FRAM. probe() reports the CY15B104Q id for the web editor's probe (SysEx 0x30/0x31).
#pragma once
#include <stdint.h>
#include "nvstore.h"
namespace Fram {
inline void init() {}
inline void read(uint32_t addr, uint8_t *buf, uint16_t n) { nv_read(addr, buf, n); }
inline void write(uint32_t addr, const uint8_t *buf, uint16_t n) { nv_write(addr, buf, n); }
inline uint8_t probe(uint8_t id[9], uint8_t *sr) {
  static const uint8_t k[9] = { 0x7F, 0x7F, 0x7F, 0x7F, 0x7F, 0x7F, 0xC2, 0x26, 0x08 };
  for (int i = 0; i < 9; ++i) id[i] = k[i];
  *sr = 0;
  const uint32_t a = 0x7FFFCUL;
  uint8_t save[4], test[4] = { 0xA5, 0x5A, 0xC3, 0x3C }, back[4];
  read(a, save, 4); write(a, test, 4); read(a, back, 4); write(a, save, 4);
  for (int i = 0; i < 4; ++i) if (back[i] != test[i]) return 1;
  return 0;
}
} // namespace Fram
