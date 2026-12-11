#pragma once
// CY15B104Q 512 KB SPI FRAM on the v1.2b CPU board, bit-banged on dedicated
// AVR PORTA pins through the 74LVC125 3.3V shifter: PA1=SCK, PA2=SI,
// PA5=SO (direct, 3.3V high clears V_IH), PA6=~CS (R17 pulls to +5V so the
// FRAM stays deselected until first use). SPI mode 0, MSB first. The FRAM is
// fully static: no bit-timing constraints, writes complete with no WIP delay.

#include <avr/io.h>

namespace Fram {

inline void init() {
  PORTA |= _BV(6);                    // ~CS high before driving the pin
  DDRA  |= _BV(1) | _BV(2) | _BV(6);  // SCK, SI, ~CS outputs
  DDRA  &= ~_BV(5);                   // SO input, no pull-up (driven at 3.3V)
  PORTA &= ~(_BV(1) | _BV(2) | _BV(5));
}

inline void cs_low()  { PORTA &= ~_BV(6); }
inline void cs_high() { PORTA |=  _BV(6); }

// noinline on the byte/bus primitives: they are called from many sites across
// four TUs, and full inlining of the bit loop costs ~0.5 KB per call site.
// One shared copy is fast enough.
__attribute__((noinline)) inline uint8_t transfer(uint8_t out) {
  uint8_t in = 0;
  for (uint8_t bit = 0x80; bit; bit >>= 1) {
    if (out & bit) PORTA |= _BV(2); else PORTA &= ~_BV(2);
    PORTA |= _BV(1);                  // rising edge: FRAM samples SI
    in <<= 1;
    if (PINA & _BV(5)) in |= 1;
    PORTA &= ~_BV(1);                 // falling edge: FRAM shifts next SO bit
  }
  return in;
}

inline void cmd_addr(uint8_t op, uint32_t addr) {
  transfer(op);
  transfer(static_cast<uint8_t>(addr >> 16));
  transfer(static_cast<uint8_t>(addr >> 8));
  transfer(static_cast<uint8_t>(addr));
}

__attribute__((noinline)) inline void read(uint32_t addr, uint8_t *buf, uint16_t n) {
  cs_low();
  cmd_addr(0x03, addr);               // READ
  while (n--) *buf++ = transfer(0);
  cs_high();
}

__attribute__((noinline)) inline void write(uint32_t addr, const uint8_t *buf, uint16_t n) {
  cs_low(); transfer(0x06); cs_high(); // WREN, own CS cycle
  cs_low();
  cmd_addr(0x02, addr);               // WRITE
  while (n--) transfer(*buf++);
  cs_high();
}

inline uint8_t status() {
  cs_low();
  transfer(0x05);                     // RDSR
  const uint8_t s = transfer(0);
  cs_high();
  return s;
}

// RDID: Cypress/Infineon parts return 6x 0x7F continuation bytes then
// 0xC2 <product> <rev>. A dead bus reads all-0x00 or all-0xFF.
inline void read_id(uint8_t id[9]) {
  cs_low();
  transfer(0x9F);
  for (uint8_t i = 0; i < 9; ++i) id[i] = transfer(0);
  cs_high();
}

// Probe: fills id[9] and the status register, then write/readback of
// 4 bytes at the top of the 512 KB space (original contents restored).
// Returns 0 = readback ok, 1 = mismatch.
inline uint8_t probe(uint8_t id[9], uint8_t *sr) {
  init();
  read_id(id);
  *sr = status();
  const uint32_t a = 0x7FFFCUL;
  uint8_t orig[4], back[4];
  const uint8_t test[4] = {0xA5, 0x5A, 0x00, 0xFF};
  read(a, orig, 4);
  write(a, test, 4);
  read(a, back, 4);
  write(a, orig, 4);
  for (uint8_t i = 0; i < 4; ++i)
    if (back[i] != test[i]) return 1;
  return 0;
}

} // namespace Fram
