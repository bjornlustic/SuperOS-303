// Persistent store for the v1.5 board: a 4 KB EEPROM image and the used FRAM regions, mirrored in SRAM
// and journaled to flash bank 2 (2 KB pages: 2032 data bytes + a 16-byte header written last).
#pragma once
#include <stdint.h>
void nv_init();                       // load the newest copy of every chunk
void nv_poll();                       // background: write dirty chunks, erase stale pages
void nv_flush_sync();                 // everything on flash before a reset
void nv_read(uint32_t addr, uint8_t *dst, uint32_t n);         // FRAM address space
void nv_write(uint32_t addr, const uint8_t *src, uint32_t n);
uint8_t *nv_eeprom();                 // the 4 KB EEPROM image (reads); writes go through nv_ee_write
void nv_ee_write(uint16_t a, const uint8_t *src, uint16_t n);
uint32_t nv_stats(uint8_t what);      // 0 chunk writes, 1 erases, 2 free pages, 3 erase scheme, 4 pending
