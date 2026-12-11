#include <string.h>
#include "nvstore.h"
extern "C" {
#include "../regs.h"
}
uint32_t millis();

#define FLASH_ECCR REG(0x40022018u)
#define FLASH_ECCR2 REG(0x4002201Cu)
#define ECC_FLAGS (3u << 30)

static constexpr uint32_t kData = 2032, kPages = 128, kChunks = 61, kMagic = 0x4E565331u;   // "NVS1"
struct Region { uint32_t fram, len, off; };
static const Region kRegions[] = {
  { 0x20000u, 0x1000u, 0x1000u },     // d650c area (combined.h FR_D650_BASE)
  { 0x40000u, 0x1C200u, 0x2000u },    // 64-step block store, 449 cells end at 0x5C110
  { 0x7FFFCu, 4u, 0x1E200u },         // bench probe word (fram.h probe)
};                                    // mirror 0..0xFFF = internal EEPROM
static uint8_t s_mirror[kChunks * kData] __attribute__((aligned(8)));
static_assert(0x1E204u <= sizeof s_mirror, "mirror too small");

struct Hdr { uint32_t magic; uint16_t id, nid; uint32_t seq, crc; };
static uint8_t s_owner[kPages];       // chunk id, or kFree (erased) / kStale (needs erase)
static constexpr uint8_t kFree = 0xFF, kStale = 0xFE;
static uint32_t s_seq, s_dirty[2], s_last_write;
static uint32_t s_n_writes, s_n_erases, s_pnb_scheme;

volatile uint32_t g_ecc_hits;
extern "C" void NMI_Handler(void) {
  if (FLASH_ECCR & ECC_FLAGS) { FLASH_ECCR |= ECC_FLAGS; ++g_ecc_hits; }
  if (FLASH_ECCR2 & ECC_FLAGS) { FLASH_ECCR2 |= ECC_FLAGS; ++g_ecc_hits; }
}

static uint32_t crc32(const uint8_t *p, uint32_t n) {
  uint32_t c = ~0u;
  while (n--) { c ^= *p++; for (int k = 0; k < 8; ++k) c = (c >> 1) ^ (0xEDB88320u & -(c & 1)); }
  return ~c;
}
static const uint8_t *page(uint32_t i) { return (const uint8_t *)(BANK2_BASE + i * FLASH_PAGE); }
static bool blank(uint32_t i) {
  const uint32_t *w = (const uint32_t *)page(i);
  for (uint32_t k = 0; k < FLASH_PAGE / 4; ++k) if (w[k] != ~0u) return false;
  return true;
}

// ---- flash controller, bank 2 only (bank 1 keeps running code: RWW) ----
static bool busy() { return FLASH_SR & (FLASH_SR_BSY2 | FLASH_SR_CFGBSY); }
static void unlock() {
  if (FLASH_CR & FLASH_CR_LOCK) { FLASH_KEYR = FLASH_KEY1; FLASH_KEYR = FLASH_KEY2; }
  FLASH_SR = FLASH_SR_ERRORS | 1u;
}
static const uint32_t kPnb[] = { 0, 256 };     // with BKER: per-bank index (ST HAL FLASH_PageErase), else RM 256+ numbering
static void erase_start(uint32_t i) {
  unlock();
  FLASH_CR = FLASH_CR_PER | FLASH_CR_BKER | ((kPnb[s_pnb_scheme] + i) << FLASH_CR_PNB_POS);
  FLASH_CR |= FLASH_CR_STRT;
  ++s_n_erases;
}
static void erase_end() { FLASH_CR &= ~(FLASH_CR_PER | FLASH_CR_BKER); }
static void erase_sync(uint32_t i) {
  for (;;) {
    erase_start(i);
    while (busy()) {}
    erase_end();
    if (blank(i) || s_pnb_scheme + 1 >= sizeof kPnb / sizeof kPnb[0]) return;
    ++s_pnb_scheme;                    // that numbering missed this page: try the next one
  }
}
static bool program_dw(uint32_t addr, const uint32_t *w) {   // caller waits for !busy()
  unlock();
  FLASH_CR = FLASH_CR_PG;
  ((volatile uint32_t *)addr)[0] = w[0];
  ((volatile uint32_t *)addr)[1] = w[1];
  return true;
}

// ---- one chunk write at a time, one double-word per poll ----
static struct { int8_t chunk = -1; uint8_t page; uint16_t dw; uint8_t buf[FLASH_PAGE] __attribute__((aligned(8))); } J;

static int alloc_page() {
  static uint32_t cursor;
  for (uint32_t k = 0; k < kPages; ++k) {
    const uint32_t i = (cursor + k) % kPages;
    if (s_owner[i] == kFree) { cursor = i + 1; return (int)i; }
  }
  return -1;
}
static bool start_chunk(uint8_t c) {
  const int p = alloc_page();
  if (p < 0) return false;
  s_dirty[c >> 5] &= ~(1u << (c & 31));
  memcpy(J.buf, s_mirror + c * kData, kData);
  Hdr h = { kMagic, c, (uint16_t)~c, ++s_seq, crc32(J.buf, kData) };
  memcpy(J.buf + kData, &h, sizeof h);
  J.chunk = (int8_t)c; J.page = (uint8_t)p; J.dw = 0;
  s_owner[p] = kStale;                 // until the header lands
  return true;
}
// order: data, then the header's second half (seq, crc), then the first (magic, id) = commit
static uint32_t dw_offset(uint16_t k) { return k < 254 ? k * 8 : k == 254 ? 2040 : 2032; }
static bool step_chunk() {             // true when the chunk committed
  if (busy()) return false;
  FLASH_CR &= ~FLASH_CR_PG;
  if (J.dw == 256) {
    for (uint32_t i = 0; i < kPages; ++i) if (s_owner[i] == (uint8_t)J.chunk) s_owner[i] = kStale;
    s_owner[J.page] = (uint8_t)J.chunk;
    J.chunk = -1; ++s_n_writes;
    return true;
  }
  const uint32_t off = dw_offset(J.dw++);
  program_dw(BANK2_BASE + J.page * FLASH_PAGE + off, (const uint32_t *)(J.buf + off));
  return false;
}

static bool erasing; static uint8_t erase_page;
static int first_dirty() {
  for (uint32_t c = 0; c < kChunks; ++c) if (s_dirty[c >> 5] >> (c & 31) & 1) return (int)c;
  return -1;
}
static uint32_t count(uint8_t v) { uint32_t n = 0; for (uint8_t o : s_owner) n += o == v; return n; }

void nv_poll() {
  if (erasing) {
    if (busy()) return;
    erase_end(); erasing = false;
    s_owner[erase_page] = blank(erase_page) ? kFree : kStale;
    return;
  }
  if (J.chunk >= 0) { step_chunk(); return; }
  if (count(kFree) < 4 || (first_dirty() < 0 && count(kStale))) {   // keep erased pages in hand
    for (uint32_t i = 0; i < kPages; ++i)
      if (s_owner[i] == kStale) { erase_page = (uint8_t)i; erase_start(i); erasing = true; return; }
  }
  const int c = first_dirty();
  if (c >= 0 && millis() - s_last_write >= 20) start_chunk((uint8_t)c);
}

void nv_flush_sync() {
  for (;;) {
    while (erasing || J.chunk >= 0) nv_poll();
    const int c = first_dirty();
    if (c < 0) return;
    if (!start_chunk((uint8_t)c)) {
      for (uint32_t i = 0; i < kPages; ++i) if (s_owner[i] == kStale) { erase_sync(i); s_owner[i] = blank(i) ? kFree : kStale; break; }
      if (!count(kFree)) return;       // nowhere to write: give up rather than hang the reset
    }
  }
}

void nv_init() {
  unlock();                            // stays unlocked: a stray store without PG set still faults nothing
  memset(s_mirror, 0xFF, sizeof s_mirror);
  memset(s_owner, kStale, sizeof s_owner);
  uint32_t best[kChunks];
  int best_page[kChunks];
  for (uint32_t c = 0; c < kChunks; ++c) best_page[c] = -1, best[c] = 0;
  for (uint32_t i = 0; i < kPages; ++i) {
    const uint32_t e = g_ecc_hits;
    Hdr h; memcpy(&h, page(i) + kData, sizeof h);
    if (h.magic == kMagic && h.id < kChunks && h.nid == (uint16_t)~h.id && crc32(page(i), kData) == h.crc
        && g_ecc_hits == e) {
      if (best_page[h.id] < 0 || h.seq > best[h.id]) best[h.id] = h.seq, best_page[h.id] = (int)i;
      if (h.seq > s_seq) s_seq = h.seq;
    } else if (blank(i) && g_ecc_hits == e) {
      s_owner[i] = kFree;
    }
  }
  for (uint32_t c = 0; c < kChunks; ++c)
    if (best_page[c] >= 0) { memcpy(s_mirror + c * kData, page(best_page[c]), kData); s_owner[best_page[c]] = (uint8_t)c; }
}

static void mark(uint32_t off, uint32_t n) {
  for (uint32_t c = off / kData; c <= (off + n - 1) / kData; ++c) s_dirty[c >> 5] |= 1u << (c & 31);
  s_last_write = millis();
}
static uint8_t *map(uint32_t a, uint32_t &room) {
  for (const Region &r : kRegions)
    if (a - r.fram < r.len) { room = r.len - (a - r.fram); return s_mirror + r.off + (a - r.fram); }
  room = 0;
  return nullptr;
}
void nv_read(uint32_t a, uint8_t *dst, uint32_t n) {
  while (n) {
    uint32_t room; const uint8_t *p = map(a, room);
    const uint32_t k = room ? (room < n ? room : n) : 1;
    if (p) memcpy(dst, p, k); else *dst = 0xFF;
    a += k; dst += k; n -= k;
  }
}
void nv_write(uint32_t a, const uint8_t *src, uint32_t n) {
  while (n) {
    uint32_t room; uint8_t *p = map(a, room);
    const uint32_t k = room ? (room < n ? room : n) : 1;
    if (p && memcmp(p, src, k)) { memcpy(p, src, k); mark((uint32_t)(p - s_mirror), k); }
    a += k; src += k; n -= k;
  }
}
uint8_t *nv_eeprom() { return s_mirror; }
void nv_ee_write(uint16_t a, const uint8_t *src, uint16_t n) {
  if (a >= 0x1000u) return;
  if (n > 0x1000u - a) n = 0x1000u - a;
  if (memcmp(s_mirror + a, src, n)) { memcpy(s_mirror + a, src, n); mark(a, n); }
}
uint32_t nv_stats(uint8_t w) {
  switch (w) {
  case 0: return s_n_writes;
  case 1: return s_n_erases;
  case 2: return count(kFree);
  case 3: return s_pnb_scheme;
  default: return (uint32_t)(first_dirty() >= 0) + (J.chunk >= 0);
  }
}
