/* SuperOS-303 v1.5 SysEx bootloader (STM32G0B1RET6), resident at 0x08000000, 16 KB max.
 *
 * Protocol (used by tools/makesyx_stm32.py and the web editor's "Update OS" flow):
 *   F0 7D 01 <page_hi7> <page_lo7> <len_hi7> <len_lo7> <ck_hi4> <ck_lo4> <7-bit packed data> F7
 *       program one 256-byte protocol page at APP_BASE + page * 256 (page numbers count from the app base)
 *   F0 7D 02 F7        run the app (reset, then the normal boot path validates and jumps)
 *   F0 7D 03 01 F7     reboot into the ST ROM DFU (the app accepts it too)
 * No replies, no ACK: the host paces the pages (~50 ms apart). A page with a bad checksum, or one
 * outside [APP_BASE, BANK2_BASE), halts with step LEDs 1-4 blinking until power-off.
 * Bytes come from USART1 (DIN, PC5) and USB MIDI, and both can be live at once.
 *
 * Flash: eight protocol pages are gathered into one 2 KB STM32 page, which is then erased and programmed. The
 * whole bootloader runs from SRAM (boot.ld), so erasing and programming bank 1 never stalls the CPU and DIN bytes
 * keep arriving while it works. The only flash writer is flash_poll(), and it refuses anything outside
 * [APP_BASE, BANK2_BASE): the bootloader cannot overwrite itself and never touches bank 2 (pattern storage).
 *
 * App validity, checked before every jump: the trailer page at TRAILER_ADDR holds {magic, length, CRC32, ~magic}
 * (tools/makesyx_stm32.py sends it last); the app's initial SP must be in SRAM, its reset vector inside the app
 * image, and the CRC32 (zlib) of the image must match. The first page write of an update erases the trailer, so an
 * interrupted update can never validate and the board comes back up here.
 *
 * Boot order (Reset_Handler, then boot_main):
 *   1. RAM magic MAGIC_ROM_DFU            -> ST ROM DFU (reset-state clocks and pins, before anything else)
 *   2. RAM magic MAGIC_SYSEX_BOOT (0x4A)  -> stay here
 *   3. power-on chords, 20 samples over 40 ms after the 303's supply settles:
 *        TAP + BACK -> ST ROM DFU (checked first);  TAP alone -> stay here
 *   4. app invalid -> stay here
 *   5. buffers off, peripherals and pins to reset state, VTOR = APP_BASE, jump
 */
#include "../regs.h"
#include "../usb_midi.h"

#define SYS_MEM 0x1FFF0000u
#define HZ      16000000u               /* HSI16: the bootloader never runs the PLL except for the CRC check */
#define KEEP    ((volatile uint32_t *)RAM_KEEP)

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
void boot_main(void);

/* ================================================================== flash-resident: vectors and reset ========= */
__attribute__((section(".flashtext"), noreturn)) static void jump_rom(void)
{
    RCC_APBENR2 |= RCC_APBENR2_SYSCFGEN;
    SYSCFG_CFGR1 = (SYSCFG_CFGR1 & ~3u) | 1u;          /* system flash at address 0 */
    const uint32_t *sys = (const uint32_t *)SYS_MEM;
    SCB_VTOR = SYS_MEM;
    __asm volatile("msr msp, %0\n bx %1" : : "r"(sys[0]), "r"(sys[1]));
    for (;;) ;
}

__attribute__((section(".flashtext"), noreturn)) void Reset_Handler(void)
{
    if (KEEP[0] == MAGIC_ROM_DFU) { KEEP[0] = 0; jump_rom(); }
    for (uint32_t *s = &_sidata, *d = &_sdata; d < &_edata;) *d++ = *s++;     /* code + data to SRAM */
    for (uint32_t *d = &_sbss; d < &_ebss;) *d++ = 0;
    void (*volatile m)(void) = boot_main;               /* far call into SRAM */
    m();
    for (;;) ;
}

__attribute__((section(".flashtext"))) static void Default_Handler(void) { for (;;) ; }

__attribute__((section(".isr_vector"), used))
static void (*const vectors[16])(void) = {
    (void (*)(void))&_estack, Reset_Handler, Default_Handler, Default_Handler,
    [11] = Default_Handler, [14] = Default_Handler, [15] = Default_Handler,
};

/* ================================================================== SRAM from here on ========================= */
/* gcc may emit these for struct copies and loops; -nostdlib gives none */
void *memcpy(void *d, const void *s, unsigned n) { uint8_t *a = d; const uint8_t *b = s; while (n--) *a++ = *b++; return d; }
void *memset(void *d, int v, unsigned n) { uint8_t *a = d; while (n--) *a++ = (uint8_t)v; return d; }

/* ---- time: SysTick free-running at HSI16, polled ---- */
static uint32_t cyc_now, syst_last;
static uint32_t cycles(void)
{
    uint32_t v = SYST_CVR;
    cyc_now += (syst_last - v) & 0xFFFFFFu;
    syst_last = v;
    return cyc_now;
}
static uint32_t ms(void) { return cycles() / (HZ / 1000u); }
static void wait_us(uint32_t us) { uint32_t t = cycles(); while (cycles() - t < us * (HZ / 1000000u)) ; }

/* ---- pins (same map and rules as the app: no internal pulls on the 5 V inputs) ---- */
static void out(uint32_t port, int pin, int v) { GPIO_BSRR(port) = 1u << (pin + (v ? 0 : 16)); }
static void mode(uint32_t port, int pin, uint32_t m)
{
    GPIO_MODER(port) = (GPIO_MODER(port) & ~(3u << (2 * pin))) | (m << (2 * pin));
}
static int in(uint32_t port, int pin) { return (int)((GPIO_IDR(port) >> pin) & 1u); }

typedef struct { uint32_t port; uint8_t pin; } pin_t;
static const pin_t MUX[4] = { {GPIOC,15}, {GPIOC,10}, {GPIOD,3}, {GPIOC,0} };     /* 303 PH0-3, low = row on */
static const pin_t COL[4] = { {GPIOC,11}, {GPIOC,12}, {GPIOC,13}, {GPIOC,14} };   /* 303 PG0-3, LED columns */
#define ST1   GPIOB, 8          /* status bit 1 = TAP (WRITE/NEXT), read with every select high */
#define ROW3  GPIOD, 4          /* button input 3: BACK with PH3 low (pins.h BACK_KEY = 15) */
#define OE_N  GPIOC, 8
#define VBUS  GPIOA, 8

/* Panel image: bits 0-3 = PH0-3 selects, bits 4-7 = PG0-3 LED columns */
static void portf(uint8_t v)
{
    for (int i = 0; i < 4; i++) out(MUX[i].port, MUX[i].pin, (v >> i) & 1);
    for (int i = 0; i < 4; i++) out(COL[i].port, COL[i].pin, (v >> (4 + i)) & 1);
}

static void pins(void)
{
    RCC_IOPENR |= 0xFu;
    RCC_APBENR1 |= RCC_APBENR1_PWREN;
    RCC_APBENR2 |= RCC_APBENR2_SYSCFGEN | RCC_APBENR2_USART1EN;
    SYSCFG_CFGR1 |= SYSCFG_CFGR1_UCPD1_STROBE;          /* dead-battery pull-down off PA8 */

    GPIO_OTYPER(GPIOC) |= 1u << 8;                      /* ~OE open-drain: R16 pulls to the machine's 5 V */
    out(OE_N, 1);
    mode(OE_N, 1);
    static const pin_t low[] = {                        /* every buffer input defined before ~OE goes low */
        {GPIOA,4}, {GPIOA,5}, {GPIOA,6}, {GPIOA,7}, {GPIOA,3}, {GPIOA,2}, {GPIOA,1}, {GPIOA,0},
        {GPIOB,0}, {GPIOB,1}, {GPIOB,2}, {GPIOB,10},
        {GPIOC,3}, {GPIOC,2}, {GPIOC,1}, {GPIOC,11}, {GPIOC,12}, {GPIOC,13}, {GPIOC,14},
        {GPIOC,6}, {GPIOC,7}, {GPIOD,8}, {GPIOD,9}, {GPIOB,13},
    };
    for (unsigned i = 0; i < sizeof low / sizeof low[0]; i++) { out(low[i].port, low[i].pin, 0); mode(low[i].port, low[i].pin, 1); }
    for (int i = 0; i < 4; i++) { out(MUX[i].port, MUX[i].pin, 1); mode(MUX[i].port, MUX[i].pin, 1); }
    /* status PB9 PB8 PB5 PB4, rows PB3 PD6 PD5 PD4: inputs, no pulls (G0B1 datasheet: none above 4 V) */
    static const pin_t in5v[] = { {GPIOB,9}, {GPIOB,8}, {GPIOB,5}, {GPIOB,4}, {GPIOB,3}, {GPIOD,6}, {GPIOD,5}, {GPIOD,4} };
    for (unsigned i = 0; i < 8; i++) {
        mode(in5v[i].port, in5v[i].pin, 0);
        GPIO_PUPDR(in5v[i].port) &= ~(3u << (2 * in5v[i].pin));
    }
    mode(VBUS, 0);
    out(OE_N, 0);                                       /* buffers on */

    /* DIN MIDI IN: USART1 RX on PC5 AF1 (3.3 V opto, push-pull; pull-up is harmless). PC4 MIDI OUT idles high. */
    out(GPIOC, 4, 1); mode(GPIOC, 4, 1);
    GPIO_AFRL(GPIOC) = (GPIO_AFRL(GPIOC) & ~0x00F00000u) | 0x00100000u;
    GPIO_PUPDR(GPIOC) = (GPIO_PUPDR(GPIOC) & ~(3u << 10)) | (1u << 10);
    mode(GPIOC, 5, 2);
    USART_BRR(USART1_BASE) = HZ / 31250u;
    USART_CR1(USART1_BASE) = (1u << 2) | 1u;            /* RE, UE */
}

/* ---- leave: back to reset state, then ROM DFU (via reset) or the app (direct) ---- */
static void buffers_off(void) { out(OE_N, 1); }

static void sys_reset(void) { SCB_AIRCR = 0x05FA0004u; for (;;) ; }

static void to_rom_dfu(void)
{
    buffers_off();
    KEEP[0] = MAGIC_ROM_DFU;
    sys_reset();                                        /* Reset_Handler jumps from reset-state clocks */
}

static void periph_reset(void)
{
    SYST_CSR = 0;
    USB_BCDR = 0;                                       /* D+ pull-up off before the USB block resets */
    RCC_APBRSTR1 = (1u << 13) | (1u << 16) | (1u << 28);   /* USB, CRS, PWR */
    RCC_APBRSTR1 = 0;
    RCC_APBRSTR2 = (1u << 0) | (1u << 14);              /* SYSCFG, USART1 */
    RCC_APBRSTR2 = 0;
    RCC_IOPRSTR = 0x2Fu;                                /* GPIO A-D, F: analog, PC8 released, R16 turns buffers off */
    RCC_IOPRSTR = 0;
    RCC_APBENR1 = 0; RCC_APBENR2 = 0; RCC_IOPENR = 0;
    RCC_CR &= ~RCC_CR_HSI48ON;
}

static void jump_app(void)
{
    buffers_off();
    periph_reset();
    const uint32_t *v = (const uint32_t *)APP_BASE;
    SCB_VTOR = APP_BASE;
    __asm volatile("msr msp, %0\n bx %1" : : "r"(v[0]), "r"(v[1]));
    for (;;) ;
}

/* ---- app validity: trailer + vectors + CRC32 (zlib, reflected 0xEDB88320) ---- */
static uint32_t crc_tab[256];

static uint32_t crc32(const uint8_t *p, uint32_t n)
{
    if (!crc_tab[1])
        for (uint32_t i = 0; i < 256; i++) {
            uint32_t c = i;
            for (int k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            crc_tab[i] = c;
        }
    uint32_t c = 0xFFFFFFFFu;
    while (n--) c = crc_tab[(c ^ *p++) & 0xFF] ^ (c >> 8);
    return ~c;
}

/* 64 MHz for the CRC only (code runs from SRAM; flash data reads need 2 wait states), back to reset clocks after */
static void clocks_fast(uint32_t acr)
{
    FLASH_ACR = (acr & ~7u) | 2u;
    while ((FLASH_ACR & 7u) != 2u) ;
    RCC_PLLCFGR = 2u | (0u << 4) | (8u << 8) | (1u << 28) | (1u << 29);
    RCC_CR |= RCC_CR_PLLON;
    for (uint32_t i = 0; !(RCC_CR & RCC_CR_PLLRDY); i++) if (i > 200000u) return;
    RCC_CFGR = (RCC_CFGR & ~7u) | 2u;
    while ((RCC_CFGR & (7u << 3)) != (2u << 3)) ;
}
static void clocks_reset(uint32_t acr)
{
    RCC_CFGR &= ~7u;
    while (RCC_CFGR & (7u << 3)) ;
    RCC_CR &= ~RCC_CR_PLLON;
    while (RCC_CR & RCC_CR_PLLRDY) ;
    RCC_PLLCFGR = 0x00001000u;                          /* reset value */
    FLASH_ACR = acr;
}

static int app_valid(void)
{
    const volatile uint32_t *t = (const volatile uint32_t *)TRAILER_ADDR;
    const uint32_t *v = (const uint32_t *)APP_BASE;
    uint32_t len = t[1];
    if (t[0] != TRAILER_MAGIC || t[3] != ~TRAILER_MAGIC) return 0;
    if (len < 8 || len > APP_LIMIT - APP_BASE) return 0;
    if (v[0] <= 0x20000000u || v[0] > 0x20024000u) return 0;
    if (!(v[1] & 1u) || (v[1] & ~1u) < APP_BASE + 8 || (v[1] & ~1u) >= APP_BASE + len) return 0;
    uint32_t acr = FLASH_ACR;
    clocks_fast(acr);
    uint32_t c = crc32((const uint8_t *)APP_BASE, len);
    clocks_reset(acr);
    return c == t[2];
}

/* ---- UI: step LEDs 1-4 on row 0 ---- */
static uint8_t count, fatal;
static void halt_blink(void)
{
    portf(0x0E);
    for (;;) {                                          /* step LEDs 1-4 blink together until power-off */
        portf(0xFE);
        wait_us(200000);
        portf(0x0E);
        wait_us(200000);
    }
}

/* ---- flash writer: 2 KB page jobs, one register step per poll, all from SRAM ---- */
typedef struct { uint32_t base; uint8_t data[FLASH_PAGE] __attribute__((aligned(8))); } fbuf_t;
static fbuf_t fb[2];
static int8_t collecting = -1;                          /* fb index gathering protocol pages, or -1 */
static uint32_t last_page_ms;
static uint8_t touched[128 / 8];                        /* bank-1 pages written this session */

typedef struct { uint32_t base; const uint8_t *data; } job_t;  /* data 0 = erase only */
static job_t jobs[3];
static uint8_t jn;                                      /* queued jobs, jobs[0] runs */
static uint8_t fstate;                                  /* 0 idle, 1 erasing, 2 programming */
static uint32_t fidx;
static uint8_t session;                                 /* an update has started: trailer already erased */

static int flash_ok_range(uint32_t a) { return a >= APP_BASE && a + FLASH_PAGE <= BANK2_BASE && !(a & (FLASH_PAGE - 1)); }

static void flash_fail(void) { fatal = 1; FLASH_CR = FLASH_CR_LOCK; halt_blink(); }

static void job_push(uint32_t base, const uint8_t *data)
{
    if (!flash_ok_range(base)) flash_fail();
    jobs[jn++] = (job_t){ base, data };
}

static int buf_busy(int i)
{
    for (int k = 0; k < jn; k++) if (jobs[k].data == fb[i].data) return 1;
    return 0;
}

static void flash_poll(void)
{
    if (!jn) return;
    if (FLASH_SR & (FLASH_SR_BSY1 | FLASH_SR_BSY2 | FLASH_SR_CFGBSY)) return;
    job_t *j = &jobs[0];
    if (fstate == 0) {
        if (!flash_ok_range(j->base)) flash_fail();      /* the one gate every erase and program passes */
        if (FLASH_CR & FLASH_CR_LOCK) { FLASH_KEYR = FLASH_KEY1; FLASH_KEYR = FLASH_KEY2; }
        FLASH_SR = FLASH_SR_ERRORS;
        uint32_t pnb = (j->base - FLASH_ORIGIN) / FLASH_PAGE;   /* bank 1: 0..127, BKER = 0 */
        FLASH_CR = FLASH_CR_PER | (pnb << FLASH_CR_PNB_POS);
        FLASH_CR |= FLASH_CR_STRT;
        fstate = 1;
        return;
    }
    if (FLASH_SR & FLASH_SR_ERRORS) flash_fail();
    if (fstate == 1) {
        FLASH_CR = 0;
        fstate = 2;
        fidx = 0;
    }
    /* programming: skip erased double-words, one double-word per poll */
    const uint32_t *d = (const uint32_t *)j->data;
    if (d) {
        while (fidx < FLASH_PAGE / 4 && d[fidx] == 0xFFFFFFFFu && d[fidx + 1] == 0xFFFFFFFFu) fidx += 2;
        if (fidx < FLASH_PAGE / 4) {
            volatile uint32_t *a = (volatile uint32_t *)(j->base + fidx * 4);
            FLASH_CR = FLASH_CR_PG;
            a[0] = d[fidx];
            a[1] = d[fidx + 1];
            fidx += 2;
            return;
        }
        FLASH_CR = 0;
        const volatile uint32_t *f = (const volatile uint32_t *)j->base;      /* verify */
        for (uint32_t i = 0; i < FLASH_PAGE / 4; i++) if (f[i] != d[i]) flash_fail();
    }
    fstate = 0;
    for (int k = 1; k < jn; k++) jobs[k - 1] = jobs[k];
    jn--;
    if (!jn) FLASH_CR = FLASH_CR_LOCK;
}

/* ---- DIN bytes: drained into a ring on every poll, so a slow step never drops one ---- */
static uint8_t uring[256];
static uint8_t uh, ut;
static void uart_poll(void)
{
    uint32_t isr = USART_ISR(USART1_BASE);
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) USART_ICR(USART1_BASE) = 0x0Eu;
    if (isr & USART_ISR_RXNE) {
        uint8_t b = (uint8_t)USART_RDR(USART1_BASE);
        if ((uint8_t)(uh + 1) != ut) uring[uh++] = b;
    }
}

static void flash_drain(void)                           /* wait for every queued job, DIN still drained */
{
    while (jn) { flash_poll(); uart_poll(); }
}

static void collect_flush(void)
{
    if (collecting < 0) return;
    job_push(fb[collecting].base, fb[collecting].data);
    touched[(fb[collecting].base - FLASH_ORIGIN) / FLASH_PAGE / 8] |=
        (uint8_t)(1u << ((fb[collecting].base - FLASH_ORIGIN) / FLASH_PAGE % 8));
    collecting = -1;
}

static void page_store(uint32_t addr, const uint8_t *p256)
{
    uint32_t base = addr & ~(FLASH_PAGE - 1u);
    if (!session) {                                     /* an update starts: kill the trailer first */
        session = 1;
        job_push(TRAILER_ADDR, 0);
    }
    if (collecting >= 0 && fb[collecting].base != base) collect_flush();
    if (collecting < 0) {
        int i = buf_busy(0) ? 1 : 0;
        while (buf_busy(i)) { flash_poll(); uart_poll(); }
        fb[i].base = base;
        uint32_t pg = (base - FLASH_ORIGIN) / FLASH_PAGE;
        const uint8_t *f = (const uint8_t *)base;
        int keep = touched[pg / 8] >> (pg % 8) & 1;     /* written earlier this session: keep its other pages */
        if (keep) flash_drain();
        for (uint32_t k = 0; k < FLASH_PAGE; k++) fb[i].data[k] = keep ? f[k] : 0xFF;
        collecting = (int8_t)i;
    }
    uint8_t *dst = fb[collecting].data + (addr - base);
    for (int k = 0; k < 256; k++) dst[k] = p256[k];
    last_page_ms = ms();
}

/* ---- SysEx parser ---- */
#define PAGE_SIZE 256
#define SYSEX_MAX (PAGE_SIZE * 2)
static uint8_t page_buffer[PAGE_SIZE];
static uint8_t sysex_buf[SYSEX_MAX];
static uint16_t sysex_index;
static uint8_t in_sysex;

static uint8_t decode_7bit(const uint8_t *in, uint16_t len, uint8_t *o)
{
    uint16_t i = 0, n = 0;
    uint8_t check = 0;
    while (i < len) {
        uint8_t msb = in[i++];
        for (uint8_t b = 0; b < 7 && i < len; b++) {
            o[n] = (uint8_t)(in[i++] | (((msb >> b) & 1) << 7));
            check ^= o[n++];
            if (n >= PAGE_SIZE) return check;
        }
    }
    return check;
}

static void run_app(void)
{
    collect_flush();
    flash_drain();
    if (app_valid()) { buffers_off(); sys_reset(); }    /* clean reset; boot_main validates again and jumps */
    portf(0x1E);                                        /* invalid: stay, step 1 solid */
}

static void process_sysex(const uint8_t *data, uint16_t len)
{
    if (len < 2 || data[0] != 0x7D) return;
    uint8_t cmd = data[1];
    if (cmd == 0x01 && len > 9) {
        uint16_t page = (uint16_t)(data[2] << 7 | data[3]);
        uint16_t packed_len = (uint16_t)(data[4] << 7 | data[5]);
        uint8_t ck = (uint8_t)(data[6] << 4 | data[7]);
        if (packed_len + 8 > len) return;
        portf((uint8_t)(0x0E | (0x10 << (count++ & 3))));
        for (int k = 0; k < PAGE_SIZE; k++) page_buffer[k] = 0xFF;
        ck ^= decode_7bit(&data[8], packed_len, page_buffer);
        uint32_t addr = APP_BASE + (uint32_t)page * PAGE_SIZE;
        if (ck || addr < APP_BASE || addr + PAGE_SIZE > BANK2_BASE) { fatal = 1; halt_blink(); }
        page_store(addr, page_buffer);
    } else if (cmd == 0x02) {
        run_app();
    } else if (cmd == 0x03 && len >= 3 && data[2] == 0x01) {
        collect_flush();
        flash_drain();
        to_rom_dfu();
    }
}

static void midi_byte(uint8_t b)
{
    if (b == 0xF0) { in_sysex = 1; sysex_index = 0; return; }
    if (!in_sysex) return;
    if (b == 0xF7) { in_sysex = 0; process_sysex(sysex_buf, sysex_index); return; }
    if (b < 0x80 && sysex_index < SYSEX_MAX) sysex_buf[sysex_index++] = b;
    else if (b >= 0x80 && b < 0xF8) in_sysex = 0;       /* any other status ends the message */
}

/* ---- USB identity and receive ---- */
const usb_id_t usb_id = { 0x1209u, 0x0304u, 0x0015u, "SuperOS", "SuperOS-303 Bootloader", "SOS303-BOOT15" };

void usb_midi_rx(uint32_t p)
{
    static const uint8_t cin_len[16] = { 0, 0, 2, 3, 3, 1, 2, 3, 3, 3, 3, 3, 2, 2, 3, 1 };
    uint8_t n = cin_len[p & 15];
    for (uint8_t i = 0; i < n; i++) midi_byte((uint8_t)(p >> (8 + 8 * i)));
}

/* ---- power-on chords: 20 samples over 40 ms ---- */
static uint8_t chord(void)                              /* 0 none, 1 TAP (SysEx), 2 TAP + BACK (ROM DFU) */
{
    int tap = 0, back = 0;
    for (int i = 0; i < 20; i++) {
        wait_us(2000);
        portf(0x0F);                                    /* every select high: the status group */
        wait_us(15);
        tap += in(ST1);
        portf(0x07);                                    /* PH3 low: BACK on button input 3 */
        wait_us(15);
        back += in(ROW3);
        portf(0x0F);
    }
    if (tap == 20 && back == 20) return 2;
    return tap == 20 ? 1 : 0;
}

void boot_main(void)
{
    SYST_RVR = 0xFFFFFFu;
    SYST_CVR = 0;
    SYST_CSR = 5;
    syst_last = SYST_CVR;

    int stay = 0;
    if (KEEP[0] == MAGIC_SYSEX_BOOT) { KEEP[0] = 0; stay = 1; }

    wait_us(100000);                                    /* the 303's +5V333 DC-DC comes up before we drive its CMOS */
    pins();
    if (!stay) {
        uint8_t c = chord();
        if (c == 2) to_rom_dfu();
        if (c == 1) stay = 1;
    }
    if (!stay && app_valid()) jump_app();

    /* resident: USB from HSI48 + CRS, then the LED show */
    int usb_ok = 0;
    RCC_CR |= RCC_CR_HSI48ON;
    for (uint32_t i = 0; !usb_ok && i < 200000u; i++) usb_ok = (RCC_CR & RCC_CR_HSI48RDY) != 0;
    if (usb_ok) {
        RCC_CCIPR2 &= ~RCC_CCIPR2_USBSEL_MASK;
        RCC_APBENR1 |= RCC_APBENR1_CRSEN | RCC_APBENR1_USBEN;
        CRS_CR |= CRS_CR_AUTOTRIMEN | CRS_CR_CEN;
        usb_midi_init();
    }
    uint32_t t0 = ms();
    uint8_t shown = 0xFF;
    for (;;) {
        uart_poll();
        while (ut != uh) midi_byte(uring[ut++]);
        if (usb_ok) usb_midi_poll(in(VBUS));
        flash_poll();
        if (collecting >= 0 && ms() - last_page_ms > 1000u) collect_flush();   /* sender stopped mid-page */
        if (!count) {                                   /* blink steps 1-4 twice, then step 1 solid */
            uint32_t ph = (ms() - t0) / 150u;
            uint8_t want = ph >= 4 ? 0x1E : (ph & 1) ? 0x0E : 0xFE;
            if (want != shown) { portf(want); shown = want; }
        }
    }
}
