// SuperOS-303 v1.5 board layer (STM32G0B1RET6): the 303 CPU socket lines, timebase, DIN UART, USB MIDI,
// watchdog, LED refresh timer, filter-CV PWM, persistent store and reboot paths. board.cpp holds the rest.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdlib.h>
extern "C" {
#include "../regs.h"
}
#include "nvstore.h"

#define F_CPU 64000000UL

// ---- 303 CPU socket lines -> G0B1 pins ----
struct Pad { uint32_t port; uint8_t pin; };
namespace pad {
constexpr Pad STATUS[4] = { {GPIOB, 9}, {GPIOB, 8}, {GPIOB, 5}, {GPIOB, 4} };    // PA0-3: RUN TAP - CLOCK
constexpr Pad ROWS[4]   = { {GPIOB, 3}, {GPIOD, 6}, {GPIOD, 5}, {GPIOD, 4} };    // PB0-3 key rows
constexpr Pad SELECT[4] = { {GPIOC, 15}, {GPIOC, 10}, {GPIOD, 3}, {GPIOC, 0} };  // PH0-3 matrix selects
constexpr Pad COLS[4]   = { {GPIOC, 11}, {GPIOC, 12}, {GPIOC, 13}, {GPIOC, 14} }; // PG0-3 LED columns
constexpr Pad MODE[4]   = { {GPIOC, 6}, {GPIOC, 7}, {GPIOD, 8}, {GPIOD, 9} };    // PC0-3 mode LEDs
constexpr Pad CV[6]     = { {GPIOA, 4}, {GPIOA, 5}, {GPIOA, 6}, {GPIOA, 7},      // PD0-3, PF0, PF1
                            {GPIOA, 3}, {GPIOA, 2} };
constexpr Pad STROBE = {GPIOC, 3};    // PI1: CV/accent latch clock, slide while high
constexpr Pad GATE   = {GPIOA, 0};    // PI2
constexpr Pad ACCENT = {GPIOB, 0};    // PE0
constexpr Pad U5_SEL = {GPIOB, 13};   // pin-18 path: low = filtered 303 CV, high = raw 606 trigger
}

inline void pad_write(Pad p, bool v) { GPIO_BSRR(p.port) = 1u << (p.pin + (v ? 0 : 16)); }
inline bool pad_read(Pad p) { return (GPIO_IDR(p.port) >> p.pin) & 1; }
inline void pads_write(const Pad *p, uint8_t n, uint8_t bits) {
  for (uint8_t i = 0; i < n; ++i) pad_write(p[i], (bits >> i) & 1);
}
inline uint8_t pads_read(const Pad *p, uint8_t n) {
  uint8_t v = 0;
  for (uint8_t i = 0; i < n; ++i) v |= (uint8_t)(pad_read(p[i]) << i);
  return v;
}

// ---- interrupts: everything runs at one priority, so handlers never nest ----
inline uint32_t irq_save() { uint32_t m; __asm volatile("mrs %0, primask\n cpsid i" : "=r"(m) :: "memory"); return m; }
inline void irq_restore(uint32_t m) { if (!m) __asm volatile("cpsie i" ::: "memory"); }

// ---- time ----
uint32_t millis();
uint32_t micros();
void delay_us(uint32_t us);
void delay(uint32_t ms);              // pets the watchdog


template <class A, class B> constexpr auto min(A a, B b) -> decltype(a < b ? a : b) { return a < b ? a : b; }
template <class A, class B> constexpr auto max(A a, B b) -> decltype(a < b ? b : a) { return a < b ? b : a; }
#define constrain(x, lo, hi) ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))

// ---- watchdog (IWDG, 8 s; cannot be stopped once started) ----
void wdt_start();
void wdt_pet();

// ---- DIN MIDI: USART1 (PC4 TX, PC5 RX), interrupt rings RX 256 / TX DIN_TX_CAP ----
#define DIN_TX_CAP 512u             // >= the SysEx reply ring (midi.cpp kTxCap): whole replies fit
class DinUart {
public:
  void begin(uint32_t baud);
  int available();
  int read();
  int availableForWrite();
  size_t write(uint8_t b);
  void tx_enable(bool on);            // SysEx 0x33 bench: PC4 as GPIO (off) or USART (on)
};
extern DinUart din;
void din_tx_level(bool hi);           // PC4 level while the bench owns it
bool din_rx_level();                  // PC5 level (MIDI IN idle high)

// ---- USB MIDI: packet parse and SysEx chunking as the Teensy 2.0 core (60-byte chunks, partial handler) ----
#define USB_MIDI_SYSEX_MAX 60
class UsbMidi {
public:
  enum : uint8_t {
    NoteOff = 0x80, NoteOn = 0x90, ControlChange = 0xB0, ProgramChange = 0xC0, PitchBend = 0xE0,
    SystemExclusive = 0xF0, Clock = 0xF8, Start = 0xFA, Continue = 0xFB, Stop = 0xFC,
  };
  void sendNoteOff(uint8_t n, uint8_t v, uint8_t ch) { send(0x80, n, v, ch); }
  void sendNoteOn(uint8_t n, uint8_t v, uint8_t ch) { send(0x90, n, v, ch); }
  void sendControlChange(uint8_t c, uint8_t v, uint8_t ch) { send(0xB0, c, v, ch); }
  void sendSysEx(uint16_t length, const uint8_t *data, bool hasTerm = false);
  void sendRealTime(uint8_t type);
  void send_now() {}                  // the driver sends as soon as the endpoint is free
  bool read();
  uint8_t getType() { return msg_type; }
  uint8_t getChannel() { return msg_channel; }
  uint8_t getData1() { return msg_data1; }
  uint8_t getData2() { return msg_data2; }
  void setHandleSystemExclusive(void (*f)(const uint8_t *, uint16_t, bool)) { on_sysex = f; }
  bool configured();
  bool rx_pending();
  uint16_t frame();                   // USB SOF frame number (11 bits)

private:
  void send(uint8_t type, uint8_t d1, uint8_t d2, uint8_t ch) {
    send_raw(type >> 4, (type & 0xF0) | ((ch - 1) & 0x0F), d1 & 0x7F, d2 & 0x7F);
  }
  void send_raw(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3);
  void sysex_byte(uint8_t b);
  uint8_t msg_channel = 0, msg_type = 0, msg_data1 = 0, msg_data2 = 0;
  uint8_t msg_sysex[USB_MIDI_SYSEX_MAX];
  uint16_t msg_sysex_len = 0;
  void (*on_sysex)(const uint8_t *, uint16_t, bool) = nullptr;
};
extern UsbMidi usb;

// True while the host is clocking SOFs (frame number moved within 5 ms). Gates every USB send so that with
// no host listening, sends are skipped instead of each waiting out its 2 ms timeout.
inline bool usb_sof_alive() {
  static uint16_t last = 0;
  static uint32_t seen = 0;
  const uint16_t f = usb.frame();
  const uint32_t now = millis();
  if (f != last) { last = f; seen = now; return true; }
  return now - seen < 5;
}

// ---- LED refresh (TIM6), pin-18 PWM (TIM15_CH1 on PC1, 125 kHz, TOP 127) ----
void led_timer_start(void (*isr)(), uint32_t hz);
void led_timer_irq(bool on);
void filter_pwm(uint8_t duty7);
void pwm_cv_level(bool hi);           // SysEx 0x32 bench: pin 18 as a plain level

// ---- reboot paths (pending store writes are flushed first) ----
[[noreturn]] void reboot();           // bootloader validates, then the app
[[noreturn]] void reboot_sysex_boot();// stay in the SysEx bootloader (SysEx 0x4A)
[[noreturn]] void reboot_rom_dfu();   // ST ROM DFU (F0 7D 03 01 F7)

// The 4 KB EEPROM image (firmware select byte 0, d650 head) in the persistent store
inline uint8_t ee_read(uint16_t a) { return nv_eeprom()[a]; }
inline void ee_write(uint16_t a, uint8_t v) { if (nv_eeprom()[a] != v) nv_ee_write(a, &v, 1); }

// Panel images as 8-bit port layouts:
// panel_read bits 0-3 = status PA0-3, 4-7 = key rows PB0-3; matrix_write bits 0-3 = selects PH0-3 (1 = high,
// deselected), 4-7 = LED columns PG0-3.
// One IDR read / BSRR write per port; bit layout follows pad::STATUS, ROWS, SELECT, COLS.
inline uint8_t panel_read() {
  const uint32_t b = GPIO_IDR(GPIOB), d = GPIO_IDR(GPIOD);
  return (uint8_t)((b >> 9 & 1) | (b >> 8 & 1) << 1 | (b >> 5 & 1) << 2 | (b >> 4 & 1) << 3 | (b >> 3 & 1) << 4
                   | (d >> 6 & 1) << 5 | (d >> 5 & 1) << 6 | (d >> 4 & 1) << 7);
}
inline void matrix_write(uint8_t v) {
  const uint32_t c = (v & 1u) << 15 | (v >> 1 & 1u) << 10 | (v >> 3 & 1u) | (uint32_t)(v >> 4) << 11;
  GPIO_BSRR(GPIOC) = c | (~c & 0xFC01u) << 16;
  GPIO_BSRR(GPIOD) = (v & 4) ? 1u << 3 : 1u << 19;
}
// pad::CV in one GPIOA write, so all six bits change together
inline void cv_write(uint8_t v) {
  const uint32_t a = (v & 0xFu) << 4 | (v >> 4 & 1u) << 3 | (v >> 5 & 1u) << 2;
  GPIO_BSRR(GPIOA) = a | (~a & 0xFCu) << 16;
}
