// SuperOS-303 v1.5 board layer: clocks, pins, timebase, DIN UART, USB MIDI, watchdog, LED timer, pin-18 PWM,
// reboot paths, HardFault, main(). Interrupts all run at one priority, so they never nest.
#include "board.h"
extern "C" {
#include "../usb_midi.h"
}

#define NVIC_ISER REG(0xE000E100u)
#define NVIC_ICER REG(0xE000E180u)
#define NVIC_IPR(n) REG(0xE000E400u + 4u * (n))
#define IRQ_USB 8
#define IRQ_TIM6 17
#define IRQ_USART1 27

#define TIM2_BASE 0x40000000u
#define TIM6_BASE 0x40001000u
#define TIM_CR1(b) REG((b) + 0x00)
#define TIM_DIER(b) REG((b) + 0x0C)
#define TIM_SR(b) REG((b) + 0x10)
#define TIM_EGR(b) REG((b) + 0x14)
#define TIM_CNT(b) REG((b) + 0x24)
#define TIM_PSC(b) REG((b) + 0x28)
#define TIM_ARR(b) REG((b) + 0x2C)
#define IWDG_KR REG(0x40003000u)
#define IWDG_PR REG(0x40003004u)
#define IWDG_RLR REG(0x40003008u)
#define IWDG_SR REG(0x4000300Cu)

static void pad_mode(Pad p, uint32_t m) {
  GPIO_MODER(p.port) = (GPIO_MODER(p.port) & ~(3u << (2 * p.pin))) | (m << (2 * p.pin));
}

// ---- time: SysTick 1 kHz for millis, TIM2 (32-bit) at 1 MHz for micros ----
static volatile uint32_t s_ms;
uint32_t millis() { return s_ms; }
uint32_t micros() { return TIM_CNT(TIM2_BASE); }
void delay_us(uint32_t us) { const uint32_t t = micros(); while (micros() - t < us) {} }
void delay(uint32_t ms) { const uint32_t t = micros(); while (micros() - t < ms * 1000u) wdt_pet(); }

// ---- watchdog: LSI 32 kHz, /128, reload 2047 -> 8.2 s ----
static bool s_wdt_on;
void wdt_start() {
  IWDG_KR = 0xCCCC; IWDG_KR = 0x5555;
  IWDG_PR = 5;
  IWDG_RLR = 2047;
  while (IWDG_SR & 7u) {}
  IWDG_KR = 0xAAAA;
  s_wdt_on = true;
}
void wdt_pet() { if (s_wdt_on) IWDG_KR = 0xAAAA; }

// ---- DIN MIDI ----
DinUart din;
static volatile uint8_t rx_buf[256], tx_buf[DIN_TX_CAP];
static volatile uint16_t rx_h, rx_t, tx_h, tx_t;
static bool s_tx_gpio;

void DinUart::begin(uint32_t baud) {
  USART_CR1(USART1_BASE) = 0;
  USART_BRR(USART1_BASE) = F_CPU / baud;
  GPIO_AFRL(GPIOC) = (GPIO_AFRL(GPIOC) & ~0x00FF0000u) | 0x00110000u;      // PC4, PC5 = AF1, no pulls
  GPIO_MODER(GPIOC) = (GPIO_MODER(GPIOC) & ~(0xFu << 8)) | (0xAu << 8);
  rx_h = rx_t = tx_h = tx_t = 0;
  USART_CR1(USART1_BASE) = (1u << 5) | (1u << 3) | (1u << 2) | 1u;      // RXNEIE TE RE UE
  NVIC_ISER = 1u << IRQ_USART1;
}
int DinUart::available() { return (rx_h - rx_t) & 255; }
int DinUart::read() {
  if (rx_h == rx_t) return -1;
  const uint8_t b = rx_buf[rx_t];
  rx_t = (rx_t + 1) & 255;
  return b;
}
int DinUart::availableForWrite() { return (int)((tx_t + DIN_TX_CAP - 1u - tx_h) % DIN_TX_CAP); }
size_t DinUart::write(uint8_t b) {
  if (s_tx_gpio) return 0;
  const uint16_t n = (tx_h + 1) % DIN_TX_CAP;
  while (n == tx_t) {                              // blocks while full, unless called with interrupts off
    uint32_t m; __asm volatile("mrs %0, primask" : "=r"(m));
    if (m) return 0;
  }
  tx_buf[tx_h] = b;
  tx_h = n;
  USART_CR1(USART1_BASE) |= 1u << 7;              // TXEIE
  return 1;
}
void DinUart::tx_enable(bool on) {
  s_tx_gpio = !on;
  pad_mode({GPIOC, 4}, on ? 2u : 1u);
}
void din_tx_level(bool hi) { pad_write({GPIOC, 4}, hi); }
bool din_rx_level() { return pad_read({GPIOC, 5}); }

extern "C" void USART1_IRQHandler(void) {
  const uint32_t isr = USART_ISR(USART1_BASE);
  if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) USART_ICR(USART1_BASE) = 0x0Eu;
  if (isr & USART_ISR_RXNE) {
    const uint8_t b = (uint8_t)USART_RDR(USART1_BASE);
    const uint16_t n = (rx_h + 1) & 255;
    if (n != rx_t) { rx_buf[rx_h] = b; rx_h = n; }
  }
  if ((isr & USART_ISR_TXE) && (USART_CR1(USART1_BASE) & (1u << 7))) {
    if (tx_h == tx_t) USART_CR1(USART1_BASE) &= ~(1u << 7);
    else { USART_TDR(USART1_BASE) = tx_buf[tx_t]; tx_t = (tx_t + 1) % DIN_TX_CAP; }
  }
}

// ---- USB MIDI ----
const usb_id_t usb_id = { 0x1209, 0x0303, 0x0150, "SuperOS", "SuperOS-303", "SOS303-V15" };
UsbMidi usb;
static volatile uint32_t urx[128];
static volatile uint8_t urx_h, urx_t;
extern "C" void usb_midi_rx(uint32_t p) {
  const uint8_t n = (urx_h + 1) & 127;
  if (n != urx_t) { urx[urx_h] = p; urx_h = n; }
}
extern "C" int usb_midi_rx_room(void) { return (urx_t - urx_h - 1) & 127; }
static int vbus() { return (GPIO_IDR(GPIOA) >> 8) & 1; }   // PA8, no pull
extern "C" void USB_UCPD1_2_IRQHandler(void) { usb_midi_poll(vbus()); }

bool UsbMidi::configured() { return usb_midi_configured(); }
bool UsbMidi::rx_pending() { return urx_h != urx_t; }
uint16_t UsbMidi::frame() { return usb_midi_frame(); }

void UsbMidi::send_raw(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3) {
  if (!usb_midi_configured()) return;
  const uint32_t p = (uint32_t)b0 | (uint32_t)b1 << 8 | (uint32_t)b2 << 16 | (uint32_t)b3 << 24;
  const uint32_t pm = irq_save();
  const uint32_t t0 = micros();                          // TIM2 counts with interrupts masked, s_ms does not
  while (!usb_midi_send(p) && usb_midi_configured()) {   // wait up to ~2 frames for room, then drop
    usb_midi_poll(vbus());
    if (pm == 0) { irq_restore(0); irq_save(); }
    if (micros() - t0 > 2000) break;
  }
  usb_midi_poll(vbus());
  irq_restore(pm);
}

void UsbMidi::sendRealTime(uint8_t type) {
  switch (type) {
  case 0xF8: case 0xF9: case 0xFA: case 0xFB: case 0xFC: case 0xFE: case 0xFF: send_raw(0x0F, type, 0, 0); break;
  default: break;
  }
}

void UsbMidi::sendSysEx(uint16_t length, const uint8_t *data, bool hasTerm) {
  if (hasTerm) {
    while (length > 3) { send_raw(0x04, data[0], data[1], data[2]); data += 3; length -= 3; }
    if (length == 3) send_raw(0x07, data[0], data[1], data[2]);
    else if (length == 2) send_raw(0x06, data[0], data[1], 0);
    else if (length == 1) send_raw(0x05, data[0], 0, 0);
    return;
  }
  if (length == 0) { send_raw(0x06, 0xF0, 0xF7, 0); return; }
  if (length == 1) { send_raw(0x07, 0xF0, data[0], 0xF7); return; }
  send_raw(0x04, 0xF0, data[0], data[1]); data += 2; length -= 2;
  while (length >= 3) { send_raw(0x04, data[0], data[1], data[2]); data += 3; length -= 3; }
  if (length == 2) send_raw(0x07, data[0], data[1], 0xF7);
  else if (length == 1) send_raw(0x06, data[0], 0xF7, 0);
  else send_raw(0x05, 0xF7, 0, 0);
}

void UsbMidi::sysex_byte(uint8_t b) {
  if (on_sysex && msg_sysex_len >= USB_MIDI_SYSEX_MAX) {
    on_sysex(msg_sysex, msg_sysex_len, 0);
    msg_sysex_len = 0;
  }
  if (msg_sysex_len < USB_MIDI_SYSEX_MAX) msg_sysex[msg_sysex_len++] = b;
}

bool UsbMidi::read() {
  if (urx_h == urx_t) return false;
  const uint32_t p = urx[urx_t];
  urx_t = (urx_t + 1) & 127;
  const uint8_t b0 = p, b1 = p >> 8, b2 = p >> 16, b3 = p >> 24;
  const uint8_t type1 = b0 & 0x0F, type2 = b1 & 0xF0;
  if (type1 >= 0x08 && type1 <= 0x0E) {
    if (type1 == 0x09 && type2 == 0x90) msg_type = b3 ? 0x90 : 0x80;
    else if (type1 << 4 == type2) msg_type = type2;
    else return false;
    msg_channel = (b1 & 0x0F) + 1; msg_data1 = b2; msg_data2 = b3;
    return true;
  }
  if (type1 == 0x02 || type1 == 0x03 || (type1 == 0x05 && type2 == 0x0F) || (type1 == 0x0F && b1 >= 0xF8)) {
    switch (b1) {
    case 0xF1: case 0xF2: case 0xF3: case 0xF6: case 0xF8: case 0xFA: case 0xFB: case 0xFC: case 0xFE: case 0xFF: break;
    default: return false;
    }
    msg_type = b1; msg_channel = 0; msg_data1 = b2; msg_data2 = b3;
    return true;
  }
  if (type1 == 0x04) { sysex_byte(b1); sysex_byte(b2); sysex_byte(b3); return false; }
  if (type1 >= 0x05 && type1 <= 0x07) {
    sysex_byte(b1);
    if (type1 >= 0x06) sysex_byte(b2);
    if (type1 == 0x07) sysex_byte(b3);
    const uint16_t len = msg_sysex_len;
    msg_data1 = len; msg_data2 = len >> 8; msg_sysex_len = 0; msg_type = 0xF0;
    if (on_sysex) on_sysex(msg_sysex, len, 1);
    return true;
  }
  if (type1 == 0x0F && msg_sysex_len > 0) sysex_byte(b1);
  return false;
}

// ---- LED refresh: TIM6 ----
static void (*s_led_isr)();
void led_timer_start(void (*isr)(), uint32_t hz) {
  RCC_APBENR1 |= 1u << 4;                         // TIM6EN
  TIM_CR1(TIM6_BASE) = 0;
  TIM_PSC(TIM6_BASE) = 63;                        // 1 MHz
  TIM_ARR(TIM6_BASE) = 1000000u / hz - 1u;
  TIM_EGR(TIM6_BASE) = 1;
  TIM_SR(TIM6_BASE) = 0;
  s_led_isr = isr;
  TIM_DIER(TIM6_BASE) = 1;
  TIM_CR1(TIM6_BASE) = 1;
  NVIC_ISER = 1u << IRQ_TIM6;
}
void led_timer_irq(bool on) { if (on) NVIC_ISER = 1u << IRQ_TIM6; else NVIC_ICER = 1u << IRQ_TIM6; }
extern "C" void TIM6_DAC_LPTIM1_IRQHandler(void) {
  TIM_SR(TIM6_BASE) = 0;
  if (s_led_isr) s_led_isr();
}

// ---- pin 18: TIM15_CH1 on PC1 ----
void filter_pwm(uint8_t duty7) {
  TIM15_CCR1 = duty7;
  pad_mode({GPIOC, 1}, 2u);
}
void pwm_cv_level(bool hi) {
  pad_write({GPIOC, 1}, hi);
  pad_mode({GPIOC, 1}, 1u);
}

// ---- reset paths ----
[[noreturn]] static void reset_with(uint32_t magic) {
  nv_flush_sync();
  __asm volatile("cpsid i" ::: "memory");
  USB_BCDR &= ~USB_BCDR_DPPU;                     // detach; the host must register the drop first
  const uint32_t t = micros();
  while (micros() - t < 30000u) wdt_pet();
  GPIO_BSRR(GPIOC) = 1u << 8;                     // buffers off
  *(volatile uint32_t *)RAM_KEEP = magic;
  SCB_AIRCR = 0x05FA0004u;
  for (;;) {}
}
void reboot() { reset_with(0); }
void reboot_sysex_boot() { reset_with(MAGIC_SYSEX_BOOT); }
void reboot_rom_dfu() { reset_with(MAGIC_ROM_DFU); }

// ---- boot ----
static void clocks() {
  RCC_CR |= RCC_CR_HSI48ON;
  for (uint32_t i = 0; !(RCC_CR & RCC_CR_HSI48RDY) && i < 200000u; i++) {}
  RCC_CCIPR2 &= ~RCC_CCIPR2_USBSEL_MASK;
  RCC_APBENR1 |= RCC_APBENR1_CRSEN;
  CRS_CR |= CRS_CR_AUTOTRIMEN | CRS_CR_CEN;
  FLASH_ACR = (1u << 9) | (1u << 8) | 2u;         // I-cache, prefetch, 2 wait states
  while ((FLASH_ACR & 7u) != 2u) {}
  RCC_PLLCFGR = 2u | (0u << 4) | (8u << 8) | (1u << 28) | (1u << 29);   // HSI16 x8 /2 = 64 MHz
  RCC_CR |= RCC_CR_PLLON;
  while (!(RCC_CR & RCC_CR_PLLRDY)) {}
  RCC_CFGR = (RCC_CFGR & ~7u) | 2u;
  while ((RCC_CFGR & (7u << 3)) != (2u << 3)) {}
}

// Every buffer input gets a defined level while ~OE (PC8, open drain) is high, then the buffers turn on.
// Inputs have no internal pulls: the 303 side is 5 V.
static void pins() {
  RCC_IOPENR |= 0xFu;
  RCC_APBENR1 |= RCC_APBENR1_PWREN | 1u /* TIM2 */;
  RCC_APBENR2 |= RCC_APBENR2_SYSCFGEN | RCC_APBENR2_USART1EN | RCC_APBENR2_TIM15EN;
  SYSCFG_CFGR1 |= SYSCFG_CFGR1_UCPD1_STROBE;      // PA9/PA10 as GPIO, not UCPD dead-battery pulls
  GPIO_OTYPER(GPIOC) |= 1u << 8;
  GPIO_BSRR(GPIOC) = 1u << 8;
  pad_mode({GPIOC, 8}, 1u);
  static const Pad outs[] = {
    pad::SELECT[0], pad::SELECT[1], pad::SELECT[2], pad::SELECT[3],
    pad::COLS[0], pad::COLS[1], pad::COLS[2], pad::COLS[3],
    pad::MODE[0], pad::MODE[1], pad::MODE[2], pad::MODE[3],
    pad::CV[0], pad::CV[1], pad::CV[2], pad::CV[3], pad::CV[4], pad::CV[5],
    pad::STROBE, pad::GATE, pad::ACCENT, pad::U5_SEL,
    {GPIOB, 1}, {GPIOB, 2}, {GPIOB, 10}, {GPIOA, 1}, {GPIOC, 2}, {GPIOC, 1},   // PE1 PE2 PE3 PF3 PI0, pin 18
  };
  for (const Pad &p : outs) { pad_write(p, false); pad_mode(p, 1u); }
  for (const Pad &p : pad::SELECT) pad_write(p, true);
  for (uint8_t i = 0; i < 4; ++i) { pad_mode(pad::STATUS[i], 0u); pad_mode(pad::ROWS[i], 0u); }
  pad_mode({GPIOA, 8}, 0u);                       // VBUS sense
  GPIO_BSRR(GPIOC) = 1u << (8 + 16);              // buffers on
  GPIO_AFRL(GPIOC) = (GPIO_AFRL(GPIOC) & ~0x000000F0u) | 0x00000020u;   // PC1 AF2 = TIM15_CH1 when selected
  TIM15_PSC = 3;                                  // 16 MHz count, TOP 127 -> 125 kHz
  TIM15_ARR = 127;
  TIM15_CCMR1 = 6u << 4 | 1u << 3;
  TIM15_CCER = 1u;
  TIM15_BDTR = 1u << 15;
  TIM15_EGR = 1u;
  TIM15_CR1 = 1u;
}

static bool s_usb_up;
extern "C" void SysTick_Handler(void) {
  ++s_ms;
  if (s_usb_up) usb_midi_poll(vbus());            // attach and detach follow VBUS
}

void setup();
void loop();
extern "C" int main(void) {
  clocks();
  RCC_APBENR1 |= 1u;
  TIM_PSC(TIM2_BASE) = 63; TIM_ARR(TIM2_BASE) = 0xFFFFFFFFu; TIM_EGR(TIM2_BASE) = 1; TIM_CR1(TIM2_BASE) = 1;
  for (int i = 0; i < 8; ++i) NVIC_IPR(i) = 0x80808080u;       // one priority for everything
  REG(0xE000ED20u) = (REG(0xE000ED20u) & 0x00FFFFFFu) | 0x80000000u;   // SysTick priority
  SYST_RVR = F_CPU / 1000u - 1u; SYST_CVR = 0; SYST_CSR = 7;
  __asm volatile("cpsie i" ::: "memory");
  delay_us(100000);                               // the 303's +5V333 DC-DC settles, as the bootloader
  pins();
  nv_init();
  RCC_APBENR1 |= RCC_APBENR1_USBEN;
  usb_midi_init();
  s_usb_up = true;
  NVIC_ISER = 1u << IRQ_USB;
  setup();
  for (;;) {
    loop();
    nv_poll();
  }
}

// A fault resets into the SysEx bootloader (reachable over USB, no buttons) with the faulting PC in RAM_KEEP + 4.
extern "C" void hard_fault_c(uint32_t *frame) {
  GPIO_BSRR(GPIOC) = 1u << 8;                     // buffers off
  ((volatile uint32_t *)RAM_KEEP)[1] = frame[6];
  ((volatile uint32_t *)RAM_KEEP)[0] = MAGIC_SYSEX_BOOT;
  SCB_AIRCR = 0x05FA0004u;
  for (;;) {}
}
extern "C" __attribute__((naked)) void HardFault_Handler(void) {
  __asm volatile("movs r0, #4\n mov r1, lr\n tst r0, r1\n beq 1f\n mrs r0, psp\n b hard_fault_c\n 1: mrs r0, msp\n b hard_fault_c");
}
