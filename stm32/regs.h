/* STM32G0B1 registers used by the v1.5 bootloader and app (addresses and bits per ST's stm32g0b1xx.h). */
#ifndef REGS_H
#define REGS_H
#include <stdint.h>

#define REG(a) (*(volatile uint32_t *)(a))

/* RCC */
#define RCC_BASE      0x40021000u
#define RCC_CR        REG(RCC_BASE + 0x00)
#define RCC_CFGR      REG(RCC_BASE + 0x08)
#define RCC_PLLCFGR   REG(RCC_BASE + 0x0C)
#define RCC_IOPENR    REG(RCC_BASE + 0x34)
#define RCC_APBENR1   REG(RCC_BASE + 0x3C)
#define RCC_APBENR2   REG(RCC_BASE + 0x40)
#define RCC_CCIPR2    REG(RCC_BASE + 0x58)
#define RCC_CR_HSI48ON  (1u << 22)
#define RCC_CR_HSI48RDY (1u << 23)
#define RCC_CR_PLLON   (1u << 24)
#define RCC_CR_PLLRDY  (1u << 25)
#define RCC_CCIPR2_USBSEL_MASK (3u << 12)    /* 0 = HSI48 */
#define RCC_APBENR1_USBEN  (1u << 13)
#define RCC_APBENR1_CRSEN  (1u << 16)
#define RCC_APBENR1_PWREN  (1u << 28)
#define RCC_APBENR2_SYSCFGEN (1u << 0)
#define RCC_APBENR2_USART1EN (1u << 14)
#define RCC_APBENR2_TIM15EN  (1u << 16)

/* CRS: SYNCSRC resets to USB SOF, so only CR is written */
#define CRS_CR        REG(0x40006C00u)
#define CRS_CR_CEN        (1u << 5)
#define CRS_CR_AUTOTRIMEN (1u << 6)

/* PWR */
#define PWR_CR2       REG(0x40007004u)
#define PWR_CR2_USV   (1u << 10)

/* GPIO */
#define GPIOA 0x50000000u
#define GPIOB 0x50000400u
#define GPIOC 0x50000800u
#define GPIOD 0x50000C00u
#define GPIO_MODER(p)  REG((p) + 0x00)
#define GPIO_OTYPER(p) REG((p) + 0x04)
#define GPIO_PUPDR(p)  REG((p) + 0x0C)
#define GPIO_IDR(p)    REG((p) + 0x10)
#define GPIO_ODR(p)    REG((p) + 0x14)
#define GPIO_BSRR(p)   REG((p) + 0x18)
#define GPIO_AFRL(p)   REG((p) + 0x20)

/* FLASH */
#define FLASH_ACR     REG(0x40022000u)

/* USART1 */
#define USART1_BASE   0x40013800u
#define USART_CR1(b)  REG((b) + 0x00)
#define USART_BRR(b)  REG((b) + 0x0C)
#define USART_ISR(b)  REG((b) + 0x1C)
#define USART_ICR(b)  REG((b) + 0x20)
#define USART_RDR(b)  REG((b) + 0x24)
#define USART_TDR(b)  REG((b) + 0x28)
#define USART_ISR_ORE  (1u << 3)
#define USART_ISR_RXNE (1u << 5)
#define USART_ISR_TXE  (1u << 7)

/* TIM15 */
#define TIM15_BASE    0x40014000u
#define TIM15_CR1     REG(TIM15_BASE + 0x00)
#define TIM15_EGR     REG(TIM15_BASE + 0x14)
#define TIM15_CCMR1   REG(TIM15_BASE + 0x18)
#define TIM15_CCER    REG(TIM15_BASE + 0x20)
#define TIM15_PSC     REG(TIM15_BASE + 0x28)
#define TIM15_ARR     REG(TIM15_BASE + 0x2C)
#define TIM15_CCR1    REG(TIM15_BASE + 0x34)
#define TIM15_BDTR    REG(TIM15_BASE + 0x44)

/* USB DRD FS (32-bit register and PMA access on G0) */
#define USB_BASE      0x40005C00u
#define USB_CHEP(n)   REG(USB_BASE + 4u * (n))
#define USB_CNTR      REG(USB_BASE + 0x40)
#define USB_ISTR      REG(USB_BASE + 0x44)
#define USB_DADDR     REG(USB_BASE + 0x4C)
#define USB_BCDR      REG(USB_BASE + 0x58)
#define USB_PMA       0x40009800u
#define USB_CNTR_FRES (1u << 0)
#define USB_CNTR_RESETM (1u << 10)
#define USB_CNTR_CTRM (1u << 15)
#define USB_ISTR_CTR  (1u << 15)
#define USB_ISTR_RESET (1u << 10)
#define USB_BCDR_DPPU (1u << 15)
#define USB_DADDR_EF  (1u << 7)
/* CHEPnR fields */
#define EP_EA        0x000Fu
#define EP_STATTX    0x0030u
#define EP_DTOGTX    0x0040u
#define EP_VTTX      0x0080u
#define EP_KIND      0x0100u
#define EP_UTYPE     0x0600u
#define EP_SETUP     0x0800u
#define EP_STATRX    0x3000u
#define EP_DTOGRX    0x4000u
#define EP_VTRX      0x8000u
#define EP_TYPE_BULK    0x0000u
#define EP_TYPE_CONTROL 0x0200u
#define EP_TX_STALL  0x0010u
#define EP_TX_NAK    0x0020u
#define EP_TX_VALID  0x0030u
#define EP_RX_STALL  0x1000u
#define EP_RX_NAK    0x2000u
#define EP_RX_VALID  0x3000u

/* SYSCFG */
#define SYSCFG_CFGR1  REG(0x40010000u)
#define SYSCFG_CFGR1_UCPD1_STROBE (1u << 9)

/* RCC resets, GPIO high AF, FLASH program/erase (RM0444 3.7) */
#define RCC_IOPRSTR   REG(RCC_BASE + 0x24)
#define RCC_APBRSTR1  REG(RCC_BASE + 0x2C)
#define RCC_APBRSTR2  REG(RCC_BASE + 0x30)
#define GPIO_AFRH(p)   REG((p) + 0x24)
#define FLASH_KEYR    REG(0x40022008u)
#define FLASH_SR      REG(0x40022010u)
#define FLASH_CR      REG(0x40022014u)
#define FLASH_OPTR    REG(0x40022020u)
#define FLASH_KEY1    0x45670123u
#define FLASH_KEY2    0xCDEF89ABu
#define FLASH_SR_ERRORS 0x0000C3FAu     /* OPERR PROGERR WRPERR PGAERR SIZERR PGSERR MISSERR FASTERR RDERR OPTVERR */
#define FLASH_SR_BSY1   (1u << 16)
#define FLASH_SR_BSY2   (1u << 17)
#define FLASH_SR_CFGBSY (1u << 18)
#define FLASH_CR_PG     (1u << 0)
#define FLASH_CR_PER    (1u << 1)
#define FLASH_CR_PNB_POS 3
#define FLASH_CR_BKER   (1u << 13)
#define FLASH_CR_STRT   (1u << 16)
#define FLASH_CR_LOCK   (1u << 31)
#define USB_FNR       REG(USB_BASE + 0x48)
#define USART_ISR_FE   (1u << 1)
#define USART_ISR_NE   (1u << 2)

/* flash layout shared by the bootloader, the app and tools/makesyx_stm32.py */
#define FLASH_ORIGIN    0x08000000u
#define BOOT_SIZE       0x4000u                     /* bootloader: 16 KB at the reset vector */
#define APP_BASE        (FLASH_ORIGIN + BOOT_SIZE)  /* 0x08004000, SysEx page 0 */
#define TRAILER_ADDR    0x0803F800u                 /* last 2 KB page of bank 1: magic, length, CRC32 */
#define APP_LIMIT       TRAILER_ADDR                /* app code ends below the trailer */
#define BANK2_BASE      0x08040000u                 /* storage only; the bootloader never touches it */
#define FLASH_PAGE      2048u
#define TRAILER_MAGIC   0x33303353u                 /* "S303" little-endian */
#define RAM_KEEP        (0x20000000u + 0x24000u - 16u)   /* last 16 bytes of SRAM survive a reset */
#define MAGIC_ROM_DFU   0xDF0303DFu                 /* Reset_Handler jumps to the ST ROM bootloader */
#define MAGIC_SYSEX_BOOT 0xB7B7B7B7u                /* bootloader stays resident (app SysEx 0x4A) */

/* SysTick, SCB */
#define SYST_CSR      REG(0xE000E010u)
#define SYST_RVR      REG(0xE000E014u)
#define SYST_CVR      REG(0xE000E018u)
#define SCB_VTOR      REG(0xE000ED08u)
#define SCB_AIRCR     REG(0xE000ED0Cu)

#endif
