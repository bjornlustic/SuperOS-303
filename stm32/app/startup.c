/* v1.5 app vectors and C runtime start. The bootloader has already set VTOR and MSP; Reset_Handler sets them
 * again so a debugger start at the app works too. */
#include <stdint.h>
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
extern void (*__init_array_start[])(void), (*__init_array_end[])(void);
int main(void);
void Reset_Handler(void);
static void Default_Handler(void) { for (;;) {} }
void NMI_Handler(void) __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void) __attribute__((weak, alias("Default_Handler")));
void USB_UCPD1_2_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM6_DAC_LPTIM1_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void USART1_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));

__attribute__((section(".isr_vector"), used)) void (*const vectors[48])(void) = {
    (void (*)(void))&_estack, Reset_Handler, NMI_Handler, HardFault_Handler,
    [11] = Default_Handler, [14] = Default_Handler, [15] = SysTick_Handler,
    [16 + 0] = Default_Handler,
    [16 + 8] = USB_UCPD1_2_IRQHandler, [16 + 17] = TIM6_DAC_LPTIM1_IRQHandler, [16 + 27] = USART1_IRQHandler,
};

void Reset_Handler(void)
{
    __asm volatile("msr msp, %0" ::"r"(&_estack));
    *(volatile uint32_t *)0xE000ED08u = (uint32_t)vectors;
    for (uint32_t *s = &_sidata, *d = &_sdata; d < &_edata;) *d++ = *s++;
    for (uint32_t *d = &_sbss; d < &_ebss;) *d++ = 0;
    for (void (**f)(void) = __init_array_start; f < __init_array_end; f++) (*f)();
    main();
    for (;;) {}
}
