/* First code after power-on: copies variables into memory and calls main. */
#include "stm32g4xx.h"
extern uint32_t _data_load, _data, _data_end, _bss, _bss_end, _stack;
int main(void);
void Reset_Handler(void);
void NMI_Handler(void);
void HardFault_Handler(void);
void ADC1_2_IRQHandler(void);
void SysTick_Handler(void) { }

__attribute__((naked, noreturn)) void Reset_Handler(void) { __asm volatile("bl start\n b ."); }

__attribute__((used, noreturn)) void start(void)
{
    SCB->CPACR |= 0xFu << 20;                       /* switch on fractional arithmetic */
    __DSB(); __ISB();
    volatile uint32_t *from = &_data_load, *to = &_data;
    while (to < &_data_end) *to++ = *from++;
    for (to = &_bss; to < &_bss_end; ) *to++ = 0;
    main();
    for (;;) { }
}

#define ALL (16 + 102)
__attribute__((section(".vectors"), used)) void (*const vectors[ALL])(void) = {
    (void (*)(void))&_stack, Reset_Handler, NMI_Handler,
    HardFault_Handler, HardFault_Handler, HardFault_Handler, HardFault_Handler,
    [15] = SysTick_Handler,
    [16 + ADC1_2_IRQn] = ADC1_2_IRQHandler,
};

/* The compiler may turn loops into calls to these */
void *memcpy(void *to, const void *from, __SIZE_TYPE__ n) { volatile uint8_t *d = to; const uint8_t *s = from; while (n--) *d++ = *s++; return to; }
void *memset(void *to, int v, __SIZE_TYPE__ n) { volatile uint8_t *d = to; while (n--) *d++ = (uint8_t)v; return to; }
