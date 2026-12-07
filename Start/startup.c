#include <stdint.h>
#include "app.h"
extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
extern int main(void);
extern void OS_CPU_PendSVHandler(void);
extern void OS_CPU_SysTickHandler(void);
void Reset_Handler(void);
/* Fault handlers pass the stacked frame (r0 r1 r2 r3 r12 lr pc xpsr, from MSP
 * or PSP by EXC_RETURN bit 2) and exception number to app_fault_entry. */
void app_fault_entry(const uint32_t *frame, uint32_t exception);
__attribute__((weak)) void app_fault_entry(const uint32_t *frame, uint32_t exception)
{
    (void)frame;
    app_panic(exception == 3u ? 0xf003u : 0xf001u);
}
__attribute__((naked)) static void Default_Handler(void)
{
    __asm volatile ("tst lr, #4\n ite eq\n mrseq r0, msp\n mrsne r0, psp\n mrs r1, ipsr\n b app_fault_entry\n");
}
__attribute__((naked)) static void HardFault_Handler(void)
{
    __asm volatile ("tst lr, #4\n ite eq\n mrseq r0, msp\n mrsne r0, psp\n mrs r1, ipsr\n b app_fault_entry\n");
}
void TIM2_IRQHandler(void) __attribute__((weak,alias("Default_Handler")));
void USART1_IRQHandler(void) __attribute__((weak,alias("Default_Handler")));
void USART2_IRQHandler(void) __attribute__((weak,alias("Default_Handler")));
void USART6_IRQHandler(void) __attribute__((weak,alias("Default_Handler")));
void DMA2_Stream2_IRQHandler(void) __attribute__((weak,alias("Default_Handler")));
void DMA2_Stream7_IRQHandler(void) __attribute__((weak,alias("Default_Handler")));
void EXTI2_IRQHandler(void) __attribute__((weak,alias("Default_Handler")));
void EXTI4_IRQHandler(void) __attribute__((weak,alias("Default_Handler")));
void DMA2_Stream0_IRQHandler(void) __attribute__((weak,alias("Default_Handler")));
void ADC_IRQHandler(void) __attribute__((weak,alias("Default_Handler")));
typedef void (*handler_t)(void);
__attribute__((section(".isr_vector"), used, aligned(512)))
const handler_t vectors[101] = {
    [0] = (handler_t)&_estack,
    [1] = Reset_Handler,
    [2] = Default_Handler,
    [3] = HardFault_Handler,
    [4] = Default_Handler, [5] = Default_Handler, [6] = Default_Handler,
    [11] = Default_Handler, [12] = Default_Handler,
    [14] = OS_CPU_PendSVHandler,
    [15] = OS_CPU_SysTickHandler,
    [16 ... 23] = Default_Handler,
    [24] = EXTI2_IRQHandler,
    [25] = Default_Handler,
    [26] = EXTI4_IRQHandler,
    [27 ... 33] = Default_Handler,
    [34] = ADC_IRQHandler,
    [35 ... 43] = Default_Handler,
    [44] = TIM2_IRQHandler,
    [45 ... 52] = Default_Handler,
    [53] = USART1_IRQHandler,
    [54] = USART2_IRQHandler,
    [55 ... 71] = Default_Handler,
    [72] = DMA2_Stream0_IRQHandler,
    [73] = Default_Handler,
    [74] = DMA2_Stream2_IRQHandler,
    [75 ... 85] = Default_Handler,
    [86] = DMA2_Stream7_IRQHandler,
    [87] = USART6_IRQHandler,
    [88 ... 100] = Default_Handler
};
void Reset_Handler(void)
{
#if defined(__GNUC__) && defined(__ARM_FP) && (__ARM_FP & 4)
    /* Enable the Cortex-M4F before the uC/OS-II port initializes FP context. */
    *(volatile uint32_t *)0xe000ed88u |= 0xfu << 20;
    *(volatile uint32_t *)0xe000ef34u |= 3u << 30;
    __asm volatile ("dsb\n isb" ::: "memory");
#endif
    uint32_t *src = &_sidata;
    for (uint32_t *dst = &_sdata; dst < &_edata;) { *dst++ = *src++; }
    for (uint32_t *dst = &_sbss; dst < &_ebss;) { *dst++ = 0u; }
    *(volatile uint32_t *)0xe000ed08u = (uint32_t)vectors;
    (void)main();
    for (;;) { }
}
