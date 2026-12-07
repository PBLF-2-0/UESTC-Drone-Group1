// delay.c：毫秒等待交给 uC/OS-II，微秒延时使用 DWT，不重配置 SysTick。
#include "delay.h"
#include "microtime.h"
#include "ucos_ii.h"
volatile uint32_t g_delay_errors;
void Delay_Init(void) { microtime_init(); }
void Delay_us(uint32_t us)
{
    while (us) {
        uint32_t part=us>10000u ? 10000u : us;
        if (!microtime_delay_us(part)) { ++g_delay_errors; return; }
        us-=part;
    }
}
void Delay_ms(uint32_t ms)
{
    if (OSRunning && !OSIntNesting) {
        while (ms) {
            uint16_t part=ms>60000u ? 60000u : (uint16_t)ms;
            OSTimeDly(part); /* 工程节拍固定为 1ms。 */
            ms-=part;
        }
    } else {
        /* 仅允许启动前短等待；ISR 不允许毫秒级忙等。 */
        if (OSIntNesting) { ++g_delay_errors; return; }
        while (ms--) Delay_us(1000);
    }
}
