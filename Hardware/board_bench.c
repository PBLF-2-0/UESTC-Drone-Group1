#include "board_clock.h"
#include "board_bench.h"
#include "power_adc.h"
#include "reg.h"
#include "status_ui.h"
#include "ucos_ii.h"

#define RCC_AHB1ENR MMIO32(0x40023830u)
#define RCC_APB1ENR MMIO32(0x40023840u)
#define RCC_APB2ENR MMIO32(0x40023844u)
#define GPIOA_MODER MMIO32(0x40020000u)
#define GPIOA_OTYPER MMIO32(0x40020004u)
#define GPIOA_SPEED MMIO32(0x40020008u)
#define GPIOA_PUPDR MMIO32(0x4002000cu)
#define GPIOA_AF(pin) MMIO32(0x40020020u + ((pin) / 8u) * 4u)

#define TIM1(offset) MMIO32(0x40010000u + (offset))
#define TIM4(offset) MMIO32(0x40000800u + (offset))
#define TIM5(offset) MMIO32(0x40000c00u + (offset))

#define RGB_DMA_HISR MMIO32(0x40026404u)
#define RGB_DMA_HIFCR MMIO32(0x4002640cu)
#define RGB_DMA_CR MMIO32(0x40026470u)
#define RGB_DMA_NDTR MMIO32(0x40026474u)
#define RGB_DMA_PAR MMIO32(0x40026478u)
#define RGB_DMA_M0AR MMIO32(0x4002647cu)
#define RGB_DMA_FCR MMIO32(0x40026484u)

#define USART2_SR MMIO32(0x40004400u)
#define USART2_DR MMIO32(0x40004404u)
#define USART2_BRR MMIO32(0x40004408u)
#define USART2_CR1 MMIO32(0x4000440cu)


enum {
    TIM_CR1 = 0, TIM_CR2 = 4, TIM_SMCR = 8, TIM_DIER = 0x0c,
    TIM_EGR = 0x14, TIM_CCMR1 = 0x18, TIM_CCMR2 = 0x1c, TIM_CCER = 0x20,
    TIM_PSC = 0x28, TIM_ARR = 0x2c, TIM_CCR1 = 0x34, TIM_CCR4 = 0x40, TIM_BDTR = 0x44,
    TIM_ENABLE = 1u, TIM_ONE_PULSE = 1u << 3, TIM_UPDATE = 1u, TIM_PWM1 = 6u, TIM_PWM2 = 7u,
    RGB_DMA_TC = 1u << 5, RGB_DMA_ERROR = (1u << 3) | (1u << 2) | 1u,
    RGB_DMA_FLAGS = RGB_DMA_TC | RGB_DMA_ERROR | (1u << 4),
    /* WS2812 bit on TIM1 (APB2 timer clock 84 MHz). The 16 MHz build's
     * proven waveform is kept, not re-centred: slot 19 ticks = 1.1875 us,
     * 0 high 0.3125 us, 1 high 0.875 us. At 84 MHz: slot 100 = 1.190 us,
     * 0 high 26 = 0.310 us, 1 high 74 = 0.881 us (all within 1 %). */
    RGB_LED_COUNT = 8, RGB_COLOR_COUNT = 3, RGB_SLOT_COUNT = 100,
    RGB_ZERO_HIGH = 26, RGB_ONE_HIGH = 74, RGB_RESET_SLOTS = 200,
    RGB_DARK_LEVEL = 2, RGB_INDOOR_LEVEL = 4, RGB_MAX_LEVEL = 12,
    RGB_TEST_MIN_LEVEL = 6, RGB_TEST_MS = 3000,
    LIGHT_WINDOW_SAMPLES = 20, /* About 160 ms at the DMA publication rate. */
    BUZZER_PERIOD_US = 250, BUZZER_GATE_US = 50050, BUZZER_TICK_US = 10, BUZZER_MAX_MS = 650,
    VCP_BAUD = 115200, VCP_RXNE = 1u << 5, VCP_TXE = 1u << 7
};

STATIC_ASSERT(BOARD_TIMCLK2_HZ == 84000000u && BOARD_TIMCLK1_HZ == 84000000u && BOARD_PCLK1_HZ == 42000000u,
              board_bench_timer_clock);
STATIC_ASSERT(BUZZER_GATE_US % BUZZER_PERIOD_US < BUZZER_PERIOD_US / 2u,
              buzzer_gate_ends_low);
/* A tone of n ms gates n * 1000 + 50 us: whole periods plus 50 us, so every
 * length ends in a low half-cycle like the 50 ms tone. 10 us ticks keep the
 * longest tone (650 ms) inside the 16-bit TIM4 counter. */
STATIC_ASSERT((BUZZER_MAX_MS * 1000u + 50u) / BUZZER_TICK_US <= 65536u, buzzer_tone_fits_tim4);
STATIC_ASSERT(1000u % BUZZER_PERIOD_US == 0u && 50u % BUZZER_TICK_US == 0u, buzzer_tone_ends_low);

volatile struct board_bench_observation g_board_bench;
static uint16_t rgb_slots[RGB_LED_COUNT * RGB_COLOR_COUNT * 8 + RGB_RESET_SLOTS];
static unsigned rgb_wait_cycles, rgb_sent_level, rgb_sent_pattern;
static unsigned indicator_sent;
static bool indicators_enabled;
static uint8_t motor_mask;
static uint16_t motor_throttle;
static volatile uint8_t motor_light; /* enum ui_light; 0 the throttle colour */
static uint32_t light_sent;          /* status colour of the last frame */
static volatile uint8_t status_lamp1, status_lamp6; /* enum ui_lamp; 0 off (RGB1 RX, RGB6 BT) */
static uint32_t lamp1_sent, lamp6_sent;
static volatile uint8_t status_lamp7, status_lamp8; /* enum ui_lamp; 0 off (RGB7 craft, RGB8 SWD) */
static uint32_t lamp7_sent, lamp8_sent;
static bool rgb_enabled;
static unsigned light_sum, light_count;
static unsigned light_level = RGB_INDOOR_LEVEL;
static unsigned light_level_candidate = RGB_INDOOR_LEVEL;
static uint32_t light_sequence, power_sequence;
static volatile uint8_t led_brightness, led_indicators = 7u, led_test;
static volatile uint16_t buzzer_ms; /* length of the requested tone, 0: 50 ms */
static volatile uint32_t led_test_until;
static const uint8_t fixed_level[4] = {0, 2, 6, 16}; /* index 0: automatic */
static const char vcp_reply[] = "PONG\r\n";
static unsigned vcp_reply_offset = sizeof vcp_reply - 1u;

static void gpio_alternate(unsigned pin, unsigned af, unsigned pull)
{
    const unsigned shift = pin * 2u;
    const unsigned af_shift = (pin % 8u) * 4u;
    GPIOA_OTYPER &= ~(1u << pin);
    GPIOA_SPEED = (GPIOA_SPEED & ~(3u << shift)) | (2u << shift);
    GPIOA_PUPDR = (GPIOA_PUPDR & ~(3u << shift)) | (pull << shift);
    GPIOA_AF(pin) = (GPIOA_AF(pin) & ~(15u << af_shift)) | (af << af_shift);
    GPIOA_MODER = (GPIOA_MODER & ~(3u << shift)) | (2u << shift);
}

static uint32_t throttle_color(unsigned command, unsigned brightness)
{
    static const uint8_t colors[][3] = {
        {0, 0, 255}, {0, 224, 216}, {255, 200, 0}, {255, 0, 0}
    };
    if (command < 48u) return 0;
    if (command > 2047u) command = 2047u;
    const unsigned denominator = 1999u * 255u;
    const unsigned position = (command - 48u) * 3u;
    unsigned stop = position / 1999u;
    unsigned weight = position % 1999u;
    if (stop == 3u) { stop = 2u; weight = 1999u; }
    uint32_t out = 0;
    for (unsigned channel = 0; channel < 3; ++channel) {
        const unsigned scaled = colors[stop][channel] * (1999u - weight) +
                                colors[stop + 1u][channel] * weight;
        out = (out << 8) | ((scaled * brightness + denominator / 2u) / denominator);
    }
    return out;
}

static void rgb_send(unsigned level, unsigned pattern, unsigned indicator, unsigned testing)
{
    const unsigned test_level = indicator > RGB_TEST_MIN_LEVEL ? indicator : RGB_TEST_MIN_LEVEL;
    /* Datasheet RGB order, most-significant bit first. Leave the tail at zero duty. */
    /* The four motor LEDs are the 2x2 group on the outer side of the 3x2 block
     * (RGB2/3/4/5), laid out like the motors after the PCB's 180 degree mounting
     * rotation. RGB1/RGB6 (inner column) are reserved: dark except in the LED test. */
    static const uint8_t motor_for_led[6] = {0xff, 0, 2, 3, 1, 0xff};
    const uint32_t throttle_rgb = throttle_color(motor_throttle, indicator);
    unsigned slot = 0;
    for (unsigned led = 0; led < RGB_LED_COUNT; ++led) {
        const unsigned lit_channel = pattern == 0u ? led % RGB_COLOR_COUNT : pattern - 1u;
        const unsigned motor = led < 6u ? motor_for_led[led] : 0xffu;
        uint32_t packed = 0;
        for (unsigned channel = 0; channel < RGB_COLOR_COUNT; ++channel) {
            unsigned value = channel == lit_channel ? level : 0u;
            if (motor < 4u && indicators_enabled && motor_light != UI_LIGHT_THROTTLE)
                value = (led_indicators & 1u) ? (light_sent >> (16u - 8u * channel)) & 255u : 0u;
            else if (motor < 4u && indicators_enabled)
                value = (led_indicators & 1u) && (motor_mask & (1u << motor)) ?
                        (throttle_rgb >> (16u - 8u * channel)) & 255u : 0u;
            /* v3.5: RGB1 (led 0 = SBUS RX link) and RGB6 (led 5 = HC-05 BT link).
             * Dark (0) when UI_LAMP_OFF (default); LED test overrides. */
            if (led == 0u && indicators_enabled)
                value = (lamp1_sent >> (16u - 8u * channel)) & 255u;
            else if (led == 5u && indicators_enabled)
                value = (lamp6_sent >> (16u - 8u * channel)) & 255u;
            /* v3.5 Step 8 Lift off: RGB7 (led 6 = craft self-check) and RGB8 (led 7 = SWD
             * switch). Dark (0) when UI_LAMP_OFF (steps 1-7 or disabled); LED test overrides. */
            if (led == 6u && indicators_enabled)
                value = (lamp7_sent >> (16u - 8u * channel)) & 255u;
            else if (led == 7u && indicators_enabled)
                value = (lamp8_sent >> (16u - 8u * channel)) & 255u;
            if (testing) value = channel == testing - 1u ? test_level : 0u;
            packed = (packed << 8) | value;
            for (unsigned bit = 0x80u; bit != 0u; bit >>= 1)
                rgb_slots[slot++] = (value & bit) ? RGB_ONE_HIGH : RGB_ZERO_HIGH;
        }
        if (led == 6u) g_board_bench.rgb7_color = packed;
        if (led == 7u) g_board_bench.rgb8_color = packed;
        if (motor < 4u) g_board_bench.motor_rgb[motor] = packed;
    }
    TIM1(TIM_CR1) = 0u;
    TIM1(TIM_DIER) = 0u;
    TIM1(TIM_CCR4) = 0u;
    TIM1(TIM_EGR) = TIM_UPDATE;
    TIM1(TIM_CCR4) = rgb_slots[0];
    RGB_DMA_HIFCR = RGB_DMA_FLAGS;
    RGB_DMA_PAR = 0x40010040u;
    RGB_DMA_M0AR = (uint32_t)(uintptr_t)&rgb_slots[1];
    RGB_DMA_NDTR = sizeof rgb_slots / sizeof rgb_slots[0] - 1u;
    RGB_DMA_FCR = 0u;
    /* Channel 6, memory to peripheral, increment memory, 16-bit transfers. */
    RGB_DMA_CR = (6u << 25) | (1u << 13) | (1u << 11) | (1u << 10) | (1u << 6) | 1u;
    TIM1(TIM_DIER) = 1u << 12; /* CC4DE, with requests issued on update. */
    rgb_wait_cycles = 0u;
    rgb_sent_level = level;
    rgb_sent_pattern = pattern;
    indicator_sent = indicator;
    g_board_bench.rgb_result = BOARD_RGB_SENDING;
    TIM1(TIM_CR1) = TIM_ENABLE;
}

static void rgb_poll(void)
{
    static bool retry_used;
    if (g_board_bench.rgb_result == BOARD_RGB_SENDING) {
        const uint32_t flags = RGB_DMA_HISR;
        if (!(flags & (RGB_DMA_TC | RGB_DMA_ERROR)) && ++rgb_wait_cycles < 3u) return;
        TIM1(TIM_CR1) = 0u;
        TIM1(TIM_DIER) = 0u;
        RGB_DMA_CR &= ~1u;
        TIM1(TIM_CCR4) = 0u;
        TIM1(TIM_EGR) = TIM_UPDATE;
        RGB_DMA_HIFCR = RGB_DMA_FLAGS;
        if (!(flags & RGB_DMA_TC) || (flags & RGB_DMA_ERROR)) {
            g_board_bench.rgb_result = BOARD_RGB_ERROR;
            ++g_board_bench.rgb_errors;
            return; /* Allow a full low/reset interval before a retry. */
        } else {
            g_board_bench.rgb_result = BOARD_RGB_OK;
            g_board_bench.rgb_level = rgb_sent_level;
            ++g_board_bench.rgb_frames;
        }
    }

    if (RGB_DMA_CR & 1u) return; /* Wait for hardware to release the stream. */
    const uint32_t request = g_board_bench.rgb_request;
    g_board_bench.rgb_request = 0u;
    const bool explicit_request = request == BOARD_RGB_TEST_REQUEST || request == BOARD_RGB_CLEAR_REQUEST;
    if (explicit_request) rgb_enabled = request == BOARD_RGB_TEST_REQUEST;
    if (led_test && (int32_t)(OSTimeGet() - led_test_until) >= 0) led_test = 0u;
    const unsigned automatic = g_board_bench.rgb_dim ? (light_level + 1u) / 2u : light_level;
    const unsigned brightness = led_brightness ? fixed_level[led_brightness & 3u] : automatic;
    const unsigned testing = led_test;
    const unsigned level = rgb_enabled ? brightness : 0u;
    const unsigned pattern = rgb_enabled ? g_board_bench.rgb_pattern : 0u;
    static uint8_t sent_mask, sent_indicators, sent_test, sent_light;
    static uint16_t sent_throttle;
    static unsigned throttle_polls;
    const unsigned indicator = indicators_enabled ? brightness : 0u;
    const uint32_t now = OSTimeGet();
    /* Status colour of motor LEDs, inner link LEDs (RGB1/RGB6) and top-right Lift off LEDs (RGB7/RGB8). */
    const uint8_t light = motor_light;
    const uint32_t light_rgb = light != UI_LIGHT_THROTTLE ? ui_light_rgb((enum ui_light)light, indicator, now) : 0u;
    const uint32_t rgb1_now = ui_lamp_rgb((enum ui_lamp)status_lamp1, indicator, now);
    const uint32_t rgb6_now = ui_lamp_rgb((enum ui_lamp)status_lamp6, indicator, now);
    const uint32_t rgb7_now = ui_lamp_rgb((enum ui_lamp)status_lamp7, indicator, now);
    const uint32_t rgb8_now = ui_lamp_rgb((enum ui_lamp)status_lamp8, indicator, now);
    /* A running motor changes its command every control tick; its LED colour only
     * needs about 10 Hz. Mask and status changes still go out at once. */
    const bool throttle_only = sent_throttle != motor_throttle && sent_mask == motor_mask;
    if (throttle_only && throttle_polls < 20u) ++throttle_polls;
    const bool changed = g_board_bench.rgb_result == BOARD_RGB_IDLE || explicit_request ||
        sent_mask != motor_mask || (throttle_only && throttle_polls >= 20u) ||
        level != rgb_sent_level || pattern != rgb_sent_pattern || indicator != indicator_sent ||
        sent_indicators != led_indicators || sent_test != testing || light_rgb != light_sent ||
        light != sent_light || rgb1_now != lamp1_sent || rgb6_now != lamp6_sent ||
        rgb7_now != lamp7_sent || rgb8_now != lamp8_sent;
    if (changed || (g_board_bench.rgb_result == BOARD_RGB_ERROR && !retry_used)) {
        retry_used = !changed;
        sent_mask = motor_mask;
        sent_throttle = motor_throttle;
        throttle_polls = 0;
        sent_indicators = led_indicators;
        sent_test = (uint8_t)testing;
        sent_light = light;
        light_sent = light_rgb;
        lamp1_sent = rgb1_now;
        lamp6_sent = rgb6_now;
        lamp7_sent = rgb7_now;
        lamp8_sent = rgb8_now;
        rgb_send(level, pattern, indicator, testing);
    }
}

void board_bench_leds_enable(void)
{
    indicators_enabled = true;
}

void board_bench_motor_throttle(uint8_t mask, uint16_t command)
{
    motor_mask = mask;
    motor_throttle = command;
}

void board_bench_motor_light(uint8_t light)
{
    motor_light = light < UI_LIGHT_COUNT ? light : UI_LIGHT_THROTTLE;
}

void board_bench_status_lights(uint8_t rgb7_lamp, uint8_t rgb8_lamp)
{
    status_lamp7 = rgb7_lamp < UI_LAMP_COUNT ? rgb7_lamp : UI_LAMP_OFF;
    status_lamp8 = rgb8_lamp < UI_LAMP_COUNT ? rgb8_lamp : UI_LAMP_OFF;
}

void board_bench_link_lights(uint8_t rgb1_lamp, uint8_t rgb6_lamp)
{
    status_lamp1 = rgb1_lamp < UI_LAMP_COUNT ? rgb1_lamp : UI_LAMP_OFF;
    status_lamp6 = rgb6_lamp < UI_LAMP_COUNT ? rgb6_lamp : UI_LAMP_OFF;
}

void board_bench_led_config(uint8_t brightness, uint8_t indicators)
{
    led_brightness = brightness <= 3u ? brightness : 0u;
    led_indicators = indicators & 7u;
}

void board_bench_led_test(uint8_t colour, uint32_t now)
{
    led_test_until = now + RGB_TEST_MS;
    led_test = colour <= 3u ? colour : 0u;
}

uint8_t board_bench_led_testing(void) { return led_test; }

unsigned board_bench_led_level(void) { return indicator_sent; }

bool board_bench_tone(uint16_t ms)
{
    if (g_board_bench.buzzer_state == BOARD_BUZZER_RUNNING || g_board_bench.buzzer_request) return false;
    buzzer_ms = ms < 1u ? 1u : ms > BUZZER_MAX_MS ? BUZZER_MAX_MS : ms;
    g_board_bench.buzzer_state = BOARD_BUZZER_IDLE;
    g_board_bench.buzzer_request = BOARD_BUZZER_REQUEST;
    return true;
}

bool board_bench_beep(void) { return board_bench_tone(50u); }

static void light_sample(uint16_t raw)
{
    light_sum += raw;
    if (++light_count != LIGHT_WINDOW_SAMPLES) return;
    const unsigned average = (light_sum + LIGHT_WINDOW_SAMPLES / 2u) / LIGHT_WINDOW_SAMPLES;
    g_board_bench.light_adc = average;
    light_sum = 0u;
    light_count = 0u;

    /* At the bench 3–5 codes were typical in dim indoor light. */
    unsigned level = average < 2u ? RGB_DARK_LEVEL : RGB_INDOOR_LEVEL + (average - 1u) / 8u;
    if (level > RGB_MAX_LEVEL) level = RGB_MAX_LEVEL;
    if (level == light_level_candidate) light_level = level;
    light_level_candidate = level;
}

static void analog_poll(void)
{
    power_adc_service();
    struct power_adc_snapshot sample;
    power_adc_snapshot(&sample);
    if (sample.sequence!=light_sequence) {
        light_sequence=sample.sequence;
        if (sample.power.flags&ESC_VIN_VALID) light_sample(sample.light);
    }
}

bool board_bench_take_power_sample(struct esc_power_sample *sample)
{
    struct power_adc_snapshot latest;
    power_adc_snapshot(&latest);
    if (!latest.sequence || latest.sequence==power_sequence) return false;
    power_sequence=latest.sequence;
    *sample=latest.power;
    return true;
}

static void buzzer_poll(void)
{
    const uint32_t request = g_board_bench.buzzer_request;
    g_board_bench.buzzer_request = 0u;
    if (request == BOARD_BUZZER_REQUEST && g_board_bench.buzzer_state == BOARD_BUZZER_IDLE) {
        const unsigned ms = buzzer_ms ? buzzer_ms : 50u;
        buzzer_ms = 0u;
        TIM4(TIM_ARR) = (ms * 1000u + 50u) / BUZZER_TICK_US - 1u;
        g_board_bench.buzzer_state = BOARD_BUZZER_RUNNING;
        TIM5(TIM_CR1) = TIM_ENABLE;
        TIM4(TIM_CR1) = TIM_ONE_PULSE | TIM_ENABLE;
    }
    if (g_board_bench.buzzer_state == BOARD_BUZZER_RUNNING && !(TIM4(TIM_CR1) & TIM_ENABLE)) {
        TIM5(TIM_CR1) = 0u;
        g_board_bench.buzzer_state = BOARD_BUZZER_DONE;
    }
}

void USART2_IRQHandler(void)
{
    OS_CPU_SR cpu_sr;
    OS_ENTER_CRITICAL(); OSIntEnter(); OS_EXIT_CRITICAL();
    const uint32_t status = USART2_SR;
    if (status & (VCP_RXNE | 15u)) {
        const uint8_t received = (uint8_t)USART2_DR;
        if (status & 15u) {
            ++g_board_bench.vcp_errors;
        } else if (received == '?' && vcp_reply_offset == sizeof vcp_reply - 1u) {
            vcp_reply_offset = 0u;
            ++g_board_bench.vcp_replies;
            USART2_CR1 |= VCP_TXE;
        }
    }
    if ((status & VCP_TXE) && vcp_reply_offset < sizeof vcp_reply - 1u) {
        USART2_DR = (uint8_t)vcp_reply[vcp_reply_offset++];
        if (vcp_reply_offset == sizeof vcp_reply - 1u) USART2_CR1 &= ~VCP_TXE;
    }
    OSIntExit();
}

void board_bench_init(void)
{
    RCC_AHB1ENR |= (1u << 22) | (1u << 2) | 1u; /* DMA2, GPIOC, GPIOA */
    RCC_APB1ENR |= (1u << 17) | (1u << 3) | (1u << 2); /* USART2, TIM5, TIM4 */
    RCC_APB2ENR |= 1u; /* TIM1. ADC1 is owned by power_adc. */
    (void)RCC_AHB1ENR;
    (void)RCC_APB1ENR;
    (void)RCC_APB2ENR;

    TIM1(TIM_CR2) = 1u << 3; /* CCDS: CC DMA on update */
    TIM1(TIM_PSC) = 0u;
    TIM1(TIM_ARR) = RGB_SLOT_COUNT - 1u;
    TIM1(TIM_CCMR2) = (TIM_PWM1 << 12) | (1u << 11);
    TIM1(TIM_CCER) = 1u << 12;
    TIM1(TIM_BDTR) = 1u << 15;
    gpio_alternate(11u, 1u, 0u);

    /* TIM4 gates TIM5 through ITR2. OPM stops the gate without firmware or IRQs.
     * PWM2 starts low. The gate ends 50 us into the next low half-cycle. */
    TIM4(TIM_CR1) = TIM_ONE_PULSE;
    TIM4(TIM_CR2) = 1u << 4; /* TRGO = counter enable */
    TIM4(TIM_PSC) = BOARD_TIMCLK1_HZ / 1000000u * BUZZER_TICK_US - 1u; /* 839: 10 us ticks */
    TIM4(TIM_ARR) = BUZZER_GATE_US / BUZZER_TICK_US - 1u;
    TIM4(TIM_EGR) = TIM_UPDATE;
    TIM5(TIM_SMCR) = (2u << 4) | 5u;
    TIM5(TIM_PSC) = BOARD_TIM_PSC_1MHZ(BOARD_TIMCLK1_HZ); /* 83: 1 us, tone 4 kHz unchanged */
    TIM5(TIM_ARR) = BUZZER_PERIOD_US - 1u;
    TIM5(TIM_CCR1) = BUZZER_PERIOD_US / 2u;
    TIM5(TIM_CCMR1) = TIM_PWM2 << 4;
    TIM5(TIM_EGR) = TIM_UPDATE;
    TIM5(TIM_CCER) = 1u;
    gpio_alternate(0u, 2u, 0u);

    USART2_BRR = BOARD_USART_BRR(BOARD_PCLK1_HZ, VCP_BAUD); /* APB1 42 MHz: 365, -0.11 % */
    gpio_alternate(2u, 7u, 1u);
    gpio_alternate(3u, 7u, 1u);
    USART2_CR1 = (1u << 13) | (1u << 3) | (1u << 2) | VCP_RXNE;
    MMIO8(0xe000e400u + 38u) = 10u << 4; /* Diagnostic port below sensor IRQs. */
    MMIO32(0xe000e284u) = 1u << 6;
    MMIO32(0xe000e104u) = 1u << 6;

    power_adc_init();
}

void board_bench_poll(void)
{
    ++g_board_bench.cycles;
    analog_poll();
    rgb_poll();
    buzzer_poll();
}
