#include "board_clock.h"
#include "motor_dshot.h"
#include "motor_pwm.h" /* Board M1–M4 pin assignments shared with the PWM profile. */
#include "reg.h"

#define RCC_AHB1ENR MMIO32(0x40023830u)
#define RCC_APB1ENR MMIO32(0x40023840u)
#define TIM3_CR1 MMIO32(0x40000400u)
#define TIM3_DIER MMIO32(0x4000040cu)
#define TIM3_EGR MMIO32(0x40000414u)
#define TIM3_CCMR1 MMIO32(0x40000418u)
#define TIM3_CCMR2 MMIO32(0x4000041cu)
#define TIM3_CCER MMIO32(0x40000420u)
#define TIM3_PSC MMIO32(0x40000428u)
#define TIM3_ARR MMIO32(0x4000042cu)
#define TIM3_CCR(channel) MMIO32(0x40000434u + 4u * (channel))
#define TIM3_DCR MMIO32(0x40000448u)
#define TIM3_DMAR_ADDRESS 0x4000044cu

#define DMA1_LISR MMIO32(0x40026000u)
#define DMA1_LIFCR MMIO32(0x40026008u)
#define DMA1_S2CR MMIO32(0x40026040u)
#define DMA1_S2NDTR MMIO32(0x40026044u)
#define DMA1_S2PAR MMIO32(0x40026048u)
#define DMA1_S2M0AR MMIO32(0x4002604cu)
#define DMA1_S2FCR MMIO32(0x40026054u)

enum {
    /* TIM3 on the APB1 timer clock, 84 MHz. */
    SLOT_TICKS = (BOARD_TIMCLK1_HZ + DSHOT_RATE / 2u) / DSHOT_RATE,
    ZERO_TICKS = (3u * SLOT_TICKS + 4u) / 8u,
    ONE_TICKS = (3u * SLOT_TICKS + 2u) / 4u,
    DMA_TC = 1u << 21,
    DMA_ERRORS = (1u << 19) | (1u << 18) | (1u << 16),
    DMA_FLAGS = DMA_TC | DMA_ERRORS | (1u << 20),
    PWM1_PRELOAD = (6u << 4) | (1u << 3)
};

/* DShot300 bit 3.333 us: 280 ticks (exact; 16 MHz: 53 = 3.3125 us, -0.6 %),
 * 0 high 105 = 37.5 %, 1 high 210 = 75.0 % (the specification's ratios;
 * 16 MHz: 37.7 % and 75.5 %). */
STATIC_ASSERT(SLOT_TICKS == 280u && ZERO_TICKS == 105u && ONE_TICKS == 210u, dshot300_timings);
STATIC_ASSERT(DSHOT_BENCH_THROTTLE >= 48u && DSHOT_BENCH_THROTTLE <= 448u, dshot_bench_range);

volatile struct dshot_observation g_dshot;
static uint16_t frame[DSHOT_FRAME_SLOTS][MOTOR_BENCH_CHANNELS];
/* Only the output task writes this buffer, after the previous DMA transfer. */
static uint16_t encoded_commands[MOTOR_BENCH_CHANNELS] = {UINT16_MAX};
static bool initialized, transmitting, fault_latched;
static unsigned failed_in_row;
static uint32_t frame_started_ms;

static uint16_t packet(uint16_t throttle)
{
    const uint16_t value = throttle << 1; /* Telemetry request bit is zero. */
    return (uint16_t)((value << 4) | ((value ^ (value >> 4) ^ (value >> 8)) & 0x0fu));
}

void motor_dshot_encode(uint16_t slots[DSHOT_FRAME_SLOTS][MOTOR_BENCH_CHANNELS],
                        uint8_t active_mask)
{
    uint16_t commands[MOTOR_BENCH_CHANNELS];
    for (unsigned motor = 0; motor < MOTOR_BENCH_CHANNELS; ++motor)
        commands[motor] = active_mask & (1u << motor) ? DSHOT_BENCH_THROTTLE : 0u;
    motor_dshot_encode_commands(slots, commands);
}

void motor_dshot_encode_commands(uint16_t slots[DSHOT_FRAME_SLOTS][MOTOR_BENCH_CHANNELS],
                                 const uint16_t commands[MOTOR_BENCH_CHANNELS])
{
    for (unsigned motor = 0; motor < MOTOR_BENCH_CHANNELS; ++motor) {
        const uint16_t word = packet(commands[motor]);
        for (unsigned bit = 0; bit < DSHOT_FRAME_BITS; ++bit)
            slots[bit][motor] = (word & (0x8000u >> bit)) ? ONE_TICKS : ZERO_TICKS;
    }
    for (unsigned bit = DSHOT_FRAME_BITS; bit < DSHOT_FRAME_SLOTS; ++bit)
        for (unsigned motor = 0; motor < MOTOR_BENCH_CHANNELS; ++motor)
            slots[bit][motor] = 0u;
}

static void configure_pin(uintptr_t port, unsigned pin)
{
    const unsigned shift = pin * 2u;
    const unsigned af_shift = pin * 4u;
    MMIO32(port + 0x04u) &= ~(1u << pin);
    MMIO32(port + 0x08u) = (MMIO32(port + 0x08u) & ~(3u << shift)) | (2u << shift);
    MMIO32(port + 0x0cu) = (MMIO32(port + 0x0cu) & ~(3u << shift)) | (2u << shift);
    MMIO32(port + 0x20u) = (MMIO32(port + 0x20u) & ~(15u << af_shift)) | (2u << af_shift);
    MMIO32(port) = (MMIO32(port) & ~(3u << shift)) | (2u << shift);
}

static void stop_transfer(void)
{
    TIM3_DIER = 0u;
    TIM3_CR1 = 0u;
    DMA1_S2CR &= ~1u;
    for (unsigned motor = 0; motor < MOTOR_BENCH_CHANNELS; ++motor) TIM3_CCR(motor) = 0u;
    TIM3_EGR = 1u;
    transmitting = false;
}

void motor_dshot_stop(void)
{
    if (!initialized) return;
    stop_transfer();
    g_dshot.throttle = 0u;
    g_dshot.active_mask = 0u;
    for (unsigned motor = 0; motor < MOTOR_BENCH_CHANNELS; ++motor) g_dshot.command[motor] = 0;
}

void motor_dshot_init(void)
{
    RCC_AHB1ENR |= (1u << 21) | 3u;
    RCC_APB1ENR |= 1u << 1;
    (void)RCC_AHB1ENR;
    (void)RCC_APB1ENR;
    TIM3_CR1 = 0u;
    TIM3_CCER = 0u;
    TIM3_PSC = 0u;
    TIM3_ARR = SLOT_TICKS - 1u;
    TIM3_CCMR1 = PWM1_PRELOAD | (PWM1_PRELOAD << 8);
    TIM3_CCMR2 = TIM3_CCMR1;
    TIM3_DCR = 13u | (3u << 8); /* Four halfwords per update, from CCR1 through CCR4. */
    initialized = true;
    motor_dshot_stop();
    configure_pin(0x40020000u, MOTOR_M1_PIN);
    configure_pin(0x40020000u, MOTOR_M2_PIN);
    configure_pin(0x40020400u, MOTOR_M3_PIN);
    configure_pin(0x40020400u, MOTOR_M4_PIN);
    TIM3_CCER = 0x1111u;
}

bool motor_dshot_write(uint8_t active_mask, uint32_t now_ms)
{
    uint16_t commands[MOTOR_BENCH_CHANNELS];
    for (unsigned motor = 0; motor < MOTOR_BENCH_CHANNELS; ++motor)
        commands[motor] = active_mask & (1u << motor) ? DSHOT_BENCH_THROTTLE : 0u;
    return motor_dshot_write_commands(commands, now_ms);
}

bool motor_dshot_write_commands(const uint16_t commands[MOTOR_BENCH_CHANNELS], uint32_t now_ms)
{
    if (fault_latched) return false;
    bool changed = false;
    uint8_t active_mask = 0;
    uint16_t highest = 0;
    for (unsigned motor = 0; motor < MOTOR_BENCH_CHANNELS; ++motor) {
        const uint16_t command = commands[motor];
        if (command && (command < DSHOT_MIN_THROTTLE || command > DSHOT_MAX_THROTTLE)) {
            motor_dshot_stop();
            return false;
        }
        changed |= command != encoded_commands[motor];
        if (command) active_mask |= 1u << motor;
        if (command > highest) highest = command;
    }
    if (transmitting) {
        /* v3.2: with the control woken by each IMU sample, a pass can follow
         * the previous one by less than a frame (DShot300: 53 us). Wait for
         * that frame to finish (bounded, about 0.2 ms) instead of skipping
         * the new command until the next pass, 2 ms later. */
        for (unsigned spin = 0; spin < 600u * BOARD_POLL_SCALE && !(DMA1_LISR & (DMA_TC | DMA_ERRORS)); ++spin) {}
        const uint32_t flags = DMA1_LISR;
        if (!(flags & (DMA_TC | DMA_ERRORS)) && now_ms - frame_started_ms <= 1u) return true;
        if (!(flags & DMA_TC) || (flags & DMA_ERRORS) || (DMA1_S2CR & 1u)) {
            ++g_dshot.errors;
            if (++failed_in_row >= DSHOT_FAULT_LIMIT) {
                motor_dshot_stop();
                fault_latched = true;
                g_dshot.fault = true;
                return false;
            }
            /* Abort this frame and send the next one below. */
            stop_transfer();
            ++g_dshot.retried;
        } else {
            failed_in_row = 0u;
            ++g_dshot.completed;
            stop_transfer();
        }
    }

    if (changed) {
        motor_dshot_encode_commands(frame, commands);
        for (unsigned motor = 0; motor < MOTOR_BENCH_CHANNELS; ++motor)
            encoded_commands[motor] = commands[motor];
        ++g_dshot.encodes;
    }
    for (unsigned motor = 0; motor < MOTOR_BENCH_CHANNELS; ++motor)
        TIM3_CCR(motor) = frame[0][motor];

    DMA1_LIFCR = DMA_FLAGS;
    DMA1_S2PAR = TIM3_DMAR_ADDRESS;
    DMA1_S2M0AR = (uint32_t)(uintptr_t)&frame[1][0];
    DMA1_S2NDTR = (DSHOT_FRAME_SLOTS - 1u) * MOTOR_BENCH_CHANNELS;
    DMA1_S2FCR = (1u << 2) | 1u; /* FIFO enabled, half-full threshold for four CCR writes. */
    __sync_synchronize();
    /* TIM3_UP / DMA1 stream 2 channel 5, 16-bit, memory increment, high priority. */
    DMA1_S2CR = (5u << 25) | (2u << 16) | (1u << 13) | (1u << 11) |
                (1u << 10) | (1u << 6) | 1u;
    TIM3_DIER = 1u << 8;
    TIM3_CR1 = 1u;
    frame_started_ms = now_ms;
    transmitting = true;
    ++g_dshot.submitted;
    g_dshot.throttle = highest;
    for (unsigned motor = 0; motor < MOTOR_BENCH_CHANNELS; ++motor)
        g_dshot.command[motor] = commands[motor];
    g_dshot.active_mask = active_mask;
    return true;
}
