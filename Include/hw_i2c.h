#ifndef HW_I2C_H
#define HW_I2C_H
#include <stdbool.h>
#include "sensor_bus.h"
/* I2C1, PB8/SCL + PB9/SDA, AF4, 3.3V external pull-ups.
 * Single controller. Call from task context; GY86 sensor_task owns this bus.
 * A concurrent caller is rejected (BUS_BUSY), never interleaved or blocked.
 */
/* ES0299 2.9.4 excludes 88..100 kHz standard mode. v2.7 defaults to 400 kHz
 * fast mode (outside that range); -DHW_I2C_HZ=80000u restores the v2.6 bus. */
#ifndef HW_I2C_HZ
#define HW_I2C_HZ 400000u
#endif
#if HW_I2C_HZ != 80000u && HW_I2C_HZ != 400000u
#error "HW_I2C_HZ must be 80000 or 400000"
#endif
#define HW_I2C_MAX_BYTES 32u
#define HW_I2C_TIMEOUT_US 8000u
struct i2c_diagnostics {
    uint32_t transfers, nacks, timeouts, recoveries, stuck;
    uint32_t bus_errors, busy_rejections, spurious_berr;
    uint32_t last_result, last_sr1, last_sr2;
    uint32_t bus_clear_attempts, bus_clears, recovery_lines;
};
extern volatile struct i2c_diagnostics g_i2c;
/* Init once before OSStart, after Delay_Init/microtime_init. */
void hw_i2c_init(void);
enum bus_result hw_i2c_recover(void);
/* Unshifted 7-bit address; tx+rx uses repeated START, no intervening STOP.
 * 1..32 bytes each direction. Failed transfers leave rx unchanged.
 * Device command writes are not retried: side effects may already have occurred.
 */
enum bus_result hw_i2c_transfer(uint8_t address, const uint8_t *tx, size_t nt,
                              uint8_t *rx, size_t nr);
#endif
