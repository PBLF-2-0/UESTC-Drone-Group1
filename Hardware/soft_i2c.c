/* Compatibility entry points; no PC0/PC1 GPIO or software byte transfers. */
#include "soft_i2c.h"
void soft_i2c_init(void) { hw_i2c_init(); }
enum bus_result soft_i2c_recover(void) { return hw_i2c_recover(); }
enum bus_result soft_i2c_transfer(void *context, uint8_t address,
        const uint8_t *tx, size_t nt, uint8_t *rx, size_t nr)
{
    (void)context;
    return hw_i2c_transfer(address,tx,nt,rx,nr);
}
