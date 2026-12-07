#ifndef FLOW_QUALITY_H
#define FLOW_QUALITY_H
#include <stdbool.h>
#include <stdint.h>

/* Project acceptance floor for the raw 0..255 MTF quality byte. Both native
 * protocols must also satisfy their own status and freshness checks. */
static inline bool flow_quality_usable(uint8_t quality) { return quality >= 10u; }
#endif
