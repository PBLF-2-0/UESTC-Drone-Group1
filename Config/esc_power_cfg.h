#ifndef ESC_POWER_CFG_H
#define ESC_POWER_CFG_H

/* Set these after recording the unloaded CUR pin and a known loaded current.
 * The vendor's "Current Ratio 100" does not specify electrical units. */
#ifndef ESC_CUR_ZERO_MV
#define ESC_CUR_ZERO_MV 0u
#endif
#ifndef ESC_CUR_UV_PER_AMP
#define ESC_CUR_UV_PER_AMP 0u
#endif

#endif
