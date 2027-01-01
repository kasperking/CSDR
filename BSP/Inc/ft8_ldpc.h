#ifndef _INCLUDE_LDPC_H_
#define _INCLUDE_LDPC_H_

#include <stdint.h>
#include <stdbool.h>
#include "ft8_constants.h"

#ifdef __cplusplus
extern "C"
{
#endif

/// One decode in progress (5 kB: keep it static).
typedef struct
{
    float log174[FTX_LDPC_N];  ///< in: log-likelihood of each bit
    uint8_t plain[FTX_LDPC_N]; ///< out: bits, valid when errors == 0
    int errors;                ///< out: fewest parity errors seen
    int iter;
    float tov[FTX_LDPC_N][3];
    float toc[FTX_LDPC_M][7];
} bp_state_t;

/// Start on the log174[] the caller has filled in.
void bp_decode_begin(bp_state_t* st);

/// One iteration.  True when finished: solved (errors == 0) or given up.
bool bp_decode_step(bp_state_t* st, int max_iters);

#ifdef __cplusplus
}
#endif

#endif // _INCLUDE_LDPC_H_
