/*
 * ds_twr_math.cpp  --  Phase 4 ADS-TWR maths (see ds_twr_math.h).
 */

#include "ds_twr_math.h"

#include <math.h>
#include "dw3000_device_api.h"

static uint64_t ts5(const uint8_t b[5])
{
    uint64_t v = 0;
    for (int i = 4; i >= 0; i--) {
        v = (v << 8) | b[i];
    }
    return v;
}

uint64_t ds_twr_read_rx_ts(void)
{
    uint8_t b[5] = {0};
    dwt_readrxtimestamp(b);
    return ts5(b);
}

uint64_t ds_twr_read_tx_ts(void)
{
    uint8_t b[5] = {0};
    dwt_readtxtimestamp(b);
    return ts5(b);
}

uint32_t ds_twr_delayed_tx_time(uint64_t target_ts, uint64_t *actual_ts)
{
    /* DX_TIME holds bits 39..8 of the start time and the DW3000 ignores its lowest bit, so the
     * resolution is 512 ticks (8 ns). The reported TX timestamp = start + TX antenna delay
     * (same arithmetic as the Qorvo DS-TWR examples). */
    const uint64_t start = (target_ts - TX_ANT_DLY) & DW_TS_MASK;
    const uint32_t dx = (uint32_t)(start >> 8) & 0xFFFFFFFEUL;
    if (actual_ts != NULL) {
        *actual_ts = ((((uint64_t)dx) << 8) + TX_ANT_DLY) & DW_TS_MASK;
    }
    return dx;
}

uint32_t ds_twr_delayed_rx_time(uint64_t on_ts)
{
    return (uint32_t)((on_ts & DW_TS_MASK) >> 8) & 0xFFFFFFFEUL;
}

bool ds_twr_tof_ticks(uint64_t tround1, uint64_t treply1, uint64_t tround2, uint64_t treply2,
                      double *tof_ticks)
{
    /* No "round > reply" check: with ~2 ms slots a crystal offset of 10 ppm is 20 ns (1280
     * ticks) per interval, more than 2 x ToF at short range, so a round time measured on one
     * clock can be shorter than the reply time measured on the other. The asymmetric DS-TWR
     * formula cancels that offset. Reject only absurd results (|ToF| > ~10 km). */
    const double ra = (double)tround1;
    const double da = (double)treply1;
    const double rb = (double)tround2;
    const double db = (double)treply2;
    const double den = ra + rb + da + db;
    if (den <= 0.0 || ra <= 0.0 || rb <= 0.0) {
        return false;
    }
    /* Products reach ~1e17 for 4 ms intervals: double keeps ~0.01 tick precision there, and
     * 64-bit integers would overflow for intervals above ~48 ms. */
    *tof_ticks = (ra * rb - da * db) / den;
    return isfinite(*tof_ticks) && fabs(*tof_ticks) < 2.0e6;
}

uint16_t ds_twr_tof_to_cm(double tof_ticks)
{
    const double cm = tof_ticks * DWT_TIME_UNITS * DS_TWR_SPEED_OF_LIGHT * 100.0 + DS_TWR_DIST_OFFSET_CM;
    if (!(cm > 0.0)) {
        return 0;
    }
    if (cm >= 65534.0) {
        return 0xFFFEu;
    }
    return (uint16_t)lround(cm);
}
