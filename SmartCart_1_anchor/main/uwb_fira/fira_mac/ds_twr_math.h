/*
 * ds_twr_math.h  --  Phase 4: asymmetric double-sided TWR on 40-bit DW3000 timestamps.
 *
 *   ToF = (Tround1 * Tround2 - Treply1 * Treply2) / (Tround1 + Tround2 + Treply1 + Treply2)
 *
 *   Initiator (phone):  Tround1 = resp_rx  - poll_tx     Treply2 = final_tx - resp_rx   (from MRM)
 *   Responder (ESP32):  Treply1 = resp_tx  - poll_rx     Tround2 = final_rx - resp_tx
 *
 * 1 DW3000 tick = 1 / (128 * 499.2 MHz) = 15.65 ps  (DWT_TIME_UNITS, dw3000_device_api.h:55).
 * Speed of light in air 299702547 m/s (SPEED_OF_LIGHT, src/dw3000_shared_defines.h:21).
 */

#ifndef DS_TWR_MATH_H_
#define DS_TWR_MATH_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DW_TS_BITS              40u
#define DW_TS_MASK              ((1ULL << DW_TS_BITS) - 1ULL)
#define DW_TICKS_PER_US         63897.6        /* 499.2 MHz * 128 */
#define DW_TICKS_PER_MS_U64     63897600ULL
#define DS_TWR_SPEED_OF_LIGHT   299702547.0

/* Antenna delay calibration (DW ticks), split equally between TX and RX.
 * 2026-12-01, BU03 + Samsung phone at a measured 100 cm, 47 rounds with 16385/16385:
 * median 166 cm (sd 17 cm). 1 tick of ToF = 0.469 cm, so the bias is 141 ToF ticks. Our side adds
 * (tx_err + rx_err) / 2 to ToF, so the total delay goes up by 2 x 141 = 282 -> +141 each (16526).
 * Re-run at 100 cm with 16526: median 92 cm, i.e. 8 cm = 17 ToF ticks short -> -17 each = 16509.
 * Those runs were hand-held (body/hand blocking the direct path reads long). Stand run, line of sight,
 * tape 100 cm, 16509: median 43 cm -> 16509 + (43 - 100) / 0.469 = 16387, i.e. the Qorvo default 16385. */
#ifndef TX_ANT_DLY
#define TX_ANT_DLY              16385u
#endif
#ifndef RX_ANT_DLY
#define RX_ANT_DLY              16385u
#endif
/* Residual offset after antenna-delay calibration, added to every result. */
#ifndef DS_TWR_DIST_OFFSET_CM
#define DS_TWR_DIST_OFFSET_CM   0
#endif

/* Optional linear correction, as in Ai-Thinker's BU03 calibration guide (y = a*x + b fitted from
 * readings at tape-measured distances): corrected_cm = DS_TWR_CAL_SLOPE * raw_cm + DS_TWR_CAL_INTERCEPT_CM.
 * Applied to the Samsung ToF before both the status distance and the slot-5 report, so the phone
 * and the BU03 show the same corrected value. Defaults = no correction. */
#ifndef DS_TWR_CAL_SLOPE
#define DS_TWR_CAL_SLOPE        1.0
#endif
#ifndef DS_TWR_CAL_INTERCEPT_CM
#define DS_TWR_CAL_INTERCEPT_CM 0.0
#endif

#define DS_TWR_DIST_INVALID     0xFFFFu

/* (later - earlier) modulo 2^40: correct across the 17.2 s timestamp wrap. */
static inline uint64_t ds_twr_ts_diff(uint64_t later, uint64_t earlier)
{
    return (later - earlier) & DW_TS_MASK;
}

static inline uint64_t ds_twr_ts_add(uint64_t ts, uint64_t ticks)
{
    return (ts + ticks) & DW_TS_MASK;
}

/* 40-bit timestamps from the DW3000 (call after the matching RX / TX event). */
uint64_t ds_twr_read_rx_ts(void);
uint64_t ds_twr_read_tx_ts(void);

/* Program a delayed TX so the RMARKER leaves the antenna at target_ts.
 * Returns the value for dwt_setdelayedtrxtime(); *actual_ts = resulting TX timestamp. */
uint32_t ds_twr_delayed_tx_time(uint64_t target_ts, uint64_t *actual_ts);

/* Value for dwt_setdelayedtrxtime() to switch the receiver on at on_ts. */
uint32_t ds_twr_delayed_rx_time(uint64_t on_ts);

/* ADS-TWR. Returns false if the inputs are degenerate (sum 0, or reply > round). */
bool ds_twr_tof_ticks(uint64_t tround1, uint64_t treply1, uint64_t tround2, uint64_t treply2,
                      double *tof_ticks);

/* ToF (ticks) -> distance in cm, with DS_TWR_DIST_OFFSET_CM; clamped to 0..0xFFFE. */
uint16_t ds_twr_tof_to_cm(double tof_ticks);

/* microseconds -> dwt_setrxtimeout() units (512 / 499.2 MHz = 1.0256 us). */
static inline uint32_t ds_twr_us_to_rx_to(uint32_t us)
{
    return (uint32_t)(((uint64_t)us * 4992u + 5119u) / 5120u);
}

#ifdef __cplusplus
}
#endif

#endif /* DS_TWR_MATH_H_ */
