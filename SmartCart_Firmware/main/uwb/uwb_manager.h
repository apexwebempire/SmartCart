#ifndef UWB_MANAGER_H
#define UWB_MANAGER_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

typedef enum {
    UWB_ANCHOR_1 = 0,
    UWB_ANCHOR_2,
    UWB_ANCHOR_COUNT
} uwb_anchor_id_t;

typedef struct {
    uint64_t src;
    uint64_t dst;
    uint16_t distance_cm;
    uint16_t sequence;
    int64_t received_at_us;
} uwb_range_t;

typedef struct {
    float lateral_cm; /* Positive toward the robot's right anchor. */
    float forward_cm; /* Positive in front of the anchor baseline. */
    int64_t sampled_at_us;
} uwb_position_t;

/* Starts each detected UWB radio as an independent TWR responder. */
esp_err_t uwb_manager_init(void);

/* Copies one anchor's most recent valid range; false means none has arrived. */
bool uwb_manager_get_latest_range(uwb_anchor_id_t anchor, uwb_range_t *range);
/* Estimate tag position from a fresh, time-aligned pair of anchor ranges. */
bool uwb_manager_get_latest_position(uwb_position_t *position);
bool uwb_manager_anchor_is_enabled(uwb_anchor_id_t anchor);
bool uwb_manager_anchor_is_detected(uwb_anchor_id_t anchor);

#endif
