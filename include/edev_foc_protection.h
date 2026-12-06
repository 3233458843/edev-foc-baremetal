#ifndef EDEV_FOC_PROTECTION_H
#define EDEV_FOC_PROTECTION_H

#include <stdbool.h>
#include <stdint.h>
#include "edev_status.h"

#define EDEV_FOC_FAULT_BOARD_TEMP         (UINT32_C(1) << 10)
#define EDEV_FOC_FAULT_WINDING_TEMP       (UINT32_C(1) << 11)
#define EDEV_FOC_FAULT_OVERLOAD           (UINT32_C(1) << 12)
#define EDEV_FOC_FAULT_TEMPERATURE_SENSOR (UINT32_C(1) << 13)
#define EDEV_FOC_FAULT_SUPERVISOR         (UINT32_C(1) << 14)
#define EDEV_FOC_FAULT_THERMAL_MASK (EDEV_FOC_FAULT_BOARD_TEMP | EDEV_FOC_FAULT_WINDING_TEMP | \
    EDEV_FOC_FAULT_OVERLOAD | EDEV_FOC_FAULT_TEMPERATURE_SENSOR | EDEV_FOC_FAULT_SUPERVISOR)

/** Absolute temperatures in degrees Celsius; overload thresholds in per-winding RMS A. */
typedef struct {
    float board_warn_c, board_trip_c, board_recover_c;
    float winding_warn_c, winding_trip_c, winding_recover_c;
    float overload_warn_a, overload_trip_a, overload_recover_a;
} edev_foc_thermal_limits_t;

/** Select fitted sensors/model independently. Durations are milliseconds (< 2^31). */
typedef struct {
    bool board_enabled, winding_enabled, overload_enabled;
    edev_foc_thermal_limits_t thermal;
    uint32_t thermal_tau_ms, max_age_ms, max_gap_ms, cooldown_ms;
} edev_foc_protection_config_t;

#ifndef EDEV_FOC_DEFAULT_BOARD_RECOVER_C
#define EDEV_FOC_DEFAULT_BOARD_RECOVER_C 60.0f
#endif
#ifndef EDEV_FOC_DEFAULT_BOARD_WARN_C
#define EDEV_FOC_DEFAULT_BOARD_WARN_C 70.0f
#endif
#ifndef EDEV_FOC_DEFAULT_BOARD_TRIP_C
#define EDEV_FOC_DEFAULT_BOARD_TRIP_C 85.0f
#endif
#ifndef EDEV_FOC_DEFAULT_WINDING_RECOVER_C
#define EDEV_FOC_DEFAULT_WINDING_RECOVER_C 70.0f
#endif
#ifndef EDEV_FOC_DEFAULT_WINDING_WARN_C
#define EDEV_FOC_DEFAULT_WINDING_WARN_C 80.0f
#endif
#ifndef EDEV_FOC_DEFAULT_WINDING_TRIP_C
#define EDEV_FOC_DEFAULT_WINDING_TRIP_C 100.0f
#endif
#ifndef EDEV_FOC_DEFAULT_OVERLOAD_RECOVER_A
#define EDEV_FOC_DEFAULT_OVERLOAD_RECOVER_A 0.0f
#endif
#ifndef EDEV_FOC_DEFAULT_OVERLOAD_WARN_A
#define EDEV_FOC_DEFAULT_OVERLOAD_WARN_A 0.0f
#endif
#ifndef EDEV_FOC_DEFAULT_OVERLOAD_TRIP_A
#define EDEV_FOC_DEFAULT_OVERLOAD_TRIP_A 0.0f
#endif
#ifndef EDEV_FOC_DEFAULT_THERMAL_TAU_MS
#define EDEV_FOC_DEFAULT_THERMAL_TAU_MS 10000u
#endif
#ifndef EDEV_FOC_DEFAULT_MAX_AGE_MS
#define EDEV_FOC_DEFAULT_MAX_AGE_MS 250u
#endif
#ifndef EDEV_FOC_DEFAULT_MAX_GAP_MS
#define EDEV_FOC_DEFAULT_MAX_GAP_MS 100u
#endif
#ifndef EDEV_FOC_DEFAULT_COOLDOWN_MS
#define EDEV_FOC_DEFAULT_COOLDOWN_MS 1000u
#endif

/** Foreground protection is opt-in. Specify rated overload thresholds before enabling the model. */
#define EDEV_FOC_PROTECTION_DEFAULT { \
    .thermal = { \
        .board_recover_c = EDEV_FOC_DEFAULT_BOARD_RECOVER_C, \
        .board_warn_c = EDEV_FOC_DEFAULT_BOARD_WARN_C, \
        .board_trip_c = EDEV_FOC_DEFAULT_BOARD_TRIP_C, \
        .winding_recover_c = EDEV_FOC_DEFAULT_WINDING_RECOVER_C, \
        .winding_warn_c = EDEV_FOC_DEFAULT_WINDING_WARN_C, \
        .winding_trip_c = EDEV_FOC_DEFAULT_WINDING_TRIP_C, \
        .overload_recover_a = EDEV_FOC_DEFAULT_OVERLOAD_RECOVER_A, \
        .overload_warn_a = EDEV_FOC_DEFAULT_OVERLOAD_WARN_A, \
        .overload_trip_a = EDEV_FOC_DEFAULT_OVERLOAD_TRIP_A }, \
    .thermal_tau_ms = EDEV_FOC_DEFAULT_THERMAL_TAU_MS, \
    .max_age_ms = EDEV_FOC_DEFAULT_MAX_AGE_MS, \
    .max_gap_ms = EDEV_FOC_DEFAULT_MAX_GAP_MS, \
    .cooldown_ms = EDEV_FOC_DEFAULT_COOLDOWN_MS \
}

/** Coherent latest acquisitions. A supplied invalid channel immediately invalidates that sensor. */
typedef struct {
    bool board_valid, winding_valid;
    float board_c, winding_c;
    uint32_t board_time_ms, winding_time_ms;
} edev_foc_temperatures_t;

typedef struct {
    float board_c, winding_c;
    bool board_valid, winding_valid; /**< Fresh and finite at last evaluation. */
    uint32_t board_age_ms, winding_age_ms; /**< UINT32_MAX when age unknown. */
    float thermal_load; /**< Hottest winding's filtered A² / overload trip A². */
    float allowed_current; /**< Present permitted dq vector magnitude in A. */
    uint32_t derate_reasons; /**< Warning/trip channels reducing allowed_current. */
} edev_foc_protection_status_t;

/** Per-instance state managed by the driver. */
typedef struct {
    edev_foc_temperatures_t sensors;
    float sum_i2[3];
    double filtered_i2[3]; /**< Foreground accumulation resolves slow cooling at 1 ms cadence. */
    uint32_t samples, ticks, last_ms, cool_since_ms, faults;
    uint32_t gap_ticks, board_ticks, winding_ticks;
    bool enabled, serviced, cooling, was_driving;
} edev_foc_protection_runtime_t;

struct edev_foc;
/** @brief Sample temperatures and update the per-winding heating/cooling model.
 * @param dev Live READY, RUNNING or FAULT instance. Calls are externally serialized.
 * @param now_ms Monotonic uint32 milliseconds. Consecutive calls must differ by < 2^31 ms.
 * @param temperatures Latest acquisitions with timestamps in the same clock, or NULL
 * to retain previous data and continue aging them. No pointer is retained.
 * @return OK or protection/state/argument error. Disabling every thermal feature is a no-op.
 * @note Bounded foreground call. Keep servicing in FAULT, including during cooldown.
 */
edev_status_t edev_foc_supervise(struct edev_foc *dev, uint32_t now_ms,
                                const edev_foc_temperatures_t *temperatures);
#endif
