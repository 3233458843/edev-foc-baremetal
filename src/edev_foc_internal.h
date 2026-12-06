#ifndef EDEV_FOC_INTERNAL_H
#define EDEV_FOC_INTERNAL_H
#include "edev_foc.h"

/* Init rejects non-Hall bindings in the single-topology build. This predicate
 * lets the compiler discard their control, sensing and output paths. */
#define EDEV_FOC_IS_HALL(topology) (EDEV_FOC_SINGLE_HALL_ONLY || (topology) == EDEV_FOC_SINGLE_HALL)

void edev_foc_stationary_current(edev_foc_topology_t topology, const edev_foc_sample_t *sample,
                                 float *alpha, float *beta);
float edev_foc_voltage_limit(const edev_foc_config_t *config, float bus_voltage);
edev_status_t edev_foc_stage_output(edev_foc_t *motor, float alpha_v, float beta_v, float bus_voltage);
edev_status_t edev_foc_thermal_update_faults(edev_foc_t *dev, uint32_t bits);
#endif
