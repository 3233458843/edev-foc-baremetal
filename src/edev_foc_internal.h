#ifndef EDEV_FOC_INTERNAL_H
#define EDEV_FOC_INTERNAL_H
#include "edev_foc.h"

void edev_foc_stationary_current(edev_foc_topology_t topology, const edev_foc_sample_t *sample,
                                 float *alpha, float *beta);
float edev_foc_voltage_limit(const edev_foc_config_t *config, float bus_voltage);
edev_status_t edev_foc_stage_output(edev_foc_t *motor, float alpha_v, float beta_v, float bus_voltage);
#endif
