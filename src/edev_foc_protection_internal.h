#ifndef EDEV_FOC_PROTECTION_INTERNAL_H
#define EDEV_FOC_PROTECTION_INTERNAL_H
#include "edev_foc.h"

bool edev_foc_thermal_valid(const edev_foc_config_t *cfg);
bool edev_foc_thermal_within(const edev_foc_thermal_limits_t *candidate,
                             const edev_foc_thermal_limits_t *approved);
void edev_foc_thermal_init(edev_foc_t *dev);
void edev_foc_thermal_retune(edev_foc_t *dev);
void edev_foc_thermal_sample(edev_foc_t *dev, const edev_foc_sample_t *sample);
uint32_t edev_foc_thermal_check(edev_foc_t *dev);
#endif
