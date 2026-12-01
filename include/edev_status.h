#ifndef EDEV_STATUS_H
#define EDEV_STATUS_H
#include <stdint.h>
/** @brief EDEV common error domain, identical in independently distributable components. */
typedef int32_t edev_status_t;
#define EDEV_OK ((edev_status_t)0)
#define EDEV_ERR_INVALID_ARG ((edev_status_t)-1)
#define EDEV_ERR_INVALID_STATE ((edev_status_t)-2)
#define EDEV_ERR_BUSY ((edev_status_t)-3)
#define EDEV_ERR_TIMEOUT ((edev_status_t)-4)
#define EDEV_ERR_IO ((edev_status_t)-5)
#define EDEV_ERR_UNSUPPORTED ((edev_status_t)-6)
#define EDEV_ERR_NO_RESOURCE ((edev_status_t)-7)
#define EDEV_ERR_CONFLICT ((edev_status_t)-8)
#endif
