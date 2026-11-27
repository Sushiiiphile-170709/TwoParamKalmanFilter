#ifndef GPS_KALMAN_MEM_H
#define GPS_KALMAN_MEM_H

/* Array allocation with overflow checks. */

#include <stddef.h>

#include "status.h"

/*
 * Allocate a zeroed array of count elements. A count of 0 is fine and gives
 * NULL with KF_OK. If count * elem_size overflows or malloc fails you get
 * KF_ERR_NO_MEMORY and *out is NULL. KF_ERR_INVALID_ARG if out is NULL.
 */
kf_status kf_alloc_array(void **out, size_t count, size_t elem_size);

/*
 * Double the capacity of a heap array, starting at 16 elements. If this
 * fails the old array is still valid and still yours to free.
 */
kf_status kf_grow_array(void **array, size_t *capacity, size_t elem_size);

#endif /* GPS_KALMAN_MEM_H */
