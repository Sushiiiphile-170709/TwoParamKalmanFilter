#ifndef GPS_KALMAN_DATA_LOADER_H
#define GPS_KALMAN_DATA_LOADER_H

/*
 * Reads the mock data files in data/: the route and the GPS outages.
 *
 * Both are plain CSV. Blank lines and lines starting with '#' are ignored,
 * and so is one header line (a first line that starts with a letter). Lines
 * can be up to 254 characters long.
 *
 *   route:     duration_s,accel_mps2,yaw_rate_rad_s
 *   dropouts:  start_s,end_s
 *
 * On KF_ERR_PARSE, *err_line (if not NULL) gets the 1-based number of the
 * first bad line. The returned arrays are on the heap; free() them.
 */

#include <stddef.h>

#include "simulator.h"
#include "status.h"
#include "types.h"

/*
 * Load route segments. You need at least one. Every value must be finite and
 * durations must be 0 or more.
 */
kf_status kf_load_route_csv(const char *path, kf_segment **out, size_t *out_len, size_t *err_line);

/*
 * Load GPS outage windows. An empty file is fine and means no outages (*out
 * is NULL and *out_len is 0). Each window needs start_s <= end_s.
 */
kf_status kf_load_dropouts_csv(const char *path, kf_time_window **out, size_t *out_len,
                               size_t *err_line);

#endif /* GPS_KALMAN_DATA_LOADER_H */
