#ifndef GPS_KALMAN_TRACKER_H
#define GPS_KALMAN_TRACKER_H

/*
 * Runs the Kalman filter over a simulated drive.
 *
 * At each step the filter predicts forward by dt. If a valid GPS fix exists
 * for that step it is fused. During a dropout the estimate just coasts on the
 * motion model.
 */

#include "kalman_filter.h"
#include "status.h"
#include "types.h"

/*
 * Run the filter over every step of a simulation.
 *
 * The filter starts at the first valid GPS fix, so there are no estimates
 * for steps before it. config may be NULL for the defaults. On success out
 * owns its array; release it with kf_estimates_free. On error out is zeroed.
 *
 * KF_ERR_INVALID_ARG: NULL argument, dt that isn't positive, or a bad filter
 * config. KF_ERR_NO_MEMORY if an allocation fails.
 */
kf_status kf_run_tracker(const kf_sim_result *sim, const kf_config *config, kf_estimates *out);

#endif /* GPS_KALMAN_TRACKER_H */
