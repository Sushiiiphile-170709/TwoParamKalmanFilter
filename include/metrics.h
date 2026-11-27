#ifndef GPS_KALMAN_METRICS_H
#define GPS_KALMAN_METRICS_H

/* Error statistics for judging how well the filter does. */

#include <stdbool.h>
#include <stddef.h>

#include "status.h"
#include "types.h"

/* Summary of a set of position errors, in meters. */
typedef struct kf_error_stats {
  size_t count;
  double rmse;
  double mean;
  double max;
} kf_error_stats;

/*
 * Optional filter: only truth samples it returns true for are counted. user
 * is passed through untouched, so you can use it where you'd want a closure.
 */
typedef bool (*kf_truth_predicate)(const kf_truth_sample *truth, void *user);

double kf_distance(kf_point2d a, kf_point2d b);

/*
 * RMSE, mean and max of a list of error magnitudes. An empty list gives all
 * zeros. KF_ERR_INVALID_ARG if errors is NULL while count is above 0.
 */
kf_status kf_compute_stats(const double *errors, size_t count, kf_error_stats *out);

/* Error of the valid raw GPS fixes against the truth. keep may be NULL. */
kf_status kf_gps_error_stats(const kf_sim_result *sim, kf_truth_predicate keep, void *user,
                             kf_error_stats *out);

/*
 * Error of the filter estimates against the truth. keep may be NULL.
 * KF_ERR_OUT_OF_RANGE if an estimate points at a truth step that isn't there.
 */
kf_status kf_estimate_error_stats(const kf_sim_result *sim, const kf_estimates *estimates,
                                  kf_truth_predicate keep, void *user, kf_error_stats *out);

#endif /* GPS_KALMAN_METRICS_H */
