#ifndef GPS_KALMAN_KALMAN_FILTER_H
#define GPS_KALMAN_KALMAN_FILTER_H

/*
 * A linear Kalman filter that tracks a car in 2D with a constant velocity
 * model.
 *
 *   state        x = [px, py, vx, vy]   (m, m/s)
 *   measurement  z = [px, py]           (GPS position, m)
 *
 * A predict step moves the position by velocity * dt and keeps the velocity.
 * Braking and turning aren't in the model. They show up as random process
 * noise (white noise acceleration), which means the noise added over a given
 * time is the same no matter how many predict calls it is split into.
 */

#include <stdbool.h>

#include "matrix.h"
#include "status.h"

typedef struct kf_config {
  /* Unmodeled acceleration, in m/s^2. Higher values trust the GPS more and
   * follow turns faster. */
  double process_noise_accel_std;
  double measurement_noise_std;     /* GPS sigma per axis the filter assumes, m */
  double initial_position_variance; /* starting P for position, m^2 */
  double initial_velocity_variance; /* starting P for velocity, (m/s)^2 */
} kf_config;

/* 1.0 m/s^2, 5 m, 25 m^2, 100 (m/s)^2. */
kf_config kf_config_default(void);

/* Read the fields through the accessors below instead of poking at them. */
typedef struct kf_filter {
  kf_config config;
  kf_mat x; /* 4x1 state */
  kf_mat p; /* 4x4 covariance */
  bool initialized;
} kf_filter;

/*
 * Create a filter that hasn't started yet. config may be NULL for the
 * defaults. Returns KF_ERR_INVALID_ARG for a measurement noise or variance
 * that isn't positive, a negative process noise, or any NaN or infinity.
 */
kf_status kf_filter_init(kf_filter *filter, const kf_config *config);

/* Start the filter at a state, usually the first GPS fix with zero velocity. */
kf_status kf_filter_start(kf_filter *filter, double px, double py, double vx, double vy);

bool kf_filter_is_initialized(const kf_filter *filter);

/*
 * Move the state and covariance forward by dt seconds. Returns
 * KF_ERR_NOT_INITIALIZED before kf_filter_start(), and KF_ERR_INVALID_ARG if
 * dt is negative, NaN or infinite. The filter is unchanged on any error.
 */
kf_status kf_filter_predict(kf_filter *filter, double dt);

/*
 * Fuse one GPS position. Returns KF_ERR_SINGULAR (filter unchanged) if the
 * innovation covariance can't be inverted, and KF_ERR_NOT_INITIALIZED before
 * start.
 */
kf_status kf_filter_update(kf_filter *filter, double zx, double zy);

double kf_filter_position_x(const kf_filter *filter);
double kf_filter_position_y(const kf_filter *filter);
double kf_filter_velocity_x(const kf_filter *filter);
double kf_filter_velocity_y(const kf_filter *filter);

/* Ground speed, m/s. */
double kf_filter_speed(const kf_filter *filter);

/* 2D position uncertainty, sqrt(Pxx + Pyy), in m. */
double kf_filter_position_std(const kf_filter *filter);

const kf_mat *kf_filter_covariance(const kf_filter *filter);

#endif /* GPS_KALMAN_KALMAN_FILTER_H */
