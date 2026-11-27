#ifndef GPS_KALMAN_SIMULATOR_H
#define GPS_KALMAN_SIMULATOR_H

/*
 * Simulates a car trip and the noisy GPS data a receiver would give for it.
 *
 * No GPS hardware or log is needed. The car follows a route made of
 * segments (accelerate, cruise, turn), so the true path is known exactly. A
 * GPS fix is the true position plus Gaussian noise, and "dropout" windows
 * model tunnels where the receiver loses its fix.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "status.h"
#include "types.h"

/* Cap on simulation steps, so a typo can't ask for gigabytes of memory. */
#define KF_SIM_MAX_STEPS 5000000UL

/* One piece of the route: constant acceleration and constant turn rate. */
typedef struct kf_segment {
  double duration_s;
  double accel_mps2;     /* along the track, negative = braking */
  double yaw_rate_rad_s; /* positive = left (counter-clockwise) */
} kf_segment;

typedef struct kf_sim_config {
  double dt_s;            /* integration step for the truth */
  double gps_period_s;    /* time between GPS fixes */
  double gps_noise_std_m; /* GPS error sigma per axis */
  double initial_speed_mps;
  double initial_heading_rad; /* 0 = east, pi/2 = north */
  kf_point2d initial_position;
  const kf_time_window *dropouts; /* borrowed, copied into the result */
  size_t dropouts_len;
  uint64_t seed; /* same seed, same data */
} kf_sim_config;

/* dt 0.1 s, a fix every 1 s, 5 m noise, 5 m/s east, no dropouts, seed 42. */
kf_sim_config kf_sim_config_default(void);

/* A 110 s drive: speed up, two long bends, brake, a last turn. */
const kf_segment *kf_default_route(size_t *len);

/* Two GPS outages: 45 to 55 s on a straight, 68 to 73 s inside the right bend. */
const kf_time_window *kf_default_dropouts(size_t *len);

/* True if t falls inside any of the closed windows. */
bool kf_is_in_windows(double t, const kf_time_window *windows, size_t len);

/*
 * Run the simulation. The same inputs always give the same data.
 *
 * On success out owns its arrays; release them with kf_sim_result_free. On
 * any error out is zeroed.
 *
 * KF_ERR_INVALID_ARG: dt that isn't positive and finite, a GPS period
 * shorter than dt, negative or non-finite noise, speed or duration, an empty
 * route, or a run longer than KF_SIM_MAX_STEPS. KF_ERR_NO_MEMORY if an
 * allocation fails.
 */
kf_status kf_simulate(const kf_sim_config *config, const kf_segment *route, size_t route_len,
                      kf_sim_result *out);

#endif /* GPS_KALMAN_SIMULATOR_H */
