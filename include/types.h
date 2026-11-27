#ifndef GPS_KALMAN_TYPES_H
#define GPS_KALMAN_TYPES_H

/*
 * Data types shared by all the modules.
 *
 * Positions live in a local flat frame in meters, +x east and +y north.
 * Times are in seconds.
 *
 * kf_sim_result and kf_estimates own heap arrays. Start them as {0} and free
 * them with the matching *_free() function. Calling that twice is safe.
 */

#include <stdbool.h>
#include <stddef.h>

/* A 2D point or vector (meters, or meters per second). */
typedef struct kf_point2d {
  double x;
  double y;
} kf_point2d;

/* A closed time interval [start_s, end_s] in seconds. */
typedef struct kf_time_window {
  double start_s;
  double end_s;
} kf_time_window;

/* Where the simulated car really was at one step. */
typedef struct kf_truth_sample {
  size_t step;
  double t;
  kf_point2d pos; /* true position, m */
  kf_point2d vel; /* true velocity, m/s */
} kf_truth_sample;

/* One GPS fix. If valid is false the receiver had no fix (a tunnel, say). */
typedef struct kf_gps_measurement {
  size_t step; /* index of the truth sample it belongs to */
  double t;
  bool valid;
  kf_point2d pos; /* noisy measured position, m; unused if !valid */
} kf_gps_measurement;

/* What the filter thought at one step. */
typedef struct kf_estimate_sample {
  size_t step;
  double t;
  kf_point2d pos; /* estimated position, m */
  kf_point2d vel; /* estimated velocity, m/s */
  double pos_std; /* sqrt(Pxx + Pyy), the 2D position sigma, m */
  bool used_gps;  /* a GPS fix was fused at this step */
} kf_estimate_sample;

/* Everything one simulation run produces. */
typedef struct kf_sim_result {
  double dt;              /* simulation step, s */
  kf_truth_sample *truth; /* one per step */
  size_t truth_len;
  kf_gps_measurement *gps; /* one per GPS epoch */
  size_t gps_len;
  kf_time_window *dropouts; /* when the GPS had no reception */
  size_t dropouts_len;
} kf_sim_result;

/* Filter estimates, one per step once the filter has started. */
typedef struct kf_estimates {
  kf_estimate_sample *data;
  size_t len;
} kf_estimates;

/* Free the arrays and reset the struct to zeros. */
void kf_sim_result_free(kf_sim_result *result);
void kf_estimates_free(kf_estimates *estimates);

#endif /* GPS_KALMAN_TYPES_H */
