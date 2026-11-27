#ifndef GPS_KALMAN_RNG_H
#define GPS_KALMAN_RNG_H

/*
 * Seedable random numbers for the GPS noise.
 *
 * The C library has no portable generator that gives the same Gaussian
 * stream everywhere, so this module has its own. It matches what the C++
 * version used:
 *   - MT19937-64, the same algorithm and constants as std::mt19937_64
 *   - uniform doubles in [0, 1) built the way libstdc++ builds them
 *   - normal deviates from Marsaglia's polar method, also like libstdc++
 *
 * So a given seed gives the same noise as the C++ program did, and the same
 * seed always gives the same data.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define KF_RNG_STATE_WORDS 312

typedef struct kf_rng {
  uint64_t mt[KF_RNG_STATE_WORDS];
  size_t index;
  bool has_saved; /* the polar method produces numbers in pairs */
  double saved;
} kf_rng;

/* Any 64-bit seed works. */
void kf_rng_seed(kf_rng *rng, uint64_t seed);

/* Next raw 64-bit output of MT19937-64. */
uint64_t kf_rng_next_u64(kf_rng *rng);

/* Uniform double in [0, 1). */
double kf_rng_uniform01(kf_rng *rng);

/* Normal deviate with the given mean and standard deviation. */
double kf_rng_normal(kf_rng *rng, double mean, double stddev);

#endif /* GPS_KALMAN_RNG_H */
