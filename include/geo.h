#ifndef GPS_KALMAN_GEO_H
#define GPS_KALMAN_GEO_H

/*
 * Latitude/longitude to a local east/north frame in meters, and back.
 *
 * A receiver reports degrees, but the filter works in meters. This uses a
 * flat-earth (equirectangular) approximation around an origin. It is good to
 * a few centimeters over a car trip of a few kilometers and wrong over long
 * distances.
 */

#include "status.h"
#include "types.h"

#define KF_PI 3.14159265358979323846
#define KF_EARTH_RADIUS_M 6371000.0 /* mean Earth radius */

typedef struct kf_latlon {
  double lat_deg;
  double lon_deg;
} kf_latlon;

/* A local frame anchored at a geodetic origin. */
typedef struct kf_local_frame {
  kf_latlon origin;
  double cos_lat0;
} kf_local_frame;

double kf_deg_to_rad(double deg);
double kf_rad_to_deg(double rad);

/*
 * Set up a frame around origin. Latitude must be in (-90, 90) and longitude
 * in [-180, 180], otherwise KF_ERR_INVALID_ARG. NaN is rejected too.
 */
kf_status kf_local_frame_init(kf_local_frame *frame, kf_latlon origin);

/* Degrees to local meters (x east, y north). */
kf_point2d kf_local_frame_to_local(const kf_local_frame *frame, kf_latlon p);

/* Local meters back to degrees. */
kf_latlon kf_local_frame_to_geodetic(const kf_local_frame *frame, kf_point2d p);

#endif /* GPS_KALMAN_GEO_H */
