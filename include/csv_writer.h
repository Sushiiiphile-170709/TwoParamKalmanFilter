#ifndef GPS_KALMAN_CSV_WRITER_H
#define GPS_KALMAN_CSV_WRITER_H

/*
 * Writes truth, GPS and filter output as CSV, for plotting in Excel, Python,
 * gnuplot or whatever you like.
 *
 * One row per simulation step. Columns:
 *   t,true_x,true_y,true_vx,true_vy,gps_valid,gps_x,gps_y,
 *   est_x,est_y,est_vx,est_vy,est_pos_std,used_gps
 * A cell is left empty when there is nothing for that step (no GPS epoch, or
 * the filter hasn't started). Numbers have three decimals.
 */

#include <stdio.h>

#include "status.h"
#include "types.h"

/* Write the CSV to an open stream. estimates may be NULL, meaning none. */
kf_status kf_write_results_csv(FILE *fp, const kf_sim_result *sim, const kf_estimates *estimates);

/* Write the CSV to a file. KF_ERR_IO if it can't be written. */
kf_status kf_write_results_csv_file(const char *path, const kf_sim_result *sim,
                                    const kf_estimates *estimates);

#endif /* GPS_KALMAN_CSV_WRITER_H */
