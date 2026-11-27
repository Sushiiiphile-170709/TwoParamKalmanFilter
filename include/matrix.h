#ifndef GPS_KALMAN_MATRIX_H
#define GPS_KALMAN_MATRIX_H

/*
 * A small dense matrix with the operations a Kalman filter needs.
 *
 * It holds up to 4x4 doubles inline, with no heap, which is all the filter
 * uses. Shapes are checked at run time: a mismatch returns
 * KF_ERR_DIM_MISMATCH instead of reading out of bounds.
 *
 * The output of any operation may be one of its inputs, so
 * kf_mat_mul(&a, &b, &a) is fine. If an operation fails, the output is left
 * untouched.
 */

#include <stddef.h>

#include "status.h"

#define KF_MAT_MAX_DIM 4
#define KF_MAT_DEFAULT_PIVOT_TOL 1e-12

typedef struct kf_mat {
  size_t rows;
  size_t cols;
  double d[KF_MAT_MAX_DIM * KF_MAT_MAX_DIM]; /* row-major */
} kf_mat;

/*
 * Unchecked element access, for a matrix whose shape you already know is
 * valid: KF_MAT_AT(m, 1, 2) = 5.0. Use kf_mat_get/kf_mat_set when the
 * indices come from somewhere else.
 */
#define KF_MAT_AT(m, r, c) ((m).d[(r) * (m).cols + (c)])

/* rows x cols matrix of zeros. Both sizes must be 1..KF_MAT_MAX_DIM. */
kf_status kf_mat_zero(kf_mat *m, size_t rows, size_t cols);

/* n x n identity. */
kf_status kf_mat_identity(kf_mat *m, size_t n);

/* Fill from row-major values. count must be rows * cols. */
kf_status kf_mat_from_values(kf_mat *m, size_t rows, size_t cols, const double *values,
                             size_t count);

/* Bounds-checked read and write. A bad index gives KF_ERR_OUT_OF_RANGE. */
kf_status kf_mat_get(const kf_mat *m, size_t r, size_t c, double *out);
kf_status kf_mat_set(kf_mat *m, size_t r, size_t c, double value);

kf_status kf_mat_transpose(const kf_mat *a, kf_mat *out);
kf_status kf_mat_add(const kf_mat *a, const kf_mat *b, kf_mat *out);
kf_status kf_mat_sub(const kf_mat *a, const kf_mat *b, kf_mat *out);
kf_status kf_mat_scale(const kf_mat *a, double s, kf_mat *out);

/* Matrix product: (R x K) times (K x C) gives R x C. */
kf_status kf_mat_mul(const kf_mat *a, const kf_mat *b, kf_mat *out);

/*
 * Invert a square matrix with Gauss-Jordan elimination and partial pivoting.
 * A pivot smaller than pivot_tolerance (or NaN) counts as singular: you get
 * KF_ERR_SINGULAR and out is untouched.
 */
kf_status kf_mat_invert(const kf_mat *m, kf_mat *out, double pivot_tolerance);

#endif /* GPS_KALMAN_MATRIX_H */
