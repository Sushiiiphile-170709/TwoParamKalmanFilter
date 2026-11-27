#ifndef GPS_KALMAN_STATUS_H
#define GPS_KALMAN_STATUS_H

/*
 * Error codes. C has no exceptions, so anything that can fail returns a
 * kf_status and hands its real result back through an out-parameter. When a
 * call fails, the out-parameter is left alone (or zeroed, if that function's
 * comment says so). A failed call never leaves half-built data behind.
 */

typedef enum kf_status {
  KF_OK = 0,
  KF_ERR_INVALID_ARG,     /* NULL pointer, NaN, bad size or range */
  KF_ERR_NOT_INITIALIZED, /* needs an init or start call first */
  KF_ERR_SINGULAR,        /* matrix can't be inverted */
  KF_ERR_DIM_MISMATCH,    /* matrix shapes don't fit the operation */
  KF_ERR_OUT_OF_RANGE,    /* index past the end of an array */
  KF_ERR_NO_MEMORY,       /* allocation failed or a size overflowed */
  KF_ERR_IO,              /* a file couldn't be opened, read or written */
  KF_ERR_PARSE            /* bad content in a data file */
} kf_status;

/* Short fixed text for a status code, for error messages. */
const char *kf_status_str(kf_status status);

/* Evaluate expr. If it isn't KF_OK, return that status from the caller. */
#define KF_TRY(expr)                                    \
  do {                                                  \
    const kf_status kf_try_status_ = (expr);            \
    if (kf_try_status_ != KF_OK) return kf_try_status_; \
  } while (0)

#endif /* GPS_KALMAN_STATUS_H */
