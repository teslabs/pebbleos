/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <pbl/device.h>

/**
 * @defgroup drivers_math_accel Math accelerator
 * @ingroup drivers
 * @brief Math accelerator class.
 *
 * A math accelerator is a struct pbl_math_accel device: hardware that computes mathematical
 * functions in fewer cycles than the CPU does. A request names an operation, the formats of its
 * arguments and of its results, and the number of elements to compute.
 *
 * Angles are in turns: 1.0 is a full circle, 2π radians. In @ref PBL_MATH_ACCEL_FMT_Q31 an angle
 * is turns × 2^32, so it wraps with the integer; every other value is value × 2^31.
 *
 * Requests are usable from threads and from interrupt handlers: an element is computed whole,
 * whatever preempts it.
 * @{
 */

struct pbl_math_accel;

/** @brief The board's math accelerator. */
extern const struct pbl_math_accel *const MATH_ACCEL;

/** @brief Math accelerator operation. */
enum pbl_math_accel_op {
  /** Arguments: angle. Results: sine, cosine. */
  PBL_MATH_ACCEL_OP_SIN_COS,
  /** Arguments: x, y. Results: angle of the vector from -0.5 to 0.5 turns, magnitude. */
  PBL_MATH_ACCEL_OP_POLAR,
};

/** @brief Number format. */
enum pbl_math_accel_fmt {
  /** Single-precision floating point, @c float. */
  PBL_MATH_ACCEL_FMT_F32,
  /** Signed fixed point with 31 fractional bits, @c int32_t. */
  PBL_MATH_ACCEL_FMT_Q31,
};

/** @brief Math accelerator request. */
struct pbl_math_accel_req {
  /** Operation. */
  enum pbl_math_accel_op op;
  /** Format of the arguments. */
  enum pbl_math_accel_fmt in_fmt;
  /** Format of the results. */
  enum pbl_math_accel_fmt out_fmt;
  /** Arguments, interleaved, those of each element in the order the operation lists them. */
  const void *in;
  /** Results, interleaved as the arguments. */
  void *out;
  /** Number of elements. */
  size_t n;
};

/**
 * @brief Run a request.
 *
 * Floating-point arguments are finite; the result of any other is unspecified. A result that
 * overflows its format saturates.
 *
 * @param accel Math accelerator.
 * @param req Request.
 * @return 0, -ENODEV if the accelerator is not ready, -EINVAL if the request is invalid, or
 *         -ENOTSUP if the accelerator has no such operation or format.
 */
int pbl_math_accel_run(const struct pbl_math_accel *accel, const struct pbl_math_accel_req *req);

/** @} */
