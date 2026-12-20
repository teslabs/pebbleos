/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <pbl/device.h>

/**
 * @defgroup drivers_math_accel Math accelerator
 * @ingroup drivers
 * @brief Math accelerator class.
 *
 * A math accelerator is a struct pbl_math_accel device: hardware that computes trigonometric
 * functions on single-precision floating-point numbers, in fewer cycles than the CPU does.
 *
 * Angles are in turns: 1.0 is a full circle, 2π radians. That is the unit such hardware
 * computes in, and one in which an angle wraps at no cost.
 *
 * The functions are usable from threads and from interrupt handlers: a computation is whole,
 * whatever preempts it.
 *
 * @code{.c}
 * float sin, cos;
 *
 * if (pbl_math_accel_sin_cos(MATH_ACCEL, 0.125f, &sin, &cos) == 0) {
 *   // sin and cos of an eighth of a turn
 * }
 * @endcode
 * @{
 */

struct pbl_math_accel;

/** @brief The board's math accelerator. */
extern const struct pbl_math_accel *const MATH_ACCEL;

/**
 * @brief Compute the sine and the cosine of an angle.
 *
 * @param accel Math accelerator.
 * @param angle Angle, in turns, of any finite value: the turns are dropped at no loss.
 * @param[out] sin Sine, or @c nullptr to skip it.
 * @param[out] cos Cosine, or @c nullptr to skip it.
 * @return 0, -ENODEV if the accelerator is not ready, -ENOTSUP if it has no such function,
 *         -EDOM if @p angle is infinite or not a number, -ERANGE if the result overflows, or
 *         -EIO if the accelerator does not complete the computation.
 */
int pbl_math_accel_sin_cos(const struct pbl_math_accel *accel, float angle, float *sin, float *cos);

/**
 * @brief Compute the angle of a vector, the arc tangent of y / x in the quadrant of (x, y).
 *
 * @param accel Math accelerator.
 * @param y Ordinate, finite.
 * @param x Abscissa, finite.
 * @param[out] angle Angle, in turns, from -0.5 to 0.5, and 0 for the null vector.
 * @return 0, -ENODEV if the accelerator is not ready, -ENOTSUP if it has no such function,
 *         -EDOM if @p y or @p x is infinite or not a number, -ERANGE if the result overflows, or
 *         -EIO if the accelerator does not complete the computation.
 */
int pbl_math_accel_atan2(const struct pbl_math_accel *accel, float y, float x, float *angle);

/** @} */
