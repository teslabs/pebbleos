/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <pbl/device.h>
#include <pbl/drivers/math_accel.h>

/**
 * @defgroup drivers_math_accel_driver Math accelerator drivers
 * @ingroup drivers_math_accel
 * @brief Interface for math accelerator drivers.
 *
 * A driver embeds a struct pbl_math_accel in its instance, sets it up with
 * PBL_MATH_ACCEL_STATE_DEFINE() and PBL_MATH_ACCEL_INIT(), and implements the
 * struct pbl_math_accel_ops the class calls. The class calls them from threads and from
 * interrupt handlers, one over the other: a driver makes each operation safe from both. It
 * passes finite numbers only, and no null vector.
 * @{
 */

/** @brief Math accelerator driver operations, each optional. */
struct pbl_math_accel_ops {
  /** Compute the sine and the cosine of a finite angle in turns, each unless its pointer is null.
   */
  int (*sin_cos)(const struct pbl_math_accel *accel, float angle, float *sin, float *cos);
  /** Compute the angle of (x, y), finite and not null, in turns from -0.5 to 0.5. */
  int (*atan2)(const struct pbl_math_accel *accel, float y, float x, float *angle);
};

/** @brief Math accelerator. */
struct pbl_math_accel {
  /** Device. */
  struct pbl_device dev;
  /** Driver operations. */
  const struct pbl_math_accel_ops *ops;
};

/** @cond INTERNAL_HIDDEN */
extern const struct pbl_device_class pbl_math_accel_class;
/** @endcond */

/**
 * @brief Define the class state of a math accelerator.
 *
 * @param sym Symbol of the instance.
 */
#define PBL_MATH_ACCEL_STATE_DEFINE(sym) PBL_DEVICE_STATE_DEFINE(sym)

/**
 * @brief Initialize a struct pbl_math_accel.
 *
 * @param sym Symbol of the instance, as passed to PBL_MATH_ACCEL_STATE_DEFINE().
 * @param _name Device name.
 * @param _init Device init function.
 * @param _parent Parent device, or NULL.
 * @param _ops Driver operations.
 */
#define PBL_MATH_ACCEL_INIT(sym, _name, _init, _parent, _ops)                        \
  {                                                                                  \
    .dev = PBL_DEVICE_INIT_CLASS(sym, _name, _init, _parent, &pbl_math_accel_class), \
    .ops = (_ops),                                                                   \
  }

/** @} */
