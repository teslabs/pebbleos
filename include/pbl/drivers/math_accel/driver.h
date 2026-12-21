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
 * interrupt handlers, one over the other: a driver makes each element safe from both. It passes
 * valid requests of at least one element only.
 * @{
 */

/** @brief Math accelerator driver operations. */
struct pbl_math_accel_ops {
  /** Run a request, or return -ENOTSUP for an operation or a format it does not have. */
  int (*run)(const struct pbl_math_accel *accel, const struct pbl_math_accel_req *req);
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
