/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <math.h>

#include <pbl/drivers/math_accel/driver.h>

PBL_DEVICE_CLASS_DEFINE(pbl_math_accel_class, "math_accel");

int pbl_math_accel_sin_cos(const struct pbl_math_accel *accel, float angle, float *sin,
                           float *cos) {
  if (!pbl_device_is_ready(&accel->dev)) {
    return -ENODEV;
  }

  if (accel->ops->sin_cos == nullptr) {
    return -ENOTSUP;
  }

  if (!isfinite(angle)) {
    return -EDOM;
  }

  return accel->ops->sin_cos(accel, angle, sin, cos);
}

int pbl_math_accel_atan2(const struct pbl_math_accel *accel, float y, float x, float *angle) {
  if (!pbl_device_is_ready(&accel->dev)) {
    return -ENODEV;
  }

  if (accel->ops->atan2 == nullptr) {
    return -ENOTSUP;
  }

  if (!isfinite(y) || !isfinite(x)) {
    return -EDOM;
  }

  if (y == 0.0f && x == 0.0f) {
    *angle = 0.0f;
    return 0;
  }

  return accel->ops->atan2(accel, y, x, angle);
}
