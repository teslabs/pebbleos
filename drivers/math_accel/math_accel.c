/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>

#include <pbl/drivers/math_accel/driver.h>

PBL_DEVICE_CLASS_DEFINE(pbl_math_accel_class, "math_accel");

int pbl_math_accel_run(const struct pbl_math_accel *accel, const struct pbl_math_accel_req *req) {
  if (!pbl_device_is_ready(&accel->dev)) {
    return -ENODEV;
  }

  if (req->op > PBL_MATH_ACCEL_OP_POLAR || req->in_fmt > PBL_MATH_ACCEL_FMT_Q31 ||
      req->out_fmt > PBL_MATH_ACCEL_FMT_Q31 || req->in == nullptr || req->out == nullptr) {
    return -EINVAL;
  }

  if (req->n == 0U) {
    return 0;
  }

  return accel->ops->run(accel, req);
}
