/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>

#include <pbl/drivers/reset_cause.h>
#include <pbl/util/misc.h>

PBL_DEVICE_CLASS_DEFINE(pbl_reset_cause_class, "reset_cause");

int pbl_reset_cause_dev_init(const struct pbl_device *dev) {
  const struct pbl_reset_cause *rc = PBL_CONTAINER_OF(dev, const struct pbl_reset_cause, dev);

  return rc->ops->read(rc, rc->cause);
}

int pbl_reset_cause_get(const struct pbl_reset_cause *rc, struct pbl_mcu_reboot_reason *cause) {
  if (!pbl_device_is_ready(&rc->dev)) {
    return -ENODEV;
  }

  *cause = *rc->cause;

  return 0;
}

int pbl_reset_cause_clear(const struct pbl_reset_cause *rc) {
  if (!pbl_device_is_ready(&rc->dev)) {
    return -ENODEV;
  }

  return rc->ops->clear(rc);
}
