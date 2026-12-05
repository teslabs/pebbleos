/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <pbl/drivers/hall/driver.h>

PBL_DEVICE_CLASS_DEFINE(pbl_hall_class, "hall");

int pbl_hall_get_state(const struct pbl_hall *hall) {
  return hall->ops->get_state(hall);
}
