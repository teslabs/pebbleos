/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <pbl/drivers/qdec/driver.h>

PBL_DEVICE_CLASS_DEFINE(pbl_qdec_class, "qdec");

int32_t pbl_qdec_get_count(const struct pbl_qdec *qdec) {
  return qdec->ops->get_count(qdec);
}
