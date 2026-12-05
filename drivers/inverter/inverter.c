/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>

#include <pbl/drivers/inverter/driver.h>
#include <pbl/kernel/irq.h>
#include <pbl/kernel/section.h>

PBL_DEVICE_CLASS_DEFINE(pbl_inverter_class, "inverter");

int pbl_inverter_start(const struct pbl_inverter *inv, pbl_inverter_handler_t handler,
                       void *user_data) {
  struct pbl_inverter_state *state = inv->state;
  int ret;

  if (!pbl_device_is_ready(&inv->dev)) {
    return -ENODEV;
  }

  if (handler == nullptr) {
    return -EINVAL;
  }

  if (state->handler != nullptr) {
    return -EALREADY;
  }

  state->user_data = user_data;
  state->handler = handler;

  ret = inv->ops->start(inv);
  if (ret != 0) {
    state->handler = nullptr;
    return ret;
  }

  return 0;
}

int pbl_inverter_stop(const struct pbl_inverter *inv) {
  if (inv->state->handler == nullptr) {
    return -EALREADY;
  }

  inv->ops->stop(inv);

  pbl_irq_lock();
  inv->state->handler = nullptr;
  pbl_irq_unlock();

  return 0;
}

PBL_SECTION_HOT void pbl_inverter_set_duties(const struct pbl_inverter *inv,
                                             const float duties[3]) {
  inv->ops->set_duties(inv, duties);
}

uint32_t pbl_inverter_get_frequency(const struct pbl_inverter *inv) {
  return inv->state->frequency;
}
