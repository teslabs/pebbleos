/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <stdint.h>

#include <pbl/devicetree.h>
#include <pbl/drivers/reset_cause.h>
#include <pbl/drivers/reset_cause/nrf52_power.h>
#include <pbl/kernel/mmio.h>
#include <pbl/util/misc.h>

#include <hardware/nrf52_power.h>

static inline uintptr_t prv_base(const struct pbl_reset_cause *rc) {
  return PBL_CONTAINER_OF(rc, const struct pbl_reset_cause_nrf52_power, rc)->base;
}

static int prv_read(const struct pbl_reset_cause *rc, struct pbl_mcu_reboot_reason *cause) {
  uint32_t reason = pbl_readl(prv_base(rc) + NRF52_POWER_RESETREAS_OFFSET);

  *cause = (struct pbl_mcu_reboot_reason){
    .pin_reset = (reason & POWER_RESETREAS_RESETPIN) != 0U,
    .power_on_reset = (reason & POWER_RESETREAS_VBUS) != 0U,
    .software_reset = (reason & POWER_RESETREAS_SREQ) != 0U,
    .independent_watchdog_reset = (reason & POWER_RESETREAS_DOG) != 0U,
  };

  return 0;
}

static int prv_clear(const struct pbl_reset_cause *rc) {
  pbl_writel(0xffffffffU, prv_base(rc) + NRF52_POWER_RESETREAS_OFFSET);

  return 0;
}

const struct pbl_reset_cause_ops pbl_reset_cause_nrf52_power_ops = {
  .read = prv_read,
  .clear = prv_clear,
};

#include PBL_DT_INSTANCES(nordic_nrf52832_clock_reset_cause)
