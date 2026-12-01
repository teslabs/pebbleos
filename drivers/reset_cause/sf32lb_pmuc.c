/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <stdint.h>

#ifdef CONFIG_SOC_SF32LB57
#include <hardware/sf32lb57_pmuc.h>

#define PMUC(reg) SF32LB57_PMUC_##reg##_OFFSET
#else
#include <hardware/sf32lb52_pmuc.h>

#define PMUC(reg) SF32LB52_PMUC_##reg##_OFFSET
#endif

#include <pbl/devicetree.h>
#include <pbl/drivers/reset_cause.h>
#include <pbl/drivers/reset_cause/sf32lb_pmuc.h>
#include <pbl/kernel/mmio.h>
#include <pbl/util/misc.h>

static inline uintptr_t prv_base(const struct pbl_reset_cause *rc) {
  return PBL_CONTAINER_OF(rc, const struct pbl_reset_cause_sf32lb_pmuc, rc)->base;
}

static int prv_read(const struct pbl_reset_cause *rc, struct pbl_mcu_reboot_reason *cause) {
  uint32_t wsr = pbl_readl(prv_base(rc) + PMUC(WSR));

  *cause = (struct pbl_mcu_reboot_reason){
#ifdef CONFIG_SOC_SF32LB57
    .independent_watchdog_reset = (wsr & PMUC_WSR_IWDTRST) != 0U,
#else
    .pin_reset = (wsr & (PMUC_WSR_PIN0 | PMUC_WSR_PIN1)) != 0U,
    .window_watchdog_reset = (wsr & PMUC_WSR_WDT1) != 0U,
#endif
  };

  return 0;
}

static int prv_clear(const struct pbl_reset_cause *rc) {
  pbl_writel(0xffffffffU, prv_base(rc) + PMUC(WCR));

  return 0;
}

const struct pbl_reset_cause_ops pbl_reset_cause_sf32lb_pmuc_ops = {
  .read = prv_read,
  .clear = prv_clear,
};

#include PBL_DT_INSTANCES(sifli_sf32lb52_pmuc_reset_cause)
#include PBL_DT_INSTANCES(sifli_sf32lb57_pmuc_reset_cause)
