/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <stdint.h>

#include <pbl/devicetree.h>
#include <pbl/drivers/qdec/stm32.h>
#include <pbl/kernel/irq.h>
#include <pbl/kernel/mmio.h>
#include <pbl/util/bits.h>
#include <pbl/util/misc.h>

#include <hardware/stm32_tim.h>

// 8 clocks of the timer
#define FILTER 3U

static const struct pbl_qdec_stm32 *prv_tim(const struct pbl_qdec *qdec) {
  return PBL_CONTAINER_OF(qdec, const struct pbl_qdec_stm32, qdec);
}

// The change since the last read, in the width of the counter, extends the count
static int32_t prv_get_count(const struct pbl_qdec *qdec) {
  const struct pbl_qdec_stm32 *tim = prv_tim(qdec);
  struct pbl_qdec_stm32_state *st = tim->state;
  uint32_t mask = st->mask;
  uint32_t cnt;
  uint32_t delta;
  int32_t count;

  pbl_irq_lock();
  cnt = pbl_readl(tim->base + STM32_TIM_CNT_OFFSET) & mask;
  delta = (cnt - st->last) & mask;
  st->last = cnt;
  // Sign-extend from the width of the counter
  if ((delta & ~(mask >> 1)) != 0U) {
    delta |= ~mask;
  }
  st->count += (int32_t)delta;
  count = st->count;
  pbl_irq_unlock();

  return count;
}

const struct pbl_qdec_ops pbl_qdec_stm32_ops = {
  .get_count = prv_get_count,
};

int pbl_qdec_stm32_init(const struct pbl_device *dev) {
  const struct pbl_qdec_stm32 *tim = PBL_CONTAINER_OF(dev, const struct pbl_qdec_stm32, qdec.dev);
  int ret;

  ret = pbl_clk_enable(&tim->clk);
  if (ret != 0) {
    return ret;
  }

  ret = pbl_pinctrl_select_state(&tim->pinctrl, PBL_PINCTRL_STATE_DEFAULT);
  if (ret != 0) {
    return ret;
  }

  // The width of the counter, what its auto-reload register keeps
  pbl_writel(UINT32_MAX, tim->base + STM32_TIM_ARR_OFFSET);
  tim->state->mask = pbl_readl(tim->base + STM32_TIM_ARR_OFFSET);

  pbl_writel(PBL_FIELD_PREP(TIM_CCMR_CCS_MASK(0), TIM_CCMR_CCS_TI) |
                 PBL_FIELD_PREP(TIM_CCMR_ICF_MASK(0), FILTER) |
                 PBL_FIELD_PREP(TIM_CCMR_CCS_MASK(1), TIM_CCMR_CCS_TI) |
                 PBL_FIELD_PREP(TIM_CCMR_ICF_MASK(1), FILTER),
             tim->base + STM32_TIM_CCMR1_OFFSET);
  pbl_writel(PBL_FIELD_PREP(TIM_SMCR_SMS_MASK, TIM_SMCR_SMS_ENCODER_X4),
             tim->base + STM32_TIM_SMCR_OFFSET);
  pbl_writel(0U, tim->base + STM32_TIM_CNT_OFFSET);
  pbl_writel(TIM_CR1_CEN, tim->base + STM32_TIM_CR1_OFFSET);

  return 0;
}

#include PBL_DT_INSTANCES(st_stm32_timer_counter)
