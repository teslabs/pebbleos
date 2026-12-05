/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <stdint.h>

#include <pbl/devicetree.h>
#include <pbl/drivers/mcpwm/stm32.h>
#include <pbl/kernel/mmio.h>
#include <pbl/soc/st/trigger.h>
#include <pbl/util/bits.h>
#include <pbl/util/misc.h>
#include <pbl/util/units.h>

#include <hardware/stm32_tim.h>

#define TRIGGER_CHANNEL 3U

static const struct pbl_mcpwm_stm32 *prv_tim(const struct pbl_mcpwm *pwm) {
  return PBL_CONTAINER_OF(pwm, const struct pbl_mcpwm_stm32, pwm);
}

static inline void prv_putreg(const struct pbl_mcpwm_stm32 *tim, uint32_t offset, uint32_t value) {
  pbl_writel(value, tim->base + offset);
}

static uint32_t prv_ccmr(uint32_t channels, uint8_t first) {
  uint32_t ccmr = 0U;

  for (uint8_t ch = first; ch < first + 2U; ch++) {
    uint32_t mode = (ch == TRIGGER_CHANNEL) ? TIM_CCMR_OCM_PWM2 : TIM_CCMR_OCM_PWM1;

    if (ch == TRIGGER_CHANNEL || (channels & PBL_BIT(ch)) != 0U) {
      ccmr |= PBL_FIELD_PREP(TIM_CCMR_OCM_MASK(ch), mode) | TIM_CCMR_OCPE(ch);
    }
  }

  return ccmr;
}

static int32_t prv_configure(const struct pbl_mcpwm *pwm, uint32_t period, uint32_t channels) {
  const struct pbl_mcpwm_stm32 *tim = prv_tim(pwm);
  uint32_t ccer = 0U;
  uint64_t rate_mhz;
  uint64_t rate;
  uint64_t arr;
  int ret;

  ret = pbl_clk_get_rate(&tim->clk, &rate_mhz);
  if (ret != 0) {
    return ret;
  }
  rate = rate_mhz / 1000U;

  // Up then down: two counts per tick of the period
  arr = (rate * period) / (2U * (uint64_t)PBL_NSEC_PER_SEC);
  if (arr < 2U || arr > UINT16_MAX) {
    return -EINVAL;
  }
  tim->state->arr = (uint32_t)arr;

  for (uint8_t ch = 0U; ch < 3U; ch++) {
    if ((channels & PBL_BIT(ch)) != 0U) {
      ccer |= TIM_CCER_CCE(ch);
      prv_putreg(tim, STM32_TIM_CCR_OFFSET(ch), (uint32_t)arr / 2U);
    }
  }

  prv_putreg(tim, STM32_TIM_CR1_OFFSET,
             PBL_FIELD_PREP(TIM_CR1_CMS_MASK, TIM_CR1_CMS_CENTER1) | TIM_CR1_ARPE);
  prv_putreg(tim, STM32_TIM_CR2_OFFSET, PBL_FIELD_PREP(TIM_CR2_MMS_MASK, TIM_CR2_MMS_OC4REF));
  prv_putreg(tim, STM32_TIM_PSC_OFFSET, 0U);
  prv_putreg(tim, STM32_TIM_ARR_OFFSET, (uint32_t)arr);
  // An update every other turn of the count: at the bottom, from a start at 0
  prv_putreg(tim, STM32_TIM_RCR_OFFSET, 1U);
  prv_putreg(tim, STM32_TIM_CCMR1_OFFSET, prv_ccmr(channels, 0U));
  prv_putreg(tim, STM32_TIM_CCMR2_OFFSET, prv_ccmr(channels, 2U));
  prv_putreg(tim, STM32_TIM_CCR_OFFSET(TRIGGER_CHANNEL), (uint32_t)arr - 1U);
  prv_putreg(tim, STM32_TIM_CCER_OFFSET, ccer);
  // Outputs low while off
  prv_putreg(tim, STM32_TIM_BDTR_OFFSET, TIM_BDTR_OSSI | TIM_BDTR_OSSR);
  prv_putreg(tim, STM32_TIM_EGR_OFFSET, TIM_EGR_UG);

  return (int32_t)(rate / (2U * arr));
}

static void prv_start(const struct pbl_mcpwm *pwm) {
  pbl_modifyl(0U, TIM_CR1_CEN, prv_tim(pwm)->base + STM32_TIM_CR1_OFFSET);
}

static void prv_stop(const struct pbl_mcpwm *pwm) {
  const struct pbl_mcpwm_stm32 *tim = prv_tim(pwm);

  pbl_modifyl(TIM_BDTR_MOE, 0U, tim->base + STM32_TIM_BDTR_OFFSET);
  pbl_modifyl(TIM_CR1_CEN, 0U, tim->base + STM32_TIM_CR1_OFFSET);
}

static void prv_set_outputs(const struct pbl_mcpwm *pwm, bool on) {
  pbl_modifyl(TIM_BDTR_MOE, on ? TIM_BDTR_MOE : 0U, prv_tim(pwm)->base + STM32_TIM_BDTR_OFFSET);
}

static void prv_set_duty(const struct pbl_mcpwm *pwm, uint8_t channel, float duty) {
  const struct pbl_mcpwm_stm32 *tim = prv_tim(pwm);

  prv_putreg(tim, STM32_TIM_CCR_OFFSET(channel), (uint32_t)(duty * (float)tim->state->arr));
}

static int prv_get_trigger(const struct pbl_mcpwm *pwm, uint32_t *trigger) {
  const struct pbl_mcpwm_stm32 *tim = prv_tim(pwm);

  if (tim->index == UINT8_MAX) {
    return -ENOTSUP;
  }

  *trigger = PBL_SOC_ST_TRIGGER(tim->index, PBL_SOC_ST_TRIGGER_TRGO);

  return 0;
}

const struct pbl_mcpwm_ops pbl_mcpwm_stm32_ops = {
  .configure = prv_configure,
  .start = prv_start,
  .stop = prv_stop,
  .set_outputs = prv_set_outputs,
  .set_duty = prv_set_duty,
  .get_trigger = prv_get_trigger,
};

int pbl_mcpwm_stm32_init(const struct pbl_device *dev) {
  const struct pbl_mcpwm_stm32 *tim = PBL_CONTAINER_OF(dev, const struct pbl_mcpwm_stm32, pwm.dev);
  int ret;

  ret = pbl_clk_enable(&tim->clk);
  if (ret != 0) {
    return ret;
  }

  // Low while off, before the pins are given to the timer
  prv_putreg(tim, STM32_TIM_BDTR_OFFSET, TIM_BDTR_OSSI | TIM_BDTR_OSSR);

  return pbl_pinctrl_select_state(&tim->pinctrl, PBL_PINCTRL_STATE_DEFAULT);
}

#include PBL_DT_INSTANCES(st_stm32_pwm)
