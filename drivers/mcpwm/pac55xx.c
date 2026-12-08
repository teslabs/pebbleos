/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <stdint.h>

#include <pbl/devicetree.h>
#include <pbl/drivers/mcpwm/pac55xx.h>
#include <pbl/kernel/mmio.h>
#include <pbl/kernel/section.h>
#include <pbl/soc/pac/trigger.h>
#include <pbl/util/bits.h>
#include <pbl/util/math.h>
#include <pbl/util/misc.h>
#include <pbl/util/units.h>

#define TIMER_CTL_OFFSET       0x000U
#define TIMER_PRD_OFFSET       0x008U
#define TIMER_CCTL_OFFSET(n)   (0x100U + 8U * (n))
#define TIMER_CCTR_OFFSET(n)   (0x104U + 8U * (n))
#define TIMER_DTGCTL_OFFSET(n) (0x200U + 4U * (n))

#define TIMER_CTL_MODE_MASK   PBL_GENMASK(1, 0)
#define TIMER_CTL_MODE_UPDOWN 2U
#define TIMER_CTL_LATCH       PBL_BIT(11)
// Holds the count at 0 while set
#define TIMER_CTL_CLR PBL_BIT(12)

// A compare value past it stays fully on
#define TIMER_PRD_MAX (UINT16_MAX - 1U)

#define TIMER_DTGCTL_RED_MASK PBL_GENMASK(11, 0)
#define TIMER_DTGCTL_FED_MASK PBL_GENMASK(27, 16)
#define TIMER_DTGCTL_DTEN     PBL_BIT(31)

#define DTG_TICKS_MAX 4095U

// Compare unit n + 4 makes the pair of dead-time generator n
#define CHANNEL_CCR(ch) ((ch) + 4U)

// Units 0 to 3 drive no pin with the dead-time generators on, so one triggers the ADC
#define TRIGGER_CCR 3U

static const struct pbl_mcpwm_pac55xx *prv_tim(const struct pbl_mcpwm *pwm) {
  return PBL_CONTAINER_OF(pwm, const struct pbl_mcpwm_pac55xx, pwm);
}

static inline void prv_putreg(const struct pbl_mcpwm_pac55xx *tim, uint32_t offset,
                              uint32_t value) {
  pbl_writel(value, tim->base + offset);
}

static int32_t prv_configure(const struct pbl_mcpwm *pwm, uint32_t period, uint32_t channels) {
  const struct pbl_mcpwm_pac55xx *tim = prv_tim(pwm);
  uint64_t rate_mhz;
  uint64_t rate;
  uint64_t prd;
  uint64_t dead;
  int ret;

  ret = pbl_clk_get_rate(&tim->clk, &rate_mhz);
  if (ret != 0) {
    return ret;
  }
  rate = rate_mhz / PBL_MILLIHZ_PER_HZ;

  // Up then down: two counts per tick of the period
  prd = (rate * period) / (2U * (uint64_t)PBL_NSEC_PER_SEC);
  if (prd < 2U || prd > TIMER_PRD_MAX) {
    return -EINVAL;
  }

  dead = PBL_DIV_ROUND_UP(rate * tim->dead_time, (uint64_t)PBL_NSEC_PER_SEC);
  if (dead > DTG_TICKS_MAX) {
    return -EINVAL;
  }

  tim->state->period = (uint32_t)prd;

  // Stopped, on PCLK undivided, the period and compare values latched at the bottom, the
  // high side of a pair on while the count is below its compare value
  prv_putreg(tim, TIMER_CTL_OFFSET, TIMER_CTL_CLR);
  prv_putreg(tim, TIMER_PRD_OFFSET, (uint32_t)prd);

  for (uint8_t ch = 0U; ch < 4U; ch++) {
    if ((channels & PBL_BIT(ch)) == 0U) {
      prv_putreg(tim, TIMER_DTGCTL_OFFSET(ch), 0U);
      continue;
    }

    prv_putreg(tim, TIMER_CCTL_OFFSET(CHANNEL_CCR(ch)), 0U);
    prv_putreg(tim, TIMER_CCTR_OFFSET(CHANNEL_CCR(ch)), (uint32_t)prd / 2U);
    prv_putreg(tim, TIMER_DTGCTL_OFFSET(ch),
               TIMER_DTGCTL_DTEN | PBL_FIELD_PREP(TIMER_DTGCTL_RED_MASK, dead) |
                   PBL_FIELD_PREP(TIMER_DTGCTL_FED_MASK, dead));
  }

  // Falls a count before the top, in the middle of the period
  prv_putreg(tim, TIMER_CCTL_OFFSET(TRIGGER_CCR), 0U);
  prv_putreg(tim, TIMER_CCTR_OFFSET(TRIGGER_CCR), (uint32_t)prd - 1U);

  prv_putreg(tim, TIMER_CTL_OFFSET, TIMER_CTL_CLR | TIMER_CTL_LATCH);

  return (int32_t)(rate / (2U * prd));
}

static void prv_set_outputs(const struct pbl_mcpwm *pwm, bool on) {
  const struct pbl_mcpwm_pac55xx *tim = prv_tim(pwm);

  (void)pbl_pinctrl_select_state(&tim->pinctrl,
                                 on ? PBL_PINCTRL_STATE_DEFAULT : PBL_PINCTRL_STATE_SLEEP);
}

static void prv_start(const struct pbl_mcpwm *pwm) {
  const struct pbl_mcpwm_pac55xx *tim = prv_tim(pwm);

  // Released from 0
  prv_putreg(tim, TIMER_CTL_OFFSET,
             TIMER_CTL_LATCH | PBL_FIELD_PREP(TIMER_CTL_MODE_MASK, TIMER_CTL_MODE_UPDOWN));
}

static void prv_stop(const struct pbl_mcpwm *pwm) {
  prv_set_outputs(pwm, false);
  prv_putreg(prv_tim(pwm), TIMER_CTL_OFFSET, TIMER_CTL_CLR);
}

// Clamped in counts, where it costs less than in fractions of the period; past the top for
// fully on, as the count reaches the top
static inline uint32_t prv_count(int32_t period, float duty) {
  int32_t count = (int32_t)(duty * (float)period);

  return (count >= period) ? (uint32_t)period + 1U : (uint32_t)PBL_MAX(count, 0);
}

PBL_SECTION_HOT static void prv_set_duty(const struct pbl_mcpwm *pwm, uint8_t channel, float duty) {
  const struct pbl_mcpwm_pac55xx *tim = prv_tim(pwm);

  prv_putreg(tim, TIMER_CCTR_OFFSET(CHANNEL_CCR(channel)),
             prv_count((int32_t)tim->state->period, duty));
}

// The compare registers load their shadows together, as the counter returns to 0
PBL_SECTION_HOT static void prv_set_duties(const struct pbl_mcpwm *pwm, const uint8_t *channels,
                                           const float *duties, size_t num) {
  const struct pbl_mcpwm_pac55xx *tim = prv_tim(pwm);
  int32_t period = (int32_t)tim->state->period;

  for (size_t n = 0U; n < num; n++) {
    prv_putreg(tim, TIMER_CCTR_OFFSET(CHANNEL_CCR(channels[n])), prv_count(period, duties[n]));
  }
}

static int prv_get_trigger(const struct pbl_mcpwm *pwm, uint32_t *trigger) {
  *trigger =
      PBL_SOC_PAC_TRIGGER(prv_tim(pwm)->adc_trigger + TRIGGER_CCR, PBL_SOC_PAC_TRIGGER_FALLING);

  return 0;
}

const struct pbl_mcpwm_ops pbl_mcpwm_pac55xx_ops = {
  .configure = prv_configure,
  .start = prv_start,
  .stop = prv_stop,
  .set_outputs = prv_set_outputs,
  .set_duty = prv_set_duty,
  .set_duties = prv_set_duties,
  .get_trigger = prv_get_trigger,
};

int pbl_mcpwm_pac55xx_init(const struct pbl_device *dev) {
  const struct pbl_mcpwm_pac55xx *tim =
      PBL_CONTAINER_OF(dev, const struct pbl_mcpwm_pac55xx, pwm.dev);
  int ret;

  ret = pbl_clk_init(&tim->clk);
  if (ret != 0) {
    return ret;
  }

  ret = pbl_clk_enable(&tim->clk);
  if (ret != 0) {
    return ret;
  }

  prv_putreg(tim, TIMER_CTL_OFFSET, TIMER_CTL_CLR);

  return pbl_pinctrl_select_state(&tim->pinctrl, PBL_PINCTRL_STATE_SLEEP);
}

#include PBL_DT_INSTANCES(qorvo_pac55723_timer)
