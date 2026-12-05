/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>

#include <pbl/drivers/mcpwm/driver.h>
#include <pbl/kernel/compiler.h>
#include <pbl/kernel/section.h>
#include <pbl/util/bits.h>

PBL_DEVICE_CLASS_DEFINE(pbl_mcpwm_class, "mcpwm");

int pbl_mcpwm_configure(const struct pbl_mcpwm *pwm, uint32_t period, uint32_t channels) {
  int32_t ret;

  if (!pbl_device_is_ready(&pwm->dev)) {
    return -ENODEV;
  }

  if (pwm->state->running) {
    return -EBUSY;
  }

  if (period == 0U || channels == 0U ||
      (channels & ~PBL_GENMASK(pwm->num_channels - 1U, 0)) != 0U) {
    return -EINVAL;
  }

  ret = pwm->ops->configure(pwm, period, channels);
  if (ret < 0) {
    return (int)ret;
  }

  pwm->state->frequency = (uint32_t)ret;

  return 0;
}

int pbl_mcpwm_start(const struct pbl_mcpwm *pwm) {
  if (pwm->state->running) {
    return -EALREADY;
  }

  pwm->ops->start(pwm);
  pwm->state->running = true;

  return 0;
}

int pbl_mcpwm_stop(const struct pbl_mcpwm *pwm) {
  if (!pwm->state->running) {
    return -EALREADY;
  }

  pwm->ops->stop(pwm);
  pwm->state->running = false;

  return 0;
}

void pbl_mcpwm_set_outputs(const struct pbl_mcpwm *pwm, bool on) {
  pwm->ops->set_outputs(pwm, on);
}

PBL_SECTION_HOT void pbl_mcpwm_set_duty(const struct pbl_mcpwm *pwm, uint8_t channel, float duty) {
  if (duty < 0.0f) {
    duty = 0.0f;
  } else if (duty > 1.0f) {
    duty = 1.0f;
  }

  pwm->ops->set_duty(pwm, channel, duty);
}

// Out of line, for the common path to save no registers
PBL_NOINLINE static void prv_set_each(const struct pbl_mcpwm *pwm, const uint8_t *channels,
                                      const float *duties, size_t num) {
  for (size_t n = 0U; n < num; n++) {
    pbl_mcpwm_set_duty(pwm, channels[n], duties[n]);
  }
}

PBL_SECTION_HOT void pbl_mcpwm_set_duties(const struct pbl_mcpwm *pwm, const uint8_t *channels,
                                          const float *duties, size_t num) {
  if (pwm->ops->set_duties == nullptr) {
    prv_set_each(pwm, channels, duties, num);
    return;
  }

  pwm->ops->set_duties(pwm, channels, duties, num);
}

int pbl_mcpwm_get_trigger(const struct pbl_mcpwm *pwm, uint32_t *trigger) {
  if (pwm->ops->get_trigger == nullptr) {
    return -ENOTSUP;
  }

  return pwm->ops->get_trigger(pwm, trigger);
}

uint32_t pbl_mcpwm_get_frequency(const struct pbl_mcpwm *pwm) {
  return pwm->state->frequency;
}
