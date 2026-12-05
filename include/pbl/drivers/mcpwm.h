/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <pbl/device.h>

/**
 * @defgroup drivers_mcpwm Motor control PWM
 * @ingroup drivers
 * @brief Synchronized PWM outputs, as the half-bridges of a motor take them.
 *
 * A motor control PWM is a struct pbl_mcpwm device whose channels share one counter, counting up
 * then down, so each output is centered in the period. A consumer configures the period and the
 * channels it uses, starts the counter, then turns the outputs on; duty cycles change from any
 * context, an interrupt included, and take effect at the next period. Its trigger fires at the
 * middle of each period, where every output is low, for an ADC to sample there:
 *
 * @code{.c}
 * static const struct pbl_mcpwm_channel s_in1 = PBL_MCPWM_CHANNEL(&s_tim1.pwm, 0, 50000, 0);
 *
 * ret = pbl_mcpwm_configure(s_in1.ctrl, s_in1.period, PBL_BIT(0) | PBL_BIT(1) | PBL_BIT(2));
 * ret = pbl_mcpwm_get_trigger(s_in1.ctrl, &trigger);
 * ret = pbl_mcpwm_start(s_in1.ctrl);
 * ret = pbl_mcpwm_set_outputs(s_in1.ctrl, true);
 *
 * pbl_mcpwm_set_duty(s_in1.ctrl, s_in1.channel, 0.25f);
 * @endcode
 *
 * Outputs that are off are driven low. A device belongs to one consumer.
 * @{
 */

struct pbl_mcpwm;

/** @brief A channel, as a devicetree @c pwms entry gives it. */
struct pbl_mcpwm_channel {
  /** Controller. */
  const struct pbl_mcpwm *ctrl;
  /** Channel, from 0. */
  uint8_t channel;
  /** Period, in nanoseconds. */
  uint32_t period;
  /** Flags, of <dt-bindings/pwm/pwm.h>. */
  uint32_t flags;
};

/** @brief Initializer for a struct pbl_mcpwm_channel. */
#define PBL_MCPWM_CHANNEL(_ctrl, _channel, _period, _flags) \
  {.ctrl = (_ctrl), .channel = (_channel), .period = (_period), .flags = (_flags)}

/**
 * @brief Configure the period and the channels, stopped, outputs off, duty cycles at 50 %.
 *
 * @param pwm Controller.
 * @param period Period, in nanoseconds.
 * @param channels Mask of the channels used.
 * @return 0, @c -ENODEV if not ready, @c -EBUSY if running, @c -EINVAL for a period or channels
 * the controller lacks, or another negative errno.
 */
int pbl_mcpwm_configure(const struct pbl_mcpwm *pwm, uint32_t period, uint32_t channels);

/**
 * @brief Start counting, the outputs left as they are.
 *
 * @param pwm Controller.
 * @return 0, or @c -EALREADY if running.
 */
int pbl_mcpwm_start(const struct pbl_mcpwm *pwm);

/**
 * @brief Turn the outputs off and stop counting.
 *
 * @param pwm Controller.
 * @return 0, or @c -EALREADY if stopped.
 */
int pbl_mcpwm_stop(const struct pbl_mcpwm *pwm);

/**
 * @brief Turn the outputs on or off at once; callable from an interrupt.
 *
 * @param pwm Controller.
 * @param on Whether the outputs follow their duty cycles.
 */
void pbl_mcpwm_set_outputs(const struct pbl_mcpwm *pwm, bool on);

/**
 * @brief Set the duty cycle of a channel from the next period; callable from an interrupt.
 *
 * @param pwm Controller.
 * @param channel Channel.
 * @param duty Fraction of the period the output is high, clamped to 0 to 1.
 */
void pbl_mcpwm_set_duty(const struct pbl_mcpwm *pwm, uint8_t channel, float duty);

/**
 * @brief Set the duty cycles of channels together, from the next period; callable from an
 * interrupt.
 *
 * Controllers that can start them all in the same period do; others set them one by one.
 *
 * @param pwm Controller.
 * @param channels Channels.
 * @param duties Fraction of the period each output is high, clamped to 0 to 1.
 * @param num Number of channels.
 */
void pbl_mcpwm_set_duties(const struct pbl_mcpwm *pwm, const uint8_t *channels, const float *duties,
                          size_t num);

/**
 * @brief Get the trigger firing at the middle of each period.
 *
 * @param pwm Controller.
 * @param[out] trigger Trigger, a SoC specific number, for an ADC sequence.
 * @return 0, or @c -ENOTSUP if the controller gives none.
 */
int pbl_mcpwm_get_trigger(const struct pbl_mcpwm *pwm, uint32_t *trigger);

/**
 * @brief Get the frequency of the periods, as configured.
 *
 * @param pwm Controller.
 * @return Frequency in Hz, 0 before it is configured.
 */
uint32_t pbl_mcpwm_get_frequency(const struct pbl_mcpwm *pwm);

/** @} */
