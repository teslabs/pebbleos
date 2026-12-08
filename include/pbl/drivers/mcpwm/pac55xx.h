/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/drivers/clk.h>
#include <pbl/drivers/mcpwm/driver.h>
#include <pbl/drivers/pinctrl.h>

/**
 * @defgroup drivers_mcpwm_pac55xx PAC55XX PWM timers
 * @ingroup drivers_mcpwm
 * @brief @ref drivers_mcpwm driver for Timers A to D of the Qorvo PAC55XX.
 *
 * A channel is a dead-time generator: compare unit n + 4 makes its complementary pair, PWMn the
 * low side and PWMn+4 the high side. Compare unit 3 is the trigger, whose output no pin takes
 * once its dead-time generator makes a pair. Off, the outputs are in the sleep pin state.
 * @{
 */

/** @cond INTERNAL_HIDDEN */
struct pbl_mcpwm_pac55xx_state {
  uint32_t period;
};
/** @endcond */

/** @brief PAC55XX PWM timer. */
struct pbl_mcpwm_pac55xx {
  /** Controller. */
  struct pbl_mcpwm pwm;
  /** Registers. */
  uintptr_t base;
  /** Timer clock, PCLK. */
  struct pbl_clk clk;
  /** ADC sequencer trigger of compare unit 0. */
  uint8_t adc_trigger;
  /** Dead time, in nanoseconds. */
  uint32_t dead_time;
  /** Output pins, on and off. */
  struct pbl_pinctrl pinctrl;
  /** Runtime state. */
  struct pbl_mcpwm_pac55xx_state *state;
};

/** @cond INTERNAL_HIDDEN */
extern const struct pbl_mcpwm_ops pbl_mcpwm_pac55xx_ops;
int pbl_mcpwm_pac55xx_init(const struct pbl_device *dev);
/** @endcond */

/**
 * @brief Define a PAC55XX PWM timer.
 *
 * @param sym Symbol of the controller.
 * @param _name Name.
 * @param _base Registers.
 * @param _clk Timer clock, from PBL_CLK().
 * @param _adc_trigger ADC sequencer trigger of compare unit 0.
 * @param _dead_time Dead time, in nanoseconds.
 * @param _pinctrl Pin control state of the outputs on.
 * @param _pinctrl_sleep Pin control state of the outputs off, driven low.
 */
#define PBL_MCPWM_PAC55XX_DEFINE(sym, _name, _base, _clk, _adc_trigger, _dead_time, _pinctrl, \
                                 _pinctrl_sleep)                                              \
  PBL_MCPWM_STATE_DEFINE(sym);                                                                \
  static struct pbl_mcpwm_pac55xx_state sym##_pac55xx_state;                                  \
  PBL_DEVICE_INSTANCE(sym, struct pbl_mcpwm_pac55xx, struct pbl_mcpwm, pwm) {                 \
    .pwm = PBL_MCPWM_INIT(sym, _name, pbl_mcpwm_pac55xx_init, &pbl_mcpwm_pac55xx_ops, 4),     \
    .base = (_base), .clk = _clk, .adc_trigger = (_adc_trigger), .dead_time = (_dead_time),   \
    .pinctrl = PBL_PINCTRL(_pinctrl, _pinctrl_sleep, 0), .state = &sym##_pac55xx_state,       \
  }

/** @} */
