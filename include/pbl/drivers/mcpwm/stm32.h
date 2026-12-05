/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/drivers/clk.h>
#include <pbl/drivers/mcpwm/driver.h>
#include <pbl/drivers/pinctrl.h>

/**
 * @defgroup drivers_mcpwm_stm32 STM32 advanced-control timer
 * @ingroup drivers_mcpwm
 * @brief @ref drivers_mcpwm driver for the STM32 advanced-control timers, TIM1 and TIM8.
 *
 * Channels 1 to 3, numbered 0 to 2, in PWM mode 1, center-aligned, their compare values loaded
 * at the bottom of the count. Channel 4 is the trigger: it rises just before the top of the
 * count, as TRGO.
 *
 * @code{.c}
 * PBL_MCPWM_STM32_DEFINE(s_tim1, "tim1", 0x40012c00, PBL_CLK(STM32G4_RCC, STM32G4_CLK_TIM1), 0,
 *                        &s_tim1_default);
 * @endcode
 * @{
 */

/** @cond INTERNAL_HIDDEN */
struct pbl_mcpwm_stm32_state {
  uint32_t arr;
};
/** @endcond */

/** @brief STM32 advanced-control timer. */
struct pbl_mcpwm_stm32 {
  /** Controller. */
  struct pbl_mcpwm pwm;
  /** Timer registers. */
  uintptr_t base;
  /** Timer clock. */
  struct pbl_clk clk;
  /** Index of the timer, as its trigger node numbers it, or UINT8_MAX for none. */
  uint8_t index;
  /** Output pins. */
  struct pbl_pinctrl pinctrl;
  /** Runtime state. */
  struct pbl_mcpwm_stm32_state *state;
};

/** @cond INTERNAL_HIDDEN */
extern const struct pbl_mcpwm_ops pbl_mcpwm_stm32_ops;
int pbl_mcpwm_stm32_init(const struct pbl_device *dev);
/** @endcond */

/**
 * @brief Define an STM32 advanced-control timer.
 *
 * @param sym Symbol of the instance.
 * @param _name Name.
 * @param _base Timer registers.
 * @param _clk Timer clock, from PBL_CLK().
 * @param _index Index of the timer for its triggers, 0 for TIM1, or UINT8_MAX for none.
 * @param _pinctrl Output pin state, from PBL_PINCTRL_STATE_DEFINE().
 */
#define PBL_MCPWM_STM32_DEFINE(sym, _name, _base, _clk, _index, _pinctrl)                          \
  PBL_MCPWM_STATE_DEFINE(sym);                                                                     \
  static struct pbl_mcpwm_stm32_state sym##_stm32_state;                                           \
  PBL_DEVICE_INSTANCE(sym, struct pbl_mcpwm_stm32, struct pbl_mcpwm, pwm) {                        \
    .pwm = PBL_MCPWM_INIT(sym, _name, pbl_mcpwm_stm32_init, &pbl_mcpwm_stm32_ops, 3),              \
    .base = (_base), .clk = _clk, .index = (_index), .pinctrl = PBL_PINCTRL(_pinctrl, nullptr, 0), \
    .state = &sym##_stm32_state,                                                                   \
  }

/** @} */
