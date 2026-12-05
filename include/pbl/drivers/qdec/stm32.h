/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/drivers/clk.h>
#include <pbl/drivers/pinctrl.h>
#include <pbl/drivers/qdec/driver.h>

/**
 * @defgroup drivers_qdec_stm32 STM32 timer counter
 * @ingroup drivers_qdec
 * @brief @ref drivers_qdec driver for the encoder mode of the STM32 timers.
 *
 * Channels 1 and 2 of a timer take A and B, filtered over 8 clocks, and the counter counts
 * their edges. A 16-bit counter is extended to 32 bits as it is read.
 *
 * @code{.c}
 * PBL_QDEC_STM32_DEFINE(s_tim4, "tim4", 0x40000800, PBL_CLK(STM32G4_RCC, STM32G4_CLK_TIM4),
 *                       &s_tim4_default);
 * @endcode
 * @{
 */

/** @cond INTERNAL_HIDDEN */
struct pbl_qdec_stm32_state {
  uint32_t last;
  int32_t count;
  uint32_t mask;
};
/** @endcond */

/** @brief STM32 timer counter. */
struct pbl_qdec_stm32 {
  /** Decoder. */
  struct pbl_qdec qdec;
  /** Timer registers. */
  uintptr_t base;
  /** Timer clock. */
  struct pbl_clk clk;
  /** Input pins. */
  struct pbl_pinctrl pinctrl;
  /** Runtime state. */
  struct pbl_qdec_stm32_state *state;
};

/** @cond INTERNAL_HIDDEN */
extern const struct pbl_qdec_ops pbl_qdec_stm32_ops;
int pbl_qdec_stm32_init(const struct pbl_device *dev);
/** @endcond */

/**
 * @brief Define an STM32 timer counter.
 *
 * @param sym Symbol of the instance.
 * @param _name Name.
 * @param _base Timer registers.
 * @param _clk Timer clock, from PBL_CLK().
 * @param _pinctrl Input pin state, from PBL_PINCTRL_STATE_DEFINE().
 */
#define PBL_QDEC_STM32_DEFINE(sym, _name, _base, _clk, _pinctrl)                                  \
  PBL_QDEC_STATE_DEFINE(sym);                                                                     \
  static struct pbl_qdec_stm32_state sym##_stm32_state;                                           \
  PBL_DEVICE_INSTANCE(sym, struct pbl_qdec_stm32, struct pbl_qdec, qdec) {                        \
    .qdec = PBL_QDEC_INIT(sym, _name, pbl_qdec_stm32_init, &pbl_qdec_stm32_ops), .base = (_base), \
    .clk = _clk, .pinctrl = PBL_PINCTRL(_pinctrl, nullptr, 0), .state = &sym##_stm32_state,       \
  }

/** @} */
