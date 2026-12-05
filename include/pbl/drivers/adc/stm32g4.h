/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/drivers/adc/driver.h>
#include <pbl/drivers/clk.h>
#include <pbl/drivers/pinctrl.h>
#include <pbl/kernel/irq.h>

/**
 * @defgroup drivers_adc_stm32g4 STM32G4 ADC
 * @ingroup drivers_adc
 * @brief @ref drivers_adc driver for the ADCs of the STM32G4.
 *
 * 12-bit conversions, clocked from HCLK / 4. Reads convert one channel of the regular group;
 * triggered sequences are its injected group, of up to four channels, on the rising edge of a
 * timer trigger, @ref soc_st_trigger. All channels sample for 12.5 cycles, short enough for a
 * sequence to fit in the window of a PWM period, long enough for a low impedance source.
 *
 * The pair of ADCs shares an interrupt, which only one of them may take for now.
 *
 * @code{.c}
 * PBL_PINCTRL_STATE_DEFINE(s_adc1_default, ...);
 * PBL_ADC_STM32G4_DEFINE(s_adc1, "adc1", 0x50000000, 0x0, PBL_CLK(STM32G4_RCC, STM32G4_CLK_ADC12),
 *                        18, 3300000, &s_adc1_default);
 * @endcode
 * @{
 */

/** @cond INTERNAL_HIDDEN */
struct pbl_adc_stm32g4_state {
  uint8_t num_channels;
};
/** @endcond */

/** @brief STM32G4 ADC. */
struct pbl_adc_stm32g4 {
  /** ADC. */
  struct pbl_adc adc;
  /** ADC registers. */
  uintptr_t base;
  /** Registers of the pair. */
  uintptr_t block;
  /** Bus clock of the pair. */
  struct pbl_clk clk;
  /** Interrupt of the pair. */
  pbl_irq_t irq;
  /** Full scale, VREF+, in microvolts. */
  uint32_t vref_uv;
  /** Analog input pins. */
  struct pbl_pinctrl pinctrl;
  /** Runtime state. */
  struct pbl_adc_stm32g4_state *state;
};

/** @cond INTERNAL_HIDDEN */
#define PBL_ADC_STM32G4_NUM_CHANNELS 19U

extern const struct pbl_adc_ops pbl_adc_stm32g4_ops;
void pbl_adc_stm32g4_irq_handler(const struct pbl_adc_stm32g4 *adc);
/** @endcond */

/**
 * @brief Define an STM32G4 ADC.
 *
 * @param sym Symbol of the ADC.
 * @param _name Name.
 * @param _block Registers of the pair.
 * @param _offset Offset of the ADC in the pair.
 * @param _clk Bus clock of the pair, from PBL_CLK().
 * @param _irq Interrupt of the pair.
 * @param _vref_uv Full scale, in microvolts.
 * @param _pinctrl Analog input pin state, from PBL_PINCTRL_STATE_DEFINE(), or NULL.
 */
#define PBL_ADC_STM32G4_DEFINE(sym, _name, _block, _offset, _clk, _irq, _vref_uv, _pinctrl)        \
  PBL_ADC_STATE_DEFINE(sym);                                                                       \
  static struct pbl_adc_stm32g4_state sym##_stm32g4_state;                                         \
  PBL_DEVICE_INSTANCE(sym, struct pbl_adc_stm32g4, struct pbl_adc, adc){                           \
    .adc = PBL_ADC_INIT(sym, _name, nullptr, &pbl_adc_stm32g4_ops, PBL_ADC_STM32G4_NUM_CHANNELS),  \
    .base = (_block) + (_offset),                                                                  \
    .block = (_block),                                                                             \
    .clk = _clk,                                                                                   \
    .irq = (_irq),                                                                                 \
    .vref_uv = (_vref_uv),                                                                         \
    .pinctrl = PBL_PINCTRL(_pinctrl, nullptr, 0),                                                  \
    .state = &sym##_stm32g4_state,                                                                 \
  };                                                                                               \
  PBL_IRQ_CONNECT_NUM(_irq, CONFIG_ADC_STM32G4_IRQ_PRIO, pbl_adc_stm32g4_irq_handler, &sym##_inst, \
                      0)

/** @} */
