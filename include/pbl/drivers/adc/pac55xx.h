/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/drivers/adc/driver.h>
#include <pbl/drivers/clk.h>
#include <pbl/drivers/nvmem.h>
#include <pbl/drivers/pinctrl.h>
#include <pbl/kernel/irq.h>

/**
 * @defgroup drivers_adc_pac55xx PAC55XX ADC
 * @ingroup drivers_adc
 * @brief @ref drivers_adc driver for the ADC and sequencer of the Qorvo PAC55XX.
 *
 * Channels 0 to 7 are inputs ADC0 to ADC7. Channels 8 to 23 are the inputs of the multiplexer of
 * the analog front end, which ADC0 converts: 8 to 10 the differential amplifiers AIO10, AIO32
 * and AIO54, 11 to 22 the analog bus AB1 to AB12, 23 half the reference. The front end drives
 * them once its signal manager is on.
 *
 * A triggered sequence runs on the sequencer, which sends the multiplexer its selections over
 * the EMUX: the driver gives each selection a conversion to settle and holds the differential
 * amplifiers from the trigger until each is converted, so they are sampled together.
 *
 * Samples take the gain and offset trimmed in the factory, when they are plausible.
 * @{
 */

/** @brief Channels of a sequence, at most. */
#define PBL_ADC_PAC55XX_SEQUENCE_MAX 8U

/** @cond INTERNAL_HIDDEN */
#define PBL_ADC_PAC55XX_NUM_CHANNELS 24U

/** @cond INTERNAL_HIDDEN */
#ifdef CONFIG_ADC_PAC55XX_ZERO_LATENCY
#define PBL_ADC_PAC55XX_IRQ_PRIO  0
#define PBL_ADC_PAC55XX_IRQ_FLAGS PBL_IRQ_ZERO_LATENCY
#else
#define PBL_ADC_PAC55XX_IRQ_PRIO  CONFIG_ADC_PAC55XX_IRQ_PRIO
#define PBL_ADC_PAC55XX_IRQ_FLAGS 0
#endif
/** @endcond */

struct pbl_adc_pac55xx_state {
  const struct pbl_adc_sequence *seq;
  uint8_t entries[PBL_ADC_PAC55XX_SEQUENCE_MAX];
  uint16_t samples[PBL_ADC_PAC55XX_SEQUENCE_MAX];
  float uv_per_count;
  float offset;
};
/** @endcond */

/** @brief PAC55XX ADC. */
struct pbl_adc_pac55xx {
  /** ADC. */
  struct pbl_adc adc;
  /** Registers. */
  uintptr_t base;
  /** Input clock, SCLK. */
  struct pbl_clk clk;
  /** Interrupt ADC0, of the sequences. */
  pbl_irq_t irq;
  /** EMUX pins. */
  struct pbl_pinctrl pinctrl;
  /** Factory offset, in counts, Q16, or none. */
  struct pbl_nvmem_cell trim_offset;
  /** Factory gain, in counts per volt, Q16, or none. */
  struct pbl_nvmem_cell trim_gain;
  /** Runtime state. */
  struct pbl_adc_pac55xx_state *state;
};

/** @cond INTERNAL_HIDDEN */
extern const struct pbl_adc_ops pbl_adc_pac55xx_ops;
void pbl_adc_pac55xx_irq_handler(const struct pbl_adc_pac55xx *adc);
/** @endcond */

/**
 * @brief Define a PAC55XX ADC.
 *
 * @param sym Symbol of the ADC.
 * @param _name Name.
 * @param _base Registers.
 * @param _clk Input clock, SCLK, from PBL_CLK().
 * @param _irq Interrupt ADC0.
 * @param _pinctrl EMUX pin state, from PBL_PINCTRL_STATE_DEFINE().
 * @param _trim_offset Factory offset, from PBL_NVMEM_CELL(), or {}.
 * @param _trim_gain Factory gain, from PBL_NVMEM_CELL(), or {}.
 */
#define PBL_ADC_PAC55XX_DEFINE(sym, _name, _base, _clk, _irq, _pinctrl, _trim_offset, _trim_gain) \
  PBL_ADC_STATE_DEFINE(sym);                                                                      \
  static struct pbl_adc_pac55xx_state sym##_pac55xx_state;                                        \
  PBL_DEVICE_INSTANCE(sym, struct pbl_adc_pac55xx, struct pbl_adc, adc){                          \
    .adc = PBL_ADC_INIT(sym, _name, nullptr, &pbl_adc_pac55xx_ops, PBL_ADC_PAC55XX_NUM_CHANNELS), \
    .base = (_base),                                                                              \
    .clk = _clk,                                                                                  \
    .irq = (_irq),                                                                                \
    .pinctrl = PBL_PINCTRL(_pinctrl, nullptr, 0),                                                 \
    .trim_offset = _trim_offset,                                                                  \
    .trim_gain = _trim_gain,                                                                      \
    .state = &sym##_pac55xx_state,                                                                \
  };                                                                                              \
  PBL_IRQ_CONNECT_NUM(_irq, PBL_ADC_PAC55XX_IRQ_PRIO, pbl_adc_pac55xx_irq_handler, &sym##_inst,   \
                      PBL_ADC_PAC55XX_IRQ_FLAGS)

/** @} */
