/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/drivers/adc.h>
#include <pbl/drivers/intc.h>
#include <pbl/drivers/inverter/driver.h>
#include <pbl/drivers/mcpwm.h>
#include <pbl/drivers/mfd/pac55xx_afe.h>

/**
 * @defgroup drivers_inverter_pac55xx PAC55XX analog front end
 * @ingroup drivers_inverter
 * @brief @ref drivers_inverter driver for the gate drivers and amplifiers of the Qorvo PAC55XX.
 *
 * The gate drivers follow three channels of Timer A; the phase currents, through low-side
 * shunts, reach the differential amplifiers of the signal manager, whose gains the current
 * sense amplifiers give, and the ADC through its multiplexer, in the middle of the low-side
 * pulses. The current of the phase with the highest duty cycle comes from the other two; no
 * edge of any phase comes near the sampling, and the other two keep long enough pulses: duty
 * cycles in the guard either side of the sampling go to its edge, the highest to fully on. The
 * supply of the half-bridges, through a voltage divider, is optional.
 *
 * With a current limit, a comparator on each amplifier turns every gate driver off once a phase
 * current flowing out of the motor through its low side goes past it, and the front end tells the
 * MCU on its protection interrupt: the inverter reports an overcurrent until it is started again.
 * @{
 */

/** @cond INTERNAL_HIDDEN */
struct pbl_inverter_pac55xx_state {
  struct pbl_adc_sequence seq;
  uint8_t channels[4];
  uint8_t phases[3];
  float amps_per_count[3];
  float volts_per_count;
  float vbus_offset;
  float duty_max;
  uint32_t offsets[3];
  uint32_t samples;
  uint8_t highest;
  volatile bool fault;
};
/** @endcond */

/** @brief A phase current sense. */
struct pbl_inverter_pac55xx_sense {
  /** ADC channel, of a differential amplifier. */
  struct pbl_adc_channel channel;
  /** Shunt, in micro-ohms. */
  uint32_t shunt;
  /** Gain of the amplifier, as a fraction. */
  uint16_t mult;
  /** Divisor of the gain. */
  uint16_t div;
};

/** @brief PAC55XX analog front end, as an inverter. */
struct pbl_inverter_pac55xx {
  /** Inverter. */
  struct pbl_inverter inv;
  /** Protection interrupt, nIRQ1. */
  struct pbl_irq_spec irq;
  /** Current limit, in microamperes, or 0 without protection. */
  uint32_t current_limit;
  /** Phases U, V and W. */
  struct pbl_mcpwm_channel phase[3];
  /** Phase current senses. */
  struct pbl_inverter_pac55xx_sense sense[3];
  /** Supply sense, its ADC nullptr if none. */
  struct pbl_adc_channel vbus;
  /** Divider of the supply sense: resistance across the output, in ohms. */
  uint32_t vbus_out;
  /** Divider of the supply sense: total resistance, in ohms. */
  uint32_t vbus_full;
  /** Runtime state. */
  struct pbl_inverter_pac55xx_state *state;
};

/** @cond INTERNAL_HIDDEN */
extern const struct pbl_inverter_ops pbl_inverter_pac55xx_ops;
int pbl_inverter_pac55xx_init(const struct pbl_device *dev);

/** @endcond */

/**
 * @brief Define a PAC55XX analog front end as an inverter.
 *
 * @param sym Symbol of the inverter.
 * @param _name Name.
 * @param _afe Analog front end core.
 * @param _irq Protection interrupt, from PBL_IRQ_SPEC().
 * @param _limit Current limit, in microamperes, or 0 without protection.
 * @param _u Phase U, from PBL_MCPWM_CHANNEL().
 * @param _v Phase V.
 * @param _w Phase W.
 * @param _ch1 Current of phase U, from PBL_ADC_CHANNEL().
 * @param _r1 Its shunt, in micro-ohms.
 * @param _mult1 Gain of its amplifier.
 * @param _div1 Divisor of the gain.
 * @param _ch2 Current of phase V.
 * @param _r2 Its shunt.
 * @param _mult2 Gain of its amplifier.
 * @param _div2 Divisor of the gain.
 * @param _ch3 Current of phase W.
 * @param _r3 Its shunt.
 * @param _mult3 Gain of its amplifier.
 * @param _div3 Divisor of the gain.
 * @param _vbus Supply, from PBL_ADC_CHANNEL(), its ADC nullptr if none.
 * @param _vbus_out Divider of the supply: resistance across the output, in ohms.
 * @param _vbus_full Divider of the supply: total resistance, in ohms.
 */
#define PBL_INVERTER_PAC55XX_DEFINE(sym, _name, _afe, _irq, _limit, _u, _v, _w, _ch1, _r1, _mult1, \
                                    _div1, _ch2, _r2, _mult2, _div2, _ch3, _r3, _mult3, _div3,     \
                                    _vbus, _vbus_out, _vbus_full)                                  \
  PBL_INVERTER_STATE_DEFINE(sym);                                                                  \
  static struct pbl_inverter_pac55xx_state sym##_pac55xx_state;                                    \
  PBL_DEVICE_INSTANCE(sym, struct pbl_inverter_pac55xx, struct pbl_inverter, inv) {                \
    .inv = PBL_INVERTER_INIT(sym, _name, pbl_inverter_pac55xx_init, &(_afe)->dev,                  \
                             &pbl_inverter_pac55xx_ops),                                           \
    .irq = _irq, .current_limit = (_limit), .phase = {_u, _v, _w},                                 \
    .sense =                                                                                       \
        {                                                                                          \
          {.channel = _ch1, .shunt = (_r1), .mult = (_mult1), .div = (_div1)},                     \
          {.channel = _ch2, .shunt = (_r2), .mult = (_mult2), .div = (_div2)},                     \
          {.channel = _ch3, .shunt = (_r3), .mult = (_mult3), .div = (_div3)},                     \
        },                                                                                         \
    .vbus = _vbus, .vbus_out = (_vbus_out), .vbus_full = (_vbus_full),                             \
    .state = &sym##_pac55xx_state,                                                                 \
  }

/** @} */
