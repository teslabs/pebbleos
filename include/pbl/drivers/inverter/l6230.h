/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/drivers/adc.h>
#include <pbl/drivers/gpio.h>
#include <pbl/drivers/inverter/driver.h>
#include <pbl/drivers/mcpwm.h>

/**
 * @defgroup drivers_inverter_l6230 L6230 and STSPIN830
 * @ingroup drivers_inverter
 * @brief @ref drivers_inverter driver for the ST L6230 three-phase bridge, and the STSPIN830
 * with its MODE pin low, which takes the same inputs.
 *
 * A @ref drivers_mcpwm switches the inputs of the bridge, and its trigger starts a sequence of
 * an ADC, @ref drivers_adc, sampling the amplified voltages of the low-side shunts, one per
 * phase, while the low sides are on. The phase with the highest duty cycle, whose low side was
 * on the shortest, is taken from the other two. The offsets of the amplifiers are averaged over
 * the first periods, with the bridge disabled.
 *
 * @code{.c}
 * PBL_INVERTER_L6230_DEFINE(s_bridge, "bridge", PBL_MCPWM_CHANNEL(&s_tim1.pwm, 0, 50000, 0),
 *                           PBL_MCPWM_CHANNEL(&s_tim1.pwm, 1, 50000, 0),
 *                           PBL_MCPWM_CHANNEL(&s_tim1.pwm, 2, 50000, 0),
 *                           PBL_GPIO(&s_gpioc, 10, 0), PBL_GPIO(&s_gpioc, 11, 0),
 *                           PBL_GPIO(&s_gpioc, 12, 0), PBL_ADC_CHANNEL(&s_adc1.adc, 2), 330000,
 *                           153, 100, PBL_ADC_CHANNEL(&s_adc1.adc, 12), 330000, 153, 100,
 *                           PBL_ADC_CHANNEL(&s_adc1.adc, 15), 330000, 153, 100);
 * @endcode
 * @{
 */

/** @cond INTERNAL_HIDDEN */
struct pbl_inverter_l6230_state {
  struct pbl_adc_sequence seq;
  uint8_t channels[3];
  float amps_per_count[3];
  uint32_t offsets[3];
  uint32_t samples;
  uint8_t highest;
};
/** @endcond */

/** @brief A phase current sense: an ADC channel behind a shunt and an amplifier. */
struct pbl_inverter_l6230_sense {
  /** ADC channel. */
  struct pbl_adc_channel channel;
  /** Amperes per microvolt at the ADC. */
  float amps_per_uv;
};

/** @brief L6230. */
struct pbl_inverter_l6230 {
  /** Inverter. */
  struct pbl_inverter inv;
  /** IN1 to IN3. */
  struct pbl_mcpwm_channel in[3];
  /** EN1 to EN3. */
  struct pbl_gpio en[3];
  /** Phase current senses. */
  struct pbl_inverter_l6230_sense sense[3];
  /** Runtime state. */
  struct pbl_inverter_l6230_state *state;
};

/** @cond INTERNAL_HIDDEN */
extern const struct pbl_inverter_ops pbl_inverter_l6230_ops;
int pbl_inverter_l6230_init(const struct pbl_device *dev);

// Amperes per microvolt at the ADC, through a shunt and an amplifier
#define PBL_INVERTER_L6230__GAIN(_shunt_uohm, _mult, _div) \
  ((float)(_div) / ((float)(_shunt_uohm) * (float)(_mult)))
/** @endcond */

/**
 * @brief Define an L6230.
 *
 * @param sym Symbol of the instance.
 * @param _name Name.
 * @param _in1 IN1, from PBL_MCPWM_CHANNEL().
 * @param _in2 IN2, on the same controller.
 * @param _in3 IN3, on the same controller.
 * @param _en1 EN1, from PBL_GPIO().
 * @param _en2 EN2.
 * @param _en3 EN3.
 * @param _ch1 Phase 1 sense channel, from PBL_ADC_CHANNEL().
 * @param _r1 Phase 1 shunt resistance, in micro-ohms.
 * @param _mult1 Phase 1 amplifier gain multiplier.
 * @param _div1 Phase 1 amplifier gain divider.
 * @param _ch2 Phase 2 sense channel, on the same ADC.
 * @param _r2 Phase 2 shunt resistance, in micro-ohms.
 * @param _mult2 Phase 2 amplifier gain multiplier.
 * @param _div2 Phase 2 amplifier gain divider.
 * @param _ch3 Phase 3 sense channel, on the same ADC.
 * @param _r3 Phase 3 shunt resistance, in micro-ohms.
 * @param _mult3 Phase 3 amplifier gain multiplier.
 * @param _div3 Phase 3 amplifier gain divider.
 */
#define PBL_INVERTER_L6230_DEFINE(sym, _name, _in1, _in2, _in3, _en1, _en2, _en3, _ch1, _r1,  \
                                  _mult1, _div1, _ch2, _r2, _mult2, _div2, _ch3, _r3, _mult3, \
                                  _div3)                                                      \
  PBL_INVERTER_STATE_DEFINE(sym);                                                             \
  static struct pbl_inverter_l6230_state sym##_l6230_state;                                   \
  PBL_DEVICE_INSTANCE(sym, struct pbl_inverter_l6230, struct pbl_inverter, inv) {             \
    .inv = PBL_INVERTER_INIT(sym, _name, pbl_inverter_l6230_init, &pbl_inverter_l6230_ops),   \
    .in = {_in1, _in2, _in3}, .en = {_en1, _en2, _en3},                                       \
    .sense =                                                                                  \
        {                                                                                     \
          {.channel = _ch1, .amps_per_uv = PBL_INVERTER_L6230__GAIN(_r1, _mult1, _div1)},     \
          {.channel = _ch2, .amps_per_uv = PBL_INVERTER_L6230__GAIN(_r2, _mult2, _div2)},     \
          {.channel = _ch3, .amps_per_uv = PBL_INVERTER_L6230__GAIN(_r3, _mult3, _div3)},     \
        },                                                                                    \
    .state = &sym##_l6230_state,                                                              \
  }

/** @} */
