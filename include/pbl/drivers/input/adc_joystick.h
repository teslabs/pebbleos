/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/device.h>
#include <pbl/drivers/adc.h>
#include <pbl/input/input.h>
#include <pbl/kernel/work.h>

/**
 * @defgroup drivers_input_adc_joystick ADC joystick
 * @ingroup drivers
 * @brief An analog axis, as a joystick or a knob, read through an ADC channel.
 *
 * The channel is read every poll interval, and its voltage, in millivolts, reported as a
 * @ref PBL_INPUT_EV_ABS event whenever it moves by more than the fuzz, within the range of the
 * axis. One axis, the first, is read.
 * @{
 */

/** @brief Runtime state. */
struct pbl_input_adc_joystick_state {
  /** Read of the channel. */
  struct pbl_delayed_work poll;
  /** Joystick. */
  const struct pbl_input_adc_joystick *joy;
  /** Value reported last. */
  int32_t value;
  /** Whether a value was reported. */
  bool reported;
};

/** @brief ADC joystick. */
struct pbl_input_adc_joystick {
  /** Device. */
  struct pbl_device dev;
  /** Channel, @c io-channels. */
  struct pbl_adc_channel channel;
  /** Poll interval, in milliseconds, @c poll-interval. */
  uint32_t interval_ms;
  /** @ref PBL_INPUT_EV_ABS code, @c linux,code. */
  uint16_t code;
  /** Ends of the axis, in millivolts, @c abs-range. */
  int32_t range[2];
  /** Change below which the axis is not reported, in millivolts, @c abs-fuzz. */
  uint32_t fuzz;
  /** Runtime state. */
  struct pbl_input_adc_joystick_state *state;
};

/** @cond INTERNAL_HIDDEN */
int pbl_input_adc_joystick_init(const struct pbl_device *dev);
/** @endcond */

/**
 * @brief Define an ADC joystick.
 *
 * @param sym Symbol of the instance.
 * @param _name Name.
 * @param _channel Channel, from PBL_ADC_CHANNEL().
 * @param _interval_ms Poll interval, in milliseconds.
 * @param _code @ref PBL_INPUT_EV_ABS code.
 * @param _min One end of the axis, in millivolts.
 * @param _max The other end, in millivolts.
 * @param _fuzz Change below which the axis is not reported, in millivolts.
 */
#define PBL_INPUT_ADC_JOYSTICK_DEFINE(sym, _name, _channel, _interval_ms, _code, _min, _max,       \
                                      _fuzz)                                                       \
  static struct pbl_input_adc_joystick_state sym##_adc_joystick_state;                             \
  PBL_DEVICE_STATE_DEFINE(sym);                                                                    \
  PBL_DEVICE_INSTANCE_DEV(sym, struct pbl_input_adc_joystick) {                                    \
    .dev =                                                                                         \
        PBL_DEVICE_INIT_CLASS(sym, _name, pbl_input_adc_joystick_init, nullptr, &pbl_input_class), \
    .channel = _channel, .interval_ms = (_interval_ms), .code = (_code),                           \
    .range = {(_min), (_max)}, .fuzz = (_fuzz), .state = &sym##_adc_joystick_state,                \
  }

/** @} */
