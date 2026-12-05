/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <pbl/device.h>
#include <pbl/drivers/mcpwm.h>

/**
 * @defgroup drivers_mcpwm_driver Motor control PWM drivers
 * @ingroup drivers_mcpwm
 * @brief Interface for motor control PWM drivers.
 *
 * A driver embeds a struct pbl_mcpwm in its instance, sets it up with PBL_MCPWM_STATE_DEFINE()
 * and PBL_MCPWM_INIT(), and implements the struct pbl_mcpwm_ops the class calls.
 * @{
 */

/** @brief Driver operations. */
struct pbl_mcpwm_ops {
  /**
   * Configure a validated period and channels, stopped. Returns the frequency in Hz, or a
   * negative errno.
   */
  int32_t (*configure)(const struct pbl_mcpwm *pwm, uint32_t period, uint32_t channels);
  /** Start counting. */
  void (*start)(const struct pbl_mcpwm *pwm);
  /** Turn the outputs off and stop counting. */
  void (*stop)(const struct pbl_mcpwm *pwm);
  /** Turn the outputs on or off. */
  void (*set_outputs)(const struct pbl_mcpwm *pwm, bool on);
  /** Set the duty cycle of a channel, from 0 to 1. */
  void (*set_duty)(const struct pbl_mcpwm *pwm, uint8_t channel, float duty);
  /** Optional. Set the duty cycles of channels, clamped to 0 to 1, to start in the same period. */
  void (*set_duties)(const struct pbl_mcpwm *pwm, const uint8_t *channels, const float *duties,
                     size_t num);
  /** Optional. Get the trigger at the middle of each period. */
  int (*get_trigger)(const struct pbl_mcpwm *pwm, uint32_t *trigger);
};

/** @cond INTERNAL_HIDDEN */
struct pbl_mcpwm_state {
  uint32_t frequency;
  bool running;
};
/** @endcond */

/** @brief A motor control PWM. */
struct pbl_mcpwm {
  /** Device. */
  struct pbl_device dev;
  /** Driver operations. */
  const struct pbl_mcpwm_ops *ops;
  /** Runtime state. */
  struct pbl_mcpwm_state *state;
  /** Number of channels. */
  uint8_t num_channels;
};

/** @brief Class of the motor control PWMs. */
extern const struct pbl_device_class pbl_mcpwm_class;

/**
 * @brief Define the class state of controller @p sym, for the driver's define macro.
 *
 * @param sym Symbol of the instance.
 */
#define PBL_MCPWM_STATE_DEFINE(sym) \
  PBL_DEVICE_STATE_DEFINE(sym);     \
  static struct pbl_mcpwm_state sym##_mcpwm_state

/**
 * @brief Initializer for the struct pbl_mcpwm of controller @p sym.
 *
 * @param sym Symbol of the instance, with its state defined by PBL_MCPWM_STATE_DEFINE().
 * @param _name Name.
 * @param _init Device init function, or NULL.
 * @param _ops Driver operations.
 * @param _num_channels Number of channels.
 */
#define PBL_MCPWM_INIT(sym, _name, _init, _ops, _num_channels)                  \
  {                                                                             \
    .dev = PBL_DEVICE_INIT_CLASS(sym, _name, _init, nullptr, &pbl_mcpwm_class), \
    .ops = (_ops),                                                              \
    .state = &sym##_mcpwm_state,                                                \
    .num_channels = (_num_channels),                                            \
  }

/** @} */
