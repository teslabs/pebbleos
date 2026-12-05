/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/device.h>
#include <pbl/drivers/inverter.h>

/**
 * @defgroup drivers_inverter_driver Inverter drivers
 * @ingroup drivers_inverter
 * @brief Interface for inverter drivers.
 *
 * A driver embeds a struct pbl_inverter in its instance, sets it up with
 * PBL_INVERTER_STATE_DEFINE() and PBL_INVERTER_INIT(), implements the struct pbl_inverter_ops
 * the class calls, and calls pbl_inverter_period() every period once started.
 * @{
 */

/** @brief Inverter driver operations. */
struct pbl_inverter_ops {
  /** Measure the sensor offsets, then start switching at 50 %. Returns 0 or a negative errno. */
  int (*start)(const struct pbl_inverter *inv);
  /** Stop switching, leaving the phases floating. */
  void (*stop)(const struct pbl_inverter *inv);
  /** Set the duty cycles of the next period, each from 0 to 1. */
  void (*set_duties)(const struct pbl_inverter *inv, const float duties[3]);
};

/** @cond INTERNAL_HIDDEN */
struct pbl_inverter_state {
  pbl_inverter_handler_t handler;
  void *user_data;
  uint32_t frequency;
};
/** @endcond */

/** @brief An inverter. */
struct pbl_inverter {
  /** Device. */
  struct pbl_device dev;
  /** Driver operations. */
  const struct pbl_inverter_ops *ops;
  /** Runtime state. */
  struct pbl_inverter_state *state;
};

/** @brief Class of the inverters. */
extern const struct pbl_device_class pbl_inverter_class;

/**
 * @brief Define the class state of inverter @p sym, for the driver's define macro.
 *
 * @param sym Symbol of the inverter instance.
 */
#define PBL_INVERTER_STATE_DEFINE(sym) \
  PBL_DEVICE_STATE_DEFINE(sym);        \
  static struct pbl_inverter_state sym##_inverter_state

/**
 * @brief Initializer for the struct pbl_inverter of inverter @p sym.
 *
 * @param sym Symbol of the inverter instance, with its state defined by
 * PBL_INVERTER_STATE_DEFINE().
 * @param _name Name.
 * @param _init Device init function, or NULL.
 * @param _parent Parent device, as the bus the inverter is on, or NULL.
 * @param _ops Driver operations.
 */
#define PBL_INVERTER_INIT(sym, _name, _init, _parent, _ops)                        \
  {                                                                                \
    .dev = PBL_DEVICE_INIT_CLASS(sym, _name, _init, _parent, &pbl_inverter_class), \
    .ops = (_ops),                                                                 \
    .state = &sym##_inverter_state,                                                \
  }

/**
 * @brief Set the switching frequency, from the driver's init.
 *
 * @param inv Inverter.
 * @param frequency Frequency, in Hz.
 */
static inline void pbl_inverter_set_frequency(const struct pbl_inverter *inv, uint32_t frequency) {
  inv->state->frequency = frequency;
}

/**
 * @brief Hand what was measured in a period to the handler, from the driver's interrupt.
 *
 * @param inv Inverter.
 * @param sample What was measured.
 */
static inline void pbl_inverter_period(const struct pbl_inverter *inv,
                                       const struct pbl_inverter_sample *sample) {
  pbl_inverter_handler_t handler = inv->state->handler;

  if (handler != nullptr) {
    handler(inv, sample, inv->state->user_data);
  }
}

/** @} */
