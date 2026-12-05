/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <pbl/device.h>
#include <pbl/drivers/hall.h>

/**
 * @defgroup drivers_hall_driver Hall sensor drivers
 * @ingroup drivers_hall
 * @brief Interface for Hall sensor drivers.
 *
 * A driver embeds a struct pbl_hall in its instance, sets it up with PBL_HALL_STATE_DEFINE() and
 * PBL_HALL_INIT(), and implements the struct pbl_hall_ops the class calls.
 * @{
 */

/** @brief Driver operations. */
struct pbl_hall_ops {
  /** Get the state, from any context. */
  int (*get_state)(const struct pbl_hall *hall);
};

/** @brief Hall sensors. */
struct pbl_hall {
  /** Device. */
  struct pbl_device dev;
  /** Driver operations. */
  const struct pbl_hall_ops *ops;
};

/** @brief Class of the Hall sensors. */
extern const struct pbl_device_class pbl_hall_class;

/**
 * @brief Define the class state of sensors @p sym, for the driver's define macro.
 *
 * @param sym Symbol of the instance.
 */
#define PBL_HALL_STATE_DEFINE(sym) PBL_DEVICE_STATE_DEFINE(sym)

/**
 * @brief Initializer for the struct pbl_hall of sensors @p sym.
 *
 * @param sym Symbol of the instance, with its state defined by PBL_HALL_STATE_DEFINE().
 * @param _name Name.
 * @param _init Device init function, or NULL.
 * @param _ops Driver operations.
 */
#define PBL_HALL_INIT(sym, _name, _init, _ops)                                 \
  {                                                                            \
    .dev = PBL_DEVICE_INIT_CLASS(sym, _name, _init, nullptr, &pbl_hall_class), \
    .ops = (_ops),                                                             \
  }

/** @} */
