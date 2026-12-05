/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <pbl/drivers/gpio.h>
#include <pbl/drivers/hall/driver.h>

/**
 * @defgroup drivers_hall_gpio GPIO Hall sensors
 * @ingroup drivers_hall
 * @brief @ref drivers_hall driver for Hall sensors on GPIOs.
 *
 * @code{.c}
 * PBL_HALL_GPIO_DEFINE(s_hall, "hall", PBL_GPIO(&s_gpioa, 15, 0), PBL_GPIO(&s_gpiob, 3, 0),
 *                      PBL_GPIO(&s_gpiob, 10, 0));
 * @endcode
 * @{
 */

/** @cond INTERNAL_HIDDEN */
struct pbl_hall_gpio_state {
  struct pbl_gpio_array array;
};
/** @endcond */

/** @brief Hall sensors on GPIOs. */
struct pbl_hall_gpio {
  /** Sensors. */
  struct pbl_hall hall;
  /** H1 to H3. */
  struct pbl_gpio gpios[3];
  /** State. */
  struct pbl_hall_gpio_state *state;
};

/** @cond INTERNAL_HIDDEN */
extern const struct pbl_hall_ops pbl_hall_gpio_ops;
int pbl_hall_gpio_init(const struct pbl_device *dev);
/** @endcond */

/**
 * @brief Define Hall sensors on GPIOs.
 *
 * @param sym Symbol of the instance.
 * @param _name Name.
 * @param _h1 H1, from PBL_GPIO().
 * @param _h2 H2.
 * @param _h3 H3.
 */
#define PBL_HALL_GPIO_DEFINE(sym, _name, _h1, _h2, _h3)                        \
  PBL_HALL_STATE_DEFINE(sym);                                                  \
  static struct pbl_hall_gpio_state sym##_gpio_state;                          \
  PBL_DEVICE_INSTANCE(sym, struct pbl_hall_gpio, struct pbl_hall, hall) {      \
    .hall = PBL_HALL_INIT(sym, _name, pbl_hall_gpio_init, &pbl_hall_gpio_ops), \
    .gpios = {_h1, _h2, _h3}, .state = &sym##_gpio_state,                      \
  }

/** @} */
