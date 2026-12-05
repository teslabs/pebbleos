/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <pbl/drivers/hall/driver.h>

/**
 * @defgroup drivers_hall_sim Simulator
 * @ingroup drivers_hall
 * @brief The Hall sensors of the motor of the simulated inverter, @ref drivers_inverter_sim,
 * 120 degrees apart: states 1, 3, 2, 6, 4 and 5 as the electrical angle goes, from its Hall
 * offset.
 * @{
 */

/** @cond INTERNAL_HIDDEN */
extern const struct pbl_hall pbl_hall_sim;
/** @endcond */

/** @brief The simulated Hall sensors. */
#define SIM_HALL (&pbl_hall_sim)

/** @} */
