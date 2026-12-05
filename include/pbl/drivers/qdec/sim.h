/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <pbl/drivers/qdec/driver.h>

/**
 * @defgroup drivers_qdec_sim Simulator
 * @ingroup drivers_qdec
 * @brief The encoder of the motor of the simulated inverter, @ref drivers_inverter_sim, with
 * its counts per turn.
 * @{
 */

/** @cond INTERNAL_HIDDEN */
extern const struct pbl_qdec pbl_qdec_sim;
/** @endcond */

/** @brief The simulated encoder. */
#define SIM_ENCODER (&pbl_qdec_sim)

/** @} */
