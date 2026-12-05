/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/device.h>

/**
 * @defgroup drivers_hall Hall sensors
 * @ingroup drivers
 * @brief The three Hall sensors of a brushless motor.
 *
 * Three digital Hall sensors, 120 electrical degrees apart, split each electrical turn of a
 * motor into six sectors. Their state is read from any context, an interrupt included, as
 * H1 in bit 0, H2 in bit 1 and H3 in bit 2: 0 and 7 are no sector, as a sensor that is not
 * connected leaves them.
 *
 * @code{.c}
 * int state = pbl_hall_get_state(HALL);
 * @endcode
 *
 * Which sector is which angle depends on how the sensors sit in the motor.
 * @{
 */

struct pbl_hall;

/**
 * @brief Get the state of the sensors.
 *
 * @param hall Sensors.
 * @return State, from 0 to 7, or a negative errno.
 */
int pbl_hall_get_state(const struct pbl_hall *hall);

/** @brief The Hall sensors of the board, from its roles. */
extern const struct pbl_hall *const HALL;

/** @} */
