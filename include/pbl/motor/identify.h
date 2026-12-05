/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/motor/motor.h>

/**
 * @defgroup subsys_motor_identify Identification
 * @ingroup subsys_motor
 * @brief Measure a motor and tune its loops.
 *
 * Identification runs a motor through tests, with its rotor free to turn, and fills in its
 * parameters:
 *
 * 1. Resistance: the voltage that holds two currents in a phase, the rotor at rest on a forced
 *    angle.
 * 2. Inductance: the time constant of the current after a voltage step there.
 * 3. Current loop: gains cancelling the pole of the winding at the current bandwidth.
 * 4. Sensors: the rotor dragged by a current along a forced angle, one electrical turn forward
 *    to count the encoder counts per electrical turn, which gives the pole pairs from the
 *    counts per turn or the other way around, then one turn forward and one back, the lag of
 *    each way cancelling, for the encoder offset, the order of the Hall states and their
 *    offset.
 * 5. Mechanics: on the sensors, a q current from rest until the rotor reaches a velocity: the
 *    flux linkage from the voltage it takes, the inertia and the friction from how it speeds
 *    up.
 * 6. Velocity and position loops: gains for the velocity bandwidth from the inertia.
 *
 * The motor parameters given must hold the pole pairs, or the encoder counts per mechanical turn
 * if there is an encoder, the bus voltage, the trip current and the tracking bandwidth.
 * Identification blocks for a few seconds, with the motor enabled, and leaves it disabled.
 * @{
 */

/** @brief How to identify a motor. */
struct pbl_motor_identify_config {
  /** Current of the tests, in amperes. */
  float current;
  /** Electrical speed of the dragged rotor, in radians per second. */
  float speed;
  /** Mechanical velocity the mechanical test stops at, in radians per second. */
  float max_velocity;
  /** Bandwidth of the current loop, in radians per second. */
  float current_bandwidth;
  /** Bandwidth of the velocity loop, in radians per second. */
  float velocity_bandwidth;
};

/** @brief What identification measured, beside the parameters. */
struct pbl_motor_identify_result {
  /** Flux linkage of the magnets, in volt-seconds per electrical radian. */
  float flux_linkage;
  /** Inertia of the rotor, in kilogram square meters. */
  float inertia;
  /** Viscous friction, in newton meters per radian per second. */
  float friction;
  /** Encoder counts per electrical turn, 0 without an encoder. */
  float encoder_counts_per_turn;
};

/**
 * @brief Identify a motor.
 *
 * @param motor Motor, initialized and disabled.
 * @param config How to identify it.
 * @param[in,out] params Its parameters, filled in.
 * @param[out] result What was measured beside them, or NULL.
 * @return 0, @c -EIO if a test gives no answer, as Hall sensors that do not go through six
 * states, @c -EFAULT if the motor faulted, or a negative errno of the inverter.
 */
int pbl_motor_identify(struct pbl_motor *motor, const struct pbl_motor_identify_config *config,
                       struct pbl_motor_params *params, struct pbl_motor_identify_result *result);

/** @} */
