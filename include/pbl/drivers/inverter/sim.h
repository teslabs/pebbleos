/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/drivers/inverter/driver.h>

/**
 * @defgroup drivers_inverter_sim Simulator
 * @ingroup drivers_inverter
 * @brief A simulated inverter, driving a simulated motor.
 *
 * The inverter switches at 20 kHz; in the kernel tick, from its interrupt, it catches up with
 * the time gone by, one period at a time: the phase voltages of the duty cycles move the
 * currents of a brushless motor, a resistance and an inductance per phase, against its back
 * electromotive force, and their torque turns its rotor, against its friction and a load. The
 * handler gets the currents of each period. The simulated encoder and Hall sensors,
 * @ref drivers_qdec and @ref drivers_hall, sense the same rotor.
 *
 * Stopped, the phases float: no current flows, and the rotor coasts.
 * @{
 */

/** @brief The simulated motor. */
struct pbl_inverter_sim_motor {
  /** Phase resistance, in ohms. */
  float resistance;
  /** Phase inductance, in henries. */
  float inductance;
  /** Pole pairs. */
  uint8_t pole_pairs;
  /** Flux linkage of the magnets, in volt-seconds per electrical radian. */
  float flux_linkage;
  /** Inertia of the rotor, in kilogram square meters. */
  float inertia;
  /** Viscous friction, in newton meters per radian per second. */
  float friction;
  /** Bus voltage, in volts. */
  float vbus;
  /** Encoder counts per mechanical turn. */
  int32_t encoder_counts;
  /** Electrical angle where the Hall state 1 sector starts, in radians. */
  float hall_offset;
};

/** @cond INTERNAL_HIDDEN */
extern const struct pbl_inverter pbl_inverter_sim;
/** @endcond */

/**
 * @brief The simulated inverter, driving a small 42 mm motor of 1.75 ohm and 2.9 mH per phase,
 * 4 pole pairs, on 24 V, with a 4096-count encoder, until set otherwise.
 */
#define SIM_INVERTER (&pbl_inverter_sim)

/**
 * @brief Change the simulated motor.
 *
 * @param motor Motor.
 */
void pbl_inverter_sim_set_motor(const struct pbl_inverter_sim_motor *motor);

/**
 * @brief Get the simulated motor.
 *
 * @param[out] motor Motor.
 */
void pbl_inverter_sim_get_motor(struct pbl_inverter_sim_motor *motor);

/**
 * @brief Set the torque of the load on the simulated rotor.
 *
 * @param torque Torque against the positive direction, in newton meters.
 */
void pbl_inverter_sim_set_load(float torque);

/**
 * @brief Get the angle of the simulated rotor.
 *
 * @return Mechanical angle from the start, in radians, unwrapped.
 */
double pbl_inverter_sim_get_angle(void);

/** @} */
