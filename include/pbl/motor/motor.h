/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <pbl/drivers/hall.h>
#include <pbl/drivers/inverter.h>
#include <pbl/drivers/qdec.h>
#include <pbl/foc/foc.h>

/**
 * @defgroup subsys_motor Motor control
 * @ingroup subsys
 * @brief Field-oriented control of a brushless motor, in cascaded loops.
 *
 * A motor is an inverter driving its phases, with an encoder, Hall sensors or both telling where
 * its rotor is. Every switching period, from the inverter's interrupt, the motor reads its
 * sensors and runs the current loop; every @c CONFIG_MOTOR_OUTER_DIVIDER periods, the velocity
 * and position loops above it:
 *
 * @code
 * position --P--> velocity --PI--> q current --PI--> voltage --SVM--> duty cycles
 * @endcode
 *
 * The mode says where the chain starts. Voltage mode applies a voltage directly, for the
 * identification of the motor, as the measure of its resistance; a forced angle replaces the
 * sensors, to align them with the rotor or to start a motor without them.
 *
 * Positions are in counts of the sensor: edges of the encoder, four per line, or sectors of the
 * Hall sensors, six per electrical turn, so a drive profile takes them as its position units.
 * Velocities are in counts per second. Velocity references ramp at the acceleration, and moves
 * follow a profile at it, when it is set.
 *
 * What the motor is, its pole pairs, its sensors and its gains, are parameters the application
 * owns: stored, written by a bus, found by an identification. They change at any time:
 *
 * @code{.c}
 * static struct pbl_motor s_motor;
 *
 * ret = pbl_motor_init(&s_motor, &config, &params);
 * ret = pbl_motor_enable(&s_motor);
 * pbl_motor_set_velocity(&s_motor, 4000.0f);
 * ret = pbl_motor_set_mode(&s_motor, PBL_MOTOR_MODE_VELOCITY);
 * @endcode
 *
 * The functions are called from threads. The inverter's interrupt may be a zero-latency one, for
 * no other activity to delay the periods: a monitor then calls no kernel function, and what it
 * shares with threads takes pbl_motor_lock(), which pbl_irq_lock() alone would not hold off.
 * @{
 */

/** @brief Modes, by the reference the control starts from. */
enum pbl_motor_mode {
  /** Zero voltage. */
  PBL_MOTOR_MODE_IDLE,
  /** d and q voltages. */
  PBL_MOTOR_MODE_VOLTAGE,
  /** d and q currents, the q current making torque. */
  PBL_MOTOR_MODE_CURRENT,
  /** Velocity. */
  PBL_MOTOR_MODE_VELOCITY,
  /** Position. */
  PBL_MOTOR_MODE_POSITION,
};

/** @brief Faults, which leave the motor idle until it is enabled again. */
enum pbl_motor_fault {
  /** None. */
  PBL_MOTOR_FAULT_NONE,
  /** A phase current above the trip limit, or the overcurrent limit of the inverter. */
  PBL_MOTOR_FAULT_OVERCURRENT,
  /** Hall sensors in a state of no sector. */
  PBL_MOTOR_FAULT_HALL,
};

/** @brief The devices of a motor. */
struct pbl_motor_config {
  /** Inverter. */
  const struct pbl_inverter *inverter;
  /** Encoder, or NULL. It gives the angle when there is one. */
  const struct pbl_qdec *encoder;
  /** Hall sensors, or NULL. */
  const struct pbl_hall *hall;
};

/** @brief Gains of a PI controller. */
struct pbl_motor_gains {
  /** Proportional gain. */
  float kp;
  /** Integral gain, per second. */
  float ki;
};

/** @brief What the motor is, and how it is controlled. */
struct pbl_motor_params {
  /** Pole pairs. */
  uint8_t pole_pairs;
  /** Encoder counts per mechanical turn, negative when they count against the electrical angle. */
  int32_t encoder_counts;
  /** Electrical angle at encoder count 0, in radians. */
  float encoder_offset;
  /** Sector of each Hall state, 0 to 5 in the order the electrical angle goes, -1 for none. */
  int8_t hall_sectors[8];
  /** Electrical angle where Hall sector 0 starts, in radians. */
  float hall_offset;
  /** Bus voltage when the inverter does not measure it, in volts. */
  float vbus;
  /** Phase resistance, in ohms, 0 if unknown. */
  float resistance;
  /** Phase inductance, in henries, 0 if unknown. */
  float inductance;
  /** Limit of the current references, in amperes. */
  float current_limit;
  /** Phase current that trips the motor, in amperes. */
  float current_trip;
  /** Limit of the velocity references, in counts per second. */
  float velocity_limit;
  /** Acceleration of velocity ramps and position profiles, in counts per second squared, 0 for
   * none. */
  float acceleration;
  /**
   * Bandwidth of the position and velocity tracking, in radians per second. That of Hall sensors
   * follows their rate of steps, a quarter of it, from 10 Hz up to this.
   */
  float tracking_bandwidth;
  /** Current loop, in volts per ampere. */
  struct pbl_motor_gains current;
  /** Velocity loop, in amperes per count per second. */
  struct pbl_motor_gains velocity;
  /** Position loop, in counts per second per count. */
  struct pbl_motor_gains position;
};

/** @brief Hall sectors of sensors 120 degrees apart, in the usual order: 1, 3, 2, 6, 4, 5. */
#define PBL_MOTOR_HALL_SECTORS_120 {-1, 0, 2, 1, 4, 5, 3, -1}

/** @brief A snapshot of the motor. */
struct pbl_motor_status {
  /** Mode. */
  enum pbl_motor_mode mode;
  /** Fault. */
  enum pbl_motor_fault fault;
  /** Position, in counts. */
  int32_t position;
  /** Velocity, in counts per second. */
  float velocity;
  /** Electrical angle the control uses, in radians: forced, or from the sensors. */
  float angle;
  /** Electrical angle from the sensors, in radians, whether forced or not, NAN without. */
  float sensor_angle;
  /** d and q currents, in amperes. */
  struct pbl_foc_dq current;
  /** d and q voltages, in volts. */
  struct pbl_foc_dq voltage;
  /** Bus voltage, in volts. */
  float vbus;
  /** Hall state, 0 without Hall sensors. */
  uint8_t hall;
};

/**
 * @brief What a period measured and applied, for identification routines.
 *
 * Called from the inverter's interrupt, maybe a zero-latency one, so it calls no kernel function.
 *
 * @param sample What the inverter measured.
 * @param status The motor, after the period.
 * @param user_data User data.
 */
typedef void (*pbl_motor_monitor_t)(const struct pbl_inverter_sample *sample,
                                    const struct pbl_motor_status *status, void *user_data);

/** @brief A motor. */
struct pbl_motor {
  /** @cond INTERNAL_HIDDEN */
  struct pbl_motor_config config;
  struct pbl_motor_params params;
  struct pbl_foc_current_loop current;
  struct pbl_foc_pi velocity_pi;
  struct pbl_foc_pi position_pi;
  struct pbl_foc_pll pll;
  struct pbl_foc_pll hall_pll;
  enum pbl_motor_mode mode;
  struct pbl_foc_dq voltage_ref;
  struct pbl_foc_dq current_ref;
  float velocity_ref;
  float velocity_cmd;
  int32_t position_ref;
  bool profiled;
  int32_t profile_base;
  float profile_fraction;
  float profile_velocity;
  bool forced;
  float forced_angle;
  float forced_speed;
  float period;
  uint32_t ticks;
  int32_t hall_position;
  int8_t hall_sector;
  pbl_motor_monitor_t monitor;
  void *monitor_data;
  struct pbl_motor_status status;
  bool enabled;
  /** @endcond */
};

/**
 * @brief Set up a motor, disabled.
 *
 * @param motor Motor.
 * @param config Devices, which the motor copies.
 * @param params Parameters, which the motor copies.
 * @return 0, or @c -EINVAL without an inverter.
 */
int pbl_motor_init(struct pbl_motor *motor, const struct pbl_motor_config *config,
                   const struct pbl_motor_params *params);

/**
 * @brief Change the parameters, at once; the loops keep their state.
 *
 * @param motor Motor.
 * @param params Parameters, which the motor copies.
 */
void pbl_motor_set_params(struct pbl_motor *motor, const struct pbl_motor_params *params);

/**
 * @brief Start the inverter, idle, and clear any fault.
 *
 * @param motor Motor.
 * @return 0, @c -EALREADY if enabled, or a negative errno of the inverter.
 */
int pbl_motor_enable(struct pbl_motor *motor);

/**
 * @brief Stop the inverter, leaving the phases floating.
 *
 * @param motor Motor.
 * @return 0, or @c -EALREADY if disabled.
 */
int pbl_motor_disable(struct pbl_motor *motor);

/**
 * @brief Change the mode, from the present state: the new references start at what the motor
 * does, so it does not jump.
 *
 * @param motor Motor.
 * @param mode Mode.
 * @return 0, or @c -ENOTSUP for velocity or position on a forced angle.
 */
int pbl_motor_set_mode(struct pbl_motor *motor, enum pbl_motor_mode mode);

/**
 * @brief Set the d and q voltages of voltage mode.
 *
 * @param motor Motor.
 * @param vd d voltage, in volts.
 * @param vq q voltage, in volts.
 */
void pbl_motor_set_voltage(struct pbl_motor *motor, float vd, float vq);

/**
 * @brief Set the d and q currents of current mode, within the current limit.
 *
 * @param motor Motor.
 * @param id d current, in amperes.
 * @param iq q current, in amperes.
 */
void pbl_motor_set_current(struct pbl_motor *motor, float id, float iq);

/**
 * @brief Set the velocity of velocity mode, within the velocity limit.
 *
 * @param motor Motor.
 * @param velocity Velocity, in counts per second.
 */
void pbl_motor_set_velocity(struct pbl_motor *motor, float velocity);

/**
 * @brief Set the position of position mode, to follow at once, as a cyclic stream of positions
 * gives it.
 *
 * @param motor Motor.
 * @param position Position, in counts.
 */
void pbl_motor_set_position(struct pbl_motor *motor, int32_t position);

/**
 * @brief Move to a position in position mode, along a profile: at the acceleration up to the
 * velocity limit, then back down, to stop there.
 *
 * @param motor Motor.
 * @param position Position, in counts.
 */
void pbl_motor_move(struct pbl_motor *motor, int32_t position);

/**
 * @brief Force the electrical angle, turning at a speed, in place of the sensors; or give the
 * angle back to them.
 *
 * @param motor Motor.
 * @param forced Whether the angle is forced.
 * @param angle Angle to start from, in radians.
 * @param speed Electrical speed, in radians per second.
 */
void pbl_motor_force_angle(struct pbl_motor *motor, bool forced, float angle, float speed);

/**
 * @brief Watch every period, from the inverter's interrupt.
 *
 * @param motor Motor.
 * @param monitor Monitor, or NULL to stop.
 * @param user_data User data passed to @p monitor.
 */
void pbl_motor_set_monitor(struct pbl_motor *motor, pbl_motor_monitor_t monitor, void *user_data);

/**
 * @brief Hold off the periods, and their monitor, however urgent the inverter's interrupt is.
 *
 * Masks every interrupt, so held for a few instructions at most. Nests, by its key.
 *
 * @return Key for pbl_motor_unlock().
 */
unsigned int pbl_motor_lock(void);

/**
 * @brief Let the periods run again.
 *
 * @param key Key pbl_motor_lock() returned.
 */
void pbl_motor_unlock(unsigned int key);

/**
 * @brief Take a snapshot of the motor.
 *
 * @param motor Motor.
 * @param[out] status Snapshot.
 */
void pbl_motor_get_status(struct pbl_motor *motor, struct pbl_motor_status *status);

/** @} */
