/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/util/math.h>

/**
 * @defgroup foc Field-oriented control
 * @ingroup lib
 * @brief Current control of three-phase motors in the rotor frame.
 *
 * The phase currents, in amperes, are taken to the stationary alpha-beta frame (Clarke), then
 * to the d-q frame turning with the rotor's electrical angle (Park). Two PI controllers drive
 * the d and q currents to their references, with voltages limited to what the bus can
 * apply. The voltages go back to the stationary frame (inverse Park) and become the duty
 * cycles of the three half-bridges (space vector modulation).
 *
 * The transforms keep amplitudes: a balanced set of phase currents of amplitude I is a vector
 * of length I. Angles are given by their sine and cosine, which the caller computes once per
 * period, from a sensor or an estimator, with pbl_foc_sincos().
 *
 * @code{.c}
 * static struct pbl_foc_current_loop s_loop = {
 *   .d = {.kp = 2.0f, .ki = 2000.0f},
 *   .q = {.kp = 2.0f, .ki = 2000.0f},
 *   .period = 1.0f / 20000.0f,
 * };
 *
 * // Each PWM period
 * pbl_foc_sincos(theta, &s, &c);
 * pbl_foc_current_loop_run(&s_loop, &currents, s, c, &ref, vbus, duties);
 * @endcode
 * @{
 */

/** @brief Phase quantities. */
struct pbl_foc_abc {
  float a;
  float b;
  float c;
};

/** @brief Stationary frame quantities. */
struct pbl_foc_ab {
  float alpha;
  float beta;
};

/** @brief Rotor frame quantities. */
struct pbl_foc_dq {
  float d;
  float q;
};

/** @brief PI controller with a clamped integral. */
struct pbl_foc_pi {
  /** Proportional gain. */
  float kp;
  /** Integral gain, per second. */
  float ki;
  /** Integral term. */
  float integral;
};

/**
 * @brief Tracking loop of a position in counts, giving a smooth position and velocity.
 *
 * A second-order loop, critically damped, following counts that move in steps, as those of an
 * encoder or the sectors of Hall sensors. Its position is kept as counts and a fraction, so it
 * keeps its resolution however far it goes.
 */
struct pbl_foc_pll {
  /** Proportional gain, per second. */
  float kp;
  /** Integral gain, per second squared. */
  float ki;
  /** Whole counts of the position. */
  int32_t base;
  /** Fraction of a count of the position, from 0 to 1. */
  float fraction;
  /** Velocity, in counts per second. */
  float velocity;
};

/** @brief d-q current loop. */
struct pbl_foc_current_loop {
  /** d current controller, in volts per ampere. */
  struct pbl_foc_pi d;
  /** q current controller, in volts per ampere. */
  struct pbl_foc_pi q;
  /** Period at which the loop runs, in seconds. */
  float period;
  /** Last voltage applied, in volts. */
  struct pbl_foc_dq v;
};

/**
 * @brief Clarke transform of balanced phase currents.
 *
 * @param abc Phase quantities, summing to zero; @c c is ignored.
 * @param[out] ab Stationary frame quantities.
 */
static inline void pbl_foc_clarke(const struct pbl_foc_abc *abc, struct pbl_foc_ab *ab) {
  ab->alpha = abc->a;
  ab->beta = (abc->a + 2.0f * abc->b) * 0.57735026919f;
}

/**
 * @brief Park transform.
 *
 * @param ab Stationary frame quantities.
 * @param sin Sine of the electrical angle.
 * @param cos Cosine of the electrical angle.
 * @param[out] dq Rotor frame quantities.
 */
static inline void pbl_foc_park(const struct pbl_foc_ab *ab, float sin, float cos,
                                struct pbl_foc_dq *dq) {
  dq->d = ab->alpha * cos + ab->beta * sin;
  dq->q = ab->beta * cos - ab->alpha * sin;
}

/**
 * @brief Inverse Park transform.
 *
 * @param dq Rotor frame quantities.
 * @param sin Sine of the electrical angle.
 * @param cos Cosine of the electrical angle.
 * @param[out] ab Stationary frame quantities.
 */
static inline void pbl_foc_inv_park(const struct pbl_foc_dq *dq, float sin, float cos,
                                    struct pbl_foc_ab *ab) {
  ab->alpha = dq->d * cos - dq->q * sin;
  ab->beta = dq->d * sin + dq->q * cos;
}

/**
 * @brief Space vector modulation.
 *
 * Centers the phase voltages in the bus by adding a common mode, which reaches a vector of
 * length @p vbus / sqrt(3) without distortion; longer vectors are scaled down to it.
 *
 * @param v Voltage vector, in volts.
 * @param vbus Bus voltage, in volts.
 * @param[out] duties Duty cycles of the half-bridges, from 0 to 1.
 */
void pbl_foc_svm(const struct pbl_foc_ab *v, float vbus, float duties[3]);

/**
 * @brief Run a PI controller.
 *
 * The integral stops at the limit, so it does not wind up while the output saturates.
 *
 * @param pi Controller.
 * @param error Reference minus measurement.
 * @param period Time since the last run, in seconds.
 * @param limit Limit of the output, either sign.
 * @return Output, within the limit.
 */
static inline float pbl_foc_pi_run(struct pbl_foc_pi *pi, float error, float period, float limit) {
  pi->integral = PBL_CLAMP(pi->integral + pi->ki * error * period, -limit, limit);

  return PBL_CLAMP(pi->kp * error + pi->integral, -limit, limit);
}

/**
 * @brief Set the bandwidth of a tracking loop.
 *
 * @param pll Tracking loop.
 * @param bandwidth Bandwidth, in radians per second.
 */
void pbl_foc_pll_set_bandwidth(struct pbl_foc_pll *pll, float bandwidth);

/**
 * @brief Start a tracking loop at a position, at rest.
 *
 * @param pll Tracking loop.
 * @param position Position, in counts.
 */
void pbl_foc_pll_reset(struct pbl_foc_pll *pll, int32_t position);

/**
 * @brief Run a tracking loop on a measured position.
 *
 * @param pll Tracking loop.
 * @param position Measured position, in counts.
 * @param period Time since the last run, in seconds.
 */
void pbl_foc_pll_run(struct pbl_foc_pll *pll, int32_t position, float period);

/**
 * @brief Round down to a whole number, without the call into libm.
 *
 * @param x Number, within the range of an int32_t.
 * @return Largest whole number not above @p x.
 */
static inline int32_t pbl_foc_floor(float x) {
  int32_t n = (int32_t)x;

  return ((float)n > x) ? n - 1 : n;
}

/**
 * @brief Wrap an angle to -pi to pi.
 *
 * @param angle Angle, in radians.
 * @return Wrapped angle.
 */
static inline float pbl_foc_wrap(float angle) {
  const float two_pi = 6.28318531f;

  return angle - two_pi * (float)pbl_foc_floor((angle + 0.5f * two_pi) / two_pi);
}

/**
 * @brief Sine and cosine of an angle, together, faster than libm.
 *
 * Within 4e-7 from -pi to pi, and 1e-6 over a few turns.
 *
 * @param angle Angle, in radians, best within a few turns of zero.
 * @param[out] sin Sine of the angle.
 * @param[out] cos Cosine of the angle.
 */
void pbl_foc_sincos(float angle, float *sin, float *cos);

/**
 * @brief Clear the integral terms of a current loop, before it starts.
 *
 * @param loop Current loop.
 */
void pbl_foc_current_loop_reset(struct pbl_foc_current_loop *loop);

/**
 * @brief Run a current loop.
 *
 * The d voltage takes what the bus offers first, the q voltage the rest.
 *
 * @param loop Current loop.
 * @param currents Phase currents, in amperes.
 * @param sin Sine of the electrical angle.
 * @param cos Cosine of the electrical angle.
 * @param ref d and q current references, in amperes.
 * @param vbus Bus voltage, in volts.
 * @param[out] duties Duty cycles of the half-bridges, from 0 to 1.
 */
void pbl_foc_current_loop_run(struct pbl_foc_current_loop *loop, const struct pbl_foc_abc *currents,
                              float sin, float cos, const struct pbl_foc_dq *ref, float vbus,
                              float duties[3]);

/** @} */
