/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/drivers/clk.h>
#include <pbl/drivers/math_accel/driver.h>
#include <pbl/drivers/reset.h>
#include <pbl/kernel/compiler.h>
#include <pbl/kernel/irq.h>
#include <pbl/kernel/mmio.h>
#include <pbl/util/bits.h>

#include <hardware/stm32_cordic.h>

/**
 * @defgroup drivers_math_accel_stm32_cordic STM32 CORDIC
 * @ingroup drivers_math_accel
 * @brief @ref drivers_math_accel driver for the STM32 CORDIC co-processor.
 *
 * The co-processor computes on fixed-point numbers with 31 fractional bits, angles in half
 * turns: the bits of a @ref PBL_MATH_ACCEL_FMT_Q31 angle in turns. An operation takes two
 * arguments and gives two results; reading a result before it is ready stalls the bus, so an
 * element is a configuration, two writes and two reads, with interrupts locked.
 *
 * The functions here compute one element of an instance, for callers that inline them.
 * @{
 */

/** @brief STM32 CORDIC. */
struct pbl_math_accel_stm32_cordic {
  /** Math accelerator. */
  struct pbl_math_accel accel;
  /** Registers. */
  uintptr_t base;
  /** Clock, from PBL_CLK(). */
  struct pbl_clk clk;
  /** Reset, from PBL_RESET(). */
  struct pbl_reset reset;
};

/** Iterations, in fours: 24 bring the error of every function to about 2^-20. */
#define PBL_MATH_ACCEL_STM32_CORDIC_PRECISION 6U

/** @cond INTERNAL_HIDDEN */
extern const struct pbl_math_accel_ops pbl_math_accel_stm32_cordic_ops;
int pbl_math_accel_stm32_cordic_init(const struct pbl_device *dev);

static PBL_ALWAYS_INLINE void pbl_math_accel_stm32_cordic_op(
    const struct pbl_math_accel_stm32_cordic *cordic, uint32_t func, int32_t arg1, int32_t arg2,
    int32_t *res1, int32_t *res2) {
  uintptr_t base = cordic->base;
  unsigned int key = pbl_irq_save();

  pbl_writel(PBL_FIELD_PREP(CORDIC_CSR_FUNC_MASK, func) |
                 PBL_FIELD_PREP(CORDIC_CSR_PRECISION_MASK, PBL_MATH_ACCEL_STM32_CORDIC_PRECISION) |
                 CORDIC_CSR_NRES | CORDIC_CSR_NARGS,
             base + STM32_CORDIC_CSR_OFFSET);
  pbl_writel((uint32_t)arg1, base + STM32_CORDIC_WDATA_OFFSET);
  pbl_writel((uint32_t)arg2, base + STM32_CORDIC_WDATA_OFFSET);
  *res1 = (int32_t)pbl_readl(base + STM32_CORDIC_RDATA_OFFSET);
  *res2 = (int32_t)pbl_readl(base + STM32_CORDIC_RDATA_OFFSET);
  pbl_irq_restore(key);
}
/** @endcond */

/**
 * @brief Compute the sine and the cosine of an angle.
 *
 * @param cordic CORDIC.
 * @param angle Angle, turns × 2^32.
 * @param[out] sin Sine × 2^31.
 * @param[out] cos Cosine × 2^31.
 */
static PBL_ALWAYS_INLINE void pbl_math_accel_stm32_cordic_sin_cos_q31(
    const struct pbl_math_accel_stm32_cordic *cordic, int32_t angle, int32_t *sin, int32_t *cos) {
  pbl_math_accel_stm32_cordic_op(cordic, CORDIC_CSR_FUNC_COS, angle, INT32_MAX, cos, sin);
}

/**
 * @brief Compute the angle and the magnitude of a vector.
 *
 * The magnitude must stay below 1: a vector with a coordinate beyond 1/√2 may overflow it.
 *
 * @param cordic CORDIC.
 * @param x Abscissa × 2^31.
 * @param y Ordinate × 2^31.
 * @param[out] angle Angle, turns × 2^32.
 * @param[out] mag Magnitude × 2^31.
 */
static PBL_ALWAYS_INLINE void pbl_math_accel_stm32_cordic_polar_q31(
    const struct pbl_math_accel_stm32_cordic *cordic, int32_t x, int32_t y, int32_t *angle,
    int32_t *mag) {
  pbl_math_accel_stm32_cordic_op(cordic, CORDIC_CSR_FUNC_PHASE, x, y, angle, mag);
}

/**
 * @brief Define a CORDIC.
 *
 * @param sym Symbol of the instance.
 * @param _name Device name.
 * @param _base Registers.
 * @param _clk Clock, from PBL_CLK().
 * @param _reset Reset, from PBL_RESET().
 */
#define PBL_MATH_ACCEL_STM32_CORDIC_DEFINE(sym, _name, _base, _clk, _reset)                    \
  PBL_MATH_ACCEL_STATE_DEFINE(sym);                                                            \
  PBL_DEVICE_INSTANCE(sym, struct pbl_math_accel_stm32_cordic, struct pbl_math_accel, accel) { \
    .accel = PBL_MATH_ACCEL_INIT(sym, _name, pbl_math_accel_stm32_cordic_init, nullptr,        \
                                 &pbl_math_accel_stm32_cordic_ops),                            \
    .base = (_base), .clk = _clk, .reset = _reset,                                             \
  }

/** @} */
