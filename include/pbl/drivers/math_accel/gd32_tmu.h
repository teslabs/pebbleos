/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/drivers/clk.h>
#include <pbl/drivers/math_accel/driver.h>

/**
 * @defgroup drivers_math_accel_gd32_tmu GD32 TMU
 * @ingroup drivers_math_accel
 * @brief @ref drivers_math_accel driver for the GigaDevice GD32 Trigonometric Math Unit.
 *
 * The unit computes one function at a time, in 7 clock cycles, on single-precision
 * floating-point numbers and on angles in turns. It has one set of registers: an operation
 * writes, runs and reads them with interrupts locked.
 *
 * The sine and the cosine take a function each, and the angle of a vector takes two. The unit is
 * given the fraction of a turn of an angle, and a result it reports as an underflow is zero.
 * @{
 */

/** @brief GD32 TMU. */
struct pbl_math_accel_gd32_tmu {
  /** Math accelerator. */
  struct pbl_math_accel accel;
  /** Registers. */
  uintptr_t base;
  /** Clock, from PBL_CLK(). */
  struct pbl_clk clk;
};

/** @cond INTERNAL_HIDDEN */
extern const struct pbl_math_accel_ops pbl_math_accel_gd32_tmu_ops;
int pbl_math_accel_gd32_tmu_init(const struct pbl_device *dev);
/** @endcond */

/**
 * @brief Define a TMU.
 *
 * @param sym Symbol of the instance.
 * @param _name Device name.
 * @param _base Registers.
 * @param _clk Clock, from PBL_CLK().
 */
#define PBL_MATH_ACCEL_GD32_TMU_DEFINE(sym, _name, _base, _clk)                              \
  PBL_MATH_ACCEL_STATE_DEFINE(sym);                                                          \
  PBL_DEVICE_INSTANCE(sym, struct pbl_math_accel_gd32_tmu, struct pbl_math_accel, accel) = { \
    .accel = PBL_MATH_ACCEL_INIT(sym, _name, pbl_math_accel_gd32_tmu_init, nullptr,          \
                                 &pbl_math_accel_gd32_tmu_ops),                              \
    .base = (_base),                                                                         \
    .clk = _clk,                                                                             \
  }

/** @} */
