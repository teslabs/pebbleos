/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/device.h>
#include <pbl/drivers/qdec.h>

/**
 * @defgroup drivers_qdec_driver Quadrature decoder drivers
 * @ingroup drivers_qdec
 * @brief Interface for quadrature decoder drivers.
 *
 * A driver embeds a struct pbl_qdec in its instance, sets it up with PBL_QDEC_STATE_DEFINE() and
 * PBL_QDEC_INIT(), and implements the struct pbl_qdec_ops the class calls.
 * @{
 */

/** @brief Driver operations. */
struct pbl_qdec_ops {
  /** Get the count, from any context. */
  int32_t (*get_count)(const struct pbl_qdec *qdec);
};

/** @brief A quadrature decoder. */
struct pbl_qdec {
  /** Device. */
  struct pbl_device dev;
  /** Driver operations. */
  const struct pbl_qdec_ops *ops;
};

/** @brief Class of the quadrature decoders. */
extern const struct pbl_device_class pbl_qdec_class;

/**
 * @brief Define the class state of decoder @p sym, for the driver's define macro.
 *
 * @param sym Symbol of the instance.
 */
#define PBL_QDEC_STATE_DEFINE(sym) PBL_DEVICE_STATE_DEFINE(sym)

/**
 * @brief Initializer for the struct pbl_qdec of decoder @p sym.
 *
 * @param sym Symbol of the instance, with its state defined by PBL_QDEC_STATE_DEFINE().
 * @param _name Name.
 * @param _init Device init function, or NULL.
 * @param _ops Driver operations.
 */
#define PBL_QDEC_INIT(sym, _name, _init, _ops)                                 \
  {                                                                            \
    .dev = PBL_DEVICE_INIT_CLASS(sym, _name, _init, nullptr, &pbl_qdec_class), \
    .ops = (_ops),                                                             \
  }

/** @} */
