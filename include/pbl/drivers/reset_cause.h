/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <pbl/device.h>
#include <pbl/drivers/mcu_reboot_reason.h>

/**
 * @defgroup drivers_reset_cause Reset cause
 * @ingroup drivers
 * @brief Reset cause class.
 *
 * A reset cause is a struct pbl_reset_cause device: the block that latches why the system last
 * reset, such as the power or clock controller of the SoC. The cause is read when the device comes
 * up, so it stays available once the hardware latch is cleared.
 *
 * @code{.c}
 * struct pbl_mcu_reboot_reason cause;
 *
 * if (pbl_reset_cause_get(RESET_CAUSE, &cause) == 0) {
 *   (void)pbl_reset_cause_clear(RESET_CAUSE);
 * }
 * @endcode
 * @{
 */

struct pbl_reset_cause;

/** @brief Reset cause driver operations. */
struct pbl_reset_cause_ops {
  /** Read the causes latched by the hardware. */
  int (*read)(const struct pbl_reset_cause *rc, struct pbl_mcu_reboot_reason *cause);
  /** Clear the causes latched by the hardware. */
  int (*clear)(const struct pbl_reset_cause *rc);
};

/** @brief Reset cause. */
struct pbl_reset_cause {
  /** Device. */
  struct pbl_device dev;
  /** Driver operations. */
  const struct pbl_reset_cause_ops *ops;
  /** Causes read when the device came up. */
  struct pbl_mcu_reboot_reason *cause;
};

/** @cond INTERNAL_HIDDEN */
extern const struct pbl_device_class pbl_reset_cause_class;
int pbl_reset_cause_dev_init(const struct pbl_device *dev);
/** @endcond */

/** @brief The board's reset cause. */
extern const struct pbl_reset_cause *const RESET_CAUSE;

/**
 * @brief Define the class state of a reset cause.
 *
 * @param sym Symbol of the instance.
 */
#define PBL_RESET_CAUSE_STATE_DEFINE(sym) \
  PBL_DEVICE_STATE_DEFINE(sym);           \
  static struct pbl_mcu_reboot_reason sym##_reset_cause

/**
 * @brief Initialize a struct pbl_reset_cause.
 *
 * @param sym Symbol of the instance, as passed to PBL_RESET_CAUSE_STATE_DEFINE().
 * @param _name Device name.
 * @param _parent Parent device, or NULL.
 * @param _ops Driver operations.
 */
#define PBL_RESET_CAUSE_INIT(sym, _name, _parent, _ops)                         \
  {                                                                             \
    .dev = PBL_DEVICE_INIT_CLASS(sym, _name, pbl_reset_cause_dev_init, _parent, \
                                 &pbl_reset_cause_class),                       \
    .ops = (_ops),                                                              \
    .cause = &sym##_reset_cause,                                                \
  }

/**
 * @brief Get the causes of the last reset.
 *
 * @param rc Reset cause.
 * @param[out] cause Causes, read when the device came up; those the hardware cannot report are
 *             clear.
 * @return 0, -ENODEV if the device is not ready.
 */
int pbl_reset_cause_get(const struct pbl_reset_cause *rc, struct pbl_mcu_reboot_reason *cause);

/**
 * @brief Clear the causes latched by the hardware, so the next reset reports its own.
 *
 * pbl_reset_cause_get() keeps reporting the causes read when the device came up.
 *
 * @param rc Reset cause.
 * @return 0, -ENODEV if the device is not ready, or a negative errno.
 */
int pbl_reset_cause_clear(const struct pbl_reset_cause *rc);

/** @} */
