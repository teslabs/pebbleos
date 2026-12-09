/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/device.h>
#include <pbl/util/bits.h>

/**
 * @defgroup drivers_inverter Inverter
 * @ingroup drivers
 * @brief Three-phase inverter class.
 *
 * An inverter drives the three phases of a motor with half-bridges switched at a fixed
 * frequency, and measures the phase currents once per switching period. Once started, it calls
 * a handler every period, from an interrupt, with what it measured in that period; the handler
 * sets the duty cycles of the next one, the fraction of the period each phase spends on the
 * high side:
 *
 * @code{.c}
 * static void prv_period(const struct pbl_inverter *inv, const struct pbl_inverter_sample *s,
 *                        void *data) {
 *   float duties[3];
 *
 *   // ... the current loop
 *   pbl_inverter_set_duties(inv, duties);
 * }
 *
 * ret = pbl_inverter_start(INVERTER, prv_period, NULL);
 * @endcode
 *
 * Currents are in amperes, positive flowing into the motor. A stopped inverter leaves the
 * phases floating.
 * @{
 */

struct pbl_inverter;

/**
 * @name Faults
 * What turned the switches of an inverter off, until it is started again.
 * @{
 */
/** A phase current went past the limit of the inverter. */
#define PBL_INVERTER_FAULT_OVERCURRENT PBL_BIT(0)
/** @} */

/** @brief What an inverter measured in a period. */
struct pbl_inverter_sample {
  /** Phase currents, in amperes. */
  float currents[3];
  /** Bus voltage, in volts, or NAN for an inverter that does not measure it. */
  float vbus;
  /** Faults, @c PBL_INVERTER_FAULT_* flags. */
  uint32_t faults;
};

/**
 * @brief Handler of a switching period, called from an interrupt.
 *
 * The interrupt may be a zero-latency one, as the driver's configuration chooses: the handler
 * then calls no kernel function, and pbl_irq_lock() does not hold it off.
 *
 * @param inv Inverter.
 * @param sample What the inverter measured in the period.
 * @param user_data User data given to pbl_inverter_start().
 */
typedef void (*pbl_inverter_handler_t)(const struct pbl_inverter *inv,
                                       const struct pbl_inverter_sample *sample, void *user_data);

/**
 * @brief Start switching, at 50 % duty cycles.
 *
 * Measures the offsets of the current sensors with the phases floating first.
 *
 * @param inv Inverter.
 * @param handler Handler of each period.
 * @param user_data User data passed to @p handler.
 * @return 0, @c -EALREADY if running, or another negative errno.
 */
int pbl_inverter_start(const struct pbl_inverter *inv, pbl_inverter_handler_t handler,
                       void *user_data);

/**
 * @brief Stop switching, leaving the phases floating.
 *
 * @param inv Inverter.
 * @return 0, or @c -EALREADY if stopped.
 */
int pbl_inverter_stop(const struct pbl_inverter *inv);

/**
 * @brief Set the duty cycles of the next period; callable from the handler.
 *
 * @param inv Inverter.
 * @param duties Duty cycles of the phases, from 0 to 1, clamped.
 */
void pbl_inverter_set_duties(const struct pbl_inverter *inv, const float duties[3]);

/**
 * @brief Get the switching frequency, at which the handler runs.
 *
 * @param inv Inverter.
 * @return Frequency, in Hz.
 */
uint32_t pbl_inverter_get_frequency(const struct pbl_inverter *inv);

/** @brief The inverter of the board, from its roles. */
extern const struct pbl_inverter *const INVERTER;

/** @} */
