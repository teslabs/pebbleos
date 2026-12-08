/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/util/bits.h>

/**
 * @defgroup soc_pac PAC55XX
 * @ingroup soc
 * @brief Qorvo PAC55XX SoC interfaces.
 */

/**
 * @defgroup soc_pac_trigger Triggers
 * @ingroup soc_pac
 * @brief The triggers the PWM timers give the ADC sequencer.
 *
 * A trigger is an edge of the output of a capture and compare unit of a PWM timer. The ADC
 * sequencer numbers them from 0 to 31: Timer A's units 0 to 7, then Timer B's, C's and D's.
 * @{
 */

/** @brief Rising edge. */
#define PBL_SOC_PAC_TRIGGER_RISING 1U
/** @brief Falling edge. */
#define PBL_SOC_PAC_TRIGGER_FALLING 2U

/** @cond INTERNAL_HIDDEN */
#define PBL_SOC_PAC_TRIGGER_INDEX_MASK PBL_GENMASK(4, 0)
#define PBL_SOC_PAC_TRIGGER_EDGE_MASK  PBL_GENMASK(9, 8)
/** @endcond */

/**
 * @brief A trigger.
 *
 * @param index Trigger of the ADC sequencer, from 0 to 31.
 * @param edge Edge, @ref PBL_SOC_PAC_TRIGGER_RISING or @ref PBL_SOC_PAC_TRIGGER_FALLING.
 */
#define PBL_SOC_PAC_TRIGGER(index, edge)                   \
  (PBL_FIELD_PREP(PBL_SOC_PAC_TRIGGER_INDEX_MASK, index) | \
   PBL_FIELD_PREP(PBL_SOC_PAC_TRIGGER_EDGE_MASK, edge))

/** @} */
