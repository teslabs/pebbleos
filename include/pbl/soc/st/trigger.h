/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

/**
 * @defgroup soc_st_trigger STM32 triggers
 * @ingroup soc_st
 * @brief The hardware triggers timers give other peripherals, as an ADC.
 *
 * A trigger is the output of a timer, numbered as its trigger node in the devicetree numbers it:
 * TIM1 is 0, TIM2 is 1, and so on.
 * @{
 */

/** @brief Trigger output TRGO. */
#define PBL_SOC_ST_TRIGGER_TRGO 0U
/** @brief Trigger output TRGO2. */
#define PBL_SOC_ST_TRIGGER_TRGO2 1U

/**
 * @brief A trigger.
 *
 * @param timer Timer index, 0 for TIM1.
 * @param output Output, @ref PBL_SOC_ST_TRIGGER_TRGO or @ref PBL_SOC_ST_TRIGGER_TRGO2.
 */
#define PBL_SOC_ST_TRIGGER(timer, output) (((uint32_t)(timer) << 4) | (uint32_t)(output))

/** @} */
