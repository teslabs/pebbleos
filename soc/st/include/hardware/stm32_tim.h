/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <pbl/util/bits.h>

// General-purpose and advanced-control timers

#define STM32_TIM_CR1_OFFSET    0x0000
#define STM32_TIM_CR2_OFFSET    0x0004
#define STM32_TIM_SMCR_OFFSET   0x0008
#define STM32_TIM_EGR_OFFSET    0x0014
#define STM32_TIM_CCMR1_OFFSET  0x0018
#define STM32_TIM_CCMR2_OFFSET  0x001c
#define STM32_TIM_CCER_OFFSET   0x0020
#define STM32_TIM_CNT_OFFSET    0x0024
#define STM32_TIM_PSC_OFFSET    0x0028
#define STM32_TIM_ARR_OFFSET    0x002c
#define STM32_TIM_RCR_OFFSET    0x0030
#define STM32_TIM_CCR_OFFSET(n) (0x0034 + 4U * (n))
#define STM32_TIM_BDTR_OFFSET   0x0044

#define TIM_CR1_CEN         PBL_BIT(0)
#define TIM_CR1_CMS_MASK    PBL_GENMASK(6, 5)
#define TIM_CR1_CMS_CENTER1 1U
#define TIM_CR1_ARPE        PBL_BIT(7)

#define TIM_CR2_MMS_MASK   PBL_GENMASK(6, 4)
#define TIM_CR2_MMS_OC4REF 7U

#define TIM_SMCR_SMS_MASK       PBL_GENMASK(2, 0)
#define TIM_SMCR_SMS_ENCODER_X4 3U

#define TIM_EGR_UG PBL_BIT(0)

// Output compare mode and preload of channel n, 0 to 3, in CCMR1 for 0 and 1, CCMR2 for 2 and 3
#define TIM_CCMR_OCPE(n)     PBL_BIT(3U + 8U * ((n) % 2U))
#define TIM_CCMR_OCM_MASK(n) PBL_GENMASK(6U + 8U * ((n) % 2U), 4U + 8U * ((n) % 2U))
#define TIM_CCMR_OCM_PWM1    6U
#define TIM_CCMR_OCM_PWM2    7U
// Channel n as an input on its own pin, with an input filter
#define TIM_CCMR_CCS_MASK(n) PBL_GENMASK(1U + 8U * ((n) % 2U), 8U * ((n) % 2U))
#define TIM_CCMR_CCS_TI      1U
#define TIM_CCMR_ICF_MASK(n) PBL_GENMASK(7U + 8U * ((n) % 2U), 4U + 8U * ((n) % 2U))

#define TIM_CCER_CCE(n) PBL_BIT(4U * (n))

#define TIM_BDTR_OSSI PBL_BIT(10)
#define TIM_BDTR_OSSR PBL_BIT(11)
#define TIM_BDTR_MOE  PBL_BIT(15)
