/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <pbl/util/bits.h>

#define STM32G4_ADC_ISR_OFFSET    0x0000
#define STM32G4_ADC_IER_OFFSET    0x0004
#define STM32G4_ADC_CR_OFFSET     0x0008
#define STM32G4_ADC_CFGR_OFFSET   0x000c
#define STM32G4_ADC_SMPR1_OFFSET  0x0014
#define STM32G4_ADC_SMPR2_OFFSET  0x0018
#define STM32G4_ADC_SQR1_OFFSET   0x0030
#define STM32G4_ADC_DR_OFFSET     0x0040
#define STM32G4_ADC_JSQR_OFFSET   0x004c
#define STM32G4_ADC_JDR_OFFSET(n) (0x0080 + 4U * (n))

// Common registers, from the base of the ADC pair
#define STM32G4_ADC_CCR_OFFSET 0x0308

// ISR flags, cleared by writing them, and enabled by the same bits in IER
#define ADC_ISR_ADRDY PBL_BIT(0)
#define ADC_ISR_EOC   PBL_BIT(2)
#define ADC_ISR_EOS   PBL_BIT(3)
#define ADC_ISR_OVR   PBL_BIT(4)
#define ADC_ISR_JEOS  PBL_BIT(6)

#define ADC_CR_ADEN     PBL_BIT(0)
#define ADC_CR_ADSTART  PBL_BIT(2)
#define ADC_CR_JADSTART PBL_BIT(3)
#define ADC_CR_JADSTP   PBL_BIT(5)
#define ADC_CR_ADVREGEN PBL_BIT(28)
#define ADC_CR_DEEPPWD  PBL_BIT(29)
#define ADC_CR_ADCALDIF PBL_BIT(30)
#define ADC_CR_ADCAL    PBL_BIT(31)

#define ADC_CFGR_OVRMOD PBL_BIT(12)
#define ADC_CFGR_JQDIS  PBL_BIT(31)

#define ADC_SQR1_SQ1_MASK PBL_GENMASK(10, 6)

// Sampling time of a channel, three bits each, channels 0 to 9 in SMPR1, the others in SMPR2
#define ADC_SMPR_SMP_BITS 3U

#define ADC_JSQR_JL_MASK       PBL_GENMASK(1, 0)
#define ADC_JSQR_JEXTSEL_MASK  PBL_GENMASK(6, 2)
#define ADC_JSQR_JEXTEN_MASK   PBL_GENMASK(8, 7)
#define ADC_JSQR_JEXTEN_RISING 1U
#define ADC_JSQR_JSQ_SHIFT(n)  (9U + 6U * (n))

#define ADC_CCR_CKMODE_MASK  PBL_GENMASK(17, 16)
#define ADC_CCR_CKMODE_HCLK4 3U
