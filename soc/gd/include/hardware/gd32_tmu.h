/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <pbl/util/bits.h>

#define GD32_TMU_IDATA0_OFFSET 0x0000U
#define GD32_TMU_IDATA1_OFFSET 0x0004U
#define GD32_TMU_CTL_OFFSET    0x0008U
#define GD32_TMU_DATA0_OFFSET  0x000cU
#define GD32_TMU_DATA1_OFFSET  0x0010U
#define GD32_TMU_STAT_OFFSET   0x0014U

#define TMU_CTL_TMUEN      PBL_BIT(0)
#define TMU_CTL_MODE_MASK  PBL_GENMASK(4, 1)
#define TMU_CTL_MODE_SIN   3U
#define TMU_CTL_MODE_COS   4U
#define TMU_CTL_MODE_ATAN  5U
#define TMU_CTL_MODE_RATIO 6U

#define TMU_STAT_OVRF PBL_BIT(0)
#define TMU_STAT_UDRF PBL_BIT(1)
