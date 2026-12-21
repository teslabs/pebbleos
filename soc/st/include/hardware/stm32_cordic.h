/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <pbl/util/bits.h>

#define STM32_CORDIC_CSR_OFFSET   0x0000
#define STM32_CORDIC_WDATA_OFFSET 0x0004
#define STM32_CORDIC_RDATA_OFFSET 0x0008

#define CORDIC_CSR_FUNC_MASK      PBL_GENMASK(3, 0)
#define CORDIC_CSR_FUNC_COS       0U
#define CORDIC_CSR_FUNC_PHASE     2U
#define CORDIC_CSR_PRECISION_MASK PBL_GENMASK(7, 4)
#define CORDIC_CSR_SCALE_MASK     PBL_GENMASK(10, 8)
#define CORDIC_CSR_NRES           PBL_BIT(19)
#define CORDIC_CSR_NARGS          PBL_BIT(20)
#define CORDIC_CSR_RESSIZE        PBL_BIT(21)
#define CORDIC_CSR_ARGSIZE        PBL_BIT(22)
#define CORDIC_CSR_RRDY           PBL_BIT(31)
