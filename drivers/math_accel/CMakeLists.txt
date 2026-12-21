# SPDX-FileCopyrightText: 2026 Core Devices LLC
# SPDX-License-Identifier: Apache-2.0

pbl_library()
pbl_library_sources(math_accel.c)
pbl_library_sources_ifdef(CONFIG_MATH_ACCEL_STM32_CORDIC stm32_cordic.c)
