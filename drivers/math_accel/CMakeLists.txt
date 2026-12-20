# SPDX-FileCopyrightText: 2026 Core Devices LLC
# SPDX-License-Identifier: Apache-2.0

pbl_library()
pbl_library_sources(math_accel.c)
pbl_library_sources_ifdef(CONFIG_MATH_ACCEL_GD32_TMU gd32_tmu.c)
