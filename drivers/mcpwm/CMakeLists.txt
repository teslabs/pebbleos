# SPDX-FileCopyrightText: 2026 Core Devices LLC
# SPDX-License-Identifier: Apache-2.0

pbl_library()
pbl_library_sources(mcpwm.c)
pbl_library_sources_ifdef(CONFIG_MCPWM_STM32 stm32.c)
