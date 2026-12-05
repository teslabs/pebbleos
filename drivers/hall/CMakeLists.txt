# SPDX-FileCopyrightText: 2026 Core Devices LLC
# SPDX-License-Identifier: Apache-2.0

pbl_library()
pbl_library_sources(hall.c)
pbl_library_sources_ifdef(CONFIG_HALL_GPIO gpio.c)
pbl_library_sources_ifdef(CONFIG_HALL_SIM sim.c)
