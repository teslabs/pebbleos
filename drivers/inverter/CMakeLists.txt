# SPDX-FileCopyrightText: 2026 Core Devices LLC
# SPDX-License-Identifier: Apache-2.0

pbl_library()
pbl_library_sources(inverter.c)
pbl_library_sources_ifdef(CONFIG_INVERTER_PAC55XX pac55xx.c)
pbl_library_sources_ifdef(CONFIG_INVERTER_SIM sim.c)
pbl_library_optimize_speed(pac55xx.c)
