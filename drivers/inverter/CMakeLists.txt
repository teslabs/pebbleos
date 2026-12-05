# SPDX-FileCopyrightText: 2026 Core Devices LLC
# SPDX-License-Identifier: Apache-2.0

pbl_library()
pbl_library_sources(inverter.c)
pbl_library_sources_ifdef(CONFIG_INVERTER_L6230 l6230.c)
pbl_library_sources_ifdef(CONFIG_INVERTER_SIM sim.c)
