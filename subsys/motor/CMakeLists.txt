# SPDX-FileCopyrightText: 2026 Core Devices LLC
# SPDX-License-Identifier: Apache-2.0

pbl_library()
pbl_library_sources(motor.c)
pbl_library_sources_ifdef(CONFIG_MOTOR_IDENTIFY identify.c)
pbl_library_optimize_speed(motor.c)
