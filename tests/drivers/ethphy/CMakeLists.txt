# SPDX-FileCopyrightText: 2026 Core Devices LLC
# SPDX-License-Identifier: Apache-2.0

pbl_clar_test(test_ethphy
  SOURCES
    drivers/base/device.c
    drivers/ethphy/ethphy.c
    drivers/ethphy/generic.c
    drivers/mdio/mdio.c
  DEFINES
    CONFIG_DEVICE_LOG_LEVEL=0
    CONFIG_DRIVER_ETHPHY_LOG_LEVEL=0
)
