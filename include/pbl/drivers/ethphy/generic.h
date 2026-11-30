/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/drivers/ethphy.h>
#include <pbl/drivers/mdio.h>

/**
 * @defgroup drivers_ethphy_generic Generic Ethernet PHY
 * @ingroup drivers_ethphy
 * @brief Ethernet PHY driven through the IEEE 802.3 clause 22 registers alone.
 *
 * Takes 10BASE-T and 100BASE-TX links negotiated by auto-negotiation; a link partner with
 * auto-negotiation off is seen as no link.
 * @{
 */

/** @cond INTERNAL_HIDDEN */
struct pbl_ethphy_generic_state {
  uint32_t caps;
};
/** @endcond */

/** @brief Generic Ethernet PHY. */
struct pbl_ethphy_generic {
  /** Ethernet PHY, child of the MDIO bus. */
  struct pbl_ethphy phy;
  /** Driver state. */
  struct pbl_ethphy_generic_state *state;
  /** MDIO bus. */
  const struct pbl_mdio *mdio;
  /** Address on the bus. */
  uint8_t addr;
};

/** @cond INTERNAL_HIDDEN */
extern const struct pbl_ethphy_ops pbl_ethphy_generic_ops;
/** @endcond */

/**
 * @brief Define a generic Ethernet PHY.
 *
 * @param sym Symbol of the PHY.
 * @param _mdio MDIO bus.
 * @param _addr Address on the bus.
 */
#define PBL_ETHPHY_GENERIC_DEFINE(sym, _mdio, _addr)                               \
  PBL_ETHPHY_STATE_DEFINE(sym);                                                    \
  static struct pbl_ethphy_generic_state sym##_generic_state;                      \
  PBL_DEVICE_INSTANCE(sym, struct pbl_ethphy_generic, struct pbl_ethphy, phy) {    \
    .phy = PBL_ETHPHY_INIT(sym, "ethphy", &(_mdio)->dev, &pbl_ethphy_generic_ops), \
    .state = &sym##_generic_state, .mdio = (_mdio), .addr = (_addr),               \
  }

/** @} */
