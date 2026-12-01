/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <string.h>

#include <pbl/drivers/mcu.h>
#include <pbl/drivers/net/ethernet.h>
#include <pbl/kernel/assert.h>
#include <pbl/logging/logging.h>
#include <pbl/util/byteorder.h>
#include <pbl/util/hash.h>
#include <pbl/util/misc.h>

PBL_LOG_MODULE_DEFINE(driver_ethernet, CONFIG_DRIVER_ETHERNET_LOG_LEVEL);

#define ADDR_MULTICAST 0x01U
#define ADDR_LOCAL     0x02U

#define UID_MAX_SIZE 32U

PBL_DEVICE_CLASS_DEFINE(pbl_eth_class, "eth");

static void prv_lock(const struct pbl_eth *eth) {
  PBL_ASSERTN(pbl_device_is_ready(&eth->dev));
  pbl_mutex_lock(&eth->state->lock, PBL_FOREVER);
}

static void prv_unlock(const struct pbl_eth *eth) {
  pbl_mutex_unlock(&eth->state->lock);
}

static bool prv_addr_is_zero(const uint8_t addr[PBL_ETH_ADDR_LEN]) {
  for (size_t i = 0U; i < PBL_ETH_ADDR_LEN; i++) {
    if (addr[i] != 0U) {
      return false;
    }
  }

  return true;
}

// A locally administered unicast address from the unique ID, the same on every boot
static int prv_derive_addr(uint8_t addr[PBL_ETH_ADDR_LEN]) {
  static const char salt[] = "pbl-eth";
  uint8_t uid[UID_MAX_SIZE];
  size_t uid_len = sizeof(uid);
  uint32_t h0, h1;
  int ret;

  ret = mcu_get_serial(uid, &uid_len);
  if (ret != 0) {
    return ret;
  }

  h0 = hash_update(HASH_INIT, uid, uid_len);
  h1 = hash_update(hash_update(HASH_INIT, salt, sizeof(salt)), uid, uid_len);

  pbl_put_be32(h0, addr);
  pbl_put_be16((uint16_t)h1, &addr[4]);
  addr[0] = (uint8_t)((addr[0] & ~ADDR_MULTICAST) | ADDR_LOCAL);

  return 0;
}

static void prv_link_changed(const struct pbl_net_phy *phy, const struct pbl_net_phy_link *link,
                             struct pbl_net_phy_listener *listener) {
  struct pbl_eth_state *state = PBL_CONTAINER_OF(listener, struct pbl_eth_state, phy_listener);
  const struct pbl_eth *eth = state->eth;
  bool up = false;
  bool changed;
  int ret;

  prv_lock(eth);

  if (state->started && link->up) {
    ret = eth->ops->adjust_link(eth, link);
    if (ret != 0) {
      PBL_LOG_ERR("Link setup failed (%d)", ret);
    } else {
      up = true;
    }
  }

  changed = up != state->link_up;
  state->link_up = up;

  prv_unlock(eth);

  if (changed && state->cb != nullptr && state->cb->link_changed != nullptr) {
    state->cb->link_changed(eth, up, state->arg);
  }
}

// A buffer from pbl_eth_send_loan(): none, lent, or lent across a stop, only to be given back
enum {
  TX_LOAN_NONE,
  TX_LOAN_LENT,
  TX_LOAN_STALE,
};

int pbl_eth_dev_init(const struct pbl_device *dev) {
  const struct pbl_eth *eth = PBL_CONTAINER_OF(dev, const struct pbl_eth, dev);
  struct pbl_eth_state *state = eth->state;
  int ret;

  *state = (struct pbl_eth_state){
    .eth = eth,
    .phy_listener = {.link_changed = prv_link_changed},
  };
  pbl_mutex_init(&state->lock);

  if (eth->addr != nullptr) {
    if ((eth->addr[0] & ADDR_MULTICAST) != 0U || prv_addr_is_zero(eth->addr)) {
      return -EINVAL;
    }
    memcpy(state->addr, eth->addr, PBL_ETH_ADDR_LEN);
  } else {
    ret = prv_derive_addr(state->addr);
    if (ret != 0) {
      return ret;
    }
  }

  // The MAC may need the clocks of a running PHY to come up
  ret = pbl_device_init(&eth->phy->dev);
  if (ret != 0) {
    return ret;
  }

  pbl_mutex_lock(&state->lock, PBL_FOREVER);
  ret = eth->ops->init(eth, state->addr);
  pbl_mutex_unlock(&state->lock);
  if (ret != 0) {
    return ret;
  }

  pbl_net_phy_add_listener(eth->phy, &state->phy_listener);

  return 0;
}

void pbl_eth_set_callbacks(const struct pbl_eth *eth, const struct pbl_eth_callbacks *cb,
                           void *arg) {
  prv_lock(eth);
  PBL_ASSERTN(!eth->state->started);
  eth->state->cb = cb;
  eth->state->arg = arg;
  prv_unlock(eth);
}

// The PHY is started and stopped unlocked: its listener takes the lock
int pbl_eth_start(const struct pbl_eth *eth) {
  struct pbl_eth_state *state = eth->state;
  int ret;

  prv_lock(eth);

  if (state->started) {
    prv_unlock(eth);
    return -EALREADY;
  }

  ret = eth->ops->start(eth);
  if (ret == 0) {
    state->started = true;
  }

  prv_unlock(eth);

  if (ret != 0) {
    return ret;
  }

  ret = pbl_net_phy_start(eth->phy, PBL_NET_PHY_ADV_ALL);
  if (ret != 0) {
    prv_lock(eth);
    state->started = false;
    (void)eth->ops->stop(eth);
    prv_unlock(eth);
  }

  return ret;
}

int pbl_eth_stop(const struct pbl_eth *eth) {
  struct pbl_eth_state *state = eth->state;
  bool was_up;
  int ret;

  prv_lock(eth);

  if (!state->started) {
    prv_unlock(eth);
    return -EALREADY;
  }

  state->started = false;
  if (state->tx_loan == TX_LOAN_LENT) {
    state->tx_loan = TX_LOAN_STALE;
  }
  was_up = state->link_up;
  state->link_up = false;
  ret = eth->ops->stop(eth);

  prv_unlock(eth);

  (void)pbl_net_phy_stop(eth->phy);

  if (was_up && state->cb != nullptr && state->cb->link_changed != nullptr) {
    state->cb->link_changed(eth, false, state->arg);
  }

  return ret;
}

int pbl_eth_send(const struct pbl_eth *eth, const struct pbl_eth_buf *bufs, size_t num_bufs,
                 uint32_t flags) {
  size_t len = 0U;
  int ret;

  if ((flags & PBL_ETH_TX_CSUM) != 0U && (eth->ops->caps & PBL_ETH_CAP_TX_CSUM) == 0U) {
    return -ENOTSUP;
  }

  for (size_t i = 0U; i < num_bufs; i++) {
    if (bufs[i].len > PBL_ETH_FRAME_MAX - len) {
      return -EMSGSIZE;
    }
    len += bufs[i].len;
  }

  if (len < PBL_ETH_HDR_LEN) {
    return -EMSGSIZE;
  }

  prv_lock(eth);

  if (!eth->state->started || !eth->state->link_up) {
    prv_unlock(eth);
    return -ENETDOWN;
  }

  if (eth->state->tx_loan != TX_LOAN_NONE) {
    prv_unlock(eth);
    return -EBUSY;
  }

  ret = eth->ops->send(eth, bufs, num_bufs, len, flags);

  prv_unlock(eth);

  return ret;
}

int pbl_eth_recv(const struct pbl_eth *eth, void *buf, size_t len) {
  int ret;

  prv_lock(eth);

  if (!eth->state->started) {
    prv_unlock(eth);
    return -ENETDOWN;
  }

  ret = eth->ops->recv(eth, buf, len);

  prv_unlock(eth);

  return ret;
}

int pbl_eth_recv_loan(const struct pbl_eth *eth, struct pbl_eth_rx_loan *loan) {
  int ret;

  if ((eth->ops->caps & PBL_ETH_CAP_RX_LOAN) == 0U) {
    return -ENOTSUP;
  }

  prv_lock(eth);

  if (!eth->state->started) {
    prv_unlock(eth);
    return -ENETDOWN;
  }

  ret = eth->ops->recv_loan(eth, loan);

  prv_unlock(eth);

  return ret;
}

void pbl_eth_recv_return(const struct pbl_eth *eth, const struct pbl_eth_rx_loan *loan) {
  prv_lock(eth);
  eth->ops->recv_return(eth, loan);
  prv_unlock(eth);
}

int pbl_eth_send_loan(const struct pbl_eth *eth, struct pbl_eth_tx_loan *loan) {
  struct pbl_eth_state *state = eth->state;
  int ret;

  if ((eth->ops->caps & PBL_ETH_CAP_TX_LOAN) == 0U) {
    return -ENOTSUP;
  }

  prv_lock(eth);

  if (!state->started || !state->link_up) {
    prv_unlock(eth);
    return -ENETDOWN;
  }

  if (state->tx_loan != TX_LOAN_NONE) {
    prv_unlock(eth);
    return -EBUSY;
  }

  ret = eth->ops->send_loan(eth, loan);
  if (ret == 0) {
    state->tx_loan = TX_LOAN_LENT;
  }

  prv_unlock(eth);

  return ret;
}

int pbl_eth_send_commit(const struct pbl_eth *eth, const struct pbl_eth_tx_loan *loan, size_t off,
                        size_t len, uint32_t flags) {
  struct pbl_eth_state *state = eth->state;
  int ret = 0;

  if (len != 0U) {
    if ((flags & PBL_ETH_TX_CSUM) != 0U && (eth->ops->caps & PBL_ETH_CAP_TX_CSUM) == 0U) {
      ret = -ENOTSUP;
    } else if (len < PBL_ETH_HDR_LEN || len > PBL_ETH_FRAME_MAX || off > loan->size ||
               len > loan->size - off) {
      ret = -EMSGSIZE;
    }
  }

  prv_lock(eth);

  PBL_ASSERTN(state->tx_loan != TX_LOAN_NONE);

  if (state->tx_loan == TX_LOAN_STALE) {
    state->tx_loan = TX_LOAN_NONE;
    prv_unlock(eth);
    return len != 0U ? -ENETDOWN : 0;
  }

  if (ret == 0 && len != 0U && !state->link_up) {
    ret = -ENETDOWN;
  }

  // An error gives the buffer back unsent
  if (ret == 0) {
    ret = eth->ops->send_commit(eth, loan, off, len, flags);
  } else {
    (void)eth->ops->send_commit(eth, loan, 0U, 0U, 0U);
  }
  state->tx_loan = TX_LOAN_NONE;

  prv_unlock(eth);

  return ret;
}

int pbl_eth_set_filter(const struct pbl_eth *eth, uint32_t flags,
                       const uint8_t (*mcast)[PBL_ETH_ADDR_LEN], size_t num_mcast) {
  int ret;

  for (size_t i = 0U; i < num_mcast; i++) {
    if ((mcast[i][0] & ADDR_MULTICAST) == 0U) {
      return -EINVAL;
    }
  }

  prv_lock(eth);
  ret = eth->ops->set_filter(eth, flags, mcast, num_mcast);
  prv_unlock(eth);

  return ret;
}

uint32_t pbl_eth_get_caps(const struct pbl_eth *eth) {
  return eth->ops->caps;
}

void pbl_eth_get_addr(const struct pbl_eth *eth, uint8_t addr[PBL_ETH_ADDR_LEN]) {
  PBL_ASSERTN(pbl_device_is_ready(&eth->dev));
  memcpy(addr, eth->state->addr, PBL_ETH_ADDR_LEN);
}

bool pbl_eth_link_is_up(const struct pbl_eth *eth) {
  bool up;

  prv_lock(eth);
  up = eth->state->started && eth->state->link_up;
  prv_unlock(eth);

  return up;
}

void pbl_eth_report_rx(const struct pbl_eth *eth) {
  const struct pbl_eth_state *state = eth->state;

  if (state->cb != nullptr && state->cb->rx_ready != nullptr) {
    state->cb->rx_ready(eth, state->arg);
  }
}

void pbl_eth_report_tx(const struct pbl_eth *eth) {
  const struct pbl_eth_state *state = eth->state;

  if (state->cb != nullptr && state->cb->tx_ready != nullptr) {
    state->cb->tx_ready(eth, state->arg);
  }
}
