/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <string.h>

#include <pbl/drivers/ethphy.h>
#include <pbl/kernel/assert.h>
#include <pbl/kernel/work.h>
#include <pbl/logging/logging.h>
#include <pbl/util/misc.h>

PBL_LOG_MODULE_DEFINE(driver_ethphy, CONFIG_DRIVER_ETHPHY_LOG_LEVEL);

#define POLL_PERIOD PBL_SEC(1U)

PBL_DEVICE_CLASS_DEFINE(pbl_ethphy_class, "ethphy");

static void prv_lock(const struct pbl_ethphy *phy) {
  PBL_ASSERTN(pbl_device_is_ready(&phy->dev));
  pbl_mutex_lock(&phy->state->lock, PBL_FOREVER);
}

static void prv_unlock(const struct pbl_ethphy *phy) {
  pbl_mutex_unlock(&phy->state->lock);
}

static bool prv_link_equal(const struct pbl_ethphy_link *a, const struct pbl_ethphy_link *b) {
  if (a->up != b->up) {
    return false;
  }

  return !a->up || (a->full_duplex == b->full_duplex && a->speed == b->speed);
}

// The listeners query the PHY, so they run unlocked; they are only ever added
static void prv_report(const struct pbl_ethphy *phy, const struct pbl_ethphy_link *link) {
  struct pbl_ethphy_listener *l;

  prv_lock(phy);
  l = phy->state->listeners;
  prv_unlock(phy);

  PBL_LOG_DBG("Link %s", link->up ? "up" : "down");

  for (; l != nullptr; l = l->next) {
    l->link_changed(phy, link, l);
  }
}

// The report lock keeps reports in the order the state changed
static void prv_poll(struct pbl_work *work) {
  struct pbl_delayed_work *dwork = PBL_CONTAINER_OF(work, struct pbl_delayed_work, work);
  struct pbl_ethphy_state *state = PBL_CONTAINER_OF(dwork, struct pbl_ethphy_state, poll);
  const struct pbl_ethphy *phy = state->phy;
  struct pbl_ethphy_link link = {0};
  bool changed = false;
  int ret;

  pbl_mutex_lock(&state->report_lock, PBL_FOREVER);
  prv_lock(phy);

  if (!state->started) {
    prv_unlock(phy);
    pbl_mutex_unlock(&state->report_lock);
    return;
  }

  ret = phy->ops->get_link(phy, &link);
  if (ret != 0) {
    PBL_LOG_WRN("Link read failed (%d)", ret);
  } else if (!prv_link_equal(&link, &state->link)) {
    state->link = link;
    changed = true;
  }

  pbl_delayed_work_schedule(&pbl_sys_workq, &state->poll, POLL_PERIOD);
  prv_unlock(phy);

  if (changed) {
    prv_report(phy, &link);
  }

  pbl_mutex_unlock(&state->report_lock);
}

int pbl_ethphy_dev_init(const struct pbl_device *dev) {
  const struct pbl_ethphy *phy = PBL_CONTAINER_OF(dev, const struct pbl_ethphy, dev);
  struct pbl_ethphy_state *state = phy->state;
  int ret;

  *state = (struct pbl_ethphy_state){.phy = phy};
  pbl_mutex_init(&state->lock);
  pbl_mutex_init(&state->report_lock);
  pbl_delayed_work_init(&state->poll, prv_poll);

  if (phy->ops->init == nullptr) {
    return 0;
  }

  pbl_mutex_lock(&state->lock, PBL_FOREVER);
  ret = phy->ops->init(phy);
  pbl_mutex_unlock(&state->lock);

  return ret;
}

int pbl_ethphy_start(const struct pbl_ethphy *phy, uint32_t adv) {
  struct pbl_ethphy_state *state = phy->state;
  int ret;

  if ((adv & PBL_ETHPHY_ADV_ALL) == 0U) {
    return -EINVAL;
  }

  prv_lock(phy);

  if (state->started) {
    prv_unlock(phy);
    return -EALREADY;
  }

  ret = phy->ops->start(phy, adv & PBL_ETHPHY_ADV_ALL);
  if (ret == 0) {
    state->started = true;
    state->link = (struct pbl_ethphy_link){0};
    pbl_delayed_work_schedule(&pbl_sys_workq, &state->poll, POLL_PERIOD);
  }

  prv_unlock(phy);

  return ret;
}

int pbl_ethphy_stop(const struct pbl_ethphy *phy) {
  struct pbl_ethphy_state *state = phy->state;
  bool was_up;
  int ret;

  pbl_mutex_lock(&state->report_lock, PBL_FOREVER);
  prv_lock(phy);

  if (!state->started) {
    prv_unlock(phy);
    pbl_mutex_unlock(&state->report_lock);
    return -EALREADY;
  }

  // A poll already running sees the PHY stopped and does not reschedule
  pbl_delayed_work_cancel(&state->poll);
  state->started = false;
  was_up = state->link.up;
  state->link = (struct pbl_ethphy_link){0};
  ret = phy->ops->stop(phy);

  prv_unlock(phy);

  if (was_up) {
    prv_report(phy, &(struct pbl_ethphy_link){0});
  }

  pbl_mutex_unlock(&state->report_lock);

  return ret;
}

void pbl_ethphy_get_link(const struct pbl_ethphy *phy, struct pbl_ethphy_link *link) {
  prv_lock(phy);
  *link = phy->state->link;
  prv_unlock(phy);
}

void pbl_ethphy_add_listener(const struct pbl_ethphy *phy, struct pbl_ethphy_listener *listener) {
  prv_lock(phy);
  listener->next = phy->state->listeners;
  phy->state->listeners = listener;
  prv_unlock(phy);
}
