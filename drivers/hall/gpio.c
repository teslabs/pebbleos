/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <pbl/devicetree.h>
#include <pbl/drivers/hall/gpio.h>
#include <pbl/util/misc.h>

static int prv_get_state(const struct pbl_hall *hall) {
  const struct pbl_hall_gpio *dev = PBL_CONTAINER_OF(hall, const struct pbl_hall_gpio, hall);
  int state = 0;

  for (int i = 0; i < 3; i++) {
    int ret = pbl_gpio_get(&dev->gpios[i]);

    if (ret < 0) {
      return ret;
    }
    state |= ret << i;
  }

  return state;
}

const struct pbl_hall_ops pbl_hall_gpio_ops = {
  .get_state = prv_get_state,
};

int pbl_hall_gpio_init(const struct pbl_device *dev) {
  const struct pbl_hall_gpio *hall = PBL_CONTAINER_OF(dev, const struct pbl_hall_gpio, hall.dev);

  for (int i = 0; i < 3; i++) {
    int ret = pbl_gpio_configure(&hall->gpios[i], PBL_GPIO_INPUT);

    if (ret != 0) {
      return ret;
    }
  }

  return 0;
}

#include PBL_DT_INSTANCES(gpio_hall_sensors)
