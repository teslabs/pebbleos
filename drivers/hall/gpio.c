/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <pbl/devicetree.h>
#include <pbl/drivers/hall/gpio.h>
#include <pbl/kernel/section.h>
#include <pbl/util/misc.h>
#include <pbl/util/size.h>

PBL_SECTION_HOT static int prv_get_state(const struct pbl_hall *hall) {
  const struct pbl_hall_gpio *dev = PBL_CONTAINER_OF(hall, const struct pbl_hall_gpio, hall);
  uint32_t state;
  int ret;

  ret = pbl_gpio_array_get(&dev->state->array, &state);
  if (ret != 0) {
    return ret;
  }

  return (int)state;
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

  return pbl_gpio_array_init(&hall->state->array, hall->gpios, PBL_ARRAY_SIZE(hall->gpios));
}

#include PBL_DT_INSTANCES(gpio_hall_sensors)
