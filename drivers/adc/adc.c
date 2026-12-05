/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>

#include <pbl/drivers/adc/driver.h>
#include <pbl/logging/logging.h>
#include <pbl/util/misc.h>

PBL_LOG_MODULE_DEFINE(driver_adc, CONFIG_DRIVER_ADC_LOG_LEVEL);

PBL_DEVICE_CLASS_DEFINE(pbl_adc_class, "adc");

int pbl_adc_dev_init(const struct pbl_device *dev) {
  const struct pbl_adc *adc = PBL_CONTAINER_OF(dev, const struct pbl_adc, dev);
  int ret;

  if (adc->ops->init == nullptr) {
    return 0;
  }

  pbl_mutex_lock(&adc->state->lock, PBL_FOREVER);
  ret = adc->ops->init(adc);
  pbl_mutex_unlock(&adc->state->lock);

  return ret;
}

int pbl_adc_read(const struct pbl_adc_channel *channel, int32_t *microvolt) {
  const struct pbl_adc *adc = channel->adc;
  int ret;

  if (!pbl_device_is_ready(&adc->dev)) {
    return -ENODEV;
  }

  if (channel->id >= adc->num_channels) {
    return -EINVAL;
  }

  pbl_mutex_lock(&adc->state->lock, PBL_FOREVER);
  ret = adc->ops->read(adc, channel->id, microvolt);
  pbl_mutex_unlock(&adc->state->lock);

  return ret;
}

#ifdef CONFIG_ADC_SEQUENCE
int pbl_adc_sequence_start(const struct pbl_adc *adc, const struct pbl_adc_sequence *seq) {
  int ret;

  if (!pbl_device_is_ready(&adc->dev)) {
    return -ENODEV;
  }

  if (adc->ops->sequence_start == nullptr || seq->handler == nullptr || seq->num_channels == 0U) {
    return -EINVAL;
  }

  for (uint8_t i = 0U; i < seq->num_channels; i++) {
    if (seq->channels[i] >= adc->num_channels) {
      return -EINVAL;
    }
  }

  pbl_mutex_lock(&adc->state->lock, PBL_FOREVER);
  if (adc->state->seq != nullptr) {
    ret = -EBUSY;
  } else {
    ret = adc->ops->sequence_start(adc, seq);
    if (ret == 0) {
      adc->state->seq = seq;
    }
  }
  pbl_mutex_unlock(&adc->state->lock);

  return ret;
}

int pbl_adc_sequence_stop(const struct pbl_adc *adc) {
  int ret = 0;

  pbl_mutex_lock(&adc->state->lock, PBL_FOREVER);
  if (adc->state->seq == nullptr) {
    ret = -EALREADY;
  } else {
    adc->ops->sequence_stop(adc);
    adc->state->seq = nullptr;
  }
  pbl_mutex_unlock(&adc->state->lock);

  return ret;
}

float pbl_adc_get_scale(const struct pbl_adc *adc) {
  return adc->ops->get_scale(adc);
}

float pbl_adc_get_offset(const struct pbl_adc *adc) {
  return adc->ops->get_offset != nullptr ? adc->ops->get_offset(adc) : 0.0f;
}
#endif
