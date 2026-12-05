/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <math.h>
#include <stdint.h>

#include <pbl/devicetree.h>
#include <pbl/drivers/inverter/l6230.h>
#include <pbl/kernel/delay.h>
#include <pbl/logging/logging.h>
#include <pbl/util/bits.h>
#include <pbl/util/misc.h>
#include <pbl/util/units.h>

PBL_LOG_MODULE_DEFINE(driver_inverter_l6230, CONFIG_DRIVER_INVERTER_LOG_LEVEL);

// Sequences averaged for the offsets, with the bridge disabled
#define OFFSET_SAMPLES    256U
#define OFFSET_TIMEOUT_MS 100U

static const struct pbl_inverter_l6230 *prv_bridge(const struct pbl_inverter *inv) {
  return PBL_CONTAINER_OF(inv, const struct pbl_inverter_l6230, inv);
}

static void prv_set_enabled(const struct pbl_inverter_l6230 *bridge, bool enabled) {
  for (uint8_t i = 0U; i < 3U; i++) {
    (void)pbl_gpio_set(&bridge->en[i], enabled);
  }
}

static void prv_samples(const struct pbl_adc *adc, const uint16_t *raw, void *user_data) {
  const struct pbl_inverter_l6230 *bridge = user_data;
  struct pbl_inverter_l6230_state *st = bridge->state;
  struct pbl_inverter_sample sample = {.vbus = NAN};
  float *i = sample.currents;

  // The offsets averaged where they are complete, before any current is taken from them
  if (st->samples < OFFSET_SAMPLES) {
    for (uint8_t n = 0U; n < 3U; n++) {
      st->offsets[n] += raw[n];
    }
    if (++st->samples == OFFSET_SAMPLES) {
      for (uint8_t n = 0U; n < 3U; n++) {
        st->offsets[n] /= OFFSET_SAMPLES;
      }
    }
    return;
  }

  for (uint8_t n = 0U; n < 3U; n++) {
    i[n] = ((float)st->offsets[n] - (float)raw[n]) * st->amps_per_count[n];
  }

  // The phase whose low side was on the shortest, from the other two
  i[st->highest] = 0.0f;
  i[st->highest] = -(i[0] + i[1] + i[2]);

  pbl_inverter_period(&bridge->inv, &sample);
}

static void prv_set_duties(const struct pbl_inverter *inv, const float duties[3]) {
  const struct pbl_inverter_l6230 *bridge = prv_bridge(inv);
  uint8_t highest = 0U;

  for (uint8_t n = 0U; n < 3U; n++) {
    pbl_mcpwm_set_duty(bridge->in[n].ctrl, bridge->in[n].channel, duties[n]);
    if (duties[n] > duties[highest]) {
      highest = n;
    }
  }

  bridge->state->highest = highest;
}

static void prv_stop(const struct pbl_inverter *inv) {
  const struct pbl_inverter_l6230 *bridge = prv_bridge(inv);

  prv_set_enabled(bridge, false);
  (void)pbl_mcpwm_stop(bridge->in[0].ctrl);
  (void)pbl_adc_sequence_stop(bridge->sense[0].channel.adc);
}

static int prv_start(const struct pbl_inverter *inv) {
  static const float half[3] = {0.5f, 0.5f, 0.5f};
  const struct pbl_inverter_l6230 *bridge = prv_bridge(inv);
  struct pbl_inverter_l6230_state *st = bridge->state;
  const struct pbl_mcpwm *pwm = bridge->in[0].ctrl;
  int ret;

  for (uint8_t n = 0U; n < 3U; n++) {
    st->offsets[n] = 0U;
  }
  st->samples = 0U;
  prv_set_duties(inv, half);

  ret = pbl_adc_sequence_start(bridge->sense[0].channel.adc, &st->seq);
  if (ret != 0) {
    return ret;
  }

  ret = pbl_mcpwm_start(pwm);
  if (ret != 0) {
    (void)pbl_adc_sequence_stop(bridge->sense[0].channel.adc);
    return ret;
  }

  ret = PBL_POLL_SLEEP_MS(st->samples >= OFFSET_SAMPLES, 1U, OFFSET_TIMEOUT_MS);
  if (ret != 0) {
    PBL_LOG_ERR("No samples from the ADC");
    prv_stop(inv);
    return ret;
  }

  PBL_LOG_DBG("Offsets %lu %lu %lu", st->offsets[0], st->offsets[1], st->offsets[2]);

  pbl_mcpwm_set_outputs(pwm, true);
  prv_set_enabled(bridge, true);

  return 0;
}

const struct pbl_inverter_ops pbl_inverter_l6230_ops = {
  .start = prv_start,
  .stop = prv_stop,
  .set_duties = prv_set_duties,
};

int pbl_inverter_l6230_init(const struct pbl_device *dev) {
  const struct pbl_inverter_l6230 *bridge =
      PBL_CONTAINER_OF(dev, const struct pbl_inverter_l6230, inv.dev);
  struct pbl_inverter_l6230_state *st = bridge->state;
  const struct pbl_mcpwm *pwm = bridge->in[0].ctrl;
  const struct pbl_adc *adc = bridge->sense[0].channel.adc;
  uint32_t channels = 0U;
  float uv_per_count;
  int ret;

  for (uint8_t n = 0U; n < 3U; n++) {
    if (bridge->in[n].ctrl != pwm || bridge->sense[n].channel.adc != adc) {
      PBL_LOG_ERR("Inputs or senses on several devices");
      return -EINVAL;
    }

    ret = pbl_gpio_configure(&bridge->en[n], PBL_GPIO_OUTPUT_INACTIVE);
    if (ret != 0) {
      return ret;
    }

    channels |= PBL_BIT(bridge->in[n].channel);
  }

  ret = pbl_mcpwm_configure(pwm, bridge->in[0].period, channels);
  if (ret != 0) {
    return ret;
  }
  pbl_inverter_set_frequency(&bridge->inv, pbl_mcpwm_get_frequency(pwm));

  ret = pbl_mcpwm_get_trigger(pwm, &st->seq.trigger);
  if (ret != 0) {
    return ret;
  }

  uv_per_count = pbl_adc_get_scale(adc);
  for (uint8_t n = 0U; n < 3U; n++) {
    st->channels[n] = (uint8_t)bridge->sense[n].channel.id;
    st->amps_per_count[n] = uv_per_count * bridge->sense[n].amps_per_uv;
  }

  st->seq.channels = st->channels;
  st->seq.num_channels = 3U;
  st->seq.handler = prv_samples;
  st->seq.user_data = (void *)bridge;

  return 0;
}

#include PBL_DT_INSTANCES(st_l6230)
#include PBL_DT_INSTANCES(st_stspin830)
