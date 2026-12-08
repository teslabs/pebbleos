/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include <pbl/devicetree.h>
#include <pbl/drivers/inverter/pac55xx.h>
#include <pbl/kernel/delay.h>
#include <pbl/kernel/section.h>
#include <pbl/logging/logging.h>
#include <pbl/util/bits.h>
#include <pbl/util/math.h>
#include <pbl/util/misc.h>
#include <pbl/util/size.h>
#include <pbl/util/units.h>

PBL_LOG_MODULE_DEFINE(driver_inverter_pac55xx, CONFIG_DRIVER_INVERTER_LOG_LEVEL);

#define AFE_SYSSTAT   0x00U
#define AFE_DEVID     0x08U
#define AFE_PWRSTAT   0x11U
#define AFE_CFGAIO(n) (0x20U + (n))
#define AFE_SIGSET    0x2aU
#define AFE_LPDAC0    0x2cU
#define AFE_LPDAC1    0x2dU
#define AFE_ADCSCAN   0x2eU
#define AFE_PROTINTEN 0x30U
#define AFE_PROTINT   0x31U
#define AFE_ENSIG     0x38U
#define AFE_CFGDRV1   0x61U
#define AFE_ENDRV     0x66U
#define AFE_ENBBM     0x67U

#define AFE_SYSSTAT_NINTM PBL_BIT(0)

#define AFE_CFGAIO_MODE_MASK PBL_GENMASK(7, 6)
#define AFE_CFGAIO_MODE_DIFF 1U
#define AFE_CFGAIO_GAIN_MASK PBL_GENMASK(5, 3)
#define AFE_CFGAIO_LPOPT_2US 2U
#define AFE_CFGAIO_LP_PR1    PBL_BIT(5)
#define AFE_CFGAIO_OFFSET_EN PBL_BIT(3)

#define AFE_SIGSET_LPROTHYS PBL_BIT(2)

// The 10-bit LPDAC, over VREF
#define AFE_LPDAC_MAX      0x3ffU
#define AFE_LPDAC_HI_SHIFT 2U
#define AFE_LPDAC_LO_MASK  PBL_GENMASK(1, 0)

#define AFE_PROT_LP_ALL PBL_GENMASK(2, 0)
#define AFE_PROT_ALL    (PBL_GENMASK(2, 0) | PBL_GENMASK(6, 4))

#define AFE_CFGDRV1_PR1 (PBL_BIT(7) | PBL_BIT(5))

// The amplifiers held at each sample, the multiplexer driven by the EMUX, the ADC buffer on
#define AFE_ADCSCAN_SH_ALL PBL_GENMASK(2, 0)
#define AFE_ADCSCAN_ADCBUF PBL_BIT(3)
#define AFE_ADCSCAN_SCAN   PBL_BIT(4)

#define AFE_ENSIG_EN PBL_BIT(0)
#define AFE_ENDRV_EN PBL_BIT(0)
#define AFE_ENBBM_EN PBL_BIT(0)

// Channels of the differential amplifiers, AIO10 to AIO54, on the ADC
#define ADC_CHANNEL_AMP0 8U
#define NUM_AMPS         3U

// Sequences averaged for the offsets, with the gate drivers off
#define UV_PER_V 1000000.0f
#define UA_PER_A 1000000.0f

// ADC counts per LPDAC step
#define ADC_PER_LPDAC 4U

// No switching this close to the sampling, for the amplifiers to settle
#define SAMPLE_GUARD_NS 2000U

#define OFFSET_SAMPLES    256U
#define OFFSET_TIMEOUT_MS 100U

static const uint8_t s_gains[] = {0U, 1U, 2U, 4U, 8U, 16U, 32U, 48U};

static const struct pbl_inverter_pac55xx *prv_afe(const struct pbl_inverter *inv) {
  return PBL_CONTAINER_OF(inv, const struct pbl_inverter_pac55xx, inv);
}

static const struct pbl_mfd_pac55xx_afe *prv_core(const struct pbl_inverter_pac55xx *afe) {
  return pbl_mfd_pac55xx_afe_from_cell(&afe->inv.dev);
}

static int prv_write(const struct pbl_inverter_pac55xx *afe, uint8_t reg, uint8_t value) {
  return pbl_mfd_pac55xx_afe_write(prv_core(afe), reg, value);
}

static int prv_read(const struct pbl_inverter_pac55xx *afe, uint8_t reg, uint8_t *value) {
  return pbl_mfd_pac55xx_afe_read(prv_core(afe), reg, value);
}

static inline float prv_current(const struct pbl_inverter_pac55xx_state *st, const uint16_t *raw,
                                uint8_t n) {
  return (float)((int32_t)st->offsets[n] - (int32_t)raw[n]) * st->amps_per_count[n];
}

PBL_SECTION_HOT static void prv_samples(const struct pbl_adc *adc, const uint16_t *raw,
                                        void *user_data) {
  const struct pbl_inverter_pac55xx *afe = user_data;
  struct pbl_inverter_pac55xx_state *st = afe->state;
  struct pbl_inverter_sample sample;
  float *i = sample.currents;
  uint8_t h = st->highest;

  (void)adc;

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

  i[0] = prv_current(st, raw, 0U);
  i[1] = prv_current(st, raw, 1U);
  i[2] = prv_current(st, raw, 2U);

  // The phase whose low side was on the shortest, from the other two
  i[h] = -(i[h == 0U ? 1U : 0U] + i[h == 2U ? 1U : 2U]);

  sample.vbus =
      st->seq.num_channels > 3U ? ((float)raw[3] + st->vbus_offset) * st->volts_per_count : NAN;
  sample.faults = st->fault ? PBL_INVERTER_FAULT_OVERCURRENT : 0U;

  pbl_inverter_period(&afe->inv, &sample);
}

PBL_SECTION_HOT static void prv_set_duties(const struct pbl_inverter *inv, const float duties[3]) {
  const struct pbl_inverter_pac55xx *afe = prv_afe(inv);
  const float max = afe->state->duty_max;
  uint8_t highest = 0U;
  float d[3];

  for (uint8_t n = 1U; n < 3U; n++) {
    if (duties[n] > duties[highest]) {
      highest = n;
    }
  }

  d[0] = PBL_MIN(duties[0], max);
  d[1] = PBL_MIN(duties[1], max);
  d[2] = PBL_MIN(duties[2], max);
  if (duties[highest] > 0.5f * (1.0f + max)) {
    d[highest] = 1.0f;
  }

  pbl_mcpwm_set_duties(afe->phase[0].ctrl, afe->state->phases, d, 3U);
  afe->state->highest = highest;
}

// The gate drivers are off already: keep the outputs off too, and the line, low until restarted
PBL_SECTION_HOT static void prv_fault(void *arg) {
  const struct pbl_inverter_pac55xx *afe = arg;

  (void)pbl_intc_disable(&afe->irq);
  pbl_mcpwm_set_outputs(afe->phase[0].ctrl, false);
  afe->state->fault = true;
}

// The comparators trip above their amplifier's offset by the limit, on the LPDAC they share
static int prv_arm(const struct pbl_inverter_pac55xx *afe) {
  struct pbl_inverter_pac55xx_state *st = afe->state;
  uint32_t code = AFE_LPDAC_MAX;
  int ret;

  for (uint8_t n = 0U; n < 3U; n++) {
    float counts = (float)afe->current_limit / UA_PER_A / st->amps_per_count[n];
    float threshold = ((float)st->offsets[n] + counts) / (float)ADC_PER_LPDAC;

    code = PBL_MIN(code, (uint32_t)PBL_MIN(threshold, (float)AFE_LPDAC_MAX));
  }

  if (code == AFE_LPDAC_MAX) {
    PBL_LOG_WRN("Current limit past the range of the amplifiers");
  }

  ret = prv_write(afe, AFE_LPDAC0, (uint8_t)(code >> AFE_LPDAC_HI_SHIFT));
  if (ret != 0) {
    return ret;
  }

  ret = prv_write(afe, AFE_LPDAC1, (uint8_t)(code & AFE_LPDAC_LO_MASK));
  if (ret != 0) {
    return ret;
  }

  ret = prv_write(afe, AFE_PROTINT, AFE_PROT_ALL);
  if (ret != 0) {
    return ret;
  }

  return pbl_intc_enable(&afe->irq);
}

static void prv_stop(const struct pbl_inverter *inv) {
  const struct pbl_inverter_pac55xx *afe = prv_afe(inv);

  if (afe->current_limit != 0U) {
    (void)pbl_intc_disable(&afe->irq);
  }
  (void)prv_write(afe, AFE_ENDRV, 0U);
  (void)pbl_mcpwm_stop(afe->phase[0].ctrl);
  (void)pbl_adc_sequence_stop(afe->sense[0].channel.adc);
}

static int prv_start(const struct pbl_inverter *inv) {
  static const float half[3] = {0.5f, 0.5f, 0.5f};
  const struct pbl_inverter_pac55xx *afe = prv_afe(inv);
  struct pbl_inverter_pac55xx_state *st = afe->state;
  const struct pbl_mcpwm *pwm = afe->phase[0].ctrl;
  uint8_t status;
  int ret;

  for (uint8_t n = 0U; n < 3U; n++) {
    st->offsets[n] = 0U;
  }
  st->samples = 0U;
  st->fault = false;
  prv_set_duties(inv, half);

  ret = pbl_adc_sequence_start(afe->sense[0].channel.adc, &st->seq);
  if (ret != 0) {
    return ret;
  }

  ret = pbl_mcpwm_start(pwm);
  if (ret != 0) {
    (void)pbl_adc_sequence_stop(afe->sense[0].channel.adc);
    return ret;
  }

  ret = PBL_POLL_SLEEP_MS(st->samples >= OFFSET_SAMPLES, 1U, OFFSET_TIMEOUT_MS);
  if (ret != 0) {
    PBL_LOG_ERR("No samples from the ADC");
    prv_stop(inv);
    return ret;
  }

  PBL_LOG_DBG("Offsets %lu %lu %lu", st->offsets[0], st->offsets[1], st->offsets[2]);

  ret = prv_read(afe, AFE_PWRSTAT, &status);
  if (ret == 0 && status != 0U) {
    PBL_LOG_WRN("Power manager faults %#x", status);
  }

  if (afe->current_limit != 0U) {
    ret = prv_arm(afe);
    if (ret != 0) {
      prv_stop(inv);
      return ret;
    }
  }

  pbl_mcpwm_set_outputs(pwm, true);

  ret = prv_write(afe, AFE_ENDRV, AFE_ENDRV_EN);
  if (ret != 0) {
    prv_stop(inv);
    return ret;
  }

  return 0;
}

const struct pbl_inverter_ops pbl_inverter_pac55xx_ops = {
  .start = prv_start,
  .stop = prv_stop,
  .set_duties = prv_set_duties,
};

static int prv_gain_code(const struct pbl_inverter_pac55xx_sense *sense, uint8_t *code) {
  for (uint8_t c = 1U; c < PBL_ARRAY_SIZE(s_gains); c++) {
    if ((uint32_t)s_gains[c] * sense->div == sense->mult) {
      *code = c;
      return 0;
    }
  }

  return -EINVAL;
}

// Back to the reset state, the gate drivers off, then the amplifiers on, with their
// comparators on the gate drivers and the protection interrupt given a current limit
static int prv_configure_afe(const struct pbl_inverter_pac55xx *afe) {
  bool protect = afe->current_limit != 0U;
  static const uint8_t reset[][2] = {
    {AFE_PWRSTAT, 0xffU}, {AFE_ENDRV, 0U},  {AFE_PROTINTEN, 0U},
    {AFE_SYSSTAT, 0U},    {AFE_SIGSET, 0U}, {AFE_ADCSCAN, 0U},
    {AFE_CFGDRV1, 0U},    {AFE_ENSIG, 0U},  {AFE_ENBBM, AFE_ENBBM_EN},
  };
  int ret;

  for (uint8_t n = 0U; n < PBL_ARRAY_SIZE(reset); n++) {
    ret = prv_write(afe, reset[n][0], reset[n][1]);
    if (ret != 0) {
      return ret;
    }
  }

  for (uint8_t n = 0U; n < 3U; n++) {
    const struct pbl_inverter_pac55xx_sense *sense = &afe->sense[n];
    uint32_t amp = sense->channel.id - ADC_CHANNEL_AMP0;
    uint8_t gain;

    ret = prv_gain_code(sense, &gain);
    if (ret != 0 || amp >= NUM_AMPS) {
      PBL_LOG_ERR("Sense %u: no amplifier of that channel or gain", n);
      return -EINVAL;
    }

    ret = prv_write(afe, AFE_CFGAIO(2U * amp),
                    PBL_FIELD_PREP(AFE_CFGAIO_MODE_MASK, AFE_CFGAIO_MODE_DIFF) |
                        PBL_FIELD_PREP(AFE_CFGAIO_GAIN_MASK, gain) |
                        (protect ? AFE_CFGAIO_LPOPT_2US : 0U));
    if (ret != 0) {
      return ret;
    }

    ret = prv_write(afe, AFE_CFGAIO(2U * amp + 1U),
                    AFE_CFGAIO_OFFSET_EN | (protect ? AFE_CFGAIO_LP_PR1 : 0U));
    if (ret != 0) {
      return ret;
    }
  }

  if (protect) {
    const uint8_t prot[][2] = {
      {AFE_SIGSET, AFE_SIGSET_LPROTHYS},
      {AFE_CFGDRV1, AFE_CFGDRV1_PR1},
      {AFE_PROTINTEN, AFE_PROT_LP_ALL},
      {AFE_SYSSTAT, AFE_SYSSTAT_NINTM},
    };

    for (uint8_t n = 0U; n < PBL_ARRAY_SIZE(prot); n++) {
      ret = prv_write(afe, prot[n][0], prot[n][1]);
      if (ret != 0) {
        return ret;
      }
    }
  }

  ret = prv_write(afe, AFE_PROTINT, 0xffU);
  if (ret != 0) {
    return ret;
  }

  ret = prv_write(afe, AFE_ENSIG, AFE_ENSIG_EN);
  if (ret != 0) {
    return ret;
  }

  return prv_write(afe, AFE_ADCSCAN, AFE_ADCSCAN_SCAN | AFE_ADCSCAN_ADCBUF | AFE_ADCSCAN_SH_ALL);
}

int pbl_inverter_pac55xx_init(const struct pbl_device *dev) {
  const struct pbl_inverter_pac55xx *afe =
      PBL_CONTAINER_OF(dev, const struct pbl_inverter_pac55xx, inv.dev);
  struct pbl_inverter_pac55xx_state *st = afe->state;
  const struct pbl_mcpwm *pwm = afe->phase[0].ctrl;
  const struct pbl_adc *adc = afe->sense[0].channel.adc;
  uint32_t channels = 0U;
  float uv_per_count;
  uint8_t devid;
  int ret;

  for (uint8_t n = 0U; n < 3U; n++) {
    if (afe->phase[n].ctrl != pwm || afe->sense[n].channel.adc != adc) {
      PBL_LOG_ERR("Phases or senses on several devices");
      return -EINVAL;
    }
    channels |= PBL_BIT(afe->phase[n].channel);
    st->phases[n] = afe->phase[n].channel;
  }

  if (afe->vbus.adc != nullptr && (afe->vbus.adc != adc || afe->vbus_out == 0U)) {
    PBL_LOG_ERR("Supply sense on another ADC, or without a divider");
    return -EINVAL;
  }

  ret = prv_read(afe, AFE_DEVID, &devid);
  if (ret != 0) {
    return ret;
  }
  PBL_LOG_DBG("Device ID %#x", devid);

  ret = prv_configure_afe(afe);
  if (ret != 0) {
    return ret;
  }

  if (afe->current_limit != 0U) {
    ret = pbl_intc_request(&afe->irq, prv_fault, (void *)afe);
    if (ret != 0) {
      return ret;
    }
  }

  ret = pbl_mcpwm_configure(pwm, afe->phase[0].period, channels);
  if (ret != 0) {
    return ret;
  }
  pbl_inverter_set_frequency(&afe->inv, pbl_mcpwm_get_frequency(pwm));
  st->duty_max = 1.0f - 2.0f * (float)SAMPLE_GUARD_NS * (float)pbl_mcpwm_get_frequency(pwm) /
                            (float)PBL_NSEC_PER_SEC;

  ret = pbl_mcpwm_get_trigger(pwm, &st->seq.trigger);
  if (ret != 0) {
    return ret;
  }

  uv_per_count = pbl_adc_get_scale(adc);
  for (uint8_t n = 0U; n < 3U; n++) {
    const struct pbl_inverter_pac55xx_sense *sense = &afe->sense[n];

    st->channels[n] = (uint8_t)sense->channel.id;
    st->amps_per_count[n] =
        uv_per_count * (float)sense->div / ((float)sense->shunt * (float)sense->mult);
  }

  st->seq.num_channels = 3U;
  if (afe->vbus.adc != nullptr) {
    st->channels[3] = (uint8_t)afe->vbus.id;
    st->vbus_offset = pbl_adc_get_offset(adc);
    st->volts_per_count = uv_per_count * (float)afe->vbus_full / ((float)afe->vbus_out * UV_PER_V);
    st->seq.num_channels = 4U;
  }

  st->seq.channels = st->channels;
  st->seq.handler = prv_samples;
  st->seq.user_data = (void *)afe;

  return 0;
}

#include PBL_DT_INSTANCES(qorvo_pac55723_afe_inverter)
