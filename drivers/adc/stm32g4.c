/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <stdint.h>

#include <pbl/devicetree.h>
#include <pbl/drivers/adc/stm32g4.h>
#include <pbl/kernel/delay.h>
#include <pbl/kernel/mmio.h>
#include <pbl/soc/st/trigger.h>
#include <pbl/util/bits.h>
#include <pbl/util/misc.h>

#include <hardware/stm32g4_adc.h>

// Highest ADC clock, HCLK divided by 4 in synchronous mode
#define ADC_MAX_HZ 60000000U

// Regulator start-up
#define REGULATOR_US 20U
// Longest the calibration and the other steps wait for the ADC
#define TIMEOUT_US 10000U

// 12.5 cycles
#define SAMPLE_TIME 2U

#define MAX_SEQUENCE 4U
#define FULL_SCALE   4095U

#ifdef CONFIG_ADC_SEQUENCE
// The injected triggers of the ADC pair, by timer and output
static const struct {
  uint8_t trigger;
  uint8_t jextsel;
} s_triggers[] = {
  {PBL_SOC_ST_TRIGGER(0, PBL_SOC_ST_TRIGGER_TRGO), 0U},
  {PBL_SOC_ST_TRIGGER(1, PBL_SOC_ST_TRIGGER_TRGO), 2U},
  {PBL_SOC_ST_TRIGGER(3, PBL_SOC_ST_TRIGGER_TRGO), 5U},
  {PBL_SOC_ST_TRIGGER(0, PBL_SOC_ST_TRIGGER_TRGO2), 8U},
  {PBL_SOC_ST_TRIGGER(7, PBL_SOC_ST_TRIGGER_TRGO), 9U},
  {PBL_SOC_ST_TRIGGER(7, PBL_SOC_ST_TRIGGER_TRGO2), 10U},
};
#endif

static const struct pbl_adc_stm32g4 *prv_adc(const struct pbl_adc *adc) {
  return PBL_CONTAINER_OF(adc, const struct pbl_adc_stm32g4, adc);
}

static inline uint32_t prv_getreg(const struct pbl_adc_stm32g4 *adc, uint32_t offset) {
  return pbl_readl(adc->base + offset);
}

static inline void prv_putreg(const struct pbl_adc_stm32g4 *adc, uint32_t offset, uint32_t value) {
  pbl_writel(value, adc->base + offset);
}

static int prv_wait(const struct pbl_adc_stm32g4 *adc, uint32_t offset, uint32_t bits, bool set) {
  return PBL_POLL_BUSY_US(((prv_getreg(adc, offset) & bits) == bits) == set, 1U, TIMEOUT_US);
}

static int prv_read(const struct pbl_adc *dev, uint32_t channel, int32_t *microvolt) {
  const struct pbl_adc_stm32g4 *adc = prv_adc(dev);
  uint32_t raw;
  int ret;

  prv_putreg(adc, STM32G4_ADC_SQR1_OFFSET, PBL_FIELD_PREP(ADC_SQR1_SQ1_MASK, channel));
  prv_putreg(adc, STM32G4_ADC_ISR_OFFSET, ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR);
  pbl_modifyl(0U, ADC_CR_ADSTART, adc->base + STM32G4_ADC_CR_OFFSET);

  ret = prv_wait(adc, STM32G4_ADC_ISR_OFFSET, ADC_ISR_EOC, true);
  if (ret != 0) {
    return ret;
  }

  raw = prv_getreg(adc, STM32G4_ADC_DR_OFFSET);
  *microvolt = (int32_t)(((uint64_t)raw * adc->vref_uv) / FULL_SCALE);

  return 0;
}

#ifdef CONFIG_ADC_SEQUENCE
static int prv_jextsel(uint32_t trigger, uint32_t *jextsel) {
  for (size_t i = 0U; i < PBL_ARRAY_SIZE(s_triggers); i++) {
    if (s_triggers[i].trigger == trigger) {
      *jextsel = s_triggers[i].jextsel;
      return 0;
    }
  }

  return -EINVAL;
}

static int prv_sequence_start(const struct pbl_adc *dev, const struct pbl_adc_sequence *seq) {
  const struct pbl_adc_stm32g4 *adc = prv_adc(dev);
  uint32_t jextsel;
  uint32_t jsqr;
  int ret;

  if (seq->num_channels > MAX_SEQUENCE) {
    return -EINVAL;
  }

  ret = prv_jextsel(seq->trigger, &jextsel);
  if (ret != 0) {
    return ret;
  }

  jsqr = PBL_FIELD_PREP(ADC_JSQR_JL_MASK, seq->num_channels - 1U) |
         PBL_FIELD_PREP(ADC_JSQR_JEXTSEL_MASK, jextsel) |
         PBL_FIELD_PREP(ADC_JSQR_JEXTEN_MASK, ADC_JSQR_JEXTEN_RISING);
  for (uint8_t i = 0U; i < seq->num_channels; i++) {
    jsqr |= (uint32_t)seq->channels[i] << ADC_JSQR_JSQ_SHIFT(i);
  }

  adc->state->num_channels = seq->num_channels;

  // Without the queue, the one sequence runs on every trigger
  prv_putreg(adc, STM32G4_ADC_JSQR_OFFSET, jsqr);
  prv_putreg(adc, STM32G4_ADC_ISR_OFFSET, ADC_ISR_JEOS);
  prv_putreg(adc, STM32G4_ADC_IER_OFFSET, ADC_ISR_JEOS);
  pbl_irq_enable(adc->irq);
  pbl_modifyl(0U, ADC_CR_JADSTART, adc->base + STM32G4_ADC_CR_OFFSET);

  return 0;
}

static void prv_sequence_stop(const struct pbl_adc *dev) {
  const struct pbl_adc_stm32g4 *adc = prv_adc(dev);

  pbl_modifyl(0U, ADC_CR_JADSTP, adc->base + STM32G4_ADC_CR_OFFSET);
  (void)prv_wait(adc, STM32G4_ADC_CR_OFFSET, ADC_CR_JADSTART, false);
  prv_putreg(adc, STM32G4_ADC_IER_OFFSET, 0U);
  pbl_irq_disable(adc->irq);
}

static float prv_get_scale(const struct pbl_adc *dev) {
  return (float)prv_adc(dev)->vref_uv / (float)FULL_SCALE;
}

#endif

void pbl_adc_stm32g4_irq_handler(const struct pbl_adc_stm32g4 *adc) {
  prv_putreg(adc, STM32G4_ADC_ISR_OFFSET, ADC_ISR_JEOS);

#ifdef CONFIG_ADC_SEQUENCE
  const struct pbl_adc_sequence *seq = adc->adc.state->seq;
  uint16_t samples[MAX_SEQUENCE];

  if (seq == nullptr) {
    return;
  }

  for (uint8_t i = 0U; i < adc->state->num_channels; i++) {
    samples[i] = (uint16_t)prv_getreg(adc, STM32G4_ADC_JDR_OFFSET(i));
  }

  seq->handler(&adc->adc, samples, seq->user_data);
#endif
}

// Calibrated and enabled for good: regular reads and injected sequences only start conversions
static int prv_init(const struct pbl_adc *dev) {
  const struct pbl_adc_stm32g4 *adc = prv_adc(dev);
  uint64_t rate_mhz;
  int ret;

  ret = pbl_clk_get_rate(&adc->clk, &rate_mhz);
  if (ret != 0) {
    return ret;
  }

  if (rate_mhz / 4000U > ADC_MAX_HZ || adc->vref_uv == 0U) {
    return -EINVAL;
  }

  ret = pbl_pinctrl_select_state(&adc->pinctrl, PBL_PINCTRL_STATE_DEFAULT);
  if (ret != 0) {
    return ret;
  }

  ret = pbl_clk_enable(&adc->clk);
  if (ret != 0) {
    return ret;
  }

  pbl_modifyl(ADC_CCR_CKMODE_MASK, PBL_FIELD_PREP(ADC_CCR_CKMODE_MASK, ADC_CCR_CKMODE_HCLK4),
              adc->block + STM32G4_ADC_CCR_OFFSET);

  pbl_modifyl(ADC_CR_DEEPPWD, ADC_CR_ADVREGEN, adc->base + STM32G4_ADC_CR_OFFSET);
  pbl_busy_wait_us(REGULATOR_US);

  pbl_modifyl(ADC_CR_ADCALDIF, ADC_CR_ADCAL, adc->base + STM32G4_ADC_CR_OFFSET);
  ret = prv_wait(adc, STM32G4_ADC_CR_OFFSET, ADC_CR_ADCAL, false);
  if (ret != 0) {
    return ret;
  }

  prv_putreg(adc, STM32G4_ADC_CFGR_OFFSET, ADC_CFGR_JQDIS | ADC_CFGR_OVRMOD);
  for (uint32_t channel = 0U; channel < PBL_ADC_STM32G4_NUM_CHANNELS; channel++) {
    uint32_t shift = (channel % 10U) * ADC_SMPR_SMP_BITS;

    pbl_modifyl(
        PBL_GENMASK(shift + ADC_SMPR_SMP_BITS - 1U, shift), SAMPLE_TIME << shift,
        adc->base + ((channel < 10U) ? STM32G4_ADC_SMPR1_OFFSET : STM32G4_ADC_SMPR2_OFFSET));
  }

  prv_putreg(adc, STM32G4_ADC_ISR_OFFSET, ADC_ISR_ADRDY);
  pbl_modifyl(0U, ADC_CR_ADEN, adc->base + STM32G4_ADC_CR_OFFSET);

  return prv_wait(adc, STM32G4_ADC_ISR_OFFSET, ADC_ISR_ADRDY, true);
}

const struct pbl_adc_ops pbl_adc_stm32g4_ops = {
  .init = prv_init,
  .read = prv_read,
#ifdef CONFIG_ADC_SEQUENCE
  .sequence_start = prv_sequence_start,
  .sequence_stop = prv_sequence_stop,
  .get_scale = prv_get_scale,
#endif
};

#include PBL_DT_INSTANCES(st_stm32g4_adc)
