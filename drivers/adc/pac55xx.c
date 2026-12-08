/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <math.h>
#include <stdint.h>

#include <pbl/devicetree.h>
#include <pbl/drivers/adc/pac55xx.h>
#include <pbl/kernel/delay.h>
#include <pbl/kernel/mmio.h>
#include <pbl/kernel/section.h>
#include <pbl/soc/pac/trigger.h>
#include <pbl/util/bits.h>
#include <pbl/util/byteorder.h>
#include <pbl/util/math.h>
#include <pbl/util/misc.h>
#include <pbl/util/units.h>

#define ADC_EMUXCTL_OFFSET    0x000U
#define ADC_EMUXDATA_OFFSET   0x004U
#define ADC_ADCCTL_OFFSET     0x008U
#define ADC_ADCRES_OFFSET     0x00cU
#define ADC_ADCINT_OFFSET     0x010U
#define ADC_TRIGENT_OFFSET(n) (0x040U + 4U * ((n) / 4U))
#define ADC_SEQCFG_OFFSET(n)  (0x080U + 4U * (n))
#define ADC_DTSERES_OFFSET(n) (0x100U + 4U * (n))

#define ADC_EMUXCTL_DIV_MASK PBL_GENMASK(3, 0)
#define ADC_EMUXCTL_BUSY     PBL_BIT(4)
#define ADC_EMUXCTL_DTSE     PBL_BIT(5)

#define ADC_ADCCTL_DIV_MASK     PBL_GENMASK(3, 0)
#define ADC_ADCCTL_CHANNEL_MASK PBL_GENMASK(6, 4)
#define ADC_ADCCTL_MODE_MASK    PBL_GENMASK(9, 8)
#define ADC_ADCCTL_MODE_DTSE    1U
#define ADC_ADCCTL_START        PBL_BIT(11)
#define ADC_ADCCTL_ENABLE       PBL_BIT(12)

#define ADC_ADCRES_MASK PBL_GENMASK(11, 0)

#define ADC_ADCINT_INTF_MASK PBL_GENMASK(23, 0)
#define ADC_ADCINT_INTFMAN   PBL_BIT(24)
#define ADC_ADCINT_IRQ0IF    PBL_BIT(28)

#define ADC_TRIGENT_SHIFT(n)  (8U * ((n) % 4U))
#define ADC_TRIGENT_IDX_MASK  PBL_GENMASK(4, 0)
#define ADC_TRIGENT_EDGE_MASK PBL_GENMASK(6, 5)
#define ADC_TRIGENT_ENT_MASK  PBL_GENMASK(7, 0)

#define ADC_SEQCFG_EMUXC_MASK   PBL_GENMASK(1, 0)
#define ADC_SEQCFG_EMUXC_BEFORE 1U
#define ADC_SEQCFG_CHANNEL_MASK PBL_GENMASK(4, 2)
#define ADC_SEQCFG_SEQDONE      PBL_BIT(7)
#define ADC_SEQCFG_EMUXD_MASK   PBL_GENMASK(15, 8)
#define ADC_SEQCFG_IRQEN        PBL_BIT(18)

#define DTSE_ENTRIES 24U

// EMUX commands to the multiplexer of the analog front end
#define EMUX_SELECT    0x40U
#define EMUX_HOLD_AMPS 0x10U

#define CHANNELS_DIRECT 8U
#define MUX_AMPS        3U
#define MUX_NONE        UINT8_MAX

#define ADC_CLK_MAX_HZ  40000000U
#define EMUX_CLK_MAX_HZ 25000000U
#define DIV_MAX         16U

#define VREF_UV    2500000U
#define FULL_SCALE 4096U

// Factory trims, Q16, outside these limits are not plausible
#define TRIM_ONE        65536
#define UV_PER_V        1000000U
#define TRIM_GAIN_MIN   (1310.4f * TRIM_ONE)
#define TRIM_GAIN_MAX   (1965.6f * TRIM_ONE)
#define TRIM_OFFSET_MAX (100 * TRIM_ONE)

// The front end's multiplexer settling, after a selection in manual mode
#define MUX_SETTLE_US 2U

#define CONVERSION_TIMEOUT_US 100U

#define ADC_POWER_UP_US 20U

static const struct pbl_adc_pac55xx *prv_adc(const struct pbl_adc *adc) {
  return PBL_CONTAINER_OF(adc, const struct pbl_adc_pac55xx, adc);
}

static inline uint32_t prv_getreg(const struct pbl_adc_pac55xx *adc, uint32_t offset) {
  return pbl_readl(adc->base + offset);
}

static inline void prv_putreg(const struct pbl_adc_pac55xx *adc, uint32_t offset, uint32_t value) {
  pbl_writel(value, adc->base + offset);
}

static uint8_t prv_mux(uint8_t channel) {
  return channel >= CHANNELS_DIRECT ? (uint8_t)(channel - CHANNELS_DIRECT) : MUX_NONE;
}

// The ADC within its maximum, the EMUX at most half as fast, as the sequencer needs
static int prv_dividers(const struct pbl_adc_pac55xx *adc, uint32_t *adcdiv, uint32_t *emuxdiv) {
  uint64_t sclk_mhz;
  uint32_t sclk;
  uint32_t div;
  int ret;

  ret = pbl_clk_get_rate(&adc->clk, &sclk_mhz);
  if (ret != 0) {
    return ret;
  }
  sclk = (uint32_t)(sclk_mhz / PBL_MILLIHZ_PER_HZ);

  div = PBL_DIV_ROUND_UP(sclk, ADC_CLK_MAX_HZ);
  div = PBL_MAX(div, PBL_DIV_ROUND_UP(sclk, 2U * EMUX_CLK_MAX_HZ));
  if (2U * div > DIV_MAX) {
    return -EINVAL;
  }

  *adcdiv = PBL_FIELD_PREP(ADC_ADCCTL_DIV_MASK, div - 1U);
  *emuxdiv = PBL_FIELD_PREP(ADC_EMUXCTL_DIV_MASK, 2U * div - 1U);

  return 0;
}

static int prv_select(const struct pbl_adc_pac55xx *adc, uint8_t mux, uint32_t emuxdiv) {
  int ret;

  prv_putreg(adc, ADC_EMUXCTL_OFFSET, emuxdiv);
  prv_putreg(adc, ADC_EMUXDATA_OFFSET, EMUX_SELECT | mux);

  ret = PBL_POLL_BUSY_US((prv_getreg(adc, ADC_EMUXCTL_OFFSET) & ADC_EMUXCTL_BUSY) == 0U, 0U,
                         CONVERSION_TIMEOUT_US);
  if (ret != 0) {
    return ret;
  }

  pbl_busy_wait_us(MUX_SETTLE_US);

  return 0;
}

static int prv_read(const struct pbl_adc *dev, uint32_t channel, int32_t *microvolt) {
  const struct pbl_adc_pac55xx *adc = prv_adc(dev);
  uint8_t mux = prv_mux((uint8_t)channel);
  uint32_t adcdiv;
  uint32_t emuxdiv;
  uint32_t res;
  int ret;

  if (dev->state->seq != nullptr) {
    return -EBUSY;
  }

  ret = prv_dividers(adc, &adcdiv, &emuxdiv);
  if (ret != 0) {
    return ret;
  }

  if (mux != MUX_NONE) {
    ret = prv_select(adc, mux, emuxdiv);
    if (ret != 0) {
      return ret;
    }
    channel = 0U;
  }

  prv_putreg(adc, ADC_ADCINT_OFFSET, ADC_ADCINT_INTFMAN);
  prv_putreg(adc, ADC_ADCCTL_OFFSET,
             adcdiv | ADC_ADCCTL_ENABLE | PBL_FIELD_PREP(ADC_ADCCTL_CHANNEL_MASK, channel));
  prv_putreg(adc, ADC_ADCCTL_OFFSET,
             adcdiv | ADC_ADCCTL_ENABLE | PBL_FIELD_PREP(ADC_ADCCTL_CHANNEL_MASK, channel) |
                 ADC_ADCCTL_START);

  ret = PBL_POLL_BUSY_US((prv_getreg(adc, ADC_ADCINT_OFFSET) & ADC_ADCINT_INTFMAN) != 0U, 0U,
                         CONVERSION_TIMEOUT_US);
  res = prv_getreg(adc, ADC_ADCRES_OFFSET) & ADC_ADCRES_MASK;
  if (ret != 0) {
    return ret;
  }

  *microvolt = (int32_t)lroundf(((float)res + adc->state->offset) * adc->state->uv_per_count);

  return 0;
}

#ifdef CONFIG_ADC_SEQUENCE
static float prv_get_scale(const struct pbl_adc *dev) {
  return prv_adc(dev)->state->uv_per_count;
}

static float prv_get_offset(const struct pbl_adc *dev) {
  return prv_adc(dev)->state->offset;
}

struct prv_builder {
  uint32_t entries[DTSE_ENTRIES];
  uint8_t num;
  // Selection of the multiplexer, the entry that changed it and the one that held the amplifiers
  uint8_t mux;
  int8_t changed;
  int8_t held;
};

static int prv_emit(struct prv_builder *b, uint8_t channel, uint8_t mux, bool hold) {
  uint32_t entry = PBL_FIELD_PREP(ADC_SEQCFG_CHANNEL_MASK, channel);

  if (b->num == DTSE_ENTRIES) {
    return -EINVAL;
  }

  if (mux != MUX_NONE) {
    entry |=
        PBL_FIELD_PREP(ADC_SEQCFG_EMUXC_MASK, ADC_SEQCFG_EMUXC_BEFORE) |
        PBL_FIELD_PREP(ADC_SEQCFG_EMUXD_MASK, EMUX_SELECT | mux | (hold ? EMUX_HOLD_AMPS : 0U));
    // The selection takes effect at the end of the conversion
    if (mux != b->mux) {
      b->mux = mux;
      b->changed = (int8_t)b->num;
    }
    if (hold && b->held < 0) {
      b->held = (int8_t)b->num;
    }
  }

  b->entries[b->num++] = entry;

  return 0;
}

// The amplifiers are held while one is still to convert, the multiplexer left at the first
// selection of the sequence, settled by the next trigger
static int prv_build(struct pbl_adc_pac55xx_state *st, const struct pbl_adc_sequence *seq,
                     struct prv_builder *b) {
  const uint8_t *ch = seq->channels;
  const uint8_t n = seq->num_channels;
  uint8_t first = MUX_NONE;
  int ret;

  for (uint8_t i = 0U; i < n && first == MUX_NONE; i++) {
    first = prv_mux(ch[i]);
  }

  b->num = 0U;
  b->mux = first;
  b->changed = -2;
  b->held = -1;

  for (uint8_t i = 0U; i < n; i++) {
    uint8_t mux = prv_mux(ch[i]);
    uint8_t next = first;
    bool hold = false;

    for (uint8_t j = (uint8_t)(i + 1U); j < n; j++) {
      uint8_t m = prv_mux(ch[j]);

      if (m != MUX_NONE && next == first) {
        next = m;
      }
      hold = hold || m < MUX_AMPS;
    }
    if (i == n - 1U) {
      next = first;
    }

    if (mux != MUX_NONE) {
      bool amp = mux < MUX_AMPS;

      // A conversion to settle each selection, and the amplifiers held before they are sampled
      while (b->mux != mux || (int)b->num - b->changed < 2 ||
             (amp && (b->held < 0 || b->held == (int8_t)b->num))) {
        ret = prv_emit(b, 0U, mux, amp || hold);
        if (ret != 0) {
          return ret;
        }
      }
    }

    st->entries[i] = b->num;
    ret = prv_emit(b, mux != MUX_NONE ? 0U : ch[i], first != MUX_NONE ? next : MUX_NONE, hold);
    if (ret != 0) {
      return ret;
    }
  }

  b->entries[b->num - 1U] |= ADC_SEQCFG_SEQDONE | ADC_SEQCFG_IRQEN;

  return 0;
}

static int prv_sequence_start(const struct pbl_adc *dev, const struct pbl_adc_sequence *seq) {
  const struct pbl_adc_pac55xx *adc = prv_adc(dev);
  struct pbl_adc_pac55xx_state *st = adc->state;
  uint32_t index = PBL_FIELD_GET(PBL_SOC_PAC_TRIGGER_INDEX_MASK, seq->trigger);
  uint32_t edge = PBL_FIELD_GET(PBL_SOC_PAC_TRIGGER_EDGE_MASK, seq->trigger);
  struct prv_builder b;
  uint32_t adcdiv;
  uint32_t emuxdiv;
  int ret;

  if (seq->num_channels > PBL_ADC_PAC55XX_SEQUENCE_MAX || edge == 0U) {
    return -EINVAL;
  }

  ret = prv_dividers(adc, &adcdiv, &emuxdiv);
  if (ret != 0) {
    return ret;
  }

  ret = prv_build(st, seq, &b);
  if (ret != 0) {
    return ret;
  }

  // The first selection, for the first trigger
  if (b.mux != MUX_NONE) {
    ret = prv_select(adc, b.mux, emuxdiv);
    if (ret != 0) {
      return ret;
    }
  }

  for (uint8_t i = 0U; i < b.num; i++) {
    prv_putreg(adc, ADC_SEQCFG_OFFSET(i), b.entries[i]);
  }

  st->seq = seq;

  pbl_modifyl(
      ADC_TRIGENT_ENT_MASK << ADC_TRIGENT_SHIFT(index),
      (PBL_FIELD_PREP(ADC_TRIGENT_IDX_MASK, 0U) | PBL_FIELD_PREP(ADC_TRIGENT_EDGE_MASK, edge))
          << ADC_TRIGENT_SHIFT(index),
      adc->base + ADC_TRIGENT_OFFSET(index));

  prv_putreg(adc, ADC_ADCINT_OFFSET, ADC_ADCINT_IRQ0IF | ADC_ADCINT_INTF_MASK);
  pbl_irq_clear_pending(adc->irq);
  pbl_irq_enable(adc->irq);

  prv_putreg(adc, ADC_EMUXCTL_OFFSET, emuxdiv | ADC_EMUXCTL_DTSE);
  prv_putreg(
      adc, ADC_ADCCTL_OFFSET,
      adcdiv | ADC_ADCCTL_ENABLE | PBL_FIELD_PREP(ADC_ADCCTL_MODE_MASK, ADC_ADCCTL_MODE_DTSE));
  prv_putreg(adc, ADC_ADCCTL_OFFSET,
             adcdiv | ADC_ADCCTL_ENABLE |
                 PBL_FIELD_PREP(ADC_ADCCTL_MODE_MASK, ADC_ADCCTL_MODE_DTSE) | ADC_ADCCTL_START);

  return 0;
}

static void prv_sequence_stop(const struct pbl_adc *dev) {
  const struct pbl_adc_pac55xx *adc = prv_adc(dev);

  pbl_irq_disable(adc->irq);

  for (uint32_t i = 0U; i < 32U; i += 4U) {
    prv_putreg(adc, ADC_TRIGENT_OFFSET(i), 0U);
  }

  pbl_modifyl(ADC_ADCCTL_MODE_MASK, 0U, adc->base + ADC_ADCCTL_OFFSET);
  pbl_modifyl(ADC_EMUXCTL_DTSE, 0U, adc->base + ADC_EMUXCTL_OFFSET);
  prv_putreg(adc, ADC_ADCINT_OFFSET, ADC_ADCINT_IRQ0IF | ADC_ADCINT_INTF_MASK);
  pbl_irq_clear_pending(adc->irq);

  adc->state->seq = nullptr;
}

PBL_SECTION_HOT void pbl_adc_pac55xx_irq_handler(const struct pbl_adc_pac55xx *adc) {
  struct pbl_adc_pac55xx_state *st = adc->state;
  const struct pbl_adc_sequence *seq = st->seq;

  prv_putreg(adc, ADC_ADCINT_OFFSET, ADC_ADCINT_IRQ0IF | ADC_ADCINT_INTF_MASK);

  if (seq == nullptr) {
    return;
  }

  for (uint8_t i = 0U; i < seq->num_channels; i++) {
    st->samples[i] =
        (uint16_t)(prv_getreg(adc, ADC_DTSERES_OFFSET(st->entries[i])) & ADC_ADCRES_MASK);
  }

  seq->handler(&adc->adc, st->samples, seq->user_data);
}
#else
PBL_SECTION_HOT void pbl_adc_pac55xx_irq_handler(const struct pbl_adc_pac55xx *adc) {
  prv_putreg(adc, ADC_ADCINT_OFFSET, ADC_ADCINT_IRQ0IF | ADC_ADCINT_INTF_MASK);
}
#endif

// A sample is V * gain + offset counts
static void prv_trims(const struct pbl_adc_pac55xx *adc) {
  struct pbl_adc_pac55xx_state *st = adc->state;
  uint8_t buf_offset[4];
  uint8_t buf_gain[4];
  int32_t offset;
  uint32_t gain;

  st->uv_per_count = (float)VREF_UV / (float)FULL_SCALE;
  st->offset = 0.0f;

  if (!pbl_nvmem_cell_is_connected(&adc->trim_gain) ||
      !pbl_nvmem_cell_is_connected(&adc->trim_offset) ||
      pbl_nvmem_cell_read(&adc->trim_gain, buf_gain, sizeof(buf_gain)) != 0 ||
      pbl_nvmem_cell_read(&adc->trim_offset, buf_offset, sizeof(buf_offset)) != 0) {
    return;
  }

  gain = pbl_get_le32(buf_gain);
  offset = (int32_t)pbl_get_le32(buf_offset);
  if ((float)gain < TRIM_GAIN_MIN || (float)gain > TRIM_GAIN_MAX || offset < -TRIM_OFFSET_MAX ||
      offset > TRIM_OFFSET_MAX) {
    return;
  }

  st->uv_per_count = (float)UV_PER_V * (float)TRIM_ONE / (float)gain;
  st->offset = -(float)offset / (float)TRIM_ONE;
}

static int prv_init(const struct pbl_adc *dev) {
  const struct pbl_adc_pac55xx *adc = prv_adc(dev);
  uint32_t adcdiv;
  uint32_t emuxdiv;
  int ret;

  prv_trims(adc);

  ret = pbl_clk_init(&adc->clk);
  if (ret != 0) {
    return ret;
  }

  ret = pbl_clk_enable(&adc->clk);
  if (ret != 0) {
    return ret;
  }

  ret = prv_dividers(adc, &adcdiv, &emuxdiv);
  if (ret != 0) {
    return ret;
  }

  // Powered up for good, as the first conversions after it are wrong
  prv_putreg(adc, ADC_EMUXCTL_OFFSET, emuxdiv);
  prv_putreg(adc, ADC_ADCCTL_OFFSET, adcdiv | ADC_ADCCTL_ENABLE);
  pbl_busy_wait_us(ADC_POWER_UP_US);

  return pbl_pinctrl_select_state(&adc->pinctrl, PBL_PINCTRL_STATE_DEFAULT);
}

const struct pbl_adc_ops pbl_adc_pac55xx_ops = {
  .init = prv_init,
  .read = prv_read,
#ifdef CONFIG_ADC_SEQUENCE
  .sequence_start = prv_sequence_start,
  .sequence_stop = prv_sequence_stop,
  .get_scale = prv_get_scale,
  .get_offset = prv_get_offset,
#endif
};

#include PBL_DT_INSTANCES(qorvo_pac55723_adc)
