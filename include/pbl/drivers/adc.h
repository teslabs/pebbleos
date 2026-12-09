/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/device.h>

/**
 * @defgroup drivers_adc ADC
 * @ingroup drivers
 * @brief Analog-to-digital converters, read one channel at a time.
 *
 * A consumer takes a channel from the @c io-channels property of its node, as a
 * struct pbl_adc_channel, and reads it in microvolts:
 *
 * @code{.c}
 * int32_t uv;
 * int ret = pbl_adc_read(&keys->channel, &uv);
 * @endcode
 *
 * Reads take the device lock and may sleep: they are for threads, not interrupts.
 * @{
 */

struct pbl_adc;

/** @brief A channel of an ADC. */
struct pbl_adc_channel {
  /** ADC. */
  const struct pbl_adc *adc;
  /** Channel number. */
  uint32_t id;
};

/** @brief Initializer for a struct pbl_adc_channel. */
#define PBL_ADC_CHANNEL(_adc, _id) {.adc = (_adc), .id = (_id)}

/**
 * @brief Convert a channel once.
 *
 * @param channel Channel.
 * @param[out] microvolt Voltage at the input, in microvolts.
 * @retval 0 Success.
 * @retval -ENODEV The ADC is not ready.
 * @retval -EINVAL No such channel.
 * @return Another negative errno on a conversion error.
 */
int pbl_adc_read(const struct pbl_adc_channel *channel, int32_t *microvolt);

#if defined(CONFIG_ADC_SEQUENCE) || defined(__DOXYGEN__)
/**
 * @name Triggered sequences
 *
 * An ADC with @c CONFIG_ADC_HAS_SEQUENCE converts a sequence of channels on every edge of a
 * hardware trigger, as a timer gives at a point of its period, and hands the raw samples to a
 * handler, from its interrupt. A sequence runs beside the reads, which it preempts, until
 * stopped:
 *
 * @code{.c}
 * static const uint8_t s_channels[] = {2, 12, 15};
 *
 * static void prv_samples(const struct pbl_adc *adc, const uint16_t *samples, void *data) {
 *   // samples[0] is channel 2, ...
 * }
 *
 * const struct pbl_adc_sequence seq = {
 *   .channels = s_channels,
 *   .num_channels = 3,
 *   .trigger = trigger,
 *   .handler = prv_samples,
 * };
 *
 * ret = pbl_adc_sequence_start(adc, &seq);
 * @endcode
 *
 * Triggers are SoC specific numbers, which the devices giving them provide, e.g.
 * pbl_mcpwm_get_trigger().
 * @{
 */

/**
 * @brief Handler of the samples of a sequence, called from the ADC interrupt.
 *
 * The interrupt may be a zero-latency one, as the driver's configuration chooses: the handler
 * then calls no kernel function, and pbl_irq_lock() does not hold it off.
 *
 * @param adc ADC.
 * @param samples Raw samples, in the order of the channels of the sequence.
 * @param user_data User data of the sequence.
 */
typedef void (*pbl_adc_sequence_handler_t)(const struct pbl_adc *adc, const uint16_t *samples,
                                           void *user_data);

/** @brief A triggered sequence. */
struct pbl_adc_sequence {
  /** Channels, in the order they are converted. */
  const uint8_t *channels;
  /** Number of channels. */
  uint8_t num_channels;
  /** Hardware trigger, a SoC specific number. */
  uint32_t trigger;
  /** Handler of the samples. */
  pbl_adc_sequence_handler_t handler;
  /** User data passed to @ref handler. */
  void *user_data;
};

/**
 * @brief Start converting a sequence on each trigger.
 *
 * @param adc ADC.
 * @param seq Sequence, which the ADC keeps until stopped.
 * @retval 0 Success.
 * @retval -ENODEV The ADC is not ready.
 * @retval -EBUSY A sequence runs.
 * @retval -EINVAL Too many channels, a channel or a trigger the ADC lacks.
 */
int pbl_adc_sequence_start(const struct pbl_adc *adc, const struct pbl_adc_sequence *seq);

/**
 * @brief Stop the sequence of an ADC.
 *
 * @param adc ADC.
 * @return 0, or @c -EALREADY if none runs.
 */
int pbl_adc_sequence_stop(const struct pbl_adc *adc);

/**
 * @brief Get the scale of raw samples.
 *
 * A raw sample is (raw + offset) * scale microvolts, with the offset from pbl_adc_get_offset().
 *
 * @param adc ADC.
 * @return Microvolts per count.
 */
float pbl_adc_get_scale(const struct pbl_adc *adc);

/**
 * @brief Get the offset of raw samples.
 *
 * @param adc ADC.
 * @return Counts to add to a raw sample before scaling it, 0 for an ADC without an offset.
 */
float pbl_adc_get_offset(const struct pbl_adc *adc);

/** @} */
#endif

/** @} */
