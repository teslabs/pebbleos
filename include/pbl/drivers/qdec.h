/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

#include <pbl/device.h>

/**
 * @defgroup drivers_qdec Quadrature decoder
 * @ingroup drivers
 * @brief Quadrature decoders, counting the edges of an incremental encoder.
 *
 * A quadrature decoder counts every edge of the A and B signals of an encoder, four per line,
 * up in one direction and down in the other. The count runs from the start, wrapping around in
 * 32 bits, so consumers take differences. It is read from any context, an interrupt included, as
 * often as the count changes by less than half the range of the hardware counter:
 *
 * @code{.c}
 * int32_t before = pbl_qdec_get_count(ENCODER);
 * // ...
 * int32_t moved = pbl_qdec_get_count(ENCODER) - before;
 * @endcode
 *
 * How many counts make a turn is the encoder's, not the decoder's.
 * @{
 */

struct pbl_qdec;

/**
 * @brief Get the count.
 *
 * @param qdec Decoder.
 * @return Edges counted since the start, wrapping around.
 */
int32_t pbl_qdec_get_count(const struct pbl_qdec *qdec);

/** @brief The encoder of the board, from its roles. */
extern const struct pbl_qdec *const ENCODER;

/** @} */
