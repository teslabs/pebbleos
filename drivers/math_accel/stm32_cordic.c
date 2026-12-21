/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

#include <pbl/devicetree.h>
#include <pbl/drivers/clk.h>
#include <pbl/drivers/math_accel/stm32_cordic.h>
#include <pbl/drivers/reset.h>
#include <pbl/kernel/compiler.h>
#include <pbl/util/math.h>
#include <pbl/util/misc.h>

static const struct pbl_math_accel_stm32_cordic *prv_cordic(const struct pbl_math_accel *accel) {
  return PBL_CONTAINER_OF(accel, const struct pbl_math_accel_stm32_cordic, accel);
}

// 2^e, for e from -126 to 127
static PBL_ALWAYS_INLINE float prv_pow2(int32_t e) {
  uint32_t bits = (uint32_t)(e + 127) << 23;
  float f;

  memcpy(&f, &bits, sizeof(f));

  return f;
}

// The exponent of a positive normal number
static PBL_ALWAYS_INLINE int32_t prv_exponent(float f) {
  uint32_t bits;

  memcpy(&bits, &f, sizeof(bits));

  return (int32_t)((bits >> 23) & 0xffU) - 127;
}

static PBL_ALWAYS_INLINE int32_t prv_f32_to_q31(float f) {
  if (f >= 1.0f) {
    return INT32_MAX;
  }

  return (int32_t)(f * 0x1p31f);
}

// The fraction of a turn, rounded with the precision of a float, then turns x 2^32
static PBL_ALWAYS_INLINE int32_t prv_turns_to_q31(float turns) {
  float whole = (turns + 0x1.8p23f) - 0x1.8p23f;

  return (int32_t)((turns - whole) * 0x1p32f);
}

static PBL_ALWAYS_INLINE void prv_store(void *out, size_t i, enum pbl_math_accel_fmt fmt,
                                        float scale, int32_t res1, int32_t res2) {
  if (fmt == PBL_MATH_ACCEL_FMT_Q31) {
    ((int32_t *)out)[2U * i] = res1;
    ((int32_t *)out)[2U * i + 1U] = res2;
  } else {
    ((float *)out)[2U * i] = (float)res1 * scale;
    ((float *)out)[2U * i + 1U] = (float)res2 * 0x1p-31f;
  }
}

static void prv_sin_cos(const struct pbl_math_accel_stm32_cordic *cordic,
                        const struct pbl_math_accel_req *req) {
  const enum pbl_math_accel_fmt in_fmt = req->in_fmt;
  const enum pbl_math_accel_fmt out_fmt = req->out_fmt;
  const void *const in = req->in;
  void *const out = req->out;
  const size_t n = req->n;

  for (size_t i = 0U; i < n; i++) {
    int32_t angle;
    int32_t sin;
    int32_t cos;

    if (in_fmt == PBL_MATH_ACCEL_FMT_Q31) {
      angle = ((const int32_t *)in)[i];
    } else {
      angle = prv_turns_to_q31(((const float *)in)[i]);
    }

    pbl_math_accel_stm32_cordic_sin_cos_q31(cordic, angle, &sin, &cos);
    prv_store(out, i, out_fmt, 0x1p-31f, sin, cos);
  }
}

// The vector is scaled by a power of two to a largest coordinate from 1/4 to 1/2, where its
// magnitude fits and keeps its precision, and the magnitude scaled back
static void prv_polar_f32(const struct pbl_math_accel_stm32_cordic *cordic,
                          const struct pbl_math_accel_req *req) {
  const float *const in = req->in;
  void *const out = req->out;
  const enum pbl_math_accel_fmt out_fmt = req->out_fmt;
  const size_t n = req->n;

  for (size_t i = 0U; i < n; i++) {
    float x = in[2U * i];
    float y = in[2U * i + 1U];
    float m = PBL_MAX(fabsf(x), fabsf(y));
    int32_t angle = 0;
    int32_t mag = 0;
    int32_t e;
    float s;

    if (m == 0.0f) {
      prv_store(out, i, out_fmt, 0x1p-32f, 0, 0);
      continue;
    }

    e = PBL_CLAMP(prv_exponent(m) + 2, -125, 125);
    s = prv_pow2(-e) * 0x1p31f;

    pbl_math_accel_stm32_cordic_polar_q31(cordic, (int32_t)(x * s), (int32_t)(y * s), &angle, &mag);

    if (out_fmt == PBL_MATH_ACCEL_FMT_Q31) {
      ((int32_t *)out)[2U * i] = angle;
      ((int32_t *)out)[2U * i + 1U] = prv_f32_to_q31((float)mag * 0x1p-31f * prv_pow2(e));
    } else {
      ((float *)out)[2U * i] = (float)angle * 0x1p-32f;
      ((float *)out)[2U * i + 1U] = (float)mag * 0x1p-31f * prv_pow2(e);
    }
  }
}

static void prv_polar_q31(const struct pbl_math_accel_stm32_cordic *cordic,
                          const struct pbl_math_accel_req *req) {
  const int32_t *const in = req->in;
  void *const out = req->out;
  const enum pbl_math_accel_fmt out_fmt = req->out_fmt;
  const size_t n = req->n;

  for (size_t i = 0U; i < n; i++) {
    int32_t x = in[2U * i];
    int32_t y = in[2U * i + 1U];
    uint32_t ax = x < 0 ? -(uint32_t)x : (uint32_t)x;
    uint32_t ay = y < 0 ? -(uint32_t)y : (uint32_t)y;
    uint32_t m = PBL_MAX(ax, ay);
    int32_t angle = 0;
    int32_t mag = 0;
    int32_t shift;

    if (m == 0U) {
      prv_store(out, i, out_fmt, 0x1p-32f, 0, 0);
      continue;
    }

    shift = (int32_t)PBL_CLZ(m) - 2;
    if (shift >= 0) {
      x = (int32_t)((uint32_t)x << shift);
      y = (int32_t)((uint32_t)y << shift);
    } else {
      x >>= -shift;
      y >>= -shift;
    }

    pbl_math_accel_stm32_cordic_polar_q31(cordic, x, y, &angle, &mag);

    if (out_fmt == PBL_MATH_ACCEL_FMT_Q31) {
      if (shift >= 0) {
        mag >>= shift;
      } else if (mag > (INT32_MAX >> -shift)) {
        mag = INT32_MAX;
      } else {
        mag <<= -shift;
      }

      ((int32_t *)out)[2U * i] = angle;
      ((int32_t *)out)[2U * i + 1U] = mag;
    } else {
      ((float *)out)[2U * i] = (float)angle * 0x1p-32f;
      ((float *)out)[2U * i + 1U] = (float)mag * 0x1p-31f * prv_pow2(-shift);
    }
  }
}

static int prv_run(const struct pbl_math_accel *accel, const struct pbl_math_accel_req *req) {
  const struct pbl_math_accel_stm32_cordic *cordic = prv_cordic(accel);

  switch (req->op) {
    case PBL_MATH_ACCEL_OP_SIN_COS:
      prv_sin_cos(cordic, req);
      return 0;
    case PBL_MATH_ACCEL_OP_POLAR:
      if (req->in_fmt == PBL_MATH_ACCEL_FMT_Q31) {
        prv_polar_q31(cordic, req);
      } else {
        prv_polar_f32(cordic, req);
      }
      return 0;
    default:
      return -ENOTSUP;
  }
}

int pbl_math_accel_stm32_cordic_init(const struct pbl_device *dev) {
  const struct pbl_math_accel_stm32_cordic *cordic =
      PBL_CONTAINER_OF(dev, const struct pbl_math_accel_stm32_cordic, accel.dev);
  int ret;

  ret = pbl_clk_enable(&cordic->clk);
  if (ret != 0) {
    return ret;
  }

  return pbl_reset_reset(&cordic->reset);
}

const struct pbl_math_accel_ops pbl_math_accel_stm32_cordic_ops = {
  .run = prv_run,
};

#include PBL_DT_INSTANCES(st_stm32g4_cordic)
