/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include <pbl/drivers/math_accel.h>
#include <pbl/kernel/time.h>

#ifdef CONFIG_MATH_ACCEL_STM32_CORDIC
#include <pbl/drivers/math_accel/stm32_cordic.h>
#include <pbl/util/misc.h>
#endif

#define N         64
#define STEPS     1000
#define TWO_PI    6.28318530718f
#define LIMIT_PPM 100

static float s_in[2 * N];
static int32_t s_in_q31[2 * N];
static float s_out[2 * N];
static int32_t s_out_q31[2 * N];
static volatile float s_sink;
static float s_worst;

static void prv_check(float got, float want) {
  float err = fabsf(got - want);

  if (err > s_worst) {
    s_worst = err;
  }
}

static int prv_report(const char *what) {
  int ppm = (int)(s_worst * 1e6f) + 1;

  printf("math: %s within %d ppm\n", what, ppm);
  s_worst = 0.0f;

  return ppm > LIMIT_PPM ? -ERANGE : 0;
}

static int prv_run(enum pbl_math_accel_op op, enum pbl_math_accel_fmt in_fmt,
                   enum pbl_math_accel_fmt out_fmt, const void *in, void *out, size_t n) {
  const struct pbl_math_accel_req req = {
    .op = op,
    .in_fmt = in_fmt,
    .out_fmt = out_fmt,
    .in = in,
    .out = out,
    .n = n,
  };

  return pbl_math_accel_run(MATH_ACCEL, &req);
}

static int prv_accuracy(void) {
  int ret = 0;

  // Sines and cosines over four turns each way, in floats
  for (int i = 0; i < STEPS; i++) {
    float turns = -4.0f + 8.0f * (float)i / STEPS;
    float frac = turns - roundf(turns);
    float sc[2];

    prv_run(PBL_MATH_ACCEL_OP_SIN_COS, PBL_MATH_ACCEL_FMT_F32, PBL_MATH_ACCEL_FMT_F32, &turns, sc,
            1);
    prv_check(sc[0], sinf(frac * TWO_PI));
    prv_check(sc[1], cosf(frac * TWO_PI));
  }
  ret |= prv_report("sin_cos f32");

  // Vectors of a circle, over magnitudes from 1e-3 to 1e3; the error is relative
  for (int i = 0; i < STEPS; i++) {
    float a = TWO_PI * (float)i / STEPS - TWO_PI / 2.0f;
    float r = powf(10.0f, -3.0f + 6.0f * (float)(i % 7) / 6.0f);
    float xy[2] = {r * cosf(a), r * sinf(a)};
    float am[2];

    prv_run(PBL_MATH_ACCEL_OP_POLAR, PBL_MATH_ACCEL_FMT_F32, PBL_MATH_ACCEL_FMT_F32, xy, am, 1);
    prv_check(am[0], atan2f(xy[1], xy[0]) / TWO_PI);
    prv_check(am[1] / r, hypotf(xy[0], xy[1]) / r);
  }
  ret |= prv_report("polar f32");

  // The same in fixed point, whose angles wrap with the integer
  for (int i = 0; i < STEPS; i++) {
    int32_t angle = (int32_t)(uint32_t)((uint64_t)i * 4294967296ULL / STEPS);
    float frac = (float)angle * 0x1p-32f;
    int32_t sc[2];

    prv_run(PBL_MATH_ACCEL_OP_SIN_COS, PBL_MATH_ACCEL_FMT_Q31, PBL_MATH_ACCEL_FMT_Q31, &angle, sc,
            1);
    prv_check((float)sc[0] * 0x1p-31f, sinf(frac * TWO_PI));
    prv_check((float)sc[1] * 0x1p-31f, cosf(frac * TWO_PI));
  }
  ret |= prv_report("sin_cos q31");

  // Vectors up to full scale, which a magnitude of √2 saturates, and down to tiny ones
  for (int i = 0; i < STEPS; i++) {
    float a = TWO_PI * (float)i / STEPS - TWO_PI / 2.0f;
    float r = (i % 2) != 0 ? 0.9f : 1e-4f;
    int32_t xy[2] = {(int32_t)(r * cosf(a) * 0x1p31f), (int32_t)(r * sinf(a) * 0x1p31f)};
    int32_t am[2];

    prv_run(PBL_MATH_ACCEL_OP_POLAR, PBL_MATH_ACCEL_FMT_Q31, PBL_MATH_ACCEL_FMT_Q31, xy, am, 1);
    prv_check((float)am[0] * 0x1p-32f, atan2f((float)xy[1], (float)xy[0]) / TWO_PI);
    prv_check((float)am[1] * 0x1p-31f / r, 1.0f);
  }
  ret |= prv_report("polar q31");

  return ret;
}

#define MEASURE(what, n, ...)                                              \
  do {                                                                     \
    uint32_t c0 = pbl_cycle_get_32();                                      \
    __VA_ARGS__;                                                           \
    uint32_t c = pbl_cycle_get_32() - c0;                                  \
    printf("math: %-28s %4u cycles/element\n", what, (unsigned)(c / (n))); \
  } while (0)

static void prv_cycles(void) {
  for (int i = 0; i < N; i++) {
    float a = (float)i / N - 0.5f;

    s_in[2 * i] = 0.3f * cosf(a * TWO_PI);
    s_in[2 * i + 1] = 0.3f * sinf(a * TWO_PI);
    s_in_q31[2 * i] = (int32_t)(s_in[2 * i] * 0x1p31f);
    s_in_q31[2 * i + 1] = (int32_t)(s_in[2 * i + 1] * 0x1p31f);
  }

  MEASURE(
      "libm sinf+cosf", N,
      for (int i = 0; i < N; i++) { s_sink = sinf(s_in[i] * TWO_PI) + cosf(s_in[i] * TWO_PI); });
  MEASURE(
      "libm atan2f+sqrtf", N, for (int i = 0; i < N; i++) {
        float x = s_in[2 * i], y = s_in[2 * i + 1];
        s_sink = atan2f(y, x) + sqrtf(x * x + y * y);
      });

  MEASURE(
      "run n=1 sin_cos f32", N, for (int i = 0; i < N; i++) {
        prv_run(PBL_MATH_ACCEL_OP_SIN_COS, PBL_MATH_ACCEL_FMT_F32, PBL_MATH_ACCEL_FMT_F32, &s_in[i],
                &s_out[2 * i], 1);
      });
  MEASURE(
      "run n=1 sin_cos q31", N, for (int i = 0; i < N; i++) {
        prv_run(PBL_MATH_ACCEL_OP_SIN_COS, PBL_MATH_ACCEL_FMT_Q31, PBL_MATH_ACCEL_FMT_Q31,
                &s_in_q31[i], &s_out_q31[2 * i], 1);
      });
  MEASURE("run n=64 sin_cos f32", N,
          prv_run(PBL_MATH_ACCEL_OP_SIN_COS, PBL_MATH_ACCEL_FMT_F32, PBL_MATH_ACCEL_FMT_F32, s_in,
                  s_out, N));
  MEASURE("run n=64 sin_cos q31", N,
          prv_run(PBL_MATH_ACCEL_OP_SIN_COS, PBL_MATH_ACCEL_FMT_Q31, PBL_MATH_ACCEL_FMT_Q31,
                  s_in_q31, s_out_q31, N));
  MEASURE(
      "run n=1 polar f32", N, for (int i = 0; i < N; i++) {
        prv_run(PBL_MATH_ACCEL_OP_POLAR, PBL_MATH_ACCEL_FMT_F32, PBL_MATH_ACCEL_FMT_F32,
                &s_in[2 * i], &s_out[2 * i], 1);
      });
  MEASURE("run n=64 polar f32", N,
          prv_run(PBL_MATH_ACCEL_OP_POLAR, PBL_MATH_ACCEL_FMT_F32, PBL_MATH_ACCEL_FMT_F32, s_in,
                  s_out, N));
  MEASURE("run n=64 polar q31", N,
          prv_run(PBL_MATH_ACCEL_OP_POLAR, PBL_MATH_ACCEL_FMT_Q31, PBL_MATH_ACCEL_FMT_Q31, s_in_q31,
                  s_out_q31, N));

#ifdef CONFIG_MATH_ACCEL_STM32_CORDIC
  const struct pbl_math_accel_stm32_cordic *cordic =
      PBL_CONTAINER_OF(MATH_ACCEL, const struct pbl_math_accel_stm32_cordic, accel);

  MEASURE(
      "inline sin_cos q31", N, for (int i = 0; i < N; i++) {
        pbl_math_accel_stm32_cordic_sin_cos_q31(cordic, s_in_q31[i], &s_out_q31[2 * i],
                                                &s_out_q31[2 * i + 1]);
      });
  MEASURE(
      "inline polar q31 (no scaling)", N, for (int i = 0; i < N; i++) {
        pbl_math_accel_stm32_cordic_polar_q31(cordic, s_in_q31[2 * i], s_in_q31[2 * i + 1],
                                              &s_out_q31[2 * i], &s_out_q31[2 * i + 1]);
      });
#endif
}

int main(void) {
  int ret;

  ret = prv_accuracy();
  prv_cycles();

  if (ret != 0) {
    printf("math: results out of bounds\n");
    return ret;
  }

  printf("Sample done\n");

  return 0;
}
