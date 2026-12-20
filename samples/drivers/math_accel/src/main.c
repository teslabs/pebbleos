/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>

#include <pbl/drivers/math_accel.h>

#define STEPS     1000
#define TWO_PI    6.2831853f
#define LIMIT_PPM 100

static float s_worst;

static void prv_check(float got, float want, float scale) {
  float err = fabsf(got - want) / scale;

  if (err > s_worst) {
    s_worst = err;
  }
}

static int prv_report(const char *what, const char *unit) {
  int ppm = (int)(s_worst * 1e6f) + 1;

  printf("math: %s within %d ppm%s\n", what, ppm, unit);
  s_worst = 0.0f;

  return ppm > LIMIT_PPM ? -ERANGE : 0;
}

/* The C library takes the fraction of a turn: the turns would cost it its precision. */
static int prv_sin_cos(float turns) {
  float frac = turns - roundf(turns);
  float sin, cos;
  int ret;

  ret = pbl_math_accel_sin_cos(MATH_ACCEL, turns, &sin, &cos);
  if (ret != 0) {
    fprintf(stderr, "math: sin and cos failed (%d)\n", ret);
    return ret;
  }

  prv_check(sin, sinf(frac * TWO_PI), 1.0f);
  prv_check(cos, cosf(frac * TWO_PI), 1.0f);

  return 0;
}

static int prv_atan2(float y, float x, float want) {
  float angle;
  int ret;

  ret = pbl_math_accel_atan2(MATH_ACCEL, y, x, &angle);
  if (ret != 0) {
    fprintf(stderr, "math: atan2 failed (%d)\n", ret);
    return ret;
  }

  prv_check(angle, want, 1.0f);

  return 0;
}

int main(void) {
  /* Many turns, an eighth and a quarter left of them, and floats too large for a fraction. */
  static const float far[] = {1000.125f, -1000000.25f, 3e9f, -FLT_MAX};
  float a, b;
  int ret;

  for (size_t i = 0; i < sizeof(far) / sizeof(far[0]); i++) {
    ret = prv_sin_cos(far[i]);
    if (ret != 0) {
      return ret;
    }
  }

  /* Angles are in turns: two turns each way, which the functions wrap. */
  for (int i = -2 * STEPS; i <= 2 * STEPS; i++) {
    ret = prv_sin_cos((float)i / STEPS);
    if (ret != 0) {
      return ret;
    }
  }

  ret = prv_report("sin and cos", "");
  if (ret != 0) {
    return ret;
  }

  /* The null vector has the angle 0, and so has a vector whose ratio underflows. */
  ret = prv_atan2(0.0f, 0.0f, 0.0f);
  if (ret != 0) {
    return ret;
  }

  ret = prv_atan2(1e-30f, 1e30f, 0.0f);
  if (ret != 0) {
    return ret;
  }

  /* The vectors of a circle, through its four quadrants, and their angle back. */
  for (int i = 0; i < STEPS; i++) {
    float y = sinf((float)i / STEPS * TWO_PI);
    float x = cosf((float)i / STEPS * TWO_PI);

    ret = prv_atan2(y, x, atan2f(y, x) / TWO_PI);
    if (ret != 0) {
      return ret;
    }
  }

  ret = prv_report("atan2", " of a turn");
  if (ret != 0) {
    return ret;
  }

  /* What is not a finite number has no sine and no angle. */
  if (pbl_math_accel_sin_cos(MATH_ACCEL, INFINITY, &a, &b) != -EDOM ||
      pbl_math_accel_atan2(MATH_ACCEL, NAN, 1.0f, &a) != -EDOM) {
    fprintf(stderr, "math: a number that is not finite passed\n");
    return -EINVAL;
  }

  printf("Sample done\n");

  return 0;
}
