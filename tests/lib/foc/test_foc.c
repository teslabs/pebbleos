/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include "clar.h"

#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#include <pbl/foc/foc.h>

#define PI      3.14159265358979f
#define VBUS    12.0f
#define PERIOD  (1.0f / 20000.0f)
#define EPSILON 1e-4f

static void prv_phases(float amplitude, float angle, struct pbl_foc_abc *abc) {
  abc->a = amplitude * cosf(angle);
  abc->b = amplitude * cosf(angle - 2.0f * PI / 3.0f);
  abc->c = amplitude * cosf(angle + 2.0f * PI / 3.0f);
}

void test_foc__park_of_balanced_phases(void) {
  for (int i = 0; i < 12; i++) {
    float theta = (float)i * PI / 6.0f;
    struct pbl_foc_abc abc;
    struct pbl_foc_ab ab;
    struct pbl_foc_dq dq;

    // 2 A, leading the rotor by 60 degrees
    prv_phases(2.0f, theta + PI / 3.0f, &abc);
    pbl_foc_clarke(&abc, &ab);
    pbl_foc_park(&ab, sinf(theta), cosf(theta), &dq);

    cl_assert(fabsf(dq.d - 1.0f) < EPSILON);
    cl_assert(fabsf(dq.q - sqrtf(3.0f)) < EPSILON);
  }
}

void test_foc__inverse_park_undoes_park(void) {
  struct pbl_foc_ab ab = {.alpha = 0.3f, .beta = -1.2f};
  struct pbl_foc_ab back;
  struct pbl_foc_dq dq;

  pbl_foc_park(&ab, sinf(2.0f), cosf(2.0f), &dq);
  pbl_foc_inv_park(&dq, sinf(2.0f), cosf(2.0f), &back);

  cl_assert(fabsf(back.alpha - ab.alpha) < EPSILON);
  cl_assert(fabsf(back.beta - ab.beta) < EPSILON);
}

void test_foc__svm_centers_a_zero_vector(void) {
  struct pbl_foc_ab v = {0};
  float duties[3];

  pbl_foc_svm(&v, VBUS, duties);

  for (int i = 0; i < 3; i++) {
    cl_assert(fabsf(duties[i] - 0.5f) < EPSILON);
  }
}

void test_foc__svm_applies_the_line_voltages(void) {
  for (int i = 0; i < 24; i++) {
    float angle = (float)i * PI / 12.0f;
    float amplitude = VBUS / sqrtf(3.0f);
    struct pbl_foc_ab v = {amplitude * cosf(angle), amplitude * sinf(angle)};
    struct pbl_foc_abc want;
    float duties[3];

    prv_phases(amplitude, angle, &want);
    pbl_foc_svm(&v, VBUS, duties);

    for (int j = 0; j < 3; j++) {
      cl_assert(duties[j] > -EPSILON && duties[j] < 1.0f + EPSILON);
    }
    cl_assert(fabsf((duties[0] - duties[1]) * VBUS - (want.a - want.b)) < 1e-3f);
    cl_assert(fabsf((duties[1] - duties[2]) * VBUS - (want.b - want.c)) < 1e-3f);
  }
}

void test_foc__svm_scales_down_what_the_bus_cannot_apply(void) {
  struct pbl_foc_ab v = {.alpha = 0.0f, .beta = 2.0f * VBUS};
  float duties[3];

  pbl_foc_svm(&v, VBUS, duties);

  // Along beta, at the limit: phase a in the middle, b and c at the rails
  cl_assert(fabsf(duties[0] - 0.5f) < EPSILON);
  cl_assert(fabsf(duties[1] - 1.0f) < EPSILON);
  cl_assert(fabsf(duties[2]) < EPSILON);
}

void test_foc__pi_integral_stops_at_the_limit(void) {
  struct pbl_foc_pi pi = {.kp = 1.0f, .ki = 1000.0f};

  for (int i = 0; i < 1000; i++) {
    cl_assert(fabsf(pbl_foc_pi_run(&pi, 10.0f, PERIOD, 5.0f) - 5.0f) < EPSILON);
  }
  cl_assert(fabsf(pi.integral - 5.0f) < EPSILON);

  // Leaves saturation as soon as the error changes sign
  cl_assert(pbl_foc_pi_run(&pi, -2.0f, PERIOD, 5.0f) < 5.0f - 1.0f);
}

// A star-connected load of resistance R and inductance L per phase, with the rotor locked
static void prv_load(const float duties[3], struct pbl_foc_abc *i) {
  const float r = 1.0f;
  const float l = 1e-3f;
  float v[3];
  float mean;

  for (int n = 0; n < 3; n++) {
    v[n] = duties[n] * VBUS;
  }
  mean = (v[0] + v[1] + v[2]) / 3.0f;

  i->a += (v[0] - mean - r * i->a) / l * PERIOD;
  i->b += (v[1] - mean - r * i->b) / l * PERIOD;
  i->c += (v[2] - mean - r * i->c) / l * PERIOD;
}

void test_foc__current_loop_reaches_its_references(void) {
  // Pole-zero cancellation for a 500 Hz bandwidth
  const float bw = 2.0f * PI * 500.0f;
  struct pbl_foc_current_loop loop = {
    .d = {.kp = 1e-3f * bw, .ki = 1.0f * bw},
    .q = {.kp = 1e-3f * bw, .ki = 1.0f * bw},
    .period = PERIOD,
  };
  const struct pbl_foc_dq ref = {.d = -0.5f, .q = 2.0f};
  const float theta = 1.0f;
  struct pbl_foc_abc i = {0};
  struct pbl_foc_ab ab;
  struct pbl_foc_dq dq;
  float duties[3];

  pbl_foc_current_loop_reset(&loop);

  // 20 ms, ten time constants of the loop
  for (int n = 0; n < 400; n++) {
    pbl_foc_current_loop_run(&loop, &i, sinf(theta), cosf(theta), &ref, VBUS, duties);
    prv_load(duties, &i);
  }

  pbl_foc_clarke(&i, &ab);
  pbl_foc_park(&ab, sinf(theta), cosf(theta), &dq);

  cl_assert(fabsf(dq.d - ref.d) < 0.01f);
  cl_assert(fabsf(dq.q - ref.q) < 0.01f);
}

void test_foc__current_loop_gives_d_the_bus_first(void) {
  struct pbl_foc_current_loop loop = {
    .d = {.kp = 100.0f},
    .q = {.kp = 100.0f},
    .period = PERIOD,
  };
  const struct pbl_foc_dq ref = {.d = 10.0f, .q = 10.0f};
  const struct pbl_foc_abc i = {0};
  float duties[3];

  pbl_foc_current_loop_reset(&loop);
  pbl_foc_current_loop_run(&loop, &i, 0.0f, 1.0f, &ref, VBUS, duties);

  cl_assert(fabsf(loop.v.d - VBUS / sqrtf(3.0f)) < EPSILON);
  cl_assert(fabsf(loop.v.q) < 1e-2f);
}

void test_foc__pll_tracks_a_ramp(void) {
  struct pbl_foc_pll pll;
  // 1000 counts per second, from a count far from 0
  const int32_t start = 2000000000;
  const float velocity = 1000.0f;
  int32_t position = start;
  float sum = 0.0f;

  pbl_foc_pll_set_bandwidth(&pll, 2.0f * PI * 50.0f);
  pbl_foc_pll_reset(&pll, start);

  // Two seconds, the velocity averaged over the second, as it ripples with the steps
  for (int n = 0; n < 40000; n++) {
    position = start + (int32_t)(velocity * (float)n * PERIOD);
    pbl_foc_pll_run(&pll, position, PERIOD);
    if (n >= 20000) {
      sum += pll.velocity;
    }
  }

  cl_assert(fabsf(sum / 20000.0f - velocity) < 1.0f);
  cl_assert(abs(pll.base - position) <= 1);
}

void test_foc__pll_follows_through_the_wrap(void) {
  struct pbl_foc_pll pll;
  int32_t position = INT32_MAX - 100;

  pbl_foc_pll_set_bandwidth(&pll, 2.0f * PI * 50.0f);
  pbl_foc_pll_reset(&pll, position);

  for (int n = 0; n < 20000; n++) {
    position = (int32_t)((uint32_t)position + 1U);
    pbl_foc_pll_run(&pll, position, PERIOD);
  }

  cl_assert(fabsf(pll.velocity - 1.0f / PERIOD) < 10.0f);
  cl_assert(abs((int32_t)((uint32_t)pll.base - (uint32_t)position)) <= 2);
}

void test_foc__floor(void) {
  cl_assert_equal_i(pbl_foc_floor(2.5f), 2);
  cl_assert_equal_i(pbl_foc_floor(-2.5f), -3);
  cl_assert_equal_i(pbl_foc_floor(-3.0f), -3);
  cl_assert_equal_i(pbl_foc_floor(0.0f), 0);
}

void test_foc__wrap(void) {
  cl_assert(fabsf(pbl_foc_wrap(3.0f * PI) - (-PI)) < EPSILON);
  cl_assert(fabsf(pbl_foc_wrap(-0.5f * PI) - (-0.5f * PI)) < EPSILON);
  cl_assert(fabsf(pbl_foc_wrap(2.5f * PI) - 0.5f * PI) < EPSILON);
}

void test_foc__sincos(void) {
  for (int n = -1257; n <= 1257; n++) {
    float angle = (float)n * 0.01f;
    float s;
    float c;

    pbl_foc_sincos(angle, &s, &c);
    cl_assert(fabsf(s - sinf(angle)) < 1e-6f);
    cl_assert(fabsf(c - cosf(angle)) < 1e-6f);
  }
}
