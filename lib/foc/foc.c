/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <math.h>

#include <pbl/foc/foc.h>
#include <pbl/kernel/section.h>
#include <pbl/util/math.h>

#define INV_SQRT3 0.57735026919f

PBL_SECTION_HOT void pbl_foc_svm(const struct pbl_foc_ab *v, float vbus, float duties[3]) {
  float vmax = vbus * INV_SQRT3;
  float len = sqrtf(v->alpha * v->alpha + v->beta * v->beta);
  float scale = (len > vmax) ? (vmax / len) : 1.0f;
  float alpha = v->alpha * scale;
  float beta = v->beta * scale;
  float va = alpha;
  float vb = -0.5f * alpha + (0.5f / INV_SQRT3) * beta;
  float vc = -0.5f * alpha - (0.5f / INV_SQRT3) * beta;
  float common = 0.5f * (PBL_MAX(va, PBL_MAX(vb, vc)) + PBL_MIN(va, PBL_MIN(vb, vc)));

  duties[0] = 0.5f + (va - common) / vbus;
  duties[1] = 0.5f + (vb - common) / vbus;
  duties[2] = 0.5f + (vc - common) / vbus;
}

PBL_SECTION_HOT void pbl_foc_pll_set_bandwidth(struct pbl_foc_pll *pll, float bandwidth) {
  pll->kp = 2.0f * bandwidth;
  pll->ki = bandwidth * bandwidth;
}

void pbl_foc_pll_reset(struct pbl_foc_pll *pll, int32_t position) {
  pll->base = position;
  pll->fraction = 0.0f;
  pll->velocity = 0.0f;
}

PBL_SECTION_HOT void pbl_foc_pll_run(struct pbl_foc_pll *pll, int32_t position, float period) {
  float error = (float)(position - pll->base) - pll->fraction;
  int32_t whole;

  pll->velocity += pll->ki * error * period;
  pll->fraction += (pll->velocity + pll->kp * error) * period;

  whole = pbl_foc_floor(pll->fraction);
  pll->base += whole;
  pll->fraction -= (float)whole;
}

// Taylor series on a quarter turn around the nearest multiple of pi/2
PBL_SECTION_HOT void pbl_foc_sincos(float angle, float *sin, float *cos) {
  const float half_pi = 1.57079633f;
  int32_t quadrant = pbl_foc_floor(angle / half_pi + 0.5f);
  float x = angle - (float)quadrant * half_pi;
  float x2 = x * x;
  float s = x * (1.0f + x2 * (-1.0f / 6.0f + x2 * (1.0f / 120.0f + x2 * (-1.0f / 5040.0f))));
  float c =
      1.0f + x2 * (-0.5f + x2 * (1.0f / 24.0f + x2 * (-1.0f / 720.0f + x2 * (1.0f / 40320.0f))));

  switch (quadrant & 3) {
    case 0:
      *sin = s;
      *cos = c;
      break;
    case 1:
      *sin = c;
      *cos = -s;
      break;
    case 2:
      *sin = -s;
      *cos = -c;
      break;
    default:
      *sin = -c;
      *cos = s;
      break;
  }
}

void pbl_foc_current_loop_reset(struct pbl_foc_current_loop *loop) {
  loop->d.integral = 0.0f;
  loop->q.integral = 0.0f;
  loop->v.d = 0.0f;
  loop->v.q = 0.0f;
}

PBL_SECTION_HOT void pbl_foc_current_loop_run(struct pbl_foc_current_loop *loop,
                                              const struct pbl_foc_abc *currents, float sin,
                                              float cos, const struct pbl_foc_dq *ref, float vbus,
                                              float duties[3]) {
  float vmax = vbus * INV_SQRT3;
  struct pbl_foc_ab ab;
  struct pbl_foc_dq dq;

  pbl_foc_clarke(currents, &ab);
  pbl_foc_park(&ab, sin, cos, &dq);

  loop->v.d = pbl_foc_pi_run(&loop->d, ref->d - dq.d, loop->period, vmax);
  loop->v.q = pbl_foc_pi_run(&loop->q, ref->q - dq.q, loop->period,
                             sqrtf(PBL_MAX(vmax * vmax - loop->v.d * loop->v.d, 0.0f)));

  pbl_foc_inv_park(&loop->v, sin, cos, &ab);
  pbl_foc_svm(&ab, vbus, duties);
}
