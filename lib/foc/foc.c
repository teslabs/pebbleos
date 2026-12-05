/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <math.h>

#include <pbl/foc/foc.h>

#define INV_SQRT3 0.57735026919f

void pbl_foc_clarke(const struct pbl_foc_abc *abc, struct pbl_foc_ab *ab) {
  ab->alpha = abc->a;
  ab->beta = (abc->a + 2.0f * abc->b) * INV_SQRT3;
}

void pbl_foc_park(const struct pbl_foc_ab *ab, float sin, float cos, struct pbl_foc_dq *dq) {
  dq->d = ab->alpha * cos + ab->beta * sin;
  dq->q = ab->beta * cos - ab->alpha * sin;
}

void pbl_foc_inv_park(const struct pbl_foc_dq *dq, float sin, float cos, struct pbl_foc_ab *ab) {
  ab->alpha = dq->d * cos - dq->q * sin;
  ab->beta = dq->d * sin + dq->q * cos;
}

static float prv_clamp(float x, float limit) {
  return fminf(fmaxf(x, -limit), limit);
}

void pbl_foc_svm(const struct pbl_foc_ab *v, float vbus, float duties[3]) {
  float vmax = vbus * INV_SQRT3;
  float len = sqrtf(v->alpha * v->alpha + v->beta * v->beta);
  float scale = (len > vmax) ? (vmax / len) : 1.0f;
  float alpha = v->alpha * scale;
  float beta = v->beta * scale;
  float va = alpha;
  float vb = -0.5f * alpha + (0.5f / INV_SQRT3) * beta;
  float vc = -0.5f * alpha - (0.5f / INV_SQRT3) * beta;
  float common = 0.5f * (fmaxf(va, fmaxf(vb, vc)) + fminf(va, fminf(vb, vc)));

  duties[0] = 0.5f + (va - common) / vbus;
  duties[1] = 0.5f + (vb - common) / vbus;
  duties[2] = 0.5f + (vc - common) / vbus;
}

float pbl_foc_pi_run(struct pbl_foc_pi *pi, float error, float period, float limit) {
  pi->integral = prv_clamp(pi->integral + pi->ki * error * period, limit);

  return prv_clamp(pi->kp * error + pi->integral, limit);
}

void pbl_foc_pll_set_bandwidth(struct pbl_foc_pll *pll, float bandwidth) {
  pll->kp = 2.0f * bandwidth;
  pll->ki = bandwidth * bandwidth;
}

void pbl_foc_pll_reset(struct pbl_foc_pll *pll, int32_t position) {
  pll->base = position;
  pll->fraction = 0.0f;
  pll->velocity = 0.0f;
}

void pbl_foc_pll_run(struct pbl_foc_pll *pll, int32_t position, float period) {
  float error = (float)(position - pll->base) - pll->fraction;
  float whole;

  pll->velocity += pll->ki * error * period;
  pll->fraction += (pll->velocity + pll->kp * error) * period;

  whole = floorf(pll->fraction);
  pll->base += (int32_t)whole;
  pll->fraction -= whole;
}

float pbl_foc_wrap(float angle) {
  const float two_pi = 6.28318531f;

  return angle - two_pi * floorf((angle + 0.5f * two_pi) / two_pi);
}

void pbl_foc_current_loop_reset(struct pbl_foc_current_loop *loop) {
  loop->d.integral = 0.0f;
  loop->q.integral = 0.0f;
  loop->v.d = 0.0f;
  loop->v.q = 0.0f;
}

void pbl_foc_current_loop_run(struct pbl_foc_current_loop *loop, const struct pbl_foc_abc *currents,
                              float sin, float cos, const struct pbl_foc_dq *ref, float vbus,
                              float duties[3]) {
  float vmax = vbus * INV_SQRT3;
  struct pbl_foc_ab ab;
  struct pbl_foc_dq dq;

  pbl_foc_clarke(currents, &ab);
  pbl_foc_park(&ab, sin, cos, &dq);

  loop->v.d = pbl_foc_pi_run(&loop->d, ref->d - dq.d, loop->period, vmax);
  loop->v.q = pbl_foc_pi_run(&loop->q, ref->q - dq.q, loop->period,
                             sqrtf(fmaxf(vmax * vmax - loop->v.d * loop->v.d, 0.0f)));

  pbl_foc_inv_park(&loop->v, sin, cos, &ab);
  pbl_foc_svm(&ab, vbus, duties);
}
