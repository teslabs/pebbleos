/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <math.h>
#include <stdint.h>

#include <pbl/drivers/inverter/sim.h>
#include <pbl/kernel/irq.h>
#include <pbl/kernel/time.h>
#include <pbl/kernel/timer.h>

#define FREQUENCY  20000U
#define SQRT3      1.73205081f
#define MAX_BEHIND 1000U

// A small 42 mm motor, its delta winding as the star it is equivalent to: 3.5 ohm and 5.8 mH
// between phases, 0.057 Nm/A, 0.2 A at no load and 7700 rpm, on half its rated 48 V
static struct pbl_inverter_sim_motor s_motor = {
  .resistance = 1.75f,
  .inductance = 2.9e-3f,
  .pole_pairs = 4U,
  .flux_linkage = 9.5e-3f,
  .inertia = 2.4e-6f,
  .friction = 1.4e-5f,
  .vbus = 24.0f,
  .encoder_counts = 4096,
};

static struct {
  struct pbl_timer timer;
  uint64_t time_us;
  uint64_t periods;
  bool running;
  float duties[3];
  float i_alpha;
  float i_beta;
  float velocity;
  double angle;
  float load;
} s_sim;

// One period of the motor: the currents, then the rotor they turn
static void prv_step(float dt) {
  const struct pbl_inverter_sim_motor *m = &s_motor;
  float theta = (float)fmod(s_sim.angle * m->pole_pairs, 2.0 * M_PI);
  float speed = s_sim.velocity * (float)m->pole_pairs;
  float s = sinf(theta);
  float c = cosf(theta);
  float torque;

  if (s_sim.running) {
    float va = s_sim.duties[0] * m->vbus;
    float vb = s_sim.duties[1] * m->vbus;
    float vc = s_sim.duties[2] * m->vbus;
    float v_alpha = va - (va + vb + vc) / 3.0f;
    float v_beta = (vb - vc) / SQRT3;
    float e_alpha = -speed * m->flux_linkage * s;
    float e_beta = speed * m->flux_linkage * c;

    s_sim.i_alpha += (v_alpha - m->resistance * s_sim.i_alpha - e_alpha) / m->inductance * dt;
    s_sim.i_beta += (v_beta - m->resistance * s_sim.i_beta - e_beta) / m->inductance * dt;
  } else {
    s_sim.i_alpha = 0.0f;
    s_sim.i_beta = 0.0f;
  }

  torque = 1.5f * (float)m->pole_pairs * m->flux_linkage * (s_sim.i_beta * c - s_sim.i_alpha * s);
  s_sim.velocity += (torque - m->friction * s_sim.velocity - s_sim.load) / m->inertia * dt;
  s_sim.angle += (double)(s_sim.velocity * dt);
}

static void prv_tick(struct pbl_timer *timer) {
  const float dt = 1.0f / (float)FREQUENCY;
  uint64_t now = pbl_uptime_us();
  uint64_t due = ((now - s_sim.time_us) * FREQUENCY) / 1000000U;

  // A host that fell far behind skips the periods it missed
  if (due > s_sim.periods + MAX_BEHIND) {
    s_sim.periods = due - MAX_BEHIND;
  }

  for (; s_sim.periods < due && s_sim.running; s_sim.periods++) {
    struct pbl_inverter_sample sample = {.vbus = s_motor.vbus};

    prv_step(dt);

    sample.currents[0] = s_sim.i_alpha;
    sample.currents[1] = -0.5f * s_sim.i_alpha + 0.5f * SQRT3 * s_sim.i_beta;
    sample.currents[2] = -sample.currents[0] - sample.currents[1];
    pbl_inverter_period(&pbl_inverter_sim, &sample);
  }

  if (s_sim.running) {
    pbl_timer_start(&s_sim.timer, PBL_MSEC(1));
  }
}

static int prv_start(const struct pbl_inverter *inv) {
  pbl_irq_lock();
  s_sim.duties[0] = 0.5f;
  s_sim.duties[1] = 0.5f;
  s_sim.duties[2] = 0.5f;
  s_sim.time_us = pbl_uptime_us();
  s_sim.periods = 0U;
  s_sim.running = true;
  pbl_irq_unlock();

  pbl_timer_start(&s_sim.timer, PBL_MSEC(1));

  return 0;
}

static void prv_stop(const struct pbl_inverter *inv) {
  pbl_irq_lock();
  s_sim.running = false;
  s_sim.i_alpha = 0.0f;
  s_sim.i_beta = 0.0f;
  pbl_irq_unlock();

  pbl_timer_stop(&s_sim.timer);
}

static void prv_set_duties(const struct pbl_inverter *inv, const float duties[3]) {
  for (int n = 0; n < 3; n++) {
    s_sim.duties[n] = fminf(fmaxf(duties[n], 0.0f), 1.0f);
  }
}

static const struct pbl_inverter_ops s_ops = {
  .start = prv_start,
  .stop = prv_stop,
  .set_duties = prv_set_duties,
};

static int prv_init(const struct pbl_device *dev) {
  pbl_timer_init(&s_sim.timer, prv_tick);
  pbl_inverter_set_frequency(&pbl_inverter_sim, FREQUENCY);

  return 0;
}

void pbl_inverter_sim_set_motor(const struct pbl_inverter_sim_motor *motor) {
  pbl_irq_lock();
  s_motor = *motor;
  pbl_irq_unlock();
}

void pbl_inverter_sim_get_motor(struct pbl_inverter_sim_motor *motor) {
  pbl_irq_lock();
  *motor = s_motor;
  pbl_irq_unlock();
}

void pbl_inverter_sim_set_load(float torque) {
  s_sim.load = torque;
}

double pbl_inverter_sim_get_angle(void) {
  double angle;

  pbl_irq_lock();
  angle = s_sim.angle;
  pbl_irq_unlock();

  return angle;
}

PBL_INVERTER_STATE_DEFINE(pbl_inverter_sim);
const struct pbl_inverter pbl_inverter_sim =
    PBL_INVERTER_INIT(pbl_inverter_sim, "inverter-sim", prv_init, nullptr, &s_ops);
PBL_DEVICE_REGISTER(pbl_inverter_sim, &pbl_inverter_sim.dev);
