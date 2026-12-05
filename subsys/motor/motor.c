/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <pbl/kernel/irq.h>
#include <pbl/motor/motor.h>

#define PI_3   1.04719755f
#define TWO_PI 6.28318531f

static float prv_clamp(float x, float limit) {
  return fminf(fmaxf(x, -limit), limit);
}

// The electrical angle of an encoder count
static float prv_encoder_angle(const struct pbl_motor_params *p, int32_t count) {
  int32_t counts = abs(p->encoder_counts);
  float turn = (float)(count % counts) / (float)p->encoder_counts;

  return pbl_foc_wrap(TWO_PI * (float)p->pole_pairs * turn + p->encoder_offset);
}

// Count the Hall sectors passed, in the order of the electrical angle
static int prv_hall_update(struct pbl_motor *m, int state) {
  int8_t sector = m->params.hall_sectors[state & 7];
  int step;

  if (sector < 0) {
    return -EIO;
  }

  if (m->hall_sector < 0) {
    m->hall_sector = sector;
    return 0;
  }

  step = (sector - m->hall_sector + 6) % 6;
  if (step == 0) {
    return 0;
  }
  // A sector skipped is taken the shorter way
  if (step > 3) {
    step -= 6;
  }

  m->hall_position += step;
  m->hall_direction = (step > 0) ? 1 : -1;
  m->hall_sector = sector;

  return 0;
}

// The electrical angle within the Hall sector, from how far the tracked position went into it
static float prv_hall_angle(const struct pbl_motor *m) {
  float into = (float)(m->hall_pll.base - m->hall_position) + m->hall_pll.fraction;
  float sector = (float)m->hall_sector;

  if (m->hall_direction >= 0) {
    sector += fminf(fmaxf(into, 0.0f), 1.0f);
  } else {
    sector += 1.0f + fminf(fmaxf(into, -1.0f), 0.0f);
  }

  return pbl_foc_wrap(m->params.hall_offset + sector * PI_3);
}

static bool prv_encoder_angles(const struct pbl_motor *m) {
  return m->config.encoder != nullptr && m->params.encoder_counts != 0;
}

static void prv_trip(struct pbl_motor *m, enum pbl_motor_fault fault) {
  m->status.fault = fault;
  m->mode = PBL_MOTOR_MODE_IDLE;
}

// The velocity of a profile toward its target: at the acceleration up to the velocity limit,
// and down to stop there
static void prv_profile(struct pbl_motor *m, float period) {
  const struct pbl_motor_params *p = &m->params;
  double error = (double)m->position_ref - m->profile_position;
  float wanted = sqrtf(2.0f * p->acceleration * fabsf((float)error));
  float step = p->acceleration * period;

  wanted = fminf(wanted, p->velocity_limit);
  if (error < 0.0) {
    wanted = -wanted;
  }

  m->profile_velocity += prv_clamp(wanted - m->profile_velocity, step);
  m->profile_position += (double)(m->profile_velocity * period);

  // Within the last step of the target, at the last step of velocity
  if (fabs(error) <= fabsf(m->profile_velocity * period) && fabsf(m->profile_velocity) <= step) {
    m->profile_position = (double)m->position_ref;
    m->profile_velocity = 0.0f;
  }
}

static void prv_outer_loops(struct pbl_motor *m, int32_t position) {
  const struct pbl_motor_params *p = &m->params;
  float period = m->period * (float)CONFIG_MOTOR_OUTER_DIVIDER;
  float velocity;

  if (m->mode == PBL_MOTOR_MODE_POSITION) {
    float feedforward = 0.0f;
    float error;

    if (m->profiled && p->acceleration > 0.0f) {
      prv_profile(m, period);
      feedforward = m->profile_velocity;
      error = (float)(m->profile_position - (double)position);
    } else {
      error = (float)(m->position_ref - position);
    }

    velocity = feedforward + pbl_foc_pi_run(&m->position_pi, error, period, p->velocity_limit);
    m->velocity_cmd = prv_clamp(velocity, p->velocity_limit);
  } else if (p->acceleration > 0.0f) {
    m->velocity_cmd += prv_clamp(m->velocity_ref - m->velocity_cmd, p->acceleration * period);
  } else {
    m->velocity_cmd = m->velocity_ref;
  }

  m->current_ref.d = 0.0f;
  m->current_ref.q =
      pbl_foc_pi_run(&m->velocity_pi, m->velocity_cmd - m->pll.velocity, period, p->current_limit);
}

static void prv_period(const struct pbl_inverter *inv, const struct pbl_inverter_sample *sample,
                       void *user_data) {
  struct pbl_motor *m = user_data;
  const struct pbl_motor_params *p = &m->params;
  struct pbl_motor_status *st = &m->status;
  const struct pbl_foc_abc i = {sample->currents[0], sample->currents[1], sample->currents[2]};
  float vbus = isnan(sample->vbus) ? p->vbus : sample->vbus;
  int32_t position = 0;
  float angle = 0.0f;
  float duties[3] = {0.5f, 0.5f, 0.5f};
  struct pbl_foc_ab ab;
  float s;
  float c;

  if (fabsf(i.a) > p->current_trip || fabsf(i.b) > p->current_trip ||
      fabsf(i.c) > p->current_trip) {
    prv_trip(m, PBL_MOTOR_FAULT_OVERCURRENT);
  }

  if (m->config.hall != nullptr) {
    int state = pbl_hall_get_state(m->config.hall);

    st->hall = (uint8_t)state;
    if ((state < 0 || prv_hall_update(m, state) != 0) && m->config.encoder == nullptr &&
        !m->forced) {
      prv_trip(m, PBL_MOTOR_FAULT_HALL);
    }
    position = m->hall_position;
    pbl_foc_pll_run(&m->hall_pll, m->hall_position, m->period);
  }

  if (m->config.encoder != nullptr) {
    position = pbl_qdec_get_count(m->config.encoder);
  }

  pbl_foc_pll_run(&m->pll, position, m->period);

  st->sensor_angle = NAN;
  if (prv_encoder_angles(m)) {
    st->sensor_angle = prv_encoder_angle(p, position);
  } else if (m->config.hall != nullptr && m->hall_sector >= 0) {
    st->sensor_angle = prv_hall_angle(m);
  }

  if (m->forced) {
    m->forced_angle = pbl_foc_wrap(m->forced_angle + m->forced_speed * m->period);
    angle = m->forced_angle;
  } else if (!isnan(st->sensor_angle)) {
    angle = st->sensor_angle;
  }

  if (m->mode >= PBL_MOTOR_MODE_VELOCITY && ++m->ticks >= CONFIG_MOTOR_OUTER_DIVIDER) {
    m->ticks = 0U;
    prv_outer_loops(m, position);
  }

  s = sinf(angle);
  c = cosf(angle);
  pbl_foc_clarke(&i, &ab);
  pbl_foc_park(&ab, s, c, &st->current);

  switch (m->mode) {
    case PBL_MOTOR_MODE_IDLE:
      m->current.v.d = 0.0f;
      m->current.v.q = 0.0f;
      break;
    case PBL_MOTOR_MODE_VOLTAGE:
      m->current.v = m->voltage_ref;
      pbl_foc_inv_park(&m->current.v, s, c, &ab);
      pbl_foc_svm(&ab, vbus, duties);
      break;
    default: {
      struct pbl_foc_dq ref = {
        .d = prv_clamp(m->current_ref.d, p->current_limit),
        .q = prv_clamp(m->current_ref.q, p->current_limit),
      };

      pbl_foc_current_loop_run(&m->current, &i, s, c, &ref, vbus, duties);
      break;
    }
  }

  pbl_inverter_set_duties(inv, duties);

  st->mode = m->mode;
  st->position = position;
  st->velocity = m->pll.velocity;
  st->angle = angle;
  st->voltage = m->current.v;
  st->vbus = vbus;

  if (m->monitor != nullptr) {
    m->monitor(sample, st, m->monitor_data);
  }
}

static void prv_load_params(struct pbl_motor *m, const struct pbl_motor_params *params) {
  m->params = *params;
  m->current.d.kp = params->current.kp;
  m->current.d.ki = params->current.ki;
  m->current.q.kp = params->current.kp;
  m->current.q.ki = params->current.ki;
  m->velocity_pi.kp = params->velocity.kp;
  m->velocity_pi.ki = params->velocity.ki;
  m->position_pi.kp = params->position.kp;
  m->position_pi.ki = params->position.ki;
  pbl_foc_pll_set_bandwidth(&m->pll, params->tracking_bandwidth);
  pbl_foc_pll_set_bandwidth(&m->hall_pll, params->tracking_bandwidth);
}

int pbl_motor_init(struct pbl_motor *motor, const struct pbl_motor_config *config,
                   const struct pbl_motor_params *params) {
  if (config->inverter == nullptr) {
    return -EINVAL;
  }

  memset(motor, 0, sizeof(*motor));
  motor->config = *config;
  motor->hall_sector = -1;
  prv_load_params(motor, params);

  return 0;
}

void pbl_motor_set_params(struct pbl_motor *motor, const struct pbl_motor_params *params) {
  pbl_irq_lock();
  prv_load_params(motor, params);
  pbl_irq_unlock();
}

int pbl_motor_enable(struct pbl_motor *motor) {
  const struct pbl_inverter *inv = motor->config.inverter;
  int32_t position = 0;
  int ret;

  if (motor->enabled) {
    return -EALREADY;
  }

  if (motor->config.encoder != nullptr) {
    position = pbl_qdec_get_count(motor->config.encoder);
  }

  motor->mode = PBL_MOTOR_MODE_IDLE;
  motor->status.fault = PBL_MOTOR_FAULT_NONE;
  motor->hall_sector = -1;
  motor->ticks = 0U;
  pbl_foc_current_loop_reset(&motor->current);
  pbl_foc_pll_reset(&motor->pll, position);
  // The count of the Hall sectors carries on, as a position does
  pbl_foc_pll_reset(&motor->hall_pll, motor->hall_position);

  // Known once the inverter runs, before its first period
  motor->period = 1.0f / (float)pbl_inverter_get_frequency(inv);
  motor->current.period = motor->period;

  ret = pbl_inverter_start(inv, prv_period, motor);
  if (ret != 0) {
    return ret;
  }

  motor->enabled = true;

  return 0;
}

int pbl_motor_disable(struct pbl_motor *motor) {
  if (!motor->enabled) {
    return -EALREADY;
  }

  (void)pbl_inverter_stop(motor->config.inverter);
  motor->enabled = false;
  motor->mode = PBL_MOTOR_MODE_IDLE;
  motor->status.mode = PBL_MOTOR_MODE_IDLE;

  return 0;
}

int pbl_motor_set_mode(struct pbl_motor *motor, enum pbl_motor_mode mode) {
  if (mode >= PBL_MOTOR_MODE_VELOCITY && motor->forced) {
    return -ENOTSUP;
  }

  pbl_irq_lock();

  switch (mode) {
    case PBL_MOTOR_MODE_VOLTAGE:
      motor->voltage_ref = motor->current.v;
      break;
    case PBL_MOTOR_MODE_CURRENT:
      motor->current_ref = motor->status.current;
      break;
    case PBL_MOTOR_MODE_POSITION:
      motor->position_ref = motor->status.position;
      motor->position_pi.integral = 0.0f;
      motor->profiled = false;
      motor->profile_position = (double)motor->status.position;
      motor->profile_velocity = motor->pll.velocity;
      // The velocity loop under it too
      [[fallthrough]];
    case PBL_MOTOR_MODE_VELOCITY:
      if (motor->mode < PBL_MOTOR_MODE_VELOCITY) {
        motor->velocity_ref = motor->pll.velocity;
        motor->velocity_cmd = motor->pll.velocity;
        motor->velocity_pi.integral = motor->status.current.q;
        motor->ticks = 0U;
      }
      break;
    default:
      break;
  }

  if (motor->mode < PBL_MOTOR_MODE_CURRENT && mode >= PBL_MOTOR_MODE_CURRENT) {
    // The current loop takes over from the voltage applied
    motor->current.d.integral = motor->current.v.d;
    motor->current.q.integral = motor->current.v.q;
  }

  motor->mode = mode;

  pbl_irq_unlock();

  return 0;
}

void pbl_motor_set_voltage(struct pbl_motor *motor, float vd, float vq) {
  pbl_irq_lock();
  motor->voltage_ref.d = vd;
  motor->voltage_ref.q = vq;
  pbl_irq_unlock();
}

void pbl_motor_set_current(struct pbl_motor *motor, float id, float iq) {
  pbl_irq_lock();
  motor->current_ref.d = id;
  motor->current_ref.q = iq;
  pbl_irq_unlock();
}

void pbl_motor_set_velocity(struct pbl_motor *motor, float velocity) {
  motor->velocity_ref = prv_clamp(velocity, motor->params.velocity_limit);
}

void pbl_motor_set_position(struct pbl_motor *motor, int32_t position) {
  pbl_irq_lock();
  motor->position_ref = position;
  motor->profiled = false;
  pbl_irq_unlock();
}

void pbl_motor_move(struct pbl_motor *motor, int32_t position) {
  pbl_irq_lock();
  if (!motor->profiled) {
    motor->profile_position = (double)motor->status.position;
    motor->profile_velocity = motor->pll.velocity;
  }
  motor->position_ref = position;
  motor->profiled = true;
  pbl_irq_unlock();
}

void pbl_motor_force_angle(struct pbl_motor *motor, bool forced, float angle, float speed) {
  pbl_irq_lock();
  motor->forced = forced;
  motor->forced_angle = angle;
  motor->forced_speed = speed;
  pbl_irq_unlock();
}

void pbl_motor_set_monitor(struct pbl_motor *motor, pbl_motor_monitor_t monitor, void *user_data) {
  pbl_irq_lock();
  motor->monitor = monitor;
  motor->monitor_data = user_data;
  pbl_irq_unlock();
}

void pbl_motor_get_status(struct pbl_motor *motor, struct pbl_motor_status *status) {
  pbl_irq_lock();
  *status = motor->status;
  pbl_irq_unlock();
}
