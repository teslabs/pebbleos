/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <pbl/kernel/irq.h>
#include <pbl/kernel/section.h>
#include <pbl/motor/motor.h>
#include <pbl/util/math.h>

#define PI_3   1.04719755f
#define TWO_PI 6.28318531f

// The tracking of Hall sensors, a count a step: at a quarter of their rate of steps, from 10 Hz
// up to the tracking bandwidth, as a faster one only follows the steps
#define HALL_TRACKING_PER_STEP (0.25f * TWO_PI)
#define HALL_TRACKING_MIN      (10.0f * TWO_PI)

PBL_SECTION_HOT static float prv_clamp(float x, float limit) {
  return PBL_CLAMP(x, -limit, limit);
}

// The electrical angle of an encoder count
PBL_SECTION_HOT static float prv_encoder_angle(const struct pbl_motor_params *p, int32_t count) {
  int32_t counts = abs(p->encoder_counts);
  float turn = (float)(count % counts) / (float)p->encoder_counts;

  return pbl_foc_wrap(TWO_PI * (float)p->pole_pairs * turn + p->encoder_offset);
}

// Count the Hall sectors passed, in the order of the electrical angle
PBL_SECTION_HOT static int prv_hall_update(struct pbl_motor *m, int state) {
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
  m->hall_sector = sector;

  return 0;
}

PBL_SECTION_HOT static void prv_hall_tracking(const struct pbl_motor *m, struct pbl_foc_pll *pll) {
  float bandwidth = PBL_MAX(HALL_TRACKING_PER_STEP * fabsf(pll->velocity), HALL_TRACKING_MIN);

  pbl_foc_pll_set_bandwidth(pll, PBL_MIN(bandwidth, m->params.tracking_bandwidth));
}

// The tracking loop of the Hall sectors: the one of the position, without an encoder
PBL_SECTION_HOT static const struct pbl_foc_pll *prv_hall_pll(const struct pbl_motor *m) {
  return (m->config.encoder != nullptr) ? &m->hall_pll : &m->pll;
}

// The electrical angle within the Hall sector, from how far the tracked position went into it.
// The count of the sectors is the floor of the position, half a sector below it on average,
// and so is its tracking, either way
PBL_SECTION_HOT static float prv_hall_angle(const struct pbl_motor *m) {
  const struct pbl_foc_pll *pll = prv_hall_pll(m);
  float into = (float)(pll->base - m->hall_position) + pll->fraction + 0.5f;
  float sector = (float)m->hall_sector + PBL_CLAMP(into, 0.0f, 1.0f);

  return pbl_foc_wrap(m->params.hall_offset + sector * PI_3);
}

PBL_SECTION_HOT static bool prv_encoder_angles(const struct pbl_motor *m) {
  return m->config.encoder != nullptr && m->params.encoder_counts != 0;
}

PBL_SECTION_HOT static void prv_trip(struct pbl_motor *m, enum pbl_motor_fault fault) {
  m->status.fault = fault;
  m->mode = PBL_MOTOR_MODE_IDLE;
}

// The velocity of a profile toward its target: at the acceleration up to the velocity limit,
// and down to stop there
PBL_SECTION_HOT static void prv_profile(struct pbl_motor *m, float period) {
  const struct pbl_motor_params *p = &m->params;
  float error = (float)(m->position_ref - m->profile_base) - m->profile_fraction;
  float wanted = sqrtf(2.0f * p->acceleration * fabsf(error));
  float step = p->acceleration * period;
  int32_t whole;

  wanted = PBL_MIN(wanted, p->velocity_limit);
  if (error < 0.0f) {
    wanted = -wanted;
  }

  m->profile_velocity += prv_clamp(wanted - m->profile_velocity, step);
  m->profile_fraction += m->profile_velocity * period;
  whole = pbl_foc_floor(m->profile_fraction);
  m->profile_base += whole;
  m->profile_fraction -= (float)whole;

  // Within the last step of the target, at the last step of velocity
  if (fabsf(error) <= fabsf(m->profile_velocity * period) && fabsf(m->profile_velocity) <= step) {
    m->profile_base = m->position_ref;
    m->profile_fraction = 0.0f;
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
      error = (float)(m->profile_base - position) + m->profile_fraction;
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

PBL_SECTION_HOT static void prv_period(const struct pbl_inverter *inv,
                                       const struct pbl_inverter_sample *sample, void *user_data) {
  struct pbl_motor *m = user_data;
  const struct pbl_motor_params *p = &m->params;
  struct pbl_motor_status *st = &m->status;
  const struct pbl_foc_abc i = {sample->currents[0], sample->currents[1], sample->currents[2]};
  float vbus = isnan(sample->vbus) ? p->vbus : sample->vbus;
  int32_t position = 0;
  float angle = 0.0f;
  float duties[3];
  struct pbl_foc_ab ab;
  float s;
  float c;

  float peak = PBL_MAX(fabsf(i.a), PBL_MAX(fabsf(i.b), fabsf(i.c)));

  if ((sample->faults & PBL_INVERTER_FAULT_OVERCURRENT) != 0U || peak > p->current_trip) {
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
  }

  if (m->config.encoder != nullptr) {
    if (m->config.hall != nullptr) {
      prv_hall_tracking(m, &m->hall_pll);
      pbl_foc_pll_run(&m->hall_pll, m->hall_position, m->period);
    }
    position = pbl_qdec_get_count(m->config.encoder);
  } else if (m->config.hall != nullptr) {
    prv_hall_tracking(m, &m->pll);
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

  pbl_foc_sincos(angle, &s, &c);
  pbl_foc_clarke(&i, &ab);
  pbl_foc_park(&ab, s, c, &st->current);

  switch (m->mode) {
    case PBL_MOTOR_MODE_IDLE:
      m->current.v.d = 0.0f;
      m->current.v.q = 0.0f;
      duties[0] = 0.5f;
      duties[1] = 0.5f;
      duties[2] = 0.5f;
      break;
    case PBL_MOTOR_MODE_VOLTAGE:
      m->current.v = m->voltage_ref;
      pbl_foc_inv_park(&m->current.v, s, c, &ab);
      pbl_foc_svm(&ab, vbus, duties);
      break;
    default:
      pbl_foc_current_loop_run(&m->current, &i, s, c, &m->current_ref, vbus, duties);
      break;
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

// Within the current limit, which the velocity loop keeps to as well
static void prv_set_current_ref(struct pbl_motor *m, float d, float q) {
  m->current_ref.d = prv_clamp(d, m->params.current_limit);
  m->current_ref.q = prv_clamp(q, m->params.current_limit);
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
  prv_set_current_ref(m, m->current_ref.d, m->current_ref.q);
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
  unsigned int key = pbl_motor_lock();
  prv_load_params(motor, params);
  pbl_motor_unlock(key);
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
  } else if (motor->config.hall != nullptr) {
    position = motor->hall_position;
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

  unsigned int key = pbl_motor_lock();

  switch (mode) {
    case PBL_MOTOR_MODE_VOLTAGE:
      motor->voltage_ref = motor->current.v;
      break;
    case PBL_MOTOR_MODE_CURRENT:
      prv_set_current_ref(motor, motor->status.current.d, motor->status.current.q);
      break;
    case PBL_MOTOR_MODE_POSITION:
      motor->position_ref = motor->status.position;
      motor->position_pi.integral = 0.0f;
      motor->profiled = false;
      motor->profile_base = motor->status.position;
      motor->profile_fraction = 0.0f;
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

  pbl_motor_unlock(key);

  return 0;
}

void pbl_motor_set_voltage(struct pbl_motor *motor, float vd, float vq) {
  unsigned int key = pbl_motor_lock();
  motor->voltage_ref.d = vd;
  motor->voltage_ref.q = vq;
  pbl_motor_unlock(key);
}

void pbl_motor_set_current(struct pbl_motor *motor, float id, float iq) {
  unsigned int key = pbl_motor_lock();
  prv_set_current_ref(motor, id, iq);
  pbl_motor_unlock(key);
}

void pbl_motor_set_velocity(struct pbl_motor *motor, float velocity) {
  motor->velocity_ref = prv_clamp(velocity, motor->params.velocity_limit);
}

void pbl_motor_set_position(struct pbl_motor *motor, int32_t position) {
  unsigned int key = pbl_motor_lock();
  motor->position_ref = position;
  motor->profiled = false;
  pbl_motor_unlock(key);
}

void pbl_motor_move(struct pbl_motor *motor, int32_t position) {
  unsigned int key = pbl_motor_lock();
  if (!motor->profiled) {
    motor->profile_base = motor->status.position;
    motor->profile_fraction = 0.0f;
    motor->profile_velocity = motor->pll.velocity;
  }
  motor->position_ref = position;
  motor->profiled = true;
  pbl_motor_unlock(key);
}

void pbl_motor_force_angle(struct pbl_motor *motor, bool forced, float angle, float speed) {
  unsigned int key = pbl_motor_lock();
  motor->forced = forced;
  motor->forced_angle = angle;
  motor->forced_speed = speed;
  pbl_motor_unlock(key);
}

void pbl_motor_set_monitor(struct pbl_motor *motor, pbl_motor_monitor_t monitor, void *user_data) {
  unsigned int key = pbl_motor_lock();
  motor->monitor = monitor;
  motor->monitor_data = user_data;
  pbl_motor_unlock(key);
}

// The kernel lock for interrupts it masks, as those of hosts, then every interrupt
unsigned int pbl_motor_lock(void) {
  pbl_irq_lock();

  return pbl_irq_disable_all();
}

void pbl_motor_unlock(unsigned int key) {
  pbl_irq_restore_all(key);
  pbl_irq_unlock();
}

void pbl_motor_get_status(struct pbl_motor *motor, struct pbl_motor_status *status) {
  unsigned int key = pbl_motor_lock();
  *status = motor->status;
  pbl_motor_unlock(key);
}
