/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#include <pbl/kernel/delay.h>
#include <pbl/logging/logging.h>
#include <pbl/motor/identify.h>

PBL_LOG_MODULE_DEFINE(motor_identify, CONFIG_MOTOR_LOG_LEVEL);

#define PI_3   1.04719755f
#define TWO_PI 6.28318531f
#define SQRT3  1.73205081f

// Samples of the step response, and the decimations tried until it settles in them
#define STEP_SAMPLES   256U
#define MAX_DECIMATION 64U

// The mechanical test runs its fit at this rate, and stops after this long at most
#define FIT_HZ      1000U
#define SPIN_MAX_MS 1000U
// Windows the speeding up must take, or it runs again at half the current
#define SPIN_MIN_WINDOWS 30.0f
#define HALL_RECORDS     32U

// Still: the position moved a count at most over a check, given up on after the timeout
#define STILL_CHECK_MS   200U
#define STILL_TIMEOUT_MS 3000U

enum phase {
  PHASE_NONE,
  PHASE_AVERAGE,
  PHASE_STEP,
  PHASE_DRAG,
  PHASE_SPIN,
  PHASE_COAST,
};

struct transition {
  uint8_t from;
  uint8_t to;
  float angle;
};

// What the tests share with the monitor, in the period interrupt
struct ident {
  struct pbl_motor *motor;
  const char *stage;
  volatile enum phase phase;
  float period;

  // Average of the d current
  float sum;
  uint32_t count;

  // Step response of the d current
  float step_voltage;
  uint32_t decimation;
  uint32_t ticks;
  uint32_t samples;
  float step[STEP_SAMPLES];

  // Encoder offset, as the mean of the vectors of its error, and Hall transitions
  float offset_sin;
  float offset_cos;
  uint8_t hall;
  uint32_t transitions;
  struct transition hall_log[HALL_RECORDS];

  // Mechanics: sums for least squares of the velocity, on time and its own integral while a
  // current speeds the rotor up, on its integral while it coasts down, and of the voltage of the
  // back electromotive force on the electrical velocity
  float resistance;
  float counts_per_radian;
  uint8_t pole_pairs;
  float max_velocity;
  uint32_t fit_period;
  uint32_t fit_counts;
  uint32_t fit_ticks;
  int32_t origin;
  int32_t last_position;
  float emf;
  float current_sum;
  float current_sum_window;
  float time;
  float n, st, stt, sx, stx, sy, sty;
  float cn, cx, cxx, cy, cxy;
  float emf_vw, emf_ww;
  float start_velocity;
  volatile bool spun;
};

static void prv_monitor(const struct pbl_inverter_sample *sample, const struct pbl_motor_status *st,
                        void *user_data) {
  struct ident *id = user_data;

  switch (id->phase) {
    case PHASE_AVERAGE:
      id->sum += st->current.d;
      id->count++;
      break;
    case PHASE_STEP:
      // The step applies from the next period on
      if (id->ticks == 0U && id->samples == 0U) {
        id->motor->voltage_ref.d = id->step_voltage;
      }
      if (++id->ticks >= id->decimation && id->samples < STEP_SAMPLES) {
        id->ticks = 0U;
        id->step[id->samples++] = st->current.d;
      }
      break;
    case PHASE_DRAG:
      if (!isnan(st->sensor_angle)) {
        float error = pbl_foc_wrap(st->angle - st->sensor_angle);

        id->offset_sin += sinf(error);
        id->offset_cos += cosf(error);
      }
      if (st->hall != id->hall && id->transitions < HALL_RECORDS) {
        id->hall_log[id->transitions++] =
            (struct transition){.from = id->hall, .to = st->hall, .angle = st->angle};
      }
      id->hall = st->hall;
      break;
    case PHASE_SPIN:
    case PHASE_COAST: {
      // Over each window: the velocity from the counts it went through, unbiased by any lag,
      // at its middle, with the integral of the velocity there from the counts too. A window
      // ends after enough counts, so a coarse sensor gives the exact time of its steps, or
      // after long enough, for the samples near rest
      int32_t moved = st->position - id->last_position;
      float window;
      float w;
      float we;
      float t;
      float x;
      float v;
      float i;

      id->emf += st->voltage.q - id->resistance * st->current.q;
      id->current_sum_window += st->current.q;
      if (++id->fit_ticks < id->fit_period && (uint32_t)abs(moved) < id->fit_counts) {
        break;
      }
      window = id->period * (float)id->fit_ticks;

      w = (float)(st->position - id->last_position) / (window * id->counts_per_radian);
      we = w * (float)id->pole_pairs;
      x = ((float)(st->position - id->origin) - 0.5f * (float)(st->position - id->last_position)) /
          id->counts_per_radian;
      v = id->emf / (float)id->fit_ticks;
      i = id->current_sum_window / (float)id->fit_ticks;
      id->fit_ticks = 0U;
      id->time += window;
      t = id->time - 0.5f * window;
      id->last_position = st->position;
      id->emf = 0.0f;
      id->current_sum_window = 0.0f;

      if (id->phase == PHASE_SPIN) {
        id->n += 1.0f;
        id->st += t;
        id->stt += t * t;
        id->sx += x;
        id->stx += t * x;
        id->sy += w;
        id->sty += t * w;
        id->emf_vw += v * we;
        id->current_sum += i;
        id->emf_ww += we * we;
        // On the tracked velocity, as a window of a coarse sensor is too noisy
        id->spun = fabsf(st->velocity) >= id->max_velocity * id->counts_per_radian;
      } else {
        id->cn += 1.0f;
        id->cx += x;
        id->cxx += x * x;
        id->cy += w;
        id->cxy += x * w;
        id->spun = fabsf(w) < 0.2f * id->start_velocity;
      }
      break;
    }
    default:
      break;
  }
}

static void prv_phase(struct ident *id, enum phase phase) {
  unsigned int key = pbl_motor_lock();
  id->phase = phase;
  pbl_motor_unlock(key);
}

static float prv_average(struct ident *id, uint32_t ms) {
  float average;

  unsigned int key = pbl_motor_lock();
  id->sum = 0.0f;
  id->count = 0U;
  id->phase = PHASE_AVERAGE;
  pbl_motor_unlock(key);

  pbl_sleep_ms(ms);

  key = pbl_motor_lock();
  id->phase = PHASE_NONE;
  average = (id->count > 0U) ? id->sum / (float)id->count : 0.0f;
  pbl_motor_unlock(key);

  return average;
}

static bool prv_faulted(struct pbl_motor *motor) {
  struct pbl_motor_status st;

  pbl_motor_get_status(motor, &st);

  return st.fault != PBL_MOTOR_FAULT_NONE;
}

// A sensor may dither between two counts at rest, hence the count allowed
static void prv_wait_still(struct pbl_motor *motor) {
  struct pbl_motor_status st;
  int32_t last;

  pbl_motor_get_status(motor, &st);
  for (uint32_t ms = 0U; ms < STILL_TIMEOUT_MS; ms += STILL_CHECK_MS) {
    last = st.position;
    pbl_sleep_ms(STILL_CHECK_MS);
    pbl_motor_get_status(motor, &st);
    if (abs(st.position - last) <= 1) {
      return;
    }
  }

  PBL_LOG_WRN("Rotor still moving");
}

// The voltages holding half the test current and the test current, at rest
static int prv_resistance(struct ident *id, const struct pbl_motor_identify_config *cfg,
                          const struct pbl_motor_params *p, float *v1, float *i1, float *v2,
                          float *i2) {
  const float vmax = p->vbus / SQRT3;
  const float dv = 0.002f * p->vbus;
  bool half = false;

  for (float v = dv; v <= vmax; v += dv) {
    float i;

    pbl_motor_set_voltage(id->motor, v, 0.0f);
    pbl_sleep_ms(10U);
    i = prv_average(id, 10U);
    if (prv_faulted(id->motor)) {
      return -EFAULT;
    }

    if (!half && i >= 0.5f * cfg->current) {
      *v1 = v;
      *i1 = i;
      half = true;
    }
    if (i >= cfg->current) {
      *v2 = v;
      *i2 = i;
      if (!half || *i2 - *i1 < 0.1f * cfg->current) {
        // Too coarse for two points: from zero
        *v1 = 0.0f;
        *i1 = 0.0f;
      }
      return 0;
    }
  }

  return -EIO;
}

// Mean of samples, and their standard deviation
static float prv_mean(const float *x, uint32_t num, float *deviation) {
  float sum = 0.0f;
  float squares = 0.0f;

  for (uint32_t k = 0U; k < num; k++) {
    sum += x[k];
  }
  sum /= (float)num;

  for (uint32_t k = 0U; k < num; k++) {
    squares += (x[k] - sum) * (x[k] - sum);
  }
  *deviation = sqrtf(squares / (float)num);

  return sum;
}

// The time constant of the d current after a step from v1 to v2, in seconds, from the area
// between the response and its final value, which averages the noise of the samples out
static int prv_time_constant(struct ident *id, float v1, float i1, float v2, float *tau) {
  const uint32_t tail = STEP_SAMPLES / 8U;

  for (uint32_t decimation = 1U; decimation <= MAX_DECIMATION; decimation *= 4U) {
    float dt = (float)decimation * id->period;
    float final;
    float half;
    float end;
    float middle;
    float deviation;
    float unused;
    float area;

    pbl_motor_set_voltage(id->motor, v1, 0.0f);
    pbl_sleep_ms(50U);

    unsigned int key = pbl_motor_lock();
    id->step_voltage = v2;
    id->decimation = decimation;
    id->ticks = 0U;
    id->samples = 0U;
    id->phase = PHASE_STEP;
    pbl_motor_unlock(key);

    (void)PBL_POLL_SLEEP_MS(id->samples >= STEP_SAMPLES, 1U, 2000U);
    prv_phase(id, PHASE_NONE);
    if (id->samples < STEP_SAMPLES) {
      return -EIO;
    }

    end = prv_mean(&id->step[STEP_SAMPLES - tail], tail, &deviation);
    middle = prv_mean(&id->step[STEP_SAMPLES / 2U], tail, &unused);

    // Settled by the middle: the start of the second half within 2 % of its end, or of the noise
    // of the two means
    if (fabsf(end - middle) >
        0.02f * fabsf(end - i1) + 3.0f * deviation * sqrtf(2.0f / (float)tail)) {
      continue;
    }
    final = prv_mean(&id->step[STEP_SAMPLES / 2U], STEP_SAMPLES / 2U, &unused);

    // Over the first half; sample k is (k + 1) * decimation periods in, the step applying a
    // period late
    area = 0.5f * ((final - i1) + (final - id->step[0])) * (dt - id->period);
    for (uint32_t k = 1U; k < STEP_SAMPLES / 2U; k++) {
      area += 0.5f * ((final - id->step[k - 1U]) + (final - id->step[k])) * dt;
    }

    // With the area left past the half, (final - i) * tau, from the current around it
    half = prv_mean(&id->step[STEP_SAMPLES / 2U - 4U], 8U, &unused);
    *tau = area / (half - i1);
    if (*tau > 0.0f) {
      return 0;
    }
  }

  return -EIO;
}

static float prv_angle_now(struct pbl_motor *motor) {
  struct pbl_motor_status st;

  pbl_motor_get_status(motor, &st);

  return st.angle;
}

// Speed the rotor up with a q current, from rest, then let it coast down
static int prv_spin(struct ident *id, const struct pbl_motor_identify_config *cfg,
                    struct pbl_motor *motor, float counts_per_turn, float current) {
  struct pbl_motor_params *p = &motor->params;

  pbl_motor_set_current(motor, 0.0f, 0.0f);
  prv_wait_still(motor);

  unsigned int key = pbl_motor_lock();
  memset(&id->fit_ticks, 0, sizeof(*id) - offsetof(struct ident, fit_ticks));
  id->counts_per_radian = counts_per_turn / TWO_PI;
  id->origin = motor->status.position;
  id->last_position = motor->status.position;
  id->pole_pairs = p->pole_pairs;
  id->max_velocity = cfg->max_velocity;
  // Windows of a millisecond at the top velocity, of 50 at most
  id->fit_counts = (uint32_t)fmaxf(1.0f, cfg->max_velocity * id->counts_per_radian / FIT_HZ);
  id->fit_period = (uint32_t)lroundf(0.05f / id->period);
  id->phase = PHASE_SPIN;
  pbl_motor_unlock(key);

  pbl_motor_set_current(motor, 0.0f, current);
  (void)PBL_POLL_SLEEP_MS(id->spun, 1U, SPIN_MAX_MS);

  // Then coasting down, with no current: friction alone slows it
  key = pbl_motor_lock();
  pbl_motor_set_current(motor, 0.0f, 0.0f);
  id->start_velocity = fabsf(motor->status.velocity) / id->counts_per_radian;
  id->origin = motor->status.position;
  id->spun = false;
  id->phase = PHASE_COAST;
  pbl_motor_unlock(key);

  (void)PBL_POLL_SLEEP_MS(id->spun, 1U, 2U * SPIN_MAX_MS);
  prv_phase(id, PHASE_NONE);

  return prv_faulted(motor) ? -EFAULT : 0;
}

// Drag the rotor a turn along the forced angle, at a signed electrical speed
static void prv_drag_turn(struct pbl_motor *motor, float speed) {
  pbl_motor_force_angle(motor, true, prv_angle_now(motor), speed);
  pbl_sleep_ms((uint32_t)(1000.0f * TWO_PI / fabsf(speed)));
  pbl_motor_force_angle(motor, true, prv_angle_now(motor), 0.0f);
}

// The Hall sectors in the order the forced angle met their states, and where sector 0 starts
static int prv_halls(const struct ident *id, struct pbl_motor_params *p, uint32_t forward) {
  int8_t sectors[8];
  float s = 0.0f;
  float c = 0.0f;
  int found = 0;

  memset(sectors, -1, sizeof(sectors));
  for (uint32_t n = 0U; n < forward && found < 6; n++) {
    uint8_t state = id->hall_log[n].to & 7U;

    if (sectors[state] < 0) {
      sectors[state] = (int8_t)found++;
    }
  }
  if (found != 6 || sectors[0] >= 0 || sectors[7] >= 0) {
    return -EIO;
  }

  for (uint32_t n = 0U; n < id->transitions; n++) {
    const struct transition *t = &id->hall_log[n];
    int8_t from = sectors[t->from & 7U];
    int8_t to = sectors[t->to & 7U];
    int8_t start;

    if (from < 0 || to < 0) {
      continue;
    }
    // The edge is where the higher sector of the two starts
    if (to == (from + 1) % 6) {
      start = to;
    } else if (from == (to + 1) % 6) {
      start = from;
    } else {
      continue;
    }
    s += sinf(t->angle - (float)start * PI_3);
    c += cosf(t->angle - (float)start * PI_3);
  }

  memcpy(p->hall_sectors, sectors, sizeof(sectors));
  p->hall_offset = atan2f(s, c);
  PBL_LOG_DBG("Hall sectors %d %d %d %d %d %d %d %d, offset %d mrad", sectors[0], sectors[1],
              sectors[2], sectors[3], sectors[4], sectors[5], sectors[6], sectors[7],
              (int)(p->hall_offset * 1000.0f));

  return 0;
}

// Counts per electrical turn, then the pole pairs from the counts per turn, or the other way
static int prv_encoder(int32_t counts, struct pbl_motor_params *p) {
  int32_t per_turn = abs(counts);

  if (per_turn < 4) {
    return -EIO;
  }

  if (p->encoder_counts != 0) {
    long pairs = lroundf((float)abs(p->encoder_counts) / (float)per_turn);

    if (pairs < 1 || pairs > 255) {
      return -EIO;
    }
    p->pole_pairs = (uint8_t)pairs;
    p->encoder_counts = (counts > 0) ? abs(p->encoder_counts) : -abs(p->encoder_counts);
  } else {
    p->encoder_counts = counts * (int32_t)p->pole_pairs;
  }

  return 0;
}

static int prv_run(struct ident *id, const struct pbl_motor_identify_config *cfg,
                   struct pbl_motor_params *p, struct pbl_motor_identify_result *result) {
  struct pbl_motor *motor = id->motor;
  const bool encoder = motor->config.encoder != nullptr;
  const bool hall = motor->config.hall != nullptr;
  struct pbl_motor_status st;
  float v1 = 0.0f;
  float i1 = 0.0f;
  float v2 = 0.0f;
  float i2 = 0.0f;
  float tau;
  float kt;
  float counts_per_turn;
  float det;
  float decay;
  float accel;
  int32_t start;
  uint32_t forward;
  int ret;

  // 1. Resistance, at rest on a forced angle
  prv_wait_still(motor);
  id->stage = "resistance";
  ret = pbl_motor_set_mode(motor, PBL_MOTOR_MODE_VOLTAGE);
  if (ret != 0) {
    return ret;
  }
  pbl_motor_set_voltage(motor, 0.0f, 0.0f);

  ret = prv_resistance(id, cfg, p, &v1, &i1, &v2, &i2);
  if (ret != 0) {
    return ret;
  }
  p->resistance = (v2 - v1) / (i2 - i1);
  id->resistance = p->resistance;

  // 2. Inductance
  id->stage = "inductance";
  ret = prv_time_constant(id, v1, i1, v2, &tau);
  if (ret != 0) {
    return ret;
  }
  p->inductance = p->resistance * tau;
  PBL_LOG_DBG("R %d mohm, L %d uH", (int)(p->resistance * 1e3f), (int)(p->inductance * 1e6f));

  // 3. Current loop
  p->current.kp = p->inductance * cfg->current_bandwidth;
  p->current.ki = p->resistance * cfg->current_bandwidth;
  pbl_motor_set_params(motor, p);

  // 4. Sensors: the rotor dragged by a d current along the forced angle
  id->stage = "sensors";
  ret = pbl_motor_set_mode(motor, PBL_MOTOR_MODE_CURRENT);
  if (ret != 0) {
    return ret;
  }
  pbl_motor_set_current(motor, cfg->current, 0.0f);
  pbl_sleep_ms(300U);

  pbl_motor_get_status(motor, &st);
  start = st.position;
  prv_drag_turn(motor, cfg->speed);
  pbl_motor_get_status(motor, &st);

  if (encoder) {
    ret = prv_encoder(st.position - start, p);
    if (ret != 0) {
      return ret;
    }
    p->encoder_offset = 0.0f;
    pbl_motor_set_params(motor, p);
  }

  unsigned int key = pbl_motor_lock();
  id->offset_sin = 0.0f;
  id->offset_cos = 0.0f;
  id->hall = st.hall;
  id->transitions = 0U;
  id->phase = PHASE_DRAG;
  pbl_motor_unlock(key);

  prv_drag_turn(motor, cfg->speed);
  forward = id->transitions;
  prv_drag_turn(motor, -cfg->speed);
  prv_phase(id, PHASE_NONE);

  if (encoder) {
    p->encoder_offset = atan2f(id->offset_sin, id->offset_cos);
  }
  PBL_LOG_DBG("%lu Hall transitions, %lu forward", (unsigned long)id->transitions,
              (unsigned long)forward);
  if (hall) {
    ret = prv_halls(id, p, forward);
    if (ret != 0) {
      return ret;
    }
  }
  if (prv_faulted(motor)) {
    return -EFAULT;
  }

  // 5. Mechanics: a q current on the sensors, from rest
  id->stage = "mechanics";
  pbl_motor_set_current(motor, 0.0f, 0.0f);
  pbl_motor_set_params(motor, p);
  pbl_motor_force_angle(motor, false, 0.0f, 0.0f);
  pbl_sleep_ms(300U);

  counts_per_turn = encoder ? (float)abs(p->encoder_counts) : 6.0f * (float)p->pole_pairs;

  // Speeding up for long enough to fit: halving the current until it takes enough windows
  for (float current = cfg->current; current >= cfg->current / 16.0f; current /= 2.0f) {
    ret = prv_spin(id, cfg, motor, counts_per_turn, current);
    PBL_LOG_DBG("Spun at %d mA: %d windows, to %d rad/s", (int)(current * 1e3f), (int)id->n,
                (int)id->start_velocity);
    if (ret != 0 || id->n >= SPIN_MIN_WINDOWS) {
      break;
    }
  }
  if (ret != 0) {
    return ret;
  }

  if (prv_faulted(motor)) {
    return -EFAULT;
  }

  // Coasting, w = w0 - (b / J) * integral of w
  det = id->cn * id->cxx - id->cx * id->cx;
  decay = (det > 0.0f) ? -(id->cn * id->cxy - id->cx * id->cy) / det : 0.0f;
  decay = fmaxf(decay, 0.0f);

  // Speeding up, w + (b / J) * integral of w = w0 + (kt * i / J) * t
  det = id->n * id->stt - id->st * id->st;
  if (det <= 0.0f || id->emf_ww <= 0.0f) {
    return -EIO;
  }
  accel = (id->n * (id->sty + decay * id->stx) - id->st * (id->sy + decay * id->sx)) / det;
  PBL_LOG_DBG("%d windows, decay %d/ks, accel %d rad/s2, start %d rad/s", (int)id->n,
              (int)(decay * 1000.0f), (int)accel, (int)id->start_velocity);
  if (accel <= 0.0f) {
    return -EIO;
  }

  result->flux_linkage = id->emf_vw / id->emf_ww;
  kt = 1.5f * (float)p->pole_pairs * result->flux_linkage;
  result->inertia = kt * (id->current_sum / id->n) / accel;
  result->friction = decay * result->inertia;
  result->encoder_counts_per_turn =
      encoder ? (float)abs(p->encoder_counts) / (float)p->pole_pairs : 0.0f;

  // 6. Velocity and position loops, in counts
  p->velocity.kp = cfg->velocity_bandwidth * result->inertia / (kt * id->counts_per_radian);
  p->velocity.ki = p->velocity.kp * cfg->velocity_bandwidth / 4.0f;
  p->position.kp = cfg->velocity_bandwidth / 4.0f;
  p->position.ki = 0.0f;

  return 0;
}

int pbl_motor_identify(struct pbl_motor *motor, const struct pbl_motor_identify_config *config,
                       struct pbl_motor_params *params, struct pbl_motor_identify_result *result) {
  struct pbl_motor_identify_result discard;
  struct pbl_motor_params p = *params;
  static struct ident id;
  int ret;

  memset(&id, 0, sizeof(id));
  id.motor = motor;

  p.current_limit = fmaxf(p.current_limit, config->current);
  pbl_motor_set_params(motor, &p);
  pbl_motor_force_angle(motor, true, 0.0f, 0.0f);

  ret = pbl_motor_enable(motor);
  if (ret != 0) {
    return ret;
  }
  id.period = motor->period;
  pbl_motor_set_monitor(motor, prv_monitor, &id);

  ret = prv_run(&id, config, &p, (result != nullptr) ? result : &discard);
  if (ret != 0) {
    PBL_LOG_ERR("Failed in the %s test (%d), fault %d", id.stage, ret, (int)motor->status.fault);
  }

  pbl_motor_set_monitor(motor, nullptr, nullptr);
  (void)pbl_motor_disable(motor);
  pbl_motor_force_angle(motor, false, 0.0f, 0.0f);

  p.current_limit = params->current_limit;
  pbl_motor_set_params(motor, (ret == 0) ? &p : params);
  if (ret == 0) {
    *params = p;
  }

  return ret;
}
