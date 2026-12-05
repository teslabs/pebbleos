/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include <pbl/drivers/hall.h>
#include <pbl/drivers/inverter.h>
#include <pbl/drivers/qdec.h>
#include <pbl/kernel/delay.h>
#include <pbl/motor/identify.h>
#include <pbl/motor/motor.h>

#ifdef CONFIG_INVERTER_SIM
#include <pbl/drivers/inverter/sim.h>
#endif

#define PI 3.14159265f

// The supply the bridge is given, which the add-on cannot tell yet: it scales every voltage
// applied, so it has to be right. The simulated motor gives its own
#define VBUS_V 48.0f

// Limits in turns, as the counts of a turn are the encoder's, or six per electrical turn
#define VELOCITY_LIMIT_TURNS 5.0f
#define ACCELERATION_TURNS   20.0f

// What is known before: the counts per turn of the encoder, 1024 lines, or else the pole pairs,
// and the supply. The currents stay within what the shunts of the add-on read undistorted
static struct pbl_motor_params s_params = {
#ifdef CONFIG_QDEC_ENCODER
  .encoder_counts = 4096,
#else
  .pole_pairs = 4U,
#endif
  .vbus = VBUS_V,
  .current_limit = 1.0f,
  .current_trip = 1.5f,
  .tracking_bandwidth = 2.0f * PI * 100.0f,
};

static const struct pbl_motor_identify_config s_identify = {
  .current = 0.5f,
  .speed = 2.0f * PI * 2.0f,
  .max_velocity = 150.0f,
  .current_bandwidth = 2.0f * PI * 500.0f,
  .velocity_bandwidth = 2.0f * PI * 10.0f,
};

static struct pbl_motor s_motor;

static int prv_degrees(float rad) {
  return (int)lroundf(rad * 180.0f / PI);
}

#ifdef CONFIG_INVERTER_SIM
static bool prv_near(const char *what, float measured, float actual, float tolerance) {
  if (fabsf(measured - actual) <= tolerance * fabsf(actual)) {
    return true;
  }

  printf("motor: %s off: %d, simulated %d (thousandths)\n", what, (int)(measured * 1000.0f),
         (int)(actual * 1000.0f));
  return false;
}

static void prv_check(const struct pbl_motor_identify_result *r) {
  struct pbl_inverter_sim_motor sim;
  bool ok = true;

  pbl_inverter_sim_get_motor(&sim);
  ok &= prv_near("resistance", s_params.resistance, sim.resistance, 0.05f);
  ok &= prv_near("inductance", s_params.inductance, sim.inductance, 0.1f);
  ok &= prv_near("pole pairs", (float)s_params.pole_pairs, (float)sim.pole_pairs, 0.0f);
  ok &= prv_near("flux linkage", r->flux_linkage, sim.flux_linkage, 0.1f);
  ok &= prv_near("inertia", r->inertia, sim.inertia, 0.2f);
  // Where the sector of Hall state 1 starts, whichever sector is the first
  ok &= fabsf(pbl_foc_wrap(s_params.hall_offset + (float)s_params.hall_sectors[1] * PI / 3.0f -
                           sim.hall_offset)) < 5.0f * PI / 180.0f;
  ok &= prv_near("friction", r->friction, sim.friction, 0.2f);
  if (ok) {
    printf("motor: matches the simulated motor\n");
  }
}
#endif

// The velocity once settled, from how far the motor went in a second, in thousandths of a turn
static void prv_velocity(float turns, float counts_per_turn) {
  struct pbl_motor_status st;
  int32_t start;

  pbl_motor_set_velocity(&s_motor, turns * counts_per_turn);
  pbl_sleep_ms(500U);
  pbl_motor_get_status(&s_motor, &st);
  start = st.position;
  pbl_sleep_ms(1000U);
  pbl_motor_get_status(&s_motor, &st);
  printf("motor: velocity %d mturn/s: %d\n", (int)lroundf(turns * 1000.0f),
         (int)lroundf((float)(st.position - start) * 1000.0f / counts_per_turn));
}

int main(void) {
  const struct pbl_motor_config config = {
    .inverter = INVERTER,
    .hall = HALL,
#ifdef CONFIG_QDEC_ENCODER
    .encoder = ENCODER,
#endif
  };
  struct pbl_motor_identify_result r;
  struct pbl_motor_status st;
  float counts_per_turn;
  int32_t move;
  int32_t start;
  int ret;

#ifdef CONFIG_INVERTER_SIM
  {
    struct pbl_inverter_sim_motor sim;

    pbl_inverter_sim_get_motor(&sim);
    s_params.vbus = sim.vbus;
  }
#endif

  ret = pbl_motor_init(&s_motor, &config, &s_params);
  if (ret != 0) {
    printf("motor: init failed (%d)\n", ret);
    return ret;
  }

  ret = pbl_motor_identify(&s_motor, &s_identify, &s_params, &r);
  if (ret != 0) {
    printf("motor: identification failed (%d)\n", ret);
    return ret;
  }

  printf("motor: resistance %d mohm, inductance %d uH\n", (int)lroundf(s_params.resistance * 1e3f),
         (int)lroundf(s_params.inductance * 1e6f));
  printf("motor: %u pole pairs, encoder %d counts, offset %d degrees\n", s_params.pole_pairs,
         (int)s_params.encoder_counts, prv_degrees(s_params.encoder_offset));
  printf("motor: Hall offset %d degrees, flux linkage %d uVs\n", prv_degrees(s_params.hall_offset),
         (int)lroundf(r.flux_linkage * 1e6f));
  printf("motor: inertia %d g mm2, friction %d uNms\n", (int)lroundf(r.inertia * 1e9f),
         (int)lroundf(r.friction * 1e6f));
#ifdef CONFIG_INVERTER_SIM
  prv_check(&r);
#endif

  counts_per_turn = (s_params.encoder_counts != 0) ? (float)abs(s_params.encoder_counts)
                                                   : 6.0f * (float)s_params.pole_pairs;
  s_params.velocity_limit = VELOCITY_LIMIT_TURNS * counts_per_turn;
  s_params.acceleration = ACCELERATION_TURNS * counts_per_turn;
  pbl_motor_set_params(&s_motor, &s_params);

  ret = pbl_motor_enable(&s_motor);
  if (ret == 0) {
    ret = pbl_motor_set_mode(&s_motor, PBL_MOTOR_MODE_VELOCITY);
  }
  if (ret != 0) {
    printf("motor: start failed (%d)\n", ret);
    return ret;
  }

  prv_velocity(1.0f, counts_per_turn);
  prv_velocity(-2.0f, counts_per_turn);
  prv_velocity(0.0f, counts_per_turn);

  // Three turns along a profile
  (void)pbl_motor_set_mode(&s_motor, PBL_MOTOR_MODE_POSITION);
  pbl_motor_get_status(&s_motor, &st);
  start = st.position;
  move = (int32_t)lroundf(3.0f * counts_per_turn);
  pbl_motor_move(&s_motor, start + move);
  pbl_sleep_ms(2500U);
  pbl_motor_get_status(&s_motor, &st);
  printf("motor: moved 3 turns: off by %d counts\n", (int)abs(st.position - start - move));

  (void)pbl_motor_disable(&s_motor);
  if (st.fault != PBL_MOTOR_FAULT_NONE) {
    printf("motor: fault %d\n", (int)st.fault);
  }

  printf("Sample done\n");

  return 0;
}
