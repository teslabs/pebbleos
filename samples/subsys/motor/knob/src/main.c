/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <math.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include <pbl/drivers/hall.h>
#include <pbl/drivers/inverter.h>
#include <pbl/input/input.h>
#include <pbl/kernel/delay.h>
#include <pbl/kernel/time.h>
#include <pbl/motor/identify.h>
#include <pbl/motor/motor.h>

#define PI 3.14159265f

// The supply the bridge is given, which the add-on cannot tell yet
#define VBUS_V 48.0f

// The knob, in millivolts: its middle stops the motor, its ends run it at the top speed either
// way, past a dead band around the middle
#define KNOB_MV      3300
#define DEAD_BAND_MV 100
#define TOP_TURNS    30.0f
#define ACCEL_TURNS  50.0f

#define REPORT_MS 500U

static struct pbl_motor_params s_params = {
  .pole_pairs = 4U,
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

// What the input events leave for the main thread
static atomic_int_least32_t s_knob_mv = KNOB_MV / 2;
static atomic_uint s_presses;

static void prv_input(const struct pbl_input_event *evt, void *user_data) {
  if (evt->type == PBL_INPUT_EV_ABS && evt->code == PBL_INPUT_ABS_THROTTLE) {
    atomic_store(&s_knob_mv, evt->value);
  } else if (evt->type == PBL_INPUT_EV_KEY && evt->code == PBL_INPUT_KEY_SELECT && evt->value) {
    atomic_fetch_add(&s_presses, 1U);
  }
}

PBL_INPUT_CALLBACK_DEFINE(prv_input, NULL);

// The speed the knob sets, in turns per second
static float prv_target(void) {
  int32_t offset = atomic_load(&s_knob_mv) - KNOB_MV / 2;
  int32_t span = KNOB_MV / 2 - DEAD_BAND_MV;

  if (abs(offset) <= DEAD_BAND_MV) {
    return 0.0f;
  }
  offset += (offset > 0) ? -DEAD_BAND_MV : DEAD_BAND_MV;

  return TOP_TURNS * (float)offset / (float)span;
}

static int prv_start(void) {
  int ret = pbl_motor_enable(&s_motor);

  if (ret == 0) {
    ret = pbl_motor_set_mode(&s_motor, PBL_MOTOR_MODE_VELOCITY);
  }

  return ret;
}

int main(void) {
  const struct pbl_motor_config config = {
    .inverter = INVERTER,
    .hall = HALL,
  };
  struct pbl_motor_status st;
  unsigned int presses = 0U;
  bool running = false;
  float counts_per_turn;
  int32_t last = 0;
  uint64_t last_ms = pbl_uptime_ms();
  int ret;

  ret = pbl_motor_init(&s_motor, &config, &s_params);
  if (ret == 0) {
    ret = pbl_motor_identify(&s_motor, &s_identify, &s_params, NULL);
  }
  if (ret != 0) {
    printf("knob: identification failed (%d)\n", ret);
    return ret;
  }

  printf("knob: identified, %u pole pairs, %d mohm, %d uH\n", s_params.pole_pairs,
         (int)lroundf(s_params.resistance * 1e3f), (int)lroundf(s_params.inductance * 1e6f));

  counts_per_turn = 6.0f * (float)s_params.pole_pairs;
  s_params.velocity_limit = TOP_TURNS * counts_per_turn;
  s_params.acceleration = ACCEL_TURNS * counts_per_turn;
  pbl_motor_set_params(&s_motor, &s_params);

  printf("knob: press the button to start\n");

  for (;;) {
    float target = prv_target();
    uint64_t now_ms;

    pbl_sleep_ms(REPORT_MS);

    if (atomic_load(&s_presses) != presses) {
      presses = atomic_load(&s_presses);
      if (running) {
        (void)pbl_motor_disable(&s_motor);
        running = false;
        printf("knob: stopped\n");
      } else {
        ret = prv_start();
        running = (ret == 0);
        printf(running ? "knob: started\n" : "knob: start failed (%d)\n", ret);
      }
    }

    pbl_motor_get_status(&s_motor, &st);
    now_ms = pbl_uptime_ms();
    if (running && st.fault != PBL_MOTOR_FAULT_NONE) {
      (void)pbl_motor_disable(&s_motor);
      running = false;
      printf("knob: fault %d, stopped\n", (int)st.fault);
    }

    if (running) {
      pbl_motor_set_velocity(&s_motor, target * counts_per_turn);
      printf("knob: target %d mturn/s, actual %d mturn/s\n", (int)lroundf(target * 1000.0f),
             (int)lroundf((float)(st.position - last) * 1e6f /
                          (counts_per_turn * (float)(now_ms - last_ms))));
    }
    last = st.position;
    last_ms = now_ms;
  }

  return 0;
}
