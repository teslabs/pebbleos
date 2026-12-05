/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include "od.h"

#include <math.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <pbl/canopen/canopen.h>
#include <pbl/canopen/cia402.h>
#include <pbl/drivers/can.h>
#include <pbl/drivers/hall.h>
#include <pbl/drivers/inverter.h>
#include <pbl/drivers/qdec.h>
#include <pbl/kernel/delay.h>
#include <pbl/kernel/time.h>
#include <pbl/motor/identify.h>
#include <pbl/motor/motor.h>

#define NODE_ID 6U
#define BITRATE 500000U

#define PI 3.14159265f

// How often the main thread reports what the motor does, and over how many reports the
// velocity is taken from the counts gone through
#define REPORT_MS       10U
#define VELOCITY_WINDOW 5U

// Target reached: within this many counts, and counts per second
#define POSITION_WINDOW 10
#define VELOCITY_MARGIN 100

// Profile position: new set-point in the controlword, acknowledged in the statusword
#define CW_NEW_SETPOINT PBL_BIT(4)
#define SW_SETPOINT_ACK PBL_BIT(12)

enum identify_status {
  IDENTIFY_IDLE,
  IDENTIFY_RUNNING,
  IDENTIFY_DONE,
  IDENTIFY_FAILED,
};

static struct pbl_canopen s_co;
static struct pbl_cia402 s_drive;
static struct pbl_motor s_motor;
static struct pbl_motor_params s_params;

static atomic_bool s_identify;
static atomic_bool s_reload;
static atomic_bool s_identifying;
static atomic_bool s_quick_stop;
static atomic_int_least32_t s_velocity;

static const struct pbl_motor_identify_config s_identify_config = {
  .current = 0.5f,
  .speed = 2.0f * PI * 2.0f,
  .max_velocity = 150.0f,
  .current_bandwidth = 2.0f * PI * 500.0f,
  .velocity_bandwidth = 2.0f * PI * 10.0f,
};

static float prv_read_f32(uint16_t index) {
  float value = 0.0f;

  (void)pbl_canopen_od_read(&s_co, index, 0U, &value, sizeof(value));
  return value;
}

static int32_t prv_read_i32(uint16_t index) {
  int32_t value = 0;

  (void)pbl_canopen_od_read(&s_co, index, 0U, &value, sizeof(value));
  return value;
}

static uint32_t prv_read_u32(uint16_t index) {
  uint32_t value = 0U;

  (void)pbl_canopen_od_read(&s_co, index, 0U, &value, sizeof(value));
  return value;
}

static void prv_write_f32(uint16_t index, float value) {
  (void)pbl_canopen_od_write(&s_co, index, 0U, &value, sizeof(value));
}

// The motor parameters, from the object dictionary, with the profile of the drive
static void prv_load_params(void) {
  uint32_t sectors = prv_read_u32(OD_HALL_SECTORS);
  uint8_t pole_pairs = 0U;

  (void)pbl_canopen_od_read(&s_co, OD_POLE_PAIRS, 0U, &pole_pairs, sizeof(pole_pairs));

  s_params.pole_pairs = pole_pairs;
  s_params.encoder_counts = prv_read_i32(OD_ENCODER_COUNTS);
  s_params.encoder_offset = prv_read_f32(OD_ENCODER_OFFSET);
  for (int n = 0; n < 8; n++) {
    uint32_t nibble = (sectors >> (4 * n)) & 0xFU;

    s_params.hall_sectors[n] = (nibble > 5U) ? -1 : (int8_t)nibble;
  }
  s_params.hall_offset = prv_read_f32(OD_HALL_OFFSET);
  s_params.resistance = prv_read_f32(OD_RESISTANCE);
  s_params.inductance = prv_read_f32(OD_INDUCTANCE);
  s_params.current_limit = prv_read_f32(OD_CURRENT_LIMIT);
  s_params.current_trip = 2.5f * s_params.current_limit;
  s_params.velocity_limit = prv_read_f32(OD_VELOCITY_LIMIT);
  s_params.current.kp = prv_read_f32(OD_CURRENT_KP);
  s_params.current.ki = prv_read_f32(OD_CURRENT_KI);
  s_params.velocity.kp = prv_read_f32(OD_VELOCITY_KP);
  s_params.velocity.ki = prv_read_f32(OD_VELOCITY_KI);
  s_params.position.kp = prv_read_f32(OD_POSITION_KP);
  s_params.vbus = 24.0f;
  s_params.tracking_bandwidth = 2.0f * PI * 100.0f;

  // The profile, for the profile and quick stop ramps
  if (atomic_load(&s_quick_stop)) {
    s_params.acceleration = (float)prv_read_u32(OD_QUICK_STOP_DECELERATION);
  } else {
    float profile_velocity = (float)prv_read_u32(OD_PROFILE_VELOCITY);

    s_params.acceleration = (float)prv_read_u32(OD_PROFILE_ACCELERATION);
    if (profile_velocity > 0.0f) {
      s_params.velocity_limit = fminf(s_params.velocity_limit, profile_velocity);
    }
  }
}

static void prv_store_params(const struct pbl_motor_identify_result *r) {
  uint32_t sectors = 0U;
  uint8_t pole_pairs = s_params.pole_pairs;
  int32_t counts = s_params.encoder_counts;

  for (int n = 0; n < 8; n++) {
    uint32_t nibble = (s_params.hall_sectors[n] < 0) ? 0xFU : (uint32_t)s_params.hall_sectors[n];

    sectors |= nibble << (4 * n);
  }

  (void)pbl_canopen_od_write(&s_co, OD_POLE_PAIRS, 0U, &pole_pairs, sizeof(pole_pairs));
  (void)pbl_canopen_od_write(&s_co, OD_ENCODER_COUNTS, 0U, &counts, sizeof(counts));
  (void)pbl_canopen_od_write(&s_co, OD_HALL_SECTORS, 0U, &sectors, sizeof(sectors));
  prv_write_f32(OD_ENCODER_OFFSET, s_params.encoder_offset);
  prv_write_f32(OD_HALL_OFFSET, s_params.hall_offset);
  prv_write_f32(OD_RESISTANCE, s_params.resistance);
  prv_write_f32(OD_INDUCTANCE, s_params.inductance);
  prv_write_f32(OD_CURRENT_KP, s_params.current.kp);
  prv_write_f32(OD_CURRENT_KI, s_params.current.ki);
  prv_write_f32(OD_VELOCITY_KP, s_params.velocity.kp);
  prv_write_f32(OD_VELOCITY_KI, s_params.velocity.ki);
  prv_write_f32(OD_POSITION_KP, s_params.position.kp);
  prv_write_f32(OD_FLUX_LINKAGE, r->flux_linkage);
  prv_write_f32(OD_INERTIA, r->inertia);
  prv_write_f32(OD_FRICTION, r->friction);
}

static void prv_set_identify(enum identify_status status) {
  uint8_t value = (uint8_t)status;

  (void)pbl_canopen_od_write(&s_co, OD_IDENTIFY, 0U, &value, sizeof(value));
}

static void prv_identify(void) {
  struct pbl_motor_identify_result r;
  int ret;

  prv_set_identify(IDENTIFY_RUNNING);
  prv_load_params();
  ret = pbl_motor_identify(&s_motor, &s_identify_config, &s_params, &r);
  if (ret != 0) {
    printf("drive: identification failed (%d)\n", ret);
    prv_set_identify(IDENTIFY_FAILED);
    return;
  }

  prv_store_params(&r);
  printf("drive: identified, %u pole pairs, %d mohm, %d uH\n", s_params.pole_pairs,
         (int)lroundf(s_params.resistance * 1e3f), (int)lroundf(s_params.inductance * 1e6f));
  prv_set_identify(IDENTIFY_DONE);
}

// The targets of the mode, applied to the motor
static void prv_follow(enum pbl_cia402_mode mode) {
  int32_t target;
  int16_t torque = 0;

  switch (mode) {
    case PBL_CIA402_MODE_PROFILE_VELOCITY:
    case PBL_CIA402_MODE_CYCLIC_VELOCITY:
      pbl_motor_set_velocity(&s_motor, (float)prv_read_i32(OD_TARGET_VELOCITY));
      break;
    case PBL_CIA402_MODE_CYCLIC_POSITION:
      target = prv_read_i32(OD_TARGET_POSITION);
      pbl_motor_set_position(&s_motor, target);
      break;
    case PBL_CIA402_MODE_CYCLIC_TORQUE:
      (void)pbl_canopen_od_read(&s_co, OD_TARGET_TORQUE, 0U, &torque, sizeof(torque));
      pbl_motor_set_current(&s_motor, 0.0f, (float)torque * s_params.current_limit / 1000.0f);
      break;
    default:
      break;
  }
}

static int prv_motor_mode(enum pbl_cia402_mode mode) {
  switch (mode) {
    case PBL_CIA402_MODE_PROFILE_POSITION:
    case PBL_CIA402_MODE_CYCLIC_POSITION:
      return pbl_motor_set_mode(&s_motor, PBL_MOTOR_MODE_POSITION);
    case PBL_CIA402_MODE_PROFILE_VELOCITY:
    case PBL_CIA402_MODE_CYCLIC_VELOCITY:
      return pbl_motor_set_mode(&s_motor, PBL_MOTOR_MODE_VELOCITY);
    case PBL_CIA402_MODE_CYCLIC_TORQUE:
      pbl_motor_set_current(&s_motor, 0.0f, 0.0f);
      return pbl_motor_set_mode(&s_motor, PBL_MOTOR_MODE_CURRENT);
    default:
      return pbl_motor_set_mode(&s_motor, PBL_MOTOR_MODE_IDLE);
  }
}

// What the motor does, for the master: actual values, target reached, faults
static void prv_report(void) {
  struct pbl_motor_status st;
  enum pbl_cia402_mode mode = pbl_cia402_mode(&s_drive);
  int32_t velocity = atomic_load(&s_velocity);
  int16_t torque;
  bool reached = false;

  pbl_motor_get_status(&s_motor, &st);
  torque = (int16_t)lroundf(1000.0f * st.current.q / s_params.current_limit);

  (void)pbl_canopen_od_write(&s_co, OD_POSITION_ACTUAL_VALUE, 0U, &st.position,
                             sizeof(st.position));
  (void)pbl_canopen_od_write(&s_co, OD_VELOCITY_ACTUAL_VALUE, 0U, &velocity, sizeof(velocity));
  (void)pbl_canopen_od_write(&s_co, OD_TORQUE_ACTUAL_VALUE, 0U, &torque, sizeof(torque));

  switch (mode) {
    case PBL_CIA402_MODE_PROFILE_POSITION:
    case PBL_CIA402_MODE_CYCLIC_POSITION:
      reached = abs(prv_read_i32(OD_TARGET_POSITION) - st.position) <= POSITION_WINDOW &&
                abs(velocity) <= VELOCITY_MARGIN;
      break;
    case PBL_CIA402_MODE_PROFILE_VELOCITY:
    case PBL_CIA402_MODE_CYCLIC_VELOCITY:
      reached = abs(prv_read_i32(OD_TARGET_VELOCITY) - velocity) <= VELOCITY_MARGIN;
      break;
    default:
      break;
  }
  pbl_cia402_set_status(&s_drive, PBL_CIA402_SW_TARGET_REACHED,
                        reached ? PBL_CIA402_SW_TARGET_REACHED : 0U);

  if (atomic_load(&s_quick_stop) && abs(velocity) <= VELOCITY_MARGIN) {
    atomic_store(&s_quick_stop, false);
    atomic_store(&s_reload, true);
    pbl_cia402_quick_stop_done(&s_drive);
  }

  if (st.fault != PBL_MOTOR_FAULT_NONE && pbl_cia402_state(&s_drive) != PBL_CIA402_FAULT &&
      pbl_cia402_state(&s_drive) != PBL_CIA402_FAULT_REACTION_ACTIVE) {
    printf("drive: motor fault %d\n", (int)st.fault);
    (void)pbl_cia402_fault(&s_drive, (st.fault == PBL_MOTOR_FAULT_OVERCURRENT) ? 0x2310U : 0x7300U);
  }
}

static int prv_switch_on(struct pbl_cia402 *drive, void *arg) {
  if (atomic_load(&s_identifying)) {
    return -EBUSY;
  }

  printf("drive: power stage on\n");
  prv_load_params();
  pbl_motor_set_params(&s_motor, &s_params);
  return pbl_motor_enable(&s_motor);
}

static void prv_switch_off(struct pbl_cia402 *drive, void *arg) {
  printf("drive: power stage off\n");
  (void)pbl_motor_disable(&s_motor);
}

static int prv_enable(struct pbl_cia402 *drive, void *arg) {
  enum pbl_cia402_mode mode = pbl_cia402_mode(drive);
  int ret;

  printf("drive: enabled in mode %d\n", mode);
  ret = prv_motor_mode(mode);
  if (ret == 0) {
    prv_follow(mode);
  }
  return ret;
}

static void prv_disable(struct pbl_cia402 *drive, void *arg) {
  printf("drive: disabled\n");
  (void)pbl_motor_set_mode(&s_motor, PBL_MOTOR_MODE_IDLE);
}

// Down the quick stop ramp in velocity mode, and prv_report() tells the drive once it stands
static void prv_quick_stop(struct pbl_cia402 *drive, void *arg) {
  printf("drive: quick stop\n");
  atomic_store(&s_quick_stop, true);
  prv_load_params();
  pbl_motor_set_params(&s_motor, &s_params);
  (void)pbl_motor_set_mode(&s_motor, PBL_MOTOR_MODE_VELOCITY);
  pbl_motor_set_velocity(&s_motor, 0.0f);
}

static void prv_fault(struct pbl_cia402 *drive, uint16_t code, void *arg) {
  (void)pbl_motor_set_mode(&s_motor, PBL_MOTOR_MODE_IDLE);
  (void)pbl_motor_disable(&s_motor);
  pbl_cia402_fault_reaction_done(drive);
}

static int prv_set_mode(struct pbl_cia402 *drive, enum pbl_cia402_mode mode, void *arg) {
  printf("drive: mode %d\n", mode);
  if (pbl_cia402_state(drive) == PBL_CIA402_OPERATION_ENABLED) {
    return prv_motor_mode(mode);
  }
  return 0;
}

static const struct pbl_cia402_ops s_ops = {
  .switch_on = prv_switch_on,
  .switch_off = prv_switch_off,
  .enable = prv_enable,
  .disable = prv_disable,
  .quick_stop = prv_quick_stop,
  .fault = prv_fault,
  .set_mode = prv_set_mode,
};

static int prv_write(struct pbl_canopen *co, uint16_t index, uint8_t subindex, const void *data,
                     size_t len, void *arg) {
  enum pbl_cia402_mode mode = pbl_cia402_mode(&s_drive);
  bool enabled = pbl_cia402_state(&s_drive) == PBL_CIA402_OPERATION_ENABLED;

  if (index == OD_IDENTIFY) {
    uint8_t value = *(const uint8_t *)data;

    if (value == IDENTIFY_RUNNING) {
      if (pbl_cia402_state(&s_drive) != PBL_CIA402_SWITCH_ON_DISABLED ||
          atomic_load(&s_identifying)) {
        return -EBUSY;
      }
      atomic_store(&s_identifying, true);
      atomic_store(&s_identify, true);
    }
    return 0;
  }

  if (index >= OD_POLE_PAIRS && index <= OD_POSITION_KP) {
    atomic_store(&s_reload, true);
    return 0;
  }

  if (index == OD_PROFILE_VELOCITY || index == OD_PROFILE_ACCELERATION) {
    atomic_store(&s_reload, true);
    return 0;
  }

  if (!enabled) {
    return 0;
  }

  // Profile velocity follows a new target at once
  if (index == OD_TARGET_VELOCITY && mode == PBL_CIA402_MODE_PROFILE_VELOCITY) {
    int32_t target;

    memcpy(&target, data, sizeof(target));
    pbl_motor_set_velocity(&s_motor, (float)target);
  }

  // Profile position moves on the rising edge of the new set-point bit, and acknowledges it
  if (index == PBL_CIA402_CONTROLWORD && mode == PBL_CIA402_MODE_PROFILE_POSITION) {
    uint16_t cw;
    uint16_t old = 0U;

    memcpy(&cw, data, sizeof(cw));
    (void)pbl_canopen_od_read(co, PBL_CIA402_CONTROLWORD, 0U, &old, sizeof(old));
    if ((cw & CW_NEW_SETPOINT) != 0U && (old & CW_NEW_SETPOINT) == 0U) {
      // A new set-point is not reached yet
      pbl_motor_move(&s_motor, prv_read_i32(OD_TARGET_POSITION));
      pbl_cia402_set_status(&s_drive, SW_SETPOINT_ACK | PBL_CIA402_SW_TARGET_REACHED,
                            SW_SETPOINT_ACK);
    } else if ((cw & CW_NEW_SETPOINT) == 0U) {
      pbl_cia402_set_status(&s_drive, SW_SETPOINT_ACK, 0U);
    }
  }

  return 0;
}

// The cyclic synchronous modes: the targets the RPDOs applied, and the actual values the
// TPDOs sample
static void prv_sync(struct pbl_canopen *co, uint8_t counter, uint32_t cycles, void *arg) {
  enum pbl_cia402_mode mode = pbl_cia402_mode(&s_drive);

  if (pbl_cia402_state(&s_drive) == PBL_CIA402_OPERATION_ENABLED &&
      (mode == PBL_CIA402_MODE_CYCLIC_POSITION || mode == PBL_CIA402_MODE_CYCLIC_VELOCITY ||
       mode == PBL_CIA402_MODE_CYCLIC_TORQUE)) {
    prv_follow(mode);
  }
  prv_report();
}

static void prv_nmt(struct pbl_canopen *co, enum pbl_canopen_nmt_state state, void *arg) {
  printf("drive: NMT %02x\n", state);
}

static const struct pbl_canopen_callbacks s_cb = {
  .nmt = prv_nmt,
  .write = prv_write,
  .sync = prv_sync,
};

int main(void) {
  const struct pbl_canopen_config cfg = {
    .can = CAN_BUS,
    .od = &od,
    .node_id = NODE_ID,
    .bitrate = BITRATE,
    .cb = &s_cb,
  };
  const struct pbl_motor_config motor = {
    .inverter = INVERTER,
    .hall = HALL,
    .encoder = ENCODER,
  };
  int32_t positions[VELOCITY_WINDOW] = {0};
  uint64_t times[VELOCITY_WINDOW] = {0};
  uint32_t slot = 0U;
  int ret;

  ret = pbl_canopen_init(&s_co, &cfg);
  if (ret == 0) {
    ret = pbl_cia402_init(&s_drive, &s_co, &s_ops, nullptr);
  }
  if (ret == 0) {
    prv_load_params();
    ret = pbl_motor_init(&s_motor, &motor, &s_params);
  }
  if (ret == 0) {
    ret = pbl_canopen_start(&s_co);
  }
  if (ret != 0) {
    fprintf(stderr, "drive: start failed (%d)\n", ret);
    return ret;
  }

  printf("drive: node %u at %u bit/s\n", NODE_ID, BITRATE);

  for (;;) {
    struct pbl_motor_status st;
    uint64_t now;

    pbl_sleep_ms(REPORT_MS);

    if (atomic_exchange(&s_identify, false)) {
      prv_identify();
      atomic_store(&s_identifying, false);
    }

    if (atomic_exchange(&s_reload, false)) {
      prv_load_params();
      pbl_motor_set_params(&s_motor, &s_params);
    }

    // The velocity from the counts gone through, free of the ripple of the tracking
    pbl_motor_get_status(&s_motor, &st);
    now = pbl_uptime_us();
    if (times[slot] != 0U) {
      atomic_store(&s_velocity, (int32_t)(((int64_t)(st.position - positions[slot]) * 1000000) /
                                          (int64_t)(now - times[slot])));
    }
    positions[slot] = st.position;
    times[slot] = now;
    slot = (slot + 1U) % VELOCITY_WINDOW;

    prv_report();
  }

  return 0;
}
