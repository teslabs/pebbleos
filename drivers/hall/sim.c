/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <math.h>

#include <pbl/drivers/hall/sim.h>
#include <pbl/drivers/inverter/sim.h>

static const uint8_t s_states[6] = {1U, 3U, 2U, 6U, 4U, 5U};

static int prv_get_state(const struct pbl_hall *hall) {
  struct pbl_inverter_sim_motor motor;
  double angle;
  double sector;

  pbl_inverter_sim_get_motor(&motor);
  angle = pbl_inverter_sim_get_angle() * motor.pole_pairs - motor.hall_offset;
  sector = floor(angle / (M_PI / 3.0));

  return s_states[(int)(sector - 6.0 * floor(sector / 6.0))];
}

static const struct pbl_hall_ops s_ops = {
  .get_state = prv_get_state,
};

PBL_HALL_STATE_DEFINE(pbl_hall_sim);
const struct pbl_hall pbl_hall_sim = PBL_HALL_INIT(pbl_hall_sim, "hall-sim", nullptr, &s_ops);
PBL_DEVICE_REGISTER(pbl_hall_sim, &pbl_hall_sim.dev);
