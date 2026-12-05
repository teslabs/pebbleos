/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <math.h>

#include <pbl/drivers/inverter/sim.h>
#include <pbl/drivers/qdec/sim.h>

static int32_t prv_get_count(const struct pbl_qdec *qdec) {
  struct pbl_inverter_sim_motor motor;
  double turns = pbl_inverter_sim_get_angle() / (2.0 * M_PI);

  pbl_inverter_sim_get_motor(&motor);

  return (int32_t)(uint32_t)(int64_t)floor(turns * motor.encoder_counts);
}

static const struct pbl_qdec_ops s_ops = {
  .get_count = prv_get_count,
};

PBL_QDEC_STATE_DEFINE(pbl_qdec_sim);
const struct pbl_qdec pbl_qdec_sim = PBL_QDEC_INIT(pbl_qdec_sim, "encoder-sim", nullptr, &s_ops);
PBL_DEVICE_REGISTER(pbl_qdec_sim, &pbl_qdec_sim.dev);
