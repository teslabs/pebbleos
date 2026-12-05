/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <stdint.h>
#include <stdlib.h>

#include <pbl/devicetree.h>
#include <pbl/drivers/input/adc_joystick.h>
#include <pbl/input/input.h>
#include <pbl/util/misc.h>

static void prv_poll(struct pbl_work *work) {
  struct pbl_input_adc_joystick_state *state =
      PBL_CONTAINER_OF(work, struct pbl_input_adc_joystick_state, poll.work);
  const struct pbl_input_adc_joystick *joy = state->joy;
  int32_t uv;
  int32_t value;
  int32_t lo;
  int32_t hi;

  if (pbl_adc_read(&joy->channel, &uv) == 0) {
    lo = (joy->range[0] < joy->range[1]) ? joy->range[0] : joy->range[1];
    hi = (joy->range[0] < joy->range[1]) ? joy->range[1] : joy->range[0];
    value = uv / 1000;
    value = (value < lo) ? lo : ((value > hi) ? hi : value);

    if (!state->reported || (uint32_t)abs(value - state->value) > joy->fuzz) {
      state->value = value;
      state->reported = true;
      pbl_input_report(PBL_INPUT_EV_ABS, joy->code, value, true);
    }
  }

  (void)pbl_delayed_work_schedule(&pbl_sys_workq, &state->poll, PBL_MSEC(joy->interval_ms));
}

int pbl_input_adc_joystick_init(const struct pbl_device *dev) {
  const struct pbl_input_adc_joystick *joy =
      PBL_CONTAINER_OF(dev, const struct pbl_input_adc_joystick, dev);

  joy->state->joy = joy;
  pbl_delayed_work_init(&joy->state->poll, prv_poll);
  (void)pbl_delayed_work_schedule(&pbl_sys_workq, &joy->state->poll, PBL_MSEC(joy->interval_ms));

  return 0;
}

#include PBL_DT_INSTANCES(adc_joystick)
