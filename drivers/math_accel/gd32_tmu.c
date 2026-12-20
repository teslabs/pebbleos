/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

#include <pbl/devicetree.h>
#include <pbl/drivers/clk.h>
#include <pbl/drivers/math_accel/gd32_tmu.h>
#include <pbl/kernel/compiler.h>
#include <pbl/kernel/irq.h>
#include <pbl/kernel/mmio.h>
#include <pbl/util/bits.h>
#include <pbl/util/misc.h>

#include <hardware/gd32_tmu.h>

// An operation takes 7 clock cycles, less than two reads of the register that tells it is over
#define BUSY_POLLS 16U

static const struct pbl_math_accel_gd32_tmu *prv_tmu(const struct pbl_math_accel *accel) {
  return PBL_CONTAINER_OF(accel, const struct pbl_math_accel_gd32_tmu, accel);
}

static PBL_ALWAYS_INLINE void prv_write(const struct pbl_math_accel_gd32_tmu *tmu, uint32_t offset,
                                        float f) {
  uint32_t val;

  memcpy(&val, &f, sizeof(val));
  pbl_writel(val, tmu->base + offset);
}

static PBL_ALWAYS_INLINE float prv_read(const struct pbl_math_accel_gd32_tmu *tmu,
                                        uint32_t offset) {
  uint32_t val = pbl_readl(tmu->base + offset);
  float f;

  memcpy(&f, &val, sizeof(f));

  return f;
}

// Runs a function on the inputs written. A result that underflows is zero, and one that
// overflows is the largest the function has where it saturates.
static PBL_ALWAYS_INLINE int prv_run(const struct pbl_math_accel_gd32_tmu *tmu, uint32_t mode,
                                     bool saturates, float *res) {
  uintptr_t ctl = tmu->base + GD32_TMU_CTL_OFFSET;
  uint32_t stat;

  pbl_writel(PBL_FIELD_PREP(TMU_CTL_MODE_MASK, mode) | TMU_CTL_TMUEN, ctl);

  for (uint32_t i = 0U; (pbl_readl(ctl) & TMU_CTL_TMUEN) != 0U; i++) {
    if (i == BUSY_POLLS) {
      return -EIO;
    }
  }

  stat = pbl_readl(tmu->base + GD32_TMU_STAT_OFFSET);
  if ((stat & TMU_STAT_OVRF) != 0U && !saturates) {
    return -ERANGE;
  }

  *res = (stat & TMU_STAT_UDRF) != 0U ? 0.0f : prv_read(tmu, GD32_TMU_DATA0_OFFSET);

  return 0;
}

static int prv_sin_cos(const struct pbl_math_accel *accel, float angle, float *sin, float *cos) {
  const struct pbl_math_accel_gd32_tmu *tmu = prv_tmu(accel);
  float s = 0.0f;
  float c = 0.0f;
  int ret = 0;

  // The fraction of a turn, within half a turn each way: exact, and all the unit is given
  angle -= rintf(angle);

  pbl_irq_lock();

  prv_write(tmu, GD32_TMU_IDATA0_OFFSET, angle);

  if (sin != nullptr) {
    ret = prv_run(tmu, TMU_CTL_MODE_SIN, false, &s);
  }

  if (ret == 0 && cos != nullptr) {
    ret = prv_run(tmu, TMU_CTL_MODE_COS, false, &c);
  }

  pbl_irq_unlock();

  if (ret != 0) {
    return ret;
  }

  if (sin != nullptr) {
    *sin = s;
  }

  if (cos != nullptr) {
    *cos = c;
  }

  return 0;
}

// The unit has the arc tangent of a ratio of at most one, an eighth of a turn, and an operation
// that reduces a vector to such a ratio and the turns its quadrant adds
static int prv_atan2(const struct pbl_math_accel *accel, float y, float x, float *angle) {
  const struct pbl_math_accel_gd32_tmu *tmu = prv_tmu(accel);
  float quadrant = 0.0f;
  float ratio = 0.0f;
  float atan = 0.0f;
  int ret;

  pbl_irq_lock();

  prv_write(tmu, GD32_TMU_IDATA0_OFFSET, x);
  prv_write(tmu, GD32_TMU_IDATA1_OFFSET, y);

  ret = prv_run(tmu, TMU_CTL_MODE_RATIO, false, &ratio);
  if (ret == 0) {
    quadrant = prv_read(tmu, GD32_TMU_DATA1_OFFSET);
    prv_write(tmu, GD32_TMU_IDATA0_OFFSET, ratio);

    // The ratio of a vector on a diagonal comes out a few bits over one
    ret = prv_run(tmu, TMU_CTL_MODE_ATAN, true, &atan);
  }

  pbl_irq_unlock();

  if (ret != 0) {
    return ret;
  }

  *angle = quadrant + atan;

  return 0;
}

int pbl_math_accel_gd32_tmu_init(const struct pbl_device *dev) {
  const struct pbl_math_accel_gd32_tmu *tmu =
      PBL_CONTAINER_OF(dev, const struct pbl_math_accel_gd32_tmu, accel.dev);

  return pbl_clk_enable(&tmu->clk);
}

const struct pbl_math_accel_ops pbl_math_accel_gd32_tmu_ops = {
  .sin_cos = prv_sin_cos,
  .atan2 = prv_atan2,
};

#include PBL_DT_INSTANCES(gd_gd32e507_tmu)
