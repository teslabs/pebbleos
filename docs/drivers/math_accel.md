# Math accelerator

A math accelerator computes mathematical functions in hardware, in fewer
cycles than the CPU takes. A request names an operation, the formats of its
arguments and of its results, and the number of elements: one call computes
one value or a whole vector.

| Operation | Arguments | Results |
| --- | --- | --- |
| `PBL_MATH_ACCEL_OP_SIN_COS` | angle | sine, cosine |
| `PBL_MATH_ACCEL_OP_POLAR` | x, y | angle, magnitude |

Arguments and results are `float` (`PBL_MATH_ACCEL_FMT_F32`) or fixed point
with 31 fractional bits (`PBL_MATH_ACCEL_FMT_Q31`), chosen apart for the
arguments and for the results. Angles are in turns, where 1.0 is a full
circle; a fixed-point angle is turns × 2^32, so it wraps with the integer.
A result that overflows its format saturates.

Requests are usable from threads and from interrupt handlers: drivers make
each element safe from both, so a control loop in an interrupt shares the
accelerator with the threads it preempts.

Users include `include/pbl/drivers/math_accel.h`, where the accelerator is
opaque. Drivers include `include/pbl/drivers/math_accel/driver.h`, which adds
the accelerator structure, its operations and the class state and initializer
macros.

| | |
| --- | --- |
| Directory | `drivers/math_accel` |
| Headers | `pbl/drivers/math_accel.h`, `pbl/drivers/math_accel/driver.h` |
| Kconfig | `CONFIG_MATH_ACCEL`, enabled by the application |
| Role | `MATH_ACCEL` |
| Sample | {doc}`../samples/drivers/math_accel` |
| API | {apidoc}`API reference <drivers_math_accel>` |

