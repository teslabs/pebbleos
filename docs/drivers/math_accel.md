# Math accelerator

A math accelerator computes trigonometric functions on single-precision
floating-point numbers in hardware, in fewer cycles than the C library takes:
the sine and the cosine of an angle, and the angle of a vector. Angles are in
turns, where 1.0 is a full circle: the unit such hardware computes in, and
one in which an angle wraps at no cost.

The functions are usable from threads and from interrupt handlers: drivers
make each computation safe from both, so a control loop in an interrupt
shares the accelerator with the threads it preempts.

An angle takes any finite value, and only its fraction of a turn counts. The
angle of the null vector is 0. An infinity or a value that is not a number is
refused with `-EDOM`.

The class has no square root: a CPU with an accelerator has a floating-point
unit, whose own is faster than a call.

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

## Drivers

| Driver | Compatible | Kconfig |
| --- | --- | --- |
| GigaDevice GD32 TMU | `gd,gd32e507-tmu` | `CONFIG_MATH_ACCEL_GD32_TMU` |

The Trigonometric Math Unit computes one function at a time, in 7 clock
cycles, and has one set of registers: its driver writes, runs and reads an
operation with interrupts locked, which lasts tens of CPU cycles. The sine
and the cosine take a function each, and the angle of a vector two.
