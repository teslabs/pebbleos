# Math accelerator: Sines and angles

This sample computes the sine and the cosine of angles over four turns, and
of a few many turns away, with `pbl_math_accel_sin_cos()`, and the angle of
the vectors of a circle and of the null vector with `pbl_math_accel_atan2()`.
It compares each result with the one of the C library, prints the largest
difference, in parts per million, and checks that numbers that are not finite
are refused.

```{pebbleos-sample}
:path: samples/drivers/math_accel
:sources: src/main.c
:output:
```
