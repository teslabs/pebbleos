# Math accelerator: Sines, angles and cycles

This sample runs math accelerator requests in both formats: the sine and the
cosine of angles over four turns, and the angle and the magnitude of vectors
from tiny to full scale. It compares each result with the one of the C
library and prints the largest difference, in parts per million. It then
prints the CPU cycles an element takes, through the C library, through one
request per element, through one request for many, and, where the driver has
them, through its inline functions.

```{pebbleos-sample}
:path: samples/drivers/math_accel
:sources: src/main.c
:output:
```
