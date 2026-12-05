# STMicroelectronics X-NUCLEO-IHM16M1 (x_nucleo_ihm16m1)

## Overview

:::{div} board-card

:Add-on: `x_nucleo_ihm16m1`
:Connector: ST morpho
:Inverter: STSPIN830, three-phase, 7 to 45 V, 1.5 A rms
:::

The ST expansion board for three-phase brushless motors: an STSPIN830 bridge,
whose phases it measures through a shunt each, for field-oriented control. It
plugs into the ST morpho connectors of Nucleo-64 boards, whose pins it takes
are set in the overlay of each board, no binding describing the connectors
yet.

## Hardware

- **Bridge**: ST STSPIN830, its MODE pin low: an input and an enable per
  phase, and an EN/FAULT line that turns the bridge off on overcurrent or
  overheating, which no driver watches yet
- **Current sense**: a 0.33 Ω shunt per phase, amplified by 1.53 around
  1.56 V, which reads up to about 1 A undistorted; J5 and J6 closed, as they
  are by default, for three shunts
- **Feedback**: J1, for the Hall sensors or the encoder of the motor, pulled
  up to 3.3 V on the board, as Hall sensors for now; the bus voltage and the
  temperature on ADC channels, which no driver reads yet
