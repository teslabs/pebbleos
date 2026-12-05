# STMicroelectronics X-NUCLEO-IHM07M1 (x_nucleo_ihm07m1)

## Overview

:::{div} board-card

:Add-on: `x_nucleo_ihm07m1`
:Connector: ST morpho
:Inverter: L6230, three-phase, 8 to 48 V, 1.4 A
:::

The ST expansion board for three-phase brushless motors: an L6230 bridge,
whose phases it measures through a shunt each, for field-oriented control. It
plugs into the ST morpho connectors of Nucleo-64 boards, whose pins it takes
are set in the overlay of each board, no binding describing the connectors
yet.

## Hardware

- **Bridge**: ST L6230, with an input and an enable per phase
- **Current sense**: a 0.33 Ω shunt per phase, amplified by 1.53 around the
  middle of the ADC range
- **Feedback**: J3, for the Hall sensors or the encoder of the motor, with
  pull-ups, as Hall sensors for now; the bus voltage and the temperature on
  ADC channels, which no driver reads yet
