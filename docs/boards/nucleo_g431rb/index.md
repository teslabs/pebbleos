# STMicroelectronics NUCLEO-G431RB (nucleo_g431rb)

## Overview

:::{div} board-card

:Board: `nucleo_g431rb`
:SoC: ST STM32G431
:::

The NUCLEO-G431RB is the ST Nucleo-64 board for the STM32G431.

## Hardware

- **SoC**: ST STM32G431RBT6, with an Arm Cortex-M4 with single-precision FPU
  running at up to 170 MHz, 128 KiB flash and 32 KiB RAM
- **Clocks**: 24 MHz and 32.768 kHz crystals
- **Buttons**: a user button, B1, as the select button, and a reset button
- **LEDs**: a green user LED, LD2, the status LED, which D13 of the Arduino
  connector shares
- **Debug**: ST-LINK/V3E, with a virtual COM port on USART2, PA2 (TX) and PA3
  (RX), which also powers the board
- **Connectors**: Arduino Uno V3 and ST morpho

## Add-ons

### STMicroelectronics X-NUCLEO-IHM07M1

[`x_nucleo_ihm07m1`](../../addons/x_nucleo_ihm07m1/index.md), on the ST morpho
connectors: TIM1 switches the bridge on PA8, PA9 and PA10, PC10, PC11 and PC12
enable its phases, ADC1 measures their currents on PA1, PB1 and PB0, and the
Hall sensors of the motor, on J3, reach PA15, PB3 and PB10.

### STMicroelectronics X-NUCLEO-IHM16M1

[`x_nucleo_ihm16m1`](../../addons/x_nucleo_ihm16m1/index.md), on the ST morpho
connectors: TIM1 switches the bridge on PA8, PA9 and PA10, PB13, PB14 and PB15
enable its phases, ADC1 measures their currents on PA1, PB1 and PB0, and the
Hall sensors of the motor, on J1, reach PA15, PB3 and PB10.

## Flashing

The board embeds an ST-LINK, through which the `openocd` runner flashes it.
