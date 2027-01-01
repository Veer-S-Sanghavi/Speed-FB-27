# VD Wheel Speed — A3144 low-speed sensor update

## Changes
- PA0 is configured as input pull-up (ODR high), appropriate for the A3144
  open-collector output. An external 4.7k–10k resistor from OUT to 3.3 V is
  still recommended.
- TIM2 is configured for a 1 MHz counter based on the configured HCLK and
  APB1 prescaler, rather than assuming a fixed 72 MHz timer clock.
- A software overflow counter extends the 16-bit TIM2 counter, so intervals
  longer than 65.536 ms can be measured.
- Speed is calculated directly from the full pulse interval, avoiding the
  loss of low-speed resolution caused by integer-Hz frequency rounding.
- No-pulse timeout is 5 seconds rather than 2 overflows.
- A 2 ms minimum-edge interval rejects electrical noise.
- `Speed_getPulseCount()` is added as a debugger diagnostic. It increments
  on every detected falling edge, including the first edge.
- CAN ID, DLC and payload layout are unchanged.

## A3144 wiring
- Sensor GND to CH32 board GND (common ground is essential).
- Sensor VCC to the supply required by the exact A3144 device/module.
- Sensor OUT to PA0.
- External 4.7k–10k resistor from OUT to 3.3 V.
- Do not pull PA0 up to 5 V. Keep the CH32 input at 3.3 V logic.

A bare A3144 is an open-collector Hall switch. It pulls OUT LOW when the
correct magnetic pole/field activates it and releases the output otherwise.
The capture code detects the HIGH-to-LOW transition.

## Magnet movement test
- Move the magnet past the sensor repeatedly; do not leave it stationary.
- Start around 2 passes per second (one falling edge every 0.5 s).
- Then try 1 pass/second, then 1 pass every 2 seconds.
- At least two falling edges are needed to calculate speed: the first edge
  establishes a timestamp; the second gives the time interval.
- `Speed_getPulseCount()` should increment on every detected falling edge.
  Watch it in the debugger to confirm the first pulse is detected.
- If a magnet is held near the sensor, it creates only one transition, not
  a continuous pulse train. Speed cannot be calculated from a single edge.

## Calibration note
The original project calibration is preserved: 1277 mm wheel circumference
and 2 pulses per revolution. Confirm that the physical wheel/magnet setup
really produces two falling edges per wheel revolution. If it produces one,
change `PULSES_PER_REV` in `src/speed.c` to 1.

## Important
This source update has not been built with the user's exact PlatformIO
toolchain or tested on the physical board in this environment. Build and
bench-test before vehicle use. The VD BSP CAN bitrate remains 500 kbit/s;
the STM32/master and all other nodes must match it.


## CAN and debugger diagnostics update
- `Speed_Service()` was already called in the main loop; it remains there.
- `main.c` now exposes debugger-watch variables: `g_speed_pulse_count`,
  `g_speed_value_kmh`, `g_can_sync_count`, `g_can_tx_success_count`,
  `g_can_tx_no_mailbox_count`, `g_can_last_rx_id`, and
  `g_can_last_speed_sent`.
- The CAN RX ISR drains FIFO0 and explicitly checks for standard SYNC ID `0x000`
  before transmitting the wheel telemetry frame (ID `0x21`).
- A successful CAN transmit means a hardware mailbox was available and loaded;
  it does not by itself prove that another node acknowledged the frame.
- CAN remains configured for 500 kbit/s. The STM32/master and CAN monitor must
  use the same bitrate and send standard data frame ID `0x000` to trigger output.
- This update has not been built or tested on the physical board.

## Quick debugger test
1. Watch `g_speed_pulse_count` while moving the magnet past the sensor. It must
   increase. If it stays zero, the problem is before CAN (PA0/TIM2/sensor wiring).
2. Watch `g_can_sync_count`. It must increase when the master sends standard ID
   `0x000`. If it stays zero, check CAN wiring, termination, bitrate and filter.
3. Watch `g_can_tx_success_count`. It should increase after each accepted SYNC
   when a transmit mailbox is available.
4. The transmitted standard frame uses ID `0x21`, DLC 3: speed in byte 0, then
   wheel angle in bytes 1 and 2 (high byte first).
