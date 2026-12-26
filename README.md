# Self-Balancing Robot (STM32F407): in development

Development of a two-wheeled self-balancing robot on an STM32F407 Discovery board.

**Current state:** IMU acquisition, tilt estimation (complementary and Kalman filters) and
motor and encoder bring-up are done and documented with logged data. The assembled robot balances
hands-off with its USB and serial cables attached (5 of 5 test runs); it has not run untethered yet.

**Plan:** untethered runs, then an LQR controller designed from a measured model of the robot,
compared with the hand-tuned controller under one written test protocol.

---

## Status

| Phase | Goal | State |
|-------|------|-------|
| 1 | Toolchain, LED output, button input (prove the flash/debug path) | ✅ done; button fault found and fixed 23 Nov |
| 2 | Read the IMU (I2C → MPU6500, raw data over UART) | ✅ done |
| 3 | Tilt estimation (complementary filter → Kalman), logged + plotted | ✅ done |
| 4 | Drive a motor (PWM + TB6612, read its encoder), open-loop verify; motor A only | ✅ done |
| 5 | Second motor + close the loop: PID on a fixed-rate timer tick; first balance | 🟡 balances hands-off with cables attached, 5 of 5 runs; untethered run, power switch and stall-current check open |
| 6 | LQR from a measured model; **comparison with the hand-tuned controller** | ⬜ not started |
| 7 | Document: report, plots, wiring diagram, demo GIF | ⬜ not started |

---

## Firmware

Each folder is a complete STM32CubeIDE project (STM32CubeMX 6.18.1, STM32Cube FW_F4 V1.28.3).

| Folder | Phase(s) | What the committed code does |
|--------|----------|------------------------------|
| [`firmware/phase01_blink`](firmware/phase01_blink) | 1 | Holding the user button (PA0) lights the green, orange and blue LEDs. The September version never configured PA0 or PD13 and lit nothing; fixed and tested 23 Nov ([record](docs/phase-01-record.md)). The first step of this phase, a 1 Hz blink, was replaced by this code. |
| [`firmware/phase02_imu`](firmware/phase02_imu) | 2 + 3 | Reads the IMU over I2C, runs a complementary filter and a 2-state Kalman filter, and streams `time, accel, gyro-only, complementary, kalman` as CSV over UART. Phase 3 was built inside the Phase 2 project. |
| [`firmware/phase04_motors`](firmware/phase04_motors) | 4 | 25 kHz PWM into a TB6612FNG, TIM3 hardware quadrature decoding. Forward/reverse test at 30 % duty printing `time_ms,dir,cmd,count,delta` about every 200 ms (the September version printed only the running count). |
| [`firmware/phase05_balance`](firmware/phase05_balance) | 5 (in progress) | 168 MHz clock, 21 kHz PWM on both motors, TIM2/TIM3 encoders, TIM6 200 Hz tick. MPU6500 driver, complementary filter (0.75 s), gyro calibration that retries if the robot moves. Feedback on angle, gyro rate, wheel speed and wheel travel; arm button; cut-outs for fall, wheel speed and travel; watchdog. Streams telemetry at 20 Hz and prints a 200 Hz recording of the last 20 s after disarming. `motor_test.c` is an open-loop motor/encoder test, off by default. |

## Hardware

Core: **STM32F407G-DISC1** (on-board ST-Link/V2 — no external programmer needed). The IMU
module was sold as an MPU6050; the chip reports the MPU6500's ID (`WHO_AM_I = 0x70`).
Full bill of materials and open items: [`docs/hardware-inventory.md`](docs/hardware-inventory.md).

## Toolchain

- **STM32CubeIDE 2.2.0 / STM32CubeMX 6.18.1** — firmware, HAL config, build, flash, SWD debug
- **Python** (numpy, matplotlib) — logging and plots; **python-control** planned for the Phase 6 LQR design
- **Overleaf / LaTeX** — planned for the final report

## Repo layout

```
docs/             phase records (what was built, measured and found), hardware inventory
firmware/         STM32CubeIDE projects (see the table above)
control/          logged runs, plots, analysis scripts (index: control/README.md)
media/            bench photos
LEARNING_LOG.md   dated log of what was done, learned and debugged, with corrections marked
```

## Results so far

**Phase 3: tilt estimation** ([record](docs/phase-03-record.md)). A complementary filter and a
2-state Kalman filter run side by side on the same IMU samples, logged with the accel-only and
gyro-only angles at 63-67 Hz (15-16 ms loop) during hand tilts of about +/-60 deg. The gyro-only angle
drifts, the accel angle is noisy, and the fused estimates follow the accel angle without the noise.
There is no independent angle reference, so this shows filter behaviour, not accuracy. An offline
replay of the logged inputs showed that both Kalman runs were recorded with `R_measure = 0.03`,
including the one saved as "R = 0.1"; run on identical inputs, R = 0.03 and R = 0.1 differ by a
median of 0.2-0.3 deg and mainly during large excursions.

**Phase 4: open-loop drive** ([record](docs/phase-04-record.md)). Motor A at 30 % duty, 25 kHz PWM:
a logged re-run (11.6 V, no load, 7 runs each way) gave +243.5 counts per interval forward
(SD 0.6) and -241.7 in reverse (SD 0.5), about 1200 and 1191 counts/s, with the count direction
following the command every time. The September figures (+245 / -244, read off the terminal) agree
within 1 %.

**Phase 5: balancing, cables attached** ([record](docs/phase-05-record.md)). 200 Hz loop, 0 missed
ticks. Angle-only PID never kept the robot up on its own; adding wheel-speed and wheel-travel
feedback did. Balance test at 11.6 V: 5 of 5 hands-off runs, each about 35 s, within about 11 cm of
the start. Longest logged run: 225 s. It recovered from 5 of 5 finger pushes in one direction; the
other direction is not logged yet. It still rocks slowly by about 1° and its heading drifts.

_(Step-response and disturbance-rejection plots, settling time, overshoot, control-loop rate and
the demo GIF land here as Phases 5–7 complete.)_

## Bench photos

| Phase 2 — raw IMU stream | Phase 4 — motor A encoder test | Phase 5 — two-motor wiring |
|---|---|---|
| ![Phase 2](media/phase02-imu-raw-stream.jpg) | ![Phase 4](media/phase04-motor-a-encoder-test.jpg) | ![Phase 5](media/phase05-two-motor-bench-wiring.jpg) |

Phase 5 — assembled robot:

![Phase 5 assembled](media/phase05-assembled-robot.jpg)
