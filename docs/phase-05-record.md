# Phase 5 record: second motor, sensor, 200 Hz loop and PID (in progress)

**Started:** 2026-09-26. **Firmware:** [`firmware/phase05_balance`](../firmware/phase05_balance).
**Learning log:** Phase 5 entries. **Status:** chassis assembled; the PID loop runs on the robot and
keeps it upright for the length of a run, but it does not settle — a slow large-amplitude rocking
remains. Kd tuning is unfinished and Ki has not been started.

## Objective
Run the IMU and tilt filter at a fixed 200 Hz rate with both motors and encoders available, then
close a PID loop on the assembled robot.

## Configuration (CubeMX)
| Item | Setting |
|------|---------|
| Clock | HSI 16 MHz, PLL M = 8, N = 168, P = 2: **168 MHz** SYSCLK; APB1 / 4 (timers 84 MHz), APB2 / 2 (timers 168 MHz) |
| PWM | TIM1 CH1/CH2 (PE9/PE11), PSC = 7, ARR = 999: 168 MHz / 8 / 1000 = **21 kHz** |
| Encoders | TIM3 (motor A, PB4/PB5) and TIM2 (motor B, PA15/PA1), mode TI12, ARR = 65535, input filter 10 |
| Control tick | TIM6, PSC = 8399, ARR = 49: 84 MHz / 8400 / 50 = **200 Hz**, update interrupt enabled |
| I2C1 | PB8/PB7, 400 kHz |
| USART2 | 115200 baud; `printf` float support enabled (newlib-nano) |
| IMU registers (set in `MPU_Init`) | `CONFIG` 0x1A = 3: gyro low-pass 41 Hz, 5.9 ms delay; `ACCEL_CONFIG2` 0x1D = 3: accel low-pass 44.8 Hz, 4.88 ms delay (MPU-6500 only); +/-250 deg/s, +/-2 g written explicitly. Each write is read back. |

## Implementation
- **Tick handling.** The TIM6 interrupt increments a counter; the main loop takes all pending ticks
  at once with interrupts briefly disabled. If more than one tick is pending, the extra ticks are
  counted as missed, and the filter integrates over the elapsed ticks (`dt = n x 5 ms`) rather than a
  fixed 5 ms.
- **Tilt filter.** Complementary filter with a time constant `tau = 0.75 s`, the same as the Phase 3
  filter (alpha = 0.98 at about 15 ms). `alpha = exp(-dt / tau)` is computed on every update, so the
  filter behaves the same at any loop period. The tilt axis is sensor X (`atan2(ay, az)`, gyro X not
  negated); see "Tilt axis on the chassis" below.
- **Calibration.** 2000 gyro samples at rest; the bias is averaged over the valid reads only, and
  calibration fails if fewer than 1900 succeed. A stillness check was added on 29 Nov (below).
- **PID.** `error = SETPOINT_DEG - angle`; `PID = Kp x error + I - Kd x rate`, with the derivative
  taken on the measured gyro rate rather than on the error, so a setpoint change cannot produce a
  derivative spike. The integral is clamped to +/-300 counts and the output to +/-999 counts before
  the cast to `int16_t`. `CONTROL_SIGN` multiplies the result and is the single constant that sets
  the loop polarity.
- **Arming and fall cut-out.** B1 (PA0) arms and disarms on a rising edge with a 300 ms lockout
  against contact bounce. Arming is refused unless the angle is within `ARM_WINDOW_DEG` (5 deg) of
  the setpoint. Exceeding `FALL_LIMIT_DEG` (45 deg) disarms and latches: the motors stay stopped
  until B1 is pressed again. Green LED (PD12) = armed, red (PD14) = beyond the fall limit, orange
  (PD13) = calibrating.
- **Failure handling.** IMU not found, calibration failure, or 5 consecutive failed reads: motor
  driver to standby, reason printed, red LED blinks. `Error_Handler` and `HardFault_Handler` set the
  driver to standby first.
- **Output.** `time_ms,angle_deg,rate_dps,out_pwm,armed` about every 100 ms; once per second a
  statistics line `#S,ticks_total,ticks_missed,work_max_us,loop_max_us,imu_read_errors`, timed with
  the DWT cycle counter. A boot line records the gains, setpoint, sign and integral limit, so a log
  identifies the firmware it was recorded with. The two periodic lines are scheduled half a
  telemetry period apart so they are not normally sent in the same pass.

## Verification
| Check | Method | Status |
|-------|--------|--------|
| Firmware builds | CubeIDE from the repo path | built and flashed 29 Nov 2026 |
| Tick rate | `#S` tick totals against the PC clock: [`control/log_serial.py`](../control/log_serial.py) then [`control/loop_rate_check.py`](../control/loop_rate_check.py). The board's own `HAL_GetTick()` cannot be used: it runs from the same clock. | **199.89 Hz** over 64 s (-0.056 %), 23 Nov 2026 |
| Missed deadlines, execution time | `ticks_missed`, `work_max_us`, `loop_max_us` | **0 missed** in every run; IMU read + filter max **400 us**; longest pass **3221 us** of the 5000 us tick with motors driven and telemetry on; 0 IMU read errors |
| Tilt axis on the chassis | Tip the assembled robot about the axle and sideways, compare the two candidate axis mappings | sensor **X** confirmed, 28 Nov |
| Motor and encoder signs | Stepped open-loop test on the chassis, wheels watched by eye while the encoder counts are logged | `MOTOR_A_SIGN = +1`, `MOTOR_B_SIGN = -1` confirmed, 28 Nov |
| Control sign | Robot held, wheels clear, viewed along the axle | `CONTROL_SIGN = -1`, 29 Nov |
| Balance | Robot on the floor, tethered | **not achieved**: stays up, does not settle |

## Result: loop timing (23 Nov 2026)
Log: [`control/phase05-loop-rate.csv`](../control/phase05-loop-rate.csv) (USB power, IMU and FTDI connected,
no motors). The first 4.8 s of the file are from the previous boot; the board was reset at
4.85 s (PC time), and the line `# WHO_AM_I=0x70 gyro_bias=-324.8 LSB (2000 valid) tau=0.75 s`
follows.

| Quantity | Value |
|----------|-------|
| Tick rate against the PC clock | 199.89 Hz over 64 s (65 statistics lines): -0.056 % |
| Missed ticks | 0 |
| Longest IMU read + filter step | 400 us |
| Longest pass including UART output | 2432 us (budget 5000 us) |
| IMU read errors | 0 |
| Gyro X bias at rest | -324.8 LSB = -2.48 deg/s |
| Angle at rest, 28 s after calibration | mean 0.12 deg, SD 0.02 deg |
| Angle range during the hand tilts | -31.9 to +67.6 deg |

The -0.056 % rate error is the internal RC oscillator (HSI), which the board runs on; ST specifies
it to +/-1 % at 25 deg C.

With both motors driven and the five-column telemetry line, the longest pass rises to 3221 us
(`control/p4-kp40-kd0.8.csv`), still inside the 5000 us tick, with 0 missed ticks in every logged run.

## Tilt axis on the chassis (28 Nov 2026)
The axis that measures pitch about the wheel axle was identified by tipping the assembled robot
and logging two candidate mappings, rather than from the module's silkscreen. Both runs used gains of
0, so the motors were commanded 0 throughout.

| Build | Mapping | Angle range over the same set of hand tilts |
|---|---|---|
| X ([`control/p4-tilt-axes-x.csv`](../control/p4-tilt-axes-x.csv)) | `atan2(ay, az)`, gyro X | **-49.0 to +46.9 deg** for tips about the axle; about 0 for sideways tips |
| Y ([`control/p4-tilt-axes.csv`](../control/p4-tilt-axes.csv)) | `atan2(-ax, az)`, gyro Y | **-35.2 to +4.9 deg**: it read a sideways tip and almost nothing about the axle |

A Y-axis remap had been proposed from a photograph of the mounting and was wrong. The X mapping was
already in the code and was kept; only the comment in `tilt.c` changed. Reading the mounting off a
photograph is not a substitute for tipping the robot and logging it.

## Result: open-loop motor and encoder test on the chassis (28 Nov 2026)
Log: [`control/p4-motor-test.csv`](../control/p4-motor-test.csv), firmware `motor_test.c` enabled with
`MOTOR_TEST 1` (committed as 0). Each step is started with B1; the robot is held with the wheels
clear. Encoder counts are logged while the wheel direction is watched by eye, because an encoder
count alone shows only the product of the drive and encoder polarities.

| Step | Command | encA (cps) | encB (cps) |
|---|---|---|---|
| 1 | A +300 | +1208 (81 rpm) | 0 |
| 2 | A -300 | -1198 (-80 rpm) | 0 |
| 3 | B +300 | 0 | -1197 (-80 rpm) |
| 4 | B -300 | 0 | +1182 (79 rpm) |
| 5 | both +300 | +1199 | -1188 |
| 6 | both ramp 0..+400 | +1194 | -1184 |
| 7 | both +999 | +4235 (285 rpm) | -4227 (-284 rpm) |

Both wheels turned the same way by eye in step 5, which is what makes `MOTOR_A_SIGN = +1` with
`MOTOR_B_SIGN = -1` correct: encoder B counting negative for a positive command is the encoder's
polarity, not the motor's. Deadband from the step 6 ramp: **A starts turning at 60 counts, B at 50**.
Above the deadband the response is close to linear at about 4.4 counts/s per PWM count
(1105 cps at command 280, 1635 cps at command 400). No deadband compensation was added.

Full-power speed is flat across the 2 s of step 7 (4230-4240 cps), with no sign of supply sag.
Pack voltage measured with a DMM was 11.63 V before and after the test; that reading is a meter
observation and is not in the log.

## Result: setpoint (29 Nov 2026)
Log: [`control/p4-setpoint.csv`](../control/p4-setpoint.csv), disarmed, robot held by hand at the
point where it felt weightless. Over board time 15-41 s (260 samples): **mean -0.699 deg, median
-0.610 deg, SD 1.209 deg**, range -3.11 to +1.84. `SETPOINT_DEG` was set to **-0.7**.

The SD of 1.2 deg comes from holding the robot by hand (the angle SD at rest on 23 Nov was
0.02 deg), so this is a provisional value; it should be refined from the angle a run actually
settles at once the loop settles at all. The capture opens with a 113.7 kB block of corrupted bytes
(cause not identified) that ends in the intact boot line `# WHO_AM_I=0x70 gyro_bias=-295.3 LSB`.
The block is kept as recorded. Its NUL bytes make `grep` and git treat the file as binary, so a
plain text search can miss the boot line.

## Result: control sign (29 Nov 2026)
Log: [`control/p4-sign-kp40-neg.csv`](../control/p4-sign-kp40-neg.csv), Kp 40, Ki = Kd = 0,
`CONTROL_SIGN = -1`, setpoint 0. Over 433 armed samples the output follows `out = +40 x angle` with a
maximum residual of 0.20 counts, which is the printed resolution; this confirms the law and the sign
that the firmware actually ran.

The first attempt, with `CONTROL_SIGN = +1` on 28 Nov, was logged as `p4-sign-kp40.csv`, but that
log was never armed (560 rows, `armed` = 0 throughout), so it holds no closed-loop data. With +1 the
wheel tops were seen to drive away from the lean, which on the floor drives the robot over; that
observation was made by eye outside the logged session and no log records it. The correct behaviour
is the wheel tops moving toward the lean, so the base is driven under the centre of mass. The sign
was judged by watching the top edge of the wheels, not the bottom.

## Result: closed-loop runs, Kp and Kd (29 Nov 2026)
Robot on the floor, USB tethered, hand hovering. Neither of the two Kd logs contains a boot line
because the logger was started after the board had booted; the gains were instead recovered by
least-squares fit of `out = Kp x (angle - SP) + Kd x rate` over the armed samples, which returns the
`#define` values to within the printed resolution (residual RMS 0.1 counts in both files).

| Log | Gains (fitted) | Duration | angle mean | angle SD | angle range | rate mean |
|---|---|---|---|---|---|---|
| [`p4-kp40.csv`](../control/p4-kp40.csv) | Kp 40.00, Kd 0.000 | 31.3 s | -0.37 deg | 5.73 deg | -35.29 to +20.42 | **-5.40 deg/s** |
| [`p4-kp40-kd0.csv`](../control/p4-kp40-kd0.csv) | Kp 40.00, Kd -0.000 | 40.0 s | -0.60 deg | 5.04 deg | -16.78 to +13.28 | +0.09 deg/s |
| [`p4-kp40-kd0.8.csv`](../control/p4-kp40-kd0.8.csv) | Kp 40.00, Kd 0.800 | 36.1 s | -0.72 deg | 5.17 deg | -14.85 to +9.93 | -0.05 deg/s |

`p4-kp40.csv` was recorded with a bad calibration (boot line `gyro_bias=238.2 LSB`, against -324.8
measured at rest on 23 Nov). Its rate mean of -5.40 deg/s is the symptom: the robot stayed up for
the run, so its true mean turn rate was near zero. Against the -230.6 to -375.8 LSB that the other
X-axis boots read, a bias of +238.2 is 469-614 LSB too high, which reads 3.6-4.7 deg/s low at
131 LSB per deg/s. The sign and the order of magnitude agree; the rest of the offset is not
explained, since the true bias on the day is not known. The run is kept as the evidence for the
calibration guard, not as a tuning result.

In the two good-calibration runs the robot stayed up for the whole log but rocked continuously.
Raising Kd from 0 to 0.8 did not reduce the rocking: angle SD went from 5.04 to 5.17 deg. The output
never reached the +/-999 clamp in either run (largest magnitude 643 counts), so the loop was not
running out of authority.

**Analysis (calculated from the logs, not measured).** For an oscillation at frequency f the rate
amplitude is `2*pi*f` times the angle amplitude, so the derivative term's size relative to the
proportional term is `Kd * 2*pi*f / Kp`, independent of amplitude. The angle spectrum of
`p4-kp40-kd0.csv` is a broad hump over roughly 0.22-0.44 Hz rather than a single sharp peak (largest
component 2.97 deg at 0.374 Hz, second 2.78 deg at 0.274 Hz). At 0.3 Hz and Kp 40, Kd 0.8 gives a
derivative term worth 3.8 % of the proportional term, and Kd 2.0 would give 9.4 %. Against that, only
5.85 deg/s of the 19.12 deg/s rate RMS sits at the dominant frequency; the rest is broadband content
that the derivative term amplifies into the motors, with rate peaks of 85 deg/s.

This is a calculation, not a result: it says the planned Kd steps can do little against the observed
rocking, not what the rocking is. Three untested explanations remain open — an unstabilised wheel
position mode (angle-only PD stabilises two of the four states), accelerometer feedthrough (at
0.3 Hz the 0.75 s filter still takes about 60 % of the angle estimate from the accelerometer, which
reads horizontal acceleration as tilt), and the 60/50-count motor deadband, which the output sits
inside for 16-17 % of samples. Distinguishing them needs wheel travel in the telemetry, which the
current firmware does not log.

## Calibration guard (29 Nov 2026, implemented, not yet exercised)
Seven boots in the logs printed an X-axis `gyro_bias`: -324.8 (`phase05-loop-rate.csv`, 23 Nov),
-304.2 (`p4-tilt-axes-x.csv`), -230.6 (`p4-sign-kp40.csv`), -375.8 and -649.9 (the two boots in
`p4-sign-kp40-neg.csv`), -295.3 (`p4-setpoint.csv`) and +238.2 (`p4-kp40.csv`). Five fall between
-375.8 and -230.6 LSB. The other two are far outside that range, and both followed handling of the robot during the boot
(an accidental reset mid-run and a boot with the robot moving), so they are treated as calibrations
taken while moving. Averaging moving data puts the
motion into the bias, and the resulting angle error is roughly the bias error in deg/s times the
filter time constant, so a bias wrong by a few hundred LSB shifts the estimated angle by a few
degrees for the whole run. The robot then balances about a leaning position.

`Tilt_Calibrate` now accumulates the gyro sum and sum of squares in `double` and also records the
change in accelerometer angle across the 2 s window. The switch to `double` was made on the
assumption that a `float` sum of squares (about 1.8e8 at a -300 LSB bias) would lose the variance.
An offline check does not support that: 200 trials of 2000 simulated samples at biases of -650,
-300 and +238 LSB, with spreads of 0.05, 0.5 and 2.3 deg/s, give the same SD from `float` and
`double` accumulation to within 0.005 deg/s. The `double` accumulators are kept as margin; they cost
only boot time, since the Cortex-M4 FPU is single precision. It returns `HAL_BUSY`, leaving the bias at 0, if the gyro spread exceeds
`TILT_CAL_MAX_SD_DPS` (0.5 deg/s) or the accelerometer angle moves more than `TILT_CAL_MAX_TILT_DEG`
(1 deg). `main.c` retries in a loop with the orange LED held on and prints the measured spread each
attempt; `HAL_ERROR` still halts. The boot line now carries the spread so that a log records how
still the robot was when it calibrated.

The gyro rate logged with the robot at rest has an SD of 0.05 deg/s (quietest 5 s of
`phase05-loop-rate.csv`), and hand-held at the balance point it has an SD of 2.28 deg/s
(`p4-setpoint.csv`, 15-41 s). The 0.5 deg/s threshold sits between the two, ten times the at-rest
spread. The 1 deg accelerometer threshold was chosen, not derived. The code builds clean with
`-Wall`, **but the guard has not yet been triggered on hardware**: every log in this commit
predates it (the boot lines that survive have the old format, without `sd=`). Testing it by
wobbling the robot during calibration is an open item.

## Corrections to earlier records
- The September note that "with `MOTOR_B_SIGN = -1`, both encoders counted up when both motors were
  commanded forward" does not match the chassis test: with both motors commanded +300, encoder A
  counts up and encoder B counts down (`p4-motor-test.csv`, step 5). The September test saved no
  readings, so the discrepancy cannot be traced; the logged chassis test supersedes it.
- `motors.c` carried a comment saying the signs were not verified on the chassis. They now are, and
  the comment has been updated.
- `docs/hardware-inventory.md` listed the bulk capacitor across VM as an open item. It is fitted
  (it was already in place for the Phase 4 re-run of 23 Nov) and has been moved to the resolved list.

## Not done yet
Kd and Ki tuning, setpoint refinement from a settled run, encoder telemetry, stable balance, push
recovery, demo GIF. Hardware: no power switch is fitted (the battery connector is the only way to cut
power), and the motor stall current has not been checked against the TB6612FNG limits.

Photo of the assembled robot: [`media/phase05-assembled-robot.jpg`](../media/phase05-assembled-robot.jpg).
