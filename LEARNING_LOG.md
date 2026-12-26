# Learning Log

One dated entry per working session: what I did, what I learned (the concept, not just
the action), what broke and how I fixed it, and what I don't understand yet.

> **Note (30 Oct 2026).** The Phase 1–4 entries below were reformatted: the original file had
> broken Markdown escaping that rendered as literal backslashes on GitHub. The wording is
> unchanged except where an entry was checked against the committed code and the logged data
> in `control/` and found to be wrong or incomplete. Every such change is marked
> **Correction (30 Oct 2026)** and says what the evidence is.
>
> **Note (27 Dec 2026).** The commit hashes quoted below were updated to match the current repository
> history.

---

## 2026-09-12 — Phase 1: Toolchain + blink

**Did:** Installed STM32CubeMX + STM32CubeIDE 2.2.0. Created `phase01_blink` in CubeMX for the
STM32F407, set PD12 as GPIO_Output (label `LED_GREEN`), generated code, imported to CubeIDE.
Added `HAL_GPIO_TogglePin` + `HAL_Delay(500)` in the `while(1)` loop. Built and flashed over the
on-board ST-Link. Green LED blinks at 1 Hz. Added PA0 button input.

**Learned (the why):** Software controls hardware by writing bits to peripheral registers
(memory-mapped I/O) — HAL functions just wrap that. A GPIO output drives a pin to 3.3 V/0 V;
these LEDs are active-high. `HAL_Delay` is BLOCKING and runs off the 1 ms SysTick — it can't
drive a fixed-rate control loop, which is why Phase 5 needs a timer interrupt. Code must sit
between the `USER CODE` markers or CubeMX erases it on regeneration. The chip runs at 16 MHz
(internal HSI) by default, not its 168 MHz max.

**Broke / debugged:** ST-Link wouldn't connect: "No ST-LINK detected" → firmware upgrade
"GoToUsbLoader" error → "failed to connect to target". Fixed by switching the debugger to
**Connect under reset**. Lesson: flashing failures are almost always cable/port/connection
settings, not code.

**Open questions:** None recorded at the time.

**Commit:** No commit at the time. The project was first committed in `064ec9f` (2026-09-23),
together with the Phase 2 and Phase 4 firmware. The committed `main.c` is the final state of
this session. The 1 Hz toggle loop was replaced by button code and is not in the repo.
> **Correction (23 Nov 2026):** this entry used to say that holding B1 lights the green, orange
> and blue LEDs. That was read from the code, not tested. The committed project never configured
> PA0 (GPIOA clock off) or PD13. Flashed unchanged on 23 Nov, it lit **no LED** with B1 pressed or
> released. Fixed the same day: PA0 and PD13 added in CubeMX, code regenerated: green, orange and
> blue now on while B1 is held and off on release. See `docs/phase-01-record.md`.

---

## 2026-09-13 — Phase 2: IMU over I2C → UART

**Did:** Wired the IMU module to the STM32 over I2C (SCL = PB8, SDA = PB7, AD0 → GND for
address 0x68) and an FTDI adapter for serial out (PA2 → FTDI RX, common GND). Configured
I2C1 + USART2 (115200) in CubeMX. Wrote code to check `WHO_AM_I`, wake the sensor
(`PWR_MGMT_1 = 0`), read 6 accel + 6 gyro bytes, reassemble them into signed 16-bit values,
and stream them over UART to Tera Term. Verified live: flat sensor reads ~1 g on Z, and
values respond correctly to tilt and rotation. Photo of the live stream:
[`media/phase02-imu-raw-stream.jpg`](media/phase02-imu-raw-stream.jpg).

**Learned (the why):**
- I2C is a 2-wire master/slave bus (SDA data, SCL clock); devices have addresses (0x68) and
  register-based comms — you read/write numbered registers.
- HAL wants the address shifted left by 1 (`0x68 << 1`) because the bottom bit is the R/W flag.
- Each axis is 16 bits sent as two bytes, high byte first (big-endian) → rebuild with
  `(int16_t)((hi << 8) | lo)`. The `int16_t` cast makes it signed so tilt direction gives +/−.
- Accel gives absolute tilt (feels gravity) but is noisy; gyro is smooth but has a constant
  bias (~−2.6 °/s at rest) that would make an integrated angle drift. This is the reason
  Phase 3 needs sensor fusion.
- The F407 Discovery has no built-in USB-serial, so an FTDI adapter is needed to see UART.

**Broke / debugged:**
1. Build error "`huart2` undeclared / implicit `HAL_UART_Transmit`" → I hadn't enabled USART2
   in CubeMX, so the handle didn't exist. Rule learned: an undeclared `hX` handle = peripheral
   not enabled in CubeMX.
2. "MPU6050 NOT found (got 0x70)" → NOT a wiring fault. Reading the actual value showed the bus
   works and a chip answered. The module was sold as an MPU6050, but 0x70 is the MPU6500's
   `WHO_AM_I` value, not the MPU6050's 0x68. The registers used here are compatible, so I
   accept either value. Lesson: read the actual value, don't just react to "not found".
3. "found" printed but no data → I'd put the loop code between `END WHILE` and `BEGIN 3`
   (outside the `USER CODE` markers), so regenerating for USART2 wiped it. Moved it inside
   `BEGIN 3`/`END 3`. Rule: all my code goes between `USER CODE BEGIN/END` or it gets deleted
   on regenerate.

**Debugging method that worked:** the "found/NOT found" print isolates UART from I2C — if it
prints at all, UART works, so the problem is I2C or logic. Cut every problem in half.

**Open questions:** None recorded at the time.

**Commits:** `bb17cf3` and `6c1d6bd` (learning-log entries), `a8f19df` (README status).
Despite its message, `bb17cf3` contains only `LEARNING_LOG.md`. The `phase02_imu` firmware was
first committed in `064ec9f` (2026-09-23), and by then it already held the Phase 3 filter code,
so the raw-stream-only version of this program is not preserved as separate code.

---

## 2026-09-14 → 2026-09-15 — Phase 3: Tilt estimation

**Did:** Fused the IMU accel + gyro into one clean roll angle. Built a complementary filter,
then added a 2-state Kalman filter (angle + gyro bias). Logged accel / gyro-only /
complementary / Kalman over UART with a millisecond timestamp, and plotted them in Python
(`control/plot_tilt.py`). Tested with ±60° tilt sweeps and two `R_measure` settings.
The filter code lives in `firmware/phase02_imu/Core/Src/main.c` — Phase 3 was built inside
the Phase 2 project, not in a separate one.

**Learned (the why):**
- Accel = absolute angle (`atan2` of gravity) but noisy and fooled by motion; gyro = smooth
  rate that must be integrated, so it drifts. Fusion combines their strengths.
- Complementary filter: `angle = alpha*(angle + gyroRate*dt) + (1-alpha)*accelAngle` — a
  high-pass on the gyro + low-pass on the accel, one fixed weight (`alpha = 0.98`).
- Kalman filter: predict with the gyro (uncertainty grows), correct with the accel
  (uncertainty shrinks); the Kalman gain K is computed each step from the ratio of
  prediction vs measurement uncertainty. It also tracks the gyro bias as a live 2nd state.
- `R_measure` = how noisy the filter assumes the accel is: low R → follows the accel more
  closely, spikes included; high R → leans on the gyro and smooths the accel out.
- `atan2` cancels the sensor scale factor; `dt` comes from `HAL_GetTick()`; gyro bias is
  calibrated by averaging 2000 still samples at startup.

> **Correction (30 Oct 2026) — the R_measure claim.** This entry originally said that raising
> R from 0.03 to 0.1 "made the Kalman ignore a violent shake (accel spiked to 170–200 deg)".
> The logs do not support that as stated:
> - The accel angle can never exceed ±180°, because `atan2` wraps there. In both runs it
>   reached about ±179° during the shake. The 198.5° value came from the **Kalman estimate**
>   in the R = 0.03 run, which followed the accel through the wrap.
> - In the R = 0.1 run the Kalman estimate stayed within −65° to +55°. But that was a
>   **separate shake**, and the complementary filter, which R does not affect, also stayed
>   within −65° to +55° in the same run. So the second shake may simply have been milder.
>
> What the data shows: at R = 0.03 the Kalman filter followed a wrapped accel spike to
> 198.5°. Whether R = 0.1 would have rejected **that same** spike is not yet tested. A fair
> test replays one logged run through both R values offline. The accel angle and the
> gyro rate can both be recovered from the CSV columns.
>
> **Correction (23 Nov 2026) — the replay.** Done with `control/kalman_replay.py`:
> - Both runs were recorded with **R = 0.03**. Replaying each log with R = 0.03 reproduces its
>   logged Kalman column within 0.011°; with R = 0.1 the replay differs by 12° (the file named
>   "R = 0.1") and 32° (the R = 0.03 file). Most likely `R_measure` was edited but the board was
>   not re-flashed before the second run. So there never was an R = 0.1 run.
> - Run on the same input, R = 0.03 and R = 0.1 differ by a median of 0.2–0.3°. R = 0.1 is
>   slightly smoother and lags more. Neither rejects the 198.5° excursion: both follow it
>   (R = 0.1 peaks at 201°). Wrapping the innovation to ±180° does not remove it either,
>   because the accel angle is itself invalid there (sensor tipped past 90° about its other axis).
> - Details: `docs/phase-03-record.md`.

**Broke / debugged:**
1. Variable scope — declared loop variables inside the `if (who == ...)` block, so the while
   loop couldn't see them ("undeclared"). Fix: declare persistent vars at the top of
   `BEGIN 2`, before the `if`.
2. Plot showed only ~4 s for a 25 s run — the script assumed 100 Hz. Fix: log a real millis
   timestamp (`HAL_GetTick`) as CSV column 0 and use it for the time axis. The blocking UART
   print slows the loop.
   > **Correction (30 Oct 2026):** this line originally gave the real loop rate as
   > "~20–60 Hz". All four logged runs in `control/` show a 15–16 ms loop period, i.e.
   > **~62–67 Hz**.
3. Gyro sign.
   > **Correction (30 Oct 2026):** this item originally said the gyro sign was inverted
   > and was fixed by negating `gyroRate`. The committed code does **not** negate it:
   > `gyroRate = (gx - gxBias) / 131.0f`. The logs show what happened:
   > - In `control/(-ve gyrorate)tilt_log.csv` the gyro-only angle moves **opposite** to the
   >   accel angle (correlation of their changes: −0.92).
   > - In the three later runs, made with the committed code, they move **together**
   >   (+0.57 to +0.65).
   >
   > So the un-negated sign is the correct one for this mounting, and the negated version
   > was the run with the problem. Phase 5 must keep the sign as committed.

**Known issue (found 30 Oct 2026):** `kalAngle = roll;` runs before `roll` is seeded from the
accelerometer, so the Kalman angle starts at 0° rather than at the startup tilt and converges
from there. The comment in the code said otherwise; the comment has been corrected, and the
behaviour is unchanged so the code still matches the logged data.

**Open questions:** None recorded at the time.

**Result:** The fused estimates track ±60° tilt sweeps (accel range about ±65–70° in the
logs). The gyro-only angle visibly drifts while the fused angles stay with the accel. Plots
for each run are in `control/`.

**Commit:** `7acb09e` — CSV logs, plots and `plot_tilt.py`. The filter firmware itself was first
committed in `064ec9f` (2026-09-23), as part of `firmware/phase02_imu`.

---

## 2026-09-19 → 2026-09-23 — Phase 4: Open-loop motor drive + encoder feedback

**Did:** Configured TIM1_CH1 as 25 kHz PWM (PSC = 0, ARR = 999) and PE7/PE8/PE15 as
direction + standby GPIO, wired a JGA25-370 through a TB6612FNG on a barrel-jack battery pack,
and set TIM3 to quadrature encoder mode (TI12, PB4/PB5) to read wheel motion. Wrote a
`motorA(int)` helper mapping a signed command to direction pins + duty, and a labelled FWD/REV
test that samples the encoder every 200 ms *during* motion and prints over USART2/FTDI at
115200. Photo: [`media/phase04-motor-a-encoder-test.jpg`](media/phase04-motor-a-encoder-test.jpg).

PWM frequency check (verified 30 Oct 2026 from `phase04_motors.ioc`): HSI 16 MHz → PLL
(M = 8, N = 50, P = 4) → 25 MHz SYSCLK; APB2 ÷2 = 12.5 MHz, doubled for timers = 25 MHz;
25 MHz / (0 + 1) / (999 + 1) = **25 kHz**.

**Result:** +245 counts / 200 ms forward, −244 reverse, steady across 10 samples and symmetric
both ways (~1225 counts/s at 30 % duty). Commanded direction matches measured direction.
> **Correction (23 Nov 2026):** the firmware printed the running TIM3 count, not the change per
> 200 ms, so these figures were differences read off the terminal. The terminal output was not
> saved, so "steady" cannot be checked: the per-interval values and their spread are not
> available. Treat ±245 / 200 ms as approximate. The firmware now prints the per-interval change;
> a logged re-run is pending (`docs/phase-04-record.md`).

**Learned (the why):**
- An MCU pin sources ~20 mA; a motor draws hundreds. The H-bridge is the power stage — the MCU
  only supplies *intent* (direction bits + a duty cycle), never current.
- PWM sets speed because the motor's inductance and rotor inertia average the fast on/off
  waveform into a mean voltage. `duty = CCR / (ARR + 1)`; 25 kHz is above audible so the motor
  doesn't whine.
- TB6612 truth table: IN1/IN2 = 10 forward, 01 reverse, 00 coast, 11 brake; STBY low disables
  everything regardless of the inputs. STBY not being pulled high is the classic "nothing
  happens".
- Quadrature: two Hall channels 90° out of phase. Position is the edge count; *direction* is
  which channel leads. In timer encoder mode the hardware counts every edge with zero CPU
  cost — the loop just reads a register.
- Reading a 16-bit counter as `int16_t` gives signed rollover for free: 65535 reads as −1, so
  backwards motion is negative without any wraparound logic.
- Two mirrored motors need the sign fixed in *software*, not by swapping wires, so the whole
  codebase can rely on one "positive = robot moves forward" convention.

**Broke / debugged:**
- Missing `<stdio.h>`/`<string.h>` → implicit declaration of `sprintf`/`strlen`.
- Pasted loop code into the unprotected gap between `USER CODE END WHILE` and
  `USER CODE BEGIN 3`. It compiled, but CubeMX regeneration would silently delete it. All
  hand-written code lives between `BEGIN`/`END` markers — no exceptions.
- Deleted `main()`'s closing brace while pasting → "invalid storage class for function
  `MX_TIM1_Init`" and "expected declaration at end of input". A cascade of nonsense errors
  starting at a function *after* your edit usually means an unbalanced brace, not a problem
  in that function.
- Motor spun for a split second then stopped: inrush current tripping the supply. Isolated it
  by checking whether UART was still printing — it was, so the MCU hadn't browned out; the
  power path had cut out.
- Encoder appeared to creep by only +3..+6: blocking `HAL_Delay` made the loop print once per
  ~6.2 s, and forward and reverse cancelled almost exactly between prints. Fixed by sampling
  inside a for-loop during each motion phase. Lesson: if you only sample at the end of a
  motion, you measure the net result, not the motion.

**Open questions:** battery current rating; whether the bulk capacitor across VM/GND is fitted
and what exactly resolved the power dropout; counts per wheel revolution (to measure).

**Deferred to Phase 5 (by design):** TIM2 encoder mode (ARR must be 65535 — TIM2 is 32-bit on
the F407, unlike TIM3), motor B wiring, and the A/B sign convention. Adding a second motor and
closing a control loop in the same step means two failure sources at once.

**Commits:** `064ec9f` (firmware, docs; also the first commit of the Phase 1 and Phase 2
firmware) and `a777a7d` (README).

---

## 2026-09-26 → 2026-09-28 — Phase 5: Second motor + loop skeleton (in progress)

*Written up on 30 Oct 2026 from the project files, their timestamps and the bench photo; readings
that were not saved at the time are marked.*

**Did:**
- Created `phase05_balance` as a fresh CubeMX project (MCU selector, STM32Cube FW_F4 V1.28.3)
  so all Phase 5 peripherals are configured in one pass:
  - Clock: HSI 16 MHz → PLL (M = 8, N = 168, P = 2) → **168 MHz** SYSCLK; APB1 ÷4 (timers
    84 MHz), APB2 ÷2 (timers 168 MHz).
  - TIM1 CH1/CH2 PWM, PSC = 7, ARR = 999 → 168 MHz / 8 / 1000 = **21 kHz**.
  - TIM3 (motor A) and TIM2 (motor B) in encoder mode TI12, ARR = 65535, input filter 10.
  - TIM6 PSC = 8399, ARR = 49 → 84 MHz / 8400 / 50 = **200 Hz**, interrupt enabled in NVIC.
  - I2C1 on PB8/PB7 at **400 kHz**; USART2 at 115200.
  - User labels AIN1/AIN2/BIN1/BIN2/STBY, BTN_ARM (PA0), LED_ARMED/LED_CAL/LED_FALL
    (PD12/PD13/PD14).
- Wrote `motors.c`: one `drive()` helper with `MOTOR_A_SIGN = +1` and `MOTOR_B_SIGN = −1`, the
  only place in the firmware that knows the motors are mirrored.
- `main.c` drives both motors at 300/999 and prints the encoder change over each 200 ms window
  for both wheels.
- Ran the test: with `MOTOR_B_SIGN = −1`, both encoders read positive when the motors are
  commanded forward. *(Result as I observed it on 2026-09-28; no readings from this test are saved in the repo.)*
  > **Correction (22 Nov 2026):** this test does not settle the signs. Each motor has a drive
  > polarity and an encoder polarity, and an encoder count shows only their product, so two
  > wrong signs read exactly like two right ones. The drive signs have to be set by watching
  > each wheel on the assembled chassis, and `ENC_A_SIGN` / `ENC_B_SIGN` after that.
  Photo of the two-motor bench wiring:
  [`media/phase05-two-motor-bench-wiring.jpg`](media/phase05-two-motor-bench-wiring.jpg).
- Created `mpu6500`, `tilt` and `pid` modules as empty stubs.

**Not done yet:** the IMU, tilt and PID modules have no code; TIM6 is configured but not
started; no closed loop; no balance.

**Commit:** this entry and the `firmware/phase05_balance` project are committed together on
2026-10-30.

---

## 2026-11-22 — Phase 5: IMU driver, tilt filter and the 200 Hz tick (in progress)

*Bench readings from this code are not saved in the repo yet.*

**Did:**
- `mpu6500.c`: reads `WHO_AM_I` and accepts 0x68 (MPU6050) or 0x70 (MPU6500), clears the sleep
  bit, and reads accel, temperature and gyro in one 14-byte burst from 0x3B.
- `tilt.c`: averages 2000 gyro samples at rest for the bias, seeds the angle from
  `atan2(ay, az)`, then runs the complementary filter with the gyro sign as committed (not negated).
- `main.c`: motors stopped at start; IMU bring-up with the orange LED on during calibration and a
  fast red blink if the IMU does not answer; TIM6 started last. The TIM6 callback only sets
  `g_tick`; the main loop does the I2C read and the filter at a fixed `dt = 0.005 s` and prints
  `time, angle` every 20th tick (about 10 Hz). A temporary ticks-per-second print checks the rate.
- Ticked *Use float with printf from newlib-nano* in the project settings so `%f` prints.
- Moved the work into the repo's `firmware/phase05_balance`; the project had been built from a
  copy outside the repo.

**Open:**
- `alpha = 0.98` was carried over from Phase 3. At the 5 ms tick that is a time constant of about
  0.25 s, not the 0.74 s it was at Phase 3's 15 ms loop.
- The sensor's internal low-pass filters (registers 0x1A and 0x1D) are not configured yet.
- The ticks-per-second check counts TIM6 ticks against `HAL_GetTick()`, which comes from the same
  clock, so it cannot detect a wrong clock. The rate has to be checked against the PC.

**Commit:** `8cafd61`.

---

## 2026-11-23 — Review of the repo against its code and data

An outside review checked the documentation against the committed code and logs. Everything it
raised was confirmed and is fixed or marked here.

**Changed:**
- Phase 3: the "R = 0.1" log was recorded with R = 0.03 (see the Phase 3 correction above). Added
  `control/kalman_replay.py` and a data index, `control/README.md`.
- Phase 4: the test now prints `time_ms,dir,cmd,count,delta`, with the delta computed on the board.
  Added `control/encoder_summary.py`.
- Phase 5 firmware:
  - The TIM6 interrupt now counts ticks instead of setting a flag, so a tick that arrives while the
    loop is busy is counted as missed, not lost. The filter integrates over the elapsed ticks.
  - The complementary filter uses a time constant (`tau = 0.75 s`, as in Phase 3) and computes
    `alpha = exp(-dt / tau)`, instead of carrying `alpha = 0.98` over from a 15 ms loop.
  - The IMU's full-scale ranges and low-pass filters (0x1A, 0x1D) are written and read back.
  - Gyro calibration averages only the valid reads and fails below 1900 of 2000.
  - IMU failure, `Error_Handler` and `HardFault_Handler` put the motor driver in standby first.
  - Once per second the firmware prints total ticks, missed ticks and the longest execution time
    (DWT cycle counter). `control/log_serial.py` and `control/loop_rate_check.py` compare the tick
    total with the PC clock.
- Docs: one record per phase in `docs/` (configuration, results, problems, limitations); the
  step-by-step guides moved to `docs/guides/`. Code comments rewritten as plain technical notes.
- `control/plot_tilt.py` takes the log file as an argument; it no longer defaults to a file that
  does not exist.

**Result, Phase 5 loop timing** (`control/phase05-loop-rate.csv`): 199.89 Hz against the PC clock
over 64 s, 0 missed ticks, IMU read + filter 400 µs, longest pass with UART 2432 µs of 5000 µs,
0 IMU read errors. The first attempt logged the old firmware: the new build had been compiled but
not flashed. Check the boot line (`# WHO_AM_I=…`) before trusting a log.

**Result, Phase 4 re-run** (`control/phase04-encoder-log.csv`, motor A, no load, 30 % duty,
11.6 V, bulk capacitor fitted): +243.5 counts per interval forward (SD 0.6, 63 intervals) and −241.7
in reverse (SD 0.5, 63 intervals). The interval is about 203 ms, so the rate is 1200 and 1191
counts/s; the old 1225 counts/s assumed exactly 200 ms. The first summary merged two lines from
before the reset into the first run; `encoder_summary.py` now starts a new run at a reset.

**Result, Phase 1 button** (bare board, USB only): the committed September project, flashed
unchanged, lit no LED with B1 pressed or released, because PA0 and PD13 were never configured.
After adding them in CubeMX and regenerating, green, orange and blue light while B1 is held and
go off on release; red stays off.

**Open:**
- Phase 5: motor and encoder signs on the chassis.

---

## 2026-11-28 → 2026-11-29 — Phase 5: assembly, chassis checks and the first closed loop

**Did:**
- Assembled the chassis: Discovery board on the top deck, 3S pack on the middle deck, breadboard on
  the lower deck, both geared motors with encoders on the axle. Photo:
  `media/phase05-assembled-robot.jpg`.
- Identified the tilt axis by tipping the robot and logging both candidate mappings
  (`p4-tilt-axes-x.csv`, `p4-tilt-axes.csv`).
- Added `motor_test.c`, a 7-step open-loop motor and encoder test stepped with B1, and ran it on the
  chassis (`p4-motor-test.csv`).
- Set the control sign, took a setpoint, and ran the first closed-loop balance attempts at Kp 40
  with Kd 0 and 0.8.
- Added a stillness check to the gyro calibration.

**Learned (the why):**
- The Y-axis mapping I tried first had been worked out from a photograph of how the module sits on
  the deck, and it was wrong: it read −35° for a sideways tip and under 5° for the tip about the
  axle. Tipping the robot and logging both mappings settled it. A photograph is not a measurement.
- My first instinct on the control sign was backwards. I thought the wheels should drive opposite to
  the lean. They have to drive *toward* it, so the base goes under the centre of mass — the same
  as balancing a broom on a palm. What made it concrete was watching the top edge of
  the wheel rather than the bottom: the top of a rolling wheel moves the way the robot travels.
- An encoder count cannot verify a motor's drive sign on its own, because the count is the product
  of the drive polarity and the encoder polarity. Both wheels turning the same way by eye while
  encoder B counts negative is a consistent result, not a fault.
- The complementary filter's time constant turns a gyro bias error into a steady angle error of
  roughly (bias error in deg/s) × τ. That is why a calibration taken while the robot is moving
  does not just add noise, it leans the robot for the whole run.
- The calibration accumulators were switched to `double` on the assumption that a `float` sum of
  squares (about 1.8e8) would lose the variance. An offline check with simulated samples at the
  logged biases says otherwise: `float` and `double` agree to within 0.005 deg/s. The `double` stays
  as margin, but the reason given for it was wrong, and it was asserted without being tested.

**Broke / debugged:**
- Seven logged boots printed an X-axis `gyro_bias`. Five fall between −375.8 and −230.6 LSB; the
  other two, +238.2 and −649.9, both followed the robot being handled during the boot. The +238.2
  run (`p4-kp40.csv`) has an armed rate mean of −5.40 deg/s where it should be near zero, and the
  robot visibly balanced about a leaning position. I added the stillness check for this, but it has not fired on hardware yet —
  every log in this commit predates it.
- `p4-setpoint.csv` starts with a 113.7 kB block of corrupted bytes in the first 2.6 s of the
  capture. I have not worked out what caused it. The boot line survived at the end of the block
  (`gyro_bias=-295.3 LSB`), but the NUL bytes make `grep` treat the file as binary, so a plain text
  search does not find it.
- Neither Kd log contains a boot line, because I started the logger after the board had booted. I
  recovered the gains by least-squares fit of `out = Kp(angle − SP) + Kd·rate`, which returns
  Kp 40.00 / Kd 0.000 and Kp 40.00 / Kd 0.800 with a residual RMS of 0.1 counts. It worked, but it
  only worked because the control law is simple. Start the logger before pressing reset.
- An accidental press of B2 (reset) mid-run put a second boot inside `p4-sign-kp40-neg.csv`.

**Open questions:**
> **Correction (27 Dec 2026):** the first line below is wrong. Kp 40 did not keep the robot up; my
> hands were catching it in both Kd runs. Released on 25 Dec with the same gains, it fell 10 times
> out of 10.
- Kp 40 keeps the robot up but it rocks continuously at roughly 0.3 Hz and will not settle. Kd 0.8
  did not reduce the rocking (angle SD 5.04 → 5.17 deg). Working the derivative term out at the
  frequency of the rocking rather than from its RMS, Kd 0.8 is worth under 4 % of the proportional
  term there and Kd 2.0 would be about 9 %, while the rate signal is mostly broadband content that
  the derivative term would push straight into the motors. So I am not convinced the rocking is an
  under-damped angle loop at all.
- The output never reaches its clamp (peak 643 of 999), so the loop is not short of authority.
- Candidates I cannot separate yet: an unstabilised wheel position mode, accelerometer feedthrough
  through the 0.75 s filter, and the 60/50-count motor deadband that the output sits inside for
  about 16 % of samples. The telemetry has no wheel travel in it, which is what would tell them
  apart. That is the next change.

**Commit:** Phase 5: chassis verification, control sign, first closed-loop runs, calibration guard.

---

## 2026-12-25 → 2026-12-27 — Phase 5: release test, wheel feedback, first hands-off balance

**Did:**
- Added wheel speed and travel from the encoders (`wheels.c`), a 200 Hz recorder that prints the last
  20 s after disarming (`recorder.c`), cut-outs for wheel speed and travel, and a watchdog.
- Let the robot go with the November gains and did not catch it: 10 falls out of 10
  (`p4-release-1.csv`).
- Added wheel-speed feedback (KV), then wheel-travel feedback (KX). With Kp 40, Kd 2, KV 0.32 and
  KX 0.04 it balanced hands-off for 225 s, until the log ended (`p4-kx004-1.csv`).
- Corrected the setpoint from -0.7 to +0.15 deg using that run.
- Balance test: 5 of 5 hands-off runs of about 35 s (`p4-gate-1.csv`). Push test: recovered from
  5 of 5 finger pushes, all in one direction (`p4-push-1.csv`).

**Learned (the why):**
- PWM sets the wheel speed, not the acceleration. With angle feedback only, a steady lean gives a
  steady speed, and a steady speed cannot push the robot upright again. Feeding the wheel speed back
  makes the wheels keep speeding up for as long as the robot leans.
- With position hold on, a wrong setpoint shows up as standing in the wrong place. The robot stood
  about 20 cm off to one side because the setpoint was 0.9 deg out. The average travel of a long run
  gives the error directly.
- Position hold uses the average of both wheels, so it cannot see the robot turning on the spot.
  That is why the heading drifts.

**Broke / debugged:**
- Kp 80 with KV 0.35 shook at 4-5 Hz and fell. Those gains came from a simulation with less delay than
  the real drive. Halving Kp stopped the shaking.
- After the shaking the IMU stopped answering, and the reset button did not bring it back. Re-plugging
  the board did. Cause not found.
- One set of test runs was done on the old firmware because I had built the new one but not flashed
  it. The boot line showed the old gains. Read the boot line before every run.
- The recording is only sent after disarming, so stopping the logger first loses it. That happened in
  both long runs. Disarm first, wait about 25 s, then stop the logger.

**Open questions:**
- What locked up the IMU?
- How much of the remaining 1 deg rocking is friction in the drive?
- Does the heading drift come from the motors or from the cables?
- Does it behave the same on a full battery (12.6 V) and without cables?

**Commit:** Phase 5: robot balances hands-off with wheel-speed and wheel-travel feedback.

<!--
Template for each entry:

## YYYY-MM-DD — Phase N: <title>
**Did:**
**Learned (the why):**
**Broke / debugged:**
**Open questions:**
**Commit:** <short hash / message>
-->
