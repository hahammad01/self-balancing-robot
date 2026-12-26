# control/ — logged data and analysis scripts

## Logged runs (Phase 3, firmware `firmware/phase02_imu`)

CSV columns: `time_ms, accel_angle, gyro_only_angle, complementary_angle[, kalman_angle]` (degrees).
File names are as saved on the day and are kept unchanged.

| File | Firmware state when recorded | Plot |
|------|------------------------------|------|
| `(-ve gyrorate)tilt_log.csv` | gyro rate negated; complementary filter only | `(-ve gyrorate)tilt_plot.png` |
| `Complementary Filter tilt_log.csv` | committed gyro sign; complementary filter only | `Complementary Filter tilt_plot.png` |
| `R_measure = 0.03_tilt_log.csv` | + Kalman filter, `R_measure = 0.03` | `R_measure = 0.03_tilt_plot.png` |
| `R_measure = 0.1 tilt_log.csv` | + Kalman filter, **`R_measure = 0.03`**, despite the file name: the offline replay reproduces its Kalman column with R = 0.03 (max error 0.010 deg) and not with R = 0.1 (max error 12 deg) | `R_measure = 0.1 _tilt_plot.png` |

`kalman-replay-*.png`: both R values run offline on the same input; see `kalman_replay.py` and
[`docs/phase-03-record.md`](../docs/phase-03-record.md).

## Logged runs (Phases 4 and 5)

| File | Content |
|------|---------|
| `phase04-encoder-log.csv` | 23 Nov 2026, firmware `phase04_motors`, motor A only, no load, 30 % duty, 11.6 V, bulk capacitor fitted. `pc_time_s,time_ms,dir,cmd,count,delta`. First two lines are from before the reset. Result: `encoder_summary.py`. |
| `phase05-loop-rate.csv` | 23 Nov 2026, USB power, IMU + FTDI, no motors. `pc_time_s` then the board line: `time_ms,angle_deg,rate_dps` about every 100 ms, `#S` statistics once per second. First 4.8 s are from the previous boot. Result: 199.89 Hz, 0 missed ticks (`loop_rate_check.py`). |

## Logged runs (Phase 5, chassis, November 2026, firmware `phase05_balance`)

Columns: `pc_time_s` then the board line `time_ms,angle_deg,rate_dps,out_pwm,armed`, about every
100 ms, with `#S` statistics once per second. Where the logger was started before the board booted,
the file also carries the boot lines `# WHO_AM_I=... gyro_bias=...` and `# KP=... KI=... KD=... SP=...
SIGN=... I_LIM=...`; those are the only record of the gains a run used.

| File | Content |
|------|---------|
| `p4-tilt-axes.csv` | 28 Nov 2026, Y-axis tilt mapping (`atan2(-ax, az)`, gyro Y), all gains 0 (armed for part of the run, output 0 throughout). Range -35.2 to +4.9 deg: the mapping reads sideways tips, not tips about the axle. The build was withdrawn. |
| `p4-tilt-axes-x.csv` | 28 Nov 2026, X-axis mapping (`atan2(ay, az)`, gyro X), all gains 0 (output 0 throughout). Boot `gyro_bias=-304.2 LSB`. Range -49.0 to +46.9 deg about the axle, about 0 sideways. This is the committed mapping. |
| `p4-motor-test.csv` | 28 Nov 2026, chassis, wheels clear, `MOTOR_TEST 1`. Columns differ: `pc_time_s,step,t_ms,cmdA,cmdB,encA_cps,encB_cps,rpmA,rpmB`, with a `#` summary after each of the 7 steps. Deadband A 60 / B 50 counts; 285 rpm no-load at full power. |
| `p4-kp40.csv` | 29 Nov 2026, Kp 40, Ki = Kd = 0, SP -0.7, SIGN -1. Boot line shows `gyro_bias=238.2 LSB`: calibrated while moving. Armed rate mean -5.40 deg/s, consistent in sign and size with the bias error. Kept as the evidence for the calibration guard, not as a tuning result. |
| `p4-sign-kp40.csv` | 28 Nov 2026, Kp 40, Ki = Kd = 0, SP 0, **SIGN +1**. First control-sign attempt. Never armed (560 rows, `armed` = 0 throughout), so it holds no closed-loop data; the +1 behaviour was seen by eye outside this session. Boot `gyro_bias=-230.6 LSB`. Committed because the record quotes its bias and its absence of armed data. |
| `p4-sign-kp40-neg.csv` | 29 Nov 2026, Kp 40, Ki = Kd = 0, SP 0, SIGN -1. Control-sign check: over 433 armed samples `out = +40 x angle` to within 0.20 counts. Two boots; the second (`gyro_bias=-649.9 LSB`) followed an accidental reset and calibrated while moving. |
| `p4-setpoint.csv` | 29 Nov 2026, disarmed, robot hand-held at its balance point. Board time 15-41 s: mean -0.699 deg, median -0.610 deg, SD 1.209 deg, which set `SETPOINT_DEG -0.7`. The first line is a 113.7 kB block of corrupted bytes from the first 2.6 s of the capture (cause not identified), ending in the intact boot line `# WHO_AM_I=0x70 gyro_bias=-295.3 LSB`. The block is kept as recorded. It contains NUL bytes, so git, GitHub and `grep` treat the file as binary; parse it by skipping lines that do not split into six fields. |
| `p4-kp40-kd0.csv` | 29 Nov 2026, Kp 40, Kd 0, SP -0.7. 40.0 s armed: angle mean -0.60 deg, SD 5.04 deg, range -16.78 to +13.28; rate mean +0.09 deg/s. Rocks continuously; **hands were catching the robot**, so this is not free balancing. No boot line (logger started after boot); gains recovered by least-squares fit. |
| `p4-kp40-kd0.8.csv` | 29 Nov 2026, Kp 40, Kd 0.8, SP -0.7. 36.1 s armed: angle SD 5.17 deg, range -14.85 to +9.93; rate mean -0.05 deg/s. Hands were catching the robot here too. No visible change from Kd 0. No boot line; gains recovered by least-squares fit (Kp 40.00, Kd 0.800, residual RMS 0.1 counts). |

## Logged runs (Phase 5, chassis, December 2026)

Columns: `pc_time_s` then `time_ms,angle_deg,rate_dps,out_pwm,armed,travel_counts` every 50 ms, with
`#S` statistics once per second. `#D,reason,travel` marks a disarm. It is followed by the 200 Hz
recording of the last 20 s, lines `R,index,angle_deg,rate_dps,out_pwm,travel_counts` between
`#R,begin` and `#R,end` (read them with `recording.py`). Every file carries its boot lines with the
gains. Travel is the mean of both wheels, 890 counts per wheel turn, about 0.23 mm per count with
the 65 mm wheels. Gains are listed as Kp / Kd / KV / KX / setpoint; Ki is 0 throughout.

| File | Gains | Content |
|------|-------|---------|
| `p4-dryrun-2.csv` | 40 / 0.8 / 0 / 0 / -0.7 | 25 Dec, 11.61 V. Check of the new firmware with the robot in the hands and partly on the floor; not a balance run. Signs of angle, output and travel agree; the speed cut-out tripped twice with the wheels lifted. The first lines, before the boot lines, are left over from the previous session. |
| `p4-release-1.csv` | 40 / 0.8 / 0 / 0 / -0.7 | 25 Dec, 11.61 V. Released by hand, no catching: 10 falls out of 10, 9 complete recordings. At about 7-10 deg every run shows a sharp knock from outside (probably the cushion), so only the part before it describes the robot. An eleventh run is cut off by the end of the log. |
| `p4-kv035-1.csv` | 80 / 2 / 0.35 / 0 / -0.7 | 26 Dec. First wheel-speed feedback. The first run was motionless at 64-69 s, so something was propping it for part of the time; the next two shook at 4-5 Hz and fell. Ends with `IMU: 5 consecutive failed reads` and two failed starts (`WHO_AM_I=0x00`). Contains one NUL byte, so git treats it as binary. |
| `p4-kv025-1.csv` | 40 / 2 / 0.25 / 0 / -0.7 | 26 Dec. No fast shaking; a slow swing grows until the robot reaches a cushion. Armed 59, 56 and 85 s, with cushion contact in all three. |
| `p4-kx004-1.csv` | 40 / 2 / 0.32 / 0.04 / -0.7 | 26 Dec. Hands-off, 225 s, still balancing when the logger stopped. Stands off-centre, 898 counts on average, because of the setpoint error. The first lines are from before the reset. |
| `p4-sp015-1.csv` | 40 / 2 / 0.32 / 0.04 / +0.15 | 26 Dec. Corrected setpoint. Hands-off, 112 s, still balancing when the logger stopped. Mean travel -143 counts. |
| `p4-gate-1.csv` | 40 / 2 / 0.32 / 0.04 / +0.15 | 27 Dec, 11.59 V before and 11.58 V after. **Balance test: five hands-off runs in a row**, each ended with the button, five complete recordings. |
| `p4-push-1.csv` | 40 / 2 / 0.32 / 0.04 / +0.15 | 27 Dec. Five finger pushes, all in the same direction, at 20.3, 33.6, 50.9, 71.0 and 89.2 s of PC time. Recovers from each. The recording covers only the last one. |

## Scripts

| Script | Use |
|--------|-----|
| `plot_tilt.py` | Plot one Phase 3 log: `python control/plot_tilt.py "control/<log>.csv"` |
| `kalman_replay.py` | Re-run the Phase 3 Kalman filter offline on a logged run; identifies the R a run was recorded with, and compares R values on identical input |
| `log_serial.py` | Record a serial stream with a PC timestamp per line (`pip install pyserial`) |
| `recording.py` | Phase 5: summary, and optionally a plot, of each 200 Hz recording in a log |
| `loop_rate_check.py` | Phase 5: tick rate against the PC clock, missed ticks, execution time, from a `log_serial.py` file |
| `encoder_summary.py` | Phase 4: counts per interval and per second (mean, SD, min, max) from a `log_serial.py` file |

For new datasets, record alongside the file: date, firmware folder and commit, and any setting that
changed (gains, filter constants, supply voltage).
