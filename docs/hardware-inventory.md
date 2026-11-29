# Hardware Inventory

## On hand (procured as of Sep 2026)

| Item | Part | Role in the robot |
|------|------|-------------------|
| MCU board | **STM32F407G-DISC1** | The brain. On-board ST-Link/V2 = flashing + SWD debug over one USB cable, no external programmer. |
| Secondary MCU | ESP32 | Parked for later (Wi-Fi/BLE telemetry). **Not used in the balancer.** |
| Motors | Geared DC motors **with quadrature encoders** | Drive wheels. Encoders are required for the outer velocity/position loop (Phase 6). |
| Motor driver | TB6612FNG | H-bridge, drives both motors from PWM + direction pins. |
| IMU | Module sold as MPU6050; chip reports `WHO_AM_I = 0x70` (MPU6500) | 3-axis accel + 3-axis gyro over I2C. Source of the tilt angle. The data and power registers are the same on both parts; the accelerometer low-pass filter is a separate register (0x1D) on the MPU6500. |
| Battery | 3S Li-ion (~11.1 V nominal) with protection board; matching charger | Main power. |
| Regulator | Buck converter | Steps battery down to logic voltage (feeds 5V/3.3V rails). |
| UART | FTDI USB-UART adapter | Spare serial console. **Not needed to program** (DISC1 has ST-Link). |
| Misc | Wheels, chassis, breadboards, jumper wires, soldering iron, DMM, potentiometer, tactile button | Build + bring-up + live PID tuning (pot) + reset/mode (button). |

## STM32F407G-DISC1 — on-board resources to know

| Resource | Pin(s) | Note |
|----------|--------|------|
| Green LED (LD4) | PD12 | User LED |
| Orange LED (LD3) | PD13 | User LED |
| Red LED (LD5) | PD14 | User LED |
| Blue LED (LD6) | PD15 | User LED |
| User button (B1) | PA0 | **Active HIGH** — pressing drives the pin to 3.3V (it's the WKUP pin). |
| On-board ST-Link | USB "ST-LINK" port (mini/micro-USB) | Flash + debug. |
| Audio DAC (CS43L22) | I2C1 = **PB6 (SCL) / PB9 (SDA)** | Not used for the IMU: the IMU is on PB8 (SCL) / PB7 (SDA). |
| MEMS sensor | SPI | On-board, leave unconfigured. |

> Pin assignments per ST's board user manual **UM1472** ("Discovery kit with STM32F407VG MCU").

## Open items: resolve before untethered battery operation (Phase 5)

1. **Battery protection and charging.** Resolved 21 Nov 2026: the pack has a protection board and
   is charged with a matching charger. Label and board photos to be added.
2. **Bulk capacitor.** Resolved: an electrolytic is fitted across the TB6612 motor supply rail (VM),
   in place since the Phase 4 re-run of 23 Nov 2026. At full power on the chassis the no-load speed
   held flat at 4230–4240 counts/s for 2 s with no brownout (`control/p4-motor-test.csv`, step 7).
3. **Power switch.** Still open. A physical slide/rocker switch to cut battery power (separate from
   the tactile button). Until it is fitted, the battery connector is the only way to cut power.
4. **Motor current check.** Confirm motor stall current vs TB6612FNG limits (1.2 A average /
   3.2 A peak per channel, TB6612FNG datasheet). If stall exceeds the peak, the driver is undersized.
5. Optional: inline fuse / XT60 connector on the battery.
