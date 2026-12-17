# 2027 Chassis Robot Configuration

> Fill every `TODO` by measuring the robot. Do not copy 2026 values onto the 2027 chassis.

## Drivetrain

| Item | Value | Source |
|---|---|---|
| Modules | 4x SDS MK5n | Prompt |
| Drive motor | Kraken X60 (Talon FX, integrated) | Confirmed with user; "X66" is not a CTRE product |
| Steer motor | Kraken X44 (Talon FX, integrated) | Prompt |
| Drive gear ratio | 7.03125:1 | `TunerConstants.kDriveGearRatio` |
| Steer gear ratio | 287:11 (26.09:1) | `TunerConstants.kSteerGearRatio` |
| Coupling ratio | 4.5 | `TunerConstants.kCoupleRatio` |
| Wheel radius | 2.0 in | Verify with calipers |
| Free speed at 12 V | 4.39 m/s | `TunerConstants.kSpeedAt12Volts` |
| Track width / wheelbase | 20.75 in x 20.75 in | `TunerConstants` module X/Y = ±10.375 in |
| CANivore name | `"ChassisBotCANivore"` | `CanIds.CANIVORE_BUS`; confirm in Tuner X |
| Pigeon 2 ID | 1 | `CanIds.PIGEON` |

## CAN IDs

| Device | ID | Bus |
|---|---|---|
| Front Left drive | 31 | CANivore |
| Front Left steer | 32 | CANivore |
| Front Left CANcoder | 33 | CANivore |
| Front Right drive | 21 | CANivore |
| Front Right steer | 22 | CANivore |
| Front Right CANcoder | 23 | CANivore |
| Back Left drive (Tuner X: RearLeft) | 11 | CANivore |
| Back Left steer (Tuner X: RearLeft) | 12 | CANivore |
| Back Left CANcoder (Tuner X: RearLeft) | 13 | CANivore |
| Back Right drive (Tuner X: RearRight) | 41 | CANivore |
| Back Right steer (Tuner X: RearRight) | 42 | CANivore |
| Back Right CANcoder (Tuner X: RearRight) | 43 | CANivore |
| Pigeon 2 | 1 | CANivore |
| CANdle | 2 | CANivore |

The CANdle shares the swerve CANivore bus (confirmed in Tuner X). The 2026 robot ran it on
the roboRIO native CAN bus; re-test the strip after any bus change.

## Encoder offsets

`TunerConstants` uses these offsets from the first Phoenix Tuner X export.

| Module | CANcoder ID | Offset (rotations) |
|---|---:|---:|
| Front left | 33 | -0.41552734375 |
| Front right | 23 | 0.080322265625 |
| Back left | 13 | 0.1591796875 |
| Back right | 43 | -0.41455078125 |

Verify the offsets on the chassis with the wheels pointed straight forward before
driving. Use Phoenix Tuner X or the team's `SteerOffsetCalibration` routine if
recalibration is needed.

## Cameras

| Camera | Mount | Transform | Pipeline |
|---|---|---|---|
| FrontL | USB to Rubik Pi 3 | TODO: x/y/z/roll/pitch/yaw | AprilTag, multi-tag preferred |
| FrontR | USB to Rubik Pi 3 | TODO: x/y/z/roll/pitch/yaw | AprilTag, multi-tag preferred |

- Rubik Pi is Ethernet to the radio.
- PhotonVision publishes over NT4; confirm the team number / NT server address.
- `VisionConstants` currently uses placeholder transforms until measured.

## CANdle / LEDs

| Item | Value |
|---|---|
| ID | 2 |
| LED count | 88 (2026 measured; verify the 2027 strip) |
| Strip type | RGB |
| Brightness | 0.6 |
| Animations | Blue color flow + cyan twinkle; green disabled; red low battery/fault |

## Dashboard

- Elastic layout: `src/main/deploy/elastic-layout.json`
- Tabs: `Driver`, `Diagnostics`, `Autos`
- All robot values publish under `/Elastic/...`; the auto chooser uses `/SmartDashboard/Auto choices`.

## Before the first drive

- [ ] Measure wheel radius and module positions.
- [ ] Calibrate all four encoder offsets.
- [ ] Confirm the CANivore network name and that all 12 module devices + Pigeon appear.
- [ ] Confirm the CANdle responds on the CANivore with 88 LEDs.
- [ ] Confirm both cameras publish and the transforms are measured.
- [ ] Run `./gradlew build` and `./gradlew simulateJava`.
- [ ] Put the robot on blocks before enabling.

## Power & health logging

- Per-loop power/health samples are written to the match WPILog for the
  Biocore-logs post-match pipeline. Key contract, rates, and the no-PDH
  note: [Power & health logging](power-health-logging.md).
- This chassisbot has no PDH; battery totals are motor-current sums and are
  flagged motor-only downstream.
