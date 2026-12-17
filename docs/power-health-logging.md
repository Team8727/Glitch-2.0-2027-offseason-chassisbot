# Power & health logging (Biocore-logs contract)

Every robot loop, `PowerTelemetry` and `HealthTelemetry` (`frc.robot.Power`)
write typed samples into the single WPILib `.wpilog` via DogLog (keys appear
as `Robot/...` in the file). After a match the DS uploader pushes that file to
`Team8727/Biocore-logs`; its parser turns each match session into power
metrics and fault analysis. This file is the robot-side contract. The
parser-side contract is `docs/DATA_SCHEMA.md` in Biocore-logs — keep the two
in sync and bump `PowerConstants.SCHEMA_VERSION` on any change here.

## Why

Post-match questions the parser must answer without a human opening the raw
log: How low did voltage sag? Did any motor/CANcoder/Pigeon disconnect, and
when? Any sticky faults? Was the CANivore bus anywhere near saturation?
Presence is logged every loop; sticky fault bits and CAN status are sampled
every 5 loops (100 ms) because the CANivore status read is a bus transaction.
Motor currents are cached Phoenix signals, so logging adds no loop CAN traffic.

## Keys

Schema v1 (`Power/...`, required by the parser):

| Key | Type | Meaning |
|---|---|---|
| `Power/Battery/Voltage` | double (V) | Battery voltage |
| `Power/State/Enabled` | bool | Robot enabled (session splitting) |
| `Power/Battery/TotalCurrent` / `TotalPower` | double (A/W) | PDH total, or motor sum when no PDH |
| `Power/Battery/PDHAvailable` | bool | False on this chassisbot (no PDH fitted) |
| `Power/Motors/TotalCurrent` | double (A) | Sum of registered motor supply currents |
| `Power/Subsystem/Drivetrain/Current` | double (A) | Subsystem sum |
| `Power/Subsystem/Drivetrain/Motor/<FLDrive\|FLSteer\|...>/Current` | double (A) | Per-motor supply current |
| `Power/State/Autonomous\|Teleop\|Test\|MatchTime\|Alliance` | mixed | Mode and match clock |
| `Power/Meta/SchemaVersion\|TeamNumber\|RobotSerial\|EventName\|MatchNumber\|ReplayNumber\|MatchType` | mixed | Session identity |

Schema v2 additions (`Health/...`, optional — parser skips sessions without them):

| Key | Type | Rate | Meaning |
|---|---|---|---|
| `Health/Device/<FLDrive\|FLSteer\|FLEnc\|FR...\|BL...\|BR...\|Pigeon>/Present` | bool | every loop | `ParentDevice.isConnected()` |
| `Health/Device/<name>/StickyFaultBits` | int64 | 10 Hz | Raw Phoenix sticky fault bitfield |
| `Health/CAN/ChassisBotCANivore/BusUtilizationPercent` | double (%) | 10 Hz | CANivore bus utilization |
| `Health/CAN/ChassisBotCANivore/TxFullCount` | int64 | 10 Hz | Cumulative transmit-buffer-full count |
| `Health/CAN/ChassisBotCANivore/BusOffCount` | int64 | 10 Hz | Cumulative bus-off count |
| `Health/CAN/ChassisBotCANivore/ReceiveErrorCount` | int64 | 10 Hz | Cumulative REC |
| `Health/CAN/ChassisBotCANivore/TransmitErrorCount` | int64 | 10 Hz | Cumulative TEC |

## PDH note

This chassisbot has **no PDH** (none in `CanIds`), so `USE_PDH=false` and
totals are motor-only; the parser flags that data quality instead of
interpolating. The 2027 competition robot should fit a PDH, add its ID to
`CanIds`, set `PowerConstants.USE_PDH=true` (and `PDH_CAN_ID`), and register
its mechanism motors the same way `RobotContainer` registers the swerve motors.

## What this does not prove

Logging proves the values reached the WPILog. It does not prove a disconnect
*cable* was reseated or a sag caused a specific behavior — the parser/AI
report must cite timestamps and counts, and a human confirms the fix.
