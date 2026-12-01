# IO layer for the drivetrain and vision

The robot code now has a hardware seam around the two vendor-heavy areas: the
swerve drivetrain and the AprilTag vision pipeline. The goal is the split the
10-team comparison showed most strong teams use: **logic in one place, hardware
access in one place**, with a fake in between for tests.

This is the same pattern the LED code already used (`LedOutput` hides the CANdle,
`CandleLEDs` owns the pattern logic). It is applied here to the drivetrain and
vision so the next round of features — autos, state machines, replay — can be
tested without a robot.

## The split

| Layer | Vision | Drivetrain |
| --- | --- | --- |
| Interface | `Vision/VisionIO` | `Drivetrain/DrivetrainIO` |
| Hardware adapter | `Vision/PhotonVisionIO` | `Drivetrain/CTRESwerveDrivetrain` |
| Logic layer | `Vision/Vision` | `Drivetrain/DrivetrainInputs` consumers |
| Vendor-free snapshot | `VisionIO.CameraFrame` | `DrivetrainInputs` |
| Test double | `VisionTest` + `FakeVisionIO` | `DrivetrainInputsTest` |

### Vision

`VisionIO` returns `CameraFrame`s containing already-estimated poses in plain
WPILib types. `PhotonVisionIO` owns the `PhotonCamera`, `PhotonPoseEstimator`,
and the simulation cameras; it is the only file that imports PhotonVision.

`Vision` owns every policy decision: field bounds, pose height, distance,
single-tag ambiguity, measurement age, and the standard deviation used for
fusion. It takes a `VisionIO`, a clock, and a "transforms configured" flag, so a
test can drive one loop deterministically with `FakeVisionIO`.

### Drivetrain

`DrivetrainIO` is the seam. `CTRESwerveDrivetrain` implements it and remains the
real hardware class; `inputs()` returns a `DrivetrainInputs` snapshot with pose,
speeds, module states and targets, operator forward direction, and odometry
period.

`DrivetrainInputs` is vendor-free and defensively copies its module arrays, so
logic code cannot accidentally mutate live drivetrain state. Derived helpers
(`speedMetersPerSecond()`, `odometryHz()`, `isMoving()`, `hasModuleCount()`)
are unit-tested in `DrivetrainInputsTest`.

`DrivetrainTelemetry` now takes a `DrivetrainIO`, so a fake or simulated
drivetrain can publish the same widgets in tests.

## What this buys us

- **Hardware-free tests.** Vision acceptance rules and drivetrain snapshot math
  run in the JVM with no CAN bus and no cameras.
- **One place to change.** Swapping PhotonVision settings or the CTRE request
  plumbing does not touch the logic layer.
- **A path to replay and simulation.** A future `DrivetrainIOSim` and
  `VisionIOSim` can implement the same interfaces and feed recorded data.
- **Cheaper review.** A reviewer can see policy in `Vision` and hardware in
  `PhotonVisionIO` without reading vendor code.

## What this does not buy us

- It does not prove the real camera poses are correct. That needs a measured
  mount and a bench check.
- It does not make autos deterministic. PathPlanner still drives the real
  `CTRESwerveDrivetrain`; replacing that with a fake drivetrain is the next step.
- It does not add AdvantageKit replay. The seam makes replay possible; it does
  not implement it.

## Adding a fake

Implement the interface in test sources and pass it to the package-private
constructor:

```java
Vision vision = new Vision(new FakeVisionIO(), clock::get, () -> true);
```

`Vision`'s constructor is package-private on purpose: production code uses
`new Vision()`, which wires `PhotonVisionIO`, `Timer::getFPGATimestamp`, and
`VisionConstants.CAMERA_TRANSFORMS_CONFIGURED`.

For the drivetrain, a future `FakeDrivetrainIO` should implement `DrivetrainIO`,
hold a `DrivetrainInputs`, and apply requests through WPILib
`SwerveDriveKinematics` so commands can run without modules.

## Next steps

1. Add `DrivetrainIOSim`/`FakeDrivetrainIO` and run one auto against it.
2. Move `Autos` onto `DrivetrainIO` where PathPlanner allows it.
3. Add AdvantageKit-style replay logging on top of `DrivetrainInputs`.
