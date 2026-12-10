# Glitch 2.0 — 2027 offseason chassisbot

`dev` integrates changes for the chassis bot. `main` is the competition branch.
See [approval workflows](docs/approval-workflows.md) for the PR gates, the
headless simulation, and the physical chassis test.

This branch proposes integrating the `Beako-RIO` 2027 chassis exercise — CTRE
swerve, PhotonVision fusion, PathPlanner autos, DogLog telemetry, and a CANdle
status strip — into the shared baseline. It keeps main's workflow and existing
LED implementation and tests, while removing GlitchLib. Read
[the integration notes](docs/beako-integration.md) before enabling the robot:
several measurements are still unset and the LED device configuration must be
confirmed on hardware.

## Build and test

Use a WPILib 2026 development installation with Java 17, or a Java 17 JDK with
network access for Gradle to download the declared dependencies. VS Code is
not required for CI. The first build needs internet access.

```sh
./gradlew build
./gradlew robotSimulationTest
```

Windows uses `gradlew.bat`. GitHub Actions builds, tests, and simulates PRs into
`dev` and `main`. Deployments to the chassis bot are made locally by the team.

GlitchLib is no longer used by this repository. The drivetrain and vision code
sits behind IO interfaces so logic can be tested without hardware; read
[the IO layer notes](docs/io-layer.md). Read
[Testing and learning](docs/testing.md) for targeted test commands, understanding
failures, dependency synchronization, and the remaining hardware checks. See
[AGENTS.md](AGENTS.md) for Kilo and other coding-agent instructions.
