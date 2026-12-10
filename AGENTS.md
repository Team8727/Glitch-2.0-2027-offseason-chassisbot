# Glitch 2.0 — 2027 Offseason Chassisbot

## Repository conventions

- Start task branches from the latest `dev` using
  `<developer-name>/<change-theme>` (for example, `charlie/led-timeout-tests`).
  Open task PRs into `dev` and promotion PRs from `dev` into competition
  `main`. Use pull requests for both protected branches. See
  [approval workflows](docs/approval-workflows.md) for the gates.
- Use the responsible member's name or GitHub handle, including when Kilo or
  another agent assists. Use lowercase letters, numbers, and hyphens within
  each part; keep the theme short and specific. Use a new branch for each task.
- Project conventions otherwise follow the team's 2026 chassisbot repo:
  `frc.robot.Subsystems` for subsystems, `frc.robot.Commands` for commands.
- **GlitchLib is no longer used in this project.** Do not reference it, restore
  the submodule, or add its sources back to the build.
- **Hardware access goes through an IO interface.** Keep vendor types in the
  adapter (`PhotonVisionIO`, `PhoenixLedOutput`, `CTRESwerveDrivetrain`) and keep
  policy and math in the logic layer so it takes a fake in tests. See
  [docs/io-layer.md](docs/io-layer.md).

## Build & test

Use the committed Gradle wrapper with Java 17. Local development and CI use
the same WPILib 2026 build configuration.

- `./gradlew build`
- `./gradlew :test`
- `./gradlew robotSimulationTest`

## Tests and learning

- Describe intended behavior and important failure cases before implementation.
- Add meaningful behavioral tests for code changes. For a bug fix, demonstrate
  that the regression test fails before the fix and passes afterward.
- Use fake hardware and controlled time; avoid sleeps and assertions on random
  animation frames. Assert observable results, including boundary conditions.
- Do not delete, skip, or weaken a test simply to get a passing build. Explain
  a requirement change explicitly when an expectation needs to change.
- Give assertions helpful messages: expected behavior, observed result, and
  why it matters. Explain what the test proves and what still needs hardware.
- Report the commands actually run and their outcomes. Compilation or zero
  discovered tests is not evidence that robot behavior was verified.
- Keep dependency versions in the repository. Update them through a PR with
  build/test evidence; never depend on a library present only on one laptop.
- See `docs/testing.md` for reproduction commands and the CI feedback format.
