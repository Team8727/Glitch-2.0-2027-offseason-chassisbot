# Dev and competition approvals

| Target | Source | Required before merge |
| --- | --- | --- |
| `dev` | Task branches | Build and behavioral tests, headless robot simulation, one approving PR review |
| `main` (competition) | This repo's `dev` | All dev requirements plus a mentor sign-off after the physical chassis bot test |

Student software lead `@jax8158` is the primary code reviewer for both branches.
GitHub requests Jax's review through `CODEOWNERS`. Another reviewer with write
access can approve PRs when Jax is the author or unavailable.

Keep changes in task branches and integrate them through `dev`. For ordinary
chassis bot testing, check out the approved `origin/dev` revision and run
`./gradlew deploy` from the laptop connected to the chassis. Open a promotion PR
from `dev` to `main` when the team has chosen a competition candidate.

## Development checks

`./gradlew build` compiles the robot and runs the behavioral tests. The CI
suite verifier checks that the expected tests ran and passed with zero skips.
`./gradlew robotSimulationTest` runs the real robot code with WPILib's desktop
HAL and Phoenix swerve simulation. The simulated Driver Station selects blue
alliance, and the dashboard chooser runs the deployed PathPlanner autos
**Drive Forward** and **Circle** in sequence. Each run checks disabled startup,
autonomous command start and completion, and the return to disabled.

Each robot cycle samples field odometry. The test requires samples to stay
within 0.25 m of PathPlanner's sampled route and to reach every path point
in order. This catches a shortcut even on Circle, where the start and finish
are close together. At completion, it also requires a position within 0.25 m
and a heading within 10° of the goal. GitHub uploads the test report with
the checkpoint count, maximum deviation, and final pose errors.

For PRs from this public repository, the Actions run summary shows both color
plots inline on the same field scale. A separate job publishes the chart to the
public `simulation-plots` branch and links to the exact published commit.
Download the SVG and raw coordinate traces from the simulation job summary.
Locally, run `python3 tools/plot_simulation_paths.py build/robot-simulation-traces`
after the simulation to generate the SVG.

Use `./gradlew simulateJava` for interactive driver practice or investigating a
failure. Verify physical motion, steering alignment, and hardware response on the chassis.

## Physical chassis test

1. Open the promotion PR from `dev` to `main`. Wait for **Build and behavioral
   tests** and **Headless robot simulation** to pass.
2. Open the **Competition promotion candidate** job summary. From a laptop
   connected to the chassis bot, fetch the PR's merge ref and check out the
   exact candidate SHA shown in the summary. For PR 12, the fetch command is
   `git fetch origin refs/pull/12/merge`. Compare `git rev-parse FETCH_HEAD`
   with the candidate SHA. Start again if the SHA changed.
3. With Driver Station disabled, have the team run `./gradlew deploy` for that
   candidate from the laptop. Confirm the Driver Station shows the expected software and devices.
   Use the team's normal chassis checkout procedure, including verifying module
   response on blocks before driving in a clear test area. Exercise enable and
   disable, low-speed teleop, and the team's agreed autonomous smoke test.
   Exercise any hardware behavior affected by the promotion.
4. Record the candidate SHA, tester, checks performed, and results on the PR.
   A member of `Team8727/mentors` opens the Actions run and approves the
   `chassisbot-test` environment after reviewing passing hardware evidence.
   If a new candidate SHA appears, repeat the physical check and sign-off.

Use a merge commit for competition promotions to retain the `dev` history. Sync
`main` back into `dev` through a PR after a promotion so the next promotion
can meet the up-to-date branch requirement.

## GitHub configuration

Require **Build and behavioral tests** and **Headless robot simulation** on both
protected branches, and **Competition approval** on `main`. Keep the branches
up to date before merging and require a fresh PR approval after new commits.
Configure the `chassisbot-test` environment with the mentors team as required
reviewers, prevent self-review, and disable administrator bypass. The
environment job records sign-off. The operator deploys from a local laptop.

When the competition code moves repositories, carry over the workflow files and
configure branch protection and the environment on the new repository. Verify
the simulator command and hardware evidence procedure against that robot. For
inline charts in a public repository, create `simulation-plots` once and give
GitHub Actions write access. This permanent branch is shared by all PRs. Keep
it and its commit history so links to charts from older runs keep working.

## Examples from other teams

- Team 8736 runs a required PR build with WPILib simulation-backed tests
  using a simulated Driver Station and controlled time.
  [The Mechanisms' test guidance](https://github.com/Mechanisms-Robotics/2026BlowerBot/blob/main/AGENTS.md)
- Team 5690 tested code in WPILib simulation and on the robot before requesting
  review, then used a separate release branch during competition.
  [SubZero Robotics' season recap](https://www.chiefdelphi.com/uploads/short-url/o0pW1bKemXy8XSe5SlEKcWkb2Rs.pdf#page=7)
