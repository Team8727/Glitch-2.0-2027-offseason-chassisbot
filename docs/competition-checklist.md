# Competition checklist — chassisbot pit wall

Print this. Sized for a 2-3 person pit crew. Full program, failure-mode
table, and battery policy: `team/reliability_program.md` in
Glitch-2.0-Agent-Context. Logging contract: `docs/power-health-logging.md`.

## Pre-power (before enabling, every session)

From `docs/wiring.md` pre-power checklist, plus:

- [ ] Battery state = `charged` in the tracker, score >= 70
- [ ] All CAN connectors seated, strain relief intact, no chafed cables
- [ ] Wheels/modules undamaged, nothing loose in the mechanism

## Pre-match (10 min — pit lead + programmer)

- [ ] Elastic `Vision/Active` true and accepted-measurement count rising
- [ ] Device count in Tuner X / logs matches `docs/robot-config.md`
      (12 module devices + Pigeon + CANdle); no unexplained sticky faults
- [ ] DS shows the expected code version (promotion candidate)
- [ ] CANivore peak utilization last match < 70% (else tell the lead)
- [ ] Driver station: joysticks mapped, estop works, schedule confirmed

## Between matches (5 min — battery/electrical + programmer)

- [ ] Swap in a charged, logged battery; used battery onto charger now
- [ ] Tracker: `checkin <serial> --match "<event> Q<n>" --min-v <lowest V>`
      then `charge <serial>` when on the charger
- [ ] Reseat/wiggle-test any connector flagged by the last match report
- [ ] Run the Biocore uploader (one click) — queue offline if no network;
      never delete roboRIO logs
- [ ] Read the Discord tech embed with the drive team; assign each
      flagged item an owner before the next match

## Failure triage (in order — do not skip steps)

1. **No power / rebooting:** battery voltage + terminals + main breaker.
   Check tracker score and last `--min-v`; swap battery before debugging code.
2. **Enabled but one system dead:** Elastic health topics first
   (device present? vision active? loop time sane?), then the match
   report's disconnect window timestamps.
3. **Drives but scores nothing:** pose/vision seeding (X button re-seed),
   then mechanism intent vs. current in the log.
4. **Intermittent anything:** battery sag and CAN disconnects from the
   last report before changing code. Code changes at comp go through
   `dev` + lead review (see `docs/approval-workflows.md`).

## Spares kit (audit before every event)

- [ ] Charged spare batteries (tracker `list --available` >= 2)
- [ ] CAN cables (multiple lengths), CANivore terminators, zip ties
- [ ] 1 spare drive motor, 1 spare steer motor, 1 CANcoder, 1 Pigeon 2
- [ ] CANdle/LED strip section + driver board
- [ ] Spare radio (pre-configured), ethernet + USB-C cables
- [ ] Backup DS laptop with uploader configured (same git auth)
- [ ] Battery charger(s) + IR tester, terminal hardware, heat shrink
- [ ] TQ wrench, hex keys, multimeter

## Post-match (3 min — programmer)

- [ ] Upload confirmed (or queued offline) in Biocore-logs
- [ ] Battery check-in recorded with the match label
- [ ] Discord report read; top fault has an owner + a next check
