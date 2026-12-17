# Anubis demo bot: build plan

Goal: make Anubis a safe, impressive demo robot. It locks onto one AprilTag on a garbage can and
shoots into it, has a manual crowd shot, fast and slow driving, readable LEDs, and CAN diagnostics.
Work lives on the `DemoMode` branch. Each phase below is one small PR.

## Already done (PR 14)

- CAN bus and power-rail logging with alerts (`util/CanDiagnostics`).
- Single-tag target (`TagTargetTracker`): tag ID `Demo/TargetTagId`, held 10 s after the tag is lost.
- `DemoMode`: 50% drive cap, shooter must be armed with Back, disarmed on every disable.
- RT = hybrid aim and shoot at the tag (armed and tag seen). RB = fixed-speed shot (armed).

## Tag mounting (decided)

Mount the tag on the **side of the can**, upright on a flat board just below the rim. The opening is
then a fixed offset above the tag, so one constant replaces the guessed 0.5 m. Measure it from the tag
center up to the middle of the opening (and aim a bit past the near rim). The tag must face the robot,
so shots come from the tag's side of the can. Keep the board flat and matte, and use the tag family
and size the PhotonVision pipeline is set for.

## Risk tiers

- **light**: docs, logging, dashboard, cleanup. Self-merge when CI and the reviewer are clear.
- **standard**: LEDs, rumble, dashboard, targeting logic that cannot move a mechanism.
- **high-risk** (`Tier: high-risk` line, Daniel reviews): anything that changes drive speed or
  acceleration, shooter or turret output, arming, or autonomous driving. Needs a bench test with
  outputs disabled before the robot runs it.

CI minutes are short until Jan 1: draft PRs, push in batches.

## Phase 1: Show basics (standard)

1. **LED state machine.** One owner for LED state, priority order, readable from across a room:
   disabled and disarmed = slow red pulse, disabled idle "attract" pattern; enabled disarmed = solid
   red; armed = amber; tag seen = blue; locked on target (turret at setpoint, flywheel at speed) =
   green; shooting = white strobe; low battery = fast orange. Keep the existing aim-lock, defence and
   wave patterns as lower priority. Needs an `ArmedState` and `LockState` readout from `DemoMode`
   and the tracker.
2. **Rumble on tag found and on lock.** Short buzz when the tag is first seen, double buzz when the
   turret is on target. Also a long buzz if armed and the tag is lost for more than 2 s.
3. **Tag offset constant.** Replace `Demo/OpeningAboveTagMeters` default with the measured value,
   keep it tunable on the dashboard.
4. **Demo dashboard tab** (Elastic): armed, tag seen and age, distance to can, mode, battery, CAN
   utilization, "ready to fire". Select it in teleop.

## Phase 2: Drive modes (high-risk: drive control)

1. **Fast and slow toggle.** Cycle with a button: SLOW 30% (near crowds), NORMAL 50% (default), FAST
   80% (open space, on request). Cap the turn rate too. Show the mode on the LEDs (a corner color)
   and the dashboard.
2. **Acceleration limit** per mode (slew rate on the commanded speed) so the robot never lurches near
   people. Stricter in SLOW.
3. **Voltage-aware cap.** Scale the cap down when battery voltage sags, so a weak battery never causes
   a brownout during a demo.
4. Mode resets to NORMAL on disable.

## Phase 3: Manual crowd shot (high-risk: shooter output)

1. **Presets on the D-pad** (hold RB to shoot): SHORT toss, MEDIUM, FAR lob. Each is a turret angle,
   hood angle and RPM chosen on the robot, with hard maximums in code so the crowd shot can never
   exceed a safe speed or angle.
2. **Turret goes forward** (or a chosen "crowd" angle) with the drivetrain facing the crowd. No tag
   needed. Needs armed, plus a deliberate hold of RB for 0.5 s before the feeder runs.
3. **Safe-stop button.** One button stops the flywheel and feeder and disarms, from any state.
4. Log every manual shot (preset, RPM, hood) for review.

## Phase 4: Can shot calibration (standard, robot day)

1. Add a `CAN` lookup mode next to `HUB` and `PASS` in `ShootingLookupTable`, with a short table
   (distance, hood angle, time of flight) for the can's range, say 1.5 to 4 m.
2. Robot-day procedure: place the can at 1.5, 2.0, 2.5, 3.0, 3.5, 4.0 m; record the shot that lands;
   write the rows; check hit rate with `DemoTarget/Point` and shot distance in the log.
3. Use `CAN` mode for the tag shot instead of `HUB`.
4. Check the `CAN/*` logs on the same day: drive for 10 minutes and look for bus-off counts, error
   counts, devices dropping together, and any brownout.

## Phase 5: Targeting upgrades (standard; the first two change a binding, so high-risk)

1. **Tap to lock** (high-risk binding change): tap RT-side button to lock on and track the can; the
   shot still needs a held trigger.
2. **Multi-can**: D-pad cycles `Demo/TargetTagId` over a list of tag IDs (for example 1 to 3), shown
   on the LEDs and dashboard.
3. **Sighting checks**: reject sightings with high ambiguity or from a distance beyond the table; show
   "tag stale" when held but not seen.
4. **Single-camera preference**: use the camera with the best view of the tag to cut load; log which
   camera supplied each sighting.
5. **Unit tests** for `TagTargetTracker` with an injectable clock and tag source (the hold timer,
   filter and jump reset).
6. **Simulation**: place a simulated tag in PhotonVision sim so the lock-on can be tried with no robot.

## Phase 6: Show features (high-risk where it moves things)

1. **Show-off routine** (disarmed only; moves turret, hood, LEDs, spin in place at slow speed).
2. **Drive-to-can**: drive to a set distance in front of the tag, then stop (reuse PathPlanner's pose
   following, never faster than SLOW).
3. **Shot counter and "can made it" LED flash** if a shot beam or sensor is added later; for now just
   count shots fired.
4. **Demo operator checklist** (doc): arm, tag ID, can position, safe zone, who holds the safe-stop.

## Cleanup (light, any time)

- Delete unused methods: `FlywheelSubsystem` (`atSpeed`, `getSetpointRPM`, `getVelocityRPM`,
  `setToTunedVelocity`, `runToTunedVelocity`), `IntakeSystem` (`stow`, `stopRollers`),
  `ShooterSystem.interruptShooting`, `IntakePivotSubsystem.setAngleAndStop`, `Vision.getTargetX`,
  `ShootingLookupTable.getTimeOfFlight`, LED `setIntakingLEDCommand`. Check each is unused first.
- Keep the SysId and characterization commands.
- Remove the shoot-mode toggle plumbing (`currentShootMode`) and the two Bum Rush autos, or hide them
  in demo mode.

## Safety checks before any robot run

1. Bench test with outputs disabled: Back arms, disable disarms, RT and RB do nothing until armed.
2. Lift the robot on blocks for the first drive and shooter test.
3. Safe-stop button works from every state.
4. A spotter keeps people out of the shot line; shots go over a clear area.

## Open questions

- Preferred speeds for SLOW, NORMAL, FAST (30 / 50 / 80% proposed).
- Which tag IDs for multi-can, and how many cans.
- Which controller button owns each new function (LED mode, safe-stop, mode toggle, presets).
