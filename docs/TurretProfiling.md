# Turret motion profiling

Why the 2026 turret tuning failed and the plan:
[diagnosis doc](https://claude.ai/artifact/3jhdx2tCGz1wKecmjV4uRt). The SPARK's on-board kP is duty
cycle per turret rotation (so March's gains were about 12x hotter than intended), and since
2026-03-25 the turret has run plain on-board position, where the SPARK ignores kS, kV and kA.

## How it works with `TurretConstants.kUseProfiledControl = true`

`TurretSubsystem.setAngle(...)` (both overloads, so every existing caller) runs `profiledTrack`:
each loop the requested angle goes through `wrapAngle`, `GoalVelocityEstimator` estimates how fast
it is moving (wrap jumps over 20 deg are ignored), and `ProfiledMechanismController` turns goal +
goal velocity into volts: trapezoid profile (600 deg/s, 2400 deg/s^2), kS/kV/kA feedforward, kP in
V per rotation, 2 V cap to start. 0 V when the command ends, and on the robot 0 V throughout if the CRT
boot solve failed (position not trusted). In sim the solve always fails (no absolute encoders), so
the sim turret trusts its known starting position instead. Logged under `Shooter/Turret/Profiled/*`.

With the flag off the turret runs the YAMS on-board PID exactly as before.

## Testing in sim (no robot)

Sim checks the logic: the profile, the turret's travel limits, the aim solver and the feed gate.
It cannot check friction, backlash, real gains or where balls land (there is no ball flight), so
the bench test below is still needed on the robot. The `Shooter/Feed/*` checks in steps 4 and 5
need the shot-on-the-fly fixes (PR 24) merged; before that, check only the turret.

1. Set `TurretConstants.kUseProfiledControl = true` **in your local copy only** (do not commit it),
   then start the simulator (WPILib: Simulate Robot Code) with a controller plugged in. Open
   AdvantageScope connected to the sim.
2. Check `Shooter/Turret/CRT/Status` is a failed solve and
   `Shooter/Turret/Profiled/PositionTrusted` is true once a turret command runs. Before this fix it
   stayed false and the turret put out 0 V.
3. Enable teleop. Arm with Back (`Demo/Enabled` is on by default). Hold RB for a manual shot:
   `Shooter/Turret/Profiled/ReferenceDeg` should ramp smoothly to `GoalDeg` (no jump), and
   `AppliedVolts` should never pass the 2 V cap. Sim gains are not real gains, so a lag here is fine.
4. Drive so the needed aim swings past +155 deg or -90 deg. The turret stops at the soft limit,
   and `Shooter/Feed/Feeding` stays false while the aim is outside the window.
5. Tag shot: set `Demo/TargetTagId` on the dashboard to a field tag the front or back sim camera
   can see, then hold RT. The turret tracks the tag while you strafe and rotate, and
   `Shooter/Feed/Feeding` goes true only after the turret, hood and flywheel errors
   (`Shooter/Feed/*ErrorDeg`, `FlywheelErrorRPM`) are inside 2 deg / 1 deg / 30 RPM.
6. Press B (safe stop, once the crowd-shot PR 23 is merged) or release the trigger: feeders and turret go to
   0 V that loop.
7. Set the flag back to false before you commit anything.

## Bench test (robot on blocks, shooter disarmed, no balls)

1. Boot and check `Shooter/Turret/CRT/Status` is a solve and `Shooter/Turret/angle` matches the
   sharpie marks at 0, +90 and -90 deg. Turn the turret by hand through its full travel; note any
   binding. Brake it and rock the ring to estimate backlash in degrees.
2. Set the flag true (cap 2 V). Enable: turret holds 0 deg. D-pad snaps (0, +/-45, +/-90) move the
   right way and stop at the soft limits (-90 / +155 deg).
3. SysId (quasistatic 0.5 V/s, dynamic 3 V, inside the soft limits) for kS, kV, kA.
4. kP = 0: `ReferenceDeg` and `Shooter/Turret/angle` overlay within a few degrees on a 90 deg snap.
   Then kP until a 45 deg snap settles within 1 deg in 0.3 s with under 2 deg overshoot.
5. Raise the cap to 8-10 V, then the profile limits if moves feel slow.
6. Tag lock: spin the robot in place at about 90 deg/s with the tag held; turret error under 2 deg.
