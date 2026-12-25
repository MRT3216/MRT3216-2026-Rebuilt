# Motion profiling: intake pivot and turret

Why the 2026 tuning failed and the full plan:
[diagnosis doc](https://claude.ai/artifact/3jhdx2tCGz1wKecmjV4uRt). Short version: the SPARK's on-board
kP is in duty cycle per rotation (not volts), plain position mode ignores kS/kV/kA, MAXMotion hides
its reference, and the pivot's closed loop had kP = 0 and no feedforward.

## How it works now

`util/control/ProfiledMechanismController` runs on the roboRIO every 20 ms: a trapezoid profile toward
the goal, feedforward (kS, kV, kA, kG) from the profile, PD on the reference, a voltage cap, all in
**volts and mechanism rotations**. Output goes to the motor through YAMS as a voltage. Everything is
logged under `Intake/Pivot/Profiled/*`: plot `ReferenceDeg` against `Intake/Pivot/angle` in
AdvantageScope to see lag and overshoot.

**Feed sweep** (`util/control/FeedSweep`): once the spindexer starts feeding with the intake down, the
arm rises from deployed to stowed over `kSweepRiseSeconds` of feeding (pausing when feeding pauses),
with a small wiggle on top, pushing the last balls into the spindexer. Driver A runs the same sweep by
hand. Holding intake or eject keeps the arm down; the sweep starts when the button is let go.

**Blocked arm:** a deploy or stow that has not arrived after `kProfiledMoveTimeoutSeconds` (2 s) stops
at 0 V and logs `Intake/Pivot/Profiled/GaveUp`; the next intake press tries again. A sweep
that stays more than 5 deg from its goal for 2 s stops the same way (`Intake/Pivot/Sweep/GaveUp`).

Everything is behind `IntakeConstants.Pivot.kUseProfiledControl` (off). With it off the duty-cycle
commands run exactly as before.

## Bench test before turning it on (robot on blocks, no balls)

1. Motors off: move the arm by hand. `Intake/Pivot/absoluteAngle` reads 0 deg at the deploy stop,
   about 125 deg stowed, rises as the arm rises (else set `kAbsoluteEncoderInverted`), and does not
   jump anywhere in travel, including a few degrees below the stop.
2. Measure the arm's angle from horizontal at the deploy stop; set `kHorizontalAngle`.
3. Set `kUseProfiledControl = true` (cap is `kProfiledMaxVolts = 2.0`). Enable: arm stays put.
4. Hold LT (deploy) and A (sweep) briefly: motion is in the right direction and stops at the limits.
   Block the arm (padded prop, hands clear) and hold LT: it stops pushing after 2 s.
5. SysId (`sysId()` command) for kS, kV, kA, kG; then kP so a 45 deg move settles within 1 deg.
6. Raise the cap to 6-8 V, then tune `kSweepRiseSeconds` with balls so the arm reaches the top as the
   last ball feeds.
