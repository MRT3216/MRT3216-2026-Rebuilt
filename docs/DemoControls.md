# Demo controls: one map for Anubis and Rohpa

Both robots intake and shoot, so one driver learns one map. Driver controller only. Status: approved by
Daniel (Dec 13). Rohpa is matching it.

## Map

| Control | Action | Notes |
|---|---|---|
| Left stick | Drive | Speed set by the speed mode |
| Right stick X | Rotate | |
| **Back** | Arm / disarm the shooter (new for Rohpa; was A) | Nothing shoots until armed, **but only while `Demo/Enabled` is on**. With it off, arming does not apply, shooting is not gated and the LEDs are purple: do not rely on Back to prevent a shot. Disable always disarms. |
| **B** | Safe-stop (new) | Stops flywheel and feeder and disarms, from any state. Press it first if anything looks wrong. |
| **X** | Toggle SLOW 30% / NORMAL 50% (new) | FAST 80% is off by default and only reachable after the `Demo/AllowFast` dashboard switch is turned on; then X cycles SLOW, NORMAL, FAST. Resets to NORMAL on disable. With `Demo/Enabled` off, X goes back to the defence LEDs. |
| **LT** (hold) | Aim at the tag, no shot | Anubis: turret and drivetrain turn to the tag. Rohpa: drivetrain turns to the tag. |
| **RT** (hold) | Tag shot: aim and shoot at the tag | Needs armed (when `Demo/Enabled` is on) and a fresh RT press with a recent tag sighting. RT aims by itself on both robots; LT is only an optional pre-aim before firing. |
| **RB** (hold) | Manual shot (no tag) | Uses the preset selected when RB goes down (changing it mid-shot has no effect; release RB first). Needs armed (when `Demo/Enabled` is on). **Does nothing (0 RPM, no feeding) until the dashboard switch `Demo/ManualShotCommissioned` is turned on** after the presets are tuned; a preset with a NaN value also stays at 0 RPM. B always wins over every other shooter button. |
| **Right stick click** | Manual preset: steps SHORT, MEDIUM, FAR, SHORT | Rumble ticks once for SHORT, twice for MEDIUM, three times for FAR. SHORT is selected after every disable. The selection is logged (`Demo/Preset/Selected`); it is not shown on the LEDs yet. Hard maximums in code (3600 RPM, 14 degree hood). Values are placeholders to tune on the robot. Anubis only for now. |
| **D-pad** (hold) | Demo routines off the demo tag: Up = orbit, Down = step-back, Left = seek and volley, Right = pirouette | Anubis only. Needs enabled teleop, `Demo/Enabled` on, the shooter armed, and a fresh press with B up. Release, B or disarming stops it at once. See "Demo routines" below. |
| **LB** (hold) | Intake (new for Anubis; was LT) | |
| **Y** | Eject / unjam (new for Anubis; was LB and B) | |
| **A** | Anubis: agitate the intake. Rohpa: unused. | Anubis only (intake pivot). |
| **Start** (hold 1 s) | Reset gyro heading | Held, not tapped, because Start sits next to Back (arm). |

## Demo routines (Anubis)

Hold a D-pad arrow to run one. Each starts by spinning slowly until the demo tag is in view, then turns
the front (turret home) to face the can. Nothing fires unless that ends with a fresh sighting and the
front within 6 degrees of the can; a seek that times out (11 s) or a face that does not finish ends the
routine, and a tag that shows up afterwards starts nothing (press again). Everything is relative to the
tag, so no field is needed.

- **Left: seek and volley.** Faces the can and fires for 5 s.
- **Up: orbit.** Moves onto a band 1.5 to 2.5 m from the can (it holds 0.1 m inside the edges, aiming
  but not firing), then swings back and forth on an arc (30 degrees each way from where it started)
  while the turret tracks and shoots on the move. Up to 30 s. It fires only while truly inside the
  1.5 to 2.5 m band; if it cannot get there in 3 s the routine ends.
- **Down: step-back.** Drives to 1.5 m, 2.25 m and 3 m from the can (aiming, not firing) and shoots
  3 s at each one only after arriving. A station not reached within 4 s ends the routine.
- **Right: pirouette.** Stays in place and sways its heading 60 degrees either side of the can on a
  4 s cycle while the turret stays locked on and fires. 16 s.

Orbit and step-back only start between 1.25 m and 3.0 m from the can. Start there.

Runs only in enabled teleop, with `Demo/Enabled` on and the shooter armed (never ungated, never in
autonomous). It takes over the drive with a stop. Stops at once on release, B, disarming,
`Demo/Enabled` turned off, the tag not seen for 10 s, a bad (non-finite) pose, or the robot getting
more than 2 m from where it started. RB and the right stick click are refused while an arrow is held.

Limits on every routine: at most 1 m/s and the speed mode (SLOW 30% / NORMAL 50%), at most 2 rad/s
of turn, and a gentle speed-up limit.

**Clear space.** The robot center may travel up to 2 m from its start (the tests check that every
allowed start stays inside that). Add half the robot's diagonal (about 0.5 m) and stopping distance
(about 0.2 m at 1 m/s): keep everyone outside a circle of at least 3 m radius (6 m across) around
the start point. The can is at 1.25 to 3 m from the start, so it can sit inside that circle.
**The shot does not go only at the can**: a miss or an overshoot flies on past it. Keep people out
of the firing area as well, which means out of the line from the robot through the can and well to
each side of it, not just behind the can. Use a border everyone knows and someone on B.

While `Demo/Enabled` is on (and while a routine is running), vision pose fusion is off: the tag on
the can is not where the field layout puts that ID, so fusing it would drag the robot's pose and
heading. The tracker and the routines run on odometry alone. A tag frame counts as a sighting only
within 0.3 s of when the camera captured it, and is placed with the robot's pose at that moment.

## Rumble (same on both)

- Short buzz: demo tag first seen.
- Double buzz: tag shot started.
- Long buzz: armed and the held tag has not been seen for 2 s (target going stale).

## LED colors (same on both)

- Breathing red: disarmed. Red with blue segments: disarmed, tag in view.
- Solid amber: armed. Amber with blue segments: armed, tag in view.
- Solid green: aiming at the tag. White strobe: manual shot. Fast orange strobe: low battery.
- Solid purple: demo gating is off (shooting not gated by arming). Purple with blue segments: gating off and tag in view.

## Where the robots differ

- **Anubis has a turret and a hood.** The turret finds the tag and the drivetrain turns only when the
  tag is outside the turret's travel. A manual preset sets turret angle, hood angle and RPM.
- **Rohpa has no turret.** The whole robot turns to the tag (shooter and cameras are on the back).
  A pivot sets the shooter angle, like a hood, and the flywheel runs at one fixed speed, so a Rohpa
  preset is a pivot angle only.
- Anubis has an intake pivot, so it keeps the A agitate button. Rohpa has break beams on its intake
  and feeder, and its climber is on the operator controller.
- Rohpa drops its demo-time extras: Back no longer toggles invert-controls, the right stick no longer
  toggles speaker-oriented driving, and the old X/Y/Start angle presets (speaker, podium, pass) move to
  the D-pad. Its intake becomes a hold (it was a toggle on LB). Start is the gyro reset.
- Speeds, arming, safe-stop, rumble and LED meanings stay identical.

## Open choices for Daniel

1. Move intake to LB (Anubis) and arming to Back (Rohpa).
2. Safe-stop on B, with unjam moving to Y.
3. Speed mode on X.
