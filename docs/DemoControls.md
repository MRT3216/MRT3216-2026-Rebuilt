# Demo controls: one map for Anubis and Rohpa

Both robots intake and shoot, so one driver learns one map. Driver controller only. Status: proposed,
waiting for Daniel's yes on the buttons marked (new).

## Map

| Control | Action | Notes |
|---|---|---|
| Left stick | Drive | Speed set by the speed mode |
| Right stick X | Rotate | |
| **Back** | Arm / disarm the shooter (new for Rohpa; was A) | Nothing shoots until armed, **but only while `Demo/Enabled` is on**. With it off, arming does not apply, shooting is not gated and the LEDs are purple: do not rely on Back to prevent a shot. Disable always disarms. |
| **B** | Safe-stop (new) | Stops flywheel and feeder and disarms, from any state. Proposed; confirm on the robot before relying on it. |
| **X** | Toggle SLOW 30% / NORMAL 50% (new) | FAST 80% is off by default and only reachable after the `Demo/AllowFast` dashboard switch is turned on; then X cycles SLOW, NORMAL, FAST. Resets to NORMAL on disable. Anubis loses the defence-LED button. |
| **LT** (hold) | Aim at the tag, no shot (**proposed remap for Anubis**; intake is on LT on this branch) | Anubis: turret and drivetrain turn to the tag. Rohpa: drivetrain turns to the tag. |
| **RT** (hold) | Tag shot: aim and shoot at the tag | Needs armed (when `Demo/Enabled` is on) and a recent tag sighting. RT aims by itself on both robots; LT is only an optional pre-aim before firing. |
| **RB** (hold) | Manual shot (no tag) | Uses the selected preset. Needs armed (when `Demo/Enabled` is on). |
| **D-pad** | Manual preset: Up = FAR lob, Right = MEDIUM, Down = SHORT toss | Shown on the LEDs and dashboard. |
| **LB** (hold) | Intake (**proposed remap for Anubis**; the code on this branch still has intake on LT) | |
| **Y** | Eject / unjam (**proposed remap for Anubis**; the code on this branch still has eject on LB) | |
| **A** | Anubis: agitate the intake. Rohpa: unused. | Anubis only (intake pivot). |
| **Start** (hold 1 s) | Reset gyro heading | Held, not tapped, because Start sits next to Back (arm). |

## Dashboard (Anubis)

In Elastic, download the **elastic-demo-layout** layout from the robot. It leaves out the clock, hub
shifts, alliance and field map. Go down the **Demo setup** tab first (demo limits on, target tag number, auto
set to None), then drive on **Demo**. The robot starts with an auto selected, so pick None every time it
restarts. For matches and tuning, use **elastic-layout**, and turn demo limits off for a real match.

**RB always fires when the shooter is armed.** The D-pad presets and the switch that locks RB until they are
tested are not connected to the buttons yet, so the dashboard does not show them. Until they are, RB fires at
one fixed speed.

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
