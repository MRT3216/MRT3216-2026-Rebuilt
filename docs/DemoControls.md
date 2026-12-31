# Demo controls: one map for Anubis and Rohpa

Both robots intake and shoot, so one driver learns one map. Driver controller only. Status: approved by
Daniel (Dec 13). Rohpa is matching it.

## Map

| Control | Action | Notes |
|---|---|---|
| Left stick | Drive | Speed set by the speed mode |
| Right stick X | Rotate | |
| **Back** | Arm / disarm the shooter (new for Rohpa; was A) | Nothing shoots until armed, **but only while `Demo/Enabled` is on**. With it off, arming does not apply, shooting is not gated and the LEDs are purple: do not rely on Back to prevent a shot. Disable always disarms. |
| **B** | Safe-stop (new) | Stops flywheel, feeder and intake at once and disarms, from any state. It does not stop the driver from driving. During an auto that uses the shooter or the intake it cancels the whole auto, driving included. Press it first if anything looks wrong. |
| **X** | Toggle SLOW 30% / NORMAL 50% (new) | FAST 80% is off by default and only reachable after the `Demo/AllowFast` dashboard switch is turned on; then X cycles SLOW, NORMAL, FAST. Resets to NORMAL on disable. With `Demo/Enabled` off, X goes back to the defence LEDs. |
| **LT** (hold) | Aim at the tag, no shot | Anubis: turret and drivetrain turn to the tag. Rohpa: drivetrain turns to the tag. |
| **RT** (hold) | Tag shot: aim and shoot at the tag | Needs armed (when `Demo/Enabled` is on) and a fresh RT press with a recent tag sighting. RT aims by itself on both robots; LT is only an optional pre-aim before firing. |
| **RB** (hold) | Manual shot (no tag) | Uses the preset selected when RB goes down (changing it mid-shot has no effect; release RB first). Needs armed (when `Demo/Enabled` is on). **Does nothing until the dashboard switch `Demo/ManualShotCommissioned` is turned on**, and turning it off stops a running shot. The switch starts off, but a dashboard left connected through a robot restart may send its old value, so check it before every demo. B always wins over every other shooter button. |
| **D-pad** | Manual preset: Up = FAR lob, Right = MEDIUM, Down = SHORT toss | SHORT is selected after every disable. The selection is logged and gives a rumble tick; it is not shown on the LEDs yet. Hard maximums in code (3600 RPM, 14 degree hood). The robot uses only the numbers in `ManualShotPresets.java`; the dashboard cannot change them. **A preset shoots only if its exact numbers are also in the `kTested` list there**; the list is empty until the block test, so RB does nothing at a demo until then. To tune: deploy with `kTunePresets` set to true, edit them under `/Tuning/Demo/Preset` in a clear lane, write the final numbers in `Preset` and add `new Snapshot(Preset.SHORT, turretDeg, hoodDeg, rpm)` to `kTested` for each tested preset (turret, hood, RPM), set it back to false and deploy again. |
| **LB** (hold) | Intake (new for Anubis; was LT) | |
| **Y** | Eject / unjam (new for Anubis; was LB and B) | |
| **A** | Anubis: agitate the intake. Rohpa: unused. | Anubis only (intake pivot). |
| **Start** (hold 1 s) | Reset gyro heading | Held, not tapped, because Start sits next to Back (arm). |

**First 10 seconds after the robot code starts (Anubis):** nothing shoots and Back does not arm, with `Demo/Enabled`
on or off. A press in that time is ignored: afterwards, let go and press Back again, then RT or RB. This also covers a
code restart while the robot is enabled and buttons are held. An auto shot waits for it; with `Demo/Enabled` off the auto
shot then starts by itself. The wait is there because CTRE's motor library can bring back an old motor command about 3 s
after it starts. It covers shooting only: driving, intake (LB), agitate (A) and eject (Y) work at once, so still give the
code 10 s before enabling.

**Autos (Anubis):** while `Demo/Enabled` is on, an auto drives but does not spin up or shoot until someone
presses Back, and enabling always starts disarmed. Disarming mid-shot stops the shooter, and that shot does
not restart. Disarming does not stop the intake: in an auto only B, disabling, or the end of the auto does. Autos aim at the field hub, not the demo tag. With `Demo/Enabled` off they shoot as in a match.

## Dashboard (Anubis)

In Elastic, download the **elastic-demo-layout** layout from the robot. It leaves out the clock, hub
shifts, alliance and field map. Go down the **Demo setup** tab first (demo limits on, RB shots, target tag
number, auto set to None), then drive on **Demo**. The robot starts with an auto selected, so pick None every
time it restarts. For matches and tuning, use **elastic-layout**, and turn demo limits off for a real match.

**RB is locked until you allow it.** Step 3 on **Demo setup** is the `Demo/ManualShotCommissioned` switch. Even
with it on, RB shoots only a preset that is in the tested list, which is empty until the block test. **Demo**
shows which preset RB will use (D-pad).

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
