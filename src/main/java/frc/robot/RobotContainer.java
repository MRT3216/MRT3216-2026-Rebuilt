// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;
import static frc.robot.subsystems.shooter.ShooterConstants.kRPMFudgeRPM;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.net.WebServer;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.DemoRoutines;
import frc.robot.commands.DriveCommands;
import frc.robot.constants.Constants;
import frc.robot.constants.FieldConstants;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.intake.IntakeConstants;
import frc.robot.subsystems.intake.IntakePivotSubsystem;
import frc.robot.subsystems.intake.IntakeRollersSubsystem;
import frc.robot.subsystems.lights.*;
import frc.robot.subsystems.shooter.FlywheelSubsystem;
import frc.robot.subsystems.shooter.HoodSubsystem;
import frc.robot.subsystems.shooter.KickerSubsystem;
import frc.robot.subsystems.shooter.ShooterConstants.HybridAimingConstants;
import frc.robot.subsystems.shooter.ShooterConstants.ShootMode;
import frc.robot.subsystems.shooter.SpindexerSubsystem;
import frc.robot.subsystems.shooter.TurretSubsystem;
import frc.robot.subsystems.vision.TagTargetTracker;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOPhotonVision;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;
import frc.robot.systems.IntakeSystem;
import frc.robot.systems.ShooterSystem;
import frc.robot.util.AllianceFlipUtil;
import frc.robot.util.DemoMode;
import frc.robot.util.DemoShotControls;
import frc.robot.util.HoldUnlessBlocked;
import frc.robot.util.HubShiftUtil;
import frc.robot.util.ManualShotPresets;
import frc.robot.util.RobotMapValidator;
import frc.robot.util.RumbleFeedback;
import frc.robot.util.shooter.ShootingLookupTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 *
 * <p>Container for robot subsystems, commands and button bindings.
 */
public class RobotContainer {
    // region Subsystems & systems

    // Subsystems
    private final Drive drive;
    private final Vision vision;
    private final FlywheelSubsystem flywheelSubsystem = new FlywheelSubsystem();
    private final KickerSubsystem kickerSubsystem = new KickerSubsystem();
    private final TurretSubsystem turretSubsystem = new TurretSubsystem();
    private final SpindexerSubsystem spindexerSubsystem = new SpindexerSubsystem();
    private final HoodSubsystem hoodSubsystem = new HoodSubsystem();
    private final IntakePivotSubsystem intakePivotSubsystem = new IntakePivotSubsystem();
    private final IntakeRollersSubsystem intakeRollersSubsystem = new IntakeRollersSubsystem();
    private final LEDSubsystem ledSubsystem = new LEDSubsystem();
    // Assigned in the constructor after drive and vision exist.
    private TagTargetTracker tagTarget;

    // Aggregated shooter system
    private final ShooterSystem shooterSystem =
            new ShooterSystem(
                    flywheelSubsystem, kickerSubsystem, spindexerSubsystem, turretSubsystem, hoodSubsystem);

    private final IntakeSystem intakeSystem =
            new IntakeSystem(intakeRollersSubsystem, intakePivotSubsystem);

    // Controller
    private final CommandXboxController driverController = new CommandXboxController(0);

    // The one owner of driver rumble (priorities keep cues from cutting each other off).
    private final RumbleFeedback rumble =
            new RumbleFeedback(v -> driverController.setRumble(RumbleType.kBothRumble, v));

    /**
     * Current shoot mode — toggled by the Y button during teleop. Starts at {@link ShootMode#FULL}
     * (full SOTF). Pressing Y toggles to {@link ShootMode#FULL_STATIC} (turret locked at 0°, no lead
     * compensation) and back. Read by {@code aimAndShoot} each loop cycle so changes take effect
     * immediately, even mid-shot. take effect immediately, even mid-shot.
     */
    private ShootMode currentShootMode = ShootMode.FULL;

    // Dashboard inputs (initialized by setupAutoChooser when enabled)
    private LoggedDashboardChooser<Command> autoChooser;

    // endregion

    // region Constructor

    /** The container for the robot. Contains subsystems, OI devices, and commands. */
    public RobotContainer() {
        // Validate RobotMap wiring early at startup and warn if duplicate IDs are
        // found.
        WebServer.start(5800, Filesystem.getDeployDirectory().getPath());
        // Force VisionConstants class-load (parses AprilTag JSON) at startup so the
        // first Vision.periodic() call does not eat the ~250-500ms file I/O cost.
        frc.robot.subsystems.vision.VisionConstants.aprilTagLayout.getFieldLength();
        RobotMapValidator.validate();

        switch (Constants.getMode()) {
            case REAL:
                {
                    // Real robot, instantiate hardware IO implementations
                    drive =
                            new Drive(
                                    new GyroIOPigeon2(),
                                    new ModuleIOTalonFX(TunerConstants.FrontLeft),
                                    new ModuleIOTalonFX(TunerConstants.FrontRight),
                                    new ModuleIOTalonFX(TunerConstants.BackLeft),
                                    new ModuleIOTalonFX(TunerConstants.BackRight));

                    vision =
                            new Vision(
                                    drive::addVisionMeasurement,
                                    new VisionIOPhotonVision(
                                            VisionConstants.cameraFrontName, VisionConstants.robotToCameraFront),
                                    new VisionIOPhotonVision(
                                            VisionConstants.cameraLeftName, VisionConstants.robotToCameraLeft),
                                    new VisionIOPhotonVision(
                                            VisionConstants.cameraRightName, VisionConstants.robotToCameraRight),
                                    new VisionIOPhotonVision(
                                            VisionConstants.cameraBackName, VisionConstants.robotToCameraBack));

                    break;
                }
            case SIM:
                {
                    // Sim robot, instantiate physics sim IO implementations
                    drive =
                            new Drive(
                                    new GyroIO() {},
                                    new ModuleIOSim(TunerConstants.FrontLeft),
                                    new ModuleIOSim(TunerConstants.FrontRight),
                                    new ModuleIOSim(TunerConstants.BackLeft),
                                    new ModuleIOSim(TunerConstants.BackRight));

                    // Use only front + back cameras in sim to keep the loop under
                    // 20ms. PhotonVision's VisionSystemSim is CPU-heavy (~8-10ms per
                    // camera); 4 cameras blow the budget. Two cameras still give full
                    // 360° pose-estimation coverage for testing.
                    vision =
                            new Vision(
                                    drive::addVisionMeasurement,
                                    new VisionIOPhotonVisionSim(
                                            VisionConstants.cameraFrontName,
                                            VisionConstants.robotToCameraFront,
                                            drive::getPose),
                                    new VisionIOPhotonVisionSim(
                                            VisionConstants.cameraBackName,
                                            VisionConstants.robotToCameraBack,
                                            drive::getPose));

                    break;
                }

            default:
                {
                    // Replayed robot, disable IO implementations
                    drive =
                            new Drive(
                                    new GyroIO() {},
                                    new ModuleIO() {},
                                    new ModuleIO() {},
                                    new ModuleIO() {},
                                    new ModuleIO() {});
                    // (Use same number of dummy implementations as the real robot)
                    vision =
                            new Vision(
                                    drive::addVisionMeasurement,
                                    new VisionIO() {},
                                    new VisionIO() {},
                                    new VisionIO() {},
                                    new VisionIO() {});
                    break;
                }
        }

        // Demo target: lock onto one chosen AprilTag (Demo/TargetTagId on the dashboard).
        tagTarget = new TagTargetTracker(drive::getPose);
        vision.setTagTracker(tagTarget);
        // In demo mode the demo tag is not where the field layout puts that ID, so its pose estimates
        // would drag the robot's pose and heading. The routines and tracker need only odometry.
        // Also off for the loop a running routine takes to notice demo mode was switched off.
        vision.setPoseFusionEnabled(
                () -> !DemoMode.isEnabled() && (demoRoutines == null || !demoRoutines.isRunning()));

        // Register auto commands
        NamedCommands.registerCommand("Run Intake", intakeSystem.dutyCycleIntake());
        NamedCommands.registerCommand(
                "Aim and Shoot",
                shooterSystem.aimAndShoot(
                        () -> drive.getPose(),
                        () -> drive.getChassisSpeeds(),
                        () -> AllianceFlipUtil.apply(FieldConstants.Hub.innerCenterPoint),
                        3,
                        ShootingLookupTable.Mode.HUB,
                        () -> currentShootMode));
        // Autos use the non-hybrid aimAndShoot so the drivetrain is free for
        // PathPlanner path-following. "Hybrid Aim and Shoot" is kept as an
        // alias that points to the same turret-only command.
        NamedCommands.registerCommand(
                "Hybrid Aim and Shoot",
                shooterSystem.aimAndShoot(
                        () -> drive.getPose(),
                        () -> drive.getChassisSpeeds(),
                        () -> AllianceFlipUtil.apply(FieldConstants.Hub.innerCenterPoint),
                        3,
                        ShootingLookupTable.Mode.HUB,
                        () -> currentShootMode));
        NamedCommands.registerCommand("Agitate", intakeSystem.dutyCycleAgitate());
        NamedCommands.registerCommand("Stop Shooter", shooterSystem.stopShooting());

        setupAutoChooser();
        configureDefaultCommands();
        configureButtonBindings();
    }

    // endregion

    /** Pick a manual preset and give a short rumble tick as confirmation. */
    /** Fallback shot target when no demo tag has been seen: the alliance hub. */
    private static edu.wpi.first.math.geometry.Translation3d hubTarget() {
        return AllianceFlipUtil.apply(FieldConstants.Hub.innerCenterPoint);
    }

    // Last sighted tag position, shared by the drivetrain aim and the shooter so both always steer
    // at the same point. The hub is only used before any tag has ever been seen.
    private edu.wpi.first.math.geometry.Translation3d lastSeenTag;

    private edu.wpi.first.math.geometry.Translation3d demoTarget() {
        tagTarget.getTarget().ifPresent(t -> lastSeenTag = t);
        return lastSeenTag != null ? lastSeenTag : hubTarget();
    }

    // region Default commands

    private void configureDefaultCommands() {
        // Hybrid drive default: drivetrain auto-rotates toward the hub when
        // the driver holds right trigger (aimEnabled). Full manual control
        // otherwise. Speed is reduced to kShootingSpeedScalar while the
        // feeder is actively running (RT held + shift active).
        // See docs/HybridAiming.md.
        drive.setDefaultCommand(
                DriveCommands.joystickDriveAimAtTarget(
                        drive,
                        () -> -driverController.getLeftY(),
                        () -> -driverController.getLeftX(),
                        () -> -driverController.getRightX(),
                        () ->
                                // Demo bindings use the shared last-seen tag; other modes keep the
                                // original behavior (live tag, hub when none is in view).
                                (shotControls != null
                                                ? demoTarget()
                                                : tagTarget.getTarget().orElse(hubTarget()))
                                        .toTranslation2d(),
                        () -> drive.getPose(),
                        // The real demo bindings turn the drivetrain only while a tag shot or the LT
                        // aim is actually running; other modes keep the raw trigger behavior.
                        () ->
                                shotControls != null
                                        ? shotControls.isAimActive()
                                        : driverController.getRightTriggerAxis() > 0.5,
                        () ->
                                DemoMode.speedScalar()
                                        * ((driverController.getRightTriggerAxis() > 0.5
                                                        && HubShiftUtil.getShiftedShiftInfo().active())
                                                ? HybridAimingConstants.kShootingSpeedScalar
                                                : 1.0)));

        // Kicker should stop (do not coast) when idle — use persistent stopHold()
        // so the subsystem remains at zero output when no one owns it.
        kickerSubsystem.setDefaultCommand(kickerSubsystem.stopHold());

        // Turret holds at home (0°) when not actively shooting. The hybrid
        // aim-and-shoot commands (RT / LT) take over while the driver holds a
        // trigger — subsystem requirement preempts this default automatically.
        turretSubsystem.setDefaultCommand(
                turretSubsystem.setAngle(Degrees.of(0)).withName("Turret_DefaultStow"));

        // Hood returns to 0° when not actively shooting — prevents decapitation
        // under the trench. Hood tracking only happens inside aimAndShoot /
        // aimAndShootPass while the driver holds a trigger.
        hoodSubsystem.setDefaultCommand(
                hoodSubsystem.setAngle(Degrees.of(0)).withName("Hood_DefaultStow"));

        // Flywheel stays idle by default — it only spins when the driver
        // holds right trigger (hybridAimAndShoot commands exact LUT speed).
        flywheelSubsystem.setDefaultCommand(flywheelSubsystem.stopHold());

        // Let spindexer coast by default. Use the persistent stopHold() default
        // which disables closed-loop control and keeps the duty/voltage at zero
        // while scheduled (the motor idle mode is COAST so it will freewheel).
        spindexerSubsystem.setDefaultCommand(spindexerSubsystem.stopHold());

        // Ensure intake rollers default to stopped when no command is running —
        // they should not coast, so use the persistent stopHold() default.
        intakeRollersSubsystem.setDefaultCommand(intakeRollersSubsystem.stopHold());

        // Ensure intake pivot holds its commanded setpoint when no one owns it so
        // live tuning and dashboard writes persist.
        intakePivotSubsystem.setDefaultCommand(intakePivotSubsystem.set(0));
    }

    // endregion

    // region Button bindings

    private void configureButtonBindings() {
        if (Constants.tuningMode) {
            configureTestButtonBindings();
        } else {
            configureRealButtonBindings();
        }

        // Reset gyro to 0° when the Start button is pressed (available in both REAL and
        // SIM). Use the controller "start()" binding here intentionally — if you prefer
        // Back change the binding to driverController.back().
        driverController.start().onTrue(resetGyroZeroCommand());

        // Automatic feed sweep: once balls start feeding to the shooter with the intake down, the arm
        // rises slowly to stowed (pausing whenever feeding pauses) to push the last balls into the
        // spindexer. Only with profiled pivot control on.
        new Trigger(
                        () ->
                                IntakeConstants.Pivot.kUseProfiledControl
                                        && spindexerSubsystem.isFeeding()
                                        && intakeSystem.getState() == IntakeSystem.IntakeStates.Deployed)
                .onTrue(intakeSystem.feedSweep(spindexerSubsystem::isFeeding));
    }

    /**
     * Configure bindings used on the REAL robot (demo bot).
     *
     * <p><b>Driver:</b> Back = arm/disarm the shooter (demo safety), RT = aim at the demo tag and
     * shoot (needs armed and a recent tag sighting), LT = aim only, RB = manual crowd shot with the
     * preset picked by right stick click (armed only), LB = intake, Y = eject and unjam, A = agitate,
     * B = safe-stop, X = speed mode, D-pad (hold) = demo routines: Up orbit, Down step-back, Left seek
     * and volley, Right pirouette (armed only).
     */
    private DemoShotControls shotControls;
    private DemoRoutines demoRoutines;

    private void configureRealButtonBindings() {
        final java.util.function.Supplier<edu.wpi.first.math.geometry.Translation3d> demoTarget =
                this::demoTarget;

        // Shot-button rules (Back, RT, LT, RB, and B winning over them) live in DemoShotControls so
        // they can be tested without hardware.
        // The preset is read once when the manual shot starts, so preset clicks or dashboard edits during a
        // shot do not move the turret, hood or flywheel while the feeder runs. Release RB to change it.
        final double[] shot = new double[3];
        shotControls =
                new DemoShotControls(
                        driverController.back(),
                        driverController.b(),
                        driverController.rightTrigger(),
                        driverController.leftTrigger(),
                        driverController.rightBumper(),
                        DemoMode::canShoot,
                        tagTarget::hasTarget,
                        DemoMode::toggleArmed,
                        shooterSystem.hybridAimAndShoot(
                                () -> drive.getPose(),
                                () -> drive.getChassisSpeeds(),
                                demoTarget,
                                3,
                                ShootingLookupTable.Mode.HUB,
                                () -> currentShootMode),
                        shooterSystem.hybridAim(
                                () -> drive.getPose(),
                                () -> drive.getChassisSpeeds(),
                                demoTarget,
                                3,
                                ShootingLookupTable.Mode.HUB,
                                () -> currentShootMode),
                        // RB is refused while any D-pad direction is pressed in the same update.
                        () -> driverController.getHID().getPOV() != -1,
                        // RB press: validate and snapshot the selected preset in one step. A refused
                        // press (uncommissioned, bad value) schedules nothing and moves nothing.
                        () -> {
                            var taken = ManualShotPresets.Snapshot.take(ManualShotPresets.selected());
                            if (taken == null) {
                                return false;
                            }
                            shot[0] = taken.turretDeg();
                            shot[1] = taken.hoodDeg();
                            shot[2] = taken.rpm();
                            Logger.recordOutput("Demo/ManualShot/Preset", taken.preset().name());
                            return true;
                        },
                        // Live interlock while the shot runs: only the commissioning switch.
                        ManualShotPresets::isCommissioned,
                        shooterSystem
                                .manualShot(
                                        () -> Degrees.of(shot[0]),
                                        () -> Degrees.of(shot[1]),
                                        () -> RPM.of(shot[2]),
                                        0.5));
        // LEDs and rumble follow the commands that are actually running.
        Trigger tagShot = new Trigger(shotControls::isTagShotRunning);
        Trigger manualShot = new Trigger(shotControls::isManualShotRunning);

        // Right stick click: step the manual preset SHORT, MEDIUM, FAR, SHORT. The rumble ticks
        // once for SHORT, twice for MEDIUM, three times for FAR.
        ManualShotPresets.bindCycle(
                driverController.rightStick(),
                pattern -> rumble.request(RumbleFeedback.Priority.TAG_SEEN, pattern));

        // D-pad: hold-to-run demo routines off the demo tag (see DemoRoutines). Up = orbit,
        // Down = step-back, Left = seek and volley, Right = pirouette. Each needs demo mode on, the shooter armed
        // and a fresh press with B up; release, B (safe-stop disarms) or the leash stops it.
        demoRoutines =
                new DemoRoutines(
                        drive,
                        new DemoRoutines.DriveBase() {
                            @Override
                            public Pose2d getPose() {
                                return drive.getPose();
                            }

                            @Override
                            public void runVelocity(edu.wpi.first.math.kinematics.ChassisSpeeds speeds) {
                                drive.runVelocity(speeds);
                            }

                            @Override
                            public double getMaxLinearSpeedMetersPerSec() {
                                return drive.getMaxLinearSpeedMetersPerSec();
                            }

                            @Override
                            public double getMaxAngularSpeedRadPerSec() {
                                return drive.getMaxAngularSpeedRadPerSec();
                            }
                        },
                        new DemoRoutines.TagSource() {
                            @Override
                            public boolean hasTarget() {
                                return tagTarget.hasTarget();
                            }

                            @Override
                            public boolean seenWithin(double seconds) {
                                return tagTarget.seenWithin(seconds);
                            }

                            @Override
                            public java.util.Optional<edu.wpi.first.math.geometry.Translation3d> getTarget() {
                                return tagTarget.getTarget();
                            }
                        },
                        () ->
                                shooterSystem.hybridAimAndShoot(
                                        () -> drive.getPose(),
                                        () -> drive.getChassisSpeeds(),
                                        demoTarget,
                                        3,
                                        ShootingLookupTable.Mode.HUB,
                                        () -> currentShootMode),
                        () ->
                                shooterSystem.hybridAim(
                                        () -> drive.getPose(),
                                        () -> drive.getChassisSpeeds(),
                                        demoTarget,
                                        3,
                                        ShootingLookupTable.Mode.HUB,
                                        () -> currentShootMode));
        // Routines run only with demo mode on and the shooter armed (never ungated), and a press
        // while B is held does nothing.
        java.util.function.BooleanSupplier routineBlocked =
                () -> driverController.b().getAsBoolean() || !demoRoutines.canStart();
        HoldUnlessBlocked.bind(
                driverController.povUp(),
                routineBlocked,
                demoRoutines.build(DemoRoutines.Routine.ORBIT),
                null);
        HoldUnlessBlocked.bind(
                driverController.povDown(),
                routineBlocked,
                demoRoutines.build(DemoRoutines.Routine.STEP_BACK),
                null);
        HoldUnlessBlocked.bind(
                driverController.povLeft(),
                routineBlocked,
                demoRoutines.build(DemoRoutines.Routine.SEEK_AND_VOLLEY),
                null);
        HoldUnlessBlocked.bind(
                driverController.povRight(),
                routineBlocked,
                demoRoutines.build(DemoRoutines.Routine.PIROUETTE),
                null);

        // B: safe-stop. Disarms, stops the flywheel, kicker, spindexer and intake, and cancels any shot.
        driverController
                .b()
                .onTrue(
                        Commands.runOnce(() -> DemoMode.setArmed(false))
                                .andThen(shooterSystem.stopShooting())
                                // Also ends intake (LB), agitate (A) and eject (Y): the rollers and
                                // pivot fall back to their idle default commands.
                                .andThen(
                                        Commands.runOnce(
                                                () -> {}, intakeRollersSubsystem, intakePivotSubsystem))
                                .withName("SafeStop"));

        // LEDs: show armed state, tag in view, aiming, manual shot and low battery.
        ledSubsystem.setDemoPatternSupplier(
                () ->
                        DemoLedPattern.resolve(
                                RobotController.getBatteryVoltage() > 0.0
                                        && RobotController.getBatteryVoltage()
                                                <= Constants.RobotSafetyConstants.kLowBatteryVoltage,
                                manualShot.getAsBoolean(),
                                tagShot.getAsBoolean(),
                                DemoMode.isEnabled(),
                                DemoMode.isShooterArmed(),
                                tagTarget.seenWithin(0.5)));

        // Rumble: short buzz when the tag is first seen, double buzz when aiming starts, long buzz
        // when armed and the held tag has not been seen for 2 s (the target point is going stale).
        new Trigger(() -> tagTarget.seenWithin(0.5))
                .and(RobotModeTriggers.teleop())
                .onTrue(
                        Commands.runOnce(() -> rumble.request(RumbleFeedback.Priority.TAG_SEEN, 0.2)));
        tagShot.onTrue(
                Commands.runOnce(
                        () -> rumble.request(RumbleFeedback.Priority.AIMING, 0.15, 0.1, 0.15)));
        new Trigger(
                        () ->
                                DemoMode.staleTagWarning(
                                        DemoMode.isShooterArmed(),
                                        tagTarget.hasTarget(),
                                        tagTarget.seenWithin(2.0)))
                .and(RobotModeTriggers.teleop())
                .onTrue(Commands.runOnce(() -> rumble.request(RumbleFeedback.Priority.WARNING, 0.8)));

        // Left bumper: intake (hold). Y: eject the intake and unjam the shooter (hold).
        HoldUnlessBlocked.bind(
                driverController.leftBumper(),
                driverController.b(),
                intakeSystem.runIntake(),
                null);
        // Started only by a fresh Y press while B is up, so releasing B (safe-stop) with Y still
        // held never restarts the eject or the unjam.
        final Command ejectAndUnjam =
                intakeSystem.runEject().alongWith(shooterSystem.clearShooterSystem());
        driverController
                .y()
                .onTrue(
                        Commands.runOnce(
                                () -> {
                                    if (!driverController.b().getAsBoolean()) {
                                        ejectAndUnjam.schedule();
                                    }
                                }));
        driverController.y().onFalse(Commands.runOnce(ejectAndUnjam::cancel));

        // A: agitate (re-deploy arm + jog rollers) to dislodge stuck balls, then re-deploy.
        HoldUnlessBlocked.bind(
                driverController.a(),
                driverController.b(),
                intakeSystem.runAgitate(),
                intakeSystem.runDeploy());

        // X: speed mode. SLOW and NORMAL toggle; FAST joins the cycle only when the
        // Demo/AllowFast dashboard switch is on. Resets to NORMAL on disable.
        // With Demo/Enabled off, X keeps its old job: the defence LEDs while held.
        // Bound to the physical button's press, with demo mode checked at that moment, so turning
        // Demo/Enabled on while X is already held never changes the speed mode.
        driverController
                .x()
                .onTrue(
                        Commands.runOnce(
                                () -> {
                                    if (DemoMode.isEnabled()) {
                                        DemoMode.cycleSpeedMode();
                                    }
                                }));
        // The defence LEDs follow X held while demo mode is off, so toggling demo mode during a hold
        // starts or stops the strobe at once and never leaves it stuck.
        Trigger defenceButton = driverController.x().and(() -> !DemoMode.isEnabled());
        defenceButton.onTrue(ledSubsystem.setDefenceModeLEDCommand(() -> true));
        defenceButton.onFalse(ledSubsystem.setDefenceModeLEDCommand(() -> false));

        // ── Shift-end rumble ────────────────────────────────────────────
        // Pulse rumble once per second in the last 5s of each hub shift —
        // mirrors 6328's end-of-shift warning. remainingTime() counts down
        // within the current shift window (25-30s each), so each pulse fires
        // once per shift boundary. Both controllers rumble so driver and
        // the driver has situational awareness of shift transitions.
        for (int i = 1; i <= 5; i++) {
            final double seconds = i;
            new Trigger(() -> HubShiftUtil.getShiftedShiftInfo().remainingTime() < seconds)
                    .and(RobotModeTriggers.teleop())
                    .onTrue(
                            Commands.runEnd(
                                            () -> {
                                                driverController.setRumble(RumbleType.kRightRumble, 1.0);
                                            },
                                            () -> {
                                                driverController.setRumble(RumbleType.kRightRumble, 0.0);
                                            })
                                    .withTimeout(0.25));
        }
    }

    /**
     * Tuning-mode bindings use <b>only the driver controller</b> so a single person can test in the
     * pit. Triggers use <b>aim only</b> (no flywheel/feed) so balls aren't accidentally fired.
     *
     * <p><b>Driver:</b> RT = hybrid aim hub (no feed), LT = intake, D-pad Down = turret snap to max
     * travel (130°), D-pad Up/Left/Right/diagonals = turret snap angles, A = agitate, B = clear
     * shooter, X = test shoot, Y = toggle shoot mode, RB = +50 RPM fudge, LB = −50 RPM fudge. LED
     * bindings are disabled in tuning mode to save loop time.
     */
    private void configureTestButtonBindings() {
        // ── Driver: aiming ──────────────────────────────────────────────

        // Right trigger: hybrid aim at hub (turret clamped to asymmetric
        // travel limits, drivetrain heading assist). Aim only — no flywheel or feed.
        driverController
                .rightTrigger()
                .whileTrue(
                        shooterSystem.hybridAim(
                                () -> drive.getPose(),
                                () -> drive.getChassisSpeeds(),
                                () -> AllianceFlipUtil.apply(FieldConstants.Hub.innerCenterPoint),
                                3,
                                ShootingLookupTable.Mode.HUB,
                                () -> currentShootMode));
        // LED bindings are skipped in tuning mode to save loop time.

        // ── Driver: intake ──────────────────────────────────────────────

        // Left trigger: hold to intake (deploy arm + run rollers).
        driverController.leftTrigger().whileTrue(intakeSystem.runIntake());

        // D-pad down: snap turret to max travel limit (130°) for verifying
        // asymmetric range. Releases fall back to Turret_DefaultStow (0°).
        driverController.povDown().whileTrue(turretSubsystem.setAngle(Degrees.of(130)));

        // ── Driver: turret snap angles ──────────────────────────────────
        // D-pad directions snap the turret to fixed angles while held.
        // Releases fall back to the Turret_DefaultStow (0°) default command.
        driverController.povUp().whileTrue(turretSubsystem.setAngle(Degrees.of(0)));
        driverController.povLeft().whileTrue(turretSubsystem.setAngle(Degrees.of(90)));
        driverController.povRight().whileTrue(turretSubsystem.setAngle(Degrees.of(-90)));
        driverController.povUpLeft().whileTrue(turretSubsystem.setAngle(Degrees.of(45)));
        driverController.povUpRight().whileTrue(turretSubsystem.setAngle(Degrees.of(-45)));

        // ── Driver: ball-handling & shooter overrides ────────────────────

        // A button: agitate (re-deploy arm + jog rollers) to dislodge stuck balls.
        // On release, reset state and redeploy so intake resumes immediately.
        driverController
                .a()
                .whileTrue(intakeSystem.runAgitate())
                .onFalse(intakeSystem.runDeploy());

        // B button: clear / unjam shooter system while held.
        driverController.b().whileTrue(shooterSystem.clearShooterSystem());

        // X button: test shoot (turret at 0°, spin flywheel + feed) while held.
        // Fires without vision — verifies shooter mechanism in the pit.
        driverController.x().whileTrue(shooterSystem.testShoot(() -> drive.getPose()));

        // ── Driver: shoot-mode toggle ───────────────────────────────────

        // Y button: toggle between FULL and FULL_STATIC.
        driverController
                .y()
                .onTrue(
                        Commands.runOnce(
                                () -> {
                                    if (currentShootMode == ShootMode.FULL_STATIC) {
                                        currentShootMode = ShootMode.FULL;
                                    } else {
                                        currentShootMode = ShootMode.FULL_STATIC;
                                    }
                                    Logger.recordOutput("ShooterTelemetry/shootMode", currentShootMode.name());
                                }));

        // ── Driver: RPM fudge adjustment ────────────────────────────────

        driverController
                .rightBumper()
                .onTrue(
                        Commands.runOnce(
                                () -> {
                                    double next = Math.min(kRPMFudgeRPM.get() + 50, 200);
                                    kRPMFudgeRPM.set(next);
                                    Logger.recordOutput("ShooterTelemetry/rpmFudgeRPM", next);
                                }));

        driverController
                .leftBumper()
                .onTrue(
                        Commands.runOnce(
                                () -> {
                                    double next = Math.max(kRPMFudgeRPM.get() - 50, -200);
                                    kRPMFudgeRPM.set(next);
                                    Logger.recordOutput("ShooterTelemetry/rpmFudgeRPM", next);
                                }));
    }

    // endregion

    // region Private helpers

    // Centralized reset-gyro command so multiple bindings can reuse the same
    // behavior.
    private Command resetGyroZeroCommand() {
        // Reset the drivetrain pose to a zeroed rotation while preserving translation.
        // We explicitly allow this action while disabled so developers can zero the
        // heading from the Driver Station without enabling the robot. This is a local
        // convenience and not a safety-sensitive action (no motors are commanded here).
        return Commands.runOnce(
                        () ->
                                drive.setPose(
                                        AllianceFlipUtil.apply(
                                                new Pose2d(drive.getPose().getTranslation(), new Rotation2d()))),
                        drive)
                .ignoringDisable(true);
    }

    /**
     * AutoChooser helper: creates the dashboard auto chooser and populates it with available
     * autonomous routines.
     */
    private void setupAutoChooser() {
        // "Auto Chooser" matches the topic key the Elastic dashboard subscribes to.
        autoChooser =
                new LoggedDashboardChooser<>(
                        "Auto Chooser", AutoBuilder.buildAutoChooser("11 - Left Curved Bum Rush"));
    }

    // endregion

    // region Autonomous

    /** Returns the command selected on the dashboard to run during autonomous. */
    public Command getAutonomousCommand() {
        return autoChooser.get();
    }

    // endregion
}
