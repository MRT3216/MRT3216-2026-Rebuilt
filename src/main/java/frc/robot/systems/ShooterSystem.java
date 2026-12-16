package frc.robot.systems;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Seconds;
import static frc.robot.subsystems.shooter.ShooterConstants.FlywheelConstants.kClearDuration;
import static frc.robot.subsystems.shooter.ShooterConstants.FlywheelConstants.kFlywheelDefaultVelocity;
import static frc.robot.subsystems.shooter.ShooterConstants.FlywheelConstants.kTunableFlywheelRPM;
import static frc.robot.subsystems.shooter.ShooterConstants.HoodConstants.kTunableHoodAngleDeg;
import static frc.robot.subsystems.shooter.ShooterConstants.KickerConstants.kKickerClearAngularVelocity;
import static frc.robot.subsystems.shooter.ShooterConstants.kRPMFudgeRPM;
import static frc.robot.subsystems.shooter.ShooterConstants.kRefinementConvergenceEpsilon;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.constants.Constants;
import frc.robot.constants.FieldConstants;
import frc.robot.subsystems.shooter.FlywheelSubsystem;
import frc.robot.subsystems.shooter.HoodSubsystem;
import frc.robot.subsystems.shooter.KickerSubsystem;
import frc.robot.subsystems.shooter.ShooterConstants.HybridAimingConstants;
import frc.robot.subsystems.shooter.ShooterConstants.ShootMode;
import frc.robot.subsystems.shooter.SpindexerSubsystem;
import frc.robot.subsystems.shooter.TurretSubsystem;
import frc.robot.util.AllianceFlipUtil;
import frc.robot.util.HubShiftUtil;
import frc.robot.util.shooter.HybridTurretUtil;
import frc.robot.util.shooter.ShooterModel;
import frc.robot.util.shooter.ShootingLookupTable;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * Aggregated shooter system (high-level grouping of shooter subsystems).
 *
 * <p>This class owns references to the flywheel, kicker, and spindexer subsystems and provides
 * higher-level commands that coordinate them (e.g. shooting routines).
 */
public class ShooterSystem {
    // region Subsystems

    private final FlywheelSubsystem flywheel;
    private final KickerSubsystem kicker;
    private final SpindexerSubsystem spindexer;
    private final TurretSubsystem turret;
    private final HoodSubsystem hood;

    // endregion

    // region Constructor

    public ShooterSystem(
            FlywheelSubsystem flywheel,
            KickerSubsystem kicker,
            SpindexerSubsystem spindexer,
            TurretSubsystem turret,
            HoodSubsystem hood) {
        this.flywheel = flywheel;
        this.kicker = kicker;
        this.spindexer = spindexer;
        this.turret = turret;
        this.hood = hood;
    }

    // endregion

    // region Public API

    /**
     * Clear the shooter: run the kicker briefly in reverse to dislodge jams.
     *
     * @return a command that executes the clear routine
     */
    public Command clearKicker() {
        return kicker
                .setVelocity(kKickerClearAngularVelocity)
                .withTimeout(kClearDuration)
                .andThen(kicker.stopNow())
                .withName("ClearKicker");
    }

    /** How close (degrees) the turret and hood must be to the preset before the feeder runs. */
    private static final double kManualAimToleranceDeg = 2.0;

    /**
     * Manual shot with no tag: the turret and hood go to the given angles and the flywheel to the
     * given speed (all read live, so dashboard edits apply). The feeder runs only after {@code
     * feedDelaySeconds} have passed and the flywheel is at speed; if the flywheel never reaches speed
     * it never feeds.
     */
    public Command manualShot(
            Supplier<Angle> turretAngle,
            Supplier<Angle> hoodAngle,
            Supplier<AngularVelocity> flywheelSpeed,
            double feedDelaySeconds) {
        var aimCmd = turret.setAngle(turretAngle).alongWith(hood.setAngle(hoodAngle));
        var flywheelCmd = flywheel.setVelocity(flywheelSpeed);
        // Feed only while the turret and hood are on the requested angles and the flywheel is at a
        // positive speed; if any of them drifts or the flywheel sags after a ball, feeding pauses
        // until all are ready again.
        BooleanSupplier ready =
                () ->
                        flywheelSpeed.get().in(RPM) > 0.0
                                && flywheel.atSpeed()
                                && Math.abs(turret.getPosition().in(Degrees) - turretAngle.get().in(Degrees))
                                        <= kManualAimToleranceDeg
                                && Math.abs(hood.getPosition().in(Degrees) - hoodAngle.get().in(Degrees))
                                        <= kManualAimToleranceDeg;
        var feedCmd =
                Commands.waitSeconds(feedDelaySeconds)
                        .andThen(
                                Commands.repeatingSequence(
                                        Commands.waitUntil(ready),
                                        spindexer
                                                .feedShooter()
                                                .alongWith(kicker.feedShooter())
                                                .until(() -> !ready.getAsBoolean())));
        return clearKicker()
                .andThen(Commands.parallel(aimCmd, flywheelCmd, feedCmd))
                .withName("ManualShot");
    }

    /**
     * Test-mode shoot: a stationary calibration routine for building the two-point flywheel model and
     * populating the hood-angle LUT.
     *
     * <p>Behavior:
     *
     * <ul>
     *   <li><b>Turret</b> — locked at 0° so the robot faces the hub directly.
     *   <li><b>Hood</b> — driven by {@code kTunableHoodAngleDeg} on the dashboard. Adjust until balls
     *       land in the hub, then record the distance and angle into the LUT.
     *   <li><b>Flywheel RPM</b> — automatically computed from the turret-to-hub distance via {@link
     *       ShooterModel}. If you change {@code kTunableFlywheelRPM} on the dashboard (away from its
     *       default), the tunable value is used instead — this lets you manually dial in RPM for the
     *       closest/farthest shot to create the two-point model.
     *   <li><b>Distance</b> — turret-to-hub distance is logged to {@code TestShoot/distanceMeters} in
     *       NetworkTables every loop so you can read it from the dashboard.
     *   <li><b>Feed</b> — clears the kicker, then feeds (spindexer + kicker).
     * </ul>
     *
     * @param robotPose supplier of the current robot pose (needed to compute distance)
     * @return a command that runs the test-shoot routine while scheduled
     */
    public Command testShoot(Supplier<Pose2d> robotPose) {
        var turretCmd = turret.setAngle(Degrees.of(0));
        var hoodCmd = hood.setAngle(() -> Degrees.of(kTunableHoodAngleDeg.get()));

        // Compute turret-to-hub distance each loop and decide RPM source.
        Supplier<Distance> distanceSupplier =
                () -> {
                    var hub = AllianceFlipUtil.apply(FieldConstants.Hub.innerCenterPoint);
                    var tOrigin = turretOrigin(robotPose.get());
                    double dx = hub.toTranslation2d().getX() - tOrigin.getX();
                    double dy = hub.toTranslation2d().getY() - tOrigin.getY();
                    return Meters.of(Math.hypot(dx, dy));
                };

        // If the tunable has been edited away from its default, use the manual
        // override; otherwise auto-compute from the two-point model.
        var flywheelCmd =
                flywheel.setVelocity(
                        () -> {
                            double tunableRPM = kTunableFlywheelRPM.get();
                            double defaultRPM = kFlywheelDefaultVelocity.in(RPM);
                            if (Math.abs(tunableRPM - defaultRPM) > 1.0) {
                                // Manual override — use dashboard value.
                                return RPM.of(tunableRPM);
                            }
                            // Auto — two-point model from distance.
                            return ShooterModel.flywheelSpeedForDistance(distanceSupplier.get());
                        });

        var feedCmd = clearKicker().andThen(spindexer.feedShooter().alongWith(kicker.feedShooter()));

        // Telemetry: log distance and effective RPM each loop.
        var telemetryCmd =
                Commands.run(
                        () -> {
                            var dist = distanceSupplier.get();
                            Logger.recordOutput("TestShoot/distanceMeters", dist.in(Meters));
                            Logger.recordOutput("TestShoot/distanceInches", dist.in(Meters) * 39.3701);

                            double tunableRPM = kTunableFlywheelRPM.get();
                            double defaultRPM = kFlywheelDefaultVelocity.in(RPM);
                            boolean isOverride = Math.abs(tunableRPM - defaultRPM) > 1.0;
                            Logger.recordOutput("TestShoot/rpmOverrideActive", isOverride);
                            Logger.recordOutput(
                                    "TestShoot/effectiveRPM",
                                    isOverride ? tunableRPM : ShooterModel.flywheelRPMForDistance(dist));
                            Logger.recordOutput("TestShoot/modelRPM", ShooterModel.flywheelRPMForDistance(dist));
                            Logger.recordOutput("TestShoot/hoodAngleDeg", kTunableHoodAngleDeg.get());
                        });

        return Commands.parallel(turretCmd, hoodCmd, flywheelCmd, feedCmd, telemetryCmd)
                .withName("TestShoot");
    }

    /**
     * Aim the turret and hood, spin the flywheel to the computed speed, and feed when the hub shift
     * is active.
     *
     * <p>Feeding is shift-gated: it stops automatically when the scoring window closes and resumes
     * when the window reopens — as long as the trigger remains held.
     *
     * <p>The {@code shootMode} supplier controls how the shot solution is computed each loop:
     *
     * <ul>
     *   <li>{@link ShootMode#FULL} — full shoot-on-the-fly with lead compensation.
     *   <li>{@link ShootMode#FULL_STATIC} — raw hub distance, turret locked at 0°. Manual aim
     *       fallback.
     * </ul>
     *
     * <p>The RPM fudge factor ({@code Shooter/RPMFudge}) is always applied on top of the model RPM
     * regardless of mode.
     *
     * @param robotPose supplier of the robot pose
     * @param fieldSpeeds supplier of chassis speeds (for lead compensation in FULL mode)
     * @param targetSupplier supplier of the 3D target point
     * @param refinementIterations number of solver refinement iterations for the shot solution
     * @param tableMode lookup table mode (HUB or PASS)
     * @param shootMode supplier of the current {@link ShootMode} (may change mid-command)
     * @return a command that aims and feeds while scheduled
     */
    public Command aimAndShoot(
            Supplier<Pose2d> robotPose,
            Supplier<ChassisSpeeds> fieldSpeeds,
            Supplier<Translation3d> targetSupplier,
            int refinementIterations,
            ShootingLookupTable.Mode tableMode,
            Supplier<ShootMode> shootMode) {
        var table = new ShootingLookupTable(tableMode);

        // Solution supplier that switches between moving and static solvers each loop
        // based on the current shoot mode.
        var solution =
                makeModeAwareSolutionSupplier(
                        robotPose, fieldSpeeds, targetSupplier, refinementIterations, table, shootMode);

        // Turret: tracks computed azimuth in FULL mode, locks at 0° in
        // FULL_STATIC (the manual aim fallback).
        var turretCmd =
                turret.setAngle(
                        () -> {
                            if (shootMode.get() == ShootMode.FULL_STATIC) {
                                return Degrees.of(0);
                            }
                            return solution.get().turretAzimuth();
                        });

        var hoodCmd = hood.setAngle(() -> solution.get().hoodAngle());
        var flywheelCmd = flywheel.setVelocity(() -> applyFudge(solution));
        var feedCmd = makeFeedSequence(solution);
        var telemetryCmd = makeTelemetryCmd(robotPose, solution, shootMode);

        return Commands.parallel(turretCmd.alongWith(hoodCmd), flywheelCmd, feedCmd, telemetryCmd)
                .withName("AimAndShoot");
    }

    /**
     * Aim the turret only (no feed, no flywheel). Useful for verifying turret tracking in test mode.
     *
     * @param robotPose supplier of the robot pose
     * @param fieldSpeeds supplier of chassis speeds (for lead compensation)
     * @param targetSupplier supplier of the 3D target point
     * @param refinementIterations number of solver refinement iterations
     * @param tableMode lookup table mode (HUB or PASS)
     * @return a command that tracks the computed turret azimuth while scheduled
     */
    public Command aim(
            Supplier<Pose2d> robotPose,
            Supplier<ChassisSpeeds> fieldSpeeds,
            Supplier<Translation3d> targetSupplier,
            int refinementIterations,
            ShootingLookupTable.Mode tableMode) {
        var table = new ShootingLookupTable(tableMode);
        var solution =
                makeSolutionSupplier(robotPose, fieldSpeeds, targetSupplier, refinementIterations, table);
        return turret.setAngle(() -> solution.get().turretAzimuth()).withName("Aim");
    }

    /**
     * Aim, spin up the flywheel, and feed for a pass shot.
     *
     * <p>Automatically selects the nearest pass target landing zone (left or right side of our
     * alliance) from the robot's current Y position each loop and uses the PASS lookup table. Feeding
     * is <em>not</em> shift-gated — fires freely while the trigger is held regardless of hub shift
     * state.
     *
     * @param robotPose supplier of the robot pose
     * @param fieldSpeeds supplier of chassis speeds (for lead compensation)
     * @param refinementIterations number of solver refinement iterations
     * @return a command that aims and feeds a pass shot while scheduled
     */
    public Command aimAndShootPass(
            Supplier<Pose2d> robotPose, Supplier<ChassisSpeeds> fieldSpeeds, int refinementIterations) {
        var table = new ShootingLookupTable(ShootingLookupTable.Mode.PASS);

        // Select the nearest pass target landing zone by robot Y position each loop.
        // Flip BOTH targets to the current alliance first so the comparison is in the
        // same coordinate frame as the robot pose (critical on red alliance).
        Supplier<Translation3d> targetSupplier =
                () -> {
                    var left = AllianceFlipUtil.apply(FieldConstants.PassTarget.left);
                    var right = AllianceFlipUtil.apply(FieldConstants.PassTarget.right);
                    double robotY = robotPose.get().getY();
                    return Math.abs(robotY - left.getY()) < Math.abs(robotY - right.getY()) ? left : right;
                };

        var solution =
                makeSolutionSupplier(robotPose, fieldSpeeds, targetSupplier, refinementIterations, table);

        var turretCmd = turret.setAngle(() -> solution.get().turretAzimuth());
        var hoodCmd = hood.setAngle(() -> solution.get().hoodAngle());
        var flywheelCmd = flywheel.setVelocity(() -> applyPassFudge(solution));
        var feedCmd = makeFeedSequenceUngated();
        var telemetryCmd = makeTelemetryCmd(robotPose, solution, () -> ShootMode.FULL);

        return Commands.parallel(turretCmd.alongWith(hoodCmd), flywheelCmd, feedCmd, telemetryCmd)
                .withName("PassShoot");
    }

    /** Clear and unjam the full shooter pipeline (flywheel, kicker, spindexer). */
    public Command clearShooterSystem() {
        return flywheel
                .clearFlywheel()
                .alongWith(kicker.clearKicker().alongWith(spindexer.clearSpindexer()))
                .withName("Shooter_ClearSystem");
    }

    /**
     * Interrupt any active shooting commands without commanding zero setpoints (mechanisms coast).
     * Use {@code stopNow()} / {@code stopHold()} on individual subsystems for explicit stops.
     */
    public Command interruptShooting() {
        return Commands.runOnce(() -> {}, flywheel, kicker, spindexer, turret, hood)
                .withName("InterruptShooting");
    }

    /** Stop flywheel, kicker, and spindexer immediately. */
    public Command stopShooting() {
        return flywheel
                .stopNow()
                .alongWith(kicker.stopNow())
                .alongWith(spindexer.stopNow())
                .withName("Shooter_StopShooting");
    }

    // ── Hybrid Aiming (drivetrain coarse + turret fine) ─────────────────
    //
    // The methods below implement hybrid aiming where the DRIVETRAIN handles
    // coarse heading correction and the TURRET handles only the residual.
    // This keeps the turret within its travel window, protecting wiring.
    //
    // Currently wired in RobotContainer for both competition and tuning modes.
    // See HybridAimingConstants for all tunable limits.

    /**
     * Hybrid aim-and-shoot: the turret tracks the <em>residual</em> angle that the drivetrain hasn't
     * corrected, rather than the full robot-relative angle to the target.
     *
     * <p>This is a drop-in replacement for {@link #aimAndShoot}. The turret command is identical
     * except its azimuth is clamped to the asymmetric travel window [{@link
     * HybridAimingConstants#kTurretMinDeg}, {@link HybridAimingConstants#kTurretMaxDeg}] around the
     * home angle so the turret never swings past its physical limits. The drivetrain's {@code
     * joystickDriveAimAtTarget} command (in {@link frc.robot.commands.DriveCommands}) handles the
     * coarse heading correction.
     *
     * <p>All tuning constants (travel limits, home angle) are read directly from {@link
     * HybridAimingConstants} — matching the pattern used by {@link #aimAndShoot}.
     *
     * <p><b>How to wire (example):</b>
     *
     * <pre>{@code
     * // In RobotContainer.configureButtonBindings():
     * operatorController.rightTrigger().whileTrue(
     *         shooterSystem.hybridAimAndShoot(
     *                 () -> drive.getPose(),
     *                 () -> drive.getChassisSpeeds(),
     *                 () -> AllianceFlipUtil.apply(FieldConstants.Hub.innerCenterPoint),
     *                 3,
     *                 ShootingLookupTable.Mode.HUB,
     *                 () -> currentShootMode));
     *
     * // Swap the drive default command to the hybrid variant while aiming,
     * // OR make the drive default always be joystickDriveAimAtTarget with
     * // aimEnabled gated by a BooleanSupplier (e.g.
     * // operatorController.rightTrigger()).
     * }</pre>
     *
     * @param robotPose supplier of the robot pose
     * @param fieldSpeeds supplier of chassis speeds
     * @param targetSupplier supplier of the 3D target point
     * @param refinementIterations number of solver refinement iterations
     * @param tableMode lookup table mode
     * @param shootMode supplier of the current {@link ShootMode}
     * @return a command that aims (clamped turret) and feeds while scheduled
     */
    public Command hybridAimAndShoot(
            Supplier<Pose2d> robotPose,
            Supplier<ChassisSpeeds> fieldSpeeds,
            Supplier<Translation3d> targetSupplier,
            int refinementIterations,
            ShootingLookupTable.Mode tableMode,
            Supplier<ShootMode> shootMode) {
        var table = new ShootingLookupTable(tableMode);

        double turretMinDeg = HybridAimingConstants.kTurretMinDeg;
        double turretMaxDeg = HybridAimingConstants.kTurretMaxDeg;
        double turretHomeAngleDeg = HybridAimingConstants.kTurretHomeAngleDeg;

        var solution =
                makeModeAwareSolutionSupplier(
                        robotPose, fieldSpeeds, targetSupplier, refinementIterations, table, shootMode);

        // Turret: tracks computed azimuth but CLAMPED to the asymmetric travel
        // window [home + min, home + max]. The drivetrain heading controller is
        // responsible for keeping the angle within this window — the clamp is a
        // safety net, not the primary control path.
        var turretCmd =
                turret.setAngle(
                        () -> {
                            if (shootMode.get() == ShootMode.FULL_STATIC) {
                                return Degrees.of(turretHomeAngleDeg);
                            }
                            double rawDeg = solution.get().turretAzimuth().in(Degrees);
                            double clampedDeg =
                                    edu.wpi.first.math.MathUtil.clamp(
                                            rawDeg, turretHomeAngleDeg + turretMinDeg, turretHomeAngleDeg + turretMaxDeg);

                            Logger.recordOutput("HybridAiming/rawTurretAzimuthDeg", rawDeg);
                            Logger.recordOutput("HybridAiming/clampedTurretAzimuthDeg", clampedDeg);
                            Logger.recordOutput(
                                    "HybridAiming/turretClamped",
                                    rawDeg < turretHomeAngleDeg + turretMinDeg
                                            || rawDeg > turretHomeAngleDeg + turretMaxDeg);

                            return Degrees.of(clampedDeg);
                        });

        var hoodCmd = hood.setAngle(() -> solution.get().hoodAngle());
        var flywheelCmd = flywheel.setVelocity(() -> applyFudge(solution));
        var feedCmd = makeFeedSequence(solution);
        var telemetryCmd = makeTelemetryCmd(robotPose, solution, shootMode);

        return Commands.parallel(turretCmd.alongWith(hoodCmd), flywheelCmd, feedCmd, telemetryCmd)
                .withName("HybridAimAndShoot");
    }

    /**
     * Hybrid aim-and-shoot for <b>pass shots</b>: the turret tracks the nearest pass target landing
     * zone with the same clamped-turret hybrid approach as {@link #hybridAimAndShoot}. Feeding is
     * <em>not</em> shift-gated — fires freely while the trigger is held regardless of hub shift
     * state.
     *
     * @param robotPose supplier of the robot pose
     * @param fieldSpeeds supplier of chassis speeds (for lead compensation)
     * @param refinementIterations number of solver refinement iterations
     * @return a command that aims (clamped turret) and feeds a pass shot while scheduled
     */
    public Command hybridAimAndShootPass(
            Supplier<Pose2d> robotPose, Supplier<ChassisSpeeds> fieldSpeeds, int refinementIterations) {
        var table = new ShootingLookupTable(ShootingLookupTable.Mode.PASS);

        double turretMinDeg = HybridAimingConstants.kTurretMinDeg;
        double turretMaxDeg = HybridAimingConstants.kTurretMaxDeg;
        double turretHomeAngleDeg = HybridAimingConstants.kTurretHomeAngleDeg;

        // Select the nearest pass target landing zone by robot Y position each loop.
        Supplier<Translation3d> targetSupplier =
                () -> {
                    var left = AllianceFlipUtil.apply(FieldConstants.PassTarget.left);
                    var right = AllianceFlipUtil.apply(FieldConstants.PassTarget.right);
                    double robotY = robotPose.get().getY();
                    return Math.abs(robotY - left.getY()) < Math.abs(robotY - right.getY()) ? left : right;
                };

        var solution =
                makeSolutionSupplier(robotPose, fieldSpeeds, targetSupplier, refinementIterations, table);

        // Turret: clamped to asymmetric travel [home + min, home + max], same as
        // hybridAimAndShoot.
        var turretCmd =
                turret.setAngle(
                        () -> {
                            double rawDeg = solution.get().turretAzimuth().in(Degrees);
                            double clampedDeg =
                                    edu.wpi.first.math.MathUtil.clamp(
                                            rawDeg, turretHomeAngleDeg + turretMinDeg, turretHomeAngleDeg + turretMaxDeg);
                            return Degrees.of(clampedDeg);
                        });

        var hoodCmd = hood.setAngle(() -> solution.get().hoodAngle());
        var flywheelCmd = flywheel.setVelocity(() -> applyPassFudge(solution));
        var feedCmd = makeFeedSequenceUngated();
        var telemetryCmd = makeTelemetryCmd(robotPose, solution, () -> ShootMode.FULL);

        return Commands.parallel(turretCmd.alongWith(hoodCmd), flywheelCmd, feedCmd, telemetryCmd)
                .withName("HybridPassShoot");
    }

    /**
     * Hybrid aim only — turret and hood track the target (turret clamped to asymmetric travel
     * limits), but the flywheel does NOT spin and the feed path does NOT run. Useful for testing
     * hybrid aiming alignment in tuning mode without accidentally firing balls.
     *
     * <p>Pair with {@link frc.robot.commands.DriveCommands#joystickDriveAimAtTarget} as the drive
     * default command to get the full hybrid aiming experience.
     *
     * @param robotPose supplier of the robot pose
     * @param fieldSpeeds supplier of chassis speeds
     * @param targetSupplier supplier of the 3D target point
     * @param refinementIterations number of solver refinement iterations
     * @param tableMode lookup table mode
     * @param shootMode supplier of the current {@link ShootMode}
     * @return a command that aims (clamped turret + hood) while scheduled, without spinning up or
     *     feeding
     */
    public Command hybridAim(
            Supplier<Pose2d> robotPose,
            Supplier<ChassisSpeeds> fieldSpeeds,
            Supplier<Translation3d> targetSupplier,
            int refinementIterations,
            ShootingLookupTable.Mode tableMode,
            Supplier<ShootMode> shootMode) {
        var table = new ShootingLookupTable(tableMode);
        double turretMinDeg = HybridAimingConstants.kTurretMinDeg;
        double turretMaxDeg = HybridAimingConstants.kTurretMaxDeg;
        double turretHomeAngleDeg = HybridAimingConstants.kTurretHomeAngleDeg;
        var solution =
                makeModeAwareSolutionSupplier(
                        robotPose, fieldSpeeds, targetSupplier, refinementIterations, table, shootMode);
        var turretCmd =
                turret.setAngle(
                        () -> {
                            if (shootMode.get() == ShootMode.FULL_STATIC) {
                                return Degrees.of(turretHomeAngleDeg);
                            }
                            double rawDeg = solution.get().turretAzimuth().in(Degrees);
                            double clampedDeg =
                                    edu.wpi.first.math.MathUtil.clamp(
                                            rawDeg, turretHomeAngleDeg + turretMinDeg, turretHomeAngleDeg + turretMaxDeg);
                            Logger.recordOutput("HybridAiming/rawTurretAzimuthDeg", rawDeg);
                            Logger.recordOutput("HybridAiming/clampedTurretAzimuthDeg", clampedDeg);
                            Logger.recordOutput(
                                    "HybridAiming/turretClamped",
                                    rawDeg < turretHomeAngleDeg + turretMinDeg
                                            || rawDeg > turretHomeAngleDeg + turretMaxDeg);
                            return Degrees.of(clampedDeg);
                        });
        var hoodCmd = hood.setAngle(() -> solution.get().hoodAngle());
        var telemetryCmd = makeTelemetryCmd(robotPose, solution, shootMode);
        return Commands.parallel(turretCmd.alongWith(hoodCmd), telemetryCmd).withName("HybridAim");
    }

    // endregion

    // region Private helpers

    /**
     * Create a memoized solution supplier that selects between the moving-shot and static-shot
     * solvers based on the current {@link ShootMode} each loop cycle.
     */
    private Supplier<HybridTurretUtil.ShotSolution> makeModeAwareSolutionSupplier(
            Supplier<Pose2d> robotPose,
            Supplier<ChassisSpeeds> fieldSpeeds,
            Supplier<Translation3d> targetSupplier,
            int refinementIterations,
            ShootingLookupTable table,
            Supplier<ShootMode> shootMode) {
        final HybridTurretUtil.ShotSolution[] cache = new HybridTurretUtil.ShotSolution[1];
        final double[] cacheTimestamp = {-1};

        return () -> {
            double now = Timer.getFPGATimestamp();
            if (cache[0] == null || now != cacheTimestamp[0]) {
                var mode = shootMode.get();
                if (mode == ShootMode.FULL) {
                    cache[0] =
                            HybridTurretUtil.computeMovingShot(
                                    robotPose.get(),
                                    fieldSpeeds.get(),
                                    targetSupplier.get(),
                                    refinementIterations,
                                    kRefinementConvergenceEpsilon,
                                    table);
                } else {
                    // FULL_STATIC uses raw distance (no lead compensation)
                    cache[0] =
                            HybridTurretUtil.computeStaticShot(robotPose.get(), targetSupplier.get(), table);
                }
                cacheTimestamp[0] = now;
            }
            return cache[0];
        };
    }

    private Supplier<HybridTurretUtil.ShotSolution> makeSolutionSupplier(
            Supplier<Pose2d> robotPose,
            Supplier<ChassisSpeeds> fieldSpeeds,
            Supplier<Translation3d> targetSupplier,
            int refinementIterations,
            ShootingLookupTable table) {
        // Memoize the solution: compute once per FPGA timestamp, then return the
        // cached value for every subsequent call in the same loop cycle. This avoids
        // re-running the iterative solver for every parallel command (turret, hood,
        // flywheel, feed, telemetry) that reads the solution each tick.
        final HybridTurretUtil.ShotSolution[] cache = new HybridTurretUtil.ShotSolution[1];
        final double[] cacheTimestamp = {-1};

        return () -> {
            double now = Timer.getFPGATimestamp();
            if (cache[0] == null || now != cacheTimestamp[0]) {
                cache[0] =
                        HybridTurretUtil.computeMovingShot(
                                robotPose.get(),
                                fieldSpeeds.get(),
                                targetSupplier.get(),
                                refinementIterations,
                                kRefinementConvergenceEpsilon,
                                table);
                cacheTimestamp[0] = now;
            }
            return cache[0];
        };
    }

    private Command makeFeedSequence(Supplier<HybridTurretUtil.ShotSolution> solutionSupplier) {
        // clearKicker() runs ONCE on trigger pull so the kicker is ready
        // before the shift window opens. After the clear finishes, we loop:
        // wait for the shifted window to become active (and the solution to be
        // valid), then feed until the window closes or the solution goes out of
        // range. .repeatedly() re-enters the waitUntil→feed loop for
        // subsequent shifts WITHOUT re-running the clear.
        Supplier<Boolean> canFeed =
                () -> HubShiftUtil.getShiftedShiftInfo().active() && solutionSupplier.get().isValid();

        return clearKicker()
                .andThen(
                        Commands.waitUntil(canFeed::get)
                                .andThen(
                                        spindexer.feedShooter().alongWith(kicker.feedShooter()).onlyWhile(canFeed::get))
                                .repeatedly())
                .withName("FeedSequence");
    }

    private Command makeFeedSequenceUngated() {
        // Feed freely without shift-gating — used for trench/pass shots where there
        // is no hub shift boundary to respect. Feeds until the command is cancelled
        // (i.e. while the trigger is held).
        return Commands.sequence(clearKicker(), spindexer.feedShooter().alongWith(kicker.feedShooter()))
                .withName("FeedSequenceUngated");
    }

    /**
     * Compute the turret origin (world XY) from the robot pose. Delegates to the shared
     * implementation in {@link HybridTurretUtil#turretOrigin(Pose2d)}.
     */
    private static Translation2d turretOrigin(Pose2d rp) {
        return HybridTurretUtil.turretOrigin(rp);
    }

    /**
     * Apply the RPM fudge factor to the hub model speed for the given solution. Returns the final
     * flywheel target: {@code modelRPM + fudge}.
     */
    private static AngularVelocity applyFudge(
            Supplier<HybridTurretUtil.ShotSolution> solutionSupplier) {
        var modelSpeed = ShooterModel.flywheelSpeedForDistance(solutionSupplier.get().leadDistance());
        double fudge = kRPMFudgeRPM.get();
        return RPM.of(modelSpeed.in(RPM) + fudge);
    }

    /**
     * Apply the RPM fudge factor to the <em>pass</em> model speed. Uses the higher-RPM pass model so
     * the ball arcs over the hub.
     */
    private static AngularVelocity applyPassFudge(
            Supplier<HybridTurretUtil.ShotSolution> solutionSupplier) {
        var modelSpeed =
                ShooterModel.passFlywheelSpeedForDistance(solutionSupplier.get().leadDistance());
        double fudge = kRPMFudgeRPM.get();
        return RPM.of(modelSpeed.in(RPM) + fudge);
    }

    /**
     * Creates a background telemetry command that logs shot solution data each loop cycle.
     *
     * @param robotPose supplier of the robot pose
     * @param solutionSupplier supplier of the current shot solution
     * @param shootMode supplier of the active shoot mode
     * @return a command that publishes shooter telemetry while scheduled
     */
    private Command makeTelemetryCmd(
            Supplier<Pose2d> robotPose,
            Supplier<HybridTurretUtil.ShotSolution> solutionSupplier,
            Supplier<ShootMode> shootMode) {
        // Rate-limit the DriverStation warning to avoid flooding at 50 Hz.
        final double WARNING_INTERVAL_SECS = 1.0;
        final double[] lastWarningTime = {0};

        return Commands.run(
                        () -> {
                            var sol = solutionSupplier.get();

                            // Always publish: fudge RPM (operator dashboard) and validity.
                            Logger.recordOutput("ShooterTelemetry/rpmFudgeRPM", kRPMFudgeRPM.get());
                            Logger.recordOutput("ShooterTelemetry/isValid", sol.isValid());

                            // Detailed telemetry only in tuning mode — unnecessary CPU
                            // and NT bandwidth during competition.
                            if (Constants.tuningMode) {
                                var mode = shootMode.get();
                                Logger.recordOutput("ShooterTelemetry/shootMode", mode.name());
                                Logger.recordOutput(
                                        "ShooterTelemetry/leadDistanceMeters", sol.leadDistance().in(Meters));

                                var hub = AllianceFlipUtil.apply(FieldConstants.Hub.innerCenterPoint);
                                var turretXY = turretOrigin(robotPose.get());
                                double hubDx = hub.toTranslation2d().getX() - turretXY.getX();
                                double hubDy = hub.toTranslation2d().getY() - turretXY.getY();
                                Logger.recordOutput("ShooterTelemetry/hubDistanceMeters", Math.hypot(hubDx, hubDy));

                                double modelRpm = ShooterModel.flywheelSpeedForDistance(sol.leadDistance()).in(RPM);
                                double fudgedRpm = modelRpm + kRPMFudgeRPM.get();
                                Logger.recordOutput("ShooterTelemetry/modelRPM", modelRpm);
                                Logger.recordOutput("ShooterTelemetry/fudgedRPM", fudgedRpm);
                                Logger.recordOutput("ShooterTelemetry/lutHoodDegrees", sol.hoodAngle().in(Degrees));
                                Logger.recordOutput(
                                        "ShooterTelemetry/lutToFSeconds", sol.timeOfFlight().in(Seconds));
                            }

                            if (!sol.isValid()) {
                                double now = Timer.getFPGATimestamp();
                                if (now - lastWarningTime[0] >= WARNING_INTERVAL_SECS) {
                                    DriverStation.reportWarning(
                                            "Shot solution out of LUT range (lead="
                                                    + String.format("%.2f", sol.leadDistance().in(Meters))
                                                    + " m)",
                                            false);
                                    lastWarningTime[0] = now;
                                }
                            }
                        })
                .withName("ShooterTelemetryPublisher");
    }

    // endregion
}
