package frc.robot.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.constants.Constants;
import frc.robot.util.DemoMode;
import frc.robot.util.DemoRoutineMath;
import frc.robot.util.DemoRoutineMath.OrbitSweep;
import frc.robot.util.DemoRoutineMath.Velocity;
import frc.robot.util.HoldUnlessBlocked;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * Hold-to-run demo routines that work off the one demo AprilTag, in a small space, at demo speeds.
 * Each D-pad arrow runs one; releasing it, pressing B (safe-stop) or disarming stops it.
 *
 * <p>Every routine starts with the same seek: spin slowly until the tag is in view, then turn the
 * front (turret home) to face the can. The routine body, and with it any shooting, starts only if
 * that ends with a fresh sighting and the front within {@link #kFacingToleranceRad} of the can;
 * otherwise the routine ends without firing. After that:
 *
 * <ul>
 *   <li><b>Seek and volley:</b> hold facing the can and fire for a few seconds.
 *   <li><b>Orbit:</b> move onto the 1.5-2.5 m band (aim only), then swing back and forth on an arc
 *       around the can while the turret tracks and shoots on the move.
 *   <li><b>Step-back:</b> drive to three distances (aim only) and shoot at each one only after
 *       arriving there; a station that is not reached in time ends the routine.
 *   <li><b>Pirouette:</b> sway the chassis heading while the turret stays locked on the can.
 * </ul>
 *
 * <p>Limits on every routine: linear speed at most {@link #kMaxLinearMps} and the demo speed mode,
 * turn rate at most {@link #kMaxOmegaRadPerSec}, a speed-up limit, and a {@link #kLeashMeters}
 * leash from where it started. Orbit and step-back refuse to start unless the robot is {@link
 * #kMinStartDistance}-{@link #kMaxStartDistance} m from the can. A routine stops when it is
 * disarmed, demo mode is turned off, it leaves the leash, or (once the body has started) the tag has
 * not been seen for the tracker's hold time. Those stop checks run in a trigger, which the scheduler
 * polls before it runs commands, so no drive or shooter output goes out on the loop that trips one.
 */
public final class DemoRoutines {
    /** The drivetrain calls the routines need (a thin view of {@code Drive}, fakeable in tests). */
    public interface DriveBase {
        Pose2d getPose();

        /** Robot-relative speeds. */
        void runVelocity(ChassisSpeeds speeds);

        double getMaxLinearSpeedMetersPerSec();

        double getMaxAngularSpeedRadPerSec();
    }

    /** The demo tag calls the routines need (a view of {@code TagTargetTracker}). */
    public interface TagSource {
        boolean hasTarget();

        boolean seenWithin(double seconds);

        Optional<Translation3d> getTarget();
    }

    /** The four routines, one per D-pad arrow. */
    public enum Routine {
        SEEK_AND_VOLLEY("Seek and volley"),
        ORBIT("Orbit"),
        STEP_BACK("Step-back"),
        PIROUETTE("Pirouette");

        public final String label;

        Routine(String label) {
            this.label = label;
        }
    }

    // ── Limits (all routines) ───────────────────────────────────────────
    /** Absolute linear speed cap, m/s, before the demo speed mode is applied. */
    public static final double kMaxLinearMps = 1.0;
    /** Absolute turn rate cap, rad/s. */
    public static final double kMaxOmegaRadPerSec = 2.0;
    /** Speed-up limit, m/s per second. Slowing down is never limited. */
    public static final double kMaxAccelMps2 = 1.5;
    /** The routine stops if the robot center is farther than this from where it started. */
    public static final double kLeashMeters = 2.0;
    /**
     * Orbit and step-back only start between these distances from the can. With the orbit sweep and
     * station list below, the worst-case travel from the start stays under {@link #kLeashMeters}
     * (checked in the tests).
     */
    public static final double kMinStartDistance = 1.25;

    public static final double kMaxStartDistance = 3.0;

    // ── Heading ─────────────────────────────────────────────────────────
    static final double kHeadingKp = 3.0;
    /** Facing the can within this counts as locked on. */
    static final double kFacingToleranceRad = Math.toRadians(6.0);

    // ── Seek ────────────────────────────────────────────────────────────
    /** Seek spin rate, rad/s (about one turn in 10 s). */
    static final double kSeekRadPerSec = 0.6;
    /** "In view" means seen within this many seconds. */
    static final double kInViewSec = 0.25;
    /** Lock-on before the body starts needs a sighting this fresh. */
    static final double kLockFreshSec = 0.5;
    /** Give up the seek after one slow turn without the tag. */
    static final double kSeekTimeoutSec = 11.0;

    static final double kFaceTimeoutSec = 3.0;

    // ── Seek and volley ─────────────────────────────────────────────────
    static final double kVolleySec = 5.0;

    // ── Orbit ───────────────────────────────────────────────────────────
    static final double kOrbitMinRadius = 1.5;
    static final double kOrbitMaxRadius = 2.5;
    /** The orbit radius is held this far inside the band edges so arriving within tolerance is in it. */
    static final double kOrbitBandMarginM = 0.1;
    static final double kOrbitApproachTimeoutSec = 3.0;
    static final double kOrbitSpeedMps = 0.6;
    static final double kOrbitSweepRad = Math.toRadians(30.0);
    static final double kOrbitRadialKp = 1.0;
    static final double kOrbitMaxRadialMps = 0.3;
    static final double kOrbitTimeoutSec = 30.0;

    // ── Step-back ───────────────────────────────────────────────────────
    /** Shooting distances from the can, nearest first, in meters. */
    static final double[] kStepBackStations = {1.5, 2.25, 3.0};

    static final double kStationToleranceM = 0.1;
    static final double kStationKp = 1.5;
    static final double kStationMaxMps = 0.6;
    static final double kStationDriveTimeoutSec = 4.0;
    static final double kStationShotSec = 3.0;

    // ── Pirouette ───────────────────────────────────────────────────────
    /** Sway of the chassis heading either side of facing the can; inside the turret travel. */
    static final double kPirouetteAmplitudeRad = Math.toRadians(60.0);

    static final double kPirouettePeriodSec = 4.0;
    static final double kPirouetteSec = 16.0;

    private final Subsystem driveRequirement;
    private final DriveBase drive;
    private final TagSource tag;
    private final Supplier<Command> shot;
    private final Supplier<Command> aim;
    private final BooleanSupplier allowed;
    private final DoubleSupplier speedScalar;

    /** Shot commands of the routines that are running right now. */
    private int shotsRunning = 0;
    /** The routine command that is running, or null. */
    private Command active = null;

    private Routine activeRoutine = null;
    /** True once the running routine has locked on and started its body. */
    private boolean bodyStarted = false;
    /** Set by a failed lock-on, approach or station; the stop trigger then ends the routine. */
    private String abortReason = null;
    /** Last commanded linear velocity, for the speed-up limit. */
    private Translation2d lastLinear = Translation2d.kZero;
    /** Where the running routine started, for the leash. */
    private Translation2d start = Translation2d.kZero;

    /**
     * @param driveRequirement the drivetrain subsystem (each routine requires it)
     * @param drive the drivetrain calls
     * @param tag the demo tag tracker
     * @param shot makes a fresh aim-and-shoot command at the demo tag on each call
     * @param aim makes a fresh aim-only command at the demo tag on each call
     * @param allowed true while a routine may run: demo mode on and the shooter armed
     * @param speedScalar the demo speed mode's fraction of full speed (for example 0.3 or 0.5)
     */
    public DemoRoutines(
            Subsystem driveRequirement,
            DriveBase drive,
            TagSource tag,
            Supplier<Command> shot,
            Supplier<Command> aim,
            BooleanSupplier allowed,
            DoubleSupplier speedScalar) {
        this.driveRequirement = driveRequirement;
        this.drive = drive;
        this.tag = tag;
        this.shot = shot;
        this.aim = aim;
        this.allowed = allowed;
        this.speedScalar = speedScalar;
        // Stop checks are polled with the buttons, before commands run, so the loop that trips one
        // sends no drive or shooter output. Cancelling the routine also ends its shot command.
        new Trigger(() -> active != null && shouldStop())
                .onTrue(
                        Commands.runOnce(
                                () -> {
                                    if (active != null) {
                                        active.cancel();
                                    }
                                }));
    }

    /** Production wiring: demo mode on and armed, and the live demo speed mode. */
    public DemoRoutines(
            Subsystem driveRequirement,
            DriveBase drive,
            TagSource tag,
            Supplier<Command> shot,
            Supplier<Command> aim) {
        this(
                driveRequirement,
                drive,
                tag,
                shot,
                aim,
                () ->
                        productionAllowed(
                                DemoMode.isEnabled(),
                                DemoMode.isShooterArmed(),
                                DriverStation.isTeleopEnabled()),
                DemoMode::speedScalar);
    }

    /** Routines run only in enabled teleop, with demo mode on and the shooter armed (pure). */
    static boolean productionAllowed(boolean demoOn, boolean armed, boolean teleopEnabled) {
        return demoOn && armed && teleopEnabled;
    }

    /**
     * Bind the four D-pad arrows: Up = orbit, Down = step-back, Left = seek and volley, Right =
     * pirouette. Each starts only on a fresh press while {@code blocked} is false and {@link
     * #canStart()}, runs while held, and a release stops it.
     *
     * @param blocked true while the safe-stop (B) is held
     */
    public void bindDpad(Trigger up, Trigger down, Trigger left, Trigger right, BooleanSupplier blocked) {
        BooleanSupplier cannot = () -> blocked.getAsBoolean() || !canStart();
        HoldUnlessBlocked.bind(up, cannot, build(Routine.ORBIT), null);
        HoldUnlessBlocked.bind(down, cannot, build(Routine.STEP_BACK), null);
        HoldUnlessBlocked.bind(left, cannot, build(Routine.SEEK_AND_VOLLEY), null);
        HoldUnlessBlocked.bind(right, cannot, build(Routine.PIROUETTE), null);
    }

    /** True only while a routine's shot command is actually running (for the LEDs and rumble). */
    public boolean isShooting() {
        return shotsRunning > 0;
    }

    /** A fresh shot command that also reports when it runs. */
    private Command shotCommand() {
        return shot.get().beforeStarting(() -> shotsRunning++).finallyDo(() -> shotsRunning--);
    }

    /** True while a routine is running (vision pose fusion stays off then). */
    public boolean isRunning() {
        return active != null;
    }

    /** The routine that is running now, or null. */
    public Routine runningRoutine() {
        return activeRoutine;
    }

    /** May a routine start now? (The button also needs B up.) */
    public boolean canStart() {
        return allowed.getAsBoolean();
    }

    /** Build a fresh command for one routine. */
    public Command build(Routine routine) {
        Command body =
                switch (routine) {
                    case SEEK_AND_VOLLEY -> volley();
                    case ORBIT -> orbit();
                    case STEP_BACK -> stepBack();
                    case PIROUETTE -> pirouette();
                };
        boolean needsStartWindow = routine == Routine.ORBIT || routine == Routine.STEP_BACK;
        Command[] self = new Command[1];
        self[0] =
                Commands.runOnce(
                                () -> {
                                    // Take over the drive with a stop, so a joystick setpoint left
                                    // by the interrupted default command is not held above the caps.
                                    drive.runVelocity(new ChassisSpeeds());
                                    active = self[0];
                                    activeRoutine = routine;
                                    bodyStarted = false;
                                    abortReason = null;
                                    start = drive.getPose().getTranslation();
                                    lastLinear = Translation2d.kZero;
                                    Logger.recordOutput("Demo/Routine/Running", routine.label);
                                    Logger.recordOutput("Demo/Routine/AbortReason", "");
                                })
                        .andThen(
                                Commands.either(
                                        seekAndFace()
                                                .andThen(
                                                        Commands.either(
                                                                Commands.runOnce(() -> bodyStarted = true)
                                                                        .andThen(body),
                                                                abort(
                                                                        "no lock-on (tag not fresh or not facing"
                                                                                + " the can)"),
                                                                () ->
                                                                        lockedOn()
                                                                                && (!needsStartWindow
                                                                                        || inStartWindow()))),
                                        abort("pose is not finite"),
                                        this::poseFinite))
                        // Backup for the stop trigger.
                        .until(this::shouldStop)
                        .finallyDo(
                                () -> {
                                    drive.runVelocity(new ChassisSpeeds());
                                    lastLinear = Translation2d.kZero;
                                    active = null;
                                    activeRoutine = null;
                                    bodyStarted = false;
                                    Logger.recordOutput("Demo/Routine/Running", "none");
                                })
                        .withName("DemoRoutine_" + routine.name());
        return self[0];
    }

    private boolean poseFinite() {
        Pose2d p = drive.getPose();
        return Double.isFinite(p.getX())
                && Double.isFinite(p.getY())
                && Double.isFinite(p.getRotation().getRadians());
    }

    /** Any reason the running routine must stop now. */
    boolean shouldStop() {
        if (abortReason != null) return true;
        if (!poseFinite()) return true;
        if (!allowed.getAsBoolean()) return true;
        Translation2d p = drive.getPose().getTranslation();
        if (!DemoRoutineMath.withinLeash(p.getX(), p.getY(), start.getX(), start.getY(), kLeashMeters)) {
            return true;
        }
        return bodyStarted && !tag.hasTarget();
    }

    // ── Pieces ──────────────────────────────────────────────────────────

    private Command abort(String reason) {
        return Commands.runOnce(
                () -> {
                    abortReason = reason;
                    Logger.recordOutput("Demo/Routine/AbortReason", reason);
                    drive.runVelocity(new ChassisSpeeds());
                });
    }

    /** Spin until the tag is in view, then turn the front to face the can. */
    private Command seekAndFace() {
        Command seek =
                Commands.run(
                                () ->
                                        output(
                                                new Velocity(
                                                        0.0,
                                                        0.0,
                                                        DemoRoutineMath.seekOmega(inView(), kSeekRadPerSec))),
                                driveRequirement)
                        .until(() -> inView() && tag.hasTarget())
                        .withTimeout(kSeekTimeoutSec);
        Command face =
                Commands.run(() -> output(new Velocity(0.0, 0.0, faceOmega())), driveRequirement)
                        .until(() -> Math.abs(faceError()) <= kFacingToleranceRad)
                        .withTimeout(kFaceTimeoutSec);
        // The face step starts only if the seek found the tag; a seek that timed out ends the
        // routine, so a sighting after the deadline never leads into a shot.
        return seek.andThen(
                Commands.either(
                        face,
                        abort("seek timed out without the tag"),
                        () -> tag.hasTarget() && inView()));
    }

    /** Locked on: a fresh sighting and the front facing the can. */
    boolean lockedOn() {
        if (!poseFinite() || !tag.hasTarget() || !tag.seenWithin(kLockFreshSec)) return false;
        Translation2d t = target();
        return Double.isFinite(t.getX())
                && Double.isFinite(t.getY())
                && Math.abs(faceError()) <= kFacingToleranceRad;
    }

    private boolean inStartWindow() {
        double d = distanceToCan();
        return d >= kMinStartDistance && d <= kMaxStartDistance;
    }

    /** Hold position facing the can. */
    private Command holdFacing() {
        return Commands.run(() -> output(new Velocity(0.0, 0.0, faceOmega())), driveRequirement);
    }

    private Command volley() {
        return Commands.deadline(Commands.waitSeconds(kVolleySec), holdFacing(), shotCommand());
    }

    /** Drive along the line to the can until {@code distance} away (or timeout), facing it. */
    private Command driveToDistance(DoubleSupplier distance, double timeoutSec) {
        return Commands.run(
                        () -> {
                            Translation2d r = drive.getPose().getTranslation();
                            Translation2d t = target();
                            Velocity v =
                                    DemoRoutineMath.radialVelocity(
                                            r.getX(),
                                            r.getY(),
                                            t.getX(),
                                            t.getY(),
                                            distance.getAsDouble(),
                                            kStationKp,
                                            kStationMaxMps);
                            output(new Velocity(v.vx(), v.vy(), faceOmega()));
                        },
                        driveRequirement)
                .until(() -> atDistance(distance.getAsDouble(), kStationToleranceM))
                .withTimeout(timeoutSec);
    }

    private boolean atDistance(double distance, double tolerance) {
        Translation2d r = drive.getPose().getTranslation();
        Translation2d t = target();
        return DemoRoutineMath.atDistance(r.getX(), r.getY(), t.getX(), t.getY(), distance, tolerance);
    }

    /** The robot is inside the documented 1.5-2.5 m band (the real edges, no tolerance). */
    private boolean inOrbitBand() {
        double d = distanceToCan();
        return Double.isFinite(d) && d >= kOrbitMinRadius && d <= kOrbitMaxRadius;
    }

    private Command orbit() {
        OrbitSweep[] sweep = new OrbitSweep[1];
        double[] radius = new double[1];
        Command setUp =
                Commands.runOnce(
                        () ->
                                radius[0] =
                                        Math.max(
                                                kOrbitMinRadius + kOrbitBandMarginM,
                                                Math.min(
                                                        kOrbitMaxRadius - kOrbitBandMarginM, distanceToCan())));
        // Onto the band first, aiming only; the arc and the shot start only once there.
        Command approach =
                Commands.deadline(
                        driveToDistance(() -> radius[0], kOrbitApproachTimeoutSec), aim.get());
        Command arc =
                Commands.runOnce(
                                () -> {
                                    Translation2d r = drive.getPose().getTranslation();
                                    Translation2d t = target();
                                    sweep[0] =
                                            new OrbitSweep(
                                                    DemoRoutineMath.angleTargetToRobot(
                                                            r.getX(), r.getY(), t.getX(), t.getY()),
                                                    kOrbitSweepRad,
                                                    1);
                                })
                        .andThen(
                                Commands.run(
                                        () -> {
                                            Translation2d r = drive.getPose().getTranslation();
                                            Translation2d t = target();
                                            int dir =
                                                    sweep[0].update(
                                                            DemoRoutineMath.angleTargetToRobot(
                                                                    r.getX(), r.getY(), t.getX(), t.getY()));
                                            Velocity v =
                                                    DemoRoutineMath.orbitVelocity(
                                                            r.getX(),
                                                            r.getY(),
                                                            t.getX(),
                                                            t.getY(),
                                                            radius[0],
                                                            kOrbitSpeedMps,
                                                            dir,
                                                            kOrbitRadialKp,
                                                            kOrbitMaxRadialMps);
                                            output(new Velocity(v.vx(), v.vy(), faceOmega()));
                                        }));
        arc.addRequirements(driveRequirement);
        Command orbitAndShoot = Commands.parallel(arc, shotCommand()).withTimeout(kOrbitTimeoutSec);
        return setUp.andThen(approach)
                .andThen(
                        Commands.either(
                                orbitAndShoot,
                                abort("orbit: did not reach the radius band"),
                                this::inOrbitBand));
    }

    private Command stepBack() {
        Command seq = Commands.none();
        for (double d : kStepBackStations) {
            Command station =
                    Commands.deadline(driveToDistance(() -> d, kStationDriveTimeoutSec), aim.get())
                            .andThen(
                                    Commands.either(
                                            Commands.deadline(
                                                    Commands.waitSeconds(kStationShotSec), holdFacing(), shotCommand()),
                                            abort("step-back: did not reach " + d + " m"),
                                            () -> atDistance(d, kStationToleranceM)));
            // A station after an abort starts nothing.
            seq = seq.andThen(Commands.either(station, Commands.none(), () -> abortReason == null));
        }
        return seq;
    }

    private Command pirouette() {
        double[] t0 = new double[1];
        Command sway =
                Commands.runOnce(() -> t0[0] = Timer.getTimestamp())
                        .andThen(
                                Commands.run(
                                        () -> {
                                            Pose2d pose = drive.getPose();
                                            Translation2d t = target();
                                            double bearing =
                                                    DemoRoutineMath.bearingToTarget(
                                                            pose.getX(), pose.getY(), t.getX(), t.getY());
                                            double want =
                                                    DemoRoutineMath.pirouetteHeading(
                                                            bearing,
                                                            kPirouetteAmplitudeRad,
                                                            kPirouettePeriodSec,
                                                            Timer.getTimestamp() - t0[0]);
                                            double err =
                                                    DemoRoutineMath.wrap(
                                                            want - pose.getRotation().getRadians());
                                            output(
                                                    new Velocity(
                                                            0.0,
                                                            0.0,
                                                            DemoRoutineMath.turnToward(
                                                                    err, kHeadingKp, kMaxOmegaRadPerSec)));
                                        }));
        sway.addRequirements(driveRequirement);
        return Commands.deadline(Commands.waitSeconds(kPirouetteSec), sway, shotCommand());
    }

    // ── Helpers ─────────────────────────────────────────────────────────

    private boolean inView() {
        return tag.seenWithin(kInViewSec);
    }

    /** The can's field point, or the robot's own position (no motion) if the tag was lost. */
    private Translation2d target() {
        return tag.getTarget()
                .map(t -> t.toTranslation2d())
                .orElse(drive.getPose().getTranslation());
    }

    private double distanceToCan() {
        return drive.getPose().getTranslation().getDistance(target());
    }

    private double faceError() {
        Pose2d pose = drive.getPose();
        Translation2d t = target();
        // No target point: never counts as facing.
        if (t.getDistance(pose.getTranslation()) < 1e-6) return Math.PI;
        return DemoRoutineMath.faceTargetError(
                pose.getRotation().getRadians(), pose.getX(), pose.getY(), t.getX(), t.getY());
    }

    private double faceOmega() {
        Pose2d pose = drive.getPose();
        if (target().getDistance(pose.getTranslation()) < 1e-6) return 0.0;
        return DemoRoutineMath.turnToward(faceError(), kHeadingKp, kMaxOmegaRadPerSec);
    }

    /** Apply every limit and send the field-relative request to the drive. */
    private void output(Velocity request) {
        if (shouldStop() || !poseFinite()) {
            // Belt and braces: the stop trigger normally cancels the routine before this runs.
            lastLinear = Translation2d.kZero;
            drive.runVelocity(new ChassisSpeeds());
            return;
        }
        double scalar = speedScalar.getAsDouble();
        if (!Double.isFinite(scalar) || scalar < 0.0) scalar = 0.0;
        double maxLinear = Math.min(kMaxLinearMps, scalar * drive.getMaxLinearSpeedMetersPerSec());
        double maxOmega = Math.min(kMaxOmegaRadPerSec, scalar * drive.getMaxAngularSpeedRadPerSec());
        Velocity v = DemoRoutineMath.capped(request, maxLinear, maxOmega);
        Translation2d linear =
                DemoMode.limitSpeedUp(
                        lastLinear,
                        new Translation2d(v.vx(), v.vy()),
                        kMaxAccelMps2 * Constants.loopPeriodSecs);
        lastLinear = linear;
        Logger.recordOutput(
                "Demo/Routine/Command", new double[] {linear.getX(), linear.getY(), v.omega()});
        drive.runVelocity(
                ChassisSpeeds.fromFieldRelativeSpeeds(
                        linear.getX(), linear.getY(), v.omega(), drive.getPose().getRotation()));
    }
}
