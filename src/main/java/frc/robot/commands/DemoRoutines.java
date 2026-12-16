package frc.robot.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.constants.Constants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.vision.TagTargetTracker;
import frc.robot.util.DemoMode;
import frc.robot.util.DemoRoutineMath;
import frc.robot.util.DemoRoutineMath.OrbitSweep;
import frc.robot.util.DemoRoutineMath.Velocity;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * Hold-to-run demo routines that work off the one demo AprilTag (see {@link TagTargetTracker}), in
 * a small space, at demo speeds. The driver picks one on the dashboard ({@code Demo/Routine}) and
 * holds the run button; releasing it, pressing B (safe-stop) or disarming stops it at once.
 *
 * <p>Every routine starts with the same seek: spin slowly until the tag is in view, then turn the
 * front (turret home) to face the can. After that:
 *
 * <ul>
 *   <li><b>Seek and volley:</b> hold facing the can and fire for a few seconds.
 *   <li><b>Orbit:</b> swing back and forth on an arc around the can while the turret tracks and
 *       shoots on the move.
 *   <li><b>Step-back:</b> shoot from three distances, backing away between them, so the hood and
 *       flywheel visibly change.
 *   <li><b>Pirouette:</b> sway the chassis heading while the turret stays locked on the can and
 *       fires.
 * </ul>
 *
 * <p>Limits on every routine: linear speed at most {@link #kMaxLinearMps} and the demo speed mode,
 * turn rate at most {@link #kMaxOmegaRadPerSec}, a speed-up limit, and a leash: the routine ends if
 * the robot gets more than {@link #kLeashMeters} from where it started. A routine also ends when
 * the tag has not been seen for the tracker's hold time, or the shooter is disarmed.
 */
public final class DemoRoutines {
    /** The routines on the dashboard chooser. */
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
    /** The routine ends if the robot is farther than this from where it started. */
    public static final double kLeashMeters = 3.0;

    // ── Heading ─────────────────────────────────────────────────────────
    static final double kHeadingKp = 3.0;
    /** Facing the can within this counts as locked on. */
    static final double kFacingToleranceRad = Math.toRadians(6.0);

    // ── Seek ────────────────────────────────────────────────────────────
    /** Seek spin rate, rad/s (about one turn in 10 s). */
    static final double kSeekRadPerSec = 0.6;
    /** "In view" means seen within this many seconds. */
    static final double kInViewSec = 0.25;
    /** Give up the seek after one slow turn without the tag. */
    static final double kSeekTimeoutSec = 11.0;
    static final double kFaceTimeoutSec = 3.0;

    // ── Seek and volley ─────────────────────────────────────────────────
    static final double kVolleySec = 5.0;

    // ── Orbit ───────────────────────────────────────────────────────────
    static final double kOrbitMinRadius = 1.5;
    static final double kOrbitMaxRadius = 2.5;
    static final double kOrbitSpeedMps = 0.6;
    static final double kOrbitSweepRad = Math.toRadians(40.0);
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

    private final Drive drive;
    private final TagTargetTracker tag;
    private final Supplier<Command> shot;
    private final Supplier<Command> aim;
    private final BooleanSupplier armed;

    /** Last commanded linear velocity, for the speed-up limit. */
    private Translation2d lastLinear = Translation2d.kZero;
    /** Where the running routine started, for the leash. */
    private Translation2d start = Translation2d.kZero;

    /**
     * @param drive the drivetrain (each routine requires it)
     * @param tag the demo tag tracker
     * @param shot makes a fresh aim-and-shoot command at the demo tag on each call
     * @param aim makes a fresh aim-only command at the demo tag on each call
     * @param armed true while the shooter may fire (Back armed, or demo gating off)
     */
    public DemoRoutines(
            Drive drive,
            TagTargetTracker tag,
            Supplier<Command> shot,
            Supplier<Command> aim,
            BooleanSupplier armed) {
        this.drive = drive;
        this.tag = tag;
        this.shot = shot;
        this.aim = aim;
        this.armed = armed;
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
        return Commands.runOnce(
                        () -> {
                            start = drive.getPose().getTranslation();
                            lastLinear = Translation2d.kZero;
                            Logger.recordOutput("Demo/Routine/Running", routine.label);
                        })
                .andThen(seekAndFace())
                .andThen(body.until(() -> !tag.hasTarget()))
                .until(this::mustStop)
                .finallyDo(
                        () -> {
                            drive.stop();
                            Logger.recordOutput("Demo/Routine/Running", "none");
                        })
                .withName("DemoRoutine_" + routine.name());
    }

    /** Ends any routine: disarmed (B disarms too) or off the leash. */
    private boolean mustStop() {
        Translation2d p = drive.getPose().getTranslation();
        boolean leashed =
                DemoRoutineMath.withinLeash(p.getX(), p.getY(), start.getX(), start.getY(), kLeashMeters);
        Logger.recordOutput("Demo/Routine/WithinLeash", leashed);
        return !armed.getAsBoolean() || !leashed;
    }

    // ── Pieces ──────────────────────────────────────────────────────────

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
                                drive)
                        .until(() -> inView() && tag.hasTarget())
                        .withTimeout(kSeekTimeoutSec);
        Command face =
                Commands.run(() -> output(new Velocity(0.0, 0.0, faceOmega())), drive)
                        .until(() -> Math.abs(faceError()) <= kFacingToleranceRad)
                        .withTimeout(kFaceTimeoutSec);
        // A seek that timed out without the tag leaves hasTarget false, which ends the body at once.
        return seek.andThen(face).withName("DemoSeek");
    }

    /** Hold position facing the can. */
    private Command holdFacing() {
        return Commands.run(() -> output(new Velocity(0.0, 0.0, faceOmega())), drive);
    }

    private Command volley() {
        return Commands.deadline(Commands.waitSeconds(kVolleySec), holdFacing(), shot.get());
    }

    private Command orbit() {
        OrbitSweep[] sweep = new OrbitSweep[1];
        double[] radius = new double[1];
        Command move =
                Commands.runOnce(
                                () -> {
                                    Translation2d r = drive.getPose().getTranslation();
                                    Translation2d t = target();
                                    radius[0] =
                                            Math.max(
                                                    kOrbitMinRadius,
                                                    Math.min(kOrbitMaxRadius, r.getDistance(t)));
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
        move.addRequirements(drive);
        return Commands.parallel(move, shot.get()).withTimeout(kOrbitTimeoutSec).withName("DemoOrbit");
    }

    private Command stepBack() {
        Command seq = Commands.none();
        for (double d : kStepBackStations) {
            Command driveTo =
                    Commands.run(
                                    () -> {
                                        Translation2d r = drive.getPose().getTranslation();
                                        Translation2d t = target();
                                        Velocity v =
                                                DemoRoutineMath.radialVelocity(
                                                        r.getX(),
                                                        r.getY(),
                                                        t.getX(),
                                                        t.getY(),
                                                        d,
                                                        kStationKp,
                                                        kStationMaxMps);
                                        output(new Velocity(v.vx(), v.vy(), faceOmega()));
                                    },
                                    drive)
                            .until(
                                    () -> {
                                        Translation2d r = drive.getPose().getTranslation();
                                        Translation2d t = target();
                                        return DemoRoutineMath.atDistance(
                                                r.getX(), r.getY(), t.getX(), t.getY(), d, kStationToleranceM);
                                    })
                            .withTimeout(kStationDriveTimeoutSec);
            Command station =
                    Commands.deadline(driveTo, aim.get())
                            .andThen(
                                    Commands.deadline(
                                            Commands.waitSeconds(kStationShotSec), holdFacing(), shot.get()));
            seq = seq.andThen(station);
        }
        return seq.withName("DemoStepBack");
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
        sway.addRequirements(drive);
        return Commands.deadline(Commands.waitSeconds(kPirouetteSec), sway, shot.get())
                .withName("DemoPirouette");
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

    private double faceError() {
        Pose2d pose = drive.getPose();
        Translation2d t = target();
        if (t.getDistance(pose.getTranslation()) < 1e-6) return 0.0;
        return DemoRoutineMath.faceTargetError(
                pose.getRotation().getRadians(), pose.getX(), pose.getY(), t.getX(), t.getY());
    }

    private double faceOmega() {
        return DemoRoutineMath.turnToward(faceError(), kHeadingKp, kMaxOmegaRadPerSec);
    }

    /** Apply every limit and send the field-relative request to the drive. */
    private void output(Velocity request) {
        double scalar = DemoMode.speedScalar();
        double maxLinear = Math.min(kMaxLinearMps, scalar * drive.getMaxLinearSpeedMetersPerSec());
        double maxOmega = Math.min(kMaxOmegaRadPerSec, scalar * drive.getMaxAngularSpeedRadPerSec());
        Velocity v = DemoRoutineMath.capped(request, maxLinear, maxOmega);
        Translation2d linear =
                DemoMode.limitSpeedUp(
                        lastLinear,
                        new Translation2d(v.vx(), v.vy()),
                        kMaxAccelMps2 * Constants.loopPeriodSecs);
        lastLinear = linear;
        Logger.recordOutput("Demo/Routine/Command", new double[] {linear.getX(), linear.getY(), v.omega()});
        drive.runVelocity(
                ChassisSpeeds.fromFieldRelativeSpeeds(
                        linear.getX(), linear.getY(), v.omega(), drive.getRotation()));
    }
}
