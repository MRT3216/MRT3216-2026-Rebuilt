package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.subsystems.vision.VisionIO.TagObservation;
import java.util.Optional;
import java.util.function.DoubleFunction;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/**
 * Demo target: locks onto ONE chosen AprilTag (for example one taped to a garbage can) and exposes
 * the point to shoot at as a field-relative {@link Translation3d}.
 *
 * <p>The camera measures where the tag is relative to the robot, so this does not need the tag to be
 * in the field layout and does not depend on a precise robot pose. The measurement is turned into a
 * field point with the current drive pose, low-pass filtered, and held for a few seconds after the
 * tag leaves view (the can does not move). {@link #hasTarget()} is false once that hold expires, and
 * the shoot bindings use it so the robot never fires without a recent sighting.
 */
public class TagTargetTracker {
    /** Ignore sightings farther than this; far tags are noisy. */
    private static final double kMaxRangeMeters = 6.0;
    /** How long the last field point stays valid after the tag was last seen. */
    private static final double kHoldSeconds = 10.0;
    /** Blend factor per accepted sighting (1.0 = no filtering). */
    private static final double kFilterAlpha = 0.25;
    /** Ignore frames captured longer ago than this (a delayed frame says where the tag WAS). */
    static final double kMaxFrameAgeSeconds = 0.3;
    /** A sighting this far from the held point restarts the filter instead of blending. */
    private static final double kJumpResetMeters = 0.75;

    private final LoggedNetworkNumber targetTagId = new LoggedNetworkNumber("Demo/TargetTagId", 1);
    /** Height from the tag's center up to the opening the ball should reach, in meters. */
    private final LoggedNetworkNumber openingAboveTag =
            new LoggedNetworkNumber("Demo/OpeningAboveTagMeters", 0.5);

    private final Supplier<Pose2d> robotPose;
    /** The robot pose at a camera capture time, if the drivetrain can give it. */
    private final DoubleFunction<Optional<Pose2d>> poseAt;

    private Translation3d tagPoint = null;
    private double lastSeenSeconds = Double.NEGATIVE_INFINITY;

    public TagTargetTracker(Supplier<Pose2d> robotPose) {
        this(robotPose, t -> Optional.empty());
    }

    /**
     * @param robotPose the robot pose now
     * @param poseAt the robot pose at a capture timestamp (FPGA seconds), used to project a sighting
     *     to the field with the pose the robot had when the frame was taken
     */
    public TagTargetTracker(Supplier<Pose2d> robotPose, DoubleFunction<Optional<Pose2d>> poseAt) {
        this.robotPose = robotPose;
        this.poseAt = poseAt;
    }

    /** Feed this camera's latest tag sightings. Called by {@link Vision} every loop. */
    public void update(TagObservation[] observations) {
        int wanted = (int) Math.round(targetTagId.get());
        for (TagObservation obs : observations) {
            if (obs.id() != wanted) continue;
            if (obs.robotToTag().getTranslation().getNorm() > kMaxRangeMeters) continue;
            // A frame is as fresh as when it was captured, not when it was processed: a delayed frame
            // must not count as a fresh sighting, and must not be projected with the pose of now.
            double captured = obs.timestamp();
            double age = Timer.getFPGATimestamp() - captured;
            if (!Double.isFinite(captured) || age > kMaxFrameAgeSeconds || age < -kMaxFrameAgeSeconds) {
                continue;
            }
            Pose2d poseWhenCaptured = poseAt.apply(captured).orElseGet(robotPose);
            if (!Double.isFinite(poseWhenCaptured.getX())
                    || !Double.isFinite(poseWhenCaptured.getY())
                    || !Double.isFinite(poseWhenCaptured.getRotation().getRadians())) {
                continue;
            }

            Translation3d measured =
                    new Pose3d(poseWhenCaptured).transformBy(obs.robotToTag()).getTranslation();
            if (tagPoint == null
                    || !hasTarget()
                    || tagPoint.getDistance(measured) > kJumpResetMeters) {
                tagPoint = measured;
            } else {
                tagPoint = tagPoint.interpolate(measured, kFilterAlpha);
            }
            lastSeenSeconds = Math.max(lastSeenSeconds, captured);
        }

        Logger.recordOutput("DemoTarget/HasTarget", hasTarget());
        Logger.recordOutput("DemoTarget/TagId", wanted);
        getTarget().ifPresent(t -> Logger.recordOutput("DemoTarget/Point", t));
        Logger.recordOutput("DemoTarget/AgeSeconds", Timer.getFPGATimestamp() - lastSeenSeconds);
        if (tagPoint != null) {
            Logger.recordOutput(
                    "DemoTarget/DistanceMeters",
                    robotPose.get().getTranslation().getDistance(tagPoint.toTranslation2d()));
        }
    }

    /** True while a sighting of the chosen tag is recent enough to shoot at. */
    public boolean hasTarget() {
        return tagPoint != null && Timer.getFPGATimestamp() - lastSeenSeconds <= kHoldSeconds;
    }

    /** True if the chosen tag was actually in view within the last {@code seconds}. */
    public boolean seenWithin(double seconds) {
        return Timer.getFPGATimestamp() - lastSeenSeconds <= seconds;
    }

    /** The point to shoot at (the tag position raised to the can opening), if there is one. */
    public Optional<Translation3d> getTarget() {
        if (!hasTarget()) return Optional.empty();
        return Optional.of(tagPoint.plus(new Translation3d(0.0, 0.0, openingAboveTag.get())));
    }
}
