package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.vision.VisionIO.PoseObservation;
import frc.robot.subsystems.vision.VisionIO.PoseObservationType;
import frc.robot.subsystems.vision.VisionIO.TagObservation;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

/** The demo-mode gate on vision pose fusion: no pose updates while off, tag tracking unaffected. */
class VisionPoseFusionTest {
    private int poseUpdates;
    private boolean fusionOn;

    /** One camera that always sees a good two-tag pose and the demo tag 2 m ahead. */
    private static final VisionIO CAMERA =
            new VisionIO() {
                @Override
                public void updateInputs(VisionIOInputs inputs) {
                    inputs.connected = true;
                    inputs.poseObservations =
                            new PoseObservation[] {
                                new PoseObservation(
                                        0.0,
                                        new Pose3d(3.0, 3.0, 0.0, Rotation3d.kZero),
                                        0.05,
                                        2,
                                        2.0,
                                        PoseObservationType.PHOTONVISION)
                            };
                    inputs.tagObservations =
                            new TagObservation[] {
                                new TagObservation(
                                        1,
                                        Timer.getFPGATimestamp(),
                                        new Transform3d(new Translation3d(2.0, 0.0, 0.3), Rotation3d.kZero))
                            };
                }
            };

    @AfterEach
    void tearDown() {
        CommandScheduler.getInstance().unregisterAllSubsystems();
    }

    private TagTargetTracker run(boolean fusion) {
        assertTrue(HAL.initialize(500, 0));
        poseUpdates = 0;
        fusionOn = fusion;
        Vision vision = new Vision((pose, time, stdDevs) -> poseUpdates++, CAMERA);
        TagTargetTracker tracker = new TagTargetTracker(Pose2d::new);
        vision.setTagTracker(tracker);
        vision.setPoseFusionEnabled(() -> fusionOn);
        vision.periodic();
        return tracker;
    }

    @Test
    void fusionOnSendsPoseUpdates() {
        TagTargetTracker tracker = run(true);
        assertEquals(1, poseUpdates);
        assertTrue(tracker.hasTarget());
    }

    @Test
    void fusionOffSendsNoPoseUpdatesButTrackerStillSeesTheTag() {
        TagTargetTracker tracker = run(false);
        assertEquals(0, poseUpdates);
        assertTrue(tracker.hasTarget());
        assertTrue(tracker.seenWithin(0.5));
    }

    @Test
    void fusionResumesWhenTheGateOpensAgain() {
        assertTrue(HAL.initialize(500, 0));
        poseUpdates = 0;
        fusionOn = false;
        Vision vision = new Vision((pose, time, stdDevs) -> poseUpdates++, CAMERA);
        vision.setPoseFusionEnabled(() -> fusionOn);
        vision.periodic();
        assertEquals(0, poseUpdates);
        fusionOn = true;
        vision.periodic();
        assertEquals(1, poseUpdates);
    }

    @Test
    void aFrameCapturedTooLongAgoDoesNotCountAsASighting() {
        assertTrue(HAL.initialize(500, 0));
        VisionIO old =
                new VisionIO() {
                    @Override
                    public void updateInputs(VisionIOInputs inputs) {
                        inputs.connected = true;
                        inputs.tagObservations =
                                new TagObservation[] {
                                    new TagObservation(
                                            1,
                                            Timer.getFPGATimestamp() - 1.0,
                                            new Transform3d(new Translation3d(2.0, 0.0, 0.3), Rotation3d.kZero))
                                };
                    }
                };
        Vision vision = new Vision((pose, time, stdDevs) -> {}, old);
        TagTargetTracker tracker = new TagTargetTracker(Pose2d::new);
        vision.setTagTracker(tracker);
        vision.periodic();
        assertTrue(!tracker.hasTarget());
        assertTrue(!tracker.seenWithin(5.0));
    }

    @Test
    void aSightingIsProjectedWithThePoseAtCaptureTime() {
        assertTrue(HAL.initialize(500, 0));
        // Now the robot is at x = 10, but when the frame was captured it was at the origin.
        VisionIO io =
                new VisionIO() {
                    @Override
                    public void updateInputs(VisionIOInputs inputs) {
                        inputs.connected = true;
                        inputs.tagObservations =
                                new TagObservation[] {
                                    new TagObservation(
                                            1,
                                            Timer.getFPGATimestamp() - 0.1,
                                            new Transform3d(new Translation3d(2.0, 0.0, 0.3), Rotation3d.kZero))
                                };
                    }
                };
        Vision vision = new Vision((pose, time, stdDevs) -> {}, io);
        TagTargetTracker tracker =
                new TagTargetTracker(() -> new Pose2d(10.0, 0.0, edu.wpi.first.math.geometry.Rotation2d.kZero),
                        t -> java.util.Optional.of(new Pose2d()));
        vision.setTagTracker(tracker);
        vision.periodic();
        assertTrue(tracker.hasTarget());
        assertEquals(2.0, tracker.getTarget().orElseThrow().getX(), 1e-9);
    }
}
