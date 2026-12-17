package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.commands.DemoRoutines.Routine;
import java.util.Optional;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Lifecycle of the demo routines with a fake drive, tag and shooter: no shot without a lock-on, and
 * no drive or shooter output on the loop where a stop condition trips.
 */
class DemoRoutinesTest {
    private static final double LOOP = 0.02;

    /** Fake drive: the pose only changes when a test moves it. */
    private static final class FakeDrive extends SubsystemBase implements DemoRoutines.DriveBase {
        Pose2d pose = new Pose2d();
        ChassisSpeeds last = new ChassisSpeeds();
        int nonZeroOutputs = 0;

        @Override
        public Pose2d getPose() {
            return pose;
        }

        @Override
        public void runVelocity(ChassisSpeeds speeds) {
            last = speeds;
            if (Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond) > 1e-9
                    || Math.abs(speeds.omegaRadiansPerSecond) > 1e-9) {
                nonZeroOutputs++;
            }
        }

        @Override
        public double getMaxLinearSpeedMetersPerSec() {
            return 4.5;
        }

        @Override
        public double getMaxAngularSpeedRadPerSec() {
            return 10.0;
        }

        boolean stopped() {
            return Math.abs(last.vxMetersPerSecond) < 1e-9
                    && Math.abs(last.vyMetersPerSecond) < 1e-9
                    && Math.abs(last.omegaRadiansPerSecond) < 1e-9;
        }
    }

    private static final class FakeTag implements DemoRoutines.TagSource {
        boolean has = true;
        boolean seen = true;
        /** The can, 2 m straight ahead of a robot at the origin facing +x. */
        Translation3d point = new Translation3d(2.0, 0.0, 0.5);

        @Override
        public boolean hasTarget() {
            return has;
        }

        @Override
        public boolean seenWithin(double seconds) {
            return seen;
        }

        @Override
        public Optional<Translation3d> getTarget() {
            return has ? Optional.of(point) : Optional.empty();
        }
    }

    private FakeDrive drive;
    private FakeTag tag;
    private boolean allowed;
    private int shotStarts;
    private int shotExecutes;
    private int aimExecutes;
    private DemoRoutines routines;

    private void step() {
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        CommandScheduler.getInstance().run();
        SimHooks.stepTiming(LOOP);
    }

    private void stepSeconds(double seconds) {
        for (int i = 0; i < Math.round(seconds / LOOP); i++) {
            step();
        }
    }

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().getDefaultButtonLoop().clear();
        drive = new FakeDrive();
        tag = new FakeTag();
        allowed = true;
        shotStarts = 0;
        shotExecutes = 0;
        aimExecutes = 0;
        SubsystemBase shooter = new SubsystemBase() {};
        routines =
                new DemoRoutines(
                        drive,
                        drive,
                        tag,
                        () -> Commands.run(() -> shotExecutes++, shooter).beforeStarting(() -> shotStarts++),
                        () -> Commands.run(() -> aimExecutes++, shooter),
                        () -> allowed,
                        () -> 0.5);
        step();
    }

    @AfterEach
    void tearDown() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().getDefaultButtonLoop().clear();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        SimHooks.resumeTiming();
    }

    private Command start(Routine routine) {
        Command c = routines.build(routine);
        c.schedule();
        return c;
    }

    @Test
    void noTagAtAllNeverShootsAndEnds() {
        tag.has = false;
        tag.seen = false;
        Command c = start(Routine.SEEK_AND_VOLLEY);
        stepSeconds(15.5);
        assertEquals(0, shotStarts);
        assertFalse(c.isScheduled());
        assertFalse(routines.isRunning());
        assertTrue(drive.stopped());
    }

    @Test
    void cachedButStaleTagNeverShoots() {
        // The tracker still holds a point, but the tag is not in view: the seek times out.
        tag.seen = false;
        Command c = start(Routine.SEEK_AND_VOLLEY);
        stepSeconds(12.0);
        assertEquals(0, shotStarts);
        assertFalse(c.isScheduled());
    }

    @Test
    void notFacingTheCanAfterTheFaceTimeoutNeverShoots() {
        // The fake chassis never turns, so facing stays 90 degrees off.
        drive.pose = new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(90));
        Command c = start(Routine.SEEK_AND_VOLLEY);
        stepSeconds(3.5);
        assertTrue(drive.nonZeroOutputs > 0, "it tried to turn");
        assertEquals(0, shotStarts);
        assertFalse(c.isScheduled());
        assertTrue(drive.stopped());
    }

    @Test
    void lockedOnVolleyFiresAndCancelStopsEverything() {
        Command c = start(Routine.SEEK_AND_VOLLEY);
        stepSeconds(0.3);
        assertEquals(1, shotStarts);
        assertTrue(shotExecutes > 0);
        c.cancel();
        int executes = shotExecutes;
        stepSeconds(0.2);
        assertEquals(executes, shotExecutes);
        assertTrue(drive.stopped());
        assertFalse(routines.isRunning());
    }

    @Test
    void disarmStopsBeforeAnyOutputThatLoop() {
        Command c = start(Routine.SEEK_AND_VOLLEY);
        stepSeconds(0.3);
        assertEquals(1, shotStarts);
        allowed = false;
        int executes = shotExecutes;
        int outputs = drive.nonZeroOutputs;
        step();
        assertEquals(executes, shotExecutes);
        assertEquals(outputs, drive.nonZeroOutputs);
        assertFalse(c.isScheduled());
        assertTrue(drive.stopped());
    }

    @Test
    void tagExpiryStopsBeforeAnyOutputThatLoop() {
        Command c = start(Routine.PIROUETTE);
        stepSeconds(0.5);
        assertEquals(1, shotStarts);
        tag.has = false;
        tag.seen = false;
        int executes = shotExecutes;
        int outputs = drive.nonZeroOutputs;
        step();
        assertEquals(executes, shotExecutes);
        assertEquals(outputs, drive.nonZeroOutputs);
        assertFalse(c.isScheduled());
    }

    @Test
    void leashBreachStopsBeforeAnyOutputThatLoop() {
        Command c = start(Routine.SEEK_AND_VOLLEY);
        stepSeconds(0.3);
        assertEquals(1, shotStarts);
        // Odometry says the robot is now 2.1 m from where it started (still facing the can).
        drive.pose = new Pose2d(-2.1, 0.0, Rotation2d.kZero);
        int executes = shotExecutes;
        int outputs = drive.nonZeroOutputs;
        step();
        assertEquals(executes, shotExecutes);
        assertEquals(outputs, drive.nonZeroOutputs);
        assertFalse(c.isScheduled());
    }

    @Test
    void stepBackShootsOnlyAfterReachingTheStation() {
        // 1.5 m from the can: the first station is reached at once.
        drive.pose = new Pose2d(0.5, 0.0, Rotation2d.kZero);
        start(Routine.STEP_BACK);
        stepSeconds(0.4);
        assertEquals(1, shotStarts);
    }

    @Test
    void stepBackStationTimeoutEndsWithoutShooting() {
        // 2 m from the can; the fake chassis never moves, so 1.5 m is never reached.
        Command c = start(Routine.STEP_BACK);
        stepSeconds(4.5);
        assertTrue(aimExecutes > 0, "it aimed while driving");
        assertEquals(0, shotStarts);
        assertFalse(c.isScheduled());
        assertTrue(drive.stopped());
    }

    @Test
    void orbitOutsideTheBandNeverShoots() {
        // 1.1 m from the can: inside the start window, below the 1.5 m band. It never gets there.
        drive.pose = new Pose2d(0.9, 0.0, Rotation2d.kZero);
        Command c = start(Routine.ORBIT);
        stepSeconds(3.5);
        assertEquals(0, shotStarts);
        assertFalse(c.isScheduled());
    }

    @Test
    void orbitInsideTheBandShoots() {
        start(Routine.ORBIT);
        stepSeconds(0.4);
        assertEquals(1, shotStarts);
    }

    @Test
    void orbitAndStepBackRefuseToStartTooFarFromTheCan() {
        drive.pose = new Pose2d(-2.0, 0.0, Rotation2d.kZero); // 4 m from the can
        Command orbit = start(Routine.ORBIT);
        stepSeconds(0.4);
        assertFalse(orbit.isScheduled());
        Command stepBack = start(Routine.STEP_BACK);
        stepSeconds(0.4);
        assertFalse(stepBack.isScheduled());
        assertEquals(0, shotStarts);
        assertEquals(0, aimExecutes);
    }

    @Test
    void speedStaysWithinTheCaps() {
        drive.pose = new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(170));
        start(Routine.SEEK_AND_VOLLEY);
        for (int i = 0; i < 100; i++) {
            step();
            assertTrue(Math.abs(drive.last.omegaRadiansPerSecond) <= DemoRoutines.kMaxOmegaRadPerSec + 1e-9);
            assertTrue(
                    Math.hypot(drive.last.vxMetersPerSecond, drive.last.vyMetersPerSecond)
                            <= DemoRoutines.kMaxLinearMps + 1e-9);
        }
    }
}
