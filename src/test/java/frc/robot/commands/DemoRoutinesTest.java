package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.DemoRoutines.Routine;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Lifecycle of the demo routines with a fake drive, tag and shooter: no shot without a lock-on, no
 * drive or shooter output on the loop where a stop condition trips, the four D-pad mappings, and
 * closed-loop runs (the fake chassis integrates what it is told) through whole routines.
 */
class DemoRoutinesTest {
    private static final double LOOP = 0.02;
    private static final int PORT = 2;

    /** Fake drive. It only moves if {@code integrate} is set; otherwise tests move the pose. */
    private static final class FakeDrive extends SubsystemBase implements DemoRoutines.DriveBase {
        Pose2d pose = new Pose2d();
        ChassisSpeeds last = new ChassisSpeeds();
        boolean integrate = false;
        final List<ChassisSpeeds> outputs = new ArrayList<>();
        int nonZeroOutputs = 0;

        @Override
        public Pose2d getPose() {
            return pose;
        }

        @Override
        public void runVelocity(ChassisSpeeds speeds) {
            last = speeds;
            outputs.add(speeds);
            if (Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond) > 1e-9
                    || Math.abs(speeds.omegaRadiansPerSecond) > 1e-9) {
                nonZeroOutputs++;
            }
            if (integrate) {
                pose =
                        pose.exp(
                                new Twist2d(
                                        speeds.vxMetersPerSecond * LOOP,
                                        speeds.vyMetersPerSecond * LOOP,
                                        speeds.omegaRadiansPerSecond * LOOP));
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
    private double scalar;
    private int shotStarts;
    private int shotExecutes;
    private int aimExecutes;
    /** True only while the fake shooter is "feeding" (the shot command is running). */
    private boolean feeding;

    private DemoRoutines routines;
    private XboxControllerSim sim;
    private CommandXboxController pad;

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

    private double distanceToCan() {
        return drive.pose.getTranslation().getDistance(tag.point.toTranslation2d());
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
        scalar = 0.5;
        shotStarts = 0;
        shotExecutes = 0;
        aimExecutes = 0;
        feeding = false;
        SubsystemBase shooter = new SubsystemBase() {};
        routines =
                new DemoRoutines(
                        drive,
                        drive,
                        tag,
                        () ->
                                Commands.startEnd(() -> feeding = true, () -> feeding = false, shooter)
                                        .alongWith(Commands.run(() -> shotExecutes++))
                                        .beforeStarting(() -> shotStarts++),
                        () -> Commands.run(() -> aimExecutes++, shooter),
                        () -> allowed,
                        () -> scalar);
        sim = new XboxControllerSim(PORT);
        sim.setPOV(-1);
        sim.setBButton(false);
        pad = new CommandXboxController(PORT);
        step();
    }

    @AfterEach
    void tearDown() {
        sim.setPOV(-1);
        sim.setBButton(false);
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

    // ── Lock-on ─────────────────────────────────────────────────────────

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
    void aSightingAfterTheSeekDeadlineNeverFires() {
        tag.seen = false;
        Command c = start(Routine.SEEK_AND_VOLLEY);
        stepSeconds(11.2);
        assertFalse(c.isScheduled(), "the routine ends when the seek times out");
        // The tag shows up just after the deadline: nothing restarts, nothing fires.
        tag.seen = true;
        stepSeconds(4.0);
        assertEquals(0, shotStarts);
        assertFalse(routines.isRunning());
        assertTrue(drive.stopped());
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
    void aNonFinitePoseNeverLocksAndStopsTheDrive() {
        drive.pose = new Pose2d(Double.NaN, 0.0, Rotation2d.kZero);
        Command c = start(Routine.SEEK_AND_VOLLEY);
        stepSeconds(1.0);
        assertEquals(0, shotStarts);
        assertFalse(c.isScheduled());
        assertTrue(drive.stopped());
        for (ChassisSpeeds out : drive.outputs) {
            assertTrue(Double.isFinite(out.vxMetersPerSecond + out.vyMetersPerSecond + out.omegaRadiansPerSecond));
        }

        drive.pose = new Pose2d(0.0, 0.0, new Rotation2d(Double.NaN));
        Command c2 = start(Routine.PIROUETTE);
        stepSeconds(1.0);
        assertEquals(0, shotStarts);
        assertFalse(c2.isScheduled());
    }

    @Test
    void takingOverAMovingDriveStartsWithAStop() {
        drive.last = new ChassisSpeeds(3.0, 0.0, 0.0); // the interrupted joystick setpoint
        drive.outputs.clear();
        start(Routine.SEEK_AND_VOLLEY);
        step();
        assertTrue(drive.outputs.size() >= 1);
        ChassisSpeeds first = drive.outputs.get(0);
        assertEquals(0.0, first.vxMetersPerSecond, 1e-9);
        assertEquals(0.0, first.vyMetersPerSecond, 1e-9);
        assertEquals(0.0, first.omegaRadiansPerSecond, 1e-9);
    }

    // ── Stop conditions ─────────────────────────────────────────────────

    @Test
    void lockedOnVolleyFiresAndCancelStopsEverything() {
        Command c = start(Routine.SEEK_AND_VOLLEY);
        stepSeconds(0.3);
        assertEquals(1, shotStarts);
        assertTrue(shotExecutes > 0);
        assertTrue(feeding);
        c.cancel();
        int executes = shotExecutes;
        stepSeconds(0.2);
        assertEquals(executes, shotExecutes);
        assertFalse(feeding);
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
        assertFalse(feeding);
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
    void productionGateNeedsEnabledTeleopDemoOnAndArmed() {
        assertTrue(DemoRoutines.productionAllowed(true, true, true));
        assertFalse(DemoRoutines.productionAllowed(false, true, true), "demo off: never ungated");
        assertFalse(DemoRoutines.productionAllowed(true, false, true));
        assertFalse(DemoRoutines.productionAllowed(true, true, false), "autonomous or disabled");
    }

    // ── D-pad bindings ──────────────────────────────────────────────────

    private void bindDpad() {
        routines.bindDpad(
                pad.povUp(),
                pad.povDown(),
                pad.povLeft(),
                pad.povRight(),
                () -> pad.getHID().getBButton());
        step();
    }

    @Test
    void eachArrowRunsItsRoutineAndReleaseStopsIt() {
        bindDpad();
        // 0 = up, 180 = down, 270 = left, 90 = right.
        int[] povs = {0, 180, 270, 90};
        Routine[] expected = {
            Routine.ORBIT, Routine.STEP_BACK, Routine.SEEK_AND_VOLLEY, Routine.PIROUETTE
        };
        // Start at 1.5 m so orbit and step-back are inside their start window.
        for (int i = 0; i < povs.length; i++) {
            drive.pose = new Pose2d(0.5, 0.0, Rotation2d.kZero);
            sim.setPOV(povs[i]);
            step();
            step();
            assertEquals(expected[i], routines.runningRoutine(), "pov " + povs[i]);
            sim.setPOV(-1);
            step();
            assertNull(routines.runningRoutine(), "released pov " + povs[i]);
            assertTrue(drive.stopped());
            assertFalse(feeding);
        }
    }

    @Test
    void aPressWhileBIsHeldOrNotAllowedStartsNothing() {
        bindDpad();
        sim.setBButton(true);
        sim.setPOV(270);
        step();
        step();
        assertNull(routines.runningRoutine());
        sim.setPOV(-1);
        sim.setBButton(false);
        step();
        allowed = false;
        sim.setPOV(270);
        step();
        step();
        assertNull(routines.runningRoutine());
        assertEquals(0, shotStarts);
    }

    @Test
    void aDirectionHeldAcrossDisarmAndRearmDoesNotRestart() {
        bindDpad();
        sim.setPOV(270);
        step();
        step();
        assertEquals(Routine.SEEK_AND_VOLLEY, routines.runningRoutine());
        allowed = false; // B / Back disarms
        step();
        assertNull(routines.runningRoutine());
        allowed = true; // armed again with the arrow still held
        stepSeconds(0.5);
        assertNull(routines.runningRoutine(), "needs a fresh press");
        sim.setPOV(-1);
        step();
        sim.setPOV(270);
        step();
        step();
        assertEquals(Routine.SEEK_AND_VOLLEY, routines.runningRoutine());
    }

    // ── Orbit and step-back geometry ────────────────────────────────────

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
    void orbitStartedBelowTheStartWindowNeverShoots() {
        drive.pose = new Pose2d(0.9, 0.0, Rotation2d.kZero); // 1.1 m from the can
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
    void orbitJustOutsideEitherEdgeOfTheBandNeverShoots() {
        // The fake chassis never moves, so the approach cannot fix the distance.
        for (double d : new double[] {1.49, 1.42, 1.36, 2.51, 2.6}) {
            setUp();
            drive.pose = new Pose2d(2.0 - d, 0.0, Rotation2d.kZero);
            Command c = start(Routine.ORBIT);
            stepSeconds(3.6);
            assertEquals(0, shotStarts, "distance " + d);
            assertFalse(c.isScheduled(), "distance " + d);
            tearDown();
        }
    }

    @Test
    void orbitJustInsideTheBandEdgeShoots() {
        // 1.55 m is within the 0.1 m approach tolerance of the 1.6 m target and inside the band.
        drive.pose = new Pose2d(0.45, 0.0, Rotation2d.kZero);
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
    void theWorstCaseTravelFromAnyAllowedStartStaysInsideTheLeash() {
        double margin = 0.15;
        for (double s = DemoRoutines.kMinStartDistance;
                s <= DemoRoutines.kMaxStartDistance + 1e-9;
                s += 0.05) {
            // Step-back: along the line to the can.
            double worst = 0.0;
            for (double station : DemoRoutines.kStepBackStations) {
                worst = Math.max(worst, Math.abs(station - s));
            }
            assertTrue(
                    worst + margin < DemoRoutines.kLeashMeters, "step-back from " + s + " travels " + worst);
            // Orbit: approach to the clamped radius, then +-sweep around the arc start.
            double r =
                    Math.max(
                            DemoRoutines.kOrbitMinRadius + DemoRoutines.kOrbitBandMarginM,
                            Math.min(DemoRoutines.kOrbitMaxRadius - DemoRoutines.kOrbitBandMarginM, s));
            double theta = DemoRoutines.kOrbitSweepRad;
            double arcEnd = Math.sqrt(s * s + r * r - 2.0 * s * r * Math.cos(theta));
            double travel = Math.max(Math.abs(s - r), arcEnd);
            assertTrue(travel + margin < DemoRoutines.kLeashMeters, "orbit from " + s + " travels " + travel);
        }
    }

    // ── Closed loop: whole routines ─────────────────────────────────────

    @Test
    void stepBackVisitsAllThreeStationsAndFeedsOnlyThere() {
        drive.integrate = true;
        Command c = start(Routine.STEP_BACK);
        boolean[] visited = new boolean[DemoRoutines.kStepBackStations.length];
        boolean fedAway = false;
        for (int i = 0; i < 1500 && (c.isScheduled() || i < 5); i++) {
            step();
            if (feeding) {
                boolean atStation = false;
                for (int k = 0; k < visited.length; k++) {
                    if (Math.abs(distanceToCan() - DemoRoutines.kStepBackStations[k]) <= 0.12) {
                        atStation = true;
                        visited[k] = true;
                    }
                }
                fedAway |= !atStation;
            }
        }
        assertFalse(c.isScheduled(), "ran to the end");
        assertFalse(fedAway, "no feeding between stations");
        for (boolean v : visited) {
            assertTrue(v, "every station got a shot");
        }
        assertEquals(3, shotStarts);
        assertFalse(feeding);
        assertTrue(drive.stopped());
    }

    @Test
    void volleyRunsItsFullTimeThenStops() {
        drive.integrate = true;
        Command c = start(Routine.SEEK_AND_VOLLEY);
        stepSeconds(2.0);
        assertTrue(c.isScheduled());
        assertTrue(feeding);
        stepSeconds(4.0);
        assertFalse(c.isScheduled());
        assertEquals(1, shotStarts);
        assertTrue(shotExecutes > 200 && shotExecutes < 260, "shot ran about 5 s: " + shotExecutes);
        assertFalse(feeding);
        assertTrue(drive.stopped());
    }

    @Test
    void orbitRunsItsFullTimeInsideTheBandAndStops() {
        drive.integrate = true;
        Command c = start(Routine.ORBIT);
        boolean outsideWhileFeeding = false;
        double travelled = 0.0;
        double seconds = 0.0;
        for (int i = 0; i < 1700 && (c.isScheduled() || i < 5); i++) {
            step();
            seconds += LOOP;
            if (feeding) {
                double d = distanceToCan();
                outsideWhileFeeding |= d < 1.5 || d > 2.5;
            }
            travelled = Math.max(travelled, drive.pose.getTranslation().getNorm());
        }
        assertFalse(outsideWhileFeeding);
        assertFalse(c.isScheduled());
        assertTrue(seconds > 29.0 && seconds < 32.0, "ran its 30 s: " + seconds);
        assertTrue(travelled < DemoRoutines.kLeashMeters);
        assertEquals(1, shotStarts);
        assertFalse(feeding);
        assertTrue(drive.stopped());
    }

    @Test
    void pirouetteRunsItsFullTimeAndTheChassisSways() {
        drive.integrate = true;
        Command c = start(Routine.PIROUETTE);
        double maxHeading = 0.0;
        double seconds = 0.0;
        for (int i = 0; i < 1000 && (c.isScheduled() || i < 5); i++) {
            step();
            seconds += LOOP;
            maxHeading = Math.max(maxHeading, Math.abs(drive.pose.getRotation().getRadians()));
        }
        assertFalse(c.isScheduled());
        assertTrue(seconds > 15.5 && seconds < 17.5, "ran about 16 s: " + seconds);
        assertTrue(maxHeading > Math.toRadians(40), "it swayed: " + maxHeading);
        assertTrue(maxHeading < Math.toRadians(70), "and stayed within the amplitude: " + maxHeading);
        assertEquals(1, shotStarts);
        assertFalse(feeding);
    }

    @Test
    void aRestrictiveLiveSpeedCapLimitsATranslatingRoutine() {
        drive.integrate = true;
        scalar = 0.1; // 0.45 m/s on this fake drive
        start(Routine.STEP_BACK);
        double prev = 0.0;
        double maxSpeed = 0.0;
        double maxGrowth = 0.0;
        // 25 loops: still on the approach to the first station (0.4 m away).
        for (int i = 0; i < 25; i++) {
            step();
            double speed = Math.hypot(drive.last.vxMetersPerSecond, drive.last.vyMetersPerSecond);
            maxSpeed = Math.max(maxSpeed, speed);
            maxGrowth = Math.max(maxGrowth, speed - prev);
            prev = speed;
        }
        assertTrue(maxSpeed > 0.3, "it moved: " + maxSpeed);
        assertTrue(maxSpeed <= 0.45 + 1e-6, "scalar cap respected: " + maxSpeed);
        assertTrue(
                maxGrowth <= DemoRoutines.kMaxAccelMps2 * LOOP + 1e-6,
                "speed-up limited: " + maxGrowth);
        // Lowering the cap while it is still moving takes effect on the next loop.
        assertTrue(prev > 0.3);
        scalar = 0.05; // 0.225 m/s
        step();
        assertTrue(
                Math.hypot(drive.last.vxMetersPerSecond, drive.last.vyMetersPerSecond) <= 0.225 + 1e-6);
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

    // ── Indicators ──────────────────────────────────────────────────────

    @Test
    void theShootingIndicatorFollowsTheShotNotTheSeekOrAim() {
        drive.integrate = true;
        tag.seen = false;
        start(Routine.SEEK_AND_VOLLEY);
        stepSeconds(1.0);
        assertTrue(routines.isRunning());
        assertFalse(routines.isShooting(), "seeking is not shooting");
        tag.seen = true;
        stepSeconds(1.5);
        assertTrue(routines.isShooting());
        stepSeconds(6.0);
        assertFalse(routines.isShooting());
    }
}
