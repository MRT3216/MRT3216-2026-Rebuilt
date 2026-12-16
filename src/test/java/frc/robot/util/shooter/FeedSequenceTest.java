package frc.robot.util.shooter;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Runs the real {@link FeedSequence} under the command scheduler with fake feeders that record the
 * setpoint they would send each loop, and fake mechanisms whose measurements the test moves.
 */
class FeedSequenceTest {
    private static final FeedGate.Tolerances kTol =
            new FeedGate.Tolerances(2.0, 1.0, 30.0, 6.0, 3.0, 0.1);

    // Loop clock and world state the fakes read.
    private double now;
    private double clockDriftPerRead; // > 0 makes the clock move within a loop
    private boolean demo;
    private boolean shift;
    private HybridTurretUtil.ShotSolution shot;
    private double aimDeg;
    private double flywheelTargetRpm;
    private double turretDeg;
    private double hoodDeg;
    private double flywheelRpm;

    // What each fake feeder sent on the latest loop it executed (RPM), and how often it ran.
    private double spindexerOut;
    private double kickerOut;
    private int feederLoops;

    // Fake feeder subsystems. Like RobotContainer's stopHold() defaults, each one's default
    // command sends 0 whenever nothing else owns it.
    private SubsystemBase spindexer;
    private SubsystemBase kicker;

    private Command sequence;
    private int clears;
    private int gateEvaluations;

    private static HybridTurretUtil.ShotSolution shot(double hoodDeg, boolean valid) {
        return new HybridTurretUtil.ShotSolution(
                Meters.of(4.0), Degrees.of(30.0), Degrees.of(hoodDeg), Seconds.of(1.5), valid);
    }

    private Command fakeFeeder(BooleanSupplier feed, boolean isSpindexer) {
        return Commands.run(
                () -> {
                    double out = feed.getAsBoolean() ? 1000.0 : 0.0;
                    if (isSpindexer) {
                        spindexerOut = out;
                        feederLoops++;
                    } else {
                        kickerOut = out;
                    }
                },
                isSpindexer ? spindexer : kicker);
    }

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize(500, 0));
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        spindexer = new SubsystemBase() {};
        kicker = new SubsystemBase() {};
        spindexer.setDefaultCommand(Commands.run(() -> spindexerOut = 0.0, spindexer));
        kicker.setDefaultCommand(Commands.run(() -> kickerOut = 0.0, kicker));

        now = 100.0;
        clockDriftPerRead = 0.0;
        demo = false;
        shift = true;
        shot = shot(8.0, true);
        aimDeg = 30.0;
        flywheelTargetRpm = 3000.0;
        turretDeg = 30.0;
        hoodDeg = 8.0;
        flywheelRpm = 3000.0;
        spindexerOut = -1.0;
        kickerOut = -1.0;
        feederLoops = 0;
        clears = 0;
        gateEvaluations = 0;
        sequence = null;
    }

    /** Builds and schedules the real sequence, then runs until the feeders execute once. */
    private void start() {
        if (sequence == null) {
            sequence = build();
        }
        feederLoops = 0;
        CommandScheduler.getInstance().schedule(sequence);
        // Run until the feeders are executing (clear, then reset, then feeders).
        for (int i = 0; i < 10 && feederLoops == 0; i++) {
            step();
        }
        assertTrue(feederLoops > 0, "feeders never started");
    }

    /** The real sequence with a counting kicker clear and the Anubis travel window. */
    private Command build() {
        return FeedSequence.create(
                        Commands.runOnce(() -> clears++),
                        new FeedGate(kTol),
                        new FeedSequence.Permission() {
                            @Override
                            public boolean demoMode() {
                                gateEvaluations++; // read exactly once per gate decision
                                return demo;
                            }

                            @Override
                            public boolean shiftActive() {
                                return shift;
                            }
                        },
                        () -> shot,
                        () -> Degrees.of(aimDeg),
                        -90.0,
                        155.0,
                        () -> RPM.of(flywheelTargetRpm),
                        new FeedSequence.Measurements() {
                            @Override
                            public Angle turretAngle() {
                                return Degrees.of(turretDeg);
                            }

                            @Override
                            public Angle hoodAngle() {
                                return Degrees.of(hoodDeg);
                            }

                            @Override
                            public AngularVelocity flywheelVelocity() {
                                return RPM.of(flywheelRpm);
                            }
                        },
                        f -> fakeFeeder(f, true),
                        f -> fakeFeeder(f, false),
                        () -> {
                            double t = now;
                            now += clockDriftPerRead;
                            return t;
                        });
    }

    @AfterEach
    void tearDown() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    /** One 20 ms robot loop. */
    private void step() {
        now += 0.02;
        DriverStationSim.notifyNewData();
        CommandScheduler.getInstance().run();
    }

    private boolean feeding() {
        assertEquals(spindexerOut, kickerOut, "both feeders follow the same decision");
        return spindexerOut > 0.0;
    }

    /** Steps until the feeders run; returns the loop count, or -1 within max loops. */
    private int loopsToFeed(int max) {
        for (int i = 1; i <= max; i++) {
            step();
            if (feeding()) return i;
        }
        return -1;
    }

    @Test
    void notReadyOnTheFirstFeedLoopSendsZero() {
        hoodDeg = 6.5; // off target from the very first feeder loop
        start();
        assertEquals(0.0, spindexerOut);
        assertEquals(0.0, kickerOut);
        for (int i = 0; i < 20; i++) {
            step();
            assertEquals(0.0, spindexerOut);
            assertEquals(0.0, kickerOut);
        }
        hoodDeg = 8.0;
        assertEquals(6, loopsToFeed(20), "feeds on the loop the 0.1 s hold completes");
    }

    @Test
    void permissionLostMidBurstStopsBothFeedersThatLoop() {
        start();
        assertTrue(feeding() || loopsToFeed(20) > 0);
        shift = false;
        step();
        assertEquals(0.0, spindexerOut);
        assertEquals(0.0, kickerOut);
    }

    @Test
    void invalidShotMidBurstStopsThatLoop() {
        start();
        assertTrue(feeding() || loopsToFeed(20) > 0);
        shot = shot(8.0, false);
        step();
        assertEquals(0.0, spindexerOut);
    }

    @Test
    void trackingLostMidBurstStopsThatLoop() {
        start();
        assertTrue(feeding() || loopsToFeed(20) > 0);
        turretDeg = 37.0; // 7 deg behind the needed direction
        step();
        assertEquals(0.0, spindexerOut);
        assertEquals(0.0, kickerOut);
    }

    @Test
    void newShotTargetsOnTheHoldLoopKeepFeedersOff() {
        // Mechanisms settled on the old shot. On loop 6, which would finish the hold, the solver
        // returns a new shot (new hood angle, new aim, new speed) while the mechanisms still sit on
        // the old one, as stale setpoints would report. Nothing may feed.
        start(); // hold loop 1
        for (int i = 0; i < 4; i++) { // hold loops 2-5
            step();
            assertEquals(0.0, spindexerOut);
        }
        shot = shot(11.0, true);
        aimDeg = 45.0;
        flywheelTargetRpm = 3400.0;
        for (int i = 0; i < 20; i++) {
            step();
            assertEquals(0.0, spindexerOut, "loop " + i);
        }
        hoodDeg = 11.0;
        turretDeg = 45.0;
        flywheelRpm = 3400.0;
        assertEquals(6, loopsToFeed(20), "the full hold is earned against the new shot");
    }

    @Test
    void turretHeldAtItsLimitNeverFeeds() {
        aimDeg = 170.0; // the shot needs 170 deg
        turretDeg = 155.0; // the turret's travel limit; a clamped command would read 0 error
        start();
        assertEquals(0.0, spindexerOut);
        assertEquals(-1, loopsToFeed(50));
    }

    @Test
    void demoModeFeedsWithTheWindowClosed() {
        demo = true;
        shift = false;
        start();
        assertTrue(loopsToFeed(20) > 0);
    }

    @Test
    void hoodLeavingItsBandMidBurstStopsBothFeedersThatLoop() {
        start();
        assertTrue(feeding() || loopsToFeed(20) > 0);
        hoodDeg = 11.5; // 3.5 deg off; turret, flywheel and permission unchanged
        step();
        assertEquals(0.0, spindexerOut);
        assertEquals(0.0, kickerOut);
        hoodDeg = 8.0;
        assertEquals(6, loopsToFeed(20), "the full hold is earned again");
    }

    @Test
    void clockMovingWithinALoopNeverSplitsTheFeeders() {
        // A clock that advances on every read (as the raw FPGA clock does). The decision runs once
        // per loop before both feeders, so they always send the same setpoint; feeding() asserts it.
        clockDriftPerRead = 0.004;
        start();
        boolean fed = false;
        for (int i = 0; i < 30; i++) {
            step();
            fed |= feeding();
        }
        assertTrue(fed);
        shift = false;
        step();
        assertEquals(0.0, spindexerOut);
        assertEquals(0.0, kickerOut);
    }

    @Test
    void aimOneDegreePastTheStopNeverFeeds() {
        aimDeg = 156.0;
        turretDeg = 155.0;
        start();
        assertEquals(-1, loopsToFeed(50));
    }

    @Test
    void clearRunsOncePerTriggerPullNotPerWindow() {
        start();
        assertEquals(1, clears);
        assertTrue(feeding() || loopsToFeed(20) > 0);
        shift = false; // window closes ...
        step();
        assertEquals(0.0, spindexerOut);
        shift = true; // ... and reopens: no second clear, full hold again
        assertEquals(6, loopsToFeed(20));
        assertEquals(1, clears);
    }

    @Test
    void cancelStopsFeedersAndRescheduleStartsFresh() {
        start();
        assertTrue(feeding() || loopsToFeed(20) > 0);
        assertTrue(spindexerOut > 0.0 && kickerOut > 0.0, "burst is running");
        CommandScheduler.getInstance().cancel(sequence);
        // The scheduler queues the stop defaults at the end of the next run and executes them on
        // the one after, the same one-loop handoff as RobotContainer's stopHold() defaults.
        step();
        step();
        assertTrue(!sequence.isScheduled());
        assertEquals(0.0, spindexerOut, "spindexer sent a stop after cancel");
        assertEquals(0.0, kickerOut, "kicker sent a stop after cancel");
        // Same command object, scheduled again: clears again and must re-earn the hold.
        start();
        assertEquals(2, clears);
        assertEquals(0.0, spindexerOut, "first loop after reschedule does not feed");
        assertEquals(5, loopsToFeed(20), "hold restarted at the first feeder loop");
    }

    @Test
    void gateIsEvaluatedExactlyOncePerLoop() {
        start();
        for (int i = 0; i < 20; i++) {
            int before = gateEvaluations;
            step();
            assertEquals(1, gateEvaluations - before, "loop " + i);
        }
    }
}
