package frc.robot.util.control;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.util.control.TurretTuningTest.Action;
import frc.robot.util.control.TurretTuningTest.Config;
import frc.robot.util.control.TurretTuningTest.Kind;
import frc.robot.util.control.TurretTuningTest.Mode;
import java.util.Random;
import org.junit.jupiter.api.Test;

/** Runs the tuning test against a model turret whose true numbers are known. */
class TurretTuningTestTest {
    private static final double kDt = 0.02;
    private static final double kAccel = 1300.0;
    private static final Config kConfig = new Config(-90.0, 155.0, 2.0, kDt, 3.42, 0.05);

    /** A turret with friction, extra breakaway friction, sensor delay and encoder steps. */
    private static final class Turret {
        double kS = 0.25;
        double kV = 3.42;
        double kA = 0.05;
        double breakaway = 0.35;
        double delay = 0.015;
        double noiseDeg = 0.0;
        double stuckAboveDeg = Double.POSITIVE_INFINITY;
        boolean reversed = false;

        double position = 0.0; // rotations
        double velocity = 0.0;
        private final double[] past = new double[400]; // one per 0.5 ms
        private int now = 0;
        private final Random random = new Random(3216);

        void run(double volts) {
            double v = reversed ? -volts : volts;
            for (int i = 0; i < 40; i++) {
                double h = 0.0005;
                double drive = v - kV * velocity;
                if (Math.abs(velocity) < 1e-5 && Math.abs(v) <= breakaway) {
                    velocity = 0.0;
                } else {
                    double direction = Math.signum(Math.abs(velocity) > 1e-5 ? velocity : drive);
                    double next = velocity + (drive - kS * direction) / kA * h;
                    velocity = next * direction < 0 ? 0.0 : next;
                }
                position += velocity * h;
                if (position * 360.0 > stuckAboveDeg) {
                    position = stuckAboveDeg / 360.0;
                    velocity = 0.0;
                }
                now = (now + 1) % past.length;
                past[now] = position;
            }
        }

        double readDeg() {
            int back = (int) Math.round(delay / 0.0005);
            double seen = past[(now - back + past.length) % past.length] * 360.0;
            return seen + noiseDeg * random.nextGaussian();
        }
    }

    private static final class Bench {
        final TurretTuningTest test = new TurretTuningTest(kConfig);
        final Turret turret = new Turret();
        final ProfiledMechanismController controller =
                new ProfiledMechanismController(
                        new ProfiledMechanismController.Gains(0.25, 3.42, 0.05, 0.0, 60.0, 0.0),
                        new ProfiledMechanismController.Limits(
                                600.0 / 360.0,
                                2400.0 / 360.0,
                                2.0,
                                -0.25,
                                155.0 / 360.0,
                                1.0 / 360.0,
                                0.5 / 360.0,
                                30.0 / 360.0,
                                0.0));
        double accel = kAccel;
        double seconds = 0.0;
        double mostVolts = 0.0;
        double lowest = 0.0;
        double highest = 0.0;

        void run(Mode mode, double limitSeconds) {
            controller.setProfileLimits(130.0 / 360.0, accel / 360.0);
            test.start(mode, 130.0, accel);
            double previous = turret.readDeg();
            boolean moving = false;
            for (double t = 0; t < limitSeconds && test.isRunning(); t += kDt) {
                double seen = turret.readDeg();
                Action action = test.update(seen);
                double volts = action.kind() == Kind.VOLTS ? action.value() : 0.0;
                if (action.kind() == Kind.GOAL) {
                    double velocity = (seen - previous) / kDt / 360.0;
                    if (!moving) {
                        controller.reset(seen / 360.0, velocity);
                    }
                    volts = controller.calculate(seen / 360.0, velocity, action.value() / 360.0, kDt).volts();
                }
                moving = action.kind() == Kind.GOAL;
                previous = seen;
                turret.run(volts);
                mostVolts = Math.max(mostVolts, Math.abs(volts));
                lowest = Math.min(lowest, turret.position * 360.0);
                highest = Math.max(highest, turret.position * 360.0);
                seconds += kDt;
            }
        }
    }

    private static void assertMeasured(Bench bench) {
        MotionFit.Result result = bench.test.measured().orElseThrow();
        assertEquals(bench.turret.kS, result.kS(), 0.02, "kS");
        assertEquals(bench.turret.kV, result.kV(), 0.05, "kV");
        assertEquals(bench.turret.breakaway, result.breakawayVolts(), 0.06, "breakaway");
        double lag = bench.turret.kA / bench.turret.kV + bench.turret.delay;
        assertEquals(lag, result.lagSeconds(), 0.003, "lag");
    }

    @Test
    void measuresTheTurretWithoutLeavingItsTravel() {
        for (double delay : new double[] {0.005, 0.015, 0.025, 0.035}) {
            for (double kA : new double[] {0.05, 0.09}) {
                Bench bench = new Bench();
                bench.turret.delay = delay;
                bench.turret.kA = kA;
                bench.turret.noiseDeg = 0.1;
                bench.run(Mode.MEASURE, 30.0);
                assertEquals("Done", bench.test.status());
                assertMeasured(bench);
                assertTrue(bench.mostVolts <= 2.0, "volts " + bench.mostVolts);
                assertTrue(bench.lowest > -85.0 && bench.highest < 150.0, "stays inside the limits");
                assertTrue(bench.seconds < 20.0, "took " + bench.seconds);
            }
        }
    }

    @Test
    void moreDelaySuggestsLessGainAndNeverTheOldOneThatShook() {
        double previous = Double.POSITIVE_INFINITY;
        for (double delay : new double[] {0.0, 0.01, 0.02, 0.04}) {
            Bench bench = new Bench();
            bench.turret.delay = delay;
            bench.run(Mode.MEASURE, 30.0);
            double suggested = bench.test.measured().orElseThrow().suggestedP(kDt);
            assertTrue(suggested < previous && suggested > 15.0 && suggested < 90.0, "kP " + suggested);
            previous = suggested;
        }
    }

    @Test
    void suggestedGainsPassTheSetMoves() {
        for (double delay : new double[] {0.005, 0.015}) {
            Bench bench = new Bench();
            bench.turret.kS = 0.4;
            bench.turret.breakaway = 0.5;
            bench.turret.delay = delay;
            bench.run(Mode.MEASURE, 30.0);
            MotionFit.Result result = bench.test.measured().orElseThrow();
            bench.controller.setGains(
                    new ProfiledMechanismController.Gains(
                            result.kS(), result.kV(), result.kA(), 0.0, result.suggestedP(kDt), 0.0));
            bench.run(Mode.MOVES, 30.0);
            assertEquals("Good", bench.test.moves().orElseThrow().advice(kAccel, 0.25, 0.25));
            assertTrue(bench.test.measured().isPresent(), "a moves-only run keeps the measurement");
        }
    }

    @Test
    void setMovesCatchAGainThatShakes() {
        Bench bench = new Bench();
        bench.turret.delay = 0.03;
        bench.controller.setGains(
                new ProfiledMechanismController.Gains(0.25, 3.42, 0.05, 0.0, 180.0, 0.0));
        bench.run(Mode.MOVES, 30.0);
        assertEquals("Shaking: lower kP", bench.test.moves().orElseThrow().advice(kAccel, 0.25, 0.25));
    }

    @Test
    void frictionVoltageAboveTheRealFrictionIsNamedAsTheCause() {
        Bench bench = new Bench();
        bench.turret.kS = 0.0;
        bench.turret.breakaway = 0.0;
        bench.run(Mode.MEASURE_AND_MOVES, 40.0);
        double measured = bench.test.measured().orElseThrow().kS();
        assertEquals(0.0, measured, 0.03);
        assertEquals(
                "Shaking: lower kS to the suggested one",
                bench.test.moves().orElseThrow().advice(kAccel, 0.25, measured));
    }

    @Test
    void lessAccelerationCuresOvershootFromALateSensor() {
        Bench bench = new Bench();
        bench.turret.delay = 0.035;
        bench.run(Mode.MOVES, 30.0);
        assertEquals(
                "Overshoots: try MaxAccel 650",
                bench.test.moves().orElseThrow().advice(kAccel, 0.25, 0.25));

        bench.accel = 650.0;
        bench.run(Mode.MOVES, 30.0);
        assertEquals("Good", bench.test.moves().orElseThrow().advice(bench.accel, 0.25, 0.25));
    }

    @Test
    void stopsWhenTheTurretGoesTheWrongWay() {
        Bench bench = new Bench();
        bench.turret.reversed = true;
        bench.run(Mode.MEASURE_AND_MOVES, 30.0);
        assertStopped(bench, "wrong way");
        assertTrue(bench.highest < 15.0, "stopped quickly, at " + bench.highest);
    }

    @Test
    void stopsWhenTheTurretDoesNotMove() {
        Bench bench = new Bench();
        bench.turret.breakaway = 5.0;
        bench.run(Mode.MEASURE_AND_MOVES, 30.0);
        assertStopped(bench, "did not move at 2.0 V");
    }

    @Test
    void stopsWhenSomethingBlocksTheTurret() {
        Bench bench = new Bench();
        bench.turret.stuckAboveDeg = 60.0;
        bench.run(Mode.MEASURE_AND_MOVES, 30.0);
        assertStopped(bench, "stopped partway");
    }

    @Test
    void setMovesStopWhenTheTurretIsBlockedFromTheStart() {
        Bench bench = new Bench();
        bench.turret.breakaway = 5.0;
        bench.run(Mode.MOVES, 30.0);
        assertStopped(bench, "stopped partway");
        assertTrue(bench.seconds < 4.0, "took " + bench.seconds);
    }

    @Test
    void setMovesStopWhenSomethingBlocksTheTurretPartway() {
        Bench bench = new Bench();
        bench.turret.stuckAboveDeg = 20.0;
        bench.run(Mode.MOVES, 30.0);
        assertStopped(bench, "stopped partway");
        assertTrue(bench.seconds < 4.0, "took " + bench.seconds);
    }

    @Test
    void setMovesStopWhenTheTurretGoesTheWrongWay() {
        Bench bench = new Bench();
        bench.turret.reversed = true;
        bench.run(Mode.MOVES, 30.0);
        assertStopped(bench, "wrong way");
        assertTrue(bench.lowest > -40.0, "stopped quickly, at " + bench.lowest);
    }

    @Test
    void stopsPastTheTravelLimitOrWithoutAReading() {
        TurretTuningTest test = new TurretTuningTest(kConfig);
        test.start(Mode.MOVES, 130.0, kAccel);
        assertEquals(Kind.STOP, test.update(159.0).kind());
        assertTrue(test.hasFailed());

        test.start(Mode.MOVES, 130.0, kAccel);
        assertFalse(test.hasFailed(), "a new run starts clean");
        assertEquals(Kind.STOP, test.update(Double.NaN).kind());
        assertTrue(test.hasFailed());
    }

    @Test
    void lettingGoStopsAtOnceAndLeavesNoResult() {
        Bench bench = new Bench();
        bench.run(Mode.MEASURE, 5.0);
        assertTrue(bench.test.isRunning());
        bench.test.cancel();
        assertFalse(bench.test.isRunning());
        assertEquals("Stopped early: button released or robot disabled", bench.test.status());
        assertEquals(new Action(Kind.STOP, 0.0), bench.test.update(0.0));
        assertTrue(bench.test.measured().isEmpty());

        // Starting again after stopping in the middle of a move must not reuse the old move.
        bench.run(Mode.MOVES, 2.0);
        bench.test.cancel();
        bench.run(Mode.MOVES, 30.0);
        assertEquals("Done", bench.test.status());
    }

    private static void assertStopped(Bench bench, String reason) {
        assertTrue(bench.test.hasFailed());
        assertTrue(bench.test.status().contains(reason), bench.test.status());
        assertFalse(bench.test.isRunning());
        assertTrue(bench.test.measured().isEmpty());
    }
}
