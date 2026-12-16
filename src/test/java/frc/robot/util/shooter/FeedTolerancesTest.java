package frc.robot.util.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.kFeedTolerances;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** Pins the production feed tolerances to their specified values at each boundary. */
class FeedTolerancesTest {
    private static FeedGate.Sample sample(
            double turretErr, double hoodErr, double flywheelErr, double now) {
        return new FeedGate.Sample(
                false,
                true,
                true,
                30.0 + turretErr,
                30.0,
                true,
                8.0 + hoodErr,
                8.0,
                3000.0 + flywheelErr,
                3000.0,
                now);
    }

    /** Loops (20 ms) until the gate feeds with constant errors, or -1. */
    private static int loopsToFeed(double turretErr, double hoodErr, double flywheelErr) {
        var gate = new FeedGate(kFeedTolerances);
        for (int i = 0; i < 50; i++) {
            if (gate.update(sample(turretErr, hoodErr, flywheelErr, i * 0.02))) return i + 1;
        }
        return -1;
    }

    @Test
    void productionValuesAreAsSpecified() {
        assertEquals(2.0, kFeedTolerances.turretStartDeg());
        assertEquals(1.0, kFeedTolerances.hoodStartDeg());
        assertEquals(30.0, kFeedTolerances.flywheelStartRpm());
        assertEquals(6.0, kFeedTolerances.turretContinueDeg());
        assertEquals(3.0, kFeedTolerances.hoodContinueDeg());
        assertEquals(0.1, kFeedTolerances.holdSeconds());
    }

    @Test
    void holdIsSixLoops() {
        assertEquals(6, loopsToFeed(0.0, 0.0, 0.0));
    }

    @Test
    void startBoundariesAreInclusive() {
        assertEquals(6, loopsToFeed(2.0, 0.0, 0.0));
        assertEquals(-1, loopsToFeed(2.01, 0.0, 0.0));
        assertEquals(6, loopsToFeed(0.0, -1.0, 0.0));
        assertEquals(-1, loopsToFeed(0.0, -1.01, 0.0));
        assertEquals(6, loopsToFeed(0.0, 0.0, 30.0));
        assertEquals(-1, loopsToFeed(0.0, 0.0, 30.01));
    }

    @Test
    void continueBoundaries() {
        var gate = new FeedGate(kFeedTolerances);
        double t = 0.0;
        boolean started = false;
        for (int i = 0; i < 50 && !started; i++) {
            started = gate.update(sample(0, 0, 0, t));
            if (!started) t += 0.02;
        }
        assertTrue(started, "gate never opened with zero error");
        assertTrue(gate.update(sample(6.0, 3.0, -400.0, t += 0.02)), "edge of the band, flywheel dip");
        assertFalse(gate.update(sample(6.01, 0.0, 0.0, t += 0.02)));
    }
}
