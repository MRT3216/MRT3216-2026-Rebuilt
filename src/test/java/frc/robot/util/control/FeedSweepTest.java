package frc.robot.util.control;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class FeedSweepTest {
    private static final double kDt = 0.02;
    private static final double kDeg = 1.0 / 360.0;
    private static final double kBottom = 0.0;
    private static final double kTop = 125.0 * kDeg;

    @Test
    void risesFromDeployedToStowedOverTheRiseTime() {
        var sweep = new FeedSweep(kBottom, kTop, 4.0, 0.0, 0.0);
        sweep.reset(0.0);
        FeedSweep.Goal goal = null;
        for (int i = 0; i < 100; i++) { // 2 s, half way
            goal = sweep.update(kDt, true);
        }
        assertEquals(kTop / 2, goal.position(), 1e-9);
        assertEquals(kTop / 4.0, goal.velocity(), 1e-9);
        for (int i = 0; i < 100; i++) {
            goal = sweep.update(kDt, true);
        }
        assertTrue(sweep.isFinished());
        assertEquals(kTop, goal.position(), 1e-9);
        assertEquals(0.0, goal.velocity(), 1e-9);
    }

    @Test
    void pausesWhenFeedingStops() {
        var sweep = new FeedSweep(kBottom, kTop, 4.0, 4.0 * kDeg, 1.5);
        sweep.reset(0.0);
        for (int i = 0; i < 50; i++) {
            sweep.update(kDt, true);
        }
        FeedSweep.Goal paused = sweep.update(kDt, false);
        for (int i = 0; i < 50; i++) {
            FeedSweep.Goal again = sweep.update(kDt, false);
            assertEquals(paused.position(), again.position(), 1e-12);
            assertEquals(0.0, again.velocity(), 1e-12);
        }
        assertFalse(sweep.isFinished());
    }

    @Test
    void wiggleStaysWithinAmplitudeAndRange() {
        double amplitude = 4.0 * kDeg;
        var sweep = new FeedSweep(kBottom, kTop, 4.0, amplitude, 1.5);
        sweep.reset(0.0);
        double base = 0.0;
        double riseRate = kTop / 4.0;
        boolean wentUp = false;
        boolean wentDown = false;
        for (int i = 0; i < 250; i++) {
            base = Math.min(kTop, base + riseRate * kDt);
            FeedSweep.Goal goal = sweep.update(kDt, true);
            assertTrue(goal.position() >= kBottom && goal.position() <= kTop);
            assertTrue(Math.abs(goal.position() - base) <= amplitude + 1e-9);
            wentUp |= goal.velocity() > riseRate;
            wentDown |= goal.velocity() < riseRate - 1e-9;
        }
        assertTrue(wentUp && wentDown, "wiggle should speed up and slow down the rise");
    }

    @Test
    void wiggleStartsByGoingUpSoTheArmDoesNotPushIntoTheDeployStop() {
        var sweep = new FeedSweep(kBottom, kTop, 4.0, 4.0 * kDeg, 1.5);
        sweep.reset(0.0);
        FeedSweep.Goal first = sweep.update(kDt, true);
        assertTrue(first.position() > 0.0);
        assertTrue(first.velocity() > 0.0);
    }

    @Test
    void resetStartsFromTheCurrentArmPosition() {
        var sweep = new FeedSweep(kBottom, kTop, 4.0, 0.0, 0.0);
        sweep.reset(60.0 * kDeg);
        FeedSweep.Goal goal = sweep.update(kDt, true);
        assertEquals(60.0 * kDeg + kTop / 4.0 * kDt, goal.position(), 1e-9);
        sweep.reset(200.0 * kDeg);
        assertTrue(sweep.isFinished());
    }
}
