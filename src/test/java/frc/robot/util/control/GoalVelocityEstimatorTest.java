package frc.robot.util.control;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import org.junit.jupiter.api.Test;

class GoalVelocityEstimatorTest {
    private static final double kDt = 0.02;
    private static final double kDeg = 1.0 / 360.0;

    private static GoalVelocityEstimator estimator() {
        return new GoalVelocityEstimator(20.0 * kDeg, 600.0 * kDeg, 0.5);
    }

    @Test
    void firstSampleIsZero() {
        assertEquals(0.0, estimator().update(10.0 * kDeg, kDt));
    }

    @Test
    void convergesToASteadySweep() {
        var est = estimator();
        double goal = 0;
        double v = 0;
        for (int i = 0; i < 30; i++) {
            goal += 90.0 * kDeg * kDt;
            v = est.update(goal, kDt);
        }
        assertEquals(90.0 * kDeg, v, 0.5 * kDeg);
    }

    @Test
    void aWrapJumpIsNotMotion() {
        var est = estimator();
        est.update(170.0 * kDeg, kDt);
        est.update(172.0 * kDeg, kDt);
        assertEquals(0.0, est.update(-188.0 * kDeg, kDt)); // wrapped 360 deg
    }

    @Test
    void clampsAndRejectsBadSamples() {
        var est = new GoalVelocityEstimator(1.0, 1.0, 1.0);
        est.update(0, kDt);
        assertEquals(1.0, est.update(0.5, kDt), 1e-12); // 25 rot/s raw, clamped to 1
        assertEquals(0.0, est.update(Double.NaN, kDt));
        assertEquals(0.0, est.update(0.6, kDt)); // history was reset by the bad sample
        assertThrows(IllegalArgumentException.class, () -> new GoalVelocityEstimator(0, 1, 0.5));
        assertThrows(IllegalArgumentException.class, () -> new GoalVelocityEstimator(1, 1, 1.5));
    }
}
