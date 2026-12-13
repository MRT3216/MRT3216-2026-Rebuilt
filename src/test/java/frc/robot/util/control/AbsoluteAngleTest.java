package frc.robot.util.control;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class AbsoluteAngleTest {
    private static final double kDeg = 1.0 / 360.0;
    // Intake pivot: raw reading 305.05 deg at the deploy stop (IntakeConstants.Pivot).
    private static final double kZero = 305.05 * kDeg;

    @Test
    void readsZeroAtTheZeroPoint() {
        assertEquals(0.0, AbsoluteAngle.centered(kZero, kZero, false), 1e-12);
    }

    @Test
    void noJumpJustBelowTheDeployStop() {
        // 5 deg below deployed: a plain 0-1 reading would show 355 deg here.
        double raw = kZero - 5.0 * kDeg;
        assertEquals(-5.0 * kDeg, AbsoluteAngle.centered(raw, kZero, false), 1e-12);
    }

    @Test
    void stowedReadsAcrossTheRawRollover() {
        // 125 deg up from 305.05 deg wraps the raw reading past 1.0 to 70.05 deg.
        double raw = (kZero + 125.0 * kDeg) % 1.0;
        assertEquals(125.0 * kDeg, AbsoluteAngle.centered(raw, kZero, false), 1e-12);
    }

    @Test
    void invertedFlipsTheDirection() {
        double raw = kZero - 30.0 * kDeg;
        assertEquals(30.0 * kDeg, AbsoluteAngle.centered(raw, kZero, true), 1e-12);
    }

    @Test
    void outputIsAlwaysWithinHalfATurn() {
        for (double raw = 0.0; raw < 1.0; raw += 0.01) {
            double angle = AbsoluteAngle.centered(raw, kZero, false);
            assertEquals(true, angle >= -0.5 && angle < 0.5);
        }
    }
}
