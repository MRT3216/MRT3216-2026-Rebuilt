package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.TurretPositionTrust.trustStartingPosition;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class TurretPositionTrustTest {
    @Test
    void realRobotWithAFailedSolveIsNeverTrusted() {
        // The safety half: on hardware a failed CRT solve keeps the profiled turret at 0 V.
        assertFalse(trustStartingPosition(true, false, false));
    }

    @Test
    void realRobotTrustsASolveOrCrtOff() {
        assertTrue(trustStartingPosition(true, true, false));
        assertTrue(trustStartingPosition(false, false, false));
    }

    @Test
    void simTrustsTheStartingPositionWhenTheSolveFails() {
        assertTrue(trustStartingPosition(true, false, true));
        assertTrue(trustStartingPosition(true, true, true));
        assertTrue(trustStartingPosition(false, false, true));
    }
}
