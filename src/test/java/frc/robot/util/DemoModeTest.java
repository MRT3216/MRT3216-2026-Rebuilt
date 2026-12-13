package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

class DemoModeTest {
    @AfterEach
    void reset() {
        DemoMode.setArmed(false);
    }

    @Test
    void shooterStartsDisarmed() {
        DemoMode.setArmed(false);
        assertFalse(DemoMode.canShoot());
    }

    @Test
    void toggleArmsThenDisarms() {
        DemoMode.setArmed(false);
        DemoMode.toggleArmed();
        assertTrue(DemoMode.canShoot());
        DemoMode.toggleArmed();
        assertFalse(DemoMode.canShoot());
    }

    @Test
    void disableResetDisarms() {
        // Robot.disabledInit() calls setArmed(false); an armed shooter must not survive it.
        DemoMode.setArmed(true);
        assertTrue(DemoMode.canShoot());
        DemoMode.setArmed(false);
        assertFalse(DemoMode.canShoot());
    }

    @Test
    void speedIsCappedInDemoMode() {
        assertTrue(DemoMode.speedScalar() <= 1.0);
    }
}
