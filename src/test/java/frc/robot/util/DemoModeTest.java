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
        // Robot.disabledInit() calls onDisable(); an armed shooter must not survive it.
        DemoMode.setArmed(true);
        assertTrue(DemoMode.canShoot());
        DemoMode.onDisable();
        assertFalse(DemoMode.canShoot());
    }

    @Test
    void tagShotNeedsBothPermissionAndATagAtThePress() {
        org.junit.jupiter.api.Assertions.assertTrue(DemoMode.shotMayStart(true, true));
        org.junit.jupiter.api.Assertions.assertFalse(DemoMode.shotMayStart(true, false));
        org.junit.jupiter.api.Assertions.assertFalse(DemoMode.shotMayStart(false, true));
        org.junit.jupiter.api.Assertions.assertFalse(DemoMode.shotMayStart(false, false));
    }

    @Test
    void staleTagWarningNeedsArmingNotJustPermission() {
        org.junit.jupiter.api.Assertions.assertTrue(DemoMode.staleTagWarning(true, true, false));
        org.junit.jupiter.api.Assertions.assertFalse(DemoMode.staleTagWarning(false, true, false));
        org.junit.jupiter.api.Assertions.assertFalse(DemoMode.staleTagWarning(true, false, false));
        org.junit.jupiter.api.Assertions.assertFalse(DemoMode.staleTagWarning(true, true, true));
    }
}
