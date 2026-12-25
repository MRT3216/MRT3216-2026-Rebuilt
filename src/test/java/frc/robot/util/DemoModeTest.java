package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

class DemoModeTest {
    private static final BooleanPublisher demoSwitch =
            NetworkTableInstance.getDefault().getBooleanTopic("Demo/Enabled").publish();

    @BeforeAll
    static void pauseClock() {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
    }

    @AfterAll
    static void resumeClock() {
        SimHooks.resumeTiming();
    }

    @BeforeEach
    void waitOutTheStart() {
        DemoMode.restartForTest();
        DemoMode.periodic();
        SimHooks.stepTiming(DemoMode.kStartupWaitSeconds + 0.1);
    }

    @AfterEach
    void reset() {
        DemoMode.setArmed(false);
    }

    @Test
    void armingIsRefusedForTenSecondsAfterTheCodeStarts() {
        DemoMode.restartForTest();
        DemoMode.toggleArmed();
        assertFalse(DemoMode.isShooterArmed(), "before the first loop");
        DemoMode.periodic();
        SimHooks.stepTiming(9.9);
        DemoMode.periodic(); // later loops do not start the wait again
        DemoMode.toggleArmed();
        assertFalse(DemoMode.isShooterArmed(), "9.9 s");
        assertFalse(DemoMode.canShoot(), "9.9 s");
        SimHooks.stepTiming(0.2);
        assertFalse(DemoMode.isShooterArmed(), "a refused press does not arm later");
        assertFalse(DemoMode.canShoot());
        DemoMode.toggleArmed();
        assertTrue(DemoMode.canShoot(), "10.1 s");
    }

    @Test
    void theWaitAlsoHoldsWithDemoModeOff() throws ReflectiveOperationException {
        setDemoSwitch(false);
        try {
            assertTrue(DemoMode.canShoot(), "off needs no arming");
            DemoMode.restartForTest();
            DemoMode.periodic();
            assertFalse(DemoMode.canShoot(), "code just started");
            SimHooks.stepTiming(DemoMode.kStartupWaitSeconds + 0.1);
            assertTrue(DemoMode.canShoot());
        } finally {
            setDemoSwitch(true);
        }
    }

    /** Sets Demo/Enabled and reads it, as AdvantageKit does at the start of every loop. */
    private static void setDemoSwitch(boolean on) throws ReflectiveOperationException {
        demoSwitch.set(on);
        var f = DemoMode.class.getDeclaredField("enabled");
        f.setAccessible(true);
        ((LoggedNetworkBoolean) f.get(null)).periodic();
    }

    @Test
    void disablingDoesNotStartTheWaitAgain() {
        DemoMode.onDisable();
        DemoMode.periodic();
        DemoMode.toggleArmed();
        assertTrue(DemoMode.canShoot());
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
    void staleTagWarningNeedsArmingNotJustPermission() {
        org.junit.jupiter.api.Assertions.assertTrue(DemoMode.staleTagWarning(true, true, false));
        org.junit.jupiter.api.Assertions.assertFalse(DemoMode.staleTagWarning(false, true, false));
        org.junit.jupiter.api.Assertions.assertFalse(DemoMode.staleTagWarning(true, false, false));
        org.junit.jupiter.api.Assertions.assertFalse(DemoMode.staleTagWarning(true, true, true));
    }
}
