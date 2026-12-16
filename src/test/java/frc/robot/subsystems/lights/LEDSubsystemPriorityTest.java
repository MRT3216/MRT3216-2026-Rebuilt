package frc.robot.subsystems.lights;

import static frc.robot.subsystems.lights.LEDSubsystem.Mode.*;
import static frc.robot.subsystems.lights.LEDSubsystem.selectMode;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class LEDSubsystemPriorityTest {
    // selectMode(disabled, auto, demoCritical, defence, hasDemoPattern)

    @Test
    void lowBatteryBeatsDefenceMode() {
        assertEquals(CRITICAL, selectMode(false, false, true, true, true));
    }

    @Test
    void defenceBeatsOrdinaryDemoPattern() {
        assertEquals(DEFENCE, selectMode(false, false, false, true, true));
    }

    @Test
    void disabledAndAutoComeFirst() {
        assertEquals(DISABLED, selectMode(true, false, true, true, true));
        assertEquals(AUTO, selectMode(false, true, true, true, true));
    }

    @Test
    void demoThenAttractWhenNothingElse() {
        assertEquals(DEMO, selectMode(false, false, false, false, true));
        assertEquals(ATTRACT, selectMode(false, false, false, false, false));
    }

    @Test
    void onlyLowBatteryAndFaultAreCritical() {
        assertTrue(DemoLedPattern.LOW_BATTERY.isCritical());
        assertTrue(DemoLedPattern.FAULT.isCritical());
        assertFalse(DemoLedPattern.SHOOTING.isCritical());
        assertFalse(DemoLedPattern.DISARMED.isCritical());
    }
}
