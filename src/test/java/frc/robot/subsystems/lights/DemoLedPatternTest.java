package frc.robot.subsystems.lights;

import static frc.robot.subsystems.lights.DemoLedPattern.*;
import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class DemoLedPatternTest {
    // resolve(lowBattery, manualShot, aiming, demoGateOn, armed, tagSeen)

    @Test
    void disarmedIsRedWithOptionalTagOverlay() {
        assertEquals(DISARMED, resolve(false, false, false, true, false, false));
        assertEquals(DISARMED_TAG, resolve(false, false, false, true, false, true));
    }

    @Test
    void armedIsAmberWithOptionalTagOverlay() {
        assertEquals(ARMED, resolve(false, false, false, true, true, false));
        assertEquals(ARMED_TAG, resolve(false, false, false, true, true, true));
    }

    @Test
    void aimingBeatsArmed() {
        assertEquals(AIMING, resolve(false, false, true, true, true, true));
    }

    @Test
    void manualShotBeatsAiming() {
        assertEquals(MANUAL_SHOT, resolve(false, true, true, true, true, true));
    }

    @Test
    void gateOffShowsUngatedWhateverTheArmState() {
        assertEquals(UNGATED, resolve(false, false, false, false, false, false));
        assertEquals(UNGATED, resolve(false, false, false, false, true, false));
        assertEquals(UNGATED_TAG, resolve(false, false, false, false, false, true));
        assertEquals(AIMING, resolve(false, false, true, false, false, true));
    }

    @Test
    void lowBatteryBeatsEverything() {
        assertEquals(LOW_BATTERY, resolve(true, true, true, true, true, true));
        assertEquals(LOW_BATTERY, resolve(true, false, false, true, false, false));
    }

    @Test
    void armedWithTagAndGatingOffIsStillUngatedTag() {
        assertEquals(UNGATED_TAG, resolve(false, false, false, false, true, true));
    }

    @Test
    void lowBatteryAndManualShotStillWinWithGatingOff() {
        assertEquals(LOW_BATTERY, resolve(true, true, true, false, true, true));
        assertEquals(LOW_BATTERY, resolve(true, false, false, false, false, false));
        assertEquals(MANUAL_SHOT, resolve(false, true, true, false, false, true));
        assertEquals(MANUAL_SHOT, resolve(false, true, false, false, true, false));
    }
}
