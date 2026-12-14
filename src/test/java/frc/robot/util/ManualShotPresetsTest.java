package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.util.ManualShotPresets.Preset;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

class ManualShotPresetsTest {
    @AfterEach
    void reset() {
        ManualShotPresets.onDisable();
    }

    @Test
    void valuesAboveTheHardMaximumsAreClampedDown() {
        assertEquals(ManualShotPresets.kMaxRpm, ManualShotPresets.clampRpm(99999.0));
        assertEquals(ManualShotPresets.kMaxHoodDeg, ManualShotPresets.clampHoodDeg(80.0));
        assertEquals(ManualShotPresets.kMaxTurretDeg, ManualShotPresets.clampTurretDeg(170.0));
        assertEquals(-ManualShotPresets.kMaxTurretDeg, ManualShotPresets.clampTurretDeg(-170.0));
    }

    @Test
    void negativeValuesAreClampedUp() {
        assertEquals(0.0, ManualShotPresets.clampRpm(-5.0));
        assertEquals(0.0, ManualShotPresets.clampHoodDeg(-5.0));
    }

    @Test
    void valuesInRangePassThrough() {
        assertEquals(2500.0, ManualShotPresets.clampRpm(2500.0));
        assertEquals(8.0, ManualShotPresets.clampHoodDeg(8.0));
    }

    @Test
    void everyPresetDefaultIsWithinTheHardMaximums() {
        for (Preset p : Preset.values()) {
            assertTrue(p.rpm() <= ManualShotPresets.kMaxRpm);
            assertTrue(p.hoodDeg() <= ManualShotPresets.kMaxHoodDeg);
            assertTrue(Math.abs(p.turretDeg()) <= ManualShotPresets.kMaxTurretDeg);
        }
    }

    @Test
    void presetsGetStrongerFromShortToFar() {
        assertTrue(Preset.SHORT.rpm() < Preset.MEDIUM.rpm());
        assertTrue(Preset.MEDIUM.rpm() < Preset.FAR.rpm());
    }

    @Test
    void shortIsSelectedAfterDisable() {
        ManualShotPresets.select(Preset.FAR);
        assertEquals(Preset.FAR, ManualShotPresets.selected());
        DemoMode.onDisable();
        assertEquals(Preset.SHORT, ManualShotPresets.selected());
    }
}
