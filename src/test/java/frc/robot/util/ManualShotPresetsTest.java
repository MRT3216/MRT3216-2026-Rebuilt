package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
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
    void hardMaximumsAreTheSpecifiedValues() {
        assertEquals(3600.0, ManualShotPresets.kMaxRpm);
        assertEquals(14.0, ManualShotPresets.kMaxHoodDeg);
        assertEquals(90.0, ManualShotPresets.kMaxTurretDeg);
    }

    @Test
    void nonFiniteValuesBecomeZero() {
        for (double bad : new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            assertEquals(0.0, ManualShotPresets.clampRpm(bad));
            assertEquals(0.0, ManualShotPresets.clampHoodDeg(bad));
            assertEquals(0.0, ManualShotPresets.clampTurretDeg(bad));
        }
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
            assertTrue(p.defaultRpm() <= 3600.0 && p.defaultRpm() >= 0.0);
            assertTrue(p.defaultHoodDeg() <= 14.0 && p.defaultHoodDeg() >= 0.0);
            assertTrue(Math.abs(p.defaultTurretDeg()) <= 90.0);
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

    @Test
    void manualShotRpmIsZeroUntilCommissioned() {
        ManualShotPresets.setCommissionedForTest(false);
        try {
            for (Preset p : Preset.values()) {
                assertEquals(0.0, ManualShotPresets.effectiveRpm(p));
            }
            ManualShotPresets.setCommissionedForTest(true);
            for (Preset p : Preset.values()) {
                assertEquals(p.rpm(), ManualShotPresets.effectiveRpm(p));
                assertTrue(ManualShotPresets.effectiveRpm(p) > 0.0);
            }
        } finally {
            ManualShotPresets.setCommissionedForTest(null);
        }
    }

    @Test
    void canRunFollowsTheCommissioningSwitch() {
        try {
            ManualShotPresets.setCommissionedForTest(false);
            for (Preset p : Preset.values()) {
                assertFalse(ManualShotPresets.canRun(p));
            }
            ManualShotPresets.setCommissionedForTest(true);
            for (Preset p : Preset.values()) {
                assertTrue(ManualShotPresets.canRun(p));
            }
            // Switching it off again (even mid-shot) turns canRun false at once.
            ManualShotPresets.setCommissionedForTest(false);
            assertFalse(ManualShotPresets.canRun(Preset.SHORT));
        } finally {
            ManualShotPresets.setCommissionedForTest(null);
        }
    }

    @Test
    void commissioningIsOffByDefault() {
        ManualShotPresets.setCommissionedForTest(null);
        assertFalse(ManualShotPresets.isCommissioned());
        for (Preset p : Preset.values()) {
            assertEquals(null, ManualShotPresets.Snapshot.take(p));
        }
    }

    @Test
    void snapshotReadsTheGivenPresetNotTheSelectedOne() {
        try {
            ManualShotPresets.setCommissionedForTest(true);
            ManualShotPresets.select(Preset.SHORT);
            var snap = ManualShotPresets.Snapshot.take(Preset.FAR);
            assertEquals(Preset.FAR, snap.preset());
            assertEquals(Preset.FAR.rpm(), snap.rpm());
            assertEquals(Preset.FAR.hoodDeg(), snap.hoodDeg());
            assertEquals(Preset.FAR.turretDeg(), snap.turretDeg());
        } finally {
            ManualShotPresets.setCommissionedForTest(null);
        }
    }

    @Test
    void rightStickCycleStepsShortMediumFarAndWraps() {
        assertEquals(Preset.MEDIUM, ManualShotPresets.next(Preset.SHORT));
        assertEquals(Preset.FAR, ManualShotPresets.next(Preset.MEDIUM));
        assertEquals(Preset.SHORT, ManualShotPresets.next(Preset.FAR));
        ManualShotPresets.onDisable();
        assertEquals(Preset.MEDIUM, ManualShotPresets.cycle());
        assertEquals(Preset.FAR, ManualShotPresets.cycle());
        assertEquals(Preset.SHORT, ManualShotPresets.cycle());
        assertEquals(Preset.SHORT, ManualShotPresets.selected());
    }
}
