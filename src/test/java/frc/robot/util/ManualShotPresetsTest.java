package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.util.ManualShotPresets.Preset;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

class ManualShotPresetsTest {
    @AfterEach
    void reset() {
        for (Preset p : Preset.values()) {
            p.setForTest(p.defaultTurretDeg(), p.defaultHoodDeg(), p.defaultRpm());
        }
        ManualShotPresets.setCommissionedForTest(null);
        ManualShotPresets.periodic();
        ManualShotPresets.onDisable();
    }

    /** Turns the dashboard switch on or off and runs one robot loop. */
    private static void commission(boolean on) {
        ManualShotPresets.setCommissionedForTest(on);
        DemoMode.periodic();
    }

    private static void assertLocked(Preset p) {
        assertFalse(ManualShotPresets.canRun(p));
        assertEquals(0.0, ManualShotPresets.effectiveRpm(p));
        assertNull(ManualShotPresets.Snapshot.take(p));
    }

    @Test
    void aPresetEditedAfterCommissioningIsLockedUntilApprovedAgain() {
        commission(true);
        Preset.SHORT.setForTest(0.0, 14.0, 3600.0);
        assertLocked(Preset.SHORT); // at once, before the next loop
        DemoMode.periodic();
        assertLocked(Preset.SHORT);
        DemoMode.onDisable(); // selects SHORT again, but does not approve it
        DemoMode.periodic();
        assertLocked(Preset.SHORT);
        assertTrue(ManualShotPresets.canRun(Preset.FAR), "presets nobody edited still run");

        commission(false);
        commission(true);
        assertEquals(3600.0, ManualShotPresets.Snapshot.take(Preset.SHORT).rpm());
    }

    @Test
    void editingAnySingleValueLocksThePreset() {
        double turret = Preset.SHORT.defaultTurretDeg();
        double hood = Preset.SHORT.defaultHoodDeg();
        double rpm = Preset.SHORT.defaultRpm();
        commission(true);
        Preset.SHORT.setForTest(turret + 1.0, hood, rpm);
        assertLocked(Preset.SHORT);
        Preset.SHORT.setForTest(turret, hood + 1.0, rpm);
        assertLocked(Preset.SHORT);
        Preset.SHORT.setForTest(turret, hood, rpm + 1.0);
        assertLocked(Preset.SHORT);
        Preset.SHORT.setForTest(turret, hood, rpm);
        assertTrue(ManualShotPresets.canRun(Preset.SHORT), "the approved values are back");
    }

    @Test
    void aPresetWithAnyNonFiniteValueNeverRuns() {
        for (double bad : new double[] {Double.NaN, Double.POSITIVE_INFINITY}) {
            double[][] entries = {{bad, 3.0, 2000.0}, {0.0, bad, 2000.0}, {0.0, 3.0, bad}};
            for (double[] v : entries) {
                commission(false);
                Preset.SHORT.setForTest(v[0], v[1], v[2]);
                commission(true); // even when approved
                assertLocked(Preset.SHORT);
            }
        }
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
        commission(false);
        try {
            for (Preset p : Preset.values()) {
                assertEquals(0.0, ManualShotPresets.effectiveRpm(p));
            }
            commission(true);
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
            commission(false);
            for (Preset p : Preset.values()) {
                assertFalse(ManualShotPresets.canRun(p));
            }
            commission(true);
            for (Preset p : Preset.values()) {
                assertTrue(ManualShotPresets.canRun(p));
            }
            // Switching it off again (even mid-shot) turns canRun false at once.
            commission(false);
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
            commission(true);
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
}
