package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import frc.robot.util.ManualShotPresets.Preset;
import java.util.HashMap;
import java.util.Map;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class ManualShotPresetsTest {
    // The test writes the same dashboard entries a person would, by name.
    private static final NetworkTableInstance dashboard = NetworkTableInstance.getDefault();
    private static final BooleanPublisher commissionSwitch =
            dashboard.getBooleanTopic("Demo/ManualShotCommissioned").publish();
    private static final Map<String, DoublePublisher> entries = new HashMap<>();

    private static void enter(Preset p, String field, double value) {
        entries.computeIfAbsent(
                        "Demo/Preset/" + p.name() + "/" + field, k -> dashboard.getDoubleTopic(k).publish())
                .set(value);
    }

    private static void enter(Preset p, double turretDeg, double hoodDeg, double rpm) {
        enter(p, "TurretDeg", turretDeg);
        enter(p, "HoodDeg", hoodDeg);
        enter(p, "Rpm", rpm);
        ManualShotPresets.readDashboardForTest();
    }

    /** One robot loop: read the dashboard, then the per-loop checks. */
    private static void loop() {
        ManualShotPresets.readDashboardForTest();
        DemoMode.periodic();
    }

    /** Turns the dashboard switch on or off, after the values have been left alone for a second. */
    private static void commission(boolean on) {
        for (int i = 0; i <= ManualShotPresets.kSteadyLoops; i++) {
            loop();
        }
        commissionSwitch.set(on);
        loop();
    }

    @BeforeEach
    @AfterEach
    void reset() {
        for (Preset p : Preset.values()) {
            enter(p, p.defaultTurretDeg(), p.defaultHoodDeg(), p.defaultRpm());
        }
        commissionSwitch.set(false);
        loop();
        ManualShotPresets.onDisable();
    }

    private static void assertLocked(Preset p) {
        assertFalse(ManualShotPresets.canRun(p));
        assertEquals(0.0, ManualShotPresets.effectiveRpm(p));
        assertNull(ManualShotPresets.Snapshot.take(p));
    }

    @Test
    void aPresetEditedAfterCommissioningIsLockedUntilApprovedAgain() {
        commission(true);
        enter(Preset.SHORT, 0.0, 14.0, 3600.0);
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
        enter(Preset.SHORT, turret + 1.0, hood, rpm);
        assertLocked(Preset.SHORT);
        enter(Preset.SHORT, turret, hood + 1.0, rpm);
        assertLocked(Preset.SHORT);
        enter(Preset.SHORT, turret, hood, rpm + 1.0);
        assertLocked(Preset.SHORT);
        enter(Preset.SHORT, turret, hood, rpm);
        assertTrue(ManualShotPresets.canRun(Preset.SHORT), "the approved values are back");
    }

    @Test
    void anEditArrivingWithTheSwitchIsNotApproved() {
        commission(false);
        commissionSwitch.set(true);
        enter(Preset.SHORT, 0.0, 14.0, 3600.0); // reaches the robot in the same loop as the switch
        for (int i = 0; i < 3 * ManualShotPresets.kSteadyLoops; i++) {
            loop();
            assertLocked(Preset.SHORT); // waiting does not approve it either
        }
        assertTrue(ManualShotPresets.canRun(Preset.FAR));
    }

    @Test
    void anEditJustBeforeTheSwitchIsNotApproved() {
        commission(false);
        enter(Preset.SHORT, 0.0, 14.0, 3600.0);
        for (int i = 0; i < ManualShotPresets.kSteadyLoops; i++) {
            loop();
        }
        commissionSwitch.set(true);
        loop();
        assertTrue(ManualShotPresets.canRun(Preset.SHORT), "unchanged for just long enough");

        commission(false);
        enter(Preset.SHORT, 0.0, 13.0, 3600.0);
        for (int i = 0; i < ManualShotPresets.kSteadyLoops - 1; i++) {
            loop();
        }
        commissionSwitch.set(true);
        loop();
        assertLocked(Preset.SHORT); // one loop too soon
    }

    @Test
    void aRunningShotLosesApprovalWhenTheSwitchGoesOffOrThePresetIsEdited() {
        commission(true);
        var shot = ManualShotPresets.Snapshot.take(Preset.MEDIUM);
        loop();
        assertTrue(shot.stillApproved());
        enter(Preset.SHORT, 0.0, 3.0, 1500.0);
        assertTrue(shot.stillApproved(), "another preset does not matter");
        enter(Preset.MEDIUM, 0.0, 11.0, 3100.0);
        assertFalse(shot.stillApproved());
        commission(false);
        commission(true); // approves 3100 RPM, which is not what this shot uses
        assertFalse(shot.stillApproved());

        var next = ManualShotPresets.Snapshot.take(Preset.MEDIUM);
        assertTrue(next.stillApproved());
        commissionSwitch.set(false);
        ManualShotPresets.readDashboardForTest();
        assertFalse(next.stillApproved());
    }

    @Test
    void approvedValuesAboveTheMaximumsAreStillClamped() {
        enter(Preset.SHORT, 170.0, 80.0, 99999.0);
        commission(true);
        var shot = ManualShotPresets.Snapshot.take(Preset.SHORT);
        assertEquals(ManualShotPresets.kMaxTurretDeg, shot.turretDeg());
        assertEquals(ManualShotPresets.kMaxHoodDeg, shot.hoodDeg());
        assertEquals(ManualShotPresets.kMaxRpm, shot.rpm());
        assertEquals(ManualShotPresets.kMaxRpm, ManualShotPresets.effectiveRpm(Preset.SHORT));
    }

    @Test
    void aPresetWithAnyNonFiniteValueNeverRuns() {
        for (double bad : new double[] {Double.NaN, Double.POSITIVE_INFINITY}) {
            double[][] entries = {{bad, 3.0, 2000.0}, {0.0, bad, 2000.0}, {0.0, 3.0, bad}};
            for (double[] v : entries) {
                commission(false);
                enter(Preset.SHORT, v[0], v[1], v[2]);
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
        for (Preset p : Preset.values()) {
            assertEquals(0.0, ManualShotPresets.effectiveRpm(p));
        }
        commission(true);
        for (Preset p : Preset.values()) {
            assertEquals(p.rpm(), ManualShotPresets.effectiveRpm(p));
            assertTrue(ManualShotPresets.effectiveRpm(p) > 0.0);
        }
    }

    @Test
    void canRunFollowsTheCommissioningSwitch() {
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
    }

    @Test
    void commissioningIsOffByDefault() {
        assertFalse(ManualShotPresets.isCommissioned());
        for (Preset p : Preset.values()) {
            assertEquals(null, ManualShotPresets.Snapshot.take(p));
        }
    }

    @Test
    void snapshotReadsTheGivenPresetNotTheSelectedOne() {
        commission(true);
        ManualShotPresets.select(Preset.SHORT);
        var snap = ManualShotPresets.Snapshot.take(Preset.FAR);
        assertEquals(Preset.FAR, snap.preset());
        assertEquals(Preset.FAR.rpm(), snap.rpm());
        assertEquals(Preset.FAR.hoodDeg(), snap.hoodDeg());
        assertEquals(Preset.FAR.turretDeg(), snap.turretDeg());
    }
}
