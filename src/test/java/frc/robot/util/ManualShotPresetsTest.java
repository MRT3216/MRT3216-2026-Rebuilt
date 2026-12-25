package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import frc.robot.util.ManualShotPresets.Preset;
import frc.robot.util.ManualShotPresets.Snapshot;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class ManualShotPresetsTest {
    // The tests use the same dashboard entries a person would, by name.
    private static final NetworkTableInstance dashboard = NetworkTableInstance.getDefault();
    private static final BooleanPublisher commissionSwitch =
            dashboard.getBooleanTopic("Demo/ManualShotCommissioned").publish();

    private static void commission(boolean on) {
        commissionSwitch.set(on);
        ManualShotPresets.readSwitchForTest();
    }

    private static final List<Snapshot> today =
            List.of(
                    new Snapshot(Preset.SHORT, 0.0, 3.0, 2000.0),
                    new Snapshot(Preset.MEDIUM, 0.0, 11.0, 3000.0),
                    new Snapshot(Preset.FAR, 0.0, 14.0, 3500.0));

    @BeforeEach
    @AfterEach
    void reset() {
        commission(false);
        ManualShotPresets.setTestedForTest(ManualShotPresets.kTested);
        ManualShotPresets.onDisable();
    }

    @Test
    void theDashboardCannotEditPresets() {
        String[] fields = {"TurretDeg", "HoodDeg", "Rpm"};
        for (Preset p : Preset.values()) {
            for (String field : fields) {
                // A number that can be tuned publishes its entry when it is created.
                String key = "/Tuning/Demo/Preset/" + p.name() + "/" + field;
                assertFalse(dashboard.getTopic(key).exists(), key);
            }
        }
        assertFalse(ManualShotPresets.kTunePresets, "a tuning build must not be merged");
    }

    @Test
    void thePermissionSwitchStartsOff() {
        // A key no test writes to: reset() turns the real switch off, which would hide a bad default.
        assertFalse(ManualShotPresets.newSwitch("Test/UntouchedSwitch").get());
        assertFalse(dashboard.getEntry("Test/UntouchedSwitch").getBoolean(true));
    }

    @Test
    void aStaleSwitchCannotRunNumbersNobodyTested() {
        // The switch is on from the start, as after a redeploy with the dashboard still connected.
        commission(true);
        for (Preset p : Preset.values()) {
            boolean listed =
                    ManualShotPresets.kTested.contains(
                            new Snapshot(p, p.turretDeg(), p.hoodDeg(), p.rpm()));
            assertEquals(listed, Snapshot.take(p) != null, p.name());
        }
        // Any one number different from what was tested, or only another preset tested: no shot.
        for (Snapshot old :
                new Snapshot[] {
                    new Snapshot(Preset.FAR, 1.0, 14.0, 3500.0),
                    new Snapshot(Preset.FAR, 0.0, 13.0, 3500.0),
                    new Snapshot(Preset.FAR, 0.0, 14.0, 3400.0),
                    new Snapshot(Preset.SHORT, 0.0, 14.0, 3500.0)
                }) {
            ManualShotPresets.setTestedForTest(List.of(old));
            assertNull(Snapshot.take(Preset.FAR), old.toString());
        }
        ManualShotPresets.setTestedForTest(today);
        assertEquals(today.get(2), Snapshot.take(Preset.FAR));
    }

    @Test
    void everyTestedPresetIsStillInUse() {
        for (Snapshot s : ManualShotPresets.kTested) {
            Preset p = s.preset();
            assertEquals(new Snapshot(p, p.turretDeg(), p.hoodDeg(), p.rpm()), s);
        }
    }

    @Test
    void noPresetRunsUntilCommissioned() {
        ManualShotPresets.setTestedForTest(today);
        for (Preset p : Preset.values()) {
            assertNull(Snapshot.take(p));
        }
        commission(true);
        for (Preset p : Preset.values()) {
            assertEquals(new Snapshot(p, p.turretDeg(), p.hoodDeg(), p.rpm()), Snapshot.take(p));
            assertTrue(Snapshot.take(p).rpm() > 0.0);
        }
        commission(false);
        assertFalse(ManualShotPresets.isCommissioned());
        assertNull(Snapshot.take(Preset.SHORT));
    }

    @Test
    void presetsAreTheNumbersInTheCode() {
        ManualShotPresets.setTestedForTest(today);
        commission(true);
        assertEquals(new Snapshot(Preset.SHORT, 0.0, 3.0, 2000.0), Snapshot.take(Preset.SHORT));
        assertEquals(new Snapshot(Preset.MEDIUM, 0.0, 11.0, 3000.0), Snapshot.take(Preset.MEDIUM));
        assertEquals(new Snapshot(Preset.FAR, 0.0, 14.0, 3500.0), Snapshot.take(Preset.FAR));
    }

    @Test
    void aPresetWithAnyNonFiniteValueNeverRuns() {
        for (double bad : new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            assertNull(Snapshot.of(Preset.SHORT, bad, 3.0, 2000.0));
            assertNull(Snapshot.of(Preset.SHORT, 0.0, bad, 2000.0));
            assertNull(Snapshot.of(Preset.SHORT, 0.0, 3.0, bad));
        }
    }

    @Test
    void aSnapshotIsClampedToTheHardMaximums() {
        assertEquals(
                new Snapshot(Preset.SHORT, 90.0, 14.0, 3600.0),
                Snapshot.of(Preset.SHORT, 170.0, 80.0, 99999.0));
        assertEquals(
                new Snapshot(Preset.SHORT, -90.0, 0.0, 0.0),
                Snapshot.of(Preset.SHORT, -170.0, -5.0, -5.0));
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
    void valuesInRangePassThrough() {
        assertEquals(2500.0, ManualShotPresets.clampRpm(2500.0));
        assertEquals(8.0, ManualShotPresets.clampHoodDeg(8.0));
        assertEquals(-45.0, ManualShotPresets.clampTurretDeg(-45.0));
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
