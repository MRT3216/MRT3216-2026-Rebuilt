package frc.robot.util;

import java.util.Arrays;

/** The crowd shot's test hooks, for tests in other packages. */
public final class ManualShotPresetsTestAccess {
    private ManualShotPresetsTestAccess() {}

    /** Treats today's numbers in the code as tested on the robot. */
    public static void approveCurrentNumbers() {
        ManualShotPresets.setTestedForTest(
                Arrays.stream(ManualShotPresets.Preset.values())
                        .map(p -> new ManualShotPresets.Snapshot(p, p.turretDeg(), p.hoodDeg(), p.rpm()))
                        .toList());
    }

    /** Treats slightly different numbers as tested, as after an edit that nobody tried again. */
    public static void approveOtherNumbers() {
        ManualShotPresets.setTestedForTest(
                Arrays.stream(ManualShotPresets.Preset.values())
                        .map(
                                p ->
                                        new ManualShotPresets.Snapshot(
                                                p, p.turretDeg(), p.hoodDeg(), p.rpm() + 50.0))
                        .toList());
    }

    /** Back to the list in the code. */
    public static void restoreTestedList() {
        ManualShotPresets.setTestedForTest(ManualShotPresets.kTested);
    }

    /** Reads the dashboard switch, as AdvantageKit does every loop. */
    public static void readSwitch() {
        ManualShotPresets.readSwitchForTest();
    }
}
