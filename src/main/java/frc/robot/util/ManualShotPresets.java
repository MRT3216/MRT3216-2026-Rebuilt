package frc.robot.util;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

/**
 * Manual (no tag) shot presets for the demo bot, for shots into a crowd. The driver picks SHORT,
 * MEDIUM or FAR on the D-pad and holds RB to shoot.
 *
 * <p>At a demo the robot uses only the numbers in this file; the dashboard cannot change them. To
 * tune them, deploy with {@link #kTunePresets} on, find the numbers in a clear lane, write them in
 * {@link Preset} and in {@link #kTested}, turn the flag off and deploy again. A preset that is not
 * in {@code kTested} with exactly its current numbers never runs at a demo. The hard maximums below limit every value, but they do
 * not make a shot safe for a crowd: only testing the exact numbers on the robot does.
 *
 * <p>PLACEHOLDER values: tune each preset on the robot, starting low. Defaults are deliberately
 * gentle, and SHORT is selected after every disable.
 */
public final class ManualShotPresets {
    private ManualShotPresets() {}

    /**
     * True only in a build made for tuning the presets, never at a demo: the presets can then be
     * edited on the dashboard under {@code /Tuning/Demo/Preset}. It is a constant, unlike {@code
     * Constants.tuningMode}, which the dashboard can turn on and which replaces the demo buttons.
     */
    public static final boolean kTunePresets = false;

    static {
        if (kTunePresets) {
            new Alert("Crowd-shot presets can be edited: do not use this build at a demo", AlertType.kError)
                    .set(true);
        }
    }

    /** Hard maximums, in code: values above these are clamped down. */
    public static final double kMaxRpm = 3600.0;

    public static final double kMaxHoodDeg = 14.0;
    public static final double kMaxTurretDeg = 90.0;

    public enum Preset {
        SHORT(0.0, 2000.0, 3.0),
        MEDIUM(0.0, 3000.0, 11.0),
        FAR(0.0, 3500.0, 14.0);

        private final LoggedTunableNumber turretDeg;
        private final LoggedTunableNumber rpm;
        private final LoggedTunableNumber hoodDeg;

        Preset(double turretDeg, double rpm, double hoodDeg) {
            String key = "Demo/Preset/" + name() + "/";
            this.turretDeg = new LoggedTunableNumber(key + "TurretDeg", turretDeg, kTunePresets);
            this.rpm = new LoggedTunableNumber(key + "Rpm", rpm, kTunePresets);
            this.hoodDeg = new LoggedTunableNumber(key + "HoodDeg", hoodDeg, kTunePresets);
        }

        public double turretDeg() {
            return clampTurretDeg(turretDeg.get());
        }

        public double rpm() {
            return clampRpm(rpm.get());
        }

        public double hoodDeg() {
            return clampHoodDeg(hoodDeg.get());
        }
    }

    /**
     * The presets a person has tested on the robot, with the exact numbers that were tested, for
     * example {@code new Snapshot(Preset.SHORT, turretDeg, hoodDeg, rpm)}. Empty: none is tested yet,
     * so no preset runs outside a tuning build. The approval is code, so it cannot outlive a change
     * to the numbers the way a dashboard value can.
     */
    static final List<Snapshot> kTested = List.of();

    private static List<Snapshot> tested = kTested;

    /** Test hook: use this list instead of {@link #kTested}. */
    static void setTestedForTest(List<Snapshot> list) {
        tested = list;
    }

    /** True if these exact numbers were tested on the robot, or this is a tuning build. */
    static boolean mayRun(Snapshot shot) {
        return kTunePresets || tested.contains(shot);
    }

    /**
     * Permission to use the manual shot. Until someone turns on this dashboard switch the shot may
     * not run: nothing spins up and nothing is fed. It starts off, but a dashboard that is still
     * connected when the robot restarts may send its old value again. That can only allow presets that
     * are in {@link #kTested}, and the shooter still starts disarmed.
     */
    private static final LoggedNetworkBoolean commissioned =
            newSwitch("Demo/ManualShotCommissioned");

    /** Test hook: read the dashboard switch, as AdvantageKit does at the start of every loop. */
    static void readSwitchForTest() {
        commissioned.periodic();
    }

    /** A permission switch that is off until someone turns it on. */
    static LoggedNetworkBoolean newSwitch(String key) {
        return new LoggedNetworkBoolean(key, false);
    }

    public static boolean isCommissioned() {
        return commissioned.get();
    }

    /** Values of one preset, read once so a shot never mixes values of two presets. */
    public record Snapshot(Preset preset, double turretDeg, double hoodDeg, double rpm) {
        /**
         * Reads the given preset in one step; null if it may not run. Use it through {@link
         * PresetShot}, which also checks the permission while the shot runs.
         */
        public static Snapshot take(Preset preset) {
            if (!isCommissioned()) {
                return null;
            }
            Snapshot shot =
                    of(preset, preset.turretDeg.get(), preset.hoodDeg.get(), preset.rpm.get());
            return shot != null && mayRun(shot) ? shot : null;
        }

        /** Clamped values, or null if any of them is NaN or infinite (possible while tuning). */
        static Snapshot of(Preset preset, double turretDeg, double hoodDeg, double rpm) {
            if (!Double.isFinite(turretDeg) || !Double.isFinite(hoodDeg) || !Double.isFinite(rpm)) {
                return null;
            }
            return new Snapshot(
                    preset, clampTurretDeg(turretDeg), clampHoodDeg(hoodDeg), clampRpm(rpm));
        }
    }

    private static Preset selected = Preset.SHORT;

    public static Preset selected() {
        return selected;
    }

    public static void select(Preset preset) {
        selected = preset;
        Logger.recordOutput("Demo/Preset/Selected", preset.name());
    }

    /** Back to the gentlest preset on every disable. */
    public static void onDisable() {
        select(Preset.SHORT);
    }

    public static double clampRpm(double rpm) {
        if (!Double.isFinite(rpm)) {
            return 0.0;
        }
        return MathUtil.clamp(rpm, 0.0, kMaxRpm);
    }

    public static double clampHoodDeg(double deg) {
        if (!Double.isFinite(deg)) {
            return 0.0;
        }
        return MathUtil.clamp(deg, 0.0, kMaxHoodDeg);
    }

    public static double clampTurretDeg(double deg) {
        if (!Double.isFinite(deg)) {
            return 0.0;
        }
        return MathUtil.clamp(deg, -kMaxTurretDeg, kMaxTurretDeg);
    }
}
