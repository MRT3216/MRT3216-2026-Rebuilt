package frc.robot.util;

import edu.wpi.first.math.MathUtil;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/**
 * Manual (no tag) shot presets for the demo bot, for shots into a crowd. The driver picks SHORT,
 * MEDIUM or FAR on the D-pad and holds RB to shoot. Every value is clamped by hard maximums in code
 * so no dashboard edit can exceed a safe flywheel speed or hood angle.
 *
 * <p>PLACEHOLDER values: tune each preset on the robot, starting low. Defaults are deliberately
 * gentle, and SHORT is selected after every disable.
 */
public final class ManualShotPresets {
    private ManualShotPresets() {}

    /** Hard maximums, in code: dashboard values above these are clamped down. */
    public static final double kMaxRpm = 3600.0;

    public static final double kMaxHoodDeg = 14.0;
    public static final double kMaxTurretDeg = 90.0;

    public enum Preset {
        SHORT(0.0, 2000.0, 3.0),
        MEDIUM(0.0, 3000.0, 11.0),
        FAR(0.0, 3500.0, 14.0);

        private final LoggedNetworkNumber turretDeg;
        private final double defaultTurret;
        private final LoggedNetworkNumber rpm;
        private final double defaultRpmValue;
        private final LoggedNetworkNumber hoodDeg;
        private final double defaultHood;

        Preset(double turretDeg, double rpm, double hoodDeg) {
            String key = "Demo/Preset/" + name() + "/";
            this.defaultTurret = turretDeg;
            this.turretDeg = new LoggedNetworkNumber(key + "TurretDeg", turretDeg);
            this.defaultRpmValue = rpm;
            this.rpm = new LoggedNetworkNumber(key + "Rpm", rpm);
            this.defaultHood = hoodDeg;
            this.hoodDeg = new LoggedNetworkNumber(key + "HoodDeg", hoodDeg);
        }

        /** Default before dashboard edits and clamping. */
        public double defaultTurretDeg() {
            return defaultTurret;
        }

        public double defaultRpm() {
            return defaultRpmValue;
        }

        public double defaultHoodDeg() {
            return defaultHood;
        }

        public double turretDeg() {
            return clampTurretDeg(turretDeg.get());
        }

        /** False if any of this preset's three dashboard values is NaN or infinite. */
        public boolean valid() {
            return Double.isFinite(turretDeg.get())
                    && Double.isFinite(hoodDeg.get())
                    && Double.isFinite(rpm.get());
        }

        public double rpm() {
            return clampRpm(rpm.get());
        }

        public double hoodDeg() {
            return clampHoodDeg(hoodDeg.get());
        }
    }

    /**
     * The preset values are placeholders until someone tunes them on the robot. Until the dashboard
     * switch {@code Demo/ManualShotCommissioned} is turned on, the manual shot asks for 0 RPM, so the
     * flywheel stays off and nothing is ever fed.
     */
    private static final LoggedNetworkBoolean commissioned =
            new LoggedNetworkBoolean("Demo/ManualShotCommissioned", false);

    private static Boolean commissionedOverride = null;

    /** Test hook: null goes back to the dashboard value. */
    static void setCommissionedForTest(Boolean value) {
        commissionedOverride = value;
    }

    public static boolean isCommissioned() {
        return commissionedOverride != null ? commissionedOverride : commissioned.get();
    }

    /** True only when the presets are commissioned and every value of this preset is finite. */
    public static boolean canRun(Preset preset) {
        return isCommissioned() && preset.valid();
    }

    /**
     * The flywheel speed the manual shot may actually request: 0 (no spin-up, no feeding) unless the
     * presets are commissioned and every value of the preset is a finite number.
     */
    public static double effectiveRpm(Preset preset) {
        return canRun(preset) ? preset.rpm() : 0.0;
    }

    /** Values of one preset, read once so a shot never mixes values of two presets. */
    public record Snapshot(Preset preset, double turretDeg, double hoodDeg, double rpm) {
        /** Validates and reads the given preset in one step; null if it may not run. */
        public static Snapshot take(Preset preset) {
            if (!canRun(preset)) {
                return null;
            }
            return new Snapshot(preset, preset.turretDeg(), preset.hoodDeg(), preset.rpm());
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

    /** The preset after {@code preset} in the cycle SHORT, MEDIUM, FAR, SHORT (pure, for tests). */
    public static Preset next(Preset preset) {
        return switch (preset) {
            case SHORT -> Preset.MEDIUM;
            case MEDIUM -> Preset.FAR;
            case FAR -> Preset.SHORT;
        };
    }

    /** Right stick click: step to the next preset and return it. */
    public static Preset cycle() {
        select(next(selected));
        return selected;
    }

    /** Length of one rumble tick and of the gap between ticks, in seconds. */
    static final double kTickSec = 0.08;

    /**
     * Rumble confirmation for a preset: one tick for SHORT, two for MEDIUM, three for FAR, as
     * on/off segments for {@code RumbleFeedback.request}.
     */
    public static double[] rumblePattern(Preset preset) {
        int ticks = preset.ordinal() + 1;
        double[] pattern = new double[ticks * 2 - 1];
        java.util.Arrays.fill(pattern, kTickSec);
        return pattern;
    }

    /** Bind the preset button: each press steps the preset and plays its tick pattern. */
    public static void bindCycle(
            edu.wpi.first.wpilibj2.command.button.Trigger button,
            java.util.function.Consumer<double[]> rumble) {
        button.onTrue(
                edu.wpi.first.wpilibj2.command.Commands.runOnce(
                        () -> rumble.accept(rumblePattern(cycle()))));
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
