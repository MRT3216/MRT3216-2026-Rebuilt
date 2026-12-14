package frc.robot.util;

import edu.wpi.first.math.MathUtil;
import org.littletonrobotics.junction.Logger;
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
        private final LoggedNetworkNumber rpm;
        private final LoggedNetworkNumber hoodDeg;

        Preset(double turretDeg, double rpm, double hoodDeg) {
            String key = "Demo/Preset/" + name() + "/";
            this.turretDeg = new LoggedNetworkNumber(key + "TurretDeg", turretDeg);
            this.rpm = new LoggedNetworkNumber(key + "Rpm", rpm);
            this.hoodDeg = new LoggedNetworkNumber(key + "HoodDeg", hoodDeg);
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
        return MathUtil.clamp(rpm, 0.0, kMaxRpm);
    }

    public static double clampHoodDeg(double deg) {
        return MathUtil.clamp(deg, 0.0, kMaxHoodDeg);
    }

    public static double clampTurretDeg(double deg) {
        return MathUtil.clamp(deg, -kMaxTurretDeg, kMaxTurretDeg);
    }
}
