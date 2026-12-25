package frc.robot.util;

import edu.wpi.first.math.MathUtil;
import java.util.EnumMap;
import java.util.Map;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/**
 * Manual (no tag) shot presets for the demo bot, for shots into a crowd. The driver picks SHORT,
 * MEDIUM or FAR on the D-pad and holds RB to shoot. Every value is clamped by hard maximums in code
 * so no dashboard edit can exceed the maximum flywheel speed or hood angle. The maximums do not
 * make a shot safe for a crowd: only a person testing the exact values on the robot can, so a preset
 * runs only with the values it had when someone turned on {@code Demo/ManualShotCommissioned}.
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

        /** The three dashboard values as entered, before clamping. */
        private Values entered() {
            return new Values(turretDeg.get(), hoodDeg.get(), rpm.get());
        }

        public double turretDeg() {
            return clampTurretDeg(turretDeg.get());
        }

        /** False if any of this preset's three dashboard values is NaN or infinite. */
        public boolean valid() {
            return entered().finite();
        }

        public double rpm() {
            return clampRpm(rpm.get());
        }

        public double hoodDeg() {
            return clampHoodDeg(hoodDeg.get());
        }
    }

    /** One preset's dashboard values as entered. */
    private record Values(double turretDeg, double hoodDeg, double rpm) {
        boolean finite() {
            return Double.isFinite(turretDeg) && Double.isFinite(hoodDeg) && Double.isFinite(rpm);
        }
    }

    /**
     * The preset values are placeholders until someone tunes them on the robot. Until the dashboard
     * switch {@code Demo/ManualShotCommissioned} is turned on, the manual shot asks for 0 RPM, so the
     * flywheel stays off and nothing is ever fed. Turning it on approves the values each preset has
     * at that moment, if nobody has edited them for {@link #kSteadyLoops}. A preset edited
     * afterwards is locked until its approved values are back, or the switch is turned off and on
     * again to approve the new ones.
     */
    private static final LoggedNetworkBoolean commissioned =
            new LoggedNetworkBoolean("Demo/ManualShotCommissioned", false);

    /** Test hook: read the dashboard entries, as AdvantageKit does at the start of every loop. */
    static void readDashboardForTest() {
        commissioned.periodic();
        for (Preset preset : Preset.values()) {
            preset.turretDeg.periodic();
            preset.hoodDeg.periodic();
            preset.rpm.periodic();
        }
    }

    public static boolean isCommissioned() {
        return commissioned.get();
    }

    /**
     * Loops (1 s) a preset's values must have been unchanged when the switch turns on. The switch and
     * the values travel separately, so an edit can arrive together with the switch; the person
     * turning it on has not tested that edit, and it is not approved. A switch that is already on
     * when the robot code starts approves nothing.
     */
    static final int kSteadyLoops = 50;

    private static final Map<Preset, Values> lastEntered = new EnumMap<>(Preset.class);
    private static final Map<Preset, Integer> steadyLoops = new EnumMap<>(Preset.class);
    private static final Map<Preset, Values> approved = new EnumMap<>(Preset.class);
    private static boolean wasCommissioned = false;

    /** Called every robot loop: approves the current values when the switch turns on. */
    public static void periodic() {
        boolean on = isCommissioned();
        if (!on) {
            approved.clear();
        }
        for (Preset preset : Preset.values()) {
            Values now = preset.entered();
            boolean unchanged = now.equals(lastEntered.put(preset, now));
            int steady = unchanged ? steadyLoops.merge(preset, 1, Integer::sum) : 0;
            steadyLoops.put(preset, steady);
            if (on && !wasCommissioned && steady >= kSteadyLoops) {
                approved.put(preset, now);
            }
            // CanRun shows the person at the dashboard whether this preset was approved.
            Logger.recordOutput("Demo/Preset/" + preset.name() + "/CanRun", canRun(preset));
        }
        wasCommissioned = on;
    }

    /**
     * True only when the presets are commissioned, this preset still has the values that were
     * approved, and every one of them is finite.
     */
    public static boolean canRun(Preset preset) {
        return isCommissioned() && preset.valid() && preset.entered().equals(approved.get(preset));
    }

    /**
     * The flywheel speed the manual shot may actually request: 0 (no spin-up, no feeding) unless
     * {@link #canRun(Preset)}.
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

        /**
         * Check this every loop of a running shot and stop when it turns false: the switch was turned
         * off, or the preset no longer has the values this shot was started with.
         */
        public boolean stillApproved() {
            return equals(take(preset));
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
